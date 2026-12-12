//! User-space NAT virtual router uplink ([`NatUplink`]) backed by `smoltcp`.
//!
//! Attaches to a [`crate::net::switch::VirtualSwitch`] as a Layer 2 gateway port providing:
//! - ARP resolution for the virtual gateway IP;
//! - RFC 951 `BOOTP` and RFC 2131 `DHCPv4` server (assigning leases within a configurable pool);
//! - Optional `TFTP` server (`gateway_ip:69`) and read-only `Portmap`/`MOUNT`/`NFS` v2/v3 server
//!   (`gateway_ip:111/2049/2050`) with IPv4 UDP fragmentation and reassembly;
//! - `ICMPv4` Echo replies for the virtual gateway;
//! - Built-in DNS proxy on `gateway_ip:53` (resolving IPv4 `A` records via the host OS resolver
//!   and relaying non-`A` queries over upstream UDP);
//! - Non-blocking host UDP NAT sessions;
//! - Full RFC TCP NAT proxy using `smoltcp`'s `any_ip` interface and per-flow TCP sockets bridged
//!   to host `std::net::TcpStream`s.

use std::collections::{BTreeMap, HashMap, VecDeque};
use std::io::{self, ErrorKind, Read, Write};
use std::net::{Ipv4Addr, SocketAddrV4, TcpStream, ToSocketAddrs, UdpSocket};
use std::path::PathBuf;
use std::sync::mpsc::{self, Receiver, Sender};
use std::thread::{self, JoinHandle};
use std::time::{Duration, Instant};

use smoltcp::iface::{Config as IfaceConfig, Interface, SocketHandle, SocketSet};
use smoltcp::phy::{
    Checksum, ChecksumCapabilities, Device, DeviceCapabilities, Medium, RxToken, TxToken,
};
use smoltcp::socket::tcp::{self, Socket as TcpSocket, State as TcpState};
use smoltcp::time::Instant as SmolInstant;
use smoltcp::wire::{
    ArpOperation, ArpPacket, ArpRepr, EthernetAddress, EthernetFrame, EthernetProtocol,
    EthernetRepr, HardwareAddress, Icmpv4Message, Icmpv4Packet, Icmpv4Repr, IpAddress, IpCidr,
    IpEndpoint, IpListenEndpoint, IpProtocol, Ipv4Address, Ipv4Packet, Ipv4Repr, TcpPacket,
    UdpPacket, UdpRepr,
};

use crate::net::nfs::vfs::{DEFAULT_NFS_EXPORT_PATH, normalize_export_path};
use crate::net::nfs::{NfsReply, NfsRequest, NfsWorker};
use crate::net::switch::{SwitchUplink, VirtualSwitch};
use crate::net::tftp::TftpServer;

/// Default virtual gateway MAC address (locally administered).
pub const DEFAULT_GATEWAY_MAC: [u8; 6] = [0x02, 0x52, 0x50, 0x00, 0x00, 0x01];
/// Default virtual gateway IPv4 address.
pub const DEFAULT_GATEWAY_IP: [u8; 4] = [10, 0, 2, 1];
/// Default NAT subnet prefix length (`/24`).
pub const DEFAULT_PREFIX_LEN: u8 = 24;
/// Default first `DHCPv4` lease address.
pub const DEFAULT_DHCP_START: [u8; 4] = [10, 0, 2, 10];
/// Default last `DHCPv4` lease address.
pub const DEFAULT_DHCP_END: [u8; 4] = [10, 0, 2, 200];

const DHCP_MAGIC_COOKIE: [u8; 4] = [99, 130, 83, 99];
const DHCP_LEASE_SECS: u32 = 86_400;
const TCP_BUF_SIZE: usize = 32 * 1024;
const MAX_TCP_SESSIONS: usize = 128;
const MAX_UDP_SESSIONS: usize = 128;
const UDP_IDLE_TIMEOUT: Duration = Duration::from_secs(60);
const TCP_CONNECT_TIMEOUT: Duration = Duration::from_secs(10);
const IP_FRAG_TIMEOUT: Duration = Duration::from_secs(10);
const MAX_IP_FRAG_BUCKETS: usize = 16;
const MAX_IP_REASSEMBLY_BYTES: usize = 65_535;
/// Maximum IPv4 payload per Ethernet frame (MTU 1500 minus 20-byte IPv4 header; 8-byte aligned).
const MAX_IPV4_FRAG_PAYLOAD: usize = 1480;
const FALLBACK_UPSTREAM_DNS: SocketAddrV4 = SocketAddrV4::new(Ipv4Addr::new(1, 1, 1, 1), 53);

/// Optional network-boot services served from the virtual NAT gateway IP.
#[derive(Debug, Clone, Default, PartialEq, Eq)]
pub struct NetbootConfig {
    /// Host directory served over `TFTP` (UDP 69).
    pub tftp_root: Option<PathBuf>,
    /// Default boot filename advertised in `BOOTP`/`DHCPv4` `file` field (up to 127 bytes).
    pub boot_file: Option<String>,
    /// Host directory exported read-only over `Portmap`/`MOUNT`/`NFS` v2/v3 (UDP 111/2049/2050).
    pub nfs_root: Option<PathBuf>,
    /// Export path advertised in `MOUNT::EXPORT` and `BOOTP`/`DHCPv4` Option 17 (`root-path`).
    pub nfs_export_path: Option<String>,
}

impl NetbootConfig {
    /// Returns the normalized `NFS` export path (defaults to `"/export"`).
    pub fn effective_nfs_export_path(&self) -> String {
        match self.nfs_export_path.as_deref() {
            Some(raw) if !raw.trim().is_empty() => normalize_export_path(raw),
            _ => DEFAULT_NFS_EXPORT_PATH.to_owned(),
        }
    }
}

/// Configuration for a NAT virtual router uplink attached to a [`VirtualSwitch`].
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct NatConfig {
    pub gateway_mac: [u8; 6],
    pub gateway_ip: [u8; 4],
    pub prefix_len: u8,
    pub dhcp_enabled: bool,
    pub dhcp_range_start: [u8; 4],
    pub dhcp_range_end: [u8; 4],
    pub netboot: NetbootConfig,
}

impl Default for NatConfig {
    fn default() -> Self {
        Self {
            gateway_mac: DEFAULT_GATEWAY_MAC,
            gateway_ip: DEFAULT_GATEWAY_IP,
            prefix_len: DEFAULT_PREFIX_LEN,
            dhcp_enabled: true,
            dhcp_range_start: DEFAULT_DHCP_START,
            dhcp_range_end: DEFAULT_DHCP_END,
            netboot: NetbootConfig::default(),
        }
    }
}

impl NatConfig {
    /// Returns the IPv4 subnet mask derived from `prefix_len`.
    pub const fn subnet_mask(&self) -> [u8; 4] {
        let bits = if self.prefix_len >= 32 {
            u32::MAX
        } else if self.prefix_len == 0 {
            0
        } else {
            u32::MAX << (32 - self.prefix_len)
        };
        bits.to_be_bytes()
    }
}

enum NatCmd {
    GuestFrame(Vec<u8>),
    GatewayUdpReply(NfsReply),
    Shutdown,
}

enum AsyncResult {
    TcpConnected {
        key: TcpFlowKey,
        result: io::Result<TcpStream>,
    },
    DnsReply {
        dst_mac: [u8; 6],
        dst_ip: [u8; 4],
        dst_port: u16,
        payload: Vec<u8>,
    },
}

/// Running user-space NAT uplink implementing [`SwitchUplink`].
///
/// Dropping `NatUplink` shuts down and joins its background router thread cleanly.
pub struct NatUplink {
    tx: Option<Sender<NatCmd>>,
    join: Option<JoinHandle<()>>,
}

impl NatUplink {
    /// Spawns a background NAT router worker connected to `switch`.
    pub fn spawn(switch: VirtualSwitch, config: NatConfig) -> Self {
        let (tx, rx) = mpsc::channel();
        let worker_tx = tx.clone();
        let join = thread::Builder::new()
            .name(format!("rustyppc-nat-{}", switch.id().0))
            .spawn(move || run_nat_worker(switch, config, rx, worker_tx))
            .expect("failed to spawn NAT router thread");
        Self {
            tx: Some(tx),
            join: Some(join),
        }
    }
}

impl SwitchUplink for NatUplink {
    fn on_switch_frame(&mut self, frame: &[u8]) {
        if let Some(ref tx) = self.tx {
            let _ = tx.send(NatCmd::GuestFrame(frame.to_vec()));
        }
    }
}

impl Drop for NatUplink {
    fn drop(&mut self) {
        if let Some(tx) = self.tx.take() {
            let _ = tx.send(NatCmd::Shutdown);
        }
        if let Some(join) = self.join.take() {
            let _ = join.join();
        }
    }
}

#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash)]
struct TcpFlowKey {
    guest_ip: [u8; 4],
    guest_port: u16,
    remote_ip: [u8; 4],
    remote_port: u16,
}

#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash)]
struct UdpFlowKey {
    guest_ip: [u8; 4],
    guest_port: u16,
    remote_ip: [u8; 4],
    remote_port: u16,
}

enum HostTcpState {
    Connecting,
    Connected(TcpStream),
    Closing,
}

struct TcpSession {
    handle: SocketHandle,
    host: HostTcpState,
    to_host: VecDeque<u8>,
    to_guest: VecDeque<u8>,
    host_eof: bool,
    guest_closed: bool,
}

struct UdpSession {
    socket: UdpSocket,
    guest_mac: [u8; 6],
    last_active: Instant,
}

/// Virtual `smoltcp` Ethernet device bridging frames between the NAT worker and [`VirtualSwitch`].
struct SwitchVirtualDevice {
    rx_queue: VecDeque<Vec<u8>>,
    switch: VirtualSwitch,
}

impl SwitchVirtualDevice {
    fn new(switch: VirtualSwitch) -> Self {
        Self {
            rx_queue: VecDeque::new(),
            switch,
        }
    }
}

struct MemRxToken(Vec<u8>);

impl RxToken for MemRxToken {
    fn consume<R, F>(self, f: F) -> R
    where
        F: FnOnce(&[u8]) -> R,
    {
        f(&self.0)
    }
}

struct SwitchTxToken<'a>(&'a VirtualSwitch);

impl TxToken for SwitchTxToken<'_> {
    fn consume<R, F>(self, len: usize, f: F) -> R
    where
        F: FnOnce(&mut [u8]) -> R,
    {
        let mut buf = vec![0u8; len];
        let res = f(&mut buf);
        self.0.deliver_from_uplink(&buf);
        res
    }
}

impl Device for SwitchVirtualDevice {
    type RxToken<'a>
        = MemRxToken
    where
        Self: 'a;
    type TxToken<'a>
        = SwitchTxToken<'a>
    where
        Self: 'a;

    fn receive(
        &mut self,
        _timestamp: SmolInstant,
    ) -> Option<(Self::RxToken<'_>, Self::TxToken<'_>)> {
        let frame = self.rx_queue.pop_front()?;
        Some((MemRxToken(frame), SwitchTxToken(&self.switch)))
    }

    fn transmit(&mut self, _timestamp: SmolInstant) -> Option<Self::TxToken<'_>> {
        Some(SwitchTxToken(&self.switch))
    }

    fn capabilities(&self) -> DeviceCapabilities {
        let mut caps = DeviceCapabilities::default();
        caps.medium = Medium::Ethernet;
        caps.max_transmission_unit = 1514;
        caps.checksum = ChecksumCapabilities::default();
        caps.checksum.ipv4 = Checksum::Both;
        caps.checksum.tcp = Checksum::Both;
        caps.checksum.udp = Checksum::Both;
        caps.checksum.icmpv4 = Checksum::Both;
        caps
    }
}

#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash)]
struct FragKey {
    src_ip: [u8; 4],
    dst_ip: [u8; 4],
    ident: u16,
    proto: u8,
}

struct FragBucket {
    chunks: BTreeMap<usize, Vec<u8>>,
    total_len: Option<usize>,
    created: Instant,
}

struct NatRouter {
    switch: VirtualSwitch,
    config: NatConfig,
    epoch: Instant,
    dev: SwitchVirtualDevice,
    iface: Interface,
    sockets: SocketSet<'static>,
    arp_table: HashMap<[u8; 4], [u8; 6]>,
    dhcp_leases: BTreeMap<[u8; 6], [u8; 4]>,
    tftp: Option<TftpServer>,
    nfs: Option<NfsWorker>,
    next_ip_id: u16,
    ip_frags: HashMap<FragKey, FragBucket>,
    tcp_sessions: HashMap<TcpFlowKey, TcpSession>,
    udp_sessions: HashMap<UdpFlowKey, UdpSession>,
    async_tx: Sender<AsyncResult>,
    async_rx: Receiver<AsyncResult>,
}

impl NatRouter {
    fn new(switch: VirtualSwitch, config: NatConfig, wake_tx: Sender<NatCmd>) -> Self {
        let epoch = Instant::now();
        let mut dev = SwitchVirtualDevice::new(switch.clone());
        let hw = HardwareAddress::Ethernet(EthernetAddress(config.gateway_mac));
        let iface_cfg = IfaceConfig::new(hw);
        let mut iface = Interface::new(iface_cfg, &mut dev, SmolInstant::from_millis(0));
        iface.update_ip_addrs(|addrs| {
            let gw = Ipv4Address::from_octets(config.gateway_ip);
            let _ = addrs.push(IpCidr::new(IpAddress::Ipv4(gw), config.prefix_len));
        });
        iface.set_any_ip(true);

        let tftp = config.netboot.tftp_root.clone().map(TftpServer::new);
        let nfs = config.netboot.nfs_root.clone().map(|root| {
            let export_path = config.netboot.effective_nfs_export_path();
            NfsWorker::spawn(root, export_path, move |reply| {
                let _ = wake_tx.send(NatCmd::GatewayUdpReply(reply));
            })
        });
        let (async_tx, async_rx) = mpsc::channel();
        Self {
            switch,
            config,
            epoch,
            dev,
            iface,
            sockets: SocketSet::new(Vec::new()),
            arp_table: HashMap::new(),
            dhcp_leases: BTreeMap::new(),
            tftp,
            nfs,
            next_ip_id: 1,
            ip_frags: HashMap::new(),
            tcp_sessions: HashMap::new(),
            udp_sessions: HashMap::new(),
            async_tx,
            async_rx,
        }
    }

    fn smol_now(&self) -> SmolInstant {
        SmolInstant::from_millis(self.epoch.elapsed().as_millis() as i64)
    }

    fn handle_guest_frame(&mut self, frame: Vec<u8>) {
        let Ok(eth) = EthernetFrame::new_checked(&frame) else {
            return;
        };
        let src_mac = eth.src_addr().0;
        let dst_mac = eth.dst_addr().0;

        // Ignore frames addressed to another host's unicast MAC (not broadcast and not gateway).
        let is_broadcast = dst_mac == [0xFF; 6];
        if !is_broadcast && dst_mac != self.config.gateway_mac {
            return;
        }

        match eth.ethertype() {
            EthernetProtocol::Arp => self.handle_arp(&frame, eth.payload()),
            EthernetProtocol::Ipv4 => self.handle_ipv4(frame, src_mac),
            _ => {}
        }
    }

    fn handle_arp(&mut self, raw_frame: &[u8], payload: &[u8]) {
        if let Ok(pkt) = ArpPacket::new_checked(payload)
            && let Ok(ArpRepr::EthernetIpv4 {
                operation,
                source_hardware_addr,
                source_protocol_addr,
                target_protocol_addr,
                ..
            }) = ArpRepr::parse(&pkt)
        {
            if source_protocol_addr.octets() != [0, 0, 0, 0] {
                self.arp_table
                    .insert(source_protocol_addr.octets(), source_hardware_addr.0);
            }
            // `smoltcp` runs with `any_ip = true` to terminate proxied remote TCP endpoints;
            // suppress ARP Requests targeting anything other than `gateway_ip` so we never
            // falsely answer a guest's DHCP Duplicate Address Detection (DAD) probe or claim
            // another VM's IP address on the virtual switch.
            if operation == ArpOperation::Request
                && target_protocol_addr.octets() != self.config.gateway_ip
            {
                return;
            }
        }
        // Let smoltcp answer ARP Requests targeting `gateway_ip` and ingest ARP Replies into
        // its neighbor cache without emitting duplicate responses.
        self.dev.rx_queue.push_back(raw_frame.to_vec());
    }

    fn handle_ipv4(&mut self, raw_frame: Vec<u8>, src_mac: [u8; 6]) {
        let Ok(eth) = EthernetFrame::new_checked(&raw_frame) else {
            return;
        };
        let ip_bytes = eth.payload();
        let Ok(ip) = Ipv4Packet::new_checked(ip_bytes) else {
            return;
        };
        let src_ip = ip.src_addr().octets();
        let dst_ip = ip.dst_addr().octets();
        if src_ip != [0, 0, 0, 0] {
            self.arp_table.insert(src_ip, src_mac);
        }

        // Check RFC 791 fragmentation fields directly from bytes 4..8 of the IPv4 header.
        let ident = u16::from_be_bytes([ip_bytes[4], ip_bytes[5]]);
        let flags_frag = u16::from_be_bytes([ip_bytes[6], ip_bytes[7]]);
        let more_frags = (flags_frag & 0x2000) != 0;
        let frag_offset = usize::from(flags_frag & 0x1FFF) * 8;
        let next_header = ip.next_header();

        if more_frags || frag_offset != 0 {
            let frag_payload = ip.payload().to_vec();
            let Some(reassembled) = self.reassemble_ipv4_fragment(
                src_ip,
                dst_ip,
                ident,
                u8::from(next_header),
                frag_offset,
                more_frags,
                frag_payload,
            ) else {
                return;
            };
            match next_header {
                IpProtocol::Icmp => self.handle_icmp(src_mac, src_ip, dst_ip, &reassembled),
                IpProtocol::Udp => self.handle_udp(src_mac, src_ip, dst_ip, &reassembled),
                _ => {}
            }
            return;
        }

        match next_header {
            IpProtocol::Icmp => self.handle_icmp(src_mac, src_ip, dst_ip, ip.payload()),
            IpProtocol::Udp => self.handle_udp(src_mac, src_ip, dst_ip, ip.payload()),
            IpProtocol::Tcp => {
                let tcp_meta = TcpPacket::new_checked(ip.payload())
                    .ok()
                    .map(|tcp| (tcp.src_port(), tcp.dst_port(), tcp.syn(), tcp.ack()));
                if let Some((sport, dport, syn, ack)) = tcp_meta {
                    self.handle_tcp(raw_frame, src_ip, dst_ip, sport, dport, syn, ack);
                }
            }
            _ => {}
        }
    }

    #[allow(clippy::too_many_arguments)]
    fn reassemble_ipv4_fragment(
        &mut self,
        src_ip: [u8; 4],
        dst_ip: [u8; 4],
        ident: u16,
        proto: u8,
        offset: usize,
        more_frags: bool,
        payload: Vec<u8>,
    ) -> Option<Vec<u8>> {
        let now = Instant::now();
        self.ip_frags
            .retain(|_, b| now.duration_since(b.created) < IP_FRAG_TIMEOUT);

        let end = offset.checked_add(payload.len())?;
        if end > MAX_IP_REASSEMBLY_BYTES {
            return None;
        }

        let key = FragKey {
            src_ip,
            dst_ip,
            ident,
            proto,
        };
        if !self.ip_frags.contains_key(&key)
            && self.ip_frags.len() >= MAX_IP_FRAG_BUCKETS
            && let Some(&oldest) = self
                .ip_frags
                .iter()
                .min_by_key(|(_, b)| b.created)
                .map(|(k, _)| k)
        {
            self.ip_frags.remove(&oldest);
        }

        let bucket = self.ip_frags.entry(key).or_insert_with(|| FragBucket {
            chunks: BTreeMap::new(),
            total_len: None,
            created: now,
        });
        if !more_frags {
            bucket.total_len = Some(end);
        }
        bucket.chunks.insert(offset, payload);

        let total = bucket.total_len?;
        let mut cursor = 0usize;
        for (&off, chunk) in &bucket.chunks {
            if off > cursor {
                return None;
            }
            cursor = cursor.max(off + chunk.len());
        }
        if cursor < total {
            return None;
        }

        let bucket = self.ip_frags.remove(&key)?;
        let mut assembled = vec![0u8; total];
        for (off, chunk) in bucket.chunks {
            let copy_end = (off + chunk.len()).min(total);
            if off < copy_end {
                assembled[off..copy_end].copy_from_slice(&chunk[..copy_end - off]);
            }
        }
        Some(assembled)
    }

    fn handle_icmp(&mut self, src_mac: [u8; 6], src_ip: [u8; 4], dst_ip: [u8; 4], payload: &[u8]) {
        if dst_ip != self.config.gateway_ip {
            return;
        }
        let Ok(icmp) = Icmpv4Packet::new_checked(payload) else {
            return;
        };
        if icmp.msg_type() != Icmpv4Message::EchoRequest {
            return;
        }
        let reply = Icmpv4Repr::EchoReply {
            ident: icmp.echo_ident(),
            seq_no: icmp.echo_seq_no(),
            data: icmp.data(),
        };
        let mut icmp_buf = vec![0u8; reply.buffer_len()];
        let mut icmp_pkt = Icmpv4Packet::new_unchecked(&mut icmp_buf);
        reply.emit(&mut icmp_pkt, &ChecksumCapabilities::default());
        self.send_ipv4(
            src_mac,
            self.config.gateway_ip,
            src_ip,
            IpProtocol::Icmp,
            &icmp_buf,
        );
    }

    fn handle_udp(&mut self, src_mac: [u8; 6], src_ip: [u8; 4], dst_ip: [u8; 4], payload: &[u8]) {
        let Ok(udp) = UdpPacket::new_checked(payload) else {
            return;
        };
        let src_port = udp.src_port();
        let dst_port = udp.dst_port();
        let udp_data = udp.payload();

        // 1. Built-in BOOTP / DHCPv4 server (UDP 67).
        if dst_port == 67 && self.config.dhcp_enabled {
            self.handle_bootp_or_dhcp(src_mac, udp_data);
            return;
        }

        // 2. Built-in DNS proxy on gateway:53.
        if dst_ip == self.config.gateway_ip && dst_port == 53 {
            self.handle_dns_query(src_mac, src_ip, src_port, udp_data);
            return;
        }

        // 3. Built-in read-only TFTP server on gateway:69 and active TID ports.
        if dst_ip == self.config.gateway_ip
            && self
                .tftp
                .as_ref()
                .is_some_and(|tftp| tftp.handles_port(dst_port))
        {
            let replies = if let Some(ref mut tftp) = self.tftp {
                tftp.handle_packet(
                    src_mac,
                    src_ip,
                    src_port,
                    dst_port,
                    udp_data,
                    Instant::now(),
                )
            } else {
                Vec::new()
            };
            for r in replies {
                self.send_udp(
                    r.dst_mac,
                    self.config.gateway_ip,
                    r.src_port,
                    r.dst_ip,
                    r.dst_port,
                    &r.payload,
                );
            }
            return;
        }

        // 4. Built-in Portmap / MOUNT / read-only NFS v2/v3 server on gateway:111/2049/2050.
        if dst_ip == self.config.gateway_ip && crate::net::nfs::handles_port(dst_port) {
            if let Some(ref nfs) = self.nfs {
                nfs.submit(NfsRequest {
                    src_mac,
                    src_ip,
                    src_port,
                    dst_port,
                    payload: udp_data.to_vec(),
                });
            }
            return;
        }

        // 5. Do not relay loopback/broadcast/multicast/gateway-local UDP onto host sockets.
        if dst_ip == self.config.gateway_ip
            || dst_ip == [255, 255, 255, 255]
            || (dst_ip[0] & 0xF0) == 0xE0
        {
            return;
        }

        let key = UdpFlowKey {
            guest_ip: src_ip,
            guest_port: src_port,
            remote_ip: dst_ip,
            remote_port: dst_port,
        };
        let now = Instant::now();
        if !self.udp_sessions.contains_key(&key) {
            if self.udp_sessions.len() >= MAX_UDP_SESSIONS {
                self.reap_udp_sessions(now);
            }
            if self.udp_sessions.len() >= MAX_UDP_SESSIONS {
                return;
            }
            let Ok(sock) = UdpSocket::bind("0.0.0.0:0") else {
                return;
            };
            if sock.set_nonblocking(true).is_err() {
                return;
            }
            self.udp_sessions.insert(
                key,
                UdpSession {
                    socket: sock,
                    guest_mac: src_mac,
                    last_active: now,
                },
            );
        }
        if let Some(sess) = self.udp_sessions.get_mut(&key) {
            sess.last_active = now;
            sess.guest_mac = src_mac;
            let dest = SocketAddrV4::new(Ipv4Addr::from(dst_ip), dst_port);
            let _ = sess.socket.send_to(udp_data, dest);
        }
    }

    fn handle_bootp_or_dhcp(&mut self, src_mac: [u8; 6], data: &[u8]) {
        // Supports RFC 951 pure BOOTP (Open Firmware `obp-tftp`, BSD `ofwboot`) and RFC 2131 DHCPv4.
        if data.len() < 236 || data[0] != 1 || data[1] != 1 || data[2] != 6 {
            return;
        }
        let xid = &data[4..8];
        let secs = &data[8..10];
        let flags = u16::from_be_bytes([data[10], data[11]]);
        let ciaddr: [u8; 4] = data[12..16].try_into().unwrap_or([0; 4]);
        let chaddr: [u8; 6] = data[28..34].try_into().unwrap_or(src_mac);

        let mut msg_type = None;
        if data.len() >= 240 && data[236..240] == DHCP_MAGIC_COOKIE {
            let mut idx = 240usize;
            while idx < data.len() {
                let opt = data[idx];
                if opt == 255 {
                    break;
                }
                if opt == 0 {
                    idx += 1;
                    continue;
                }
                if idx + 1 >= data.len() {
                    break;
                }
                let len = usize::from(data[idx + 1]);
                if idx + 2 + len > data.len() {
                    break;
                }
                if opt == 53 && len >= 1 {
                    msg_type = Some(data[idx + 2]);
                }
                idx += 2 + len;
            }
        }

        if let Some(mtype) = msg_type {
            if mtype == 7 {
                // DHCPRELEASE
                self.dhcp_leases.remove(&chaddr);
                return;
            }
            let reply_type = match mtype {
                1 => 2u8, // DHCPDISCOVER -> DHCPOFFER
                3 => 5u8, // DHCPREQUEST  -> DHCPACK
                _ => return,
            };

            let Some(assigned_ip) = self.allocate_dhcp_ip(chaddr) else {
                return;
            };
            self.arp_table.insert(assigned_ip, chaddr);

            let mut resp = vec![0u8; 240];
            resp[0] = 2; // BOOTREPLY
            resp[1] = 1; // Ethernet
            resp[2] = 6; // HLEN
            resp[4..8].copy_from_slice(xid);
            resp[10..12].copy_from_slice(&flags.to_be_bytes());
            resp[16..20].copy_from_slice(&assigned_ip); // yiaddr
            resp[20..24].copy_from_slice(&self.config.gateway_ip); // siaddr
            resp[28..34].copy_from_slice(&chaddr);
            write_bootp_cstr(&mut resp[44..108], b"rustyppc");
            if let Some(ref boot_file) = self.config.netboot.boot_file {
                let trimmed = boot_file.trim();
                if !trimmed.is_empty() {
                    write_bootp_cstr(&mut resp[108..236], trimmed.as_bytes());
                }
            }
            resp[236..240].copy_from_slice(&DHCP_MAGIC_COOKIE);

            push_bootp_opt(&mut resp, 53, &[reply_type]);
            push_bootp_opt(&mut resp, 54, &self.config.gateway_ip); // Server Identifier
            push_bootp_opt(&mut resp, 51, &DHCP_LEASE_SECS.to_be_bytes()); // Lease Time
            push_bootp_opt(&mut resp, 1, &self.config.subnet_mask()); // Subnet Mask
            push_bootp_opt(&mut resp, 3, &self.config.gateway_ip); // Router
            push_bootp_opt(&mut resp, 6, &self.config.gateway_ip); // DNS Server
            if self.config.netboot.nfs_root.is_some() {
                let export = self.config.netboot.effective_nfs_export_path();
                push_bootp_opt(&mut resp, 17, export.as_bytes()); // Root Path
            }
            resp.push(255); // End
            if resp.len() < 300 {
                resp.resize(300, 0);
            }

            let broadcast = (flags & 0x8000) != 0 || mtype == 1;
            let (dst_mac, dst_ip) = if broadcast {
                ([0xFF; 6], [255, 255, 255, 255])
            } else {
                (chaddr, assigned_ip)
            };
            self.send_udp(dst_mac, self.config.gateway_ip, 67, dst_ip, 68, &resp);
            return;
        }

        // Pure RFC 951 BOOTP request (no DHCP Option 53).
        let Some(assigned_ip) = self.allocate_dhcp_ip(chaddr) else {
            return;
        };
        self.arp_table.insert(assigned_ip, chaddr);

        let mut resp = vec![0u8; 240];
        resp[0] = 2; // BOOTREPLY
        resp[1] = 1; // Ethernet
        resp[2] = 6; // HLEN
        resp[4..8].copy_from_slice(xid);
        resp[8..10].copy_from_slice(secs);
        resp[10..12].copy_from_slice(&flags.to_be_bytes());
        resp[12..16].copy_from_slice(&ciaddr);
        resp[16..20].copy_from_slice(&assigned_ip); // yiaddr
        resp[20..24].copy_from_slice(&self.config.gateway_ip); // siaddr
        resp[28..34].copy_from_slice(&chaddr);
        write_bootp_cstr(&mut resp[44..108], b"rustyppc");

        // Preserve client-supplied boot filename when present; fall back to configured default.
        let req_file = &data[108..236];
        let req_file_len = req_file
            .iter()
            .position(|&b| b == 0)
            .unwrap_or(req_file.len());
        if req_file_len > 0 {
            write_bootp_cstr(&mut resp[108..236], &req_file[..req_file_len]);
        } else if let Some(ref boot_file) = self.config.netboot.boot_file {
            let trimmed = boot_file.trim();
            if !trimmed.is_empty() {
                write_bootp_cstr(&mut resp[108..236], trimmed.as_bytes());
            }
        }

        // RFC 1048 vendor extensions (omit DHCP-only options 51/53/54 for legacy firmware).
        resp[236..240].copy_from_slice(&DHCP_MAGIC_COOKIE);
        push_bootp_opt(&mut resp, 1, &self.config.subnet_mask()); // Subnet Mask
        push_bootp_opt(&mut resp, 3, &self.config.gateway_ip); // Router
        push_bootp_opt(&mut resp, 6, &self.config.gateway_ip); // DNS Server
        push_bootp_opt(&mut resp, 12, b"macppc"); // Host Name
        if self.config.netboot.nfs_root.is_some() {
            let export = self.config.netboot.effective_nfs_export_path();
            push_bootp_opt(&mut resp, 17, export.as_bytes()); // Root Path
        }
        resp.push(255); // End
        if resp.len() < 300 {
            resp.resize(300, 0);
        }

        let (dst_mac, dst_ip) = if (flags & 0x8000) != 0 {
            ([0xFF; 6], [255, 255, 255, 255])
        } else if ciaddr != [0, 0, 0, 0] {
            (chaddr, ciaddr)
        } else {
            (chaddr, assigned_ip)
        };
        self.send_udp(dst_mac, self.config.gateway_ip, 67, dst_ip, 68, &resp);
    }

    fn allocate_dhcp_ip(&mut self, mac: [u8; 6]) -> Option<[u8; 4]> {
        if let Some(&existing) = self.dhcp_leases.get(&mac) {
            return Some(existing);
        }
        let start = u32::from_be_bytes(self.config.dhcp_range_start);
        let end = u32::from_be_bytes(self.config.dhcp_range_end);
        let gw = u32::from_be_bytes(self.config.gateway_ip);
        for candidate in start..=end {
            if candidate == gw {
                continue;
            }
            let ip = candidate.to_be_bytes();
            if !self.dhcp_leases.values().any(|&used| used == ip) {
                self.dhcp_leases.insert(mac, ip);
                return Some(ip);
            }
        }
        None
    }

    fn handle_dns_query(&self, src_mac: [u8; 6], src_ip: [u8; 4], src_port: u16, query: &[u8]) {
        let query_owned = query.to_vec();
        let tx = self.async_tx.clone();
        let _ = thread::Builder::new()
            .name("rustyppc-dns".to_owned())
            .spawn(move || {
                if let Some(reply) = resolve_dns_query(&query_owned) {
                    let _ = tx.send(AsyncResult::DnsReply {
                        dst_mac: src_mac,
                        dst_ip: src_ip,
                        dst_port: src_port,
                        payload: reply,
                    });
                }
            });
    }

    #[allow(clippy::too_many_arguments)]
    fn handle_tcp(
        &mut self,
        raw_frame: Vec<u8>,
        src_ip: [u8; 4],
        dst_ip: [u8; 4],
        guest_port: u16,
        remote_port: u16,
        is_syn: bool,
        is_ack: bool,
    ) {
        if dst_ip == self.config.gateway_ip {
            return;
        }
        let key = TcpFlowKey {
            guest_ip: src_ip,
            guest_port,
            remote_ip: dst_ip,
            remote_port,
        };

        if is_syn && !is_ack && !self.tcp_sessions.contains_key(&key) {
            if self.tcp_sessions.len() >= MAX_TCP_SESSIONS {
                return;
            }
            let rx_buf = tcp::SocketBuffer::new(vec![0u8; TCP_BUF_SIZE]);
            let tx_buf = tcp::SocketBuffer::new(vec![0u8; TCP_BUF_SIZE]);
            let mut sock = TcpSocket::new(rx_buf, tx_buf);
            let listen_ep = IpListenEndpoint {
                addr: Some(IpAddress::Ipv4(Ipv4Address::from_octets(dst_ip))),
                port: key.remote_port,
            };
            if sock.listen(listen_ep).is_err() {
                return;
            }
            let handle = self.sockets.add(sock);
            self.tcp_sessions.insert(
                key,
                TcpSession {
                    handle,
                    host: HostTcpState::Connecting,
                    to_host: VecDeque::new(),
                    to_guest: VecDeque::new(),
                    host_eof: false,
                    guest_closed: false,
                },
            );

            let tx = self.async_tx.clone();
            let remote = SocketAddrV4::new(Ipv4Addr::from(dst_ip), key.remote_port);
            let _ = thread::Builder::new()
                .name("rustyppc-tcp-conn".to_owned())
                .spawn(move || {
                    let result = TcpStream::connect_timeout(&remote.into(), TCP_CONNECT_TIMEOUT)
                        .and_then(|s| {
                            s.set_nonblocking(true)?;
                            let _ = s.set_nodelay(true);
                            Ok(s)
                        });
                    let _ = tx.send(AsyncResult::TcpConnected { key, result });
                });
        }

        // Feed the Ethernet frame into smoltcp for full RFC TCP state-machine processing.
        self.dev.rx_queue.push_back(raw_frame);
    }

    fn drain_async_results(&mut self) {
        while let Ok(res) = self.async_rx.try_recv() {
            match res {
                AsyncResult::TcpConnected { key, result } => {
                    if let Some(sess) = self.tcp_sessions.get_mut(&key) {
                        match result {
                            Ok(stream) => sess.host = HostTcpState::Connected(stream),
                            Err(_) => {
                                let sock = self.sockets.get_mut::<TcpSocket>(sess.handle);
                                sock.abort();
                                sess.host = HostTcpState::Closing;
                            }
                        }
                    }
                }
                AsyncResult::DnsReply {
                    dst_mac,
                    dst_ip,
                    dst_port,
                    payload,
                } => {
                    self.send_udp(
                        dst_mac,
                        self.config.gateway_ip,
                        53,
                        dst_ip,
                        dst_port,
                        &payload,
                    );
                }
            }
        }
    }

    fn pump_tcp_sessions(&mut self) {
        let mut to_remove = Vec::new();
        let mut tmp = [0u8; 4096];

        for (&key, sess) in &mut self.tcp_sessions {
            let sock = self.sockets.get_mut::<TcpSocket>(sess.handle);

            // 1. Drain bytes received from guest -> to_host queue.
            while sock.can_recv() && sess.to_host.len() < TCP_BUF_SIZE {
                let Ok(n) = sock.recv_slice(&mut tmp) else {
                    break;
                };
                if n == 0 {
                    break;
                }
                sess.to_host.extend(&tmp[..n]);
            }
            if matches!(
                sock.state(),
                TcpState::CloseWait | TcpState::LastAck | TcpState::Closed
            ) {
                sess.guest_closed = true;
            }

            // 2. Pump host TcpStream non-blockingly when connected.
            if let HostTcpState::Connected(ref mut stream) = sess.host {
                // Flush buffered guest bytes to host socket.
                while !sess.to_host.is_empty() {
                    let (front, _) = sess.to_host.as_slices();
                    match stream.write(front) {
                        Ok(0) => {
                            sess.host_eof = true;
                            break;
                        }
                        Ok(n) => {
                            sess.to_host.drain(..n);
                        }
                        Err(err) if err.kind() == ErrorKind::WouldBlock => break,
                        Err(_) => {
                            sess.host_eof = true;
                            sock.abort();
                            break;
                        }
                    }
                }
                if sess.guest_closed && sess.to_host.is_empty() {
                    let _ = stream.shutdown(std::net::Shutdown::Write);
                }

                // Read host socket bytes -> to_guest queue.
                while !sess.host_eof && sess.to_guest.len() < TCP_BUF_SIZE {
                    match stream.read(&mut tmp) {
                        Ok(0) => {
                            sess.host_eof = true;
                            break;
                        }
                        Ok(n) => sess.to_guest.extend(&tmp[..n]),
                        Err(err) if err.kind() == ErrorKind::WouldBlock => break,
                        Err(_) => {
                            sess.host_eof = true;
                            sock.abort();
                            break;
                        }
                    }
                }
            }

            // 3. Push buffered host bytes into smoltcp TX buffer.
            while sock.can_send() && !sess.to_guest.is_empty() {
                let (front, _) = sess.to_guest.as_slices();
                match sock.send_slice(front) {
                    Ok(0) | Err(_) => break,
                    Ok(n) => {
                        sess.to_guest.drain(..n);
                    }
                }
            }

            if sess.host_eof && sess.to_guest.is_empty() && sock.may_send() {
                sock.close();
            }

            // Reap fully closed TCP sockets.
            if sock.state() == TcpState::Closed && !matches!(sess.host, HostTcpState::Connecting) {
                to_remove.push(key);
            }
        }

        for key in to_remove {
            if let Some(sess) = self.tcp_sessions.remove(&key) {
                self.sockets.remove(sess.handle);
            }
        }
    }

    fn pump_udp_sessions(&mut self) {
        let now = Instant::now();
        let mut buf = [0u8; 2048];
        let mut replies = Vec::new();

        for (&key, sess) in &mut self.udp_sessions {
            loop {
                match sess.socket.recv_from(&mut buf) {
                    Ok((n, src)) => {
                        sess.last_active = now;
                        let src_ip = match src {
                            std::net::SocketAddr::V4(v4) => v4.ip().octets(),
                            std::net::SocketAddr::V6(_) => continue,
                        };
                        let src_port = src.port();
                        replies.push((
                            sess.guest_mac,
                            src_ip,
                            src_port,
                            key.guest_ip,
                            key.guest_port,
                            buf[..n].to_vec(),
                        ));
                    }
                    Err(err) if err.kind() == ErrorKind::WouldBlock => break,
                    Err(_) => break,
                }
            }
        }

        for (dst_mac, src_ip, src_port, dst_ip, dst_port, data) in replies {
            self.send_udp(dst_mac, src_ip, src_port, dst_ip, dst_port, &data);
        }
        self.reap_udp_sessions(now);
    }

    fn reap_udp_sessions(&mut self, now: Instant) {
        self.udp_sessions
            .retain(|_, s| now.duration_since(s.last_active) < UDP_IDLE_TIMEOUT);
    }

    fn tick_tftp(&mut self) {
        let replies = if let Some(ref mut tftp) = self.tftp {
            if tftp.has_active_sessions() {
                tftp.tick(Instant::now())
            } else {
                Vec::new()
            }
        } else {
            Vec::new()
        };
        for r in replies {
            self.send_udp(
                r.dst_mac,
                self.config.gateway_ip,
                r.src_port,
                r.dst_ip,
                r.dst_port,
                &r.payload,
            );
        }
    }

    fn poll_smoltcp(&mut self) {
        let now = self.smol_now();
        let _ = self.iface.poll(now, &mut self.dev, &mut self.sockets);
    }

    fn send_udp(
        &mut self,
        dst_mac: [u8; 6],
        src_ip: [u8; 4],
        src_port: u16,
        dst_ip: [u8; 4],
        dst_port: u16,
        payload: &[u8],
    ) {
        let udp_repr = UdpRepr { src_port, dst_port };
        let src_addr = IpAddress::Ipv4(Ipv4Address::from_octets(src_ip));
        let dst_addr = IpAddress::Ipv4(Ipv4Address::from_octets(dst_ip));
        let mut udp_buf = vec![0u8; udp_repr.header_len() + payload.len()];
        let mut udp_pkt = UdpPacket::new_unchecked(&mut udp_buf);
        udp_repr.emit(
            &mut udp_pkt,
            &src_addr,
            &dst_addr,
            payload.len(),
            |b| b.copy_from_slice(payload),
            &ChecksumCapabilities::default(),
        );
        self.send_ipv4(dst_mac, src_ip, dst_ip, IpProtocol::Udp, &udp_buf);
    }

    fn send_ipv4(
        &mut self,
        dst_mac: [u8; 6],
        src_ip: [u8; 4],
        dst_ip: [u8; 4],
        proto: IpProtocol,
        payload: &[u8],
    ) {
        if payload.len() <= MAX_IPV4_FRAG_PAYLOAD {
            let ip_repr = Ipv4Repr {
                src_addr: Ipv4Address::from_octets(src_ip),
                dst_addr: Ipv4Address::from_octets(dst_ip),
                next_header: proto,
                payload_len: payload.len(),
                hop_limit: 64,
            };
            let total = 14 + ip_repr.buffer_len() + payload.len();
            let mut frame = vec![0u8; total];
            let mut eth = EthernetFrame::new_unchecked(&mut frame);
            EthernetRepr {
                src_addr: EthernetAddress(self.config.gateway_mac),
                dst_addr: EthernetAddress(dst_mac),
                ethertype: EthernetProtocol::Ipv4,
            }
            .emit(&mut eth);
            let mut ip_pkt = Ipv4Packet::new_unchecked(eth.payload_mut());
            ip_repr.emit(&mut ip_pkt, &ChecksumCapabilities::default());
            ip_pkt.payload_mut()[..payload.len()].copy_from_slice(payload);
            self.switch.deliver_from_uplink(&frame);
            return;
        }

        // RFC 791 IPv4 fragmentation for large UDP payloads (such as 4–8 KiB NFS READ replies).
        let ident = self.next_ip_id;
        self.next_ip_id = self.next_ip_id.wrapping_add(1).max(1);
        let mut offset = 0usize;
        while offset < payload.len() {
            let end = (offset + MAX_IPV4_FRAG_PAYLOAD).min(payload.len());
            let chunk = &payload[offset..end];
            let more_frags = end < payload.len();

            let ip_repr = Ipv4Repr {
                src_addr: Ipv4Address::from_octets(src_ip),
                dst_addr: Ipv4Address::from_octets(dst_ip),
                next_header: proto,
                payload_len: chunk.len(),
                hop_limit: 64,
            };
            let total = 14 + ip_repr.buffer_len() + chunk.len();
            let mut frame = vec![0u8; total];
            let mut eth = EthernetFrame::new_unchecked(&mut frame);
            EthernetRepr {
                src_addr: EthernetAddress(self.config.gateway_mac),
                dst_addr: EthernetAddress(dst_mac),
                ethertype: EthernetProtocol::Ipv4,
            }
            .emit(&mut eth);

            let ip_slice = eth.payload_mut();
            let mut ip_pkt = Ipv4Packet::new_unchecked(&mut *ip_slice);
            ip_repr.emit(&mut ip_pkt, &ChecksumCapabilities::ignored());
            ip_pkt.payload_mut()[..chunk.len()].copy_from_slice(chunk);

            // Patch IPv4 Identification (bytes 4..6) and Flags + Fragment Offset (bytes 6..8).
            let flags_frag =
                (if more_frags { 0x2000u16 } else { 0 }) | (((offset / 8) as u16) & 0x1FFF);
            ip_slice[4..6].copy_from_slice(&ident.to_be_bytes());
            ip_slice[6..8].copy_from_slice(&flags_frag.to_be_bytes());
            Ipv4Packet::new_unchecked(ip_slice).fill_checksum();

            self.switch.deliver_from_uplink(&frame);
            offset = end;
        }
    }

    fn next_wait(&self) -> Duration {
        if !self.tcp_sessions.is_empty() || !self.udp_sessions.is_empty() {
            Duration::from_millis(2)
        } else {
            Duration::from_millis(50)
        }
    }
}

fn run_nat_worker(
    switch: VirtualSwitch,
    config: NatConfig,
    rx: Receiver<NatCmd>,
    wake_tx: Sender<NatCmd>,
) {
    let mut router = NatRouter::new(switch, config, wake_tx);
    let dispatch_cmd = |router: &mut NatRouter, cmd: NatCmd| -> bool {
        match cmd {
            NatCmd::GuestFrame(frame) => {
                router.handle_guest_frame(frame);
                true
            }
            NatCmd::GatewayUdpReply(reply) => {
                router.send_udp(
                    reply.dst_mac,
                    router.config.gateway_ip,
                    reply.src_port,
                    reply.dst_ip,
                    reply.dst_port,
                    &reply.payload,
                );
                true
            }
            NatCmd::Shutdown => false,
        }
    };

    loop {
        let wait = router.next_wait();
        match rx.recv_timeout(wait) {
            Ok(cmd) => {
                if !dispatch_cmd(&mut router, cmd) {
                    return;
                }
                while let Ok(next) = rx.try_recv() {
                    if !dispatch_cmd(&mut router, next) {
                        return;
                    }
                }
            }
            Err(mpsc::RecvTimeoutError::Timeout) => {}
            Err(mpsc::RecvTimeoutError::Disconnected) => return,
        }

        router.drain_async_results();
        router.poll_smoltcp();
        router.pump_tcp_sessions();
        router.poll_smoltcp();
        router.pump_udp_sessions();
        router.tick_tftp();
    }
}

fn push_bootp_opt(resp: &mut Vec<u8>, code: u8, val: &[u8]) {
    if val.len() > usize::from(u8::MAX) {
        return;
    }
    resp.push(code);
    resp.push(val.len() as u8);
    resp.extend_from_slice(val);
}

fn write_bootp_cstr(field: &mut [u8], value: &[u8]) {
    if field.is_empty() {
        return;
    }
    let max_len = field.len() - 1;
    let n = value.len().min(max_len);
    field[..n].copy_from_slice(&value[..n]);
    field[n] = 0;
}

/// Resolves an RFC 1035 DNS query for IPv4 `A` records via the host OS resolver, falling back
/// to upstream UDP relay for non-`A` query types.
fn resolve_dns_query(query: &[u8]) -> Option<Vec<u8>> {
    if query.len() < 12 {
        return None;
    }
    let qdcount = u16::from_be_bytes([query[4], query[5]]);
    if qdcount < 1 {
        return None;
    }
    let (qname, q_end) = parse_dns_qname(query, 12)?;
    if q_end + 4 > query.len() {
        return None;
    }
    let qtype = u16::from_be_bytes([query[q_end], query[q_end + 1]]);
    let qclass = u16::from_be_bytes([query[q_end + 2], query[q_end + 3]]);

    // Fast host-resolver path for standard IN A queries (works behind corporate proxies/VPNs/hosts).
    if qtype == 1 && qclass == 1 {
        let addrs: Vec<Ipv4Addr> = (qname.as_str(), 0)
            .to_socket_addrs()
            .ok()
            .map(|iter| {
                let mut out = Vec::new();
                for sa in iter {
                    if let std::net::SocketAddr::V4(v4) = sa
                        && !out.contains(v4.ip())
                    {
                        out.push(*v4.ip());
                        if out.len() >= 8 {
                            break;
                        }
                    }
                }
                out
            })
            .unwrap_or_default();

        let question_slice = &query[12..q_end + 4];
        let mut resp = Vec::with_capacity(12 + question_slice.len() + addrs.len() * 16);
        resp.extend_from_slice(&query[0..2]); // Transaction ID
        let rd = query[2] & 0x01;
        let rcode = if addrs.is_empty() { 3u8 } else { 0u8 }; // NXDOMAIN vs NOERROR
        resp.push(0x81 | rd); // QR=1, RD copied
        resp.push(0x80 | rcode); // RA=1, RCODE
        resp.extend_from_slice(&1u16.to_be_bytes()); // QDCOUNT = 1
        resp.extend_from_slice(&(addrs.len() as u16).to_be_bytes()); // ANCOUNT
        resp.extend_from_slice(&0u16.to_be_bytes()); // NSCOUNT
        resp.extend_from_slice(&0u16.to_be_bytes()); // ARCOUNT
        resp.extend_from_slice(question_slice);

        for ip in addrs {
            resp.extend_from_slice(&[0xC0, 0x0C]); // Name pointer to offset 12
            resp.extend_from_slice(&1u16.to_be_bytes()); // TYPE A
            resp.extend_from_slice(&1u16.to_be_bytes()); // CLASS IN
            resp.extend_from_slice(&60u32.to_be_bytes()); // TTL 60s
            resp.extend_from_slice(&4u16.to_be_bytes()); // RDLENGTH 4
            resp.extend_from_slice(&ip.octets());
        }
        return Some(resp);
    }

    // Fallback for non-A record types: single-shot upstream UDP relay.
    let sock = UdpSocket::bind("0.0.0.0:0").ok()?;
    sock.set_read_timeout(Some(Duration::from_secs(2))).ok()?;
    sock.send_to(query, FALLBACK_UPSTREAM_DNS).ok()?;
    let mut buf = [0u8; 1500];
    let n = sock.recv(&mut buf).ok()?;
    Some(buf[..n].to_vec())
}

fn parse_dns_qname(pkt: &[u8], mut pos: usize) -> Option<(String, usize)> {
    let mut labels = Vec::new();
    let mut guard = 0usize;
    while pos < pkt.len() {
        let len = usize::from(pkt[pos]);
        pos += 1;
        if len == 0 {
            return Some((labels.join("."), pos));
        }
        if (len & 0xC0) != 0 || pos + len > pkt.len() {
            return None;
        }
        let label = std::str::from_utf8(&pkt[pos..pos + len]).ok()?;
        labels.push(label.to_owned());
        pos += len;
        guard += 1;
        if guard > 64 {
            return None;
        }
    }
    None
}

/// Ensures [`IpEndpoint`] stays linked for future NAT port-forwarding extensions.
#[allow(dead_code)]
fn _endpoint_v4(ip: [u8; 4], port: u16) -> IpEndpoint {
    IpEndpoint::new(IpAddress::Ipv4(Ipv4Address::from_octets(ip)), port)
}

#[cfg(test)]
mod tests {
    use std::net::TcpListener;

    use rustyppc_devices::net::NetBackend;
    use smoltcp::wire::ArpOperation;

    use super::*;
    use crate::net::switch::{SwitchConfig, SwitchId, SwitchMode};

    fn wait_for_frame(port: &mut dyn NetBackend, timeout: Duration) -> Option<Vec<u8>> {
        let deadline = Instant::now() + timeout;
        while Instant::now() < deadline {
            if let Some(f) = port.try_recv_frame() {
                return Some(f);
            }
            thread::sleep(Duration::from_millis(2));
        }
        None
    }

    #[test]
    fn nat_uplink_answers_arp_dhcp_icmp_and_proxies_tcp_to_loopback_server() {
        // Start a local host TCP echo server on 127.0.0.1.
        let listener = TcpListener::bind("127.0.0.1:0").unwrap();
        let server_port = listener.local_addr().unwrap().port();
        let server_thread = thread::spawn(move || {
            if let Ok((mut stream, _)) = listener.accept() {
                let mut buf = [0u8; 64];
                if let Ok(n) = stream.read(&mut buf) {
                    let _ = stream.write_all(&buf[..n]);
                }
            }
        });

        let cfg = NatConfig::default();
        let sw = VirtualSwitch::new(
            SwitchId("nat-test".to_owned()),
            SwitchConfig {
                name: "Test NAT".to_owned(),
                mode: SwitchMode::Nat(cfg.clone()),
            },
        );

        let mut port = sw.attach_port("guest");
        let guest_mac = [0x00, 0x05, 0x02, 0x11, 0x22, 0x33];

        // 1. ARP Request for gateway 10.0.2.1 returns gateway MAC.
        let arp_req = ArpRepr::EthernetIpv4 {
            operation: ArpOperation::Request,
            source_hardware_addr: EthernetAddress(guest_mac),
            source_protocol_addr: Ipv4Address::new(10, 0, 2, 10),
            target_hardware_addr: EthernetAddress([0; 6]),
            target_protocol_addr: Ipv4Address::from_octets(cfg.gateway_ip),
        };
        let mut arp_frame = vec![0u8; 14 + arp_req.buffer_len()];
        let mut eth = EthernetFrame::new_unchecked(&mut arp_frame);
        EthernetRepr {
            src_addr: EthernetAddress(guest_mac),
            dst_addr: EthernetAddress([0xFF; 6]),
            ethertype: EthernetProtocol::Arp,
        }
        .emit(&mut eth);
        arp_req.emit(&mut ArpPacket::new_unchecked(eth.payload_mut()));
        port.send_frame(&arp_frame);

        let reply = wait_for_frame(&mut port, Duration::from_secs(2)).expect("ARP reply");
        let eth_r = EthernetFrame::new_checked(&reply).unwrap();
        assert_eq!(eth_r.ethertype(), EthernetProtocol::Arp);
        assert_eq!(eth_r.src_addr().0, cfg.gateway_mac);

        // 2. DHCPDISCOVER returns DHCPOFFER assigning 10.0.2.10.
        let mut dhcp = vec![0u8; 260];
        dhcp[0] = 1; // BOOTREQUEST
        dhcp[1] = 1;
        dhcp[2] = 6;
        dhcp[4..8].copy_from_slice(&[0x12, 0x34, 0x56, 0x78]);
        dhcp[10..12].copy_from_slice(&0x8000u16.to_be_bytes());
        dhcp[28..34].copy_from_slice(&guest_mac);
        dhcp[236..240].copy_from_slice(&DHCP_MAGIC_COOKIE);
        dhcp[240..243].copy_from_slice(&[53, 1, 1]); // Option 53 = DISCOVER
        dhcp[243] = 255;

        let udp_repr = UdpRepr {
            src_port: 68,
            dst_port: 67,
        };
        let mut udp_buf = vec![0u8; udp_repr.header_len() + dhcp.len()];
        udp_repr.emit(
            &mut UdpPacket::new_unchecked(&mut udp_buf),
            &IpAddress::Ipv4(Ipv4Address::UNSPECIFIED),
            &IpAddress::Ipv4(Ipv4Address::BROADCAST),
            dhcp.len(),
            |b| b.copy_from_slice(&dhcp),
            &ChecksumCapabilities::default(),
        );
        let ip_repr = Ipv4Repr {
            src_addr: Ipv4Address::UNSPECIFIED,
            dst_addr: Ipv4Address::BROADCAST,
            next_header: IpProtocol::Udp,
            payload_len: udp_buf.len(),
            hop_limit: 64,
        };
        let mut dhcp_frame = vec![0u8; 14 + ip_repr.buffer_len() + udp_buf.len()];
        let mut eth_d = EthernetFrame::new_unchecked(&mut dhcp_frame);
        EthernetRepr {
            src_addr: EthernetAddress(guest_mac),
            dst_addr: EthernetAddress([0xFF; 6]),
            ethertype: EthernetProtocol::Ipv4,
        }
        .emit(&mut eth_d);
        let mut ip_d = Ipv4Packet::new_unchecked(eth_d.payload_mut());
        ip_repr.emit(&mut ip_d, &ChecksumCapabilities::default());
        ip_d.payload_mut()[..udp_buf.len()].copy_from_slice(&udp_buf);
        port.send_frame(&dhcp_frame);

        let offer_frame = wait_for_frame(&mut port, Duration::from_secs(2)).expect("DHCP offer");
        let offer_eth = EthernetFrame::new_checked(&offer_frame).unwrap();
        let offer_ip = Ipv4Packet::new_checked(offer_eth.payload()).unwrap();
        let offer_udp = UdpPacket::new_checked(offer_ip.payload()).unwrap();
        assert_eq!(offer_udp.src_port(), 67);
        assert_eq!(offer_udp.dst_port(), 68);
        assert_eq!(&offer_udp.payload()[16..20], &[10, 0, 2, 10]); // yiaddr

        // 2b. ARP Duplicate Address Detection (DAD) probe for leased IP 10.0.2.10 must NOT be answered.
        let mut dad_frame = vec![0u8; 42];
        let mut eth_dad = EthernetFrame::new_unchecked(&mut dad_frame);
        EthernetRepr {
            src_addr: EthernetAddress(guest_mac),
            dst_addr: EthernetAddress([0xFF; 6]),
            ethertype: EthernetProtocol::Arp,
        }
        .emit(&mut eth_dad);
        ArpRepr::EthernetIpv4 {
            operation: ArpOperation::Request,
            source_hardware_addr: EthernetAddress(guest_mac),
            source_protocol_addr: Ipv4Address::UNSPECIFIED,
            target_hardware_addr: EthernetAddress([0; 6]),
            target_protocol_addr: Ipv4Address::new(10, 0, 2, 10),
        }
        .emit(&mut ArpPacket::new_unchecked(eth_dad.payload_mut()));
        port.send_frame(&dad_frame);
        assert!(
            wait_for_frame(&mut port, Duration::from_millis(80)).is_none(),
            "NAT gateway must not answer ARP DAD probe for a guest IP"
        );

        // 3. ICMP Echo Request to gateway returns Echo Reply.
        let ping_repr = Icmpv4Repr::EchoRequest {
            ident: 0x4242,
            seq_no: 7,
            data: b"rustyppc",
        };
        let mut ping_buf = vec![0u8; ping_repr.buffer_len()];
        ping_repr.emit(
            &mut Icmpv4Packet::new_unchecked(&mut ping_buf),
            &ChecksumCapabilities::default(),
        );
        let ping_ip = Ipv4Repr {
            src_addr: Ipv4Address::new(10, 0, 2, 10),
            dst_addr: Ipv4Address::from_octets(cfg.gateway_ip),
            next_header: IpProtocol::Icmp,
            payload_len: ping_buf.len(),
            hop_limit: 64,
        };
        let mut ping_frame = vec![0u8; 14 + ping_ip.buffer_len() + ping_buf.len()];
        let mut eth_p = EthernetFrame::new_unchecked(&mut ping_frame);
        EthernetRepr {
            src_addr: EthernetAddress(guest_mac),
            dst_addr: EthernetAddress(cfg.gateway_mac),
            ethertype: EthernetProtocol::Ipv4,
        }
        .emit(&mut eth_p);
        let mut ip_p = Ipv4Packet::new_unchecked(eth_p.payload_mut());
        ping_ip.emit(&mut ip_p, &ChecksumCapabilities::default());
        ip_p.payload_mut()[..ping_buf.len()].copy_from_slice(&ping_buf);
        port.send_frame(&ping_frame);

        let pong_frame = wait_for_frame(&mut port, Duration::from_secs(2)).expect("ICMP reply");
        let pong_eth = EthernetFrame::new_checked(&pong_frame).unwrap();
        let pong_ip = Ipv4Packet::new_checked(pong_eth.payload()).unwrap();
        let pong_icmp = Icmpv4Packet::new_checked(pong_ip.payload()).unwrap();
        assert_eq!(pong_icmp.msg_type(), Icmpv4Message::EchoReply);
        assert_eq!(pong_icmp.echo_ident(), 0x4242);
        assert_eq!(pong_icmp.data(), b"rustyppc");

        // 4. Full TCP proxy test: drive a real guest smoltcp TCP client over `port` -> 127.0.0.1:server_port!
        struct PortDev<'a>(&'a mut crate::net::switch::SwitchPort);
        impl Device for PortDev<'_> {
            type RxToken<'a>
                = MemRxToken
            where
                Self: 'a;
            type TxToken<'a>
                = PortTx<'a>
            where
                Self: 'a;
            fn receive(
                &mut self,
                _ts: SmolInstant,
            ) -> Option<(Self::RxToken<'_>, Self::TxToken<'_>)> {
                let f = self.0.try_recv_frame()?;
                Some((MemRxToken(f), PortTx(self.0)))
            }
            fn transmit(&mut self, _ts: SmolInstant) -> Option<Self::TxToken<'_>> {
                Some(PortTx(self.0))
            }
            fn capabilities(&self) -> DeviceCapabilities {
                let mut c = DeviceCapabilities::default();
                c.medium = Medium::Ethernet;
                c.max_transmission_unit = 1514;
                c
            }
        }
        struct PortTx<'a>(&'a mut crate::net::switch::SwitchPort);
        impl TxToken for PortTx<'_> {
            fn consume<R, F>(self, len: usize, f: F) -> R
            where
                F: FnOnce(&mut [u8]) -> R,
            {
                let mut b = vec![0u8; len];
                let r = f(&mut b);
                self.0.send_frame(&b);
                r
            }
        }

        let start = Instant::now();
        let mut gdev = PortDev(&mut port);
        let mut giface = Interface::new(
            IfaceConfig::new(HardwareAddress::Ethernet(EthernetAddress(guest_mac))),
            &mut gdev,
            SmolInstant::from_millis(0),
        );
        giface.update_ip_addrs(|a| {
            let _ = a.push(IpCidr::new(IpAddress::v4(10, 0, 2, 10), 24));
        });
        giface
            .routes_mut()
            .add_default_ipv4_route(Ipv4Address::from_octets(cfg.gateway_ip))
            .unwrap();

        let mut gsockets = SocketSet::new(Vec::new());
        let gsock = TcpSocket::new(
            tcp::SocketBuffer::new(vec![0u8; 4096]),
            tcp::SocketBuffer::new(vec![0u8; 4096]),
        );
        let gh = gsockets.add(gsock);
        gsockets
            .get_mut::<TcpSocket>(gh)
            .connect(
                giface.context(),
                (Ipv4Address::new(127, 0, 0, 1), server_port),
                40000,
            )
            .unwrap();

        let mut sent = false;
        let mut echoed = Vec::new();
        let deadline = Instant::now() + Duration::from_secs(5);
        while Instant::now() < deadline && echoed.len() < 12 {
            let now = SmolInstant::from_millis(start.elapsed().as_millis() as i64);
            giface.poll(now, &mut gdev, &mut gsockets);
            let s = gsockets.get_mut::<TcpSocket>(gh);
            if !sent && s.can_send() {
                s.send_slice(b"HELLO-NAT-OK").unwrap();
                sent = true;
            }
            if s.can_recv() {
                let mut buf = [0u8; 64];
                if let Ok(n) = s.recv_slice(&mut buf) {
                    echoed.extend_from_slice(&buf[..n]);
                }
            }
            thread::sleep(Duration::from_millis(2));
        }
        assert_eq!(echoed, b"HELLO-NAT-OK");

        // Detach uplink cleanly before joining echo server thread.
        sw.set_uplink(None);
        let _ = server_thread.join();
    }

    fn build_udp_eth_frame(
        src_mac: [u8; 6],
        dst_mac: [u8; 6],
        src_ip: [u8; 4],
        dst_ip: [u8; 4],
        src_port: u16,
        dst_port: u16,
        payload: &[u8],
    ) -> Vec<u8> {
        let udp_repr = UdpRepr { src_port, dst_port };
        let mut udp_buf = vec![0u8; udp_repr.header_len() + payload.len()];
        udp_repr.emit(
            &mut UdpPacket::new_unchecked(&mut udp_buf),
            &IpAddress::Ipv4(Ipv4Address::from_octets(src_ip)),
            &IpAddress::Ipv4(Ipv4Address::from_octets(dst_ip)),
            payload.len(),
            |b| b.copy_from_slice(payload),
            &ChecksumCapabilities::default(),
        );
        let ip_repr = Ipv4Repr {
            src_addr: Ipv4Address::from_octets(src_ip),
            dst_addr: Ipv4Address::from_octets(dst_ip),
            next_header: IpProtocol::Udp,
            payload_len: udp_buf.len(),
            hop_limit: 64,
        };
        let mut frame = vec![0u8; 14 + ip_repr.buffer_len() + udp_buf.len()];
        let mut eth = EthernetFrame::new_unchecked(&mut frame);
        EthernetRepr {
            src_addr: EthernetAddress(src_mac),
            dst_addr: EthernetAddress(dst_mac),
            ethertype: EthernetProtocol::Ipv4,
        }
        .emit(&mut eth);
        let mut ip = Ipv4Packet::new_unchecked(eth.payload_mut());
        ip_repr.emit(&mut ip, &ChecksumCapabilities::default());
        ip.payload_mut()[..udp_buf.len()].copy_from_slice(&udp_buf);
        frame
    }

    #[test]
    fn nat_uplink_serves_pure_bootp_and_tftp_netboot_flow() {
        let tftp_dir =
            std::env::temp_dir().join(format!("rustyppc-nat-netboot-{}", std::process::id()));
        let _ = std::fs::remove_dir_all(&tftp_dir);
        std::fs::create_dir_all(&tftp_dir).unwrap();
        let expected_file: Vec<u8> = (0..700u32).map(|i| ((i * 7 + 3) & 0xFF) as u8).collect();
        std::fs::write(tftp_dir.join("ofwboot.xcf"), &expected_file).unwrap();

        let cfg = NatConfig {
            netboot: NetbootConfig {
                tftp_root: Some(tftp_dir.clone()),
                boot_file: Some("ofwboot.xcf".to_owned()),
                nfs_root: None,
                nfs_export_path: None,
            },
            ..NatConfig::default()
        };
        let sw = VirtualSwitch::new(
            SwitchId("netboot-test".to_owned()),
            SwitchConfig::nat("Netboot NAT", cfg.clone()),
        );
        let mut port = sw.attach_port("ofw");
        let guest_mac = [0x00, 0x05, 0x02, 0x44, 0x55, 0x66];

        // 1. Pure RFC 951 BOOTP request (no Option 53, zero vendor area, flags = 0 unicast).
        let mut bootp = vec![0u8; 300];
        bootp[0] = 1; // BOOTREQUEST
        bootp[1] = 1; // Ethernet
        bootp[2] = 6; // HLEN
        bootp[4..8].copy_from_slice(&[0xCA, 0xFE, 0xBA, 0xBE]);
        bootp[28..34].copy_from_slice(&guest_mac);
        port.send_frame(&build_udp_eth_frame(
            guest_mac,
            [0xFF; 6],
            [0, 0, 0, 0],
            [255, 255, 255, 255],
            68,
            67,
            &bootp,
        ));

        let reply_frame = wait_for_frame(&mut port, Duration::from_secs(2)).expect("BOOTREPLY");
        let eth = EthernetFrame::new_checked(&reply_frame).unwrap();
        assert_eq!(eth.dst_addr().0, guest_mac);
        let ip = Ipv4Packet::new_checked(eth.payload()).unwrap();
        let udp = UdpPacket::new_checked(ip.payload()).unwrap();
        let p = udp.payload();
        assert_eq!(p[0], 2); // BOOTREPLY
        assert_eq!(&p[4..8], &[0xCA, 0xFE, 0xBA, 0xBE]);
        assert_eq!(&p[16..20], &[10, 0, 2, 10]); // yiaddr
        assert_eq!(&p[20..24], &cfg.gateway_ip); // siaddr
        assert_eq!(&p[44..52], b"rustyppc"); // sname
        assert_eq!(&p[108..119], b"ofwboot.xcf"); // default boot_file
        assert_eq!(&p[236..240], &DHCP_MAGIC_COOKIE);
        // Verify Option 53 (DHCP message type) is NOT emitted for pure BOOTP.
        let mut idx = 240;
        while idx < p.len() && p[idx] != 255 {
            assert_ne!(
                p[idx], 53,
                "pure BOOTP reply must not include DHCP Option 53"
            );
            let len = usize::from(p[idx + 1]);
            idx += 2 + len;
        }

        // 2. Pure BOOTP request with explicit client filename preserves it.
        bootp[108..118].copy_from_slice(b"custom.xcf");
        port.send_frame(&build_udp_eth_frame(
            guest_mac,
            [0xFF; 6],
            [0, 0, 0, 0],
            [255, 255, 255, 255],
            68,
            67,
            &bootp,
        ));
        let reply2 = wait_for_frame(&mut port, Duration::from_secs(2)).expect("BOOTREPLY 2");
        let eth2 = EthernetFrame::new_checked(&reply2).unwrap();
        let ip2 = Ipv4Packet::new_checked(eth2.payload()).unwrap();
        let udp2 = UdpPacket::new_checked(ip2.payload()).unwrap();
        assert_eq!(&udp2.payload()[108..118], b"custom.xcf");

        // 3. Plain RFC 1350 TFTP download of `ofwboot.xcf` (700 bytes -> 512 + 188).
        let mut rrq = vec![0, 1];
        rrq.extend_from_slice(b"ofwboot.xcf\0octet\0");
        port.send_frame(&build_udp_eth_frame(
            guest_mac,
            cfg.gateway_mac,
            [10, 0, 2, 10],
            cfg.gateway_ip,
            4001,
            69,
            &rrq,
        ));

        let d1_frame = wait_for_frame(&mut port, Duration::from_secs(2)).expect("TFTP DATA #1");
        let d1_eth = EthernetFrame::new_checked(&d1_frame).unwrap();
        let d1_ip = Ipv4Packet::new_checked(d1_eth.payload()).unwrap();
        let d1_udp = UdpPacket::new_checked(d1_ip.payload()).unwrap();
        let server_tid = d1_udp.src_port();
        assert_ne!(server_tid, 69);
        assert_eq!(&d1_udp.payload()[0..4], &[0, 3, 0, 1]);
        let mut received = d1_udp.payload()[4..].to_vec();

        // Send ACK #1 to server TID -> receive final DATA #2.
        port.send_frame(&build_udp_eth_frame(
            guest_mac,
            cfg.gateway_mac,
            [10, 0, 2, 10],
            cfg.gateway_ip,
            4001,
            server_tid,
            &[0, 4, 0, 1],
        ));
        let d2_frame = wait_for_frame(&mut port, Duration::from_secs(2)).expect("TFTP DATA #2");
        let d2_eth = EthernetFrame::new_checked(&d2_frame).unwrap();
        let d2_ip = Ipv4Packet::new_checked(d2_eth.payload()).unwrap();
        let d2_udp = UdpPacket::new_checked(d2_ip.payload()).unwrap();
        assert_eq!(d2_udp.src_port(), server_tid);
        assert_eq!(&d2_udp.payload()[0..4], &[0, 3, 0, 2]);
        received.extend_from_slice(&d2_udp.payload()[4..]);
        assert_eq!(received, expected_file);

        // Final ACK #2 closes the session.
        port.send_frame(&build_udp_eth_frame(
            guest_mac,
            cfg.gateway_mac,
            [10, 0, 2, 10],
            cfg.gateway_ip,
            4001,
            server_tid,
            &[0, 4, 0, 2],
        ));

        sw.set_uplink(None);
        let _ = std::fs::remove_dir_all(&tftp_dir);
    }

    fn recv_reassembled_udp(
        port: &mut dyn NetBackend,
        timeout: Duration,
    ) -> (u16, u16, Vec<u8>, usize) {
        let mut fragments: BTreeMap<usize, Vec<u8>> = BTreeMap::new();
        let mut total_len: Option<usize> = None;
        let mut count = 0usize;
        let deadline = Instant::now() + timeout;

        while Instant::now() < deadline {
            let Some(frame) = wait_for_frame(port, Duration::from_millis(200)) else {
                continue;
            };
            assert!(
                frame.len() <= 1514,
                "Ethernet frame exceeded MTU: {}",
                frame.len()
            );
            let eth = EthernetFrame::new_checked(&frame).unwrap();
            if eth.ethertype() != EthernetProtocol::Ipv4 {
                continue;
            }
            let ip_raw = eth.payload();
            let ip = Ipv4Packet::new_checked(ip_raw).unwrap();
            assert!(ip.verify_checksum());
            let flags_frag = u16::from_be_bytes([ip_raw[6], ip_raw[7]]);
            let more_frags = (flags_frag & 0x2000) != 0;
            let offset = usize::from(flags_frag & 0x1FFF) * 8;
            let chunk = ip.payload().to_vec();
            count += 1;
            if !more_frags {
                total_len = Some(offset + chunk.len());
            }
            fragments.insert(offset, chunk);

            if let Some(total) = total_len {
                let mut cursor = 0usize;
                for (&off, ch) in &fragments {
                    if off > cursor {
                        break;
                    }
                    cursor = cursor.max(off + ch.len());
                }
                if cursor >= total {
                    let mut assembled = vec![0u8; total];
                    for (off, ch) in fragments {
                        assembled[off..off + ch.len()].copy_from_slice(&ch);
                    }
                    let udp = UdpPacket::new_checked(&assembled).unwrap();
                    return (
                        udp.src_port(),
                        udp.dst_port(),
                        udp.payload().to_vec(),
                        count,
                    );
                }
            }
        }
        panic!("timed out waiting for reassembled UDP datagram");
    }

    #[test]
    fn nat_uplink_serves_bootp_root_path_and_fragmented_nfs_v2_read() {
        use crate::net::nfs::xdr::{XdrReader, XdrWriter};

        let nfs_dir = std::env::temp_dir().join(format!("rustyppc-nat-nfs-{}", std::process::id()));
        let _ = std::fs::remove_dir_all(&nfs_dir);
        std::fs::create_dir_all(&nfs_dir).unwrap();
        let expected_kernel: Vec<u8> = (0..6000u32).map(|i| ((i * 29 + 11) & 0xFF) as u8).collect();
        std::fs::write(nfs_dir.join("netbsd"), &expected_kernel).unwrap();

        let cfg = NatConfig {
            netboot: NetbootConfig {
                tftp_root: None,
                boot_file: Some("ofwboot.xcf".to_owned()),
                nfs_root: Some(nfs_dir.clone()),
                nfs_export_path: Some("/export".to_owned()),
            },
            ..NatConfig::default()
        };
        let sw = VirtualSwitch::new(
            SwitchId("nfs-test".to_owned()),
            SwitchConfig::nat("NFS NAT", cfg.clone()),
        );
        let mut port = sw.attach_port("ofw");
        let guest_mac = [0x00, 0x05, 0x02, 0x77, 0x88, 0x99];

        // 1. Pure BOOTP reply advertises Option 17 (`root-path` = "/export").
        let mut bootp = vec![0u8; 300];
        bootp[0] = 1;
        bootp[1] = 1;
        bootp[2] = 6;
        bootp[4..8].copy_from_slice(&[0x11, 0x22, 0x33, 0x44]);
        bootp[28..34].copy_from_slice(&guest_mac);
        port.send_frame(&build_udp_eth_frame(
            guest_mac,
            [0xFF; 6],
            [0, 0, 0, 0],
            [255, 255, 255, 255],
            68,
            67,
            &bootp,
        ));
        let (_, _, bootp_rep, frags) = recv_reassembled_udp(&mut port, Duration::from_secs(2));
        assert_eq!(frags, 1);
        let mut root_path_opt = None;
        let mut idx = 240;
        while idx < bootp_rep.len() && bootp_rep[idx] != 255 {
            let code = bootp_rep[idx];
            let len = usize::from(bootp_rep[idx + 1]);
            if code == 17 {
                root_path_opt = Some(
                    std::str::from_utf8(&bootp_rep[idx + 2..idx + 2 + len])
                        .unwrap()
                        .to_owned(),
                );
            }
            idx += 2 + len;
        }
        assert_eq!(root_path_opt.as_deref(), Some("/export"));

        let build_rpc = |xid: u32, prog: u32, vers: u32, proc: u32, body: &[u8]| {
            let mut w = XdrWriter::with_capacity(64 + body.len());
            w.write_u32(xid);
            w.write_u32(0); // CALL
            w.write_u32(2); // RPC v2
            w.write_u32(prog);
            w.write_u32(vers);
            w.write_u32(proc);
            w.write_u32(0);
            w.write_u32(0);
            w.write_u32(0);
            w.write_u32(0);
            let mut out = w.into_vec();
            out.extend_from_slice(body);
            out
        };

        // 2. Fragmented RX test: send Portmap GETPORT for MOUNT v1 split across 2 IPv4 fragments.
        let mut gp = XdrWriter::with_capacity(16);
        gp.write_u32(100_005); // MOUNT
        gp.write_u32(1); // v1
        gp.write_u32(17); // UDP
        gp.write_u32(0);
        let gp_rpc = build_rpc(1, 100_000, 2, 3, &gp.into_vec());
        let udp_repr = UdpRepr {
            src_port: 900,
            dst_port: 111,
        };
        let mut udp_buf = vec![0u8; udp_repr.header_len() + gp_rpc.len()];
        udp_repr.emit(
            &mut UdpPacket::new_unchecked(&mut udp_buf),
            &IpAddress::Ipv4(Ipv4Address::new(10, 0, 2, 10)),
            &IpAddress::Ipv4(Ipv4Address::from_octets(cfg.gateway_ip)),
            gp_rpc.len(),
            |b| b.copy_from_slice(&gp_rpc),
            &ChecksumCapabilities::default(),
        );
        // Split UDP datagram at 24-byte (8-byte aligned) boundary.
        for (frag_idx, (off, chunk, mf)) in [
            (0usize, &udp_buf[..24], true),
            (24usize, &udp_buf[24..], false),
        ]
        .into_iter()
        .enumerate()
        {
            let _ = frag_idx;
            let ip_repr = Ipv4Repr {
                src_addr: Ipv4Address::new(10, 0, 2, 10),
                dst_addr: Ipv4Address::from_octets(cfg.gateway_ip),
                next_header: IpProtocol::Udp,
                payload_len: chunk.len(),
                hop_limit: 64,
            };
            let mut frame = vec![0u8; 14 + ip_repr.buffer_len() + chunk.len()];
            let mut eth = EthernetFrame::new_unchecked(&mut frame);
            EthernetRepr {
                src_addr: EthernetAddress(guest_mac),
                dst_addr: EthernetAddress(cfg.gateway_mac),
                ethertype: EthernetProtocol::Ipv4,
            }
            .emit(&mut eth);
            let ip_slice = eth.payload_mut();
            let mut ip_pkt = Ipv4Packet::new_unchecked(&mut *ip_slice);
            ip_repr.emit(&mut ip_pkt, &ChecksumCapabilities::ignored());
            ip_pkt.payload_mut()[..chunk.len()].copy_from_slice(chunk);
            ip_slice[4..6].copy_from_slice(&0x7777u16.to_be_bytes());
            let ff = (if mf { 0x2000u16 } else { 0 }) | ((off / 8) as u16);
            ip_slice[6..8].copy_from_slice(&ff.to_be_bytes());
            Ipv4Packet::new_unchecked(ip_slice).fill_checksum();
            port.send_frame(&frame);
        }

        let (sport, dport, gp_rep, _) = recv_reassembled_udp(&mut port, Duration::from_secs(2));
        assert_eq!((sport, dport), (111, 900));
        let mut r = XdrReader::new(&gp_rep);
        assert_eq!(r.read_u32().unwrap(), 1);
        assert_eq!(r.read_u32().unwrap(), 1); // REPLY
        assert_eq!(r.read_u32().unwrap(), 0); // ACCEPTED
        r.skip_auth().unwrap();
        assert_eq!(r.read_u32().unwrap(), 0); // SUCCESS
        let mount_port = r.read_u32().unwrap() as u16;
        assert_eq!(mount_port, 2050);

        // 3. MOUNT v1 MNT "/export"
        let mut mnt = XdrWriter::with_capacity(32);
        mnt.write_string("/export");
        port.send_frame(&build_udp_eth_frame(
            guest_mac,
            cfg.gateway_mac,
            [10, 0, 2, 10],
            cfg.gateway_ip,
            901,
            mount_port,
            &build_rpc(2, 100_005, 1, 1, &mnt.into_vec()),
        ));
        let (_, _, mnt_rep, _) = recv_reassembled_udp(&mut port, Duration::from_secs(2));
        let mut r = XdrReader::new(&mnt_rep);
        for _ in 0..5 {
            let _ = r.read_u32().unwrap();
        }
        assert_eq!(r.read_u32().unwrap(), 0); // SUCCESS
        assert_eq!(r.read_u32().unwrap(), 0); // MNT OK
        let root_fh = r.read_fixed_opaque(32).unwrap().to_vec();

        // 4. NFSv2 LOOKUP "netbsd"
        let mut lu = XdrWriter::with_capacity(64);
        lu.write_fixed_opaque(&root_fh);
        lu.write_string("netbsd");
        port.send_frame(&build_udp_eth_frame(
            guest_mac,
            cfg.gateway_mac,
            [10, 0, 2, 10],
            cfg.gateway_ip,
            902,
            2049,
            &build_rpc(3, 100_003, 2, 4, &lu.into_vec()),
        ));
        let (_, _, lu_rep, _) = recv_reassembled_udp(&mut port, Duration::from_secs(2));
        let mut r = XdrReader::new(&lu_rep);
        for _ in 0..5 {
            let _ = r.read_u32().unwrap();
        }
        assert_eq!(r.read_u32().unwrap(), 0);
        assert_eq!(r.read_u32().unwrap(), 0);
        let file_fh = r.read_fixed_opaque(32).unwrap().to_vec();

        // 5. NFSv2 READ 6000 bytes -> exercises multi-fragment IPv4 TX!
        let mut rd = XdrWriter::with_capacity(64);
        rd.write_fixed_opaque(&file_fh);
        rd.write_u32(0);
        rd.write_u32(8192);
        rd.write_u32(0);
        port.send_frame(&build_udp_eth_frame(
            guest_mac,
            cfg.gateway_mac,
            [10, 0, 2, 10],
            cfg.gateway_ip,
            903,
            2049,
            &build_rpc(4, 100_003, 2, 6, &rd.into_vec()),
        ));
        let (sport, dport, rd_rep, frag_count) =
            recv_reassembled_udp(&mut port, Duration::from_secs(2));
        assert_eq!((sport, dport), (2049, 903));
        assert!(
            frag_count >= 5,
            "6000-byte NFS READ must fragment across >=5 Ethernet frames, got {frag_count}"
        );
        let mut r = XdrReader::new(&rd_rep);
        for _ in 0..5 {
            let _ = r.read_u32().unwrap();
        }
        assert_eq!(r.read_u32().unwrap(), 0);
        assert_eq!(r.read_u32().unwrap(), 0);
        let _fattr = r.read_fixed_opaque(68).unwrap();
        assert_eq!(r.read_opaque().unwrap(), expected_kernel.as_slice());

        sw.set_uplink(None);
        let _ = std::fs::remove_dir_all(&nfs_dir);
    }
}
