//! Layer 2 learning virtual switch ([`VirtualSwitch`]) and guest port adapter ([`SwitchPort`]).

use std::collections::{BTreeMap, VecDeque};
use std::fmt;
use std::path::{Path, PathBuf};
use std::sync::atomic::{AtomicBool, Ordering};
use std::sync::{Arc, Mutex};
use std::time::{Duration, Instant};

use rustyppc_devices::net::NetBackend;

use crate::net::nat::{NatConfig, NatUplink};
use crate::net::pcap::PcapWriter;

/// Maximum queued inbound Ethernet frames buffered per switch port before head-dropping.
const MAX_PORT_RX_QUEUE: usize = 512;
/// Standard IEEE 802.1D MAC forwarding-database aging interval (300 seconds).
const FDB_AGING_WINDOW: Duration = Duration::from_secs(300);
/// Maximum number of MAC entries retained in one switch forwarding table.
const MAX_FDB_ENTRIES: usize = 1024;
/// Minimum valid Ethernet header length (dst MAC + src MAC + `EtherType`).
const ETHER_HEADER_LEN: usize = 14;

/// Stable name identifying a [`VirtualSwitch`] inside a [`crate::manager::Vmm`] instance.
#[derive(Debug, Clone, PartialEq, Eq, PartialOrd, Ord, Hash)]
pub struct SwitchId(pub String);

impl fmt::Display for SwitchId {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        f.write_str(&self.0)
    }
}

/// Unique port handle allocated when attaching a guest NIC to a [`VirtualSwitch`].
#[derive(Debug, Clone, Copy, PartialEq, Eq, PartialOrd, Ord, Hash)]
pub struct PortId(pub u64);

impl fmt::Display for PortId {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        write!(f, "port-{}", self.0)
    }
}

/// Operating mode of a [`VirtualSwitch`].
#[derive(Debug, Clone, PartialEq, Eq)]
pub enum SwitchMode {
    /// Isolated Layer 2 switch forwarding frames strictly among attached VM ports.
    Internal,
    /// Layer 2 switch with a built-in user-space NAT gateway uplink (ARP/DHCP/ICMP/DNS/TCP/UDP).
    Nat(NatConfig),
}

/// Configuration supplied when creating a [`VirtualSwitch`].
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct SwitchConfig {
    pub name: String,
    pub mode: SwitchMode,
}

impl SwitchConfig {
    pub fn internal(name: impl Into<String>) -> Self {
        Self {
            name: name.into(),
            mode: SwitchMode::Internal,
        }
    }

    pub fn nat(name: impl Into<String>, config: NatConfig) -> Self {
        Self {
            name: name.into(),
            mode: SwitchMode::Nat(config),
        }
    }
}

/// Optional Layer 2 uplink port (such as a user-space NAT router or host bridge) attached to a switch.
pub trait SwitchUplink: Send {
    /// Delivers a frame forwarded by the virtual switch to the uplink port.
    fn on_switch_frame(&mut self, frame: &[u8]);
}

/// Read-only snapshot of one port attached to a [`VirtualSwitch`].
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct SwitchPortInfo {
    pub port_id: PortId,
    pub label: String,
    pub link_up: bool,
    pub rx_queued: usize,
    pub tx_frames: u64,
    pub rx_frames: u64,
}

/// One learned entry in a switch's Layer 2 forwarding database (FDB).
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct FdbEntry {
    pub mac: [u8; 6],
    pub port_id: PortId,
}

/// Read-only status summary returned by [`VirtualSwitch::info`].
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct SwitchInfo {
    pub id: SwitchId,
    pub name: String,
    pub mode: SwitchMode,
    pub ports: Vec<SwitchPortInfo>,
    pub fdb: Vec<FdbEntry>,
    pub total_frames: u64,
    pub total_bytes: u64,
    pub pcap_path: Option<PathBuf>,
}

struct PortSlot {
    label: String,
    link_up: Arc<AtomicBool>,
    rx_queue: Arc<Mutex<VecDeque<Vec<u8>>>>,
    rx_notify: Arc<Mutex<Option<Arc<AtomicBool>>>>,
    tx_frames: u64,
    rx_frames: u64,
}

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
enum FdbTarget {
    Port(PortId),
    Uplink,
}

struct FdbRecord {
    target: FdbTarget,
    last_seen: Instant,
}

struct SwitchState {
    config: SwitchConfig,
    next_port_id: u64,
    ports: BTreeMap<PortId, PortSlot>,
    fdb: BTreeMap<[u8; 6], FdbRecord>,
    uplink: Option<Box<dyn SwitchUplink>>,
    pcap: Option<PcapWriter>,
    total_frames: u64,
    total_bytes: u64,
}

struct SwitchCore {
    id: SwitchId,
    state: Mutex<SwitchState>,
}

impl SwitchCore {
    fn deliver_to_port(slot: &mut PortSlot, frame: &[u8]) {
        if !slot.link_up.load(Ordering::Acquire) {
            return;
        }
        let mut q = slot.rx_queue.lock().unwrap();
        if q.len() >= MAX_PORT_RX_QUEUE {
            q.pop_front();
        }
        q.push_back(frame.to_vec());
        drop(q);
        slot.rx_frames = slot.rx_frames.saturating_add(1);
        if let Some(ref flag) = *slot.rx_notify.lock().unwrap() {
            flag.store(true, Ordering::Release);
        }
    }

    fn forward_frame(&self, src_port: Option<PortId>, frame: &[u8]) {
        if frame.len() < ETHER_HEADER_LEN {
            return;
        }
        let dst: [u8; 6] = frame[0..6].try_into().unwrap();
        let src: [u8; 6] = frame[6..12].try_into().unwrap();
        let now = Instant::now();

        let mut st = self.state.lock().unwrap();
        st.total_frames = st.total_frames.saturating_add(1);
        st.total_bytes = st.total_bytes.saturating_add(frame.len() as u64);

        if let Some(ref mut pcap) = st.pcap {
            let _ = pcap.write_packet(frame);
        }

        let src_target = match src_port {
            Some(pid) => {
                if let Some(slot) = st.ports.get_mut(&pid) {
                    slot.tx_frames = slot.tx_frames.saturating_add(1);
                }
                FdbTarget::Port(pid)
            }
            None => FdbTarget::Uplink,
        };

        // Learn non-multicast source MAC addresses (both guest ports and uplink gateway).
        if (src[0] & 0x01) == 0 {
            if st.fdb.len() >= MAX_FDB_ENTRIES && !st.fdb.contains_key(&src) {
                st.fdb
                    .retain(|_, rec| now.duration_since(rec.last_seen) < FDB_AGING_WINDOW);
            }
            if st.fdb.len() < MAX_FDB_ENTRIES || st.fdb.contains_key(&src) {
                st.fdb.insert(
                    src,
                    FdbRecord {
                        target: src_target,
                        last_seen: now,
                    },
                );
            }
        }

        let is_group = (dst[0] & 0x01) != 0;
        let learned_target = if is_group {
            None
        } else {
            st.fdb
                .get(&dst)
                .filter(|rec| now.duration_since(rec.last_seen) < FDB_AGING_WINDOW)
                .map(|rec| rec.target)
        };

        match learned_target {
            Some(FdbTarget::Port(target_pid)) => {
                if Some(target_pid) != src_port
                    && let Some(slot) = st.ports.get_mut(&target_pid)
                {
                    Self::deliver_to_port(slot, frame);
                }
            }
            Some(FdbTarget::Uplink) => {
                if src_port.is_some()
                    && let Some(ref mut uplink) = st.uplink
                {
                    uplink.on_switch_frame(frame);
                }
            }
            None => {
                // Flood broadcast, multicast (including AppleTalk/EtherTalk), or unknown unicast.
                for (&pid, slot) in &mut st.ports {
                    if Some(pid) != src_port {
                        Self::deliver_to_port(slot, frame);
                    }
                }
                if src_port.is_some()
                    && let Some(ref mut uplink) = st.uplink
                {
                    uplink.on_switch_frame(frame);
                }
            }
        }
    }

    fn detach_port(&self, port_id: PortId) {
        let mut st = self.state.lock().unwrap();
        st.ports.remove(&port_id);
        st.fdb
            .retain(|_, rec| rec.target != FdbTarget::Port(port_id));
    }
}

/// Instance-owned Layer 2 learning virtual switch managed by [`crate::manager::Vmm`].
#[derive(Clone)]
pub struct VirtualSwitch {
    core: Arc<SwitchCore>,
}

impl VirtualSwitch {
    /// Creates a new empty virtual switch with identifier `id` and configuration `config`.
    ///
    /// When `config.mode` is [`SwitchMode::Nat`], automatically spawns and attaches a
    /// [`NatUplink`] background router thread.
    pub fn new(id: SwitchId, config: SwitchConfig) -> Self {
        let nat_cfg = match &config.mode {
            SwitchMode::Nat(cfg) => Some(cfg.clone()),
            SwitchMode::Internal => None,
        };
        let sw = Self {
            core: Arc::new(SwitchCore {
                id,
                state: Mutex::new(SwitchState {
                    config,
                    next_port_id: 1,
                    ports: BTreeMap::new(),
                    fdb: BTreeMap::new(),
                    uplink: None,
                    pcap: None,
                    total_frames: 0,
                    total_bytes: 0,
                }),
            }),
        };
        if let Some(cfg) = nat_cfg {
            let uplink = NatUplink::spawn(sw.clone(), cfg);
            sw.set_uplink(Some(Box::new(uplink)));
        }
        sw
    }

    /// Updates switch metadata and mode (spawning or stopping the [`NatUplink`] when mode changes).
    pub fn reconfigure(&self, config: SwitchConfig) {
        let old_uplink;
        let new_nat = match &config.mode {
            SwitchMode::Nat(cfg) => Some(cfg.clone()),
            SwitchMode::Internal => None,
        };
        {
            let mut st = self.core.state.lock().unwrap();
            let mode_changed = st.config.mode != config.mode;
            st.config = config;
            if mode_changed {
                old_uplink = st.uplink.take();
                st.fdb.retain(|_, rec| rec.target != FdbTarget::Uplink);
            } else {
                return;
            }
        }
        // Drop previous uplink outside the switch mutex so its worker thread can exit cleanly.
        drop(old_uplink);
        if let Some(cfg) = new_nat {
            let uplink = NatUplink::spawn(self.clone(), cfg);
            self.set_uplink(Some(Box::new(uplink)));
        }
    }

    /// Stops any active uplink worker and SPAN capture cleanly.
    pub fn shutdown(&self) {
        let old_uplink = {
            let mut st = self.core.state.lock().unwrap();
            st.pcap = None;
            st.uplink.take()
        };
        drop(old_uplink);
    }

    pub fn id(&self) -> &SwitchId {
        &self.core.id
    }

    /// Allocates and attaches a new guest [`SwitchPort`] to this switch.
    pub fn attach_port(&self, label: impl Into<String>) -> SwitchPort {
        let mut st = self.core.state.lock().unwrap();
        let port_id = PortId(st.next_port_id);
        st.next_port_id = st.next_port_id.checked_add(1).expect("PortId overflow");

        let link_up = Arc::new(AtomicBool::new(true));
        let rx_queue = Arc::new(Mutex::new(VecDeque::new()));
        let rx_notify = Arc::new(Mutex::new(None));

        st.ports.insert(
            port_id,
            PortSlot {
                label: label.into(),
                link_up: Arc::clone(&link_up),
                rx_queue: Arc::clone(&rx_queue),
                rx_notify: Arc::clone(&rx_notify),
                tx_frames: 0,
                rx_frames: 0,
            },
        );

        SwitchPort {
            core: Arc::clone(&self.core),
            port_id,
            link_up,
            rx_queue,
            rx_notify,
        }
    }

    /// Dynamically toggles carrier link state for an attached port (simulates unplugging a cable).
    pub fn set_port_link(&self, port_id: PortId, up: bool) -> bool {
        let st = self.core.state.lock().unwrap();
        if let Some(slot) = st.ports.get(&port_id) {
            slot.link_up.store(up, Ordering::Release);
            true
        } else {
            false
        }
    }

    /// Number of currently attached guest ports.
    pub fn port_count(&self) -> usize {
        self.core.state.lock().unwrap().ports.len()
    }

    /// Installs or clears the optional uplink port (e.g., user-space NAT gateway).
    pub fn set_uplink(&self, uplink: Option<Box<dyn SwitchUplink>>) {
        let old = {
            let mut st = self.core.state.lock().unwrap();
            if uplink.is_none() {
                st.fdb.retain(|_, rec| rec.target != FdbTarget::Uplink);
            }
            std::mem::replace(&mut st.uplink, uplink)
        };
        // Drop previous uplink outside the lock to avoid deadlocking if its thread calls deliver_from_uplink.
        drop(old);
    }

    /// Injects a Layer 2 frame originating from the switch's uplink port into the switching fabric.
    pub fn deliver_from_uplink(&self, frame: &[u8]) {
        self.core.forward_frame(None, frame);
    }

    /// Starts SPAN mirroring of every frame traversing this switch into a `.pcap` file at `path`.
    pub fn start_pcap_capture(&self, path: impl AsRef<Path>) -> Result<(), String> {
        let writer = PcapWriter::create(path.as_ref())
            .map_err(|e| format!("failed to create pcap '{}': {e}", path.as_ref().display()))?;
        self.core.state.lock().unwrap().pcap = Some(writer);
        Ok(())
    }

    /// Stops any active SPAN `.pcap` capture and flushes/closes the capture file.
    pub fn stop_pcap_capture(&self) {
        self.core.state.lock().unwrap().pcap = None;
    }

    /// Returns a point-in-time summary of switch ports, learned MAC addresses, and counters.
    pub fn info(&self) -> SwitchInfo {
        let st = self.core.state.lock().unwrap();
        let now = Instant::now();
        let ports = st
            .ports
            .iter()
            .map(|(&port_id, slot)| SwitchPortInfo {
                port_id,
                label: slot.label.clone(),
                link_up: slot.link_up.load(Ordering::Acquire),
                rx_queued: slot.rx_queue.lock().unwrap().len(),
                tx_frames: slot.tx_frames,
                rx_frames: slot.rx_frames,
            })
            .collect();
        let fdb = st
            .fdb
            .iter()
            .filter(|(_, rec)| now.duration_since(rec.last_seen) < FDB_AGING_WINDOW)
            .filter_map(|(&mac, rec)| match rec.target {
                FdbTarget::Port(port_id) => Some(FdbEntry { mac, port_id }),
                FdbTarget::Uplink => None,
            })
            .collect();
        SwitchInfo {
            id: self.core.id.clone(),
            name: st.config.name.clone(),
            mode: st.config.mode.clone(),
            ports,
            fdb,
            total_frames: st.total_frames,
            total_bytes: st.total_bytes,
            pcap_path: st.pcap.as_ref().map(|p| p.path().to_path_buf()),
        }
    }
}

/// Guest-side port connected to a [`VirtualSwitch`], implementing [`NetBackend`].
///
/// Dropping a `SwitchPort` automatically detaches it from its parent switch and purges any
/// forwarding-database entries pointing to it.
pub struct SwitchPort {
    core: Arc<SwitchCore>,
    port_id: PortId,
    link_up: Arc<AtomicBool>,
    rx_queue: Arc<Mutex<VecDeque<Vec<u8>>>>,
    rx_notify: Arc<Mutex<Option<Arc<AtomicBool>>>>,
}

impl SwitchPort {
    pub const fn port_id(&self) -> PortId {
        self.port_id
    }

    pub fn switch_id(&self) -> &SwitchId {
        &self.core.id
    }

    pub fn set_link_up(&self, up: bool) {
        self.link_up.store(up, Ordering::Release);
    }
}

impl NetBackend for SwitchPort {
    fn send_frame(&mut self, frame: &[u8]) {
        if !self.link_up.load(Ordering::Acquire) {
            return;
        }
        self.core.forward_frame(Some(self.port_id), frame);
    }

    fn try_recv_frame(&mut self) -> Option<Vec<u8>> {
        self.rx_queue.lock().unwrap().pop_front()
    }

    fn link_up(&self) -> bool {
        self.link_up.load(Ordering::Acquire)
    }

    fn set_rx_notify(&mut self, notify: Arc<AtomicBool>) {
        *self.rx_notify.lock().unwrap() = Some(notify);
    }
}

impl Drop for SwitchPort {
    fn drop(&mut self) {
        self.core.detach_port(self.port_id);
    }
}

#[cfg(test)]
mod tests {
    use std::fs;

    use super::*;

    fn make_frame(dst: [u8; 6], src: [u8; 6], ethertype: u16, payload: &[u8]) -> Vec<u8> {
        let mut f = Vec::with_capacity(14 + payload.len());
        f.extend_from_slice(&dst);
        f.extend_from_slice(&src);
        f.extend_from_slice(&ethertype.to_be_bytes());
        f.extend_from_slice(payload);
        f
    }

    #[test]
    fn virtual_switch_learns_macs_unicasts_floods_multicast_respects_link_and_writes_pcap() {
        let sw = VirtualSwitch::new(
            SwitchId("lan".to_owned()),
            SwitchConfig::internal("Internal LAN"),
        );

        let mut p1 = sw.attach_port("vm-a");
        let mut p2 = sw.attach_port("vm-b");
        let mut p3 = sw.attach_port("vm-c");

        let wake2 = Arc::new(AtomicBool::new(false));
        p2.set_rx_notify(Arc::clone(&wake2));

        let mac_a = [0x00, 0x05, 0x02, 0x00, 0x00, 0x01];
        let mac_b = [0x00, 0x05, 0x02, 0x00, 0x00, 0x02];
        let bcast = [0xFF; 6];
        let ethertalk = [0x09, 0x00, 0x07, 0xFF, 0xFF, 0xFF];

        let pcap_path =
            std::env::temp_dir().join(format!("rustyppc-vswitch-test-{}.pcap", std::process::id()));
        let _ = fs::remove_file(&pcap_path);
        sw.start_pcap_capture(&pcap_path).unwrap();

        // 1. Broadcast from A floods to B and C (never back to A), learning MAC A.
        let f_bcast = make_frame(bcast, mac_a, 0x0806, &[1, 2, 3, 4]);
        p1.send_frame(&f_bcast);
        assert!(wake2.swap(false, Ordering::AcqRel));
        assert_eq!(p1.try_recv_frame(), None);
        assert_eq!(p2.try_recv_frame().as_deref(), Some(f_bcast.as_slice()));
        assert_eq!(p3.try_recv_frame().as_deref(), Some(f_bcast.as_slice()));

        // 2. Unicast reply B -> A is delivered directly to A (C must NOT receive it), learning MAC B.
        let f_reply = make_frame(mac_a, mac_b, 0x0806, &[5, 6, 7, 8]);
        p2.send_frame(&f_reply);
        assert_eq!(p1.try_recv_frame().as_deref(), Some(f_reply.as_slice()));
        assert_eq!(p3.try_recv_frame(), None);

        // 3. AppleTalk multicast floods to all other online ports.
        let f_at = make_frame(ethertalk, mac_a, 0x809B, &[0xAA, 0xBB]);
        p1.send_frame(&f_at);
        assert_eq!(p2.try_recv_frame().as_deref(), Some(f_at.as_slice()));
        assert_eq!(p3.try_recv_frame().as_deref(), Some(f_at.as_slice()));

        // 4. Link down prevents both transmission and reception.
        assert!(sw.set_port_link(p2.port_id(), false));
        assert!(!p2.link_up());
        p1.send_frame(&make_frame(mac_b, mac_a, 0x0800, &[9]));
        assert_eq!(p2.try_recv_frame(), None);

        // 5. Dropping a port detaches it and removes its FDB entries.
        drop(p2);
        let info = sw.info();
        assert_eq!(info.ports.len(), 2);
        assert!(info.fdb.iter().all(|e| e.mac != mac_b));
        assert!(info.fdb.iter().any(|e| e.mac == mac_a));

        // 6. SPAN PCAP file has valid 24-byte libpcap header + 4 captured frames.
        sw.stop_pcap_capture();
        let raw = fs::read(&pcap_path).unwrap();
        let _ = fs::remove_file(&pcap_path);
        assert!(raw.len() > 24);
        assert_eq!(
            u32::from_le_bytes(raw[0..4].try_into().unwrap()),
            0xA1B2_C3D4
        );
        assert_eq!(u32::from_le_bytes(raw[20..24].try_into().unwrap()), 1); // LINKTYPE_ETHERNET
        let expected_len = 24 + 4 * 16 + f_bcast.len() + f_reply.len() + f_at.len() + 15;
        assert_eq!(raw.len(), expected_len);
    }
}
