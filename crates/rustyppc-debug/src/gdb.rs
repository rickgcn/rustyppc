//! Architecture-agnostic Sans-I/O GDB Remote Serial Protocol (RSP) stub.
//!
//! [`GdbSession`] consumes raw byte chunks from any transport (TCP, pipe, or in-memory
//! test harness), frames and validates RSP packets, dispatches register/memory/breakpoint
//! operations against [`DebugTarget`], and returns outgoing reply bytes together with
//! execution-control actions for the VMM run loop.

use rustyppc_core::addr::EffAddr;
use rustyppc_core::irq::CpuId;

use crate::breakpoint::{BreakpointSet, WatchKind, Watchpoint};

/// Maximum single-packet memory read/write payload accepted from a remote client.
const MAX_MEMORY_XFER: usize = 65_536;

/// Memory protection policy passed to [`DebugTarget::write_memory`].
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum MemoryWritePolicy {
    /// Enforce guest MMU write permissions.
    EnforceGuest,
    /// Allow patching guest read-only pages via readable mappings.
    BypassProtection,
}

/// Failure returned by [`DebugTarget`] register or memory operations.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum DebugError {
    UnknownCpu,
    InvalidRegister,
    MemoryFault,
}

/// Target interface implemented by the VMM or test harness to expose VM state to [`GdbSession`].
pub trait DebugTarget {
    /// Lists all CPU cores present in this VM in stable order.
    fn cpu_ids(&self) -> Vec<CpuId>;

    fn has_cpu(&self, id: CpuId) -> bool {
        self.cpu_ids().contains(&id)
    }

    /// Returns the GDB `target.xml` register-layout description for this target architecture.
    fn target_xml(&self) -> &str;

    /// Serializes all registers of `cpu` for the GDB `g` packet.
    fn read_all_regs(&self, cpu: CpuId) -> Result<Vec<u8>, DebugError>;

    /// Restores all registers of `cpu` from a GDB `G` payload.
    fn write_all_regs(&mut self, cpu: CpuId, raw: &[u8]) -> Result<(), DebugError>;

    /// Reads one register `regnum` of `cpu` for the GDB `p` packet.
    fn read_reg(&self, cpu: CpuId, regnum: u32) -> Result<Vec<u8>, DebugError>;

    /// Writes one register `regnum` of `cpu` for the GDB `P` packet.
    fn write_reg(&mut self, cpu: CpuId, regnum: u32, raw: &[u8]) -> Result<(), DebugError>;

    /// Updates `cpu`'s program counter prior to `c <addr>` / `s <addr>`.
    fn set_pc(&mut self, cpu: CpuId, addr: EffAddr) -> Result<(), DebugError>;

    fn read_memory(&mut self, cpu: CpuId, ea: EffAddr, dst: &mut [u8]) -> Result<(), DebugError>;

    fn write_memory(
        &mut self,
        cpu: CpuId,
        ea: EffAddr,
        src: &[u8],
        policy: MemoryWritePolicy,
    ) -> Result<(), DebugError>;

    fn breakpoints_mut(&mut self) -> &mut BreakpointSet;
}

/// Reason a running VM stopped, encoded into GDB `T`/`S` stop-reply packets.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum StopReason {
    /// Software/execution breakpoint or single-step trap (`SIGTRAP`).
    Trap { cpu: CpuId },
    /// Client requested asynchronous break via `Ctrl-C` (`SIGINT`).
    Interrupt { cpu: CpuId },
    /// Data watchpoint hit at effective address `addr`.
    Watch {
        cpu: CpuId,
        kind: WatchKind,
        addr: EffAddr,
    },
    /// Guest exited or entered unrecoverable fault (`SIGABRT`).
    Fault { cpu: CpuId },
}

/// Execution-control transition requested by the remote GDB client.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum GdbAction {
    /// No execution state change; remain paused.
    None,
    /// Resume execution (optionally updating the selected core's `PC` first).
    Continue { addr: Option<EffAddr> },
    /// Execute a single instruction on `cpu` (optionally updating `PC` first).
    Step { cpu: CpuId, addr: Option<EffAddr> },
    /// Pause a running VM (`Ctrl-C` `0x03` received).
    Interrupt,
    /// Detach debugger and let the VM continue normally.
    Detach,
    /// Terminate / power off the target VM (`k` packet).
    Kill,
}

/// Result of feeding incoming transport bytes into [`GdbSession::feed`].
#[derive(Debug, Clone, PartialEq, Eq, Default)]
pub struct GdbFeedResult {
    /// Raw RSP bytes (ACKs/NACKs and framed replies) to write back to the client.
    pub outgoing: Vec<u8>,
    /// Execution-control action requested by the client, if any.
    pub action: Option<GdbAction>,
}

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
enum RxState {
    Idle,
    Payload,
    Checksum1,
    Checksum2(u8),
}

/// Per-VM Sans-I/O GDB RSP protocol session.
#[derive(Debug)]
pub struct GdbSession {
    rx_state: RxState,
    rx_buf: Vec<u8>,
    rx_sum: u8,
    no_ack_mode: bool,
    last_reply: Vec<u8>,
    /// Selected core for general register/memory packets (`Hg`).
    general_cpu: CpuId,
    /// Selected core for step/continue packets (`Hc`).
    control_cpu: CpuId,
    last_stop: StopReason,
}

impl Default for GdbSession {
    fn default() -> Self {
        Self::new()
    }
}

impl GdbSession {
    pub fn new() -> Self {
        Self {
            rx_state: RxState::Idle,
            rx_buf: Vec::new(),
            rx_sum: 0,
            no_ack_mode: false,
            last_reply: Vec::new(),
            general_cpu: CpuId(0),
            control_cpu: CpuId(0),
            last_stop: StopReason::Trap { cpu: CpuId(0) },
        }
    }

    pub fn is_no_ack_mode(&self) -> bool {
        self.no_ack_mode
    }

    /// Formats and remembers a stop-reply packet to send once execution pauses.
    pub fn notify_stop(&mut self, reason: StopReason) -> Vec<u8> {
        self.last_stop = reason;
        let payload = format_stop_reason(reason);
        let framed = encode_packet(payload.as_bytes());
        self.last_reply = framed.clone();
        framed
    }

    /// Consumes arbitrary incoming transport bytes, returning reply bytes and any control action.
    pub fn feed<T: DebugTarget>(&mut self, bytes: &[u8], target: &mut T) -> GdbFeedResult {
        let mut result = GdbFeedResult::default();

        for &b in bytes {
            match self.rx_state {
                RxState::Idle => match b {
                    b'$' => {
                        self.rx_buf.clear();
                        self.rx_sum = 0;
                        self.rx_state = RxState::Payload;
                    }
                    b'+' => {}
                    b'-' => {
                        result.outgoing.extend_from_slice(&self.last_reply);
                    }
                    0x03 => {
                        result.action = Some(GdbAction::Interrupt);
                    }
                    _ => {}
                },
                RxState::Payload => match b {
                    b'#' => {
                        self.rx_state = RxState::Checksum1;
                    }
                    b'$' => {
                        // Restart packet framing cleanly on unexpected '$'.
                        self.rx_buf.clear();
                        self.rx_sum = 0;
                    }
                    other => {
                        self.rx_sum = self.rx_sum.wrapping_add(other);
                        self.rx_buf.push(other);
                    }
                },
                RxState::Checksum1 => {
                    if let Some(hi) = from_hex_digit(b) {
                        self.rx_state = RxState::Checksum2(hi);
                    } else {
                        self.rx_state = RxState::Idle;
                        if !self.no_ack_mode {
                            result.outgoing.push(b'-');
                        }
                    }
                }
                RxState::Checksum2(hi) => {
                    self.rx_state = RxState::Idle;
                    let expected = from_hex_digit(b).map(|lo| (hi << 4) | lo);
                    if expected != Some(self.rx_sum) {
                        if !self.no_ack_mode {
                            result.outgoing.push(b'-');
                        }
                        continue;
                    }
                    if !self.no_ack_mode {
                        result.outgoing.push(b'+');
                    }

                    let raw_payload = std::mem::take(&mut self.rx_buf);
                    let unescaped = unescape_rsp(&raw_payload);
                    let (reply, action) = self.handle_packet(&unescaped, target);
                    if let Some(reply_bytes) = reply {
                        let framed = encode_packet(&reply_bytes);
                        self.last_reply = framed.clone();
                        result.outgoing.extend_from_slice(&framed);
                    }
                    if action != GdbAction::None {
                        result.action = Some(action);
                    }
                }
            }
        }

        result
    }

    fn handle_packet<T: DebugTarget>(
        &mut self,
        packet: &[u8],
        target: &mut T,
    ) -> (Option<Vec<u8>>, GdbAction) {
        if packet.is_empty() {
            return (Some(Vec::new()), GdbAction::None);
        }

        // Binary write (`Xaddr,len:bytes`) may contain non-UTF-8 bytes after `:`.
        if packet[0] == b'X' {
            return (
                Some(self.handle_binary_write(&packet[1..], target)),
                GdbAction::None,
            );
        }

        let Ok(text) = std::str::from_utf8(packet) else {
            return (Some(b"E22".to_vec()), GdbAction::None);
        };

        if text == "?" {
            return (
                Some(format_stop_reason(self.last_stop).into_bytes()),
                GdbAction::None,
            );
        }
        if text == "QStartNoAckMode" {
            self.no_ack_mode = true;
            return (Some(b"OK".to_vec()), GdbAction::None);
        }
        if text.starts_with("qSupported") {
            let reply = format!(
                "PacketSize={:x};QStartNoAckMode+;qXfer:features:read+;swbreak+;hwbreak+",
                4096
            );
            return (Some(reply.into_bytes()), GdbAction::None);
        }
        if let Some(rest) = text.strip_prefix("qXfer:features:read:target.xml:") {
            return (Some(self.handle_xfer_xml(rest, target)), GdbAction::None);
        }
        if text == "qAttached" || text.starts_with("qAttached:") {
            return (Some(b"1".to_vec()), GdbAction::None);
        }
        if text == "qC" {
            let tid = cpu_to_tid(self.general_cpu);
            return (Some(format!("QC{tid:x}").into_bytes()), GdbAction::None);
        }
        if text == "qfThreadInfo" {
            let ids = target.cpu_ids();
            if ids.is_empty() {
                return (Some(b"l".to_vec()), GdbAction::None);
            }
            let list = ids
                .into_iter()
                .map(|id| format!("{:x}", cpu_to_tid(id)))
                .collect::<Vec<_>>()
                .join(",");
            return (Some(format!("m{list}").into_bytes()), GdbAction::None);
        }
        if text == "qsThreadInfo" {
            return (Some(b"l".to_vec()), GdbAction::None);
        }
        if text == "vMustReplyEmpty" {
            return (Some(Vec::new()), GdbAction::None);
        }
        if text == "vCont?" {
            return (Some(b"vCont;c;C;s;S".to_vec()), GdbAction::None);
        }
        if let Some(rest) = text.strip_prefix("vCont;") {
            return self.handle_vcont(rest, target);
        }
        if let Some(rest) = text.strip_prefix("Hg") {
            return (
                Some(self.handle_select_thread(rest, true, target)),
                GdbAction::None,
            );
        }
        if let Some(rest) = text.strip_prefix("Hc") {
            return (
                Some(self.handle_select_thread(rest, false, target)),
                GdbAction::None,
            );
        }
        if let Some(rest) = text.strip_prefix('T') {
            return (
                Some(self.handle_thread_alive(rest, target)),
                GdbAction::None,
            );
        }
        if text == "g" {
            return (Some(self.handle_read_all_regs(target)), GdbAction::None);
        }
        if let Some(hex) = text.strip_prefix('G') {
            return (
                Some(self.handle_write_all_regs(hex, target)),
                GdbAction::None,
            );
        }
        if let Some(rest) = text.strip_prefix('p') {
            return (Some(self.handle_read_reg(rest, target)), GdbAction::None);
        }
        if let Some(rest) = text.strip_prefix('P') {
            return (Some(self.handle_write_reg(rest, target)), GdbAction::None);
        }
        if let Some(rest) = text.strip_prefix('m') {
            return (Some(self.handle_read_mem(rest, target)), GdbAction::None);
        }
        if let Some(rest) = text.strip_prefix('M') {
            return (Some(self.handle_write_mem(rest, target)), GdbAction::None);
        }
        if let Some(rest) = text.strip_prefix('Z') {
            return (
                Some(self.handle_breakpoint(rest, true, target)),
                GdbAction::None,
            );
        }
        if let Some(rest) = text.strip_prefix('z') {
            return (
                Some(self.handle_breakpoint(rest, false, target)),
                GdbAction::None,
            );
        }
        if let Some(rest) = text.strip_prefix('c') {
            return self.handle_continue(rest, target);
        }
        if let Some(rest) = text.strip_prefix('s') {
            return self.handle_step(rest, target);
        }
        if text == "D" || text.starts_with("D;") {
            return (Some(b"OK".to_vec()), GdbAction::Detach);
        }
        if text == "k" {
            return (None, GdbAction::Kill);
        }

        // Unrecognized packet: empty reply per RSP specification.
        (Some(Vec::new()), GdbAction::None)
    }

    fn handle_xfer_xml<T: DebugTarget>(&self, args: &str, target: &T) -> Vec<u8> {
        let Some((off_hex, len_hex)) = args.split_once(',') else {
            return b"E22".to_vec();
        };
        let (Ok(offset), Ok(len)) = (
            usize::from_str_radix(off_hex, 16),
            usize::from_str_radix(len_hex, 16),
        ) else {
            return b"E22".to_vec();
        };
        let xml = target.target_xml().as_bytes();
        if offset >= xml.len() {
            return b"l".to_vec();
        }
        let end = offset.saturating_add(len).min(xml.len());
        let prefix = if end == xml.len() { b'l' } else { b'm' };
        let mut out = Vec::with_capacity(1 + (end - offset));
        out.push(prefix);
        out.extend_from_slice(&xml[offset..end]);
        out
    }

    fn handle_select_thread<T: DebugTarget>(
        &mut self,
        tid_str: &str,
        general: bool,
        target: &T,
    ) -> Vec<u8> {
        let chosen = if tid_str == "0" || tid_str == "-1" {
            target.cpu_ids().first().copied().unwrap_or(CpuId(0))
        } else {
            let Ok(tid) = u32::from_str_radix(tid_str, 16) else {
                return b"E22".to_vec();
            };
            let Some(cpu_id) = tid_to_cpu(tid) else {
                return b"E01".to_vec();
            };
            if !target.has_cpu(cpu_id) {
                return b"E01".to_vec();
            }
            cpu_id
        };

        if general {
            self.general_cpu = chosen;
        } else {
            self.control_cpu = chosen;
        }
        b"OK".to_vec()
    }

    fn handle_thread_alive<T: DebugTarget>(&self, tid_str: &str, target: &T) -> Vec<u8> {
        let Ok(tid) = u32::from_str_radix(tid_str, 16) else {
            return b"E22".to_vec();
        };
        let Some(cpu_id) = tid_to_cpu(tid) else {
            return b"E01".to_vec();
        };
        if target.has_cpu(cpu_id) {
            b"OK".to_vec()
        } else {
            b"E01".to_vec()
        }
    }

    fn handle_read_all_regs<T: DebugTarget>(&self, target: &T) -> Vec<u8> {
        match target.read_all_regs(self.general_cpu) {
            Ok(raw) => encode_hex(&raw),
            Err(DebugError::UnknownCpu) => b"E01".to_vec(),
            Err(_) => b"E22".to_vec(),
        }
    }

    fn handle_write_all_regs<T: DebugTarget>(&self, hex: &str, target: &mut T) -> Vec<u8> {
        let Some(raw) = decode_hex(hex) else {
            return b"E22".to_vec();
        };
        match target.write_all_regs(self.general_cpu, &raw) {
            Ok(()) => b"OK".to_vec(),
            Err(DebugError::UnknownCpu) => b"E01".to_vec(),
            Err(_) => b"E22".to_vec(),
        }
    }

    fn handle_read_reg<T: DebugTarget>(&self, reg_hex: &str, target: &T) -> Vec<u8> {
        let Ok(regnum) = u32::from_str_radix(reg_hex, 16) else {
            return b"E22".to_vec();
        };
        match target.read_reg(self.general_cpu, regnum) {
            Ok(bytes) => encode_hex(&bytes),
            Err(DebugError::UnknownCpu) => b"E01".to_vec(),
            Err(_) => b"E22".to_vec(),
        }
    }

    fn handle_write_reg<T: DebugTarget>(&self, args: &str, target: &mut T) -> Vec<u8> {
        let Some((reg_hex, val_hex)) = args.split_once('=') else {
            return b"E22".to_vec();
        };
        let Ok(regnum) = u32::from_str_radix(reg_hex, 16) else {
            return b"E22".to_vec();
        };
        let Some(bytes) = decode_hex(val_hex) else {
            return b"E22".to_vec();
        };
        match target.write_reg(self.general_cpu, regnum, &bytes) {
            Ok(()) => b"OK".to_vec(),
            Err(DebugError::UnknownCpu) => b"E01".to_vec(),
            Err(_) => b"E22".to_vec(),
        }
    }

    fn handle_read_mem<T: DebugTarget>(&self, args: &str, target: &mut T) -> Vec<u8> {
        let Some((addr_hex, len_hex)) = args.split_once(',') else {
            return b"E22".to_vec();
        };
        let (Ok(addr), Ok(len)) = (
            u64::from_str_radix(addr_hex, 16),
            usize::from_str_radix(len_hex, 16),
        ) else {
            return b"E22".to_vec();
        };
        if len > MAX_MEMORY_XFER {
            return b"E22".to_vec();
        }
        let mut buf = vec![0u8; len];
        match target.read_memory(self.general_cpu, EffAddr::new(addr), &mut buf) {
            Ok(()) => encode_hex(&buf),
            Err(_) => b"E14".to_vec(),
        }
    }

    fn handle_write_mem<T: DebugTarget>(&self, args: &str, target: &mut T) -> Vec<u8> {
        let Some((header, hex_data)) = args.split_once(':') else {
            return b"E22".to_vec();
        };
        let Some((addr_hex, len_hex)) = header.split_once(',') else {
            return b"E22".to_vec();
        };
        let (Ok(addr), Ok(len)) = (
            u64::from_str_radix(addr_hex, 16),
            usize::from_str_radix(len_hex, 16),
        ) else {
            return b"E22".to_vec();
        };
        if len > MAX_MEMORY_XFER {
            return b"E22".to_vec();
        }
        let Some(bytes) = decode_hex(hex_data) else {
            return b"E22".to_vec();
        };
        if bytes.len() != len {
            return b"E22".to_vec();
        }
        match target.write_memory(
            self.general_cpu,
            EffAddr::new(addr),
            &bytes,
            MemoryWritePolicy::BypassProtection,
        ) {
            Ok(()) => b"OK".to_vec(),
            Err(_) => b"E14".to_vec(),
        }
    }

    fn handle_binary_write<T: DebugTarget>(&self, args: &[u8], target: &mut T) -> Vec<u8> {
        let Some(colon) = args.iter().position(|&b| b == b':') else {
            return b"E22".to_vec();
        };
        let Ok(header) = std::str::from_utf8(&args[..colon]) else {
            return b"E22".to_vec();
        };
        let Some((addr_hex, len_hex)) = header.split_once(',') else {
            return b"E22".to_vec();
        };
        let (Ok(addr), Ok(len)) = (
            u64::from_str_radix(addr_hex, 16),
            usize::from_str_radix(len_hex, 16),
        ) else {
            return b"E22".to_vec();
        };
        let data = &args[colon + 1..];
        if len > MAX_MEMORY_XFER || data.len() != len {
            return b"E22".to_vec();
        }
        match target.write_memory(
            self.general_cpu,
            EffAddr::new(addr),
            data,
            MemoryWritePolicy::BypassProtection,
        ) {
            Ok(()) => b"OK".to_vec(),
            Err(_) => b"E14".to_vec(),
        }
    }

    fn handle_breakpoint<T: DebugTarget>(
        &self,
        args: &str,
        insert: bool,
        target: &mut T,
    ) -> Vec<u8> {
        let mut parts = args.split(',');
        let (Some(ty), Some(addr_hex), Some(kind_hex)) = (parts.next(), parts.next(), parts.next())
        else {
            return b"E22".to_vec();
        };
        // Strip optional trailing `;cond` / `;cmds` extension on `kind`.
        let kind_clean = kind_hex.split(';').next().unwrap_or(kind_hex);
        let (Ok(addr), Ok(kind_len)) = (
            u64::from_str_radix(addr_hex, 16),
            u64::from_str_radix(kind_clean, 16),
        ) else {
            return b"E22".to_vec();
        };

        let ea = EffAddr::new(addr);
        let bps = target.breakpoints_mut();
        match ty {
            "0" | "1" => {
                if insert {
                    bps.add_exec(ea, None);
                } else {
                    bps.remove_exec(ea, None);
                }
                b"OK".to_vec()
            }
            "2" | "3" | "4" => {
                let watch_kind = match ty {
                    "2" => WatchKind::Write,
                    "3" => WatchKind::Read,
                    _ => WatchKind::Access,
                };
                if kind_len == 0 {
                    return b"E22".to_vec();
                }
                if insert {
                    bps.add_watch(Watchpoint {
                        addr: ea,
                        len: kind_len,
                        kind: watch_kind,
                        cpu: None,
                    });
                } else {
                    bps.remove_watch(ea, kind_len, watch_kind, None);
                }
                b"OK".to_vec()
            }
            _ => Vec::new(),
        }
    }

    fn handle_continue<T: DebugTarget>(
        &mut self,
        rest: &str,
        target: &mut T,
    ) -> (Option<Vec<u8>>, GdbAction) {
        let addr = if rest.is_empty() {
            None
        } else {
            let Ok(v) = u64::from_str_radix(rest, 16) else {
                return (Some(b"E22".to_vec()), GdbAction::None);
            };
            let ea = EffAddr::new(v);
            let _ = target.set_pc(self.control_cpu, ea);
            Some(ea)
        };
        (None, GdbAction::Continue { addr })
    }

    fn handle_step<T: DebugTarget>(
        &mut self,
        rest: &str,
        target: &mut T,
    ) -> (Option<Vec<u8>>, GdbAction) {
        let addr = if rest.is_empty() {
            None
        } else {
            let Ok(v) = u64::from_str_radix(rest, 16) else {
                return (Some(b"E22".to_vec()), GdbAction::None);
            };
            let ea = EffAddr::new(v);
            let _ = target.set_pc(self.control_cpu, ea);
            Some(ea)
        };
        (
            None,
            GdbAction::Step {
                cpu: self.control_cpu,
                addr,
            },
        )
    }

    fn handle_vcont<T: DebugTarget>(
        &mut self,
        actions: &str,
        target: &T,
    ) -> (Option<Vec<u8>>, GdbAction) {
        let first = actions.split(';').next().unwrap_or("");
        let (cmd, tid_opt) = match first.split_once(':') {
            Some((c, tid)) => (c, Some(tid)),
            None => (first, None),
        };
        let target_cpu = match tid_opt {
            Some(tid_str) if tid_str != "-1" && tid_str != "0" => {
                let Ok(tid) = u32::from_str_radix(tid_str, 16) else {
                    return (Some(b"E22".to_vec()), GdbAction::None);
                };
                match tid_to_cpu(tid) {
                    Some(id) if target.has_cpu(id) => id,
                    _ => return (Some(b"E01".to_vec()), GdbAction::None),
                }
            }
            _ => self.control_cpu,
        };

        if cmd.starts_with('s') || cmd.starts_with('S') {
            self.control_cpu = target_cpu;
            (
                None,
                GdbAction::Step {
                    cpu: target_cpu,
                    addr: None,
                },
            )
        } else if cmd.starts_with('c') || cmd.starts_with('C') {
            self.control_cpu = target_cpu;
            (None, GdbAction::Continue { addr: None })
        } else {
            (Some(b"E22".to_vec()), GdbAction::None)
        }
    }
}

/// Frames `payload` as `$<escaped>#<checksum>` according to the GDB RSP specification.
pub fn encode_packet(payload: &[u8]) -> Vec<u8> {
    let mut out = Vec::with_capacity(payload.len() + 4);
    out.push(b'$');
    let mut sum = 0u8;
    for &b in payload {
        if matches!(b, b'$' | b'#' | b'}' | b'*') {
            out.push(b'}');
            let esc = b ^ 0x20;
            out.push(esc);
            sum = sum.wrapping_add(b'}').wrapping_add(esc);
        } else {
            out.push(b);
            sum = sum.wrapping_add(b);
        }
    }
    out.push(b'#');
    out.push(to_hex_digit(sum >> 4));
    out.push(to_hex_digit(sum & 0xF));
    out
}

/// Computes the 8-bit RSP checksum over raw (already escaped) packet payload bytes.
pub fn compute_checksum(data: &[u8]) -> u8 {
    data.iter().fold(0u8, |acc, &b| acc.wrapping_add(b))
}

fn unescape_rsp(data: &[u8]) -> Vec<u8> {
    let mut out = Vec::with_capacity(data.len());
    let mut i = 0;
    while i < data.len() {
        if data[i] == b'}' && i + 1 < data.len() {
            out.push(data[i + 1] ^ 0x20);
            i += 2;
        } else {
            out.push(data[i]);
            i += 1;
        }
    }
    out
}

fn format_stop_reason(reason: StopReason) -> String {
    match reason {
        StopReason::Trap { cpu } => format!("T05thread:{:x};", cpu_to_tid(cpu)),
        StopReason::Interrupt { cpu } => format!("T02thread:{:x};", cpu_to_tid(cpu)),
        StopReason::Watch { cpu, kind, addr } => {
            let tag = match kind {
                WatchKind::Write => "watch",
                WatchKind::Read => "rwatch",
                WatchKind::Access => "awatch",
            };
            format!("T05{tag}:{:x};thread:{:x};", addr.raw(), cpu_to_tid(cpu))
        }
        StopReason::Fault { cpu } => format!("T06thread:{:x};", cpu_to_tid(cpu)),
    }
}

/// Maps 0-based [`CpuId`] to 1-based GDB RSP thread ID (`0` and `-1` are reserved wildcards).
fn cpu_to_tid(cpu: CpuId) -> u32 {
    u32::from(cpu.0) + 1
}

fn tid_to_cpu(tid: u32) -> Option<CpuId> {
    let raw = tid.checked_sub(1)?;
    u16::try_from(raw).ok().map(CpuId)
}

fn encode_hex(bytes: &[u8]) -> Vec<u8> {
    let mut out = Vec::with_capacity(bytes.len() * 2);
    for &b in bytes {
        out.push(to_hex_digit(b >> 4));
        out.push(to_hex_digit(b & 0xF));
    }
    out
}

fn decode_hex(hex: &str) -> Option<Vec<u8>> {
    let bytes = hex.as_bytes();
    let (pairs, rem) = bytes.as_chunks::<2>();
    if !rem.is_empty() {
        return None;
    }
    let mut out = Vec::with_capacity(pairs.len());
    for pair in pairs {
        let hi = from_hex_digit(pair[0])?;
        let lo = from_hex_digit(pair[1])?;
        out.push((hi << 4) | lo);
    }
    Some(out)
}

const fn to_hex_digit(nibble: u8) -> u8 {
    match nibble & 0xF {
        0..=9 => b'0' + (nibble & 0xF),
        n => b'a' + (n - 10),
    }
}

const fn from_hex_digit(b: u8) -> Option<u8> {
    match b {
        b'0'..=b'9' => Some(b - b'0'),
        b'a'..=b'f' => Some(b - b'a' + 10),
        b'A'..=b'F' => Some(b - b'A' + 10),
        _ => None,
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    const MOCK_XML: &str = "<?xml version=\"1.0\"?><target version=\"1.0\">\
        <architecture>powerpc:common</architecture>\
        <feature name=\"org.gnu.gdb.power.core\">\
        <reg name=\"r0\" bitsize=\"32\" regnum=\"0\"/>\
        <reg name=\"pc\" bitsize=\"32\" regnum=\"64\"/>\
        </feature>\
        <feature name=\"org.gnu.gdb.power.fpu\">\
        <reg name=\"fpscr\" bitsize=\"32\" regnum=\"70\"/>\
        </feature></target>";
    const MOCK_REG_BYTES: usize = 32 * 4 + 32 * 8 + 7 * 4;

    struct MockCpu {
        id: CpuId,
        regs: Vec<u8>,
    }

    impl MockCpu {
        fn new(id: CpuId) -> Self {
            Self {
                id,
                regs: vec![0u8; MOCK_REG_BYTES],
            }
        }

        fn reg_slice(regnum: u32) -> Option<(usize, usize)> {
            match regnum {
                0..=31 => Some(((regnum as usize) * 4, 4)),
                32..=63 => Some((32 * 4 + ((regnum - 32) as usize) * 8, 8)),
                64..=70 => Some((32 * 4 + 32 * 8 + ((regnum - 64) as usize) * 4, 4)),
                _ => None,
            }
        }
    }

    struct MockTarget {
        cpus: Vec<MockCpu>,
        ram: Vec<u8>,
        bps: BreakpointSet,
    }

    impl MockTarget {
        fn new(cpu_count: u16) -> Self {
            Self {
                cpus: (0..cpu_count).map(|i| MockCpu::new(CpuId(i))).collect(),
                ram: vec![0; 0x1_0000],
                bps: BreakpointSet::new(),
            }
        }
    }

    impl DebugTarget for MockTarget {
        fn cpu_ids(&self) -> Vec<CpuId> {
            self.cpus.iter().map(|c| c.id).collect()
        }

        fn target_xml(&self) -> &str {
            MOCK_XML
        }

        fn read_all_regs(&self, cpu: CpuId) -> Result<Vec<u8>, DebugError> {
            self.cpus
                .iter()
                .find(|c| c.id == cpu)
                .map(|c| c.regs.clone())
                .ok_or(DebugError::UnknownCpu)
        }

        fn write_all_regs(&mut self, cpu: CpuId, raw: &[u8]) -> Result<(), DebugError> {
            let core = self
                .cpus
                .iter_mut()
                .find(|c| c.id == cpu)
                .ok_or(DebugError::UnknownCpu)?;
            if raw.len() != core.regs.len() {
                return Err(DebugError::InvalidRegister);
            }
            core.regs.copy_from_slice(raw);
            Ok(())
        }

        fn read_reg(&self, cpu: CpuId, regnum: u32) -> Result<Vec<u8>, DebugError> {
            let core = self
                .cpus
                .iter()
                .find(|c| c.id == cpu)
                .ok_or(DebugError::UnknownCpu)?;
            let (off, len) = MockCpu::reg_slice(regnum).ok_or(DebugError::InvalidRegister)?;
            Ok(core.regs[off..off + len].to_vec())
        }

        fn write_reg(&mut self, cpu: CpuId, regnum: u32, raw: &[u8]) -> Result<(), DebugError> {
            let core = self
                .cpus
                .iter_mut()
                .find(|c| c.id == cpu)
                .ok_or(DebugError::UnknownCpu)?;
            let (off, len) = MockCpu::reg_slice(regnum).ok_or(DebugError::InvalidRegister)?;
            if raw.len() != len {
                return Err(DebugError::InvalidRegister);
            }
            core.regs[off..off + len].copy_from_slice(raw);
            Ok(())
        }

        fn set_pc(&mut self, cpu: CpuId, addr: EffAddr) -> Result<(), DebugError> {
            self.write_reg(cpu, 64, &addr.as_u32().to_be_bytes())
        }

        fn read_memory(
            &mut self,
            _cpu: CpuId,
            ea: EffAddr,
            dst: &mut [u8],
        ) -> Result<(), DebugError> {
            let start = ea.as_u32() as usize;
            let slice = self
                .ram
                .get(start..start + dst.len())
                .ok_or(DebugError::MemoryFault)?;
            dst.copy_from_slice(slice);
            Ok(())
        }

        fn write_memory(
            &mut self,
            _cpu: CpuId,
            ea: EffAddr,
            src: &[u8],
            _policy: MemoryWritePolicy,
        ) -> Result<(), DebugError> {
            let start = ea.as_u32() as usize;
            let dst = self
                .ram
                .get_mut(start..start + src.len())
                .ok_or(DebugError::MemoryFault)?;
            dst.copy_from_slice(src);
            Ok(())
        }

        fn breakpoints_mut(&mut self) -> &mut BreakpointSet {
            &mut self.bps
        }
    }

    fn send(session: &mut GdbSession, target: &mut MockTarget, payload: &[u8]) -> GdbFeedResult {
        let packet = encode_packet(payload);
        session.feed(&packet, target)
    }

    fn strip_ack_and_frame(raw: &[u8], expect_ack: bool) -> String {
        let rest = if expect_ack {
            assert_eq!(raw[0], b'+');
            &raw[1..]
        } else {
            raw
        };
        assert_eq!(rest[0], b'$');
        let hash = rest.iter().rposition(|&b| b == b'#').unwrap();
        let body = &rest[1..hash];
        let expected_sum = compute_checksum(body);
        let got_sum =
            u8::from_str_radix(std::str::from_utf8(&rest[hash + 1..]).unwrap(), 16).unwrap();
        assert_eq!(got_sum, expected_sum);
        String::from_utf8(unescape_rsp(body)).unwrap()
    }

    #[test]
    fn framing_checksum_retransmit_no_ack_and_ctrl_c() {
        let mut session = GdbSession::new();
        let mut target = MockTarget::new(1);

        let bad = session.feed(b"$?#00", &mut target);
        assert_eq!(bad.outgoing, b"-");

        let pkt = encode_packet(b"?");
        let mid = pkt.len() / 2;
        let part1 = session.feed(&pkt[..mid], &mut target);
        assert!(part1.outgoing.is_empty());
        let part2 = session.feed(&pkt[mid..], &mut target);
        assert_eq!(strip_ack_and_frame(&part2.outgoing, true), "T05thread:1;");

        let retransmit = session.feed(b"-", &mut target);
        assert_eq!(
            strip_ack_and_frame(&retransmit.outgoing, false),
            "T05thread:1;"
        );

        let noack = send(&mut session, &mut target, b"QStartNoAckMode");
        assert_eq!(strip_ack_and_frame(&noack.outgoing, true), "OK");
        assert!(session.is_no_ack_mode());

        let after = send(&mut session, &mut target, b"qAttached");
        assert_eq!(strip_ack_and_frame(&after.outgoing, false), "1");

        let intr = session.feed(&[0x03], &mut target);
        assert_eq!(intr.action, Some(GdbAction::Interrupt));
    }

    #[test]
    fn target_xml_chunked_xfer_and_register_roundtrip() {
        let mut session = GdbSession::new();
        let mut target = MockTarget::new(1);
        let _ = send(&mut session, &mut target, b"QStartNoAckMode");

        let mut xml = String::new();
        let mut offset = 0usize;
        loop {
            let cmd = format!("qXfer:features:read:target.xml:{offset:x},80");
            let res = send(&mut session, &mut target, cmd.as_bytes());
            let body = strip_ack_and_frame(&res.outgoing, false);
            let (flag, chunk) = body.split_at(1);
            xml.push_str(chunk);
            offset += chunk.len();
            if flag == "l" {
                break;
            }
            assert_eq!(flag, "m");
        }
        assert!(xml.contains("<architecture>powerpc:common</architecture>"));
        assert!(xml.contains("name=\"fpscr\""));

        let r = send(&mut session, &mut target, b"P3=12345678");
        assert_eq!(strip_ack_and_frame(&r.outgoing, false), "OK");
        let r = send(&mut session, &mut target, b"P21=3ff8000000000000");
        assert_eq!(strip_ack_and_frame(&r.outgoing, false), "OK");
        let r = send(&mut session, &mut target, b"P40=00002000");
        assert_eq!(strip_ack_and_frame(&r.outgoing, false), "OK");
        let r = send(&mut session, &mut target, b"P46=82000004");
        assert_eq!(strip_ack_and_frame(&r.outgoing, false), "OK");

        let r3 = send(&mut session, &mut target, b"p3");
        assert_eq!(strip_ack_and_frame(&r3.outgoing, false), "12345678");
        let f1 = send(&mut session, &mut target, b"p21");
        assert_eq!(strip_ack_and_frame(&f1.outgoing, false), "3ff8000000000000");

        let all = send(&mut session, &mut target, b"g");
        let hex_dump = strip_ack_and_frame(&all.outgoing, false);
        assert_eq!(hex_dump.len(), MOCK_REG_BYTES * 2);

        target.cpus[0].regs.fill(0);
        let restore_cmd = format!("G{hex_dump}");
        let restored = send(&mut session, &mut target, restore_cmd.as_bytes());
        assert_eq!(strip_ack_and_frame(&restored.outgoing, false), "OK");
        assert_eq!(
            target.read_reg(CpuId(0), 3).unwrap(),
            0x1234_5678u32.to_be_bytes()
        );
        assert_eq!(
            target.read_reg(CpuId(0), 64).unwrap(),
            0x0000_2000u32.to_be_bytes()
        );
    }

    #[test]
    fn memory_hex_and_binary_write_breakpoints_and_smp_threads() {
        let mut session = GdbSession::new();
        let mut target = MockTarget::new(2);
        let _ = send(&mut session, &mut target, b"QStartNoAckMode");

        let wr = send(&mut session, &mut target, b"M100,4:deadbeef");
        assert_eq!(strip_ack_and_frame(&wr.outgoing, false), "OK");
        let rd = send(&mut session, &mut target, b"m100,4");
        assert_eq!(strip_ack_and_frame(&rd.outgoing, false), "deadbeef");

        let mut x_cmd = b"X110,4:".to_vec();
        x_cmd.extend_from_slice(b"$#}*");
        let xwr = send(&mut session, &mut target, &x_cmd);
        assert_eq!(strip_ack_and_frame(&xwr.outgoing, false), "OK");
        assert_eq!(&target.ram[0x110..0x114], b"$#}*");

        let z0 = send(&mut session, &mut target, b"Z0,fff00100,4");
        assert_eq!(strip_ack_and_frame(&z0.outgoing, false), "OK");
        assert!(
            target
                .bps
                .matches_exec(CpuId(0), EffAddr::from_u32(0xFFF0_0100))
        );

        let z2 = send(&mut session, &mut target, b"Z2,2000,4");
        assert_eq!(strip_ack_and_frame(&z2.outgoing, false), "OK");
        assert!(
            target
                .bps
                .matches_watch(CpuId(1), EffAddr::from_u32(0x2000), 4, true)
                .is_some()
        );

        let stop = session.notify_stop(StopReason::Watch {
            cpu: CpuId(1),
            kind: WatchKind::Write,
            addr: EffAddr::from_u32(0x2000),
        });
        assert_eq!(strip_ack_and_frame(&stop, false), "T05watch:2000;thread:2;");

        let rm_z0 = send(&mut session, &mut target, b"z0,fff00100,4");
        assert_eq!(strip_ack_and_frame(&rm_z0.outgoing, false), "OK");
        assert!(
            !target
                .bps
                .matches_exec(CpuId(0), EffAddr::from_u32(0xFFF0_0100))
        );

        let ti = send(&mut session, &mut target, b"qfThreadInfo");
        assert_eq!(strip_ack_and_frame(&ti.outgoing, false), "m1,2");
        let ti_end = send(&mut session, &mut target, b"qsThreadInfo");
        assert_eq!(strip_ack_and_frame(&ti_end.outgoing, false), "l");

        let hg = send(&mut session, &mut target, b"Hg2");
        assert_eq!(strip_ack_and_frame(&hg.outgoing, false), "OK");
        let qc = send(&mut session, &mut target, b"qC");
        assert_eq!(strip_ack_and_frame(&qc.outgoing, false), "QC2");

        let step = send(&mut session, &mut target, b"vCont;s:2");
        assert!(step.outgoing.is_empty());
        assert_eq!(
            step.action,
            Some(GdbAction::Step {
                cpu: CpuId(1),
                addr: None,
            })
        );
    }
}
