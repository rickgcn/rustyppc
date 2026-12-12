//! Multi-VM live runtime manager bridging persisted [`VmProfile`]s to [`Vmm`] instances.
//!
//! Coordinates per-VM [`DisplayViewport`]s, pluggable serial backends (`Console`, `Tcp`, `File`,
//! `None`), optional non-blocking TCP GDB servers, one-shot Open Firmware boot chords, atomic
//! NVRAM/PRAM persistence, and hardware activity LED pulses.

use std::collections::{BTreeMap, BTreeSet, VecDeque};
use std::fs::{self, OpenOptions};
use std::io::{self, Read, Write};
use std::net::{Ipv4Addr, SocketAddr, TcpListener, TcpStream};
use std::num::NonZeroU16;
use std::path::Path;
use std::sync::atomic::{AtomicBool, AtomicU64, Ordering};
use std::sync::mpsc::Receiver;
use std::sync::{Arc, Mutex};
use std::thread::{self, JoinHandle};
use std::time::{Duration, Instant};

use rustyppc_debug::trace::{TraceChannel, TraceFilter};
use rustyppc_devices::input::{HostInputEvent, HostKey};
use rustyppc_devices::net::{NetBackend, NullNet};
use rustyppc_devices::serial::SerialBackend;
use rustyppc_machine::boards::register_default_boards;
use rustyppc_machine::catalog::device::DeviceCatalog;
use rustyppc_machine::machine::{BuildResources, MachineFactory};
use rustyppc_vmm::display::DisplayViewport;
use rustyppc_vmm::handle::VmHandle;
use rustyppc_vmm::manager::Vmm;
use rustyppc_vmm::net::switch::{PortId, SwitchInfo};
use rustyppc_vmm::protocol::{IdlePolicy, VmId, VmOptions, VmTelemetry, VmmEvent};
use rustyppc_vmm::rtc::{RtcClockMode, current_mac_epoch_secs};
use rustyppc_vmm::snapshot::SnapshotBlob;
use rustyppc_vmm::state::VmState;

use crate::core::audio::AudioMixer;
use crate::core::store::{
    EthernetConfig, SerialBackendKind, SnapshotEntry, StoredVirtualSwitch, VmLibrary, VmProfile,
    deterministic_mac_for_slug, parse_mac_address, write_atomic,
};

const SERIAL_DEFAULT_ROWS: u16 = 24;
const SERIAL_DEFAULT_COLS: u16 = 80;
const SERIAL_MIN_ROWS: u16 = 4;
const SERIAL_MAX_ROWS: u16 = 200;
const SERIAL_MIN_COLS: u16 = 20;
const SERIAL_MAX_COLS: u16 = 300;
const SERIAL_SCROLLBACK_LINES: usize = 2000;
const LED_PULSE_DURATION: Duration = Duration::from_millis(180);
const GOSSAMER_ETH_SLOT: &str = "ethernet0";

/// Key chord held during early POST to enter Open Firmware on Old World PowerPC Macs.
pub const OF_BOOT_CHORD: [HostKey; 4] = [
    HostKey::LeftCommand,
    HostKey::LeftOption,
    HostKey::O,
    HostKey::F,
];

/// Platform-agnostic wake signal invoked whenever a background VM produces a frame, event, or
/// serial output so the host OS event loop wakes without busy-polling.
pub trait WakeSink: Send + Sync + 'static {
    fn wake(&self);
}

/// One-shot boot mode selected when starting or resetting a VM.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum BootMode {
    Normal,
    OpenFirmware,
}

/// Single rendered character cell extracted from a [`vt100::Screen`].
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct TerminalCell {
    pub text: String,
    pub fg: vt100::Color,
    pub bg: vt100::Color,
    pub bold: bool,
    pub dim: bool,
    pub italic: bool,
    pub underline: bool,
    pub inverse: bool,
    pub wide: bool,
    pub wide_continuation: bool,
}

/// Immutable point-in-time snapshot of the visible VT100 terminal grid and cursor state.
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct TerminalGrid {
    pub rows: u16,
    pub cols: u16,
    pub cells: Vec<TerminalCell>,
    pub cursor_row: u16,
    pub cursor_col: u16,
    pub cursor_visible: bool,
    pub scrollback_len: usize,
    pub scrollback_offset: usize,
    pub application_cursor: bool,
}

impl TerminalGrid {
    pub fn cell(&self, row: u16, col: u16) -> Option<&TerminalCell> {
        if row >= self.rows || col >= self.cols {
            return None;
        }
        self.cells
            .get(usize::from(row) * usize::from(self.cols) + usize::from(col))
    }

    /// Extracts plain text covered by the inclusive selection endpoints `a..=b`.
    pub fn extract_selection(&self, a: (u16, u16), b: (u16, u16)) -> String {
        if self.rows == 0 || self.cols == 0 {
            return String::new();
        }
        let clamp = |(r, c): (u16, u16)| (r.min(self.rows - 1), c.min(self.cols - 1));
        let (p0, p1) = (clamp(a), clamp(b));
        let (start, end) = if p0 <= p1 { (p0, p1) } else { (p1, p0) };

        let mut lines = Vec::with_capacity(usize::from(end.0 - start.0) + 1);
        for r in start.0..=end.0 {
            let c_start = if r == start.0 { start.1 } else { 0 };
            let c_end = if r == end.0 { end.1 } else { self.cols - 1 };
            let mut line = String::new();
            for c in c_start..=c_end {
                if let Some(cell) = self.cell(r, c) {
                    if cell.wide_continuation {
                        continue;
                    }
                    if cell.text.is_empty() {
                        line.push(' ');
                    } else {
                        line.push_str(&cell.text);
                    }
                }
            }
            let trimmed = line.trim_end_matches(' ');
            lines.push(trimmed.to_owned());
        }
        lines.join("\n")
    }

    /// Returns inclusive `((row, col_start), (row, col_end))` bounds of the token under `(row, col)`.
    pub fn word_bounds_at(&self, row: u16, col: u16) -> Option<((u16, u16), (u16, u16))> {
        let cell = self.cell(row, col)?;
        let is_word = |c: &TerminalCell| {
            c.text
                .chars()
                .next()
                .is_some_and(|ch| !ch.is_whitespace() && !ch.is_control())
        };
        if !is_word(cell) {
            return None;
        }
        let mut start = col;
        while start > 0 && self.cell(row, start - 1).is_some_and(is_word) {
            start -= 1;
        }
        let mut end = col;
        while end + 1 < self.cols && self.cell(row, end + 1).is_some_and(is_word) {
            end += 1;
        }
        Some(((row, start), (row, end)))
    }
}

fn new_vt100_parser(rows: u16, cols: u16) -> vt100::Parser {
    let r = NonZeroU16::new(rows.clamp(SERIAL_MIN_ROWS, SERIAL_MAX_ROWS))
        .unwrap_or(vt100::Parser::DEFAULT_ROWS);
    let c = NonZeroU16::new(cols.clamp(SERIAL_MIN_COLS, SERIAL_MAX_COLS))
        .unwrap_or(vt100::Parser::DEFAULT_COLS);
    vt100::Parser::new(r, c, SERIAL_SCROLLBACK_LINES)
}

fn screen_row_text(screen: &vt100::Screen, row: u16, cols: u16) -> String {
    let mut line = String::new();
    for col in 0..cols {
        if let Some(cell) = screen.cell(row, col) {
            if cell.is_wide_continuation() {
                continue;
            }
            if cell.has_contents() {
                line.push_str(cell.contents());
            } else {
                line.push(' ');
            }
        }
    }
    let trimmed_len = line.trim_end_matches(' ').len();
    line.truncate(trimmed_len);
    line
}

struct SerialShared {
    parser: Mutex<vt100::Parser>,
    rx_queue: Mutex<VecDeque<u8>>,
    rx_notify: Mutex<Option<Arc<AtomicBool>>>,
    tx_seq: AtomicU64,
    activity: AtomicBool,
    wake: Arc<dyn WakeSink>,
}

/// UI-side handle to a VM's built-in VT100 in-memory serial console stream (SCC Channel A).
#[derive(Clone)]
pub struct SerialConsoleHandle {
    shared: Arc<SerialShared>,
}

impl SerialConsoleHandle {
    pub fn new(wake: Arc<dyn WakeSink>) -> (Self, Box<dyn SerialBackend>) {
        let shared = Arc::new(SerialShared {
            parser: Mutex::new(new_vt100_parser(SERIAL_DEFAULT_ROWS, SERIAL_DEFAULT_COLS)),
            rx_queue: Mutex::new(VecDeque::with_capacity(256)),
            rx_notify: Mutex::new(None),
            tx_seq: AtomicU64::new(0),
            activity: AtomicBool::new(false),
            wake,
        });
        let handle = Self {
            shared: Arc::clone(&shared),
        };
        let backend = Box::new(InMemorySerialBackend { shared });
        (handle, backend)
    }

    /// Sends host bytes into the guest serial RX FIFO and wakes the VM worker immediately.
    pub fn send_bytes(&self, bytes: &[u8]) {
        if bytes.is_empty() {
            return;
        }
        {
            let mut rx = self.shared.rx_queue.lock().unwrap();
            rx.extend(bytes.iter().copied());
        }
        self.shared.activity.store(true, Ordering::Release);
        if let Some(flag) = self.shared.rx_notify.lock().unwrap().as_ref() {
            flag.store(true, Ordering::Release);
        }
    }

    pub fn tx_seq(&self) -> u64 {
        self.shared.tx_seq.load(Ordering::Acquire)
    }

    pub fn ptr_eq(&self, other: &Self) -> bool {
        Arc::ptr_eq(&self.shared, &other.shared)
    }

    pub fn take_activity(&self) -> bool {
        self.shared.activity.swap(false, Ordering::AcqRel)
    }

    /// Resizes the VT100 viewport (clamped to safe bounds), returning `true` if dimensions changed.
    pub fn set_size(&self, rows: u16, cols: u16) -> bool {
        let clamped_r = rows.clamp(SERIAL_MIN_ROWS, SERIAL_MAX_ROWS);
        let clamped_c = cols.clamp(SERIAL_MIN_COLS, SERIAL_MAX_COLS);
        let mut parser = self.shared.parser.lock().unwrap();
        let (cur_r, cur_c) = parser.screen().size();
        if cur_r.get() == clamped_r && cur_c.get() == clamped_c {
            return false;
        }
        if let (Some(nr), Some(nc)) = (NonZeroU16::new(clamped_r), NonZeroU16::new(clamped_c)) {
            parser.set_size(nr, nc);
            self.shared.tx_seq.fetch_add(1, Ordering::AcqRel);
            return true;
        }
        false
    }

    pub fn clear_output(&self) {
        let mut parser = self.shared.parser.lock().unwrap();
        let (rows, cols) = parser.screen().size();
        *parser = new_vt100_parser(rows.get(), cols.get());
        self.shared.tx_seq.fetch_add(1, Ordering::AcqRel);
    }

    /// Captures the visible terminal cell grid at `scrollback_offset` rows above the live screen.
    pub fn snapshot_grid(&self, scrollback_offset: usize) -> TerminalGrid {
        let mut parser = self.shared.parser.lock().unwrap();
        let screen = parser.screen_mut();
        let (rows_nz, cols_nz) = screen.size();
        let rows = rows_nz.get();
        let cols = cols_nz.get();
        let scrollback_len = screen.scrollback_len();

        screen.set_scrollback(scrollback_offset);
        let actual_offset = screen.scrollback();
        let (cursor_row, cursor_col) = screen.cursor_position();
        let cursor_visible = !screen.hide_cursor() && actual_offset == 0;
        let application_cursor = screen.application_cursor();

        let mut cells = Vec::with_capacity(usize::from(rows) * usize::from(cols));
        for r in 0..rows {
            for c in 0..cols {
                if let Some(cell) = screen.cell(r, c) {
                    cells.push(TerminalCell {
                        text: cell.contents().to_owned(),
                        fg: cell.fgcolor(),
                        bg: cell.bgcolor(),
                        bold: cell.bold(),
                        dim: cell.dim(),
                        italic: cell.italic(),
                        underline: cell.underline(),
                        inverse: cell.inverse(),
                        wide: cell.is_wide(),
                        wide_continuation: cell.is_wide_continuation(),
                    });
                } else {
                    cells.push(TerminalCell {
                        text: String::new(),
                        fg: vt100::Color::Default,
                        bg: vt100::Color::Default,
                        bold: false,
                        dim: false,
                        italic: false,
                        underline: false,
                        inverse: false,
                        wide: false,
                        wide_continuation: false,
                    });
                }
            }
        }
        screen.set_scrollback(0);

        TerminalGrid {
            rows,
            cols,
            cells,
            cursor_row,
            cursor_col,
            cursor_visible,
            scrollback_len,
            scrollback_offset: actual_offset,
            application_cursor,
        }
    }

    /// Exports the full terminal scrollback and live viewport as plain `\n`-separated text.
    pub fn output_text(&self) -> String {
        let mut parser = self.shared.parser.lock().unwrap();
        let screen = parser.screen_mut();
        let (rows_nz, cols_nz) = screen.size();
        let rows = rows_nz.get();
        let cols = cols_nz.get();
        let sb_len = screen.scrollback_len();

        let mut all_lines = Vec::with_capacity(sb_len + usize::from(rows));
        let mut remaining = sb_len;
        while remaining > 0 {
            let take = remaining.min(usize::from(rows));
            screen.set_scrollback(remaining);
            for r in 0..take {
                all_lines.push(screen_row_text(screen, r as u16, cols));
            }
            remaining -= take;
        }
        screen.set_scrollback(0);
        for r in 0..rows {
            all_lines.push(screen_row_text(screen, r, cols));
        }
        while all_lines.last().is_some_and(String::is_empty) {
            all_lines.pop();
        }
        all_lines.join("\n")
    }
}

struct InMemorySerialBackend {
    shared: Arc<SerialShared>,
}

impl SerialBackend for InMemorySerialBackend {
    fn write_tx(&mut self, byte: u8) {
        self.shared.parser.lock().unwrap().process(&[byte]);
        self.shared.activity.store(true, Ordering::Release);
        self.shared.tx_seq.fetch_add(1, Ordering::AcqRel);
        self.shared.wake.wake();
    }

    fn read_rx(&mut self) -> Option<u8> {
        let byte = self.shared.rx_queue.lock().unwrap().pop_front();
        if byte.is_some() {
            self.shared.activity.store(true, Ordering::Release);
        }
        byte
    }

    fn has_rx(&self) -> bool {
        !self.shared.rx_queue.lock().unwrap().is_empty()
    }

    fn set_rx_notify(&mut self, flag: Arc<AtomicBool>) {
        *self.shared.rx_notify.lock().unwrap() = Some(flag);
    }
}

struct FileSerialBackend {
    file: fs::File,
}

impl FileSerialBackend {
    fn open(path: &Path) -> Result<Self, String> {
        if let Some(parent) = path.parent().filter(|p| !p.as_os_str().is_empty()) {
            fs::create_dir_all(parent).map_err(|e| {
                format!(
                    "failed to create serial log dir '{}': {e}",
                    parent.display()
                )
            })?;
        }
        let file = OpenOptions::new()
            .create(true)
            .append(true)
            .open(path)
            .map_err(|e| format!("failed to open serial log '{}': {e}", path.display()))?;
        Ok(Self { file })
    }
}

impl SerialBackend for FileSerialBackend {
    fn write_tx(&mut self, byte: u8) {
        let _ = self.file.write_all(&[byte]);
        if byte == b'\n' || byte == b'\r' {
            let _ = self.file.flush();
        }
    }

    fn read_rx(&mut self) -> Option<u8> {
        None
    }

    fn has_rx(&self) -> bool {
        false
    }
}

struct TcpSerialShared {
    rx_queue: Mutex<VecDeque<u8>>,
    rx_notify: Mutex<Option<Arc<AtomicBool>>>,
    client_tx: Mutex<Option<TcpStream>>,
    shutdown: AtomicBool,
}

struct TcpSerialBackend {
    shared: Arc<TcpSerialShared>,
    port: u16,
    thread: Option<JoinHandle<()>>,
}

impl TcpSerialBackend {
    fn bind(port: u16) -> Result<Self, String> {
        let addr = SocketAddr::from((Ipv4Addr::LOCALHOST, port));
        let listener = TcpListener::bind(addr)
            .map_err(|e| format!("failed to bind serial TCP port {addr}: {e}"))?;
        let bound_port = listener.local_addr().map_or(port, |a| a.port());
        let shared = Arc::new(TcpSerialShared {
            rx_queue: Mutex::new(VecDeque::new()),
            rx_notify: Mutex::new(None),
            client_tx: Mutex::new(None),
            shutdown: AtomicBool::new(false),
        });
        let bg = Arc::clone(&shared);
        let thread = thread::Builder::new()
            .name(format!("rustyppc-serial-tcp-{bound_port}"))
            .spawn(move || run_tcp_serial_loop(listener, bg))
            .map_err(|e| format!("failed to spawn TCP serial thread: {e}"))?;
        Ok(Self {
            shared,
            port: bound_port,
            thread: Some(thread),
        })
    }
}

fn run_tcp_serial_loop(listener: TcpListener, shared: Arc<TcpSerialShared>) {
    let mut buf = [0u8; 256];
    while !shared.shutdown.load(Ordering::Acquire) {
        let Ok((mut stream, _)) = listener.accept() else {
            break;
        };
        if shared.shutdown.load(Ordering::Acquire) {
            break;
        }
        let _ = stream.set_nodelay(true);
        let _ = stream.set_read_timeout(Some(Duration::from_millis(50)));
        if let Ok(writer) = stream.try_clone() {
            *shared.client_tx.lock().unwrap() = Some(writer);
        }
        while !shared.shutdown.load(Ordering::Acquire) {
            match stream.read(&mut buf) {
                Ok(0) => break,
                Ok(n) => {
                    {
                        let mut q = shared.rx_queue.lock().unwrap();
                        q.extend(&buf[..n]);
                    }
                    if let Some(flag) = shared.rx_notify.lock().unwrap().as_ref() {
                        flag.store(true, Ordering::Release);
                    }
                }
                Err(e)
                    if e.kind() == io::ErrorKind::WouldBlock
                        || e.kind() == io::ErrorKind::TimedOut => {}
                Err(_) => break,
            }
        }
        *shared.client_tx.lock().unwrap() = None;
    }
}

impl SerialBackend for TcpSerialBackend {
    fn write_tx(&mut self, byte: u8) {
        let mut guard = self.shared.client_tx.lock().unwrap();
        if let Some(stream) = guard.as_mut()
            && stream.write_all(&[byte]).is_err()
        {
            *guard = None;
        }
    }

    fn read_rx(&mut self) -> Option<u8> {
        self.shared.rx_queue.lock().unwrap().pop_front()
    }

    fn has_rx(&self) -> bool {
        !self.shared.rx_queue.lock().unwrap().is_empty()
    }

    fn set_rx_notify(&mut self, flag: Arc<AtomicBool>) {
        *self.shared.rx_notify.lock().unwrap() = Some(flag);
    }
}

impl Drop for TcpSerialBackend {
    fn drop(&mut self) {
        self.shared.shutdown.store(true, Ordering::Release);
        let _ = TcpStream::connect(SocketAddr::from((Ipv4Addr::LOCALHOST, self.port)));
        if let Some(t) = self.thread.take() {
            let _ = t.join();
        }
    }
}

/// Non-blocking per-VM TCP GDB RSP server toggled at runtime.
pub struct UiGdbServer {
    listener: TcpListener,
    port: u16,
    client: Option<(TcpStream, SocketAddr)>,
}

impl UiGdbServer {
    pub fn bind(port: u16) -> Result<Self, String> {
        let addr = SocketAddr::from((Ipv4Addr::LOCALHOST, port));
        let listener = TcpListener::bind(addr)
            .map_err(|e| format!("failed to bind GDB listener on {addr}: {e}"))?;
        listener
            .set_nonblocking(true)
            .map_err(|e| format!("failed to set GDB listener non-blocking: {e}"))?;
        let bound_port = listener.local_addr().map_or(port, |a| a.port());
        Ok(Self {
            listener,
            port: bound_port,
            client: None,
        })
    }

    pub fn port(&self) -> u16 {
        self.port
    }

    pub fn peer_addr(&self) -> Option<SocketAddr> {
        self.client.as_ref().map(|(_, peer)| *peer)
    }

    pub fn poll(&mut self, handle: &VmHandle) -> bool {
        let mut changed = false;
        if self.client.is_none()
            && let Ok((stream, peer)) = self.listener.accept()
        {
            let _ = stream.set_nonblocking(true);
            let _ = stream.set_nodelay(true);
            self.client = Some((stream, peer));
            changed = true;
        }

        let Some((stream, _)) = &mut self.client else {
            return changed;
        };

        let mut buf = [0u8; 1024];
        match stream.read(&mut buf) {
            Ok(0) => {
                self.client = None;
                changed = true;
            }
            Ok(n) => {
                changed = true;
                if let Ok(out) = handle.gdb_feed(&buf[..n])
                    && !out.outgoing.is_empty()
                    && write_all_nonblocking(stream, &out.outgoing).is_err()
                {
                    self.client = None;
                }
            }
            Err(e) if e.kind() == io::ErrorKind::WouldBlock => {}
            Err(_) => {
                self.client = None;
                changed = true;
            }
        }
        changed
    }

    pub fn send_async(&mut self, bytes: &[u8]) {
        if bytes.is_empty() {
            return;
        }
        if let Some((stream, _)) = &mut self.client
            && write_all_nonblocking(stream, bytes).is_err()
        {
            self.client = None;
        }
    }
}

fn write_all_nonblocking(stream: &mut TcpStream, mut data: &[u8]) -> io::Result<()> {
    while !data.is_empty() {
        match stream.write(data) {
            Ok(0) => {
                return Err(io::Error::new(
                    io::ErrorKind::WriteZero,
                    "GDB socket closed",
                ));
            }
            Ok(n) => data = &data[n..],
            Err(e) if e.kind() == io::ErrorKind::WouldBlock => {
                thread::sleep(Duration::from_millis(1));
            }
            Err(e) => return Err(e),
        }
    }
    let _ = stream.flush();
    Ok(())
}

/// Live runtime state associated with one instantiated VM slug.
pub struct LiveVm {
    pub vm_id: VmId,
    events: Receiver<VmmEvent>,
    pub viewport: Option<DisplayViewport>,
    pub telemetry: VmTelemetry,
    pub serial_console: Option<SerialConsoleHandle>,
    pub serial_text_cache: String,
    serial_last_seq: u64,
    pub gdb: Option<UiGdbServer>,
    boot_chord_release_after_frames: Option<u64>,
    hdd_activity_until: Option<Instant>,
    cd_activity_until: Option<Instant>,
    fdd_activity_until: Option<Instant>,
    net_activity_until: Option<Instant>,
    last_hdd_io_ops: u64,
    last_cd_io_ops: u64,
    last_fdd_io_ops: u64,
    last_net_io_ops: u64,
    net_port: Option<(String, PortId)>,
    persisted: bool,
    pub trace_channel: TraceChannel,
    trace_wake_armed: Arc<AtomicBool>,
    pub trace_paused: bool,
    pub trace_filter: TraceFilter,
}

impl LiveVm {
    pub fn hdd_led_active(&self, now: Instant) -> bool {
        self.hdd_activity_until.is_some_and(|until| now < until)
    }

    pub fn cd_led_active(&self, now: Instant) -> bool {
        self.cd_activity_until.is_some_and(|until| now < until)
    }

    pub fn fdd_led_active(&self, now: Instant) -> bool {
        self.fdd_activity_until.is_some_and(|until| now < until)
    }

    pub fn net_led_active(&self, now: Instant) -> bool {
        self.net_activity_until.is_some_and(|until| now < until)
    }

    pub fn refresh_serial_cache(&mut self) -> bool {
        let Some(serial) = &self.serial_console else {
            return false;
        };
        let seq = serial.tx_seq();
        if seq != self.serial_last_seq {
            self.serial_text_cache = serial.output_text();
            self.serial_last_seq = seq;
            return true;
        }
        false
    }
}

/// Summary returned by [`VmRuntime::poll_all`].
#[derive(Default)]
pub struct PollSummary {
    pub changed: bool,
    pub faulted_slug: Option<String>,
    pub status_message: Option<String>,
    /// `(slug, slot_id)` pairs whose removable media was ejected by guest software.
    pub ejected_media: Vec<(String, String)>,
}

/// Coordinates the shared [`Vmm`] control plane and all concurrently active [`LiveVm`] instances.
pub struct VmRuntime {
    vmm: Vmm,
    live: BTreeMap<String, LiveVm>,
    audio: AudioMixer,
    wake: Arc<dyn WakeSink>,
}

impl VmRuntime {
    pub fn new(wake: Arc<dyn WakeSink>) -> Self {
        let mut factory = MachineFactory::new();
        register_default_boards(&mut factory);
        let mut devices = DeviceCatalog::new();
        rustyppc_machine::catalog::register_default_devices(&mut devices);
        let vmm = Vmm::new(factory, devices);
        Self {
            vmm,
            live: BTreeMap::new(),
            audio: AudioMixer::new(),
            wake,
        }
    }

    pub fn vmm(&self) -> &Vmm {
        &self.vmm
    }

    pub fn live(&self, slug: &str) -> Option<&LiveVm> {
        self.live.get(slug)
    }

    pub fn live_mut(&mut self, slug: &str) -> Option<&mut LiveVm> {
        self.live.get_mut(slug)
    }

    pub fn state_of(&self, slug: &str) -> Option<VmState> {
        self.live.get(slug).map(|vm| vm.telemetry.state)
    }

    pub fn is_live(&self, slug: &str) -> bool {
        self.live.contains_key(slug)
    }

    pub fn running_count(&self) -> usize {
        self.live
            .values()
            .filter(|vm| vm.telemetry.state == VmState::Running)
            .count()
    }

    pub fn any_running(&self) -> bool {
        self.running_count() > 0
    }

    pub fn any_gdb_active(&self) -> bool {
        self.live.values().any(|vm| vm.gdb.is_some())
    }

    /// Reconciles live VMM [`rustyppc_vmm::net::switch::VirtualSwitch`] instances with persisted specs.
    pub fn sync_switches(&mut self, specs: &[StoredVirtualSwitch]) {
        let mut desired = BTreeSet::new();
        for spec in specs {
            let Ok(cfg) = spec.to_switch_config() else {
                continue;
            };
            desired.insert(spec.id.clone());
            if let Some(existing) = self.vmm.switch(&spec.id) {
                existing.reconfigure(cfg);
            } else {
                let _ = self.vmm.create_switch(&spec.id, cfg);
            }
        }
        for info in self.vmm.list_switches() {
            if !desired.contains(&info.id.0) && info.ports.is_empty() {
                let _ = self.vmm.delete_switch(&info.id.0);
            }
        }
    }

    pub fn switch_info(&self, id: &str) -> Option<SwitchInfo> {
        self.vmm.switch(id).map(|sw| sw.info())
    }

    pub fn start_switch_pcap(&self, id: &str, path: &Path) -> Result<(), String> {
        let sw = self
            .vmm
            .switch(id)
            .ok_or_else(|| format!("Virtual switch '{id}' is not active."))?;
        sw.start_pcap_capture(path)
    }

    pub fn stop_switch_pcap(&self, id: &str) -> Result<(), String> {
        let sw = self
            .vmm
            .switch(id)
            .ok_or_else(|| format!("Virtual switch '{id}' is not active."))?;
        sw.stop_pcap_capture();
        Ok(())
    }

    /// Hot-swaps the virtual switch or toggles link carrier state on a running/paused VM.
    pub fn apply_live_ethernet(
        &mut self,
        slug: &str,
        label: &str,
        cfg: &EthernetConfig,
    ) -> Result<(), String> {
        let vm = self
            .live
            .get(slug)
            .ok_or_else(|| "VM is not active.".to_owned())?;
        let vm_id = vm.vm_id;
        let current_port = vm.net_port.clone();

        if let Some((ref cur_sw_id, port_id)) = current_port
            && cfg.switch_id.as_deref() == Some(cur_sw_id.as_str())
        {
            if let Some(sw) = self.vmm.switch(cur_sw_id) {
                sw.set_port_link(port_id, cfg.connected);
            }
            return Ok(());
        }

        let (backend, new_port): (Box<dyn NetBackend>, Option<(String, PortId)>) =
            if let Some(ref sw_id) = cfg.switch_id {
                let sw = self
                    .vmm
                    .switch(sw_id)
                    .ok_or_else(|| format!("Virtual switch '{sw_id}' not found."))?;
                let port = sw.attach_port(label);
                port.set_link_up(cfg.connected);
                let pid = port.port_id();
                (Box::new(port), Some((sw_id.clone(), pid)))
            } else {
                (Box::new(NullNet), None)
            };

        let handle = self
            .vmm
            .vm(vm_id)
            .ok_or_else(|| "VM handle not found.".to_owned())?;
        handle
            .replace_net_backend(GOSSAMER_ETH_SLOT, backend)
            .map_err(|e| format!("{e}"))?;
        if let Some(vm) = self.live.get_mut(slug) {
            vm.net_port = new_port;
        }
        Ok(())
    }

    /// Starts (or resumes) the VM identified by `profile` using one-shot `boot_mode`.
    pub fn start_or_resume(
        &mut self,
        profile: &VmProfile,
        lib: &VmLibrary,
        boot_mode: BootMode,
    ) -> Result<(), String> {
        if let Some(vm) = self.live.get(&profile.slug) {
            match vm.telemetry.state {
                VmState::Paused => {
                    if let Some(handle) = self.vmm.vm(vm.vm_id) {
                        handle.resume().map_err(|e| format!("{e}"))?;
                    }
                    return Ok(());
                }
                VmState::Running => return Ok(()),
                VmState::Stopped => {
                    // Tear down any stopped worker before cold-booting so SDRAM and devices start clean.
                    let _ = self.power_off(&profile.slug, lib);
                }
                other => {
                    return Err(format!("Cannot start VM while in state {other}"));
                }
            }
        }

        self.instantiate_vm(profile, lib, true, boot_mode)
    }

    fn instantiate_vm(
        &mut self,
        profile: &VmProfile,
        lib: &VmLibrary,
        auto_start: bool,
        boot_mode: BootMode,
    ) -> Result<(), String> {
        let desc = self
            .vmm
            .machine_catalog()
            .get(&profile.hardware.machine_id)
            .ok_or_else(|| {
                format!(
                    "Machine '{}' is not registered",
                    profile.hardware.machine_id
                )
            })?;

        let vm_dir = lib.vm_dir(&profile.slug);
        let resolved_rom = profile.resolved_rom_path(&vm_dir);
        if resolved_rom.is_none() && desc.rom.required {
            return Err(
                "Firmware ROM path is not configured — open Settings > Firmware.".to_owned(),
            );
        }

        let mut resources = BuildResources::default();
        let mut rom_size = None;
        if let Some(rom_path) = resolved_rom {
            let rom_bytes = fs::read(&rom_path)
                .map_err(|e| format!("Failed to read ROM '{}': {e}", rom_path.display()))?;
            rom_size = Some(rom_bytes.len());
            resources.rom = Some(Arc::from(rom_bytes));
        }

        if let Some(bytes) = read_optional_bytes(&lib.nvram_path(&profile.slug), "NVRAM")? {
            resources = resources.with_nvram(bytes);
        }
        if let Some(bytes) = read_optional_bytes(&lib.pram_path(&profile.slug), "PRAM")? {
            resources = resources.with_pram(bytes);
        }
        let rtc_mode = RtcClockMode::parse(&profile.hardware.rtc_clock).unwrap_or_default();
        resources = resources.with_rtc(current_mac_epoch_secs(rtc_mode));

        let serial_console = match profile.devices.serial_a.backend {
            SerialBackendKind::None => None,
            SerialBackendKind::Console => {
                let (handle, backend) = SerialConsoleHandle::new(Arc::clone(&self.wake));
                resources = resources.with_serial(0, backend);
                Some(handle)
            }
            SerialBackendKind::Tcp => {
                let backend = TcpSerialBackend::bind(profile.devices.serial_a.tcp_port)?;
                resources = resources.with_serial(0, Box::new(backend));
                None
            }
            SerialBackendKind::File => {
                let raw = profile.devices.serial_a.log_path.trim();
                let path = if raw.is_empty() {
                    vm_dir.join("serial-a.log")
                } else {
                    Path::new(raw).to_path_buf()
                };
                let backend = FileSerialBackend::open(&path)?;
                resources = resources.with_serial(0, Box::new(backend));
                None
            }
        };

        let eth = &profile.devices.ethernet;
        let mac = parse_mac_address(&eth.mac_address)
            .or_else(|_| parse_mac_address(&deterministic_mac_for_slug(&profile.slug)))
            .unwrap_or([0x00, 0x05, 0x02, 0x01, 0x02, 0x03]);
        resources = resources.with_net_mac(GOSSAMER_ETH_SLOT, mac);

        let mut net_port = None;
        if let Some(ref sw_id) = eth.switch_id
            && let Some(sw) = self.vmm.switch(sw_id)
        {
            let port = sw.attach_port(&profile.vm.name);
            port.set_link_up(eth.connected);
            let pid = port.port_id();
            resources = resources.with_net_backend(GOSSAMER_ETH_SLOT, Box::new(port));
            net_port = Some((sw_id.clone(), pid));
        }

        let spec = profile.to_machine_spec_in_dir(rom_size, Some(&vm_dir));
        let options = VmOptions {
            idle_policy: if profile.debug.fast_idle {
                IdlePolicy::InstantFastForward
            } else {
                IdlePolicy::RealtimePark {
                    max_park: Duration::from_millis(5),
                }
            },
            telemetry_interval: Some(Duration::from_millis(250)),
            trace_filter: profile.debug.trace_filter(),
            ..VmOptions::default()
        };

        let (vm_id, events) = self
            .vmm
            .create_vm(&spec, resources, options)
            .map_err(|e| format!("Failed to create VM: {e}"))?;

        let handle = self.vmm.vm(vm_id).expect("newly created VM exists");
        let viewport = handle.attach_display();
        let audio_consumer = handle.attach_audio();
        if let Some(ref vp) = viewport {
            let wake = Arc::clone(&self.wake);
            vp.set_frame_notify(Some(Arc::new(move || wake.wake())));
        }

        let trace_channel = handle.trace_channel();
        let trace_wake_armed = Arc::new(AtomicBool::new(false));
        {
            let wake = Arc::clone(&self.wake);
            let armed = Arc::clone(&trace_wake_armed);
            trace_channel.set_notify(Some(Arc::new(move || {
                if !armed.swap(true, Ordering::AcqRel) {
                    wake.wake();
                }
            })));
        }
        let trace_filter = trace_channel.filter();

        let hold_of = auto_start && boot_mode == BootMode::OpenFirmware;
        if hold_of {
            for key in OF_BOOT_CHORD {
                let _ = handle.send_input(HostInputEvent::Key { key, pressed: true });
            }
        }

        if auto_start {
            handle
                .start()
                .map_err(|e| format!("Failed to start VM: {e}"))?;
        }
        let telemetry = handle
            .telemetry()
            .map_err(|e| format!("Failed to query telemetry: {e}"))?;
        let release_after = hold_of.then_some(telemetry.presented_frames.saturating_add(2));

        if let Some(consumer) = audio_consumer {
            self.audio.attach(profile.slug.clone(), consumer);
        }

        self.live.insert(
            profile.slug.clone(),
            LiveVm {
                vm_id,
                events,
                viewport,
                telemetry,
                serial_console,
                serial_text_cache: String::new(),
                serial_last_seq: 0,
                gdb: None,
                boot_chord_release_after_frames: release_after,
                hdd_activity_until: None,
                cd_activity_until: None,
                fdd_activity_until: None,
                net_activity_until: None,
                last_hdd_io_ops: telemetry.hdd_io_ops,
                last_cd_io_ops: telemetry.cd_io_ops,
                last_fdd_io_ops: telemetry.fdd_io_ops,
                last_net_io_ops: telemetry.net_io_ops,
                net_port,
                persisted: false,
                trace_channel,
                trace_wake_armed,
                trace_paused: false,
                trace_filter,
            },
        );
        Ok(())
    }

    pub fn pause(&mut self, slug: &str) -> Result<(), String> {
        let vm = self
            .live
            .get(slug)
            .ok_or_else(|| "VM is not running".to_owned())?;
        let handle = self
            .vmm
            .vm(vm.vm_id)
            .ok_or_else(|| "VM handle missing".to_owned())?;
        handle.pause().map_err(|e| format!("Pause failed: {e}"))
    }

    pub fn reset(&mut self, slug: &str, hard: bool, boot_mode: BootMode) -> Result<(), String> {
        let vm_id = self
            .live
            .get(slug)
            .map(|v| v.vm_id)
            .ok_or_else(|| "VM is not active".to_owned())?;
        let handle = self
            .vmm
            .vm(vm_id)
            .ok_or_else(|| "VM handle missing".to_owned())?;
        handle
            .reset(hard)
            .map_err(|e| format!("Reset failed: {e}"))?;

        let hold_of = boot_mode == BootMode::OpenFirmware;
        if let Some(vm) = self.live.get_mut(slug) {
            vm.boot_chord_release_after_frames =
                hold_of.then_some(vm.telemetry.presented_frames.saturating_add(2));
        }
        if hold_of {
            for key in OF_BOOT_CHORD {
                let _ = handle.send_input(HostInputEvent::Key { key, pressed: true });
            }
        }
        Ok(())
    }

    /// Persists NVRAM/PRAM and latest preview PNG, then shuts down and destroys the VM worker.
    pub fn power_off(&mut self, slug: &str, lib: &VmLibrary) -> Result<(), String> {
        self.persist_vm_state(slug, lib);
        self.audio.detach(slug);
        if let Some(vm) = self.live.remove(slug) {
            self.vmm
                .destroy_vm(vm.vm_id)
                .map_err(|e| format!("Failed to destroy VM: {e}"))?;
        }
        Ok(())
    }

    pub fn send_input(&mut self, slug: &str, event: HostInputEvent) {
        if let Some(vm) = self.live.get(slug)
            && let Some(handle) = self.vmm.vm(vm.vm_id)
        {
            let _ = handle.send_input(event);
        }
    }

    pub fn tap_chord(&mut self, slug: &str, keys: &[HostKey]) {
        for &key in keys {
            self.send_input(slug, HostInputEvent::Key { key, pressed: true });
        }
        for &key in keys.iter().rev() {
            self.send_input(
                slug,
                HostInputEvent::Key {
                    key,
                    pressed: false,
                },
            );
        }
    }

    /// Captures an `RPS1` snapshot from a running or paused VM and persists it into `lib`.
    pub fn save_snapshot(
        &mut self,
        slug: &str,
        lib: &VmLibrary,
        name: String,
        notes: String,
        parent_id: Option<String>,
    ) -> Result<SnapshotEntry, String> {
        let vm = self
            .live
            .get(slug)
            .ok_or_else(|| "Start the VM before taking a snapshot.".to_owned())?;
        let handle = self
            .vmm
            .vm(vm.vm_id)
            .ok_or_else(|| "VM handle missing".to_owned())?;
        let blob = handle
            .save_snapshot()
            .map_err(|e| format!("Save snapshot failed: {e}"))?;

        let preview_owned = vm
            .viewport
            .as_ref()
            .and_then(|vp| vp.with_latest_frame(|fb, _| (fb.width, fb.height, fb.pixels.clone())));
        let preview_ref = preview_owned
            .as_ref()
            .map(|(w, h, px)| (*w, *h, px.as_slice()));

        lib.save_snapshot(slug, name, notes, parent_id, &blob.bytes, preview_ref)
    }

    /// Restores a persisted `RPS1` snapshot onto `profile` (instantiating a stopped VM if needed).
    pub fn restore_snapshot(
        &mut self,
        profile: &VmProfile,
        lib: &VmLibrary,
        snap_id: &str,
    ) -> Result<(), String> {
        let bytes = lib.load_snapshot_bytes(&profile.slug, snap_id)?;
        let blob =
            SnapshotBlob::from_bytes(bytes).map_err(|e| format!("Invalid snapshot file: {e}"))?;

        if !self.live.contains_key(&profile.slug) {
            self.instantiate_vm(profile, lib, false, BootMode::Normal)?;
        }
        let vm = self
            .live
            .get(&profile.slug)
            .ok_or_else(|| "VM failed to initialize".to_owned())?;
        let handle = self
            .vmm
            .vm(vm.vm_id)
            .ok_or_else(|| "VM handle missing".to_owned())?;

        if vm.telemetry.state == VmState::Running {
            handle
                .pause()
                .map_err(|e| format!("Failed to pause VM before restore: {e}"))?;
        }
        handle
            .restore_snapshot(blob)
            .map_err(|e| format!("Restore snapshot failed: {e}"))?;
        if let Some(vm) = self.live.get_mut(&profile.slug) {
            vm.telemetry.state = VmState::Paused;
            vm.boot_chord_release_after_frames = None;
        }
        Ok(())
    }

    /// Inserts a read-only optical disc image into a running or paused VM's storage slot.
    pub fn insert_media_image(
        &mut self,
        slug: &str,
        slot_id: &str,
        path: &Path,
    ) -> Result<(), String> {
        let vm = self
            .live
            .get(slug)
            .ok_or_else(|| "VM is not active.".to_owned())?;
        let handle = self
            .vmm
            .vm(vm.vm_id)
            .ok_or_else(|| "VM handle not found.".to_owned())?;
        handle
            .insert_media_image(slot_id, path)
            .map_err(|e| format!("{e}"))
    }

    /// Inserts a raw floppy disk image into a running or paused VM's floppy drive slot.
    pub fn insert_floppy_image(
        &mut self,
        slug: &str,
        slot_id: &str,
        path: &Path,
        read_only: bool,
    ) -> Result<(), String> {
        let vm = self
            .live
            .get(slug)
            .ok_or_else(|| "VM is not active.".to_owned())?;
        let handle = self
            .vmm
            .vm(vm.vm_id)
            .ok_or_else(|| "VM handle not found.".to_owned())?;
        handle
            .insert_floppy_image(slot_id, path, read_only)
            .map_err(|e| format!("{e}"))
    }

    /// Ejects removable media from a running or paused VM's storage slot.
    pub fn eject_media(&mut self, slug: &str, slot_id: &str) -> Result<(), String> {
        let vm = self
            .live
            .get(slug)
            .ok_or_else(|| "VM is not active.".to_owned())?;
        let handle = self
            .vmm
            .vm(vm.vm_id)
            .ok_or_else(|| "VM handle not found.".to_owned())?;
        handle.eject_media(slot_id).map_err(|e| format!("{e}"))
    }

    /// Starts or stops the per-VM TCP GDB RSP listener.
    pub fn toggle_gdb(&mut self, slug: &str, port: u16) -> Result<bool, String> {
        let vm = self
            .live
            .get_mut(slug)
            .ok_or_else(|| "Start the VM before enabling GDB server.".to_owned())?;
        if vm.gdb.is_some() {
            vm.gdb = None;
            return Ok(false);
        }
        let server = UiGdbServer::bind(port)?;
        vm.gdb = Some(server);
        Ok(true)
    }

    pub fn apply_trace_filter(&mut self, slug: &str, filter: TraceFilter) {
        if let Some(vm) = self.live.get_mut(slug) {
            vm.trace_filter = filter;
            vm.trace_channel.set_filter(filter);
        }
    }

    pub fn clear_trace(&mut self, slug: &str) {
        if let Some(vm) = self.live.get_mut(slug) {
            vm.trace_channel.clear();
        }
    }

    pub fn toggle_trace_paused(&mut self, slug: &str) -> Option<bool> {
        let vm = self.live.get_mut(slug)?;
        vm.trace_paused = !vm.trace_paused;
        Some(vm.trace_paused)
    }

    pub fn dump_trace(&self, slug: &str) -> Option<String> {
        self.live.get(slug).map(|vm| vm.trace_channel.dump_string())
    }

    /// Drains asynchronous [`VmmEvent`]s, serial logs, activity LEDs, and GDB sockets across all VMs.
    pub fn poll_all(&mut self, lib: &VmLibrary) -> PollSummary {
        let mut summary = PollSummary::default();
        let now = Instant::now();
        let slugs: Vec<String> = self.live.keys().cloned().collect();
        let mut to_persist = Vec::new();
        let mut to_power_off = Vec::new();

        for slug in slugs {
            let mut release_chord_vm_id = None;
            let Some(vm) = self.live.get_mut(&slug) else {
                continue;
            };

            if vm.refresh_serial_cache() {
                summary.changed = true;
            }
            if vm.trace_wake_armed.swap(false, Ordering::AcqRel) {
                summary.changed = true;
            }
            if vm
                .serial_console
                .as_ref()
                .is_some_and(SerialConsoleHandle::take_activity)
            {
                summary.changed = true;
            }

            while let Ok(ev) = vm.events.try_recv() {
                summary.changed = true;
                match ev {
                    VmmEvent::StateChanged { to, .. } => {
                        vm.telemetry.state = to;
                        if to != VmState::Running {
                            vm.telemetry.guest_fps_x10 = 0;
                            vm.telemetry.speed_percent = 0;
                            vm.telemetry.mips_x10 = 0;
                        }
                    }
                    VmmEvent::Telemetry { telemetry, .. } => {
                        if telemetry.hdd_io_ops > vm.last_hdd_io_ops {
                            vm.last_hdd_io_ops = telemetry.hdd_io_ops;
                            vm.hdd_activity_until = Some(now + LED_PULSE_DURATION);
                        }
                        if telemetry.cd_io_ops > vm.last_cd_io_ops {
                            vm.last_cd_io_ops = telemetry.cd_io_ops;
                            vm.cd_activity_until = Some(now + LED_PULSE_DURATION);
                        }
                        if telemetry.fdd_io_ops > vm.last_fdd_io_ops {
                            vm.last_fdd_io_ops = telemetry.fdd_io_ops;
                            vm.fdd_activity_until = Some(now + LED_PULSE_DURATION);
                        }
                        if telemetry.net_io_ops > vm.last_net_io_ops {
                            vm.last_net_io_ops = telemetry.net_io_ops;
                            vm.net_activity_until = Some(now + LED_PULSE_DURATION);
                        }
                        vm.telemetry = telemetry;
                        if let Some(target) = vm.boot_chord_release_after_frames
                            && vm.telemetry.presented_frames >= target
                        {
                            vm.boot_chord_release_after_frames = None;
                            release_chord_vm_id = Some(vm.vm_id);
                        }
                    }
                    VmmEvent::PowerOff { .. } => {
                        vm.telemetry.state = VmState::Stopped;
                        summary.status_message = Some(format!("'{slug}' powered off."));
                        to_power_off.push(slug.clone());
                    }
                    VmmEvent::BreakpointHit { cpu, pc, .. } => {
                        summary.status_message =
                            Some(format!("Breakpoint hit on cpu{} at {pc}", cpu.0));
                    }
                    VmmEvent::Faulted { reason, .. } => {
                        vm.telemetry.state = VmState::Faulted;
                        summary.faulted_slug = Some(slug.clone());
                        summary.status_message = Some(format!("VM Faulted: {reason}"));
                        to_persist.push(slug.clone());
                    }
                    VmmEvent::GdbOutput { bytes, .. } => {
                        if let Some(gdb) = &mut vm.gdb {
                            gdb.send_async(&bytes);
                        }
                    }
                    VmmEvent::MediaEjected { slot_id, .. } => {
                        summary.ejected_media.push((slug.clone(), slot_id.clone()));
                        summary.status_message =
                            Some(format!("Guest ejected media in '{slot_id}'."));
                    }
                }
            }

            if let Some(gdb) = &mut vm.gdb
                && let Some(handle) = self.vmm.vm(vm.vm_id)
                && gdb.poll(handle)
            {
                summary.changed = true;
            }

            if let Some(vm_id) = release_chord_vm_id
                && let Some(handle) = self.vmm.vm(vm_id)
            {
                for key in OF_BOOT_CHORD {
                    let _ = handle.send_input(HostInputEvent::Key {
                        key,
                        pressed: false,
                    });
                }
            }
        }

        for slug in to_persist {
            self.persist_vm_state(&slug, lib);
        }
        for slug in to_power_off {
            let _ = self.power_off(&slug, lib);
        }

        summary
    }

    /// Persists NVRAM/PRAM and previews and cleanly shuts down every live VM before exit.
    pub fn shutdown_all(&mut self, lib: &VmLibrary) {
        self.audio.clear();
        let slugs: Vec<String> = self.live.keys().cloned().collect();
        for slug in slugs {
            self.persist_vm_state(&slug, lib);
            if let Some(vm) = self.live.remove(&slug) {
                let _ = self.vmm.destroy_vm(vm.vm_id);
            }
        }
    }

    fn persist_vm_state(&mut self, slug: &str, lib: &VmLibrary) {
        let Some(vm) = self.live.get_mut(slug) else {
            return;
        };
        if vm.persisted {
            return;
        }
        if let Some(handle) = self.vmm.vm(vm.vm_id) {
            if let Ok(Some(bytes)) = handle.export_nvram() {
                let _ = write_atomic(&lib.nvram_path(slug), &bytes);
            }
            if let Ok(Some(bytes)) = handle.export_pram() {
                let _ = write_atomic(&lib.pram_path(slug), &bytes);
            }
        }
        if let Some(ref vp) = vm.viewport {
            vp.with_latest_frame(|fb, _| {
                let _ = lib.save_preview_png(slug, fb.width, fb.height, &fb.pixels);
            });
        }
        vm.persisted = true;
    }
}

fn read_optional_bytes(path: &Path, label: &str) -> Result<Option<Vec<u8>>, String> {
    match fs::read(path) {
        Ok(bytes) => Ok(Some(bytes)),
        Err(err) if err.kind() == io::ErrorKind::NotFound => Ok(None),
        Err(err) => Err(format!(
            "Failed to read {label} '{}': {err}",
            path.display()
        )),
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    struct FlagWake(Arc<AtomicBool>);

    impl WakeSink for FlagWake {
        fn wake(&self) {
            self.0.store(true, Ordering::Release);
        }
    }

    #[test]
    fn in_memory_serial_bridges_tx_rx_and_fires_wake_sink() {
        let woke = Arc::new(AtomicBool::new(false));
        let (handle, mut backend) = SerialConsoleHandle::new(Arc::new(FlagWake(Arc::clone(&woke))));

        let rx_flag = Arc::new(AtomicBool::new(false));
        backend.set_rx_notify(Arc::clone(&rx_flag));

        for &b in b"0 > \x1b[4C\x1b[J\r\n" {
            backend.write_tx(b);
        }
        assert!(woke.load(Ordering::Acquire));
        assert_eq!(handle.output_text(), "0 >");

        handle.send_bytes(b"printenv\r");
        assert!(rx_flag.load(Ordering::Acquire));
        assert!(backend.has_rx());
        let mut got = Vec::new();
        while let Some(b) = backend.read_rx() {
            got.push(b);
        }
        assert_eq!(got, b"printenv\r");
    }

    #[test]
    fn vt100_terminal_handles_cr_cuf_el_ich_dch_colors_and_scrollback() {
        let woke = Arc::new(AtomicBool::new(false));
        let (handle, mut backend) = SerialConsoleHandle::new(Arc::new(FlagWake(Arc::clone(&woke))));

        // Simulate Open Firmware 2.4 line editor redrawing the current line using CR + CSI C + CSI K.
        for &b in b"  ok\r\n0 > " {
            backend.write_tx(b);
        }
        for &b in b"\r\x1b[4Ca\x1b[K" {
            backend.write_tx(b);
        }
        for &b in b"\r\x1b[5Cb\x1b[K" {
            backend.write_tx(b);
        }
        for &b in b"\r\x1b[6Cc\x1b[K" {
            backend.write_tx(b);
        }
        for &b in b"\r\x1b[7Cd\x1b[K" {
            backend.write_tx(b);
        }
        let grid = handle.snapshot_grid(0);
        assert_eq!(handle.output_text(), "  ok\n0 > abcd");
        assert_eq!((grid.cursor_row, grid.cursor_col), (1, 8));

        // Move left 2 columns, insert 'X' with ICH (`CSI @`), then delete 'c' with DCH (`CSI P`).
        for &b in b"\x1b[2D\x1b[@X\x1b[P" {
            backend.write_tx(b);
        }
        let grid = handle.snapshot_grid(0);
        assert_eq!(handle.output_text(), "  ok\n0 > abXd");
        assert_eq!((grid.cursor_row, grid.cursor_col), (1, 7));

        // Verify ANSI SGR attributes, selection extraction, and double-click word bounds.
        for &b in b"\r\n\x1b[1;32;7mREADY\x1b[0m" {
            backend.write_tx(b);
        }
        let grid = handle.snapshot_grid(0);
        let c0 = grid.cell(2, 0).unwrap();
        assert_eq!(c0.text, "R");
        assert!(c0.bold);
        assert!(c0.inverse);
        assert_eq!(c0.fg, vt100::Color::Idx(2));
        assert_eq!(grid.word_bounds_at(2, 2), Some(((2, 0), (2, 4))));
        assert_eq!(grid.extract_selection((2, 0), (2, 4)), "READY");

        // Verify scrollback history accumulation and offset snapshots.
        assert!(handle.set_size(4, 40));
        for i in 0..8 {
            for b in format!("\r\nline-{i}").bytes() {
                backend.write_tx(b);
            }
        }
        let live = handle.snapshot_grid(0);
        assert!(live.scrollback_len >= 4);
        assert!(live.cursor_visible);
        let scrolled = handle.snapshot_grid(4);
        assert_eq!(scrolled.scrollback_offset, 4);
        assert!(!scrolled.cursor_visible);
        let full = handle.output_text();
        assert!(full.contains("line-0"));
        assert!(full.contains("line-7"));
    }
}
