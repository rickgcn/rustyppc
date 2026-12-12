//! Apple `BMAC` (Big MAC) 10Base-T Ethernet controller (`0x11000..=0x11FFF` inside Heathrow).
//!
//! Models the Heathrow onboard Ethernet MAC cell, its 16-byte-strided little-endian register file,
//! 93C46 serial station-address EEPROM (`SROMCSR`), IEEE 802.3u MII management interface
//! (`MIFCSR`) with an onboard 10Base-T PHY, 64-bit multicast hash filter, internal loopback,
//! IEEE 802.3 CRC32 FCS handling, and the `DBDMA` TX/RX channel targets (including BMAC's trailing
//! 2-byte receive frame status word).
//!
//! # Unimplemented Hardware Scope
//!
//! - **Half-duplex collision simulation**: Backoff timers, jam patterns, and collision counters
//!   (`NCCNT`, `NTCNT`, `EXCNT`, `LTCNT`, `DCNT`, `PAREG`) remain readable/writable registers but
//!   do not synthesize physical CSMA/CD wire collisions.
//! - **Internal FIFO diagnostics (`MEMADD`/`MEMDATAHI`/`MEMDATALO`)**: Retained for readback
//!   without exposing raw internal SRAM ring cells.
//! - **BMAC+ (`100Base-TX`) extensions**: Targets the original Heathrow `BMAC` (`CHIPID = 0x0001`).

use std::collections::VecDeque;
use std::sync::Arc;
use std::sync::atomic::AtomicBool;

use rustyppc_core::bus::{BusFault, BusResult};
use rustyppc_core::endian::AccessSize;
use rustyppc_core::irq::{IrqId, IrqSink};
use rustyppc_core::snapshot::{
    SnapshotError, SnapshotReader, SnapshotResult, SnapshotWriter, Snapshotable,
};
use rustyppc_core::time::VirtTime;
use rustyppc_debug::trace::{NullTrace, TraceKind, TraceLevel, TraceSink, TraceSubsystem};

use crate::dma::dbdma::{DbdmaStreamResult, DbdmaTarget};
use crate::net::{NetBackend, NullNet};

/// Default Gossamer station MAC address using Apple's historic `00:05:02` OUI.
pub const DEFAULT_MAC_ADDRESS: [u8; 6] = [0x00, 0x05, 0x02, 0x52, 0x50, 0x01];

/// Virtual-time latency for completing one `BMAC` TX `DBDMA` burst (`10 µs`).
pub const BMAC_TX_LATENCY_NS: u64 = 10_000;

/// Nominal 10Base-T Ethernet wire time per octet (`10 Mbps` = `800 ns/byte`).
const BMAC_10BASET_NS_PER_BYTE: u64 = 800;
/// Ethernet Layer 1/2 framing overhead per frame: 8 B preamble/SFD + 4 B FCS + 12 B IFG.
const ETHER_WIRE_OVERHEAD_BYTES: usize = 24;

/// Minimum Ethernet frame payload size before FCS (60 bytes; 64 bytes on the wire with 4-byte FCS).
const ETHER_MIN_WITHOUT_FCS: usize = 60;
/// Maximum accepted Ethernet frame size excluding FCS (standard 1514 + VLAN headroom).
const ETHER_MAX_WITHOUT_FCS: usize = 1522;
/// Maximum number of queued inbound frames held in the MAC receive FIFO.
const MAX_RX_FIFO_FRAMES: usize = 64;

/// `BMAC` TX `DBDMA` hardware status bit `S5` (`0x20`): TX FIFO ready / not full.
const TX_DMA_READY_BIT: u8 = 0x20;

/// Relative 16-byte-strided register offsets inside Heathrow's `0x11000..=0x11FFF` BMAC block.
pub mod reg {
    pub const XIFC: u64 = 0x000;
    pub const TXFIFOCSR: u64 = 0x100;
    pub const TXTH: u64 = 0x110;
    pub const RXFIFOCSR: u64 = 0x120;
    pub const MEMADD: u64 = 0x130;
    pub const MEMDATAHI: u64 = 0x140;
    pub const MEMDATALO: u64 = 0x150;
    pub const XCVRIF: u64 = 0x160;
    pub const CHIPID: u64 = 0x170;
    pub const MIFCSR: u64 = 0x180;
    pub const SROMCSR: u64 = 0x190;
    pub const TXPNTR: u64 = 0x1A0;
    pub const RXPNTR: u64 = 0x1B0;
    pub const STATUS: u64 = 0x200;
    pub const INTDISABLE: u64 = 0x210;

    pub const TXRST: u64 = 0x420;
    pub const TXCFG: u64 = 0x430;
    pub const IPG1: u64 = 0x440;
    pub const IPG2: u64 = 0x450;
    pub const ALIMIT: u64 = 0x460;
    pub const SLOT: u64 = 0x470;
    pub const PALEN: u64 = 0x480;
    pub const PAPAT: u64 = 0x490;
    pub const TXSFD: u64 = 0x4A0;
    pub const JAM: u64 = 0x4B0;
    pub const TXMAX: u64 = 0x4C0;
    pub const TXMIN: u64 = 0x4D0;
    pub const PAREG: u64 = 0x4E0;
    pub const DCNT: u64 = 0x4F0;
    pub const NCCNT: u64 = 0x500;
    pub const NTCNT: u64 = 0x510;
    pub const EXCNT: u64 = 0x520;
    pub const LTCNT: u64 = 0x530;
    pub const RSEED: u64 = 0x540;
    pub const TXSM: u64 = 0x550;

    pub const RXRST: u64 = 0x620;
    pub const RXCFG: u64 = 0x630;
    pub const RXMAX: u64 = 0x640;
    pub const RXMIN: u64 = 0x650;
    pub const MADD2: u64 = 0x660;
    pub const MADD1: u64 = 0x670;
    pub const MADD0: u64 = 0x680;
    pub const FRCNT: u64 = 0x690;
    pub const LECNT: u64 = 0x6A0;
    pub const AECNT: u64 = 0x6B0;
    pub const FECNT: u64 = 0x6C0;
    pub const RXSM: u64 = 0x6D0;
    pub const RXCV: u64 = 0x6E0;

    pub const BHASH3: u64 = 0x700;
    pub const BHASH2: u64 = 0x710;
    pub const BHASH1: u64 = 0x720;
    pub const BHASH0: u64 = 0x730;

    pub const AFR2: u64 = 0x740;
    pub const AFR1: u64 = 0x750;
    pub const AFR0: u64 = 0x760;
    pub const AFCR: u64 = 0x770;
}

/// Bit definitions for key `BMAC` control and status registers.
pub mod bits {
    pub const XIFC_TX_OUTPUT_ENABLE: u16 = 0x0001;
    pub const XIFC_XIF_LOOPBACK: u16 = 0x0002;
    pub const XIFC_MII_LOOPBACK: u16 = 0x0004;

    pub const TXFIFO_ENABLE: u16 = 0x0001;
    pub const RXFIFO_ENABLE: u16 = 0x0001;

    pub const XCVRIF_LINK_STATUS: u16 = 0x0100;

    pub const MIF_CLK: u16 = 0x0001;
    pub const MIF_DATA_OUT: u16 = 0x0002;
    pub const MIF_OUT_ENABLE: u16 = 0x0004;
    pub const MIF_DATA_IN: u16 = 0x0008;

    pub const SROM_CHIP_SELECT: u16 = 0x0001;
    pub const SROM_CLK: u16 = 0x0002;
    pub const SROM_DATA_OUT: u16 = 0x0004;
    pub const SROM_DATA_IN: u16 = 0x0008;

    pub const STATUS_FRAME_RECEIVED: u32 = 0x0000_0001;
    pub const STATUS_RX_OVERFLOW: u32 = 0x0000_0020;
    pub const STATUS_FRAME_SENT: u32 = 0x0000_0100;
    pub const STATUS_DISABLE_ALL: u32 = 0xFFFF_FFFF;

    pub const TXRST_RESET: u16 = 0x0001;
    pub const TXCFG_MAC_ENABLE: u16 = 0x0001;
    pub const TXCFG_NO_FCS: u16 = 0x0080;

    pub const RXCFG_MAC_ENABLE: u16 = 0x0001;
    pub const RXCFG_PROMISC: u16 = 0x0040;
    pub const RXCFG_CRC_NO_STRIP: u16 = 0x0100;
    pub const RXCFG_REJECT_OWN: u16 = 0x0200;
    pub const RXCFG_GRP_PROMISC: u16 = 0x0400;
    pub const RXCFG_HASH_FILTER: u16 = 0x0800;
}

/// Construction parameters for [`BMac`].
pub struct BMacConfig {
    pub irq: Arc<dyn IrqSink>,
    pub irq_line: IrqId,
    pub mac_address: [u8; 6],
    pub backend: Box<dyn NetBackend>,
    pub trace: Arc<dyn TraceSink>,
}

impl BMacConfig {
    pub fn disconnected(irq: Arc<dyn IrqSink>, irq_line: IrqId) -> Self {
        Self {
            irq,
            irq_line,
            mac_address: DEFAULT_MAC_ADDRESS,
            backend: Box::new(NullNet),
            trace: Arc::new(NullTrace),
        }
    }
}

/// Bit-banged 93C46 Microwire serial EEPROM backing `SROMCSR` (`0x190`).
#[derive(Debug, Clone)]
struct SromState {
    prev_csr: u16,
    phase: SromPhase,
    shift_in: u16,
    bits_in: u8,
    shift_out: u16,
    bits_out: u8,
    data_out_bit: bool,
}

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
enum SromPhase {
    Idle,
    OpcodeAndAddr,
    Reading,
    Done,
}

impl Default for SromState {
    fn default() -> Self {
        Self {
            prev_csr: 0,
            phase: SromPhase::Idle,
            shift_in: 0,
            bits_in: 0,
            shift_out: 0,
            bits_out: 0,
            data_out_bit: false,
        }
    }
}

impl SromState {
    fn reset(&mut self) {
        *self = Self::default();
    }

    fn write(&mut self, val: u16, mac: &[u8; 6]) {
        let cs = (val & bits::SROM_CHIP_SELECT) != 0;
        let clk = (val & bits::SROM_CLK) != 0;
        let prev_clk = (self.prev_csr & bits::SROM_CLK) != 0;
        let sdi = (val & bits::SROM_DATA_IN) != 0;
        self.prev_csr = val;

        if !cs {
            self.phase = SromPhase::Idle;
            self.shift_in = 0;
            self.bits_in = 0;
            self.shift_out = 0;
            self.bits_out = 0;
            self.data_out_bit = false;
            return;
        }

        // Sample on rising clock edge.
        if !prev_clk && clk {
            match self.phase {
                SromPhase::Idle => {
                    if sdi {
                        // Start bit detected; expect 2-bit opcode + 6-bit address (8 bits total).
                        self.phase = SromPhase::OpcodeAndAddr;
                        self.shift_in = 0;
                        self.bits_in = 0;
                    }
                }
                SromPhase::OpcodeAndAddr => {
                    self.shift_in = (self.shift_in << 1) | u16::from(sdi);
                    self.bits_in += 1;
                    if self.bits_in == 8 {
                        let opcode = (self.shift_in >> 6) & 0x3;
                        let addr = (self.shift_in & 0x3F) as usize;
                        if opcode == 0b10 {
                            self.shift_out = srom_word(mac, addr);
                            self.bits_out = 16;
                            self.phase = SromPhase::Reading;
                        } else {
                            self.phase = SromPhase::Done;
                        }
                    }
                }
                SromPhase::Reading => {
                    if self.bits_out > 0 {
                        self.data_out_bit = (self.shift_out & 0x8000) != 0;
                        self.shift_out <<= 1;
                        self.bits_out -= 1;
                        if self.bits_out == 0 {
                            self.phase = SromPhase::Done;
                        }
                    }
                }
                SromPhase::Done => {
                    self.data_out_bit = false;
                }
            }
        }
    }

    fn read(&self) -> u16 {
        let base = self.prev_csr & !bits::SROM_DATA_OUT;
        if self.data_out_bit {
            base | bits::SROM_DATA_OUT
        } else {
            base
        }
    }
}

/// Returns the 16-bit word stored at 93C46 word address `addr` for `mac`.
///
/// Words `10..=12` (`EnetAddressOffset / 2`) store the bit-reversed 6-byte station address,
/// matching the convention read by `bmac_get_station_address`.
fn srom_word(mac: &[u8; 6], addr: usize) -> u16 {
    match addr {
        10 => u16::from_le_bytes([mac[0].reverse_bits(), mac[1].reverse_bits()]),
        11 => u16::from_le_bytes([mac[2].reverse_bits(), mac[3].reverse_bits()]),
        12 => u16::from_le_bytes([mac[4].reverse_bits(), mac[5].reverse_bits()]),
        _ => 0,
    }
}

/// Bit-banged IEEE 802.3u MII Management Interface (`MIFCSR`) + onboard 10Base-T PHY.
#[derive(Debug, Clone)]
struct MiiPhyState {
    prev_csr: u16,
    preamble_ones: u8,
    phase: MiiPhase,
    shift_in: u32,
    bits_in: u8,
    is_read: bool,
    phy_addr: u8,
    reg_addr: u8,
    shift_out: u16,
    bits_out: u8,
    mdio_in_bit: bool,
    bmcr: u16,
    anar: u16,
    link_latched_low: bool,
}

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
enum MiiPhase {
    Preamble,
    Header,
    TurnaroundRead,
    ReadData,
    TurnaroundWrite,
    WriteData,
}

impl Default for MiiPhyState {
    fn default() -> Self {
        Self {
            prev_csr: 0,
            preamble_ones: 0,
            phase: MiiPhase::Preamble,
            shift_in: 0,
            bits_in: 0,
            is_read: false,
            phy_addr: 0,
            reg_addr: 0,
            shift_out: 0,
            bits_out: 0,
            mdio_in_bit: true,
            bmcr: 0x1000, // DP83840 reset default: Auto-Negotiation Enable (BMCR_AUTOEN)
            anar: 0x0061,
            link_latched_low: false,
        }
    }
}

impl MiiPhyState {
    fn reset(&mut self) {
        *self = Self::default();
    }

    fn read_phy_reg(&mut self, phy: u8, reg_idx: u8, link_up: bool) -> u16 {
        // Gossamer BMAC attaches a single onboard DP83840 PHY at MII address 0.
        if phy != 0 {
            return 0xFFFF;
        }
        match reg_idx {
            0 => self.bmcr & !0x8000, // BMCR (reset bit self-clears)
            1 => {
                // BMSR: 10Base-T HD/FD capable (0x1800) + MF preamble suppress (0x0040)
                // + Auto-Neg ability (0x0008) + Extended capability (0x0001).
                let effective_link = link_up && !self.link_latched_low;
                self.link_latched_low = !link_up;
                let mut val = 0x1849u16;
                if effective_link {
                    val |= 0x0024; // Auto-Neg Complete + Link Up
                }
                val
            }
            2 => 0x2000, // PHYIDR1: National Semiconductor OUI
            3 => 0x5C01, // PHYIDR2: DP83840
            4 => self.anar,
            5 if link_up => 0x0061, // Link partner 10Base-T HD/FD
            _ => 0x0000,
        }
    }

    fn write_phy_reg(&mut self, phy: u8, reg_idx: u8, val: u16) {
        if phy != 0 {
            return;
        }
        match reg_idx {
            0 => {
                if (val & 0x8000) != 0 {
                    // DP83840 reset self-clears BMCR_RESET and restores Auto-Negotiation Enable
                    // (0x1000); guests like NetBSD `mii_phy_reset` treat BMCR == 0x0000 as still
                    // resetting and spin until timeout.
                    self.bmcr = 0x1000 | (val & 0x0400);
                } else {
                    self.bmcr = val & !0x8200; // Auto-neg restart & reset self-clear
                }
            }
            4 => self.anar = val,
            _ => {}
        }
    }

    fn write(&mut self, val: u16, link_up: bool) {
        let clk = (val & bits::MIF_CLK) != 0;
        let prev_clk = (self.prev_csr & bits::MIF_CLK) != 0;
        let oe = (val & bits::MIF_OUT_ENABLE) != 0;
        let bit_out = (val & bits::MIF_DATA_OUT) != 0;
        self.prev_csr = val;

        // Rising edge of MDC clocks MDIO bits in/out.
        if !prev_clk && clk {
            match self.phase {
                MiiPhase::Preamble => {
                    self.mdio_in_bit = true;
                    if oe && bit_out {
                        self.preamble_ones = self.preamble_ones.saturating_add(1);
                    } else if oe && !bit_out && self.preamble_ones >= 16 {
                        // First bit of `01` start-of-frame delimiter.
                        self.phase = MiiPhase::Header;
                        self.shift_in = 0;
                        self.bits_in = 1;
                    } else {
                        self.preamble_ones = 0;
                    }
                }
                MiiPhase::Header => {
                    self.shift_in = (self.shift_in << 1) | u32::from(bit_out);
                    self.bits_in += 1;
                    // 2-bit ST (`01`) + 2-bit OP (`10`=R, `01`=W) + 5-bit PHY + 5-bit REG = 14 bits.
                    if self.bits_in == 14 {
                        let st = (self.shift_in >> 12) & 0x3;
                        let op = (self.shift_in >> 10) & 0x3;
                        self.phy_addr = ((self.shift_in >> 5) & 0x1F) as u8;
                        self.reg_addr = (self.shift_in & 0x1F) as u8;
                        if st == 0b01 && op == 0b10 {
                            self.is_read = true;
                            self.shift_out =
                                self.read_phy_reg(self.phy_addr, self.reg_addr, link_up);
                            self.bits_out = 16;
                            self.phase = MiiPhase::TurnaroundRead;
                            self.mdio_in_bit = self.phy_addr != 0;
                        } else if st == 0b01 && op == 0b01 {
                            self.is_read = false;
                            self.bits_in = 0;
                            self.shift_in = 0;
                            self.phase = MiiPhase::TurnaroundWrite;
                        } else {
                            self.phase = MiiPhase::Preamble;
                            self.preamble_ones = 0;
                        }
                    }
                }
                MiiPhase::TurnaroundRead => {
                    // Drive TA `0` bit on present PHY 0; leave high-Z (`1`) on absent PHYs.
                    self.mdio_in_bit = self.phy_addr != 0;
                    self.phase = MiiPhase::ReadData;
                }
                MiiPhase::ReadData => {
                    if self.bits_out > 0 {
                        self.mdio_in_bit = (self.shift_out & 0x8000) != 0;
                        self.shift_out <<= 1;
                        self.bits_out -= 1;
                    } else {
                        self.mdio_in_bit = true;
                        self.phase = MiiPhase::Preamble;
                        self.preamble_ones = 0;
                    }
                }
                MiiPhase::TurnaroundWrite => {
                    self.bits_in += 1;
                    if self.bits_in == 2 {
                        self.bits_in = 0;
                        self.shift_in = 0;
                        self.phase = MiiPhase::WriteData;
                    }
                }
                MiiPhase::WriteData => {
                    self.shift_in = (self.shift_in << 1) | u32::from(bit_out);
                    self.bits_in += 1;
                    if self.bits_in == 16 {
                        self.write_phy_reg(self.phy_addr, self.reg_addr, self.shift_in as u16);
                        self.phase = MiiPhase::Preamble;
                        self.preamble_ones = 0;
                    }
                }
            }
        }
    }

    fn read(&self) -> u16 {
        let base = self.prev_csr & !bits::MIF_DATA_IN;
        if self.mdio_in_bit {
            base | bits::MIF_DATA_IN
        } else {
            base
        }
    }
}

/// Apple Heathrow `BMAC` 10Base-T Ethernet MAC controller.
pub struct BMac {
    irq: Arc<dyn IrqSink>,
    irq_line: IrqId,
    trace: Arc<dyn TraceSink>,
    backend: Box<dyn NetBackend>,
    rx_notify: Option<Arc<AtomicBool>>,

    /// Factory station MAC address exposed via Heathrow `ENET_ROM` (`0x19000`) and `SROMCSR`.
    station_mac: [u8; 6],

    // Global / FIFO registers
    xifc: u16,
    tx_fifo_csr: u16,
    tx_th: u16,
    rx_fifo_csr: u16,
    mem_add: u16,
    mem_data_hi: u16,
    mem_data_lo: u16,
    xcvr_if: u16,
    tx_pntr: u16,
    rx_pntr: u16,
    status: u32,
    int_disable: u32,

    // TX registers
    tx_cfg: u16,
    ipg1: u16,
    ipg2: u16,
    alimit: u16,
    slot_time: u16,
    palen: u16,
    papat: u16,
    tx_sfd: u16,
    jam: u16,
    tx_max: u16,
    tx_min: u16,
    pareg: u16,
    dcnt: u16,
    nccnt: u16,
    ntcnt: u16,
    excnt: u16,
    ltcnt: u16,
    rseed: u16,

    // RX registers
    rx_cfg: u16,
    rx_max: u16,
    rx_min: u16,
    madd: [u16; 3],
    frcnt: u16,
    lecnt: u16,
    aecnt: u16,
    fecnt: u16,
    rxcv: u16,
    bhash: [u16; 4],
    afr: [u16; 3],
    afcr: u16,

    // Serial EEPROM & MII PHY state
    srom: SromState,
    phy: MiiPhyState,

    // Packet buffers & telemetry counters
    tx_frame_buf: Vec<u8>,
    rx_fifo: VecDeque<Vec<u8>>,
    /// Transient lookahead frame pulled from `backend` while pacing 10Base-T wire arrival
    /// (not serialized; keeps snapshot format unchanged).
    rx_staged: Option<Vec<u8>>,
    /// Earliest virtual time at which the next inbound wire frame may enter `rx_fifo`
    /// (transient; prevents zero-time bursts from overrunning small circular DBDMA RX rings).
    next_rx_ready: VirtTime,
    io_ops: u64,
}

impl BMac {
    pub fn new(cfg: BMacConfig) -> Self {
        let mut mac = Self {
            irq: cfg.irq,
            irq_line: cfg.irq_line,
            trace: cfg.trace,
            backend: cfg.backend,
            rx_notify: None,
            station_mac: cfg.mac_address,
            xifc: 0,
            tx_fifo_csr: 0,
            tx_th: 0,
            rx_fifo_csr: 0,
            mem_add: 0,
            mem_data_hi: 0,
            mem_data_lo: 0,
            xcvr_if: 0,
            tx_pntr: 0,
            rx_pntr: 0,
            status: 0,
            int_disable: bits::STATUS_DISABLE_ALL,
            tx_cfg: 0,
            ipg1: 8,
            ipg2: 4,
            alimit: 16,
            slot_time: 0x40,
            palen: 7,
            papat: 0x55,
            tx_sfd: 0xD5,
            jam: 4,
            tx_max: 1518,
            tx_min: 64,
            pareg: 0,
            dcnt: 0,
            nccnt: 0,
            ntcnt: 0,
            excnt: 0,
            ltcnt: 0,
            rseed: 0,
            rx_cfg: 0,
            rx_max: 1518,
            rx_min: 64,
            madd: [0; 3],
            frcnt: 0,
            lecnt: 0,
            aecnt: 0,
            fecnt: 0,
            rxcv: 0,
            bhash: [0; 4],
            afr: [0; 3],
            afcr: 0,
            srom: SromState::default(),
            phy: MiiPhyState::default(),
            tx_frame_buf: Vec::with_capacity(1536),
            rx_fifo: VecDeque::new(),
            rx_staged: None,
            next_rx_ready: VirtTime::ZERO,
            io_ops: 0,
        };
        mac.reset();
        mac
    }

    pub fn reset(&mut self) {
        self.xifc = 0;
        self.tx_fifo_csr = 0;
        self.tx_th = 4;
        self.rx_fifo_csr = 0;
        self.mem_add = 0;
        self.mem_data_hi = 0;
        self.mem_data_lo = 0;
        self.xcvr_if = 0;
        self.tx_pntr = 0;
        self.rx_pntr = 0;
        self.status = 0;
        self.int_disable = bits::STATUS_DISABLE_ALL;
        self.tx_cfg = 0;
        self.ipg1 = 8;
        self.ipg2 = 4;
        self.alimit = 16;
        self.slot_time = 0x40;
        self.palen = 7;
        self.papat = 0x55;
        self.tx_sfd = 0xD5;
        self.jam = 4;
        self.tx_max = 1518;
        self.tx_min = 64;
        self.pareg = 0;
        self.dcnt = 0;
        self.nccnt = 0;
        self.ntcnt = 0;
        self.excnt = 0;
        self.ltcnt = 0;
        self.rseed = 0;
        self.rx_cfg = 0;
        self.rx_max = 1518;
        self.rx_min = 64;
        self.madd = [
            u16::from_be_bytes([self.station_mac[0], self.station_mac[1]]),
            u16::from_be_bytes([self.station_mac[2], self.station_mac[3]]),
            u16::from_be_bytes([self.station_mac[4], self.station_mac[5]]),
        ];
        self.frcnt = 0;
        self.lecnt = 0;
        self.aecnt = 0;
        self.fecnt = 0;
        self.rxcv = 0;
        self.bhash = [0; 4];
        self.afr = [0; 3];
        self.afcr = 0;
        self.srom.reset();
        self.phy.reset();
        self.tx_frame_buf.clear();
        self.rx_fifo.clear();
        self.rx_staged = None;
        self.next_rx_ready = VirtTime::ZERO;
        self.sync_irq();
    }

    /// Returns the factory station MAC address burned into `ENET_ROM` and `SROM`.
    pub const fn station_mac(&self) -> [u8; 6] {
        self.station_mac
    }

    /// Reads one byte from Heathrow's `0x19000..=0x19FFF` 16-byte-strided `ENET_ROM` window.
    ///
    /// Apple Heathrow stores the 6 station address bytes bit-reversed at stride `0x10`.
    pub fn read_enet_rom(&self, rel: u64) -> u8 {
        let idx = ((rel >> 4) & 0xFF) as usize;
        if idx < 6 {
            self.station_mac[idx].reverse_bits()
        } else {
            0xFF
        }
    }

    /// Installs an atomic wake flag forwarded to the active [`NetBackend`].
    pub fn set_rx_notify(&mut self, notify: Arc<AtomicBool>) {
        self.backend.set_rx_notify(Arc::clone(&notify));
        self.rx_notify = Some(notify);
    }

    /// Hot-swaps the attached host [`NetBackend`] (simulates moving/unplugging the cable).
    pub fn replace_backend(&mut self, mut backend: Box<dyn NetBackend>) {
        if let Some(ref notify) = self.rx_notify {
            backend.set_rx_notify(Arc::clone(notify));
        }
        self.backend = backend;
        self.rx_staged = None;
        self.next_rx_ready = VirtTime::ZERO;
    }

    /// Total number of Ethernet frames transmitted or received (for host activity LEDs).
    pub const fn io_ops(&self) -> u64 {
        self.io_ops
    }

    /// Returns whether at least one filtered receive frame is waiting for `DBDMA` Ch 3.
    pub fn has_rx_frame(&self) -> bool {
        !self.rx_fifo.is_empty()
    }

    /// Returns the earliest virtual-time deadline at which a paced inbound frame is due.
    pub fn next_rx_deadline(&self, now: VirtTime) -> Option<VirtTime> {
        if (self.rx_cfg & bits::RXCFG_MAC_ENABLE) != 0
            && self.rx_fifo.is_empty()
            && self.rx_staged.is_some()
        {
            Some(if self.next_rx_ready > now {
                self.next_rx_ready
            } else {
                now
            })
        } else {
            None
        }
    }

    /// Drains newly arrived frames from the attached [`NetBackend`] into the RX FIFO.
    ///
    /// Leaves frames queued in the backend while `RXCFG.MAC_ENABLE` is cleared so polled drivers
    /// that disable RX between packet reads do not lose low-latency replies from virtual switches.
    /// When virtual time is advancing (`now != VirtTime::ZERO`), paces inbound frames at nominal
    /// 10Base-T wire speed (`10 Mbps`) so large host TCP bursts do not wrap small circular guest
    /// `DBDMA` RX rings (such as NetBSD `if_bm`'s 16-entry ring) before the CPU handles `IRQ 33`.
    ///
    /// Returns `true` if at least one accepted frame is queued for `DBDMA` delivery.
    pub fn poll_backend(&mut self, now: VirtTime) -> bool {
        if (self.rx_cfg & bits::RXCFG_MAC_ENABLE) == 0 {
            return !self.rx_fifo.is_empty();
        }
        if now == VirtTime::ZERO {
            if let Some(frame) = self.rx_staged.take() {
                self.enqueue_inbound_frame(&frame, false, now);
            }
            while let Some(frame) = self.backend.try_recv_frame() {
                self.enqueue_inbound_frame(&frame, false, now);
            }
            return !self.rx_fifo.is_empty();
        }

        if !self.rx_fifo.is_empty() {
            return true;
        }
        if now < self.next_rx_ready {
            if self.rx_staged.is_none() {
                self.rx_staged = self.backend.try_recv_frame();
            }
            return false;
        }

        while let Some(frame) = self
            .rx_staged
            .take()
            .or_else(|| self.backend.try_recv_frame())
        {
            if self.enqueue_inbound_frame(&frame, false, now) {
                self.next_rx_ready = now.saturating_add(wire_frame_duration_ns(frame.len()));
                if self.rx_staged.is_none() {
                    self.rx_staged = self.backend.try_recv_frame();
                }
                break;
            }
        }
        !self.rx_fifo.is_empty()
    }

    /// Reads a little-endian `BMAC` register at offset `0x000..=0xFFF`.
    pub fn read_reg(&mut self, rel: u64, size: AccessSize, now: VirtTime) -> BusResult<u64> {
        let reg_base = rel & 0x0FF0;
        let lane = (rel & 0x3) as usize;
        let word = self.read_reg_u32(reg_base, now);
        extract_le_lane(word, lane, size)
    }

    /// Writes a little-endian `BMAC` register at offset `0x000..=0xFFF`.
    pub fn write_reg(
        &mut self,
        rel: u64,
        size: AccessSize,
        value: u64,
        now: VirtTime,
    ) -> BusResult<()> {
        let reg_base = rel & 0x0FF0;
        let lane = (rel & 0x3) as usize;
        let cur = if reg_base == reg::STATUS {
            0
        } else {
            self.peek_reg_u32(reg_base)
        };
        let merged = merge_le_lane(cur, lane, size, value)?;
        self.write_reg_u32(reg_base, merged, now);
        Ok(())
    }

    /// Returns the `DBDMA` TX target view for Heathrow channel 2.
    pub fn tx_dma_target(&mut self, now: VirtTime) -> BMacTxTarget<'_> {
        BMacTxTarget { mac: self, now }
    }

    /// Returns the `DBDMA` hardware status bit mask/value `(mask, value)` for TX channel 2.
    pub const fn tx_dma_status_bits(&self) -> (u8, u8) {
        (TX_DMA_READY_BIT, TX_DMA_READY_BIT)
    }

    /// Returns the `DBDMA` RX target view for Heathrow channel 3.
    pub fn rx_dma_target(&mut self, now: VirtTime) -> BMacRxTarget<'_> {
        BMacRxTarget { mac: self, now }
    }

    fn peek_reg_u32(&self, reg_base: u64) -> u32 {
        match reg_base {
            reg::XIFC => u32::from(self.xifc),
            reg::TXFIFOCSR => u32::from(self.tx_fifo_csr),
            reg::TXTH => u32::from(self.tx_th),
            reg::RXFIFOCSR => u32::from(self.rx_fifo_csr),
            reg::MEMADD => u32::from(self.mem_add),
            reg::MEMDATAHI => u32::from(self.mem_data_hi),
            reg::MEMDATALO => u32::from(self.mem_data_lo),
            reg::XCVRIF => {
                // On Apple Heathrow BMAC, XCVRIF bit 8 (`LinkStatus`) is active-low:
                // 0 = 10Base-T link carrier detected, 1 = no link.
                let mut v = self.xcvr_if & !bits::XCVRIF_LINK_STATUS;
                if !self.backend.link_up() {
                    v |= bits::XCVRIF_LINK_STATUS;
                }
                u32::from(v)
            }
            reg::CHIPID => 0x0001, // Original Heathrow BMAC revision
            reg::MIFCSR => u32::from(self.phy.read()),
            reg::SROMCSR => u32::from(self.srom.read()),
            reg::TXPNTR => u32::from(self.tx_pntr),
            reg::RXPNTR => u32::from(self.rx_pntr),
            reg::STATUS => self.status,
            reg::INTDISABLE => self.int_disable,
            reg::TXRST => 0, // TX reset self-clears immediately
            reg::TXCFG => u32::from(self.tx_cfg),
            reg::IPG1 => u32::from(self.ipg1),
            reg::IPG2 => u32::from(self.ipg2),
            reg::ALIMIT => u32::from(self.alimit),
            reg::SLOT => u32::from(self.slot_time),
            reg::PALEN => u32::from(self.palen),
            reg::PAPAT => u32::from(self.papat),
            reg::TXSFD => u32::from(self.tx_sfd),
            reg::JAM => u32::from(self.jam),
            reg::TXMAX => u32::from(self.tx_max),
            reg::TXMIN => u32::from(self.tx_min),
            reg::PAREG => u32::from(self.pareg),
            reg::DCNT => u32::from(self.dcnt),
            reg::NCCNT => u32::from(self.nccnt),
            reg::NTCNT => u32::from(self.ntcnt),
            reg::EXCNT => u32::from(self.excnt),
            reg::LTCNT => u32::from(self.ltcnt),
            reg::RSEED => u32::from(self.rseed),
            reg::TXSM => 0,
            reg::RXRST => 0,
            reg::RXCFG => u32::from(self.rx_cfg),
            reg::RXMAX => u32::from(self.rx_max),
            reg::RXMIN => u32::from(self.rx_min),
            reg::MADD2 => u32::from(self.madd[2]),
            reg::MADD1 => u32::from(self.madd[1]),
            reg::MADD0 => u32::from(self.madd[0]),
            reg::FRCNT => u32::from(self.frcnt),
            reg::LECNT => u32::from(self.lecnt),
            reg::AECNT => u32::from(self.aecnt),
            reg::FECNT => u32::from(self.fecnt),
            reg::RXSM => 0,
            reg::RXCV => u32::from(self.rxcv),
            reg::BHASH3 => u32::from(self.bhash[3]),
            reg::BHASH2 => u32::from(self.bhash[2]),
            reg::BHASH1 => u32::from(self.bhash[1]),
            reg::BHASH0 => u32::from(self.bhash[0]),
            reg::AFR2 => u32::from(self.afr[2]),
            reg::AFR1 => u32::from(self.afr[1]),
            reg::AFR0 => u32::from(self.afr[0]),
            reg::AFCR => u32::from(self.afcr),
            _ => 0,
        }
    }

    fn read_reg_u32(&mut self, reg_base: u64, _now: VirtTime) -> u32 {
        if reg_base == reg::STATUS {
            let val = self.status;
            self.status = 0;
            self.sync_irq();
            return val;
        }
        self.peek_reg_u32(reg_base)
    }

    fn write_reg_u32(&mut self, reg_base: u64, val: u32, now: VirtTime) {
        let v16 = val as u16;
        match reg_base {
            reg::XIFC => self.xifc = v16,
            reg::TXFIFOCSR => {
                self.tx_fifo_csr = v16;
                if (v16 & bits::TXFIFO_ENABLE) == 0 {
                    self.tx_frame_buf.clear();
                }
            }
            reg::TXTH => self.tx_th = v16,
            reg::RXFIFOCSR => {
                self.rx_fifo_csr = v16;
                if (v16 & bits::RXFIFO_ENABLE) == 0 {
                    self.rx_fifo.clear();
                }
            }
            reg::MEMADD => self.mem_add = v16,
            reg::MEMDATAHI => self.mem_data_hi = v16,
            reg::MEMDATALO => self.mem_data_lo = v16,
            reg::XCVRIF => self.xcvr_if = v16,
            reg::MIFCSR => self.phy.write(v16, self.backend.link_up()),
            reg::SROMCSR => self.srom.write(v16, &self.station_mac),
            reg::TXPNTR => self.tx_pntr = v16,
            reg::RXPNTR => self.rx_pntr = v16,
            reg::STATUS => {
                // STATUS is read-to-clear; ignore writes.
            }
            reg::INTDISABLE => {
                self.int_disable = val;
                self.sync_irq();
            }
            reg::TXRST => {
                if (v16 & bits::TXRST_RESET) != 0 {
                    self.tx_frame_buf.clear();
                    self.tx_pntr = 0;
                    if self
                        .trace
                        .is_enabled(TraceSubsystem::NET, TraceLevel::Debug)
                    {
                        self.trace.record(
                            now,
                            None,
                            TraceSubsystem::NET,
                            TraceLevel::Debug,
                            TraceKind::Text("BMAC TX reset".to_owned()),
                        );
                    }
                }
            }
            reg::TXCFG => self.tx_cfg = v16,
            reg::IPG1 => self.ipg1 = v16,
            reg::IPG2 => self.ipg2 = v16,
            reg::ALIMIT => self.alimit = v16,
            reg::SLOT => self.slot_time = v16,
            reg::PALEN => self.palen = v16,
            reg::PAPAT => self.papat = v16,
            reg::TXSFD => self.tx_sfd = v16,
            reg::JAM => self.jam = v16,
            reg::TXMAX => self.tx_max = v16,
            reg::TXMIN => self.tx_min = v16,
            reg::PAREG => self.pareg = v16,
            reg::DCNT => self.dcnt = v16,
            reg::NCCNT => self.nccnt = v16,
            reg::NTCNT => self.ntcnt = v16,
            reg::EXCNT => self.excnt = v16,
            reg::LTCNT => self.ltcnt = v16,
            reg::RSEED => self.rseed = v16,
            reg::RXRST => {
                self.rx_fifo.clear();
                self.rx_staged = None;
                self.next_rx_ready = VirtTime::ZERO;
                self.rx_pntr = 0;
                if self
                    .trace
                    .is_enabled(TraceSubsystem::NET, TraceLevel::Debug)
                {
                    self.trace.record(
                        now,
                        None,
                        TraceSubsystem::NET,
                        TraceLevel::Debug,
                        TraceKind::Text("BMAC RX reset".to_owned()),
                    );
                }
            }
            reg::RXCFG => self.rx_cfg = v16,
            reg::RXMAX => self.rx_max = v16,
            reg::RXMIN => self.rx_min = v16,
            reg::MADD2 => self.madd[2] = v16,
            reg::MADD1 => self.madd[1] = v16,
            reg::MADD0 => self.madd[0] = v16,
            reg::FRCNT => self.frcnt = v16,
            reg::LECNT => self.lecnt = v16,
            reg::AECNT => self.aecnt = v16,
            reg::FECNT => self.fecnt = v16,
            reg::RXCV => self.rxcv = v16,
            reg::BHASH3 => self.bhash[3] = v16,
            reg::BHASH2 => self.bhash[2] = v16,
            reg::BHASH1 => self.bhash[1] = v16,
            reg::BHASH0 => self.bhash[0] = v16,
            reg::AFR2 => self.afr[2] = v16,
            reg::AFR1 => self.afr[1] = v16,
            reg::AFR0 => self.afr[0] = v16,
            reg::AFCR => self.afcr = v16,
            _ => {}
        }
    }

    fn sync_irq(&self) {
        let active = (self.status & !self.int_disable) != 0;
        self.irq.set_level(self.irq_line, active);
    }

    fn raise_status(&mut self, flag: u32) {
        self.status |= flag;
        self.sync_irq();
    }

    fn configured_mac(&self) -> [u8; 6] {
        let b0 = self.madd[0].to_be_bytes();
        let b1 = self.madd[1].to_be_bytes();
        let b2 = self.madd[2].to_be_bytes();
        [b0[0], b0[1], b1[0], b1[1], b2[0], b2[1]]
    }

    fn is_loopback(&self) -> bool {
        (self.xifc & (bits::XIFC_XIF_LOOPBACK | bits::XIFC_MII_LOOPBACK)) != 0
            || (self.phy.bmcr & 0x4000) != 0
    }

    fn accept_frame(&self, frame: &[u8], from_loopback: bool) -> bool {
        if frame.len() < 14 {
            return false;
        }
        if (self.rx_cfg & bits::RXCFG_MAC_ENABLE) == 0 {
            return false;
        }
        let dst = &frame[0..6];
        let src = &frame[6..12];
        let own = self.configured_mac();

        if !from_loopback && (self.rx_cfg & bits::RXCFG_REJECT_OWN) != 0 && src == own {
            return false;
        }
        if (self.rx_cfg & bits::RXCFG_PROMISC) != 0 {
            return true;
        }
        // Broadcast is always accepted.
        if dst == [0xFF; 6] {
            return true;
        }
        // Multicast address (bit 0 of first octet set).
        if (dst[0] & 0x01) != 0 {
            if (self.rx_cfg & bits::RXCFG_GRP_PROMISC) != 0 {
                return true;
            }
            if (self.rx_cfg & bits::RXCFG_HASH_FILTER) != 0 {
                let idx = (ether_crc32_le(dst) >> 26) as usize;
                let word = self.bhash[idx >> 4];
                return ((word >> (idx & 0xF)) & 1) != 0;
            }
            return false;
        }
        // Unicast match against programmed MADD0..2.
        dst == own
    }

    fn enqueue_inbound_frame(&mut self, raw_l2: &[u8], from_loopback: bool, now: VirtTime) -> bool {
        if !self.accept_frame(raw_l2, from_loopback) {
            return false;
        }
        if self.rx_fifo.len() >= MAX_RX_FIFO_FRAMES {
            self.raise_status(bits::STATUS_RX_OVERFLOW);
            return true;
        }

        let payload_len = raw_l2.len().min(ETHER_MAX_WITHOUT_FCS);
        let padded_len = payload_len.max(ETHER_MIN_WITHOUT_FCS);
        let include_fcs = (self.rx_cfg & bits::RXCFG_CRC_NO_STRIP) != 0;
        let wire_len = padded_len + if include_fcs { 4 } else { 0 };

        let mut dma_frame = Vec::with_capacity(wire_len + 2);
        dma_frame.extend_from_slice(&raw_l2[..payload_len]);
        dma_frame.resize(padded_len, 0);
        if include_fcs {
            let fcs = ieee8023_fcs(&dma_frame[..padded_len]);
            dma_frame.extend_from_slice(&fcs.to_le_bytes());
        }
        // Trailing 2-byte big-endian BMAC receive frame status word
        // (bit 15 = error, low 14 bits = frame byte count including FCS).
        let status_word = (wire_len as u16) & 0x3FFF;
        dma_frame.extend_from_slice(&status_word.to_be_bytes());

        self.rx_fifo.push_back(dma_frame);
        self.frcnt = self.frcnt.wrapping_add(1);
        self.io_ops = self.io_ops.saturating_add(1);
        self.raise_status(bits::STATUS_FRAME_RECEIVED);

        if self
            .trace
            .is_enabled(TraceSubsystem::NET, TraceLevel::Debug)
        {
            self.trace.record(
                now,
                None,
                TraceSubsystem::NET,
                TraceLevel::Debug,
                TraceKind::Text(format!(
                    "BMAC RX frame len={} dst={:02X}:{:02X}:{:02X}:{:02X}:{:02X}:{:02X}",
                    payload_len, raw_l2[0], raw_l2[1], raw_l2[2], raw_l2[3], raw_l2[4], raw_l2[5]
                )),
            );
        }
        true
    }

    fn finish_tx_frame(&mut self, now: VirtTime) {
        if self.tx_frame_buf.is_empty() {
            return;
        }
        let mut frame = std::mem::take(&mut self.tx_frame_buf);
        if (self.tx_cfg & bits::TXCFG_NO_FCS) != 0 && frame.len() >= 18 {
            frame.truncate(frame.len() - 4);
        }
        if frame.len() < ETHER_MIN_WITHOUT_FCS {
            frame.resize(ETHER_MIN_WITHOUT_FCS, 0);
        }

        self.io_ops = self.io_ops.saturating_add(1);
        self.raise_status(bits::STATUS_FRAME_SENT);

        if self
            .trace
            .is_enabled(TraceSubsystem::NET, TraceLevel::Debug)
            && frame.len() >= 14
        {
            self.trace.record(
                now,
                None,
                TraceSubsystem::NET,
                TraceLevel::Debug,
                TraceKind::Text(format!(
                    "BMAC TX frame len={} dst={:02X}:{:02X}:{:02X}:{:02X}:{:02X}:{:02X}",
                    frame.len(),
                    frame[0],
                    frame[1],
                    frame[2],
                    frame[3],
                    frame[4],
                    frame[5]
                )),
            );
        }

        if self.is_loopback() {
            let _ = self.enqueue_inbound_frame(&frame, true, now);
        } else if (self.tx_cfg & bits::TXCFG_MAC_ENABLE) != 0
            && (self.xifc & bits::XIFC_TX_OUTPUT_ENABLE) != 0
            && self.backend.link_up()
        {
            self.backend.send_frame(&frame);
        }
    }
}

/// `DBDMA` channel 2 (`BMAC_TX`) stream target view into [`BMac`].
pub struct BMacTxTarget<'a> {
    mac: &'a mut BMac,
    now: VirtTime,
}

impl DbdmaTarget for BMacTxTarget<'_> {
    fn dma_read(&mut self, _key: u8, _buf: &mut [u8], _is_last: bool) -> DbdmaStreamResult {
        DbdmaStreamResult::Error
    }

    fn dma_write(&mut self, _key: u8, data: &[u8], is_last: bool) -> DbdmaStreamResult {
        let remaining_cap = ETHER_MAX_WITHOUT_FCS
            .saturating_add(4)
            .saturating_sub(self.mac.tx_frame_buf.len());
        let take = data.len().min(remaining_cap);
        self.mac.tx_frame_buf.extend_from_slice(&data[..take]);
        if is_last {
            self.mac.finish_tx_frame(self.now);
        }
        DbdmaStreamResult::Progress {
            transferred: data.len(),
            end_of_record: is_last,
        }
    }

    fn device_status_bits(&self) -> Option<(u8, u8)> {
        Some(self.mac.tx_dma_status_bits())
    }
}

/// `DBDMA` channel 3 (`BMAC_RX`) stream target view into [`BMac`].
pub struct BMacRxTarget<'a> {
    mac: &'a mut BMac,
    now: VirtTime,
}

impl DbdmaTarget for BMacRxTarget<'_> {
    fn dma_read(&mut self, _key: u8, buf: &mut [u8], _is_last: bool) -> DbdmaStreamResult {
        if self.mac.rx_fifo.is_empty() {
            self.mac.poll_backend(self.now);
        }
        let Some(frame) = self.mac.rx_fifo.pop_front() else {
            return DbdmaStreamResult::Stalled;
        };
        if self.now != VirtTime::ZERO {
            let min_next = self
                .now
                .saturating_add(wire_frame_duration_ns(frame.len().saturating_sub(2)));
            if self.mac.next_rx_ready < min_next {
                self.mac.next_rx_ready = min_next;
            }
        }
        let n = frame.len().min(buf.len());
        buf[..n].copy_from_slice(&frame[..n]);
        DbdmaStreamResult::Progress {
            transferred: n,
            end_of_record: true,
        }
    }

    fn dma_write(&mut self, _key: u8, _data: &[u8], _is_last: bool) -> DbdmaStreamResult {
        DbdmaStreamResult::Error
    }
}

impl Snapshotable for BMac {
    fn snapshot_id(&self) -> &'static str {
        "net.bmac"
    }

    fn snapshot_version(&self) -> u32 {
        1
    }

    fn save_state(&self, writer: &mut dyn SnapshotWriter) -> SnapshotResult<()> {
        writer.write_bytes(&self.station_mac)?;
        writer.write_u16(self.xifc)?;
        writer.write_u16(self.tx_fifo_csr)?;
        writer.write_u16(self.tx_th)?;
        writer.write_u16(self.rx_fifo_csr)?;
        writer.write_u16(self.mem_add)?;
        writer.write_u16(self.mem_data_hi)?;
        writer.write_u16(self.mem_data_lo)?;
        writer.write_u16(self.xcvr_if)?;
        writer.write_u16(self.tx_pntr)?;
        writer.write_u16(self.rx_pntr)?;
        writer.write_u32(self.status)?;
        writer.write_u32(self.int_disable)?;

        writer.write_u16(self.tx_cfg)?;
        writer.write_u16(self.ipg1)?;
        writer.write_u16(self.ipg2)?;
        writer.write_u16(self.alimit)?;
        writer.write_u16(self.slot_time)?;
        writer.write_u16(self.palen)?;
        writer.write_u16(self.papat)?;
        writer.write_u16(self.tx_sfd)?;
        writer.write_u16(self.jam)?;
        writer.write_u16(self.tx_max)?;
        writer.write_u16(self.tx_min)?;
        writer.write_u16(self.pareg)?;
        writer.write_u16(self.dcnt)?;
        writer.write_u16(self.nccnt)?;
        writer.write_u16(self.ntcnt)?;
        writer.write_u16(self.excnt)?;
        writer.write_u16(self.ltcnt)?;
        writer.write_u16(self.rseed)?;

        writer.write_u16(self.rx_cfg)?;
        writer.write_u16(self.rx_max)?;
        writer.write_u16(self.rx_min)?;
        for m in self.madd {
            writer.write_u16(m)?;
        }
        writer.write_u16(self.frcnt)?;
        writer.write_u16(self.lecnt)?;
        writer.write_u16(self.aecnt)?;
        writer.write_u16(self.fecnt)?;
        writer.write_u16(self.rxcv)?;
        for h in self.bhash {
            writer.write_u16(h)?;
        }
        for a in self.afr {
            writer.write_u16(a)?;
        }
        writer.write_u16(self.afcr)?;

        writer.write_u16(self.phy.bmcr)?;
        writer.write_u16(self.phy.anar)?;
        writer.write_bool(self.phy.link_latched_low)?;

        writer.write_bytes(&self.tx_frame_buf)?;
        writer.write_u32(self.rx_fifo.len() as u32)?;
        for frame in &self.rx_fifo {
            writer.write_bytes(frame)?;
        }
        writer.write_u64(self.io_ops)?;
        Ok(())
    }

    fn load_state(&mut self, version: u32, reader: &mut dyn SnapshotReader) -> SnapshotResult<()> {
        if version != 1 {
            return Err(SnapshotError::VersionMismatch {
                id: self.snapshot_id(),
                found: version,
                expected: 1,
            });
        }
        let mac_bytes = reader.read_bytes()?;
        if mac_bytes.len() != 6 {
            return Err(SnapshotError::CorruptData(
                "net.bmac station MAC must be 6 bytes",
            ));
        }
        self.station_mac.copy_from_slice(&mac_bytes);
        self.xifc = reader.read_u16()?;
        self.tx_fifo_csr = reader.read_u16()?;
        self.tx_th = reader.read_u16()?;
        self.rx_fifo_csr = reader.read_u16()?;
        self.mem_add = reader.read_u16()?;
        self.mem_data_hi = reader.read_u16()?;
        self.mem_data_lo = reader.read_u16()?;
        self.xcvr_if = reader.read_u16()?;
        self.tx_pntr = reader.read_u16()?;
        self.rx_pntr = reader.read_u16()?;
        self.status = reader.read_u32()?;
        self.int_disable = reader.read_u32()?;

        self.tx_cfg = reader.read_u16()?;
        self.ipg1 = reader.read_u16()?;
        self.ipg2 = reader.read_u16()?;
        self.alimit = reader.read_u16()?;
        self.slot_time = reader.read_u16()?;
        self.palen = reader.read_u16()?;
        self.papat = reader.read_u16()?;
        self.tx_sfd = reader.read_u16()?;
        self.jam = reader.read_u16()?;
        self.tx_max = reader.read_u16()?;
        self.tx_min = reader.read_u16()?;
        self.pareg = reader.read_u16()?;
        self.dcnt = reader.read_u16()?;
        self.nccnt = reader.read_u16()?;
        self.ntcnt = reader.read_u16()?;
        self.excnt = reader.read_u16()?;
        self.ltcnt = reader.read_u16()?;
        self.rseed = reader.read_u16()?;

        self.rx_cfg = reader.read_u16()?;
        self.rx_max = reader.read_u16()?;
        self.rx_min = reader.read_u16()?;
        for m in &mut self.madd {
            *m = reader.read_u16()?;
        }
        self.frcnt = reader.read_u16()?;
        self.lecnt = reader.read_u16()?;
        self.aecnt = reader.read_u16()?;
        self.fecnt = reader.read_u16()?;
        self.rxcv = reader.read_u16()?;
        for h in &mut self.bhash {
            *h = reader.read_u16()?;
        }
        for a in &mut self.afr {
            *a = reader.read_u16()?;
        }
        self.afcr = reader.read_u16()?;

        self.srom.reset();
        self.phy.reset();
        self.phy.bmcr = reader.read_u16()?;
        self.phy.anar = reader.read_u16()?;
        self.phy.link_latched_low = reader.read_bool()?;

        let tx_buf = reader.read_bytes()?;
        if tx_buf.len() > ETHER_MAX_WITHOUT_FCS + 8 {
            return Err(SnapshotError::CorruptData(
                "net.bmac TX buffer exceeds maximum frame size",
            ));
        }
        self.tx_frame_buf = tx_buf;

        let rx_count = reader.read_u32()? as usize;
        if rx_count > MAX_RX_FIFO_FRAMES {
            return Err(SnapshotError::CorruptData(
                "net.bmac RX FIFO exceeds maximum depth",
            ));
        }
        self.rx_fifo.clear();
        for _ in 0..rx_count {
            let frame = reader.read_bytes()?;
            if frame.len() > ETHER_MAX_WITHOUT_FCS + 8 {
                return Err(SnapshotError::CorruptData(
                    "net.bmac queued RX frame exceeds maximum frame size",
                ));
            }
            self.rx_fifo.push_back(frame);
        }
        self.rx_staged = None;
        self.next_rx_ready = VirtTime::ZERO;
        self.io_ops = reader.read_u64()?;
        self.sync_irq();
        Ok(())
    }
}

/// Returns the nominal 10Base-T (`10 Mbps`) wire transmission time in nanoseconds for one frame.
const fn wire_frame_duration_ns(raw_len: usize) -> u64 {
    let clamped = if raw_len < ETHER_MIN_WITHOUT_FCS {
        ETHER_MIN_WITHOUT_FCS
    } else if raw_len > ETHER_MAX_WITHOUT_FCS {
        ETHER_MAX_WITHOUT_FCS
    } else {
        raw_len
    };
    ((clamped + ETHER_WIRE_OVERHEAD_BYTES) as u64) * BMAC_10BASET_NS_PER_BYTE
}

/// Computes the reflected IEEE 802.3 Ethernet CRC32 (uninverted, matching `ether_crc_le` for hash).
pub fn ether_crc32_le(data: &[u8]) -> u32 {
    let mut crc = 0xFFFF_FFFFu32;
    for &byte in data {
        crc ^= u32::from(byte);
        for _ in 0..8 {
            let mask = (crc & 1).wrapping_neg();
            crc = (crc >> 1) ^ (0xEDB8_8320u32 & mask);
        }
    }
    crc
}

/// Computes the standard IEEE 802.3 32-bit Ethernet FCS (final bitwise NOT of reflected CRC32).
pub fn ieee8023_fcs(data: &[u8]) -> u32 {
    !ether_crc32_le(data)
}

fn extract_le_lane(word: u32, lane: usize, size: AccessSize) -> BusResult<u64> {
    let width = size.byte_len();
    if lane + width > 4 {
        return Err(BusFault::TransferError);
    }
    let shift = lane * 8;
    let mask = match size {
        AccessSize::U8 => 0xFFu32,
        AccessSize::U16 => 0xFFFFu32,
        AccessSize::U32 => 0xFFFF_FFFFu32,
        AccessSize::U64 => return Err(BusFault::TransferError),
    };
    Ok(u64::from((word >> shift) & mask))
}

fn merge_le_lane(cur: u32, lane: usize, size: AccessSize, value: u64) -> BusResult<u32> {
    let width = size.byte_len();
    if lane + width > 4 {
        return Err(BusFault::TransferError);
    }
    let shift = lane * 8;
    let mask = match size {
        AccessSize::U8 => 0xFFu32,
        AccessSize::U16 => 0xFFFFu32,
        AccessSize::U32 => 0xFFFF_FFFFu32,
        AccessSize::U64 => return Err(BusFault::TransferError),
    };
    Ok((cur & !(mask << shift)) | (((value as u32) & mask) << shift))
}

#[cfg(test)]
mod tests {
    use std::sync::Mutex;

    use super::*;
    use crate::irq::heathrow::{HeathrowIrq, line};

    #[derive(Default)]
    struct MockNet {
        tx: Arc<Mutex<Vec<Vec<u8>>>>,
        rx: Arc<Mutex<VecDeque<Vec<u8>>>>,
        link: bool,
    }

    impl NetBackend for MockNet {
        fn send_frame(&mut self, frame: &[u8]) {
            self.tx.lock().unwrap().push(frame.to_vec());
        }

        fn try_recv_frame(&mut self) -> Option<Vec<u8>> {
            self.rx.lock().unwrap().pop_front()
        }

        fn link_up(&self) -> bool {
            self.link
        }
    }

    fn clock_srom_bit(mac: &mut BMac, bit: u16, now: VirtTime) {
        let data = if bit != 0 { bits::SROM_DATA_IN } else { 0 };
        mac.write_reg(
            reg::SROMCSR,
            AccessSize::U16,
            u64::from(data | bits::SROM_CHIP_SELECT),
            now,
        )
        .unwrap();
        mac.write_reg(
            reg::SROMCSR,
            AccessSize::U16,
            u64::from(data | bits::SROM_CHIP_SELECT | bits::SROM_CLK),
            now,
        )
        .unwrap();
        mac.write_reg(
            reg::SROMCSR,
            AccessSize::U16,
            u64::from(data | bits::SROM_CHIP_SELECT),
            now,
        )
        .unwrap();
    }

    fn read_srom_word(mac: &mut BMac, addr: u16, now: VirtTime) -> u16 {
        mac.write_reg(reg::SROMCSR, AccessSize::U16, 0, now)
            .unwrap();
        // Start + READ opcode (`110`)
        clock_srom_bit(mac, 1, now);
        clock_srom_bit(mac, 1, now);
        clock_srom_bit(mac, 0, now);
        // 6-bit address MSB first
        for i in (0..6).rev() {
            clock_srom_bit(mac, (addr >> i) & 1, now);
        }
        let mut word = 0u16;
        for _ in 0..16 {
            mac.write_reg(
                reg::SROMCSR,
                AccessSize::U16,
                u64::from(bits::SROM_CHIP_SELECT | bits::SROM_CLK),
                now,
            )
            .unwrap();
            let v = mac.read_reg(reg::SROMCSR, AccessSize::U16, now).unwrap() as u16;
            word = (word << 1) | ((v >> 2) & 1);
            mac.write_reg(
                reg::SROMCSR,
                AccessSize::U16,
                u64::from(bits::SROM_CHIP_SELECT),
                now,
            )
            .unwrap();
        }
        mac.write_reg(reg::SROMCSR, AccessSize::U16, 0, now)
            .unwrap();
        word
    }

    fn mif_write_bits(mac: &mut BMac, val: u32, count: u32, now: VirtTime) {
        for i in (0..count).rev() {
            let b = if ((val >> i) & 1) != 0 {
                bits::MIF_OUT_ENABLE | bits::MIF_DATA_OUT
            } else {
                bits::MIF_OUT_ENABLE
            };
            mac.write_reg(reg::MIFCSR, AccessSize::U16, u64::from(b), now)
                .unwrap();
            mac.write_reg(
                reg::MIFCSR,
                AccessSize::U16,
                u64::from(b | bits::MIF_CLK),
                now,
            )
            .unwrap();
        }
    }

    fn mif_read_reg(mac: &mut BMac, phy: u32, reg_idx: u32, now: VirtTime) -> u16 {
        mif_write_bits(mac, 0xFFFF_FFFF, 32, now);
        mif_write_bits(mac, 0b0110, 4, now); // ST=01, OP=10 (read)
        mif_write_bits(mac, (phy << 5) | reg_idx, 10, now);
        // Turnaround clock
        mac.write_reg(reg::MIFCSR, AccessSize::U16, 0, now).unwrap();
        mac.write_reg(reg::MIFCSR, AccessSize::U16, u64::from(bits::MIF_CLK), now)
            .unwrap();
        let mut out = 0u16;
        for _ in 0..16 {
            mac.write_reg(reg::MIFCSR, AccessSize::U16, 0, now).unwrap();
            mac.write_reg(reg::MIFCSR, AccessSize::U16, u64::from(bits::MIF_CLK), now)
                .unwrap();
            let v = mac.read_reg(reg::MIFCSR, AccessSize::U16, now).unwrap() as u16;
            out = (out << 1) | u16::from((v & bits::MIF_DATA_IN) != 0);
        }
        out
    }

    fn mif_write_reg(mac: &mut BMac, phy: u32, reg_idx: u32, val: u16, now: VirtTime) {
        mif_write_bits(mac, 0xFFFF_FFFF, 32, now);
        mif_write_bits(mac, 0b0101, 4, now); // ST=01, OP=01 (write)
        mif_write_bits(mac, (phy << 5) | reg_idx, 10, now);
        mif_write_bits(mac, 0b10, 2, now); // TA=10
        mif_write_bits(mac, u32::from(val), 16, now);
    }

    #[test]
    fn bmac_srom_enet_rom_mii_phy_loopback_hash_filter_and_fcs_work() {
        let irq = Arc::new(HeathrowIrq::new());
        let tx_log = Arc::new(Mutex::new(Vec::new()));
        let rx_queue = Arc::new(Mutex::new(VecDeque::new()));
        let mac_addr = [0x00, 0x05, 0x02, 0xAA, 0xBB, 0xCC];
        let mut mac = BMac::new(BMacConfig {
            irq: Arc::clone(&irq) as Arc<dyn IrqSink>,
            irq_line: line::BMAC,
            mac_address: mac_addr,
            backend: Box::new(MockNet {
                tx: Arc::clone(&tx_log),
                rx: Arc::clone(&rx_queue),
                link: true,
            }),
            trace: Arc::new(NullTrace),
        });
        let now = VirtTime::from_nanos(1_000);

        // 1. ENET_ROM and SROMCSR both expose bit-reversed station MAC.
        for (i, &b) in mac_addr.iter().enumerate() {
            assert_eq!(mac.read_enet_rom((i as u64) * 0x10), b.reverse_bits());
        }
        let mut srom_mac = [0u8; 6];
        for i in 0..3 {
            let w = read_srom_word(&mut mac, 10 + i as u16, now);
            srom_mac[2 * i] = (w as u8).reverse_bits();
            srom_mac[2 * i + 1] = ((w >> 8) as u8).reverse_bits();
        }
        assert_eq!(srom_mac, mac_addr);

        // 2. XCVRIF bit 8 is active-low link status (0 = link up) and MIFCSR PHY reports Link Up.
        let xcvr = mac.read_reg(reg::XCVRIF, AccessSize::U16, now).unwrap() as u16;
        assert_eq!(xcvr & bits::XCVRIF_LINK_STATUS, 0);
        assert_eq!(mif_read_reg(&mut mac, 0, 2, now), 0x2000);
        assert_eq!(mif_read_reg(&mut mac, 0, 3, now), 0x5C01);
        assert_ne!(mif_read_reg(&mut mac, 0, 1, now) & 0x0004, 0);
        // Absent PHY addresses (1..=31) must read back high-Z 0xFFFF so OS MII probes
        // do not attach phantom duplicate PHYs.
        assert_eq!(mif_read_reg(&mut mac, 1, 1, now), 0xFFFF);
        assert_eq!(mif_read_reg(&mut mac, 1, 2, now), 0xFFFF);
        // BMCR reset must self-clear bit 15 and restore non-zero BMCR_AUTOEN (0x1000).
        mif_write_reg(&mut mac, 0, 0, 0x8000, now);
        assert_eq!(mif_read_reg(&mut mac, 0, 0, now), 0x1000);

        // 3. Configure MAC for normal TX/RX + CRC_NO_STRIP + hash filter + interrupts enabled.
        mac.write_reg(
            reg::XIFC,
            AccessSize::U16,
            u64::from(bits::XIFC_TX_OUTPUT_ENABLE),
            now,
        )
        .unwrap();
        mac.write_reg(
            reg::TXCFG,
            AccessSize::U16,
            u64::from(bits::TXCFG_MAC_ENABLE),
            now,
        )
        .unwrap();
        mac.write_reg(
            reg::RXCFG,
            AccessSize::U16,
            u64::from(
                bits::RXCFG_MAC_ENABLE
                    | bits::RXCFG_CRC_NO_STRIP
                    | bits::RXCFG_HASH_FILTER
                    | bits::RXCFG_REJECT_OWN,
            ),
            now,
        )
        .unwrap();
        mac.write_reg(reg::INTDISABLE, AccessSize::U32, 0, now)
            .unwrap();

        // 4. Transmit fragmented frame via DBDMA TX target (OUTPUT_MORE + OUTPUT_LAST).
        let mut frame = vec![0u8; 60];
        frame[0..6].copy_from_slice(&[0xFF; 6]);
        frame[6..12].copy_from_slice(&mac_addr);
        frame[12..14].copy_from_slice(&[0x08, 0x06]);
        {
            let mut tx = mac.tx_dma_target(now);
            assert_eq!(tx.device_status_bits(), Some((0x20, 0x20)));
            let r1 = tx.dma_write(0, &frame[..20], false);
            assert!(matches!(
                r1,
                DbdmaStreamResult::Progress {
                    transferred: 20,
                    end_of_record: false
                }
            ));
            let r2 = tx.dma_write(0, &frame[20..], true);
            assert!(matches!(
                r2,
                DbdmaStreamResult::Progress {
                    transferred: 40,
                    end_of_record: true
                }
            ));
        }
        assert_eq!(tx_log.lock().unwrap().len(), 1);
        assert_eq!(tx_log.lock().unwrap()[0], frame);

        // STATUS read-to-clear verifies FrameSent and clears IRQ.
        let st = mac.read_reg(reg::STATUS, AccessSize::U32, now).unwrap() as u32;
        assert_ne!(st & bits::STATUS_FRAME_SENT, 0);
        assert_eq!(mac.read_reg(reg::STATUS, AccessSize::U32, now).unwrap(), 0);

        // 5. Multicast hash filter drops unmatched group and accepts matched group.
        let mcast = [0x09, 0x00, 0x07, 0xFF, 0xFF, 0xFF]; // AppleTalk EtherTalk multicast
        let mut mframe = vec![0u8; 60];
        mframe[0..6].copy_from_slice(&mcast);
        mframe[6..12].copy_from_slice(&[0x00, 0x05, 0x02, 0x11, 0x22, 0x33]);
        mframe[12..14].copy_from_slice(&[0x80, 0x9B]);
        rx_queue.lock().unwrap().push_back(mframe.clone());
        assert!(!mac.poll_backend(now));

        let hash_idx = (ether_crc32_le(&mcast) >> 26) as usize;
        let bhash_reg = match hash_idx >> 4 {
            0 => reg::BHASH0,
            1 => reg::BHASH1,
            2 => reg::BHASH2,
            _ => reg::BHASH3,
        };
        mac.write_reg(bhash_reg, AccessSize::U16, 1u64 << (hash_idx & 0xF), now)
            .unwrap();
        rx_queue.lock().unwrap().push_back(mframe.clone());
        assert!(mac.poll_backend(now));

        // RX DMA returns 60B frame + 4B IEEE FCS + 2B BMAC status word = 66 bytes.
        let mut dma_buf = [0u8; 128];
        let rx_res = mac.rx_dma_target(now).dma_read(0, &mut dma_buf, true);
        assert_eq!(
            rx_res,
            DbdmaStreamResult::Progress {
                transferred: 66,
                end_of_record: true,
            }
        );
        assert_eq!(&dma_buf[..60], &mframe[..]);
        let expected_fcs = ieee8023_fcs(&mframe);
        assert_eq!(
            u32::from_le_bytes(dma_buf[60..64].try_into().unwrap()),
            expected_fcs
        );
        assert_eq!(u16::from_be_bytes(dma_buf[64..66].try_into().unwrap()), 64);

        // 6. Internal XIF loopback delivers transmitted frame back to RX FIFO.
        mac.write_reg(
            reg::XIFC,
            AccessSize::U16,
            u64::from(bits::XIFC_TX_OUTPUT_ENABLE | bits::XIFC_XIF_LOOPBACK),
            now,
        )
        .unwrap();
        let mut self_frame = vec![0u8; 60];
        self_frame[0..6].copy_from_slice(&mac_addr);
        self_frame[6..12].copy_from_slice(&mac_addr);
        let _ = mac.tx_dma_target(now).dma_write(0, &self_frame, true);
        assert!(mac.has_rx_frame());

        // 7. Disconnected backend asserts active-low XCVRIF bit 8 (no link).
        mac.replace_backend(Box::new(NullNet));
        let xcvr_down = mac.read_reg(reg::XCVRIF, AccessSize::U16, now).unwrap() as u16;
        assert_ne!(xcvr_down & bits::XCVRIF_LINK_STATUS, 0);
    }

    #[test]
    fn bmac_rx_burst_is_paced_at_10baset_wire_rate() {
        let irq = Arc::new(HeathrowIrq::new());
        let rx_queue = Arc::new(Mutex::new(VecDeque::new()));
        let mac_addr = [0x00, 0x05, 0x02, 0x11, 0x22, 0x33];
        let mut mac = BMac::new(BMacConfig {
            irq: Arc::clone(&irq) as Arc<dyn IrqSink>,
            irq_line: line::BMAC,
            mac_address: mac_addr,
            backend: Box::new(MockNet {
                tx: Arc::new(Mutex::new(Vec::new())),
                rx: Arc::clone(&rx_queue),
                link: true,
            }),
            trace: Arc::new(NullTrace),
        });
        let t0 = VirtTime::from_nanos(1_000_000);
        mac.write_reg(
            reg::RXCFG,
            AccessSize::U16,
            u64::from(bits::RXCFG_MAC_ENABLE),
            t0,
        )
        .unwrap();

        let make_frame = |tag: u8| {
            let mut f = vec![tag; 1514];
            f[0..6].copy_from_slice(&mac_addr);
            f[6..12].copy_from_slice(&[0x02, 0x52, 0x50, 0x00, 0x00, 0x01]);
            f[12..14].copy_from_slice(&[0x08, 0x00]);
            f
        };
        {
            let mut q = rx_queue.lock().unwrap();
            q.push_back(make_frame(0xA1));
            q.push_back(make_frame(0xB2));
            q.push_back(make_frame(0xC3));
        }

        // First frame arrives immediately with zero latency; second frame is staged for pacing.
        assert!(mac.poll_backend(t0));
        let mut buf = [0u8; 2048];
        assert!(matches!(
            mac.rx_dma_target(t0).dma_read(0, &mut buf, true),
            DbdmaStreamResult::Progress { .. }
        ));
        assert_eq!(buf[14], 0xA1);

        // Immediately retrying at the same timestamp must stall so DBDMA cannot overrun the ring.
        assert_eq!(
            mac.rx_dma_target(t0).dma_read(0, &mut buf, true),
            DbdmaStreamResult::Stalled
        );
        let d1 = mac
            .next_rx_deadline(t0)
            .expect("second frame must schedule wire-rate deadline");
        assert_eq!(d1, t0.saturating_add(wire_frame_duration_ns(1514)));

        // Halfway through wire time, still stalled.
        let t_mid = VirtTime::from_nanos(t0.as_nanos() + 500_000);
        assert!(!mac.poll_backend(t_mid));

        // At deadline d1, second frame is delivered and third frame is scheduled.
        assert!(mac.poll_backend(d1));
        assert!(matches!(
            mac.rx_dma_target(d1).dma_read(0, &mut buf, true),
            DbdmaStreamResult::Progress { .. }
        ));
        assert_eq!(buf[14], 0xB2);
        let d2 = mac
            .next_rx_deadline(d1)
            .expect("third frame must schedule wire-rate deadline");
        assert_eq!(d2, d1.saturating_add(wire_frame_duration_ns(1514)));

        // At deadline d2, third frame is delivered and no further deadline remains.
        assert!(mac.poll_backend(d2));
        assert!(matches!(
            mac.rx_dma_target(d2).dma_read(0, &mut buf, true),
            DbdmaStreamResult::Progress { .. }
        ));
        assert_eq!(buf[14], 0xC3);
        assert_eq!(mac.next_rx_deadline(d2), None);
    }
}
