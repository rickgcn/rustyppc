//! ATI 3D RAGE PRO (`Mach64 GT-C`, `0x1002:0x4750`) PCI display controller
//! (`G3DEVNOTE §2–3`, `ATI RAGE PRO Programmer's Guide`, `RRG-G03300`).
//!
//! Exposes the standard three PCI Base Address Registers:
//! - `BAR0` (16 MiB Memory32): Dual-endian linear aperture (`0..8 MiB` lower aperture +
//!   `8..16 MiB` upper aperture, each controlled by `LOWER_APER_ENDIAN` / `UPPER_APER_ENDIAN` in
//!   `MEM_CNTL`, with Block 1 and Block 0 MMIO registers mapped at `0x007F_F800..0x0080_0000`).
//! - `BAR1` (256 B I/O): Block-decoded I/O register alias (`0x00..=0xFF` -> Block 0 dwords
//!   `0x00..=0x3F`).
//! - `BAR2` (4 KiB Memory32): Auxiliary MMIO register aperture (`0x000..0x3FF` Block 1,
//!   `0x400..0x7FF` Block 0, mirrored across the upper 2 KiB via `offset & 0x07FF`).
//!
//! `VBlank` deadlines are armed only while `CRTC_ENABLE` or `CRTC_VBLANK_INT_EN` is set, and are
//! derived dynamically from the internal `PLL` pixel clock and `CRTC_H_TOTAL`/`CRTC_V_TOTAL`
//! (clamped to `50..=100 Hz`, defaulting to `60 Hz` when unconfigured).
//!
//! # Unimplemented Hardware Scope
//!
//! - **3D & polygon/trapezoid Mach64 draw engine**: 2D rectangle fills, Bresenham lines, fixed
//!   monochrome/color patterns, rotated general-pattern and screen-to-screen `BitBLT`s,
//!   monochrome/color `HOST_DATA` blits, `DP_SET_GUI_ENGINE`/`DP_SET_GUI_ENGINE2`/`GUI_TRAJ_CNTL`,
//!   scissor clipping, color-compare keying, and all 16 ROPs are implemented; trapezoid/polygon
//!   fills and 3D texture/Z-buffer pipelines are not emulated.
//! - **Legacy VGA I/O & planar modes**: Non-extended VGA CRTC/Sequencer/Attribute registers and
//!   planar memory modes are not implemented; Apple Open Firmware and Mac OS operate in linear
//!   extended accelerator mode (`CRTC_EXT_DISP_EN = 1`).
//! - **Multimedia video overlay & capture**: Video scaler/capture Block 1 registers retain written
//!   values without emulating hardware YUV overlay blending or live video capture.

use std::sync::Arc;

use rustyppc_core::bus::{BusFault, BusResult};
use rustyppc_core::endian::AccessSize;
use rustyppc_core::irq::{IrqId, IrqSink};
use rustyppc_core::snapshot::{
    SnapshotError, SnapshotReader, SnapshotResult, SnapshotWriter, Snapshotable,
};
use rustyppc_core::time::VirtTime;
use rustyppc_debug::trace::{NullTrace, TraceKind, TraceLevel, TraceSink, TraceSubsystem};

use crate::pci::{BarKind, BarSpec, PciAddress, PciConfigSpace, PciDevice, PciHeaderInit};
use crate::video::monitor::{DdcMonitor, MonitorPreset};
use crate::video::{DisplaySink, FrameBuffer, NullDisplay};

/// Standard PCI slot for the onboard ATI 3D RAGE PRO on Gossamer (`00:12.0`).
pub const ATI_RAGE_PRO_PCI_ADDR: PciAddress = PciAddress {
    bus: 0,
    device: 18,
    function: 0,
};

/// ATI PCI Vendor ID (`0x1002`).
pub const ATI_VENDOR_ID: u16 = 0x1002;
/// ATI 3D RAGE PRO (PQFP, PCI) Device ID (`"GP"` = `0x4750`).
pub const ATI_RAGE_PRO_DEVICE_ID: u16 = 0x4750;
/// UMC `R3B/D/P-A4` ASIC revision ID (`RRG-G03300 Table 4-5`).
pub const ATI_RAGE_PRO_REVISION_ID: u8 = 0x5C;

/// `BAR0` dual-endian linear aperture size (16 MiB).
pub const BAR0_APERTURE_SIZE: u32 = 0x0100_0000;
/// `BAR1` block-decoded I/O register aperture size (256 B).
pub const BAR1_IO_SIZE: u32 = 0x0000_0100;
/// `BAR2` dedicated auxiliary MMIO register aperture size (4 KiB).
pub const BAR2_MMIO_SIZE: u32 = 0x0000_1000;

const LOWER_APERTURE_LIMIT: u64 = 0x0080_0000;
const APERTURE_MMIO_OFFSET: u64 = 0x007F_F800;
const BLOCK1_SIZE: u64 = 0x0400;

const DEFAULT_XTAL_HZ: u64 = 29_498_928;
const DEFAULT_FRAME_NS: u64 = 16_666_667; // 60 Hz
const MIN_FRAME_NS: u64 = 10_000_000; // 100 Hz ceiling
const MAX_FRAME_NS: u64 = 20_000_000; // 50 Hz floor

// Block 0 DWORD register indices (`RRG-G03300 Chapter 3`).
mod reg0 {
    pub const CRTC_H_TOTAL_DISP: usize = 0x00;
    pub const CRTC_H_SYNC_STRT_WID: usize = 0x01;
    pub const CRTC_V_TOTAL_DISP: usize = 0x02;
    pub const CRTC_V_SYNC_STRT_WID: usize = 0x03;
    pub const CRTC_VLINE_CRNT_VLINE: usize = 0x04;
    pub const CRTC_OFF_PITCH: usize = 0x05;
    pub const CRTC_INT_CNTL: usize = 0x06;
    pub const CRTC_GEN_CNTL: usize = 0x07;
    pub const OVR_CLR: usize = 0x10;
    pub const CUR_CLR0: usize = 0x18;
    pub const CUR_CLR1: usize = 0x19;
    pub const CUR_OFFSET: usize = 0x1A;
    pub const CUR_HORZ_VERT_POSN: usize = 0x1B;
    pub const CUR_HORZ_VERT_OFF: usize = 0x1C;
    pub const GP_IO: usize = 0x1E;
    pub const CLOCK_CNTL: usize = 0x24;
    pub const CONFIG_STAT1: usize = 0x25;
    pub const MEM_CNTL: usize = 0x2C;
    pub const DAC_REGS: usize = 0x30;
    pub const DAC_CNTL: usize = 0x31;
    pub const GEN_TEST_CNTL: usize = 0x34;
    pub const CONFIG_CNTL: usize = 0x37;
    pub const CONFIG_CHIP_ID: usize = 0x38;
    pub const CONFIG_STAT0: usize = 0x39;
    #[cfg(test)]
    pub const SCRATCH_REG1: usize = 0x21;

    // 2D GUI Draw Engine registers (`0_40h..=0_CEh`).
    pub const DST_OFF_PITCH: usize = 0x40;
    pub const DST_X: usize = 0x41;
    pub const DST_Y: usize = 0x42;
    pub const DST_Y_X: usize = 0x43;
    pub const DST_WIDTH: usize = 0x44;
    pub const DST_HEIGHT: usize = 0x45;
    pub const DST_HEIGHT_WIDTH: usize = 0x46;
    pub const DST_X_WIDTH: usize = 0x47;
    pub const DST_BRES_LNTH: usize = 0x48;
    pub const DST_BRES_ERR: usize = 0x49;
    pub const DST_BRES_INC: usize = 0x4A;
    pub const DST_BRES_DEC: usize = 0x4B;
    pub const DST_CNTL: usize = 0x4C;
    pub const DST_Y_X_ALT: usize = 0x4D;
    pub const LEAD_BRES_LNTH_ALT: usize = 0x51;
    pub const SRC_OFF_PITCH: usize = 0x60;
    pub const SRC_X: usize = 0x61;
    pub const SRC_Y: usize = 0x62;
    pub const SRC_Y_X: usize = 0x63;
    pub const SRC_WIDTH1: usize = 0x64;
    pub const SRC_HEIGHT1: usize = 0x65;
    pub const SRC_HEIGHT1_WIDTH1: usize = 0x66;
    pub const SRC_X_START: usize = 0x67;
    pub const SRC_Y_START: usize = 0x68;
    pub const SRC_Y_X_START: usize = 0x69;
    pub const SRC_WIDTH2: usize = 0x6A;
    pub const SRC_HEIGHT2: usize = 0x6B;
    pub const SRC_HEIGHT2_WIDTH2: usize = 0x6C;
    pub const SRC_CNTL: usize = 0x6D;
    pub const HOST_DATA0: usize = 0x80;
    pub const HOST_DATA15: usize = 0x8F;
    pub const HOST_CNTL: usize = 0x90;
    pub const PAT_REG0: usize = 0xA0;
    pub const PAT_REG1: usize = 0xA1;
    pub const PAT_CNTL: usize = 0xA2;
    pub const SC_LEFT: usize = 0xA8;
    pub const SC_RIGHT: usize = 0xA9;
    pub const SC_LEFT_RIGHT: usize = 0xAA;
    pub const SC_TOP: usize = 0xAB;
    pub const SC_BOTTOM: usize = 0xAC;
    pub const SC_TOP_BOTTOM: usize = 0xAD;
    pub const USR1_DST_OFF_PITCH: usize = 0xAE;
    pub const USR2_DST_OFF_PITCH: usize = 0xAF;
    pub const DP_BKGD_CLR: usize = 0xB0;
    pub const DP_FRGD_CLR: usize = 0xB1;
    pub const DP_WRITE_MASK: usize = 0xB2;
    pub const DP_PIX_WIDTH: usize = 0xB4;
    pub const DP_MIX: usize = 0xB5;
    pub const DP_SRC: usize = 0xB6;
    pub const DP_FRGD_CLR_MIX: usize = 0xB7;
    pub const DP_FRGD_BKGD_CLR: usize = 0xB8;
    pub const DST_X_Y: usize = 0xBA;
    pub const DST_WIDTH_HEIGHT: usize = 0xBB;
    pub const USR_DST_PITCH: usize = 0xBC;
    pub const DP_SET_GUI_ENGINE2: usize = 0xBE;
    pub const DP_SET_GUI_ENGINE: usize = 0xBF;
    pub const CLR_CMP_CLR: usize = 0xC0;
    pub const CLR_CMP_MSK: usize = 0xC1;
    pub const CLR_CMP_CNTL: usize = 0xC2;
    pub const FIFO_STAT: usize = 0xC4;
    pub const GUI_TRAJ_CNTL: usize = 0xCC;
    pub const GUI_STAT: usize = 0xCE;
}

// Block 1 DWORD register indices (`RRG-G03300 Chapter 3`).
mod reg1 {
    pub const GUI_CNTL: usize = 0x5E;
}

// Internal PLL register addresses accessed indirectly via `CLOCK_CNTL` (`RRG-G03300 §4.2.5`).
mod pll {
    pub const REF_DIV: usize = 2;
    pub const GEN_CNTL: usize = 3;
    pub const MCLK_FB_DIV: usize = 4;
    pub const VCLK_CNTL: usize = 5;
    pub const VCLK_POST_DIV: usize = 6;
    pub const VCLK0_FB_DIV: usize = 7;
    pub const VCLK1_FB_DIV: usize = 8;
    pub const VCLK2_FB_DIV: usize = 9;
    pub const VCLK3_FB_DIV: usize = 10;
    pub const EXT_CNTL: usize = 11;
    pub const DLL_CNTL: usize = 12;
}

// `CRTC_INT_CNTL` bits (`RRG-G03300 p.108`).
const CRTC_VBLANK: u32 = 1 << 0;
const CRTC_VBLANK_INT_EN: u32 = 1 << 1;
const CRTC_VBLANK_INT: u32 = 1 << 2;
const CRTC_VLINE_INT_EN: u32 = 1 << 3;
const CRTC_VLINE_INT: u32 = 1 << 4;

// `CRTC_GEN_CNTL` bits (`RRG-G03300 p.111`).
const CRTC_DBL_SCAN_EN: u32 = 1 << 0;
const CRTC_HSYNC_DIS: u32 = 1 << 2;
const CRTC_VSYNC_DIS: u32 = 1 << 3;
const CRTC_DISPLAY_DIS: u32 = 1 << 6;
const CRTC_LOCK_REGS: u32 = 1 << 22;
#[cfg(test)]
const CRTC_EXT_DISP_EN: u32 = 1 << 24;
const CRTC_ENABLE: u32 = 1 << 25;

// `DAC_CNTL` bits (`RRG-G03300 p.148`).
const DAC_CMP_DISABLE: u32 = 1 << 3;
const DAC_CMP_OUTPUT: u32 = 1 << 7;
const DAC_8BIT_EN: u32 = 1 << 8;
const DAC_DIRECT: u32 = 1 << 10;
const DAC_PDWN: u32 = 1 << 13;
const DAC_TYPE_MASK: u32 = 0x07 << 16;
const DAC_TYPE_24BIT_GAMMA: u32 = 1 << 16;

// `GP_IO` (`0_1Eh`) Apple Gossamer DB-15 monitor sense & DDC pin mapping (verified against
// `ATY,mach64_3DUPro` FCode): GPIO[8] = SENSE0, GPIO[12] = SENSE1/SCL, GPIO[13] = SENSE2/SDA.
const GPIO_VALID_MASK: u32 = 0x3FFF_3FFF;
const GPIO_SENSE0_BIT: u32 = 1 << 8;
const GPIO_SENSE1_BIT: u32 = 1 << 12;
const GPIO_SENSE2_BIT: u32 = 1 << 13;
const GPIO_SENSE0_DIR: u32 = 1 << 24;
const GPIO_SENSE1_DIR: u32 = 1 << 28;
const GPIO_SENSE2_DIR: u32 = 1 << 29;

// `GEN_TEST_CNTL` bits (`RRG-G03300 p.85`).
const GEN_CUR_ENABLE: u32 = 1 << 7;

/// Supported onboard + SO-DIMM SGRAM capacities for Gossamer ATI 3D RAGE PRO (`G3DEVNOTE §1`).
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum RageProVramSize {
    Mib2 = 2,
    Mib4 = 4,
    Mib6 = 6,
}

impl RageProVramSize {
    pub const fn bytes(self) -> usize {
        (self as usize) * 1024 * 1024
    }

    /// Encodes `MEM_SIZE` bits `[3:0]` in `MEM_CNTL` (`RRG-G03300 p.80`).
    pub const fn mem_cntl_code(self) -> u32 {
        match self {
            Self::Mib2 => 3,
            Self::Mib4 => 7,
            Self::Mib6 => 9,
        }
    }

    pub const fn from_mib(mib: usize) -> Option<Self> {
        match mib {
            2 => Some(Self::Mib2),
            4 => Some(Self::Mib4),
            6 => Some(Self::Mib6),
            _ => None,
        }
    }
}

/// Initialization parameters for constructing an [`AtiRagePro`] PCI device.
pub struct AtiRageProConfig {
    pub vram_size: RageProVramSize,
    pub monitor: MonitorPreset,
    pub irq_sink: Option<Arc<dyn IrqSink>>,
    pub irq_id: IrqId,
    pub display: Arc<dyn DisplaySink>,
    /// Reference crystal frequency (`XTALIN`) in Hz used for PLL pixel-clock computation.
    pub xtal_hz: u64,
    pub trace: Arc<dyn TraceSink>,
}

impl Default for AtiRageProConfig {
    fn default() -> Self {
        Self {
            vram_size: RageProVramSize::Mib6,
            monitor: MonitorPreset::DdcMultisync,
            irq_sink: None,
            irq_id: IrqId(22),
            display: Arc::new(NullDisplay),
            xtal_hz: DEFAULT_XTAL_HZ,
            trace: Arc::new(NullTrace),
        }
    }
}

/// Active `HOST_DATA` streaming state for an in-flight 2D rectangle operation.
#[derive(Debug, Clone, Copy)]
struct HostBlitState {
    dst_x0: i32,
    dst_y0: i32,
    width: i32,
    height: i32,
    col: i32,
    row: i32,
}

/// ATI 3D RAGE PRO (`0x1002:0x4750`) PCI display controller.
pub struct AtiRagePro {
    config: PciConfigSpace,
    vram_size: RageProVramSize,
    vram: Vec<u8>,
    regs0: [u32; 256],
    regs1: [u32; 256],
    pll_regs: [u8; 64],
    palette: [[u8; 3]; 256],
    dac_w_index: u8,
    dac_w_comp: u8,
    dac_r_index: u8,
    dac_r_comp: u8,
    dac_mask: u8,
    xtal_hz: u64,
    irq_sink: Option<Arc<dyn IrqSink>>,
    irq_id: IrqId,
    irq_asserted: bool,
    display: Arc<dyn DisplaySink>,
    monitor: DdcMonitor,
    frame: FrameBuffer,
    dirty: bool,
    now: VirtTime,
    frame_start: VirtTime,
    next_vblank: Option<VirtTime>,
    next_vline: Option<VirtTime>,
    host_blit: Option<HostBlitState>,
    trace: Arc<dyn TraceSink>,
    last_traced_mode: Option<(u32, u32, u32)>,
}

impl AtiRagePro {
    pub fn new(cfg: AtiRageProConfig) -> Self {
        let header = PciHeaderInit {
            vendor_id: ATI_VENDOR_ID,
            device_id: ATI_RAGE_PRO_DEVICE_ID,
            revision_id: ATI_RAGE_PRO_REVISION_ID,
            prog_if: 0x00,
            subclass: 0x00,
            class_code: 0x03,
            header_type: 0x00,
            subsystem_vendor_id: ATI_VENDOR_ID,
            subsystem_id: ATI_RAGE_PRO_DEVICE_ID,
            interrupt_pin: 0x01,
        };
        let bars = [
            BarSpec {
                index: 0,
                kind: BarKind::Memory32 {
                    prefetchable: false,
                },
                size: BAR0_APERTURE_SIZE,
            },
            BarSpec {
                index: 1,
                kind: BarKind::Io,
                size: BAR1_IO_SIZE,
            },
            BarSpec {
                index: 2,
                kind: BarKind::Memory32 {
                    prefetchable: false,
                },
                size: BAR2_MMIO_SIZE,
            },
        ];
        let config = PciConfigSpace::new(header, &bars, None);
        let mut dev = Self {
            config,
            vram_size: cfg.vram_size,
            vram: vec![0; cfg.vram_size.bytes()],
            regs0: [0; 256],
            regs1: [0; 256],
            pll_regs: [0; 64],
            palette: [[0; 3]; 256],
            dac_w_index: 0,
            dac_w_comp: 0,
            dac_r_index: 0,
            dac_r_comp: 0,
            dac_mask: 0xFF,
            xtal_hz: cfg.xtal_hz.max(1_000_000),
            irq_sink: cfg.irq_sink,
            irq_id: cfg.irq_id,
            irq_asserted: false,
            display: cfg.display,
            monitor: DdcMonitor::new(cfg.monitor),
            frame: FrameBuffer::new(0, 0),
            dirty: false,
            now: VirtTime::ZERO,
            frame_start: VirtTime::ZERO,
            next_vblank: None,
            next_vline: None,
            host_blit: None,
            trace: cfg.trace,
            last_traced_mode: None,
        };
        dev.reset_registers();
        dev
    }

    pub fn vram(&self) -> &[u8] {
        &self.vram
    }

    /// Returns the currently active extended display dimensions `(width, height)`, or `None` if
    /// `CRTC_ENABLE` is clear or dimensions are invalid.
    pub fn active_resolution(&self) -> Option<(u32, u32)> {
        let gen_cntl = self.regs0[reg0::CRTC_GEN_CNTL];
        if (gen_cntl & CRTC_ENABLE) == 0 {
            return None;
        }
        let h_disp = (((self.regs0[reg0::CRTC_H_TOTAL_DISP] >> 16) & 0x01FF) + 1) * 8;
        let v_disp = ((self.regs0[reg0::CRTC_V_TOTAL_DISP] >> 16) & 0x07FF) + 1;
        if !(64..=2048).contains(&h_disp) || !(64..=2048).contains(&v_disp) {
            return None;
        }
        Some((h_disp, v_disp))
    }

    /// Computes the `VBlank` frame period in nanoseconds from the programmed `PLL` pixel clock and
    /// `CRTC` totals (`RRG-G03300 §4.2.5`), clamped to `50..=100 Hz` with a `60 Hz` fallback.
    pub fn frame_period_ns(&self) -> u64 {
        let h_total_px = u64::from(((self.regs0[reg0::CRTC_H_TOTAL_DISP] & 0x01FF) + 1) * 8);
        let v_total_lines = u64::from((self.regs0[reg0::CRTC_V_TOTAL_DISP] & 0x07FF) + 1);
        if h_total_px < 128 || v_total_lines < 128 {
            return DEFAULT_FRAME_NS;
        }

        // Only compute from VPLL when VCLK_SRC_SEL == 3 (PLLVCLK).
        if (self.pll_regs[pll::VCLK_CNTL] & 0x03) != 0x03 {
            return DEFAULT_FRAME_NS;
        }
        let clk_sel = (self.regs0[reg0::CLOCK_CNTL] & 0x03) as usize;
        let ref_div = u64::from(self.pll_regs[pll::REF_DIV]);
        let fb_div = u64::from(self.pll_regs[pll::VCLK0_FB_DIV + clk_sel]);
        if ref_div == 0 || fb_div == 0 {
            return DEFAULT_FRAME_NS;
        }

        let post_code = ((self.pll_regs[pll::VCLK_POST_DIV] >> (clk_sel * 2)) & 0x03) as usize;
        let alt_post = (self.pll_regs[pll::EXT_CNTL] >> (4 + clk_sel)) & 0x01;
        let post_div: u64 = if alt_post == 0 {
            [1, 2, 4, 8][post_code]
        } else {
            [3, 6, 12, 1][post_code]
        };

        let numerator = u128::from(self.xtal_hz) * 2 * u128::from(fb_div);
        let denom = u128::from(ref_div) * u128::from(post_div);
        let vclk_hz = numerator / denom;
        if vclk_hz == 0 {
            return DEFAULT_FRAME_NS;
        }

        let frame_ns =
            (u128::from(h_total_px) * u128::from(v_total_lines) * 1_000_000_000u128) / vclk_hz;
        frame_ns.clamp(u128::from(MIN_FRAME_NS), u128::from(MAX_FRAME_NS)) as u64
    }

    fn reset_registers(&mut self) {
        self.regs0.fill(0);
        self.regs1.fill(0);
        self.pll_regs.fill(0);
        for (i, rgb) in self.palette.iter_mut().enumerate() {
            let v = i as u8;
            *rgb = [v, v, v];
        }
        self.dac_w_index = 0;
        self.dac_w_comp = 0;
        self.dac_r_index = 0;
        self.dac_r_comp = 0;
        self.dac_mask = 0xFF;
        self.last_traced_mode = None;

        // Hardware power-on register defaults (`RRG-G03300 Chapter 4`).
        self.regs0[reg0::CONFIG_CHIP_ID] =
            (u32::from(ATI_RAGE_PRO_REVISION_ID) << 24) | u32::from(ATI_RAGE_PRO_DEVICE_ID);
        self.regs0[reg0::CONFIG_CNTL] = 0x0000_0002; // 2x8 MiB linear aperture
        self.regs0[reg0::CONFIG_STAT0] = 0x0000_0005; // SGRAM memory type (5)
        self.regs0[reg0::CONFIG_STAT1] =
            (u32::from(ATI_RAGE_PRO_DEVICE_ID) << 16) | u32::from(ATI_VENDOR_ID);
        self.regs0[reg0::MEM_CNTL] = (1 << 28) | self.vram_size.mem_cntl_code();
        self.regs0[reg0::DAC_CNTL] = DAC_TYPE_24BIT_GAMMA | DAC_8BIT_EN;
        self.regs0[reg0::DP_WRITE_MASK] = 0xFFFF_FFFF;
        self.regs0[reg0::DST_CNTL] = 0x0000_0003; // left-to-right, top-to-bottom
        self.regs0[reg0::GUI_TRAJ_CNTL] = 0x0000_0003;
        self.regs0[reg0::SC_RIGHT] = 0x1FFF;
        self.regs0[reg0::SC_BOTTOM] = 0x3FFF;
        self.regs0[reg0::SC_LEFT_RIGHT] = 0x1FFF_0000;
        self.regs0[reg0::SC_TOP_BOTTOM] = 0x3FFF_0000;
        self.regs1[reg1::GUI_CNTL] = 0x0000_0001; // CMDFIFO_SIZE_MODE = 01 (128 entries)
        self.host_blit = None;

        // Standard PLL power-on defaults (`RRG-G03300 pp.128-132`).
        self.pll_regs[pll::REF_DIV] = 0x2D;
        self.pll_regs[pll::GEN_CNTL] = 0xCF;
        self.pll_regs[pll::MCLK_FB_DIV] = 0xF6;
        self.pll_regs[pll::VCLK_CNTL] = 0x04;
        self.pll_regs[pll::VCLK_POST_DIV] = 0x00;
        self.pll_regs[pll::VCLK0_FB_DIV] = 0xFD;
        self.pll_regs[pll::VCLK1_FB_DIV] = 0x8E;
        self.pll_regs[pll::VCLK2_FB_DIV] = 0x9E;
        self.pll_regs[pll::VCLK3_FB_DIV] = 0x65;
        self.pll_regs[pll::EXT_CNTL] = 0x05;
        self.pll_regs[pll::DLL_CNTL] = 0x40;

        self.dirty = false;
        self.frame_start = self.now;
        self.next_vblank = None;
        self.next_vline = None;
        self.monitor.reset();
        self.update_irq_line();
    }

    fn vblank_timer_needed(&self) -> bool {
        let crtc_en = (self.regs0[reg0::CRTC_GEN_CNTL] & CRTC_ENABLE) != 0;
        let vbl_irq_en = (self.regs0[reg0::CRTC_INT_CNTL] & CRTC_VBLANK_INT_EN) != 0;
        let vline_irq_en = (self.regs0[reg0::CRTC_INT_CNTL] & CRTC_VLINE_INT_EN) != 0;
        crtc_en || vbl_irq_en || vline_irq_en
    }

    fn compute_vline_deadline(&self) -> Option<VirtTime> {
        if (self.regs0[reg0::CRTC_INT_CNTL] & CRTC_VLINE_INT_EN) == 0 || !self.vblank_timer_needed()
        {
            return None;
        }
        let v_total = (self.regs0[reg0::CRTC_V_TOTAL_DISP] & 0x07FF) + 1;
        let target = self.regs0[reg0::CRTC_VLINE_CRNT_VLINE] & 0x07FF;
        if v_total <= 1 || target >= v_total {
            return None;
        }
        let period = self.frame_period_ns().max(1);
        let offset_ns = ((u128::from(period) * u128::from(target)) / u128::from(v_total)) as u64;
        let candidate = self.frame_start.saturating_add(offset_ns);
        if candidate > self.now {
            Some(candidate)
        } else {
            None
        }
    }

    fn sync_vblank_schedule(&mut self) {
        if self.vblank_timer_needed() {
            if self.next_vblank.is_none() {
                self.frame_start = self.now;
                self.next_vblank = Some(self.now.saturating_add(self.frame_period_ns()));
            }
            self.next_vline = self.compute_vline_deadline();
        } else {
            self.next_vblank = None;
            self.next_vline = None;
        }
    }

    fn gp_io_sense_masks(&self) -> (u8, u8) {
        let gp = self.regs0[reg0::GP_IO];
        let dir = u8::from((gp & GPIO_SENSE0_DIR) != 0)
            | (u8::from((gp & GPIO_SENSE1_DIR) != 0) << 1)
            | (u8::from((gp & GPIO_SENSE2_DIR) != 0) << 2);
        let data = u8::from((gp & GPIO_SENSE0_BIT) != 0)
            | (u8::from((gp & GPIO_SENSE1_BIT) != 0) << 1)
            | (u8::from((gp & GPIO_SENSE2_BIT) != 0) << 2);
        (dir, data)
    }

    fn dac_cmp_output_active(&self) -> bool {
        let dac_cntl = self.regs0[reg0::DAC_CNTL];
        if (dac_cntl & (DAC_CMP_DISABLE | DAC_PDWN)) != 0 {
            return false;
        }
        if !self.monitor.dac_load_connected() {
            return false;
        }
        let ovr_active = (self.regs0[reg0::OVR_CLR] & 0xFFFF_FF00) != 0;
        let crtc_active = (self.regs0[reg0::CRTC_GEN_CNTL] & CRTC_ENABLE) != 0;
        ovr_active || crtc_active
    }

    fn update_irq_line(&mut self) {
        let int_cntl = self.regs0[reg0::CRTC_INT_CNTL];
        let vblank_active =
            (int_cntl & CRTC_VBLANK_INT_EN) != 0 && (int_cntl & CRTC_VBLANK_INT) != 0;
        let vline_active = (int_cntl & CRTC_VLINE_INT_EN) != 0 && (int_cntl & CRTC_VLINE_INT) != 0;
        let want = vblank_active || vline_active;
        if want != self.irq_asserted {
            self.irq_asserted = want;
            if let Some(sink) = &self.irq_sink {
                sink.set_level(self.irq_id, want);
            }
        }
    }

    fn current_scanline(&self) -> (u32, bool) {
        let v_total = (self.regs0[reg0::CRTC_V_TOTAL_DISP] & 0x07FF) + 1;
        let v_disp = ((self.regs0[reg0::CRTC_V_TOTAL_DISP] >> 16) & 0x07FF) + 1;
        if v_total <= 1 || !self.vblank_timer_needed() {
            return (0, false);
        }
        let period = self.frame_period_ns().max(1);
        let elapsed = self.now.checked_sub(self.frame_start).unwrap_or(0) % period;
        let line = ((u128::from(elapsed) * u128::from(v_total)) / u128::from(period)) as u32;
        (line.min(v_total - 1), line >= v_disp)
    }

    fn aperture_xor_mask(&self, upper_half: bool) -> usize {
        let mode = if upper_half {
            (self.regs0[reg0::MEM_CNTL] >> 26) & 0x03
        } else {
            (self.regs0[reg0::MEM_CNTL] >> 24) & 0x03
        };
        match mode {
            1 => 1, // Big-endian 16-bpp halfword byte swap
            2 => 3, // Big-endian 32-bpp dword byte reversal
            _ => 0, // Little-endian (no swap)
        }
    }

    fn read_vram(&self, offset: usize, size: AccessSize, upper_half: bool) -> u64 {
        let xor_mask = self.aperture_xor_mask(upper_half);
        let mut bytes = [0u8; 8];
        for (i, slot) in bytes.iter_mut().enumerate().take(size.byte_len()) {
            let idx = (offset + i) ^ xor_mask;
            *slot = self.vram.get(idx).copied().unwrap_or(0);
        }
        u64::from_le_bytes(bytes) & size.mask()
    }

    fn write_vram(&mut self, offset: usize, size: AccessSize, value: u64, upper_half: bool) {
        let xor_mask = self.aperture_xor_mask(upper_half);
        let bytes = value.to_le_bytes();
        let mut touched = false;
        for (i, &b) in bytes.iter().enumerate().take(size.byte_len()) {
            let idx = (offset + i) ^ xor_mask;
            if let Some(slot) = self.vram.get_mut(idx) {
                if *slot != b {
                    *slot = b;
                }
                touched = true;
            }
        }
        if touched {
            self.dirty = true;
        }
    }

    fn read_reg0_dword(&self, idx: usize) -> u32 {
        match idx {
            reg0::CRTC_VLINE_CRNT_VLINE => {
                let (crnt, _) = self.current_scanline();
                (self.regs0[idx] & 0x07FF) | ((crnt & 0x07FF) << 16)
            }
            reg0::CRTC_INT_CNTL => {
                let (_, in_vblank) = self.current_scanline();
                let base = self.regs0[idx] & !CRTC_VBLANK;
                if in_vblank { base | CRTC_VBLANK } else { base }
            }
            reg0::GP_IO => {
                let (dir_mask, data_mask) = self.gp_io_sense_masks();
                let pins = self.monitor.read_sense_pins(dir_mask, data_mask);
                let mut val =
                    self.regs0[idx] & !(GPIO_SENSE0_BIT | GPIO_SENSE1_BIT | GPIO_SENSE2_BIT);
                if (pins & 0x01) != 0 {
                    val |= GPIO_SENSE0_BIT;
                }
                if (pins & 0x02) != 0 {
                    val |= GPIO_SENSE1_BIT;
                }
                if (pins & 0x04) != 0 {
                    val |= GPIO_SENSE2_BIT;
                }
                val
            }
            reg0::DAC_CNTL => {
                let base =
                    (self.regs0[idx] & !(DAC_CMP_OUTPUT | DAC_TYPE_MASK)) | DAC_TYPE_24BIT_GAMMA;
                if self.dac_cmp_output_active() {
                    base | DAC_CMP_OUTPUT
                } else {
                    base
                }
            }
            reg0::CLOCK_CNTL => {
                let pll_addr = ((self.regs0[idx] >> 10) & 0x3F) as usize;
                let pll_val = u32::from(self.pll_regs[pll_addr]);
                (self.regs0[idx] & !0x00FF_0000) | (pll_val << 16)
            }
            reg0::CONFIG_CNTL => {
                let bar0_base = self.config.read(0x10, AccessSize::U32) & !0x0F;
                let ap_loc = ((bar0_base >> 22) & 0x03FF) << 4;
                (self.regs0[idx] & !0x0000_3FF3) | ap_loc | 0x02
            }
            reg0::CONFIG_CHIP_ID => {
                (u32::from(ATI_RAGE_PRO_REVISION_ID) << 24) | u32::from(ATI_RAGE_PRO_DEVICE_ID)
            }
            reg0::GUI_TRAJ_CNTL => {
                (self.regs0[reg0::DST_CNTL] & 0xFFFF)
                    | ((self.regs0[reg0::SRC_CNTL] & 0xFF) << 16)
                    | ((self.regs0[reg0::PAT_CNTL] & 0x07) << 24)
                    | ((self.regs0[reg0::HOST_CNTL] & 0x03) << 28)
            }
            reg0::FIFO_STAT => 0,
            reg0::GUI_STAT => {
                // `GUI_FIFO` bits [23:16] report free command FIFO DWORD entries (`RRG-G03300 p.5-66`).
                let fifo_free: u32 = match self.regs1[reg1::GUI_CNTL] & 0x03 {
                    0 => 192,
                    1 => 128,
                    2 => 64,
                    _ => 128,
                };
                fifo_free << 16
            }
            _ => self.regs0[idx],
        }
    }

    fn write_reg0_dword(&mut self, idx: usize, val: u32, byte_mask: u32) {
        // Any FIFO-queued 2D register write other than `HOST_DATA[0..=15]` cancels an incomplete
        // host-data rectangle (`RRG-G03300 p.5-33`).
        if idx >= 0x40 && !(reg0::HOST_DATA0..=reg0::HOST_DATA15).contains(&idx) {
            self.host_blit = None;
        }
        match idx {
            reg0::CONFIG_CHIP_ID | reg0::FIFO_STAT | reg0::GUI_STAT => {}
            reg0::CRTC_INT_CNTL => {
                // Bits 2 and 4 are W1C acknowledge flags; bit 0 is read-only VBLANK status.
                let w1c = val & byte_mask & (CRTC_VBLANK_INT | CRTC_VLINE_INT);
                let rw_mask = byte_mask & !(CRTC_VBLANK | CRTC_VBLANK_INT | CRTC_VLINE_INT);
                self.regs0[idx] = (self.regs0[idx] & !rw_mask & !w1c) | (val & rw_mask);
                self.update_irq_line();
                self.sync_vblank_schedule();
            }
            reg0::CLOCK_CNTL => {
                let prev = self.regs0[idx];
                let next = (prev & !byte_mask) | (val & byte_mask);
                self.regs0[idx] = next;
                let pll_wr_en = (next & (1 << 9)) != 0;
                // Commit PLL_DATA whenever byte 2 (bits 23:16) is written with PLL_WR_EN set.
                if pll_wr_en && (byte_mask & 0x00FF_0000) != 0 {
                    let pll_addr = ((next >> 10) & 0x3F) as usize;
                    self.pll_regs[pll_addr] = ((next >> 16) & 0xFF) as u8;
                }
            }
            reg0::CONFIG_CNTL => {
                // CFG_MEM_AP_SIZE and CFG_MEM_AP_LOC are read-only on PCI (`RRG-G03300 p.90`).
                let rw_mask = byte_mask & !0x0000_3FF3;
                self.regs0[idx] = (self.regs0[idx] & !rw_mask) | (val & rw_mask);
            }
            reg0::CRTC_GEN_CNTL => {
                self.regs0[idx] = (self.regs0[idx] & !byte_mask) | (val & byte_mask);
                self.dirty = true;
                self.sync_vblank_schedule();
                self.trace_mode_change();
            }
            reg0::CRTC_H_TOTAL_DISP | reg0::CRTC_V_TOTAL_DISP => {
                if (self.regs0[reg0::CRTC_GEN_CNTL] & CRTC_LOCK_REGS) == 0 {
                    self.regs0[idx] = (self.regs0[idx] & !byte_mask) | (val & byte_mask);
                    self.dirty = true;
                    self.sync_vblank_schedule();
                    self.trace_mode_change();
                }
            }
            reg0::CRTC_H_SYNC_STRT_WID | reg0::CRTC_V_SYNC_STRT_WID | reg0::CRTC_OFF_PITCH => {
                if (self.regs0[reg0::CRTC_GEN_CNTL] & CRTC_LOCK_REGS) == 0 {
                    self.regs0[idx] = (self.regs0[idx] & !byte_mask) | (val & byte_mask);
                    self.dirty = true;
                }
            }
            reg0::CRTC_VLINE_CRNT_VLINE => {
                // Only lower 11 bits (`CRTC_VLINE`) are writable; upper bits are read-only counter.
                let rw_mask = byte_mask & 0x0000_07FF;
                self.regs0[idx] = (self.regs0[idx] & !rw_mask) | (val & rw_mask);
                self.sync_vblank_schedule();
            }
            reg0::GP_IO => {
                let rw_mask = byte_mask & GPIO_VALID_MASK;
                self.regs0[idx] = (self.regs0[idx] & !rw_mask) | (val & rw_mask);
                let (dir_mask, data_mask) = self.gp_io_sense_masks();
                let host_scl_high = !((dir_mask & 0x02) != 0 && (data_mask & 0x02) == 0);
                let host_sda_high = !((dir_mask & 0x04) != 0 && (data_mask & 0x04) == 0);
                self.monitor.update_i2c_lines(host_scl_high, host_sda_high);
            }
            reg0::DAC_CNTL => {
                // Protect read-only `DAC_CMP_OUTPUT` and `DAC_TYPE`.
                let rw_mask = byte_mask & !(DAC_CMP_OUTPUT | DAC_TYPE_MASK);
                self.regs0[idx] = ((self.regs0[idx] & !rw_mask) | (val & rw_mask) & !DAC_TYPE_MASK)
                    | DAC_TYPE_24BIT_GAMMA;
                self.dirty = true;
            }
            reg0::OVR_CLR
            | reg0::CUR_CLR0
            | reg0::CUR_CLR1
            | reg0::CUR_OFFSET
            | reg0::CUR_HORZ_VERT_POSN
            | reg0::CUR_HORZ_VERT_OFF
            | reg0::GEN_TEST_CNTL => {
                self.regs0[idx] = (self.regs0[idx] & !byte_mask) | (val & byte_mask);
                self.dirty = true;
            }
            reg0::DST_X => {
                let next = (self.regs0[idx] & !byte_mask) | (val & byte_mask);
                self.regs0[idx] = next;
                self.regs0[reg0::DST_Y_X] =
                    (self.regs0[reg0::DST_Y_X] & 0x0000_FFFF) | ((next & 0xFFFF) << 16);
            }
            reg0::DST_Y => {
                let next = (self.regs0[idx] & !byte_mask) | (val & byte_mask);
                self.regs0[idx] = next;
                self.regs0[reg0::DST_Y_X] =
                    (self.regs0[reg0::DST_Y_X] & 0xFFFF_0000) | (next & 0xFFFF);
            }
            reg0::DST_Y_X | reg0::DST_Y_X_ALT => {
                let next = (self.regs0[reg0::DST_Y_X] & !byte_mask) | (val & byte_mask);
                self.regs0[reg0::DST_Y_X] = next;
                self.regs0[reg0::DST_Y_X_ALT] = next;
                self.regs0[reg0::DST_X] = (next >> 16) & 0xFFFF;
                self.regs0[reg0::DST_Y] = next & 0xFFFF;
            }
            reg0::DST_X_Y => {
                let next = (self.regs0[idx] & !byte_mask) | (val & byte_mask);
                self.regs0[idx] = next;
                let dst_x = next & 0xFFFF;
                let dst_y = (next >> 16) & 0xFFFF;
                self.regs0[reg0::DST_X] = dst_x;
                self.regs0[reg0::DST_Y] = dst_y;
                self.regs0[reg0::DST_Y_X] = (dst_x << 16) | dst_y;
                self.regs0[reg0::DST_Y_X_ALT] = (dst_x << 16) | dst_y;
            }
            reg0::DST_WIDTH => {
                let next = (self.regs0[idx] & !byte_mask) | (val & byte_mask);
                let fill_dis = (next & 0x8000_0000) != 0;
                let stored = next & 0x7FFF_FFFF;
                self.regs0[idx] = stored;
                self.regs0[reg0::DST_HEIGHT_WIDTH] =
                    (self.regs0[reg0::DST_HEIGHT_WIDTH] & 0x0000_FFFF) | ((stored & 0xFFFF) << 16);
                if !fill_dis {
                    self.start_2d_rect();
                }
            }
            reg0::DST_HEIGHT => {
                let next = (self.regs0[idx] & !byte_mask) | (val & byte_mask);
                self.regs0[idx] = next;
                self.regs0[reg0::DST_HEIGHT_WIDTH] =
                    (self.regs0[reg0::DST_HEIGHT_WIDTH] & 0xFFFF_0000) | (next & 0xFFFF);
            }
            reg0::DST_HEIGHT_WIDTH => {
                let next = (self.regs0[idx] & !byte_mask) | (val & byte_mask);
                self.regs0[idx] = next;
                self.regs0[reg0::DST_WIDTH] = (next >> 16) & 0xFFFF;
                self.regs0[reg0::DST_HEIGHT] = next & 0xFFFF;
                self.start_2d_rect();
            }
            reg0::DST_X_WIDTH => {
                let next = (self.regs0[idx] & !byte_mask) | (val & byte_mask);
                self.regs0[idx] = next;
                let dst_x = next & 0xFFFF;
                let dst_w = (next >> 16) & 0xFFFF;
                self.regs0[reg0::DST_X] = dst_x;
                self.regs0[reg0::DST_Y_X] =
                    (self.regs0[reg0::DST_Y_X] & 0x0000_FFFF) | (dst_x << 16);
                self.regs0[reg0::DST_Y_X_ALT] = self.regs0[reg0::DST_Y_X];
                self.regs0[reg0::DST_WIDTH] = dst_w;
                self.regs0[reg0::DST_HEIGHT_WIDTH] =
                    (self.regs0[reg0::DST_HEIGHT_WIDTH] & 0x0000_FFFF) | (dst_w << 16);
                self.start_2d_rect();
            }
            reg0::DST_BRES_LNTH | reg0::LEAD_BRES_LNTH_ALT => {
                let next = (self.regs0[reg0::DST_BRES_LNTH] & !byte_mask) | (val & byte_mask);
                self.regs0[reg0::DST_BRES_LNTH] = next;
                self.regs0[reg0::LEAD_BRES_LNTH_ALT] = next;
                self.regs0[reg0::DST_WIDTH] = next & 0xFFFF;
                // Bit 31 disables line/trap initiation; bit 15 selects trapezoid (`RRG-G03300 p.5-4`).
                if (next & 0x8000_8000) == 0 {
                    self.execute_2d_bresenham_line();
                }
            }
            reg0::DST_WIDTH_HEIGHT => {
                let next = (self.regs0[idx] & !byte_mask) | (val & byte_mask);
                self.regs0[idx] = next;
                let dst_w = next & 0xFFFF;
                let dst_h = (next >> 16) & 0xFFFF;
                self.regs0[reg0::DST_WIDTH] = dst_w;
                self.regs0[reg0::DST_HEIGHT] = dst_h;
                self.regs0[reg0::DST_HEIGHT_WIDTH] = (dst_w << 16) | dst_h;
                self.start_2d_rect();
            }
            reg0::SRC_X => {
                let next = (self.regs0[idx] & !byte_mask) | (val & byte_mask);
                self.regs0[idx] = next;
                self.regs0[reg0::SRC_Y_X] =
                    (self.regs0[reg0::SRC_Y_X] & 0x0000_FFFF) | ((next & 0xFFFF) << 16);
            }
            reg0::SRC_Y => {
                let next = (self.regs0[idx] & !byte_mask) | (val & byte_mask);
                self.regs0[idx] = next;
                self.regs0[reg0::SRC_Y_X] =
                    (self.regs0[reg0::SRC_Y_X] & 0xFFFF_0000) | (next & 0xFFFF);
            }
            reg0::SRC_Y_X => {
                let next = (self.regs0[idx] & !byte_mask) | (val & byte_mask);
                self.regs0[idx] = next;
                self.regs0[reg0::SRC_X] = (next >> 16) & 0xFFFF;
                self.regs0[reg0::SRC_Y] = next & 0xFFFF;
            }
            reg0::SRC_WIDTH1 => {
                let next = (self.regs0[idx] & !byte_mask) | (val & byte_mask);
                self.regs0[idx] = next;
                self.regs0[reg0::SRC_HEIGHT1_WIDTH1] =
                    (self.regs0[reg0::SRC_HEIGHT1_WIDTH1] & 0x0000_FFFF) | ((next & 0xFFFF) << 16);
            }
            reg0::SRC_HEIGHT1 => {
                let next = (self.regs0[idx] & !byte_mask) | (val & byte_mask);
                self.regs0[idx] = next;
                self.regs0[reg0::SRC_HEIGHT1_WIDTH1] =
                    (self.regs0[reg0::SRC_HEIGHT1_WIDTH1] & 0xFFFF_0000) | (next & 0xFFFF);
            }
            reg0::SRC_HEIGHT1_WIDTH1 => {
                let next = (self.regs0[idx] & !byte_mask) | (val & byte_mask);
                self.regs0[idx] = next;
                self.regs0[reg0::SRC_WIDTH1] = (next >> 16) & 0xFFFF;
                self.regs0[reg0::SRC_HEIGHT1] = next & 0xFFFF;
            }
            reg0::SRC_X_START => {
                let next = (self.regs0[idx] & !byte_mask) | (val & byte_mask);
                self.regs0[idx] = next;
                self.regs0[reg0::SRC_Y_X_START] =
                    (self.regs0[reg0::SRC_Y_X_START] & 0x0000_FFFF) | ((next & 0xFFFF) << 16);
            }
            reg0::SRC_Y_START => {
                let next = (self.regs0[idx] & !byte_mask) | (val & byte_mask);
                self.regs0[idx] = next;
                self.regs0[reg0::SRC_Y_X_START] =
                    (self.regs0[reg0::SRC_Y_X_START] & 0xFFFF_0000) | (next & 0xFFFF);
            }
            reg0::SRC_Y_X_START => {
                let next = (self.regs0[idx] & !byte_mask) | (val & byte_mask);
                self.regs0[idx] = next;
                self.regs0[reg0::SRC_X_START] = (next >> 16) & 0xFFFF;
                self.regs0[reg0::SRC_Y_START] = next & 0xFFFF;
            }
            reg0::SRC_WIDTH2 => {
                let next = (self.regs0[idx] & !byte_mask) | (val & byte_mask);
                self.regs0[idx] = next;
                self.regs0[reg0::SRC_HEIGHT2_WIDTH2] =
                    (self.regs0[reg0::SRC_HEIGHT2_WIDTH2] & 0x0000_FFFF) | ((next & 0xFFFF) << 16);
            }
            reg0::SRC_HEIGHT2 => {
                let next = (self.regs0[idx] & !byte_mask) | (val & byte_mask);
                self.regs0[idx] = next;
                self.regs0[reg0::SRC_HEIGHT2_WIDTH2] =
                    (self.regs0[reg0::SRC_HEIGHT2_WIDTH2] & 0xFFFF_0000) | (next & 0xFFFF);
            }
            reg0::SRC_HEIGHT2_WIDTH2 => {
                let next = (self.regs0[idx] & !byte_mask) | (val & byte_mask);
                self.regs0[idx] = next;
                self.regs0[reg0::SRC_WIDTH2] = (next >> 16) & 0xFFFF;
                self.regs0[reg0::SRC_HEIGHT2] = next & 0xFFFF;
            }
            reg0::HOST_DATA0..=reg0::HOST_DATA15 => {
                let next = (self.regs0[idx] & !byte_mask) | (val & byte_mask);
                self.regs0[idx] = next;
                self.feed_host_data(next);
            }
            reg0::DP_FRGD_CLR_MIX => {
                let next = (self.regs0[idx] & !byte_mask) | (val & byte_mask);
                self.regs0[idx] = next;
                self.regs0[reg0::DP_FRGD_CLR] = next & 0xFFFF;
                let frgd_mix = (next >> 16) & 0x1F;
                let bkgd_mix = (next >> 24) & 0x1F;
                self.regs0[reg0::DP_MIX] = (frgd_mix << 16) | bkgd_mix;
            }
            reg0::DP_FRGD_BKGD_CLR => {
                let next = (self.regs0[idx] & !byte_mask) | (val & byte_mask);
                self.regs0[idx] = next;
                self.regs0[reg0::DP_FRGD_CLR] = next & 0xFFFF;
                self.regs0[reg0::DP_BKGD_CLR] = (next >> 16) & 0xFFFF;
            }
            reg0::DP_SET_GUI_ENGINE2 => {
                let next = (self.regs0[idx] & !byte_mask) | (val & byte_mask);
                self.regs0[idx] = next;
                self.apply_set_gui_engine2(next);
            }
            reg0::DP_SET_GUI_ENGINE => {
                let next = (self.regs0[idx] & !byte_mask) | (val & byte_mask);
                self.regs0[idx] = next;
                self.apply_set_gui_engine(next);
            }
            reg0::GUI_TRAJ_CNTL => {
                let cur = self.read_reg0_dword(reg0::GUI_TRAJ_CNTL);
                let next = (cur & !byte_mask) | (val & byte_mask);
                self.regs0[idx] = next;
                self.regs0[reg0::DST_CNTL] =
                    (self.regs0[reg0::DST_CNTL] & !0xFFFF) | (next & 0xFFFF);
                self.regs0[reg0::SRC_CNTL] =
                    (self.regs0[reg0::SRC_CNTL] & !0xFF) | ((next >> 16) & 0xFF);
                self.regs0[reg0::PAT_CNTL] =
                    (self.regs0[reg0::PAT_CNTL] & !0x07) | ((next >> 24) & 0x07);
                self.regs0[reg0::HOST_CNTL] =
                    (self.regs0[reg0::HOST_CNTL] & !0x03) | ((next >> 28) & 0x03);
            }
            reg0::SC_LEFT => {
                let next = (self.regs0[idx] & !byte_mask) | (val & byte_mask);
                self.regs0[idx] = next;
                self.regs0[reg0::SC_LEFT_RIGHT] =
                    (self.regs0[reg0::SC_LEFT_RIGHT] & 0xFFFF_0000) | (next & 0xFFFF);
            }
            reg0::SC_RIGHT => {
                let next = (self.regs0[idx] & !byte_mask) | (val & byte_mask);
                self.regs0[idx] = next;
                self.regs0[reg0::SC_LEFT_RIGHT] =
                    (self.regs0[reg0::SC_LEFT_RIGHT] & 0x0000_FFFF) | ((next & 0xFFFF) << 16);
            }
            reg0::SC_LEFT_RIGHT => {
                let next = (self.regs0[idx] & !byte_mask) | (val & byte_mask);
                self.regs0[idx] = next;
                self.regs0[reg0::SC_LEFT] = next & 0xFFFF;
                self.regs0[reg0::SC_RIGHT] = (next >> 16) & 0xFFFF;
            }
            reg0::SC_TOP => {
                let next = (self.regs0[idx] & !byte_mask) | (val & byte_mask);
                self.regs0[idx] = next;
                self.regs0[reg0::SC_TOP_BOTTOM] =
                    (self.regs0[reg0::SC_TOP_BOTTOM] & 0xFFFF_0000) | (next & 0xFFFF);
            }
            reg0::SC_BOTTOM => {
                let next = (self.regs0[idx] & !byte_mask) | (val & byte_mask);
                self.regs0[idx] = next;
                self.regs0[reg0::SC_TOP_BOTTOM] =
                    (self.regs0[reg0::SC_TOP_BOTTOM] & 0x0000_FFFF) | ((next & 0xFFFF) << 16);
            }
            reg0::SC_TOP_BOTTOM => {
                let next = (self.regs0[idx] & !byte_mask) | (val & byte_mask);
                self.regs0[idx] = next;
                self.regs0[reg0::SC_TOP] = next & 0xFFFF;
                self.regs0[reg0::SC_BOTTOM] = (next >> 16) & 0xFFFF;
            }
            _ => {
                self.regs0[idx] = (self.regs0[idx] & !byte_mask) | (val & byte_mask);
            }
        }
    }

    fn read_dac_byte(&mut self, lane: usize) -> u8 {
        match lane {
            0 => self.dac_w_index,
            1 => {
                let raw = self.palette[self.dac_r_index as usize][self.dac_r_comp as usize];
                let out = if (self.regs0[reg0::DAC_CNTL] & DAC_8BIT_EN) != 0 {
                    raw
                } else {
                    raw >> 2
                };
                self.dac_r_comp += 1;
                if self.dac_r_comp >= 3 {
                    self.dac_r_comp = 0;
                    self.dac_r_index = self.dac_r_index.wrapping_add(1);
                }
                out
            }
            2 => self.dac_mask,
            3 => self.dac_r_index,
            _ => 0,
        }
    }

    fn write_dac_byte(&mut self, lane: usize, byte: u8) {
        match lane {
            0 => {
                self.dac_w_index = byte;
                self.dac_w_comp = 0;
            }
            1 => {
                let scaled = if (self.regs0[reg0::DAC_CNTL] & DAC_8BIT_EN) != 0 {
                    byte
                } else {
                    let v6 = byte & 0x3F;
                    (v6 << 2) | (v6 >> 4)
                };
                self.palette[self.dac_w_index as usize][self.dac_w_comp as usize] = scaled;
                self.dac_w_comp += 1;
                if self.dac_w_comp >= 3 {
                    self.dac_w_comp = 0;
                    self.dac_w_index = self.dac_w_index.wrapping_add(1);
                }
                self.dirty = true;
            }
            2 => {
                self.dac_mask = byte;
                self.dirty = true;
            }
            3 => {
                self.dac_r_index = byte;
                self.dac_r_comp = 0;
            }
            _ => {}
        }
    }

    fn read_mmio_block(&mut self, block1: bool, rel: u64, size: AccessSize) -> BusResult<u64> {
        let dword_idx = ((rel >> 2) & 0xFF) as usize;
        let lane = (rel & 3) as usize;
        let bytes = size.byte_len();
        if lane + bytes > 4 {
            return Err(BusFault::TransferError);
        }
        if !block1 && dword_idx == reg0::DAC_REGS {
            let mut out = 0u64;
            for i in 0..bytes {
                out |= u64::from(self.read_dac_byte(lane + i)) << (i * 8);
            }
            return Ok(out);
        }
        let word = if block1 {
            self.regs1[dword_idx]
        } else {
            self.read_reg0_dword(dword_idx)
        };
        Ok(u64::from(word >> (lane * 8)) & size.mask())
    }

    fn write_mmio_block(
        &mut self,
        block1: bool,
        rel: u64,
        size: AccessSize,
        value: u64,
    ) -> BusResult<()> {
        let dword_idx = ((rel >> 2) & 0xFF) as usize;
        let lane = (rel & 3) as usize;
        let bytes = size.byte_len();
        if lane + bytes > 4 {
            return Err(BusFault::TransferError);
        }
        if !block1 && dword_idx == reg0::DAC_REGS {
            for i in 0..bytes {
                let b = ((value >> (i * 8)) & 0xFF) as u8;
                self.write_dac_byte(lane + i, b);
            }
            return Ok(());
        }
        let shift = (lane * 8) as u32;
        let mask = (size.mask() as u32) << shift;
        let shifted = ((value as u32) << shift) & mask;
        if block1 {
            self.regs1[dword_idx] = (self.regs1[dword_idx] & !mask) | shifted;
        } else {
            self.write_reg0_dword(dword_idx, shifted, mask);
        }
        Ok(())
    }

    fn apply_set_gui_engine2(&mut self, val: u32) {
        let bkgd_mix = val & 0x0F;
        let frgd_mix = (val >> 4) & 0x0F;
        self.regs0[reg0::DP_MIX] = (frgd_mix << 16) | bkgd_mix;

        let bkgd_src = (val >> 8) & 0x07;
        let frgd_src = (val >> 11) & 0x07;
        let mono_src = (val >> 14) & 0x03;
        self.regs0[reg0::DP_SRC] = (mono_src << 16) | (frgd_src << 8) | bkgd_src;

        let dst_x_dir = (val >> 16) & 0x01;
        let dst_y_dir = (val >> 17) & 0x01;
        let pat_mono_en = (val >> 18) & 0x01;
        let src_patt_rot_en = (val >> 19) & 0x01;
        let fast_fill_en = (val >> 20) & 0x01;
        let block_write_en = (val >> 21) & 0x01;

        self.regs0[reg0::DST_CNTL] = dst_x_dir | (dst_y_dir << 1);
        self.regs0[reg0::PAT_CNTL] = pat_mono_en;
        let src_patt_bits = if src_patt_rot_en != 0 { 0x03 } else { 0x00 };
        self.regs0[reg0::SRC_CNTL] = src_patt_bits | (fast_fill_en << 6) | (block_write_en << 14);

        if ((val >> 22) & 0x01) != 0 {
            self.regs0[reg0::DP_WRITE_MASK] = 0xFFFF_FFFF;
        }

        let dst_pw = (val >> 23) & 0x07;
        let src_pw = if ((val >> 26) & 0x01) != 0 { dst_pw } else { 0 };
        // Table 5-13: clears DP_HOST_PIX_WIDTH and DP_BYTE_PIX_ORDER.
        let mut pix_w =
            self.regs0[reg0::DP_PIX_WIDTH] & !((0x0F << 16) | (1 << 24) | 0x0F | (0x0F << 8));
        pix_w |= dst_pw | (src_pw << 8);
        self.regs0[reg0::DP_PIX_WIDTH] = pix_w;

        let pitch_code = ((val >> 27) & 0x0F) as usize;
        if let Some(pitch8) = self.decode_gui_engine_pitch(pitch_code, false) {
            self.regs0[reg0::DST_OFF_PITCH] =
                (self.regs0[reg0::DST_OFF_PITCH] & 0x003F_FFFF) | ((pitch8 & 0x03FF) << 22);
        }
        if ((val >> 31) & 0x01) != 0 {
            self.regs0[reg0::SRC_OFF_PITCH] = self.regs0[reg0::DST_OFF_PITCH];
        } else {
            self.regs0[reg0::SRC_OFF_PITCH] = 0;
        }

        // Table 5-13 fixed register resets.
        self.regs0[reg0::DST_X] = 0;
        self.regs0[reg0::DST_Y] = 0;
        self.regs0[reg0::DST_Y_X] = 0;
        self.regs0[reg0::DST_Y_X_ALT] = 0;
        self.regs0[reg0::DST_WIDTH] = 0;
        self.regs0[reg0::DST_HEIGHT] = 0;
        self.regs0[reg0::DST_HEIGHT_WIDTH] = 0;
        self.regs0[reg0::SRC_X] = 0;
        self.regs0[reg0::SRC_Y] = 0;
        self.regs0[reg0::SRC_Y_X] = 0;
        self.regs0[reg0::CLR_CMP_CNTL] = 0;
    }

    fn apply_set_gui_engine(&mut self, val: u32) {
        let dst_pw = val & 0x07;
        let src_pw = if ((val >> 3) & 0x01) != 0 { dst_pw } else { 0 };
        let host_triple = (val >> 23) & 0x01;
        // Table 5-11 clears DP_HOST_PIX_WIDTH, DP_BYTE_PIX_ORDER, and auxiliary pixel widths.
        self.regs0[reg0::DP_PIX_WIDTH] = dst_pw | (src_pw << 8) | (host_triple << 13);

        let dst_offset = match (val >> 4) & 0x07 {
            0 => 0,
            1 => (256 * 1024) / 8,
            2 => (512 * 1024) / 8,
            3 => (768 * 1024) / 8,
            4 => (1024 * 1024) / 8,
            6 => self.regs0[reg0::USR1_DST_OFF_PITCH] & 0x003F_FFFF,
            7 => self.regs0[reg0::USR2_DST_OFF_PITCH] & 0x003F_FFFF,
            _ => self.regs0[reg0::DST_OFF_PITCH] & 0x003F_FFFF,
        };
        let pitch_code = ((val >> 7) & 0x0F) as usize;
        let pitch_by_2 = ((val >> 11) & 0x01) != 0;
        let pitch8 = self
            .decode_gui_engine_pitch(pitch_code, pitch_by_2)
            .unwrap_or((self.regs0[reg0::DST_OFF_PITCH] >> 22) & 0x03FF);
        self.regs0[reg0::DST_OFF_PITCH] = (dst_offset & 0x003F_FFFF) | ((pitch8 & 0x03FF) << 22);
        if ((val >> 12) & 0x01) != 0 {
            self.regs0[reg0::SRC_OFF_PITCH] = self.regs0[reg0::DST_OFF_PITCH];
        } else {
            self.regs0[reg0::SRC_OFF_PITCH] = 0;
        }

        let (sw, sh) = match (val >> 13) & 0x03 {
            0 => (8u32, 8u32),
            1 => (32u32, 1u32),
            2 => (24u32, 8u32),
            _ => (8u32, 8u32),
        };
        let hw = (sw << 16) | sh;
        self.regs0[reg0::SRC_WIDTH1] = sw;
        self.regs0[reg0::SRC_HEIGHT1] = sh;
        self.regs0[reg0::SRC_HEIGHT1_WIDTH1] = hw;
        self.regs0[reg0::SRC_WIDTH2] = sw;
        self.regs0[reg0::SRC_HEIGHT2] = sh;
        self.regs0[reg0::SRC_HEIGHT2_WIDTH2] = hw;

        // Table 5-12 DRAWING_COMBO presets (`RRG-G03300 pp. 5-55..5-56`).
        let (dp_src, dp_mix, traj) = match (val >> 15) & 0x0F {
            0x1 => (0x0000_0100, 0x0007_0003, 0x0000_0023),
            0x2 => (0x0000_0200, 0x0007_0007, 0x0000_0003),
            0x3 => (0x0002_0100, 0x0007_0007, 0x0000_0003),
            0x4 => (0x0000_0100, 0x0007_0007, 0x0000_0023),
            0x5 => (0x0001_0100, 0x0007_0007, 0x0100_0003),
            0x6 => (0x0000_0100, 0x0007_0007, 0x0000_0003),
            0x7 => (0x0000_0300, 0x0007_0007, 0x0003_0003),
            0x8 => (0x0000_0300, 0x0007_0007, 0x0000_0000),
            0x9 => (0x0000_0300, 0x0007_0007, 0x0000_0001),
            0xA => (0x0000_0300, 0x0007_0007, 0x0000_0002),
            0xB => (0x0000_0300, 0x0007_0007, 0x0000_0003),
            0xC => (0x0002_0100, 0x0007_0003, 0x1004_001B),
            0xD => (0x0002_0100, 0x0007_0003, 0x0004_001B),
            0xF => (0x0000_0300, 0x0007_0007, 0x0004_001B),
            _ => (
                self.regs0[reg0::DP_SRC],
                self.regs0[reg0::DP_MIX],
                self.read_reg0_dword(reg0::GUI_TRAJ_CNTL),
            ),
        };
        self.regs0[reg0::DP_SRC] = dp_src;
        self.regs0[reg0::DP_MIX] = dp_mix;
        self.regs0[reg0::DST_CNTL] = traj & 0xFFFF;
        let fast_fill = (val >> 24) & 0x01;
        let block_write = (val >> 25) & 0x01;
        self.regs0[reg0::SRC_CNTL] = ((traj >> 16) & 0xFF) | (fast_fill << 6) | (block_write << 14);
        self.regs0[reg0::PAT_CNTL] = (traj >> 24) & 0x07;
        self.regs0[reg0::HOST_CNTL] = (traj >> 28) & 0x03;

        // Table 5-11 fixed resets.
        self.regs0[reg0::DST_X] = 0;
        self.regs0[reg0::DST_Y] = 0;
        self.regs0[reg0::DST_Y_X] = 0;
        self.regs0[reg0::DST_Y_X_ALT] = 0;
        self.regs0[reg0::DST_WIDTH] = 0;
        self.regs0[reg0::DST_HEIGHT] = 0;
        self.regs0[reg0::DST_HEIGHT_WIDTH] = 0;
        self.regs0[reg0::SRC_X] = 0;
        self.regs0[reg0::SRC_Y] = 0;
        self.regs0[reg0::SRC_Y_X] = 0;
        self.regs0[reg0::SRC_X_START] = 0;
        self.regs0[reg0::SRC_Y_START] = 0;
        self.regs0[reg0::SRC_Y_X_START] = 0;
        self.regs0[reg0::SC_LEFT] = 0;
        self.regs0[reg0::SC_RIGHT] = 0x1FFF;
        self.regs0[reg0::SC_LEFT_RIGHT] = 0x1FFF_0000;
        self.regs0[reg0::SC_TOP] = 0;
        self.regs0[reg0::SC_BOTTOM] = 0x3FFF;
        self.regs0[reg0::SC_TOP_BOTTOM] = 0x3FFF_0000;
        self.regs0[reg0::DP_WRITE_MASK] = 0xFFFF_FFFF;
        self.regs0[reg0::CLR_CMP_CNTL] = 0;
    }

    fn decode_gui_engine_pitch(&self, code: usize, by_2: bool) -> Option<u32> {
        const PITCH_TABLE_PX: [u32; 16] = [
            0, 320, 352, 384, 640, 800, 896, 512, 1024, 1152, 1280, 400, 832, 1600, 448, 2048,
        ];
        if code == 0 {
            let usr = if by_2 {
                (self.regs0[reg0::USR2_DST_OFF_PITCH] >> 22) & 0x03FF
            } else {
                let u1 = (self.regs0[reg0::USR1_DST_OFF_PITCH] >> 22) & 0x03FF;
                if u1 != 0 {
                    u1
                } else {
                    self.regs0[reg0::USR_DST_PITCH] & 0x03FF
                }
            };
            return (usr != 0).then_some(usr);
        }
        let mut pitch8 = PITCH_TABLE_PX[code] / 8;
        if by_2 {
            pitch8 = pitch8.saturating_mul(2);
        }
        Some(pitch8)
    }

    fn dst_bpp_bytes(&self) -> Option<usize> {
        match self.regs0[reg0::DP_PIX_WIDTH] & 0x0F {
            2 | 7 | 8 | 9 => Some(1), // 8bpp pseudocolor / RGB332 / Y8
            3 | 4 => Some(2),         // 15/16bpp
            5 => Some(3),             // 24bpp
            6 => Some(4),             // 32bpp
            _ => None,
        }
    }

    fn host_bpp_bytes(&self, dst_bpp: usize) -> usize {
        match (self.regs0[reg0::DP_PIX_WIDTH] >> 16) & 0x0F {
            2 | 7 | 8 | 9 => 1,
            3 | 4 => 2,
            5 => 3,
            6 => 4,
            _ => dst_bpp,
        }
    }

    fn rect_needs_host_data(&self) -> bool {
        let dp_src = self.regs0[reg0::DP_SRC];
        let mono_src = (dp_src >> 16) & 0x03;
        let frgd_src = (dp_src >> 8) & 0x07;
        let bkgd_src = dp_src & 0x07;
        mono_src == 2 || frgd_src == 2 || (mono_src != 0 && bkgd_src == 2)
    }

    fn apply_tile_side_effects(&mut self, dst_x0: i32, dst_y0: i32, width: i32, height: i32) {
        let dst_cntl = self.regs0[reg0::DST_CNTL];
        let x_dir = if (dst_cntl & 0x01) != 0 { 1 } else { -1 };
        let y_dir = if (dst_cntl & 0x02) != 0 { 1 } else { -1 };
        if (dst_cntl & 0x08) != 0 {
            let next_x = ((dst_x0 + width * x_dir) & 0x3FFF) as u32;
            self.regs0[reg0::DST_X] = next_x;
            self.regs0[reg0::DST_Y_X] = (self.regs0[reg0::DST_Y_X] & 0x0000_FFFF) | (next_x << 16);
            self.regs0[reg0::DST_Y_X_ALT] = self.regs0[reg0::DST_Y_X];
        }
        if (dst_cntl & 0x10) != 0 {
            let next_y = ((dst_y0 + height * y_dir) & 0x7FFF) as u32;
            self.regs0[reg0::DST_Y] = next_y;
            self.regs0[reg0::DST_Y_X] = (self.regs0[reg0::DST_Y_X] & 0xFFFF_0000) | next_y;
            self.regs0[reg0::DST_Y_X_ALT] = self.regs0[reg0::DST_Y_X];
        }
    }

    /// Executes a 2D Bresenham line initiated by `DST_BRES_LNTH` (`RRG-G03300 pp.5-1..5-5`).
    fn execute_2d_bresenham_line(&mut self) {
        let Some(dst_bpp) = self.dst_bpp_bytes() else {
            return;
        };
        let dst_base = ((self.regs0[reg0::DST_OFF_PITCH] & 0x000F_FFFF) as usize) * 8;
        let dst_pitch = (((self.regs0[reg0::DST_OFF_PITCH] >> 22) & 0x03FF) as i32) * 8;
        if dst_pitch <= 0 {
            return;
        }

        let dst_cntl = self.regs0[reg0::DST_CNTL];
        let x_dir: i32 = if (dst_cntl & 0x01) != 0 { 1 } else { -1 };
        let y_dir: i32 = if (dst_cntl & 0x02) != 0 { 1 } else { -1 };
        let y_major = (dst_cntl & 0x04) != 0;
        let last_pel = (dst_cntl & 0x20) != 0;
        let zero_is_neg = (dst_cntl & 0x0800) != 0;

        let raw_len = (self.regs0[reg0::DST_BRES_LNTH] & 0x7FFF) as i32;
        let count = if last_pel { raw_len } else { raw_len - 1 };
        if count <= 0 {
            return;
        }

        let mut dx = sign_extend_14(self.regs0[reg0::DST_Y_X] >> 16);
        let mut dy = sign_extend_15(self.regs0[reg0::DST_Y_X]);
        let mut err = sign_extend_18(self.regs0[reg0::DST_BRES_ERR]);
        let inc = sign_extend_18(self.regs0[reg0::DST_BRES_INC]);
        let dec = sign_extend_18(self.regs0[reg0::DST_BRES_DEC]);
        let mono_src = (self.regs0[reg0::DP_SRC] >> 16) & 0x03;

        for step in 0..count {
            let mono_bit = match mono_src {
                0 => true,
                1 => self.sample_mono_pattern_bit(dx, dy),
                _ => true,
            };
            self.write_2d_pixel(
                dx, dy, step, 0, count, dst_bpp, dst_base, dst_pitch, mono_bit, None,
            );
            let is_neg = if zero_is_neg { err <= 0 } else { err < 0 };
            if y_major {
                dy += y_dir;
                if is_neg {
                    err = err.wrapping_add(inc);
                } else {
                    dx += x_dir;
                    err = err.wrapping_add(dec);
                }
            } else {
                dx += x_dir;
                if is_neg {
                    err = err.wrapping_add(inc);
                } else {
                    dy += y_dir;
                    err = err.wrapping_add(dec);
                }
            }
        }
        let end_x = (dx & 0x3FFF) as u32;
        let end_y = (dy & 0x7FFF) as u32;
        self.regs0[reg0::DST_X] = end_x;
        self.regs0[reg0::DST_Y] = end_y;
        self.regs0[reg0::DST_Y_X] = (end_x << 16) | end_y;
        self.regs0[reg0::DST_Y_X_ALT] = self.regs0[reg0::DST_Y_X];
        self.regs0[reg0::DST_BRES_ERR] = (err as u32) & 0x0003_FFFF;
        self.dirty = true;
    }

    /// Initiates a 2D rectangular draw operation triggered by `DST_HEIGHT_WIDTH`,
    /// `DST_WIDTH_HEIGHT`, `DST_WIDTH` (`bit 31 == 0`), or `DST_X_WIDTH`.
    fn start_2d_rect(&mut self) {
        let width = ((self.regs0[reg0::DST_HEIGHT_WIDTH] >> 16) & 0x1FFF) as i32;
        let height = (self.regs0[reg0::DST_HEIGHT_WIDTH] & 0x3FFF) as i32;
        if width <= 0 || height <= 0 {
            return;
        }
        if self.dst_bpp_bytes().is_none() {
            return;
        }
        let dst_pitch = (((self.regs0[reg0::DST_OFF_PITCH] >> 22) & 0x03FF) as i32) * 8;
        if dst_pitch <= 0 {
            return;
        }

        let dst_x0 = sign_extend_14(self.regs0[reg0::DST_Y_X] >> 16);
        let dst_y0 = sign_extend_15(self.regs0[reg0::DST_Y_X]);

        if self.rect_needs_host_data() {
            self.host_blit = Some(HostBlitState {
                dst_x0,
                dst_y0,
                width,
                height,
                col: 0,
                row: 0,
            });
            return;
        }

        self.execute_2d_rect(dst_x0, dst_y0, width, height);
    }

    /// Evaluates one pixel through the Mach64 2D data path (mono select, color source,
    /// color-compare keying, ALU mix, and write mask) and writes it into VRAM.
    #[allow(clippy::too_many_arguments)]
    fn write_2d_pixel(
        &mut self,
        dx: i32,
        dy: i32,
        col: i32,
        row: i32,
        width: i32,
        dst_bpp: usize,
        dst_base: usize,
        dst_pitch: i32,
        mono_bit: bool,
        host_color: Option<u32>,
    ) {
        let sc_left = sign_extend_14(self.regs0[reg0::SC_LEFT]);
        let sc_right = sign_extend_14(self.regs0[reg0::SC_RIGHT]);
        let sc_top = sign_extend_15(self.regs0[reg0::SC_TOP]);
        let sc_bottom = sign_extend_15(self.regs0[reg0::SC_BOTTOM]);
        if dx < sc_left || dx > sc_right || dy < sc_top || dy > sc_bottom || dx < 0 || dy < 0 {
            return;
        }

        let dst_addr = dst_base + (dy as usize * dst_pitch as usize + dx as usize) * dst_bpp;
        if dst_addr + dst_bpp > self.vram.len() {
            return;
        }

        let dp_src = self.regs0[reg0::DP_SRC];
        let dp_mix = self.regs0[reg0::DP_MIX];
        let (src_sel, mix) = if mono_bit {
            ((dp_src >> 8) & 0x07, ((dp_mix >> 16) & 0x1F) as u8)
        } else {
            (dp_src & 0x07, (dp_mix & 0x1F) as u8)
        };

        // Fast skip for NOP mix (`3` = leave destination unchanged) when color compare is off.
        let cmp_cntl = self.regs0[reg0::CLR_CMP_CNTL];
        let cmp_fcn = cmp_cntl & 0x07;
        if mix == 0x03 && cmp_fcn == 0 {
            return;
        }

        // 24-bpp packed byte rotation (`DST_24_ROT_EN`, `RRG-G03300 p.5-1`).
        let dst_cntl = self.regs0[reg0::DST_CNTL];
        let rot24_shift = if dst_bpp == 1 && (dst_cntl & 0x80) != 0 {
            let init_rot = (dst_cntl >> 4) & 0x07;
            ((init_rot + dx.rem_euclid(3) as u32) % 3) * 8
        } else {
            0
        };

        let src_pixel = match src_sel {
            0 => self.regs0[reg0::DP_BKGD_CLR] >> rot24_shift,
            1 => self.regs0[reg0::DP_FRGD_CLR] >> rot24_shift,
            2 => host_color.unwrap_or(0),
            3 => match self.sample_blit_source_pixel(dx, dy, col, row, width, dst_bpp) {
                Some(px) => px,
                None => return,
            },
            4 => self.sample_color_pattern_pixel(dx, dy),
            _ => return,
        };

        let dst_pixel = read_vram_pixel(&self.vram, dst_addr, dst_bpp);

        // Color compare keying (`RRG-G03300 p.5-61`): true result inhibits overwriting DST.
        if cmp_fcn != 0 {
            let px_mask = match dst_bpp {
                1 => 0x0000_00FF,
                2 => 0x0000_FFFF,
                3 => 0x00FF_FFFF,
                _ => 0xFFFF_FFFF,
            };
            let cmp_mask = self.regs0[reg0::CLR_CMP_MSK] & px_mask;
            let cmp_clr = self.regs0[reg0::CLR_CMP_CLR] & cmp_mask;
            let cmp_val = if ((cmp_cntl >> 24) & 0x03) == 1 {
                src_pixel & cmp_mask
            } else {
                dst_pixel & cmp_mask
            };
            let inhibit = match cmp_fcn {
                1 => true,
                4 => cmp_val != cmp_clr,
                5 => cmp_val == cmp_clr,
                _ => false,
            };
            if inhibit {
                return;
            }
        }

        let mixed = apply_mach64_rop(mix, src_pixel, dst_pixel);
        let write_mask = self.regs0[reg0::DP_WRITE_MASK] >> rot24_shift;
        let final_pixel = (dst_pixel & !write_mask) | (mixed & write_mask);
        write_vram_pixel(&mut self.vram, dst_addr, dst_bpp, final_pixel);
    }

    fn sample_mono_pattern_bit(&self, dx: i32, dy: i32) -> bool {
        let row = (dy & 7) as u32;
        let word = if row < 4 {
            self.regs0[reg0::PAT_REG0]
        } else {
            self.regs0[reg0::PAT_REG1]
        };
        let byte = (word >> ((row & 3) * 8)) & 0xFF;
        let x_bit = (dx & 7) as u32;
        let bit_pos = if ((self.regs0[reg0::DP_PIX_WIDTH] >> 24) & 1) != 0 {
            x_bit
        } else {
            7 - x_bit
        };
        ((byte >> bit_pos) & 1) != 0
    }

    fn sample_color_pattern_pixel(&self, dx: i32, dy: i32) -> u32 {
        let pat_cntl = self.regs0[reg0::PAT_CNTL];
        if (pat_cntl & 0x04) != 0 {
            // Color 8x1x8 (`RRG-G03300 Table 5-5`)
            let word = if (dx & 4) == 0 {
                self.regs0[reg0::PAT_REG0]
            } else {
                self.regs0[reg0::PAT_REG1]
            };
            (word >> (((dx & 3) as u32) * 8)) & 0xFF
        } else {
            // Color 4x2x8 (`RRG-G03300 Table 5-4`)
            let word = if (dy & 1) == 0 {
                self.regs0[reg0::PAT_REG0]
            } else {
                self.regs0[reg0::PAT_REG1]
            };
            (word >> (((dx & 3) as u32) * 8)) & 0xFF
        }
    }

    fn sample_blit_source_pixel(
        &self,
        dx: i32,
        dy: i32,
        col: i32,
        row: i32,
        width: i32,
        dst_bpp: usize,
    ) -> Option<u32> {
        let src_off_pitch = self.regs0[reg0::SRC_OFF_PITCH];
        let src_base = ((src_off_pitch & 0x000F_FFFF) as usize) * 8;
        let src_cntl = self.regs0[reg0::SRC_CNTL];
        let src_linear = (src_cntl & 0x04) != 0;
        let src_8x8_brush = (src_cntl & 0x20) != 0;

        if src_linear && src_8x8_brush {
            let idx = ((dy & 7) as usize) * 8 + ((dx & 7) as usize);
            let addr = src_base + idx * dst_bpp;
            return (addr + dst_bpp <= self.vram.len())
                .then(|| read_vram_pixel(&self.vram, addr, dst_bpp));
        }
        if src_linear {
            let idx = row as usize * width as usize + col as usize;
            let addr = src_base + idx * dst_bpp;
            return (addr + dst_bpp <= self.vram.len())
                .then(|| read_vram_pixel(&self.vram, addr, dst_bpp));
        }

        let src_pitch = (((src_off_pitch >> 22) & 0x03FF) as i32) * 8;
        if src_pitch <= 0 {
            return None;
        }
        let (sx, sy) = self.compute_blit_source_xy(col, row);
        if sx < 0 || sy < 0 {
            return None;
        }
        let src_addr = src_base + (sy as usize * src_pitch as usize + sx as usize) * dst_bpp;
        (src_addr + dst_bpp <= self.vram.len())
            .then(|| read_vram_pixel(&self.vram, src_addr, dst_bpp))
    }

    fn sample_blit_mono_bit(&self, col: i32, row: i32, width: i32) -> bool {
        let src_off_pitch = self.regs0[reg0::SRC_OFF_PITCH];
        let src_base = ((src_off_pitch & 0x000F_FFFF) as usize) * 8;
        let src_cntl = self.regs0[reg0::SRC_CNTL];
        let byte_pix_order = ((self.regs0[reg0::DP_PIX_WIDTH] >> 24) & 1) != 0;

        let (byte_addr, bit_in_byte) = if (src_cntl & 0x04) != 0 {
            // Strictly linear monochrome source
            let bit_idx = if (src_cntl & 0x08) != 0 {
                let row_bytes = (width as usize).div_ceil(8);
                row as usize * row_bytes * 8 + col as usize
            } else {
                row as usize * width as usize + col as usize
            };
            (src_base + (bit_idx >> 3), (bit_idx & 7) as u32)
        } else {
            let src_pitch = (((src_off_pitch >> 22) & 0x03FF) as i32) * 8;
            if src_pitch <= 0 {
                return false;
            }
            let (sx, sy) = self.compute_blit_source_xy(col, row);
            if sx < 0 || sy < 0 {
                return false;
            }
            let bit_idx = sy as usize * src_pitch as usize + sx as usize;
            (src_base + (bit_idx >> 3), (bit_idx & 7) as u32)
        };
        let byte = self.vram.get(byte_addr).copied().unwrap_or(0);
        let bit_pos = if byte_pix_order {
            bit_in_byte
        } else {
            7 - bit_in_byte
        };
        ((byte >> bit_pos) & 1) != 0
    }

    /// Computes source `(sx, sy)` across Unbounded Y, General Pattern, and General Pattern with
    /// Rotation trajectories (`RAGE PRO Programmer's Guide §6.2.3.4–6.2.3.6`).
    fn compute_blit_source_xy(&self, col: i32, row: i32) -> (i32, i32) {
        let dst_cntl = self.regs0[reg0::DST_CNTL];
        let x_dir: i32 = if (dst_cntl & 0x01) != 0 { 1 } else { -1 };
        let y_dir: i32 = if (dst_cntl & 0x02) != 0 { 1 } else { -1 };
        let src_x0 = sign_extend_14(self.regs0[reg0::SRC_Y_X] >> 16);
        let src_y0 = sign_extend_15(self.regs0[reg0::SRC_Y_X]);
        let src_cntl = self.regs0[reg0::SRC_CNTL];
        let patt_en = (src_cntl & 0x01) != 0;
        let patt_rot_en = (src_cntl & 0x02) != 0;

        if !patt_en && !patt_rot_en {
            return (src_x0 + col * x_dir, src_y0 + row * y_dir);
        }

        let w1 = ((self.regs0[reg0::SRC_WIDTH1] & 0x3FFF) as i32).max(1);
        let h1 = ((self.regs0[reg0::SRC_HEIGHT1] & 0x7FFF) as i32).max(1);
        if !patt_rot_en {
            return (src_x0 + (col % w1) * x_dir, src_y0 + (row % h1) * y_dir);
        }

        let src_x_start = sign_extend_14(self.regs0[reg0::SRC_Y_X_START] >> 16);
        let src_y_start = sign_extend_15(self.regs0[reg0::SRC_Y_X_START]);
        let w2 = ((self.regs0[reg0::SRC_WIDTH2] & 0x3FFF) as i32).max(1);
        let h2 = ((self.regs0[reg0::SRC_HEIGHT2] & 0x7FFF) as i32).max(1);

        let sx = if col < w1 {
            src_x0 + col * x_dir
        } else {
            src_x_start + ((col - w1) % w2) * x_dir
        };
        let sy = if row < h1 {
            src_y0 + row * y_dir
        } else {
            src_y_start + ((row - h1) % h2) * y_dir
        };
        (sx, sy)
    }

    fn execute_2d_rect(&mut self, dst_x0: i32, dst_y0: i32, width: i32, height: i32) {
        let Some(dst_bpp) = self.dst_bpp_bytes() else {
            return;
        };
        let dst_base = ((self.regs0[reg0::DST_OFF_PITCH] & 0x000F_FFFF) as usize) * 8;
        let dst_pitch = (((self.regs0[reg0::DST_OFF_PITCH] >> 22) & 0x03FF) as i32) * 8;
        let dst_cntl = self.regs0[reg0::DST_CNTL];
        let x_dir: i32 = if (dst_cntl & 0x01) != 0 { 1 } else { -1 };
        let y_dir: i32 = if (dst_cntl & 0x02) != 0 { 1 } else { -1 };
        let mono_src = (self.regs0[reg0::DP_SRC] >> 16) & 0x03;

        for row in 0..height {
            let dy = dst_y0 + row * y_dir;
            for col in 0..width {
                let dx = dst_x0 + col * x_dir;
                let mono_bit = match mono_src {
                    0 => true,
                    1 => self.sample_mono_pattern_bit(dx, dy),
                    3 => self.sample_blit_mono_bit(col, row, width),
                    _ => true,
                };
                self.write_2d_pixel(
                    dx, dy, col, row, width, dst_bpp, dst_base, dst_pitch, mono_bit, None,
                );
            }
        }
        self.apply_tile_side_effects(dst_x0, dst_y0, width, height);
        self.dirty = true;
        if self
            .trace
            .is_enabled(TraceSubsystem::VIDEO, TraceLevel::Debug)
        {
            let frgd_src = (self.regs0[reg0::DP_SRC] >> 8) & 0x07;
            let frgd_mix = ((self.regs0[reg0::DP_MIX] >> 16) & 0x1F) as u8;
            let op = if frgd_src == 3 { "BitBLT" } else { "Fill" };
            self.trace.record(
                self.now,
                None,
                TraceSubsystem::VIDEO,
                TraceLevel::Debug,
                TraceKind::Text(format!(
                    "ATI 2D {op} ({dst_x0},{dst_y0}) {width}x{height} bpp={} rop={frgd_mix:#04X}",
                    dst_bpp * 8
                )),
            );
        }
    }

    fn feed_host_data(&mut self, word: u32) {
        let Some(mut st) = self.host_blit else {
            return;
        };
        let Some(dst_bpp) = self.dst_bpp_bytes() else {
            self.host_blit = None;
            return;
        };
        let dst_base = ((self.regs0[reg0::DST_OFF_PITCH] & 0x000F_FFFF) as usize) * 8;
        let dst_pitch = (((self.regs0[reg0::DST_OFF_PITCH] >> 22) & 0x03FF) as i32) * 8;
        if dst_pitch <= 0 {
            self.host_blit = None;
            return;
        }

        let dst_cntl = self.regs0[reg0::DST_CNTL];
        let x_dir: i32 = if (dst_cntl & 0x01) != 0 { 1 } else { -1 };
        let y_dir: i32 = if (dst_cntl & 0x02) != 0 { 1 } else { -1 };
        let mono_src = (self.regs0[reg0::DP_SRC] >> 16) & 0x03;
        let host_cntl = self.regs0[reg0::HOST_CNTL];
        let byte_align = (host_cntl & 0x01) != 0;
        let big_endian = (host_cntl & 0x02) != 0;
        let byte_pix_order = ((self.regs0[reg0::DP_PIX_WIDTH] >> 24) & 1) != 0;

        if mono_src == 2 {
            // Monochrome 1bpp host expansion (`RAGE PRO Programmer's Guide p.6-7`).
            let msb_first = (x_dir == 1) ^ byte_pix_order;
            'dword_mono: for byte_step in 0..4u32 {
                let shift = if x_dir == 1 {
                    byte_step * 8
                } else {
                    (3 - byte_step) * 8
                };
                let byte = (word >> shift) & 0xFF;
                for bit_step in 0..8u32 {
                    let bit_pos = if msb_first { 7 - bit_step } else { bit_step };
                    let mono_bit = ((byte >> bit_pos) & 1) != 0;
                    let dx = st.dst_x0 + st.col * x_dir;
                    let dy = st.dst_y0 + st.row * y_dir;
                    self.write_2d_pixel(
                        dx, dy, st.col, st.row, st.width, dst_bpp, dst_base, dst_pitch, mono_bit,
                        None,
                    );
                    st.col += 1;
                    if st.col >= st.width {
                        st.col = 0;
                        st.row += 1;
                        if st.row >= st.height {
                            break 'dword_mono;
                        }
                        if byte_align {
                            break;
                        }
                    }
                }
            }
        } else {
            // Color host blit (`RAGE PRO Programmer's Guide p.6-8`).
            let host_bpp = self.host_bpp_bytes(dst_bpp);
            let pixels_per_dword: u32 = match host_bpp {
                1 => 4,
                2 => 2,
                _ => 1,
            };
            for px_step in 0..pixels_per_dword {
                let raw_px = match host_bpp {
                    1 => {
                        let shift = if x_dir == 1 {
                            px_step * 8
                        } else {
                            (3 - px_step) * 8
                        };
                        (word >> shift) & 0xFF
                    }
                    2 => {
                        let shift = if x_dir == 1 {
                            px_step * 16
                        } else {
                            (1 - px_step) * 16
                        };
                        let half = ((word >> shift) & 0xFFFF) as u16;
                        u32::from(if big_endian { half.swap_bytes() } else { half })
                    }
                    _ => {
                        if big_endian {
                            word.swap_bytes()
                        } else {
                            word
                        }
                    }
                };
                let dx = st.dst_x0 + st.col * x_dir;
                let dy = st.dst_y0 + st.row * y_dir;
                let mono_bit = match mono_src {
                    0 => true,
                    1 => self.sample_mono_pattern_bit(dx, dy),
                    3 => self.sample_blit_mono_bit(st.col, st.row, st.width),
                    _ => true,
                };
                self.write_2d_pixel(
                    dx,
                    dy,
                    st.col,
                    st.row,
                    st.width,
                    dst_bpp,
                    dst_base,
                    dst_pitch,
                    mono_bit,
                    Some(raw_px),
                );
                st.col += 1;
                if st.col >= st.width {
                    st.col = 0;
                    st.row += 1;
                    if st.row >= st.height {
                        break;
                    }
                }
            }
        }

        self.dirty = true;
        if st.row >= st.height {
            self.host_blit = None;
            self.apply_tile_side_effects(st.dst_x0, st.dst_y0, st.width, st.height);
        } else {
            self.host_blit = Some(st);
        }
    }

    fn trace_mode_change(&mut self) {
        let current_mode = self.active_resolution().map(|(w, h)| {
            let bpp = match (self.regs0[reg0::CRTC_GEN_CNTL] >> 8) & 0x07 {
                1 => 4,
                2 => 8,
                3 => 15,
                4 => 16,
                5 => 24,
                6 => 32,
                _ => 0,
            };
            (w, h, bpp)
        });
        if current_mode == self.last_traced_mode {
            return;
        }
        self.last_traced_mode = current_mode;
        if !self
            .trace
            .is_enabled(TraceSubsystem::VIDEO, TraceLevel::Info)
        {
            return;
        }
        let msg = match current_mode {
            Some((w, h, bpp)) => format!("ATI Rage Pro CRTC active: {w}x{h} @ {bpp} bpp"),
            None => "ATI Rage Pro CRTC disabled".to_string(),
        };
        self.trace.record(
            self.now,
            None,
            TraceSubsystem::VIDEO,
            TraceLevel::Info,
            TraceKind::Text(msg),
        );
    }

    /// Rasterizes the active VRAM framebuffer, CLUT palette, and hardware cursor into `self.frame`.
    pub fn rasterize_frame(&mut self) -> Option<&FrameBuffer> {
        let (width, height) = self.active_resolution()?;
        self.frame.resize(width, height);

        let gen_cntl = self.regs0[reg0::CRTC_GEN_CNTL];
        let dpms_blank = (gen_cntl & CRTC_HSYNC_DIS) != 0 && (gen_cntl & CRTC_VSYNC_DIS) != 0;
        if (gen_cntl & CRTC_DISPLAY_DIS) != 0 || dpms_blank {
            // Blanked or DPMS-suspended display: opaque black.
            for px in self.frame.pixels.as_chunks_mut::<4>().0 {
                px[0] = 0;
                px[1] = 0;
                px[2] = 0;
                px[3] = 0xFF;
            }
            return Some(&self.frame);
        }

        let pix_width = (gen_cntl >> 8) & 0x07;
        let dbl_scan = (gen_cntl & CRTC_DBL_SCAN_EN) != 0;
        let off_pitch = self.regs0[reg0::CRTC_OFF_PITCH];
        let base_bytes = ((off_pitch & 0x000F_FFFF) as usize) * 8;
        let pitch_pixels = (((off_pitch >> 22) & 0x03FF) as usize) * 8;
        let stride_pixels = if pitch_pixels == 0 {
            width as usize
        } else {
            pitch_pixels
        };
        let dac_direct = (self.regs0[reg0::DAC_CNTL] & DAC_DIRECT) != 0;
        let dac_mask = self.dac_mask;
        let byte_pix_order_lsn = (gen_cntl & (1 << 11)) != 0;

        for y in 0..height as usize {
            let row_out =
                &mut self.frame.pixels[y * (width as usize) * 4..(y + 1) * (width as usize) * 4];
            let src_y = if dbl_scan { y >> 1 } else { y };
            let row_px_base = src_y * stride_pixels;
            for x in 0..width as usize {
                let dst = &mut row_out[x * 4..x * 4 + 4];
                let (r, g, b) = match pix_width {
                    1 => {
                        // 4 bpp indexed
                        let px_idx = row_px_base + x;
                        let byte = self
                            .vram
                            .get(base_bytes + (px_idx >> 1))
                            .copied()
                            .unwrap_or(0);
                        let nibble = if byte_pix_order_lsn {
                            if (px_idx & 1) == 0 {
                                byte & 0x0F
                            } else {
                                byte >> 4
                            }
                        } else if (px_idx & 1) == 0 {
                            byte >> 4
                        } else {
                            byte & 0x0F
                        };
                        let rgb = self.palette[(nibble & dac_mask) as usize];
                        (rgb[0], rgb[1], rgb[2])
                    }
                    2 => {
                        // 8 bpp CLUT or RGB332 direct
                        let val = self
                            .vram
                            .get(base_bytes + row_px_base + x)
                            .copied()
                            .unwrap_or(0);
                        if dac_direct {
                            let r = expand_3bit((val >> 5) & 0x07);
                            let g = expand_3bit((val >> 2) & 0x07);
                            let b = expand_2bit(val & 0x03);
                            (r, g, b)
                        } else {
                            let rgb = self.palette[(val & dac_mask) as usize];
                            (rgb[0], rgb[1], rgb[2])
                        }
                    }
                    3 => {
                        // 15 bpp (xRGB1555, LE in VRAM) + optional 24-bit DAC gamma LUT
                        let addr = base_bytes + (row_px_base + x) * 2;
                        let raw = read_vram_u16(&self.vram, addr);
                        let r = expand_5bit(((raw >> 10) & 0x1F) as u8);
                        let g = expand_5bit(((raw >> 5) & 0x1F) as u8);
                        let b = expand_5bit((raw & 0x1F) as u8);
                        if dac_direct {
                            (r, g, b)
                        } else {
                            (
                                self.palette[usize::from(r)][0],
                                self.palette[usize::from(g)][1],
                                self.palette[usize::from(b)][2],
                            )
                        }
                    }
                    4 => {
                        // 16 bpp (RGB565, LE in VRAM) + optional 24-bit DAC gamma LUT
                        let addr = base_bytes + (row_px_base + x) * 2;
                        let raw = read_vram_u16(&self.vram, addr);
                        let r = expand_5bit(((raw >> 11) & 0x1F) as u8);
                        let g = expand_6bit(((raw >> 5) & 0x3F) as u8);
                        let b = expand_5bit((raw & 0x1F) as u8);
                        if dac_direct {
                            (r, g, b)
                        } else {
                            (
                                self.palette[usize::from(r)][0],
                                self.palette[usize::from(g)][1],
                                self.palette[usize::from(b)][2],
                            )
                        }
                    }
                    5 => {
                        // 24 bpp (BGR888 in VRAM) + optional 24-bit DAC gamma LUT
                        let addr = base_bytes + (row_px_base + x) * 3;
                        let b = self.vram.get(addr).copied().unwrap_or(0);
                        let g = self.vram.get(addr + 1).copied().unwrap_or(0);
                        let r = self.vram.get(addr + 2).copied().unwrap_or(0);
                        if dac_direct {
                            (r, g, b)
                        } else {
                            (
                                self.palette[usize::from(r)][0],
                                self.palette[usize::from(g)][1],
                                self.palette[usize::from(b)][2],
                            )
                        }
                    }
                    6 => {
                        // 32 bpp (BGRx8888 / xRGB8888 LE in VRAM) + optional 24-bit DAC gamma LUT
                        let addr = base_bytes + (row_px_base + x) * 4;
                        let b = self.vram.get(addr).copied().unwrap_or(0);
                        let g = self.vram.get(addr + 1).copied().unwrap_or(0);
                        let r = self.vram.get(addr + 2).copied().unwrap_or(0);
                        if dac_direct {
                            (r, g, b)
                        } else {
                            (
                                self.palette[usize::from(r)][0],
                                self.palette[usize::from(g)][1],
                                self.palette[usize::from(b)][2],
                            )
                        }
                    }
                    _ => (0, 0, 0),
                };
                dst[0] = r;
                dst[1] = g;
                dst[2] = b;
                dst[3] = 0xFF;
            }
        }

        if (self.regs0[reg0::GEN_TEST_CNTL] & GEN_CUR_ENABLE) != 0 {
            self.overlay_hardware_cursor(width as usize, height as usize);
        }

        Some(&self.frame)
    }

    fn overlay_hardware_cursor(&mut self, width: usize, height: usize) {
        let pos = self.regs0[reg0::CUR_HORZ_VERT_POSN];
        let cur_x = (pos & 0x07FF) as usize;
        let cur_y = ((pos >> 16) & 0x07FF) as usize;

        let off = self.regs0[reg0::CUR_HORZ_VERT_OFF];
        let horz_off = (off & 0x3F) as usize;
        let vert_off = ((off >> 16) & 0x3F) as usize;
        let vis_w = 64 - horz_off;
        let vis_h = 64 - vert_off;

        let cur_base = ((self.regs0[reg0::CUR_OFFSET] & 0x000F_FFFF) as usize) * 8;
        let clr0 = decode_cursor_color(self.regs0[reg0::CUR_CLR0]);
        let clr1 = decode_cursor_color(self.regs0[reg0::CUR_CLR1]);

        for row in 0..vis_h {
            let sy = cur_y + row;
            if sy >= height {
                break;
            }
            // Cursor bitmap pitch is fixed at 64 pixels = 16 bytes per row (`Programmer's Guide p.107`).
            let row_addr = cur_base + row * 16;
            for col in 0..vis_w {
                let sx = cur_x + col;
                if sx >= width {
                    break;
                }
                let src_px = horz_off + col;
                let byte = self
                    .vram
                    .get(row_addr + (src_px >> 2))
                    .copied()
                    .unwrap_or(0xAA);
                let code = (byte >> ((src_px & 3) * 2)) & 0x03;
                let dst = &mut self.frame.pixels[(sy * width + sx) * 4..(sy * width + sx) * 4 + 4];
                match code {
                    0 => {
                        dst[0] = clr0[0];
                        dst[1] = clr0[1];
                        dst[2] = clr0[2];
                    }
                    1 => {
                        dst[0] = clr1[0];
                        dst[1] = clr1[1];
                        dst[2] = clr1[2];
                    }
                    2 => {} // Transparent
                    _ => {
                        // Complement
                        dst[0] = !dst[0];
                        dst[1] = !dst[1];
                        dst[2] = !dst[2];
                    }
                }
            }
        }
    }
}

impl PciDevice for AtiRagePro {
    fn config(&self) -> &PciConfigSpace {
        &self.config
    }

    fn config_mut(&mut self) -> &mut PciConfigSpace {
        &mut self.config
    }

    fn read_bar(&mut self, bar_index: u8, offset: u64, size: AccessSize) -> BusResult<u64> {
        match bar_index {
            0 => {
                if offset >= u64::from(BAR0_APERTURE_SIZE) {
                    return Err(BusFault::Unmapped);
                }
                let in_upper = offset >= LOWER_APERTURE_LIMIT;
                let half_off = if in_upper {
                    offset - LOWER_APERTURE_LIMIT
                } else {
                    offset
                };
                if half_off >= APERTURE_MMIO_OFFSET {
                    let mmio_rel = half_off - APERTURE_MMIO_OFFSET;
                    if mmio_rel < BLOCK1_SIZE {
                        self.read_mmio_block(true, mmio_rel, size)
                    } else {
                        self.read_mmio_block(false, mmio_rel - BLOCK1_SIZE, size)
                    }
                } else {
                    Ok(self.read_vram(half_off as usize, size, in_upper))
                }
            }
            1 => {
                if offset >= u64::from(BAR1_IO_SIZE) {
                    return Err(BusFault::Unmapped);
                }
                self.read_mmio_block(false, offset, size)
            }
            2 => {
                if offset >= u64::from(BAR2_MMIO_SIZE) {
                    return Err(BusFault::Unmapped);
                }
                let rel = offset & 0x07FF;
                if rel < BLOCK1_SIZE {
                    self.read_mmio_block(true, rel, size)
                } else {
                    self.read_mmio_block(false, rel - BLOCK1_SIZE, size)
                }
            }
            _ => Err(BusFault::Unmapped),
        }
    }

    fn write_bar(
        &mut self,
        bar_index: u8,
        offset: u64,
        size: AccessSize,
        value: u64,
    ) -> BusResult<()> {
        match bar_index {
            0 => {
                if offset >= u64::from(BAR0_APERTURE_SIZE) {
                    return Err(BusFault::Unmapped);
                }
                let in_upper = offset >= LOWER_APERTURE_LIMIT;
                let half_off = if in_upper {
                    offset - LOWER_APERTURE_LIMIT
                } else {
                    offset
                };
                if half_off >= APERTURE_MMIO_OFFSET {
                    let mmio_rel = half_off - APERTURE_MMIO_OFFSET;
                    if mmio_rel < BLOCK1_SIZE {
                        self.write_mmio_block(true, mmio_rel, size, value)
                    } else {
                        self.write_mmio_block(false, mmio_rel - BLOCK1_SIZE, size, value)
                    }
                } else {
                    self.write_vram(half_off as usize, size, value, in_upper);
                    Ok(())
                }
            }
            1 => {
                if offset >= u64::from(BAR1_IO_SIZE) {
                    return Err(BusFault::Unmapped);
                }
                self.write_mmio_block(false, offset, size, value)
            }
            2 => {
                if offset >= u64::from(BAR2_MMIO_SIZE) {
                    return Err(BusFault::Unmapped);
                }
                let rel = offset & 0x07FF;
                if rel < BLOCK1_SIZE {
                    self.write_mmio_block(true, rel, size, value)
                } else {
                    self.write_mmio_block(false, rel - BLOCK1_SIZE, size, value)
                }
            }
            _ => Err(BusFault::Unmapped),
        }
    }

    fn reset(&mut self, hard: bool) {
        self.config.reset();
        if hard {
            self.now = VirtTime::ZERO;
            self.vram.fill(0);
        }
        self.reset_registers();
    }

    fn set_now(&mut self, now: VirtTime) {
        self.now = now;
    }

    fn tick(&mut self, now: VirtTime) {
        self.now = now;

        if let Some(vline_dl) = self.next_vline
            && now >= vline_dl
        {
            self.next_vline = None;
            self.regs0[reg0::CRTC_INT_CNTL] |= CRTC_VLINE_INT;
            self.update_irq_line();
        }

        let Some(deadline) = self.next_vblank else {
            return;
        };
        if now < deadline {
            return;
        }

        let period = self.frame_period_ns();
        self.frame_start = now;
        if self.vblank_timer_needed() {
            self.next_vblank = Some(now.saturating_add(period));
            self.next_vline = self.compute_vline_deadline();
        } else {
            self.next_vblank = None;
            self.next_vline = None;
        }

        // Advance DDC1 serial output on active vertical sync pulses.
        if (self.regs0[reg0::CRTC_GEN_CNTL] & CRTC_VSYNC_DIS) == 0 {
            self.monitor.on_vsync();
        }

        // Latch VBlank interrupt status and assert PCI IRQ if enabled.
        self.regs0[reg0::CRTC_INT_CNTL] |= CRTC_VBLANK_INT;
        self.update_irq_line();
        if self
            .trace
            .is_enabled(TraceSubsystem::VIDEO, TraceLevel::Trace)
        {
            self.trace.record(
                now,
                None,
                TraceSubsystem::VIDEO,
                TraceLevel::Trace,
                TraceKind::Text(format!("ATI VBlank (period={}us)", period / 1_000)),
            );
        }

        // Only rasterize & present when a host viewer is attached and display state changed.
        if self.display.is_connected() && self.dirty {
            let sink = Arc::clone(&self.display);
            if let Some(frame) = self.rasterize_frame() {
                sink.present(frame);
            }
            self.dirty = false;
        }
    }

    fn next_deadline(&self, _now: VirtTime) -> Option<VirtTime> {
        match (self.next_vblank, self.next_vline) {
            (Some(a), Some(b)) => Some(a.min(b)),
            (a, b) => a.or(b),
        }
    }
}

impl Snapshotable for AtiRagePro {
    fn snapshot_id(&self) -> &'static str {
        "video.ati_rage_pro"
    }

    fn save_state(&self, writer: &mut dyn SnapshotWriter) -> SnapshotResult<()> {
        writer.write_u32(self.config.snapshot_version())?;
        self.config.save_state(writer)?;
        writer.write_u32(self.vram_size as u32)?;
        writer.write_bytes(&self.vram)?;
        for &r in &self.regs0 {
            writer.write_u32(r)?;
        }
        for &r in &self.regs1 {
            writer.write_u32(r)?;
        }
        writer.write_bytes(&self.pll_regs)?;
        let mut flat_pal = [0u8; 256 * 3];
        for (i, rgb) in self.palette.iter().enumerate() {
            flat_pal[i * 3..i * 3 + 3].copy_from_slice(rgb);
        }
        writer.write_bytes(&flat_pal)?;
        writer.write_u8(self.dac_w_index)?;
        writer.write_u8(self.dac_w_comp)?;
        writer.write_u8(self.dac_r_index)?;
        writer.write_u8(self.dac_r_comp)?;
        writer.write_u8(self.dac_mask)?;
        writer.write_bool(self.irq_asserted)?;
        writer.write_u64(self.now.as_nanos())?;
        writer.write_u64(self.frame_start.as_nanos())?;
        match self.next_vblank {
            Some(t) => {
                writer.write_bool(true)?;
                writer.write_u64(t.as_nanos())?;
            }
            None => writer.write_bool(false)?,
        }
        match self.next_vline {
            Some(t) => {
                writer.write_bool(true)?;
                writer.write_u64(t.as_nanos())?;
            }
            None => writer.write_bool(false)?,
        }
        writer.write_u32(self.monitor.snapshot_version())?;
        self.monitor.save_state(writer)?;
        Ok(())
    }

    fn load_state(&mut self, version: u32, reader: &mut dyn SnapshotReader) -> SnapshotResult<()> {
        if version != self.snapshot_version() {
            return Err(SnapshotError::VersionMismatch {
                id: self.snapshot_id(),
                expected: self.snapshot_version(),
                found: version,
            });
        }
        let cfg_ver = reader.read_u32()?;
        self.config.load_state(cfg_ver, reader)?;
        let vram_mib = reader.read_u32()? as usize;
        if vram_mib != self.vram_size as usize {
            return Err(SnapshotError::CorruptData(
                "ati_rage_pro vram size mismatch",
            ));
        }
        let vram = reader.read_bytes()?;
        if vram.len() != self.vram.len() {
            return Err(SnapshotError::CorruptData(
                "ati_rage_pro vram length mismatch",
            ));
        }
        self.vram.copy_from_slice(&vram);
        for slot in &mut self.regs0 {
            *slot = reader.read_u32()?;
        }
        for slot in &mut self.regs1 {
            *slot = reader.read_u32()?;
        }
        let pll = reader.read_bytes()?;
        if pll.len() != self.pll_regs.len() {
            return Err(SnapshotError::CorruptData(
                "ati_rage_pro pll length mismatch",
            ));
        }
        self.pll_regs.copy_from_slice(&pll);
        let flat_pal = reader.read_bytes()?;
        if flat_pal.len() != 256 * 3 {
            return Err(SnapshotError::CorruptData(
                "ati_rage_pro palette length mismatch",
            ));
        }
        for (i, rgb) in self.palette.iter_mut().enumerate() {
            rgb.copy_from_slice(&flat_pal[i * 3..i * 3 + 3]);
        }
        self.dac_w_index = reader.read_u8()?;
        self.dac_w_comp = reader.read_u8()?.min(2);
        self.dac_r_index = reader.read_u8()?;
        self.dac_r_comp = reader.read_u8()?.min(2);
        self.dac_mask = reader.read_u8()?;
        let irq_was = reader.read_bool()?;
        self.now = VirtTime::from_nanos(reader.read_u64()?);
        self.frame_start = VirtTime::from_nanos(reader.read_u64()?);
        self.next_vblank = if reader.read_bool()? {
            Some(VirtTime::from_nanos(reader.read_u64()?))
        } else {
            None
        };
        self.next_vline = if reader.read_bool()? {
            Some(VirtTime::from_nanos(reader.read_u64()?))
        } else {
            None
        };
        let mon_ver = reader.read_u32()?;
        self.monitor.load_state(mon_ver, reader)?;
        self.host_blit = None;
        self.irq_asserted = !irq_was;
        self.update_irq_line();
        self.dirty = true;
        Ok(())
    }
}

#[inline]
fn expand_2bit(v: u8) -> u8 {
    (v << 6) | (v << 4) | (v << 2) | v
}

#[inline]
fn expand_3bit(v: u8) -> u8 {
    (v << 5) | (v << 2) | (v >> 1)
}

#[inline]
fn expand_5bit(v: u8) -> u8 {
    (v << 3) | (v >> 2)
}

#[inline]
fn expand_6bit(v: u8) -> u8 {
    (v << 2) | (v >> 4)
}

#[inline]
fn decode_cursor_color(reg: u32) -> [u8; 3] {
    [
        ((reg >> 24) & 0xFF) as u8,
        ((reg >> 16) & 0xFF) as u8,
        ((reg >> 8) & 0xFF) as u8,
    ]
}

#[inline]
fn read_vram_u16(vram: &[u8], addr: usize) -> u16 {
    let b0 = vram.get(addr).copied().unwrap_or(0);
    let b1 = vram.get(addr + 1).copied().unwrap_or(0);
    u16::from_le_bytes([b0, b1])
}

#[inline]
fn read_vram_pixel(vram: &[u8], addr: usize, bpp: usize) -> u32 {
    match bpp {
        1 => u32::from(vram[addr]),
        2 => u32::from(u16::from_le_bytes([vram[addr], vram[addr + 1]])),
        3 => {
            u32::from(vram[addr])
                | (u32::from(vram[addr + 1]) << 8)
                | (u32::from(vram[addr + 2]) << 16)
        }
        4 => u32::from_le_bytes([vram[addr], vram[addr + 1], vram[addr + 2], vram[addr + 3]]),
        _ => 0,
    }
}

#[inline]
fn write_vram_pixel(vram: &mut [u8], addr: usize, bpp: usize, pixel: u32) {
    let bytes = pixel.to_le_bytes();
    vram[addr..addr + bpp].copy_from_slice(&bytes[..bpp]);
}

#[inline]
fn sign_extend_14(v: u32) -> i32 {
    let raw = (v & 0x3FFF) as i32;
    if (raw & 0x2000) != 0 {
        raw | !0x3FFF
    } else {
        raw
    }
}

#[inline]
fn sign_extend_15(v: u32) -> i32 {
    let raw = (v & 0x7FFF) as i32;
    if (raw & 0x4000) != 0 {
        raw | !0x7FFF
    } else {
        raw
    }
}

#[inline]
fn sign_extend_18(v: u32) -> i32 {
    let raw = (v & 0x0003_FFFF) as i32;
    if (raw & 0x0002_0000) != 0 {
        raw | !0x0003_FFFF
    } else {
        raw
    }
}

#[inline]
fn apply_mach64_rop(mix: u8, src: u32, dst: u32) -> u32 {
    // `RRG-G03300 Table 5-10` (p.5-51)
    match mix {
        0x00 => !dst,
        0x01 => 0,
        0x02 => 0xFFFF_FFFF,
        0x03 => dst,
        0x04 => !src,
        0x05 => dst ^ src,
        0x06 => (!dst) ^ src,
        0x07 => src,
        0x08 => (!dst) | (!src),
        0x09 => dst | (!src),
        0x0A => (!dst) | src,
        0x0B => dst | src,
        0x0C => dst & src,
        0x0D => (!dst) & src,
        0x0E => dst & (!src),
        0x0F => (!dst) & (!src),
        _ => src,
    }
}

#[cfg(test)]
mod tests {
    use std::sync::Mutex;

    use super::*;
    use crate::irq::heathrow::{HeathrowIrq, line};

    #[derive(Default)]
    struct CaptureDisplay {
        frames: Mutex<Vec<FrameBuffer>>,
    }

    impl DisplaySink for CaptureDisplay {
        fn is_connected(&self) -> bool {
            true
        }

        fn present(&self, frame: &FrameBuffer) {
            self.frames.lock().unwrap().push(frame.clone());
        }
    }

    fn mmio0(idx: usize) -> u64 {
        APERTURE_MMIO_OFFSET + BLOCK1_SIZE + (idx as u64) * 4
    }

    #[test]
    fn pci_config_mem_size_and_scratch_probe_match_rage_pro_spec() {
        for (size, expected_code) in [
            (RageProVramSize::Mib2, 3u32),
            (RageProVramSize::Mib4, 7u32),
            (RageProVramSize::Mib6, 9u32),
        ] {
            let mut gpu = AtiRagePro::new(AtiRageProConfig {
                vram_size: size,
                ..AtiRageProConfig::default()
            });
            assert_eq!(gpu.config().read(0x00, AccessSize::U32), 0x4750_1002);
            assert_eq!(
                gpu.read_bar(0, mmio0(reg0::CONFIG_CHIP_ID), AccessSize::U32)
                    .unwrap(),
                0x5C00_4750
            );
            assert_eq!(
                gpu.read_bar(0, mmio0(reg0::MEM_CNTL), AccessSize::U32)
                    .unwrap()
                    & 0x0F,
                u64::from(expected_code)
            );

            // Standard Mach64 SCRATCH_REG1 probe via BAR2 auxiliary MMIO (`Programmer's Guide §3.3.3`).
            let scratch1_bar2 = BLOCK1_SIZE + (reg0::SCRATCH_REG1 as u64) * 4;
            gpu.write_bar(2, scratch1_bar2, AccessSize::U32, 0x5555_5555)
                .unwrap();
            assert_eq!(
                gpu.read_bar(1, (reg0::SCRATCH_REG1 as u64) * 4, AccessSize::U32)
                    .unwrap(),
                0x5555_5555
            );
            gpu.write_bar(2, scratch1_bar2, AccessSize::U32, 0xAAAA_AAAA)
                .unwrap();
            assert_eq!(
                gpu.read_bar(0, mmio0(reg0::SCRATCH_REG1), AccessSize::U32)
                    .unwrap(),
                0xAAAA_AAAA
            );
        }
    }

    #[test]
    fn dual_endian_aperture_clut_cursor_dynamic_vblank_and_2d_fill_work() {
        let irq = Arc::new(HeathrowIrq::new());
        let display = Arc::new(CaptureDisplay::default());
        let mut gpu = AtiRagePro::new(AtiRageProConfig {
            vram_size: RageProVramSize::Mib6,
            irq_sink: Some(irq.clone()),
            irq_id: line::ATI_VIDEO,
            display: display.clone(),
            xtal_hz: 14_318_180,
            ..AtiRageProConfig::default()
        });

        // Unconfigured CRTC schedules no VBlank timer (zero idle overhead).
        assert_eq!(gpu.next_deadline(VirtTime::ZERO), None);

        // Configure 640x480 @ ~60 Hz (`H_TOTAL=800 -> 99`, `H_DISP=640 -> 79`, `V_TOTAL=525 -> 524`, `V_DISP=480 -> 479`).
        gpu.write_bar(
            0,
            mmio0(reg0::CRTC_H_TOTAL_DISP),
            AccessSize::U32,
            (79 << 16) | 99,
        )
        .unwrap();
        gpu.write_bar(
            0,
            mmio0(reg0::CRTC_V_TOTAL_DISP),
            AccessSize::U32,
            (479 << 16) | 524,
        )
        .unwrap();
        // Program PLL for ~25.175 MHz pixel clock: 14.31818 * 2 * 44 / (5 * 10?) -> 14.31818 * 2 * 56 / (16 * 4) = 25.0568 MHz.
        for &(addr, val) in &[
            (pll::REF_DIV, 16u8),
            (pll::VCLK_CNTL, 0x03u8),     // VCLK_SRC_SEL = PLLVCLK
            (pll::VCLK_POST_DIV, 0x02u8), // VCLK0 post_div = 4
            (pll::VCLK0_FB_DIV, 56u8),    // ~25.06 MHz -> ~59.66 Hz (~16.76 ms)
            (pll::EXT_CNTL, 0x00u8),
        ] {
            let cmd = (u32::from(val) << 16) | ((addr as u32) << 10) | (1 << 9);
            gpu.write_bar(0, mmio0(reg0::CLOCK_CNTL), AccessSize::U32, u64::from(cmd))
                .unwrap();
        }
        let period = gpu.frame_period_ns();
        assert!(
            (16_500_000..=17_000_000).contains(&period),
            "period={period}"
        );

        // Configure 8bpp CLUT mode, pitch = 640 (`80 * 8`), enable CRTC + VBlank IRQ.
        gpu.write_bar(0, mmio0(reg0::CRTC_OFF_PITCH), AccessSize::U32, 80 << 22)
            .unwrap();
        gpu.write_bar(
            0,
            mmio0(reg0::CRTC_INT_CNTL),
            AccessSize::U32,
            u64::from(CRTC_VBLANK_INT_EN),
        )
        .unwrap();
        gpu.write_bar(
            0,
            mmio0(reg0::CRTC_GEN_CNTL),
            AccessSize::U32,
            u64::from(CRTC_ENABLE | CRTC_EXT_DISP_EN | (2 << 8)),
        )
        .unwrap();

        // Program palette entry 7 -> RGB(0x11, 0x88, 0xEE) in 8-bit DAC mode.
        let dac_base = mmio0(reg0::DAC_REGS);
        gpu.write_bar(0, dac_base, AccessSize::U8, 7).unwrap();
        gpu.write_bar(0, dac_base + 1, AccessSize::U8, 0x11)
            .unwrap();
        gpu.write_bar(0, dac_base + 1, AccessSize::U8, 0x88)
            .unwrap();
        gpu.write_bar(0, dac_base + 1, AccessSize::U8, 0xEE)
            .unwrap();

        // Use minimal 2D RECT_FILL to fill a 10x10 rectangle at (2, 3) with palette index 7.
        gpu.write_bar(0, mmio0(reg0::DST_OFF_PITCH), AccessSize::U32, 80 << 22)
            .unwrap();
        gpu.write_bar(0, mmio0(reg0::DP_PIX_WIDTH), AccessSize::U32, 2)
            .unwrap();
        gpu.write_bar(0, mmio0(reg0::DP_SRC), AccessSize::U32, 1 << 8)
            .unwrap();
        gpu.write_bar(0, mmio0(reg0::DP_MIX), AccessSize::U32, 0x07 << 16)
            .unwrap();
        gpu.write_bar(0, mmio0(reg0::DP_FRGD_CLR), AccessSize::U32, 7)
            .unwrap();
        gpu.write_bar(0, mmio0(reg0::DST_Y_X), AccessSize::U32, (2 << 16) | 3)
            .unwrap();
        gpu.write_bar(
            0,
            mmio0(reg0::DST_HEIGHT_WIDTH),
            AccessSize::U32,
            (10 << 16) | 10,
        )
        .unwrap();

        // Enable 64x64 hardware cursor at (4, 5) with pixel (0,0) = Color 0 (0xFF, 0x00, 0x80).
        let cur_qword_off = 0x10000u32; // byte 0x80000 in VRAM
        gpu.write_bar(
            0,
            u64::from(cur_qword_off) * 8,
            AccessSize::U8,
            0b10_10_10_00,
        )
        .unwrap();
        gpu.write_bar(
            0,
            mmio0(reg0::CUR_OFFSET),
            AccessSize::U32,
            u64::from(cur_qword_off),
        )
        .unwrap();
        gpu.write_bar(0, mmio0(reg0::CUR_CLR0), AccessSize::U32, 0xFF00_8000)
            .unwrap();
        gpu.write_bar(
            0,
            mmio0(reg0::CUR_HORZ_VERT_POSN),
            AccessSize::U32,
            (5 << 16) | 4,
        )
        .unwrap();
        gpu.write_bar(0, mmio0(reg0::CUR_HORZ_VERT_OFF), AccessSize::U32, 0)
            .unwrap();
        gpu.write_bar(
            0,
            mmio0(reg0::GEN_TEST_CNTL),
            AccessSize::U32,
            u64::from(GEN_CUR_ENABLE),
        )
        .unwrap();

        // Advance to VBlank deadline -> frame presented and Heathrow IRQ 22 asserted.
        let vbl = gpu.next_deadline(VirtTime::ZERO).expect("vblank scheduled");
        gpu.tick(vbl);
        assert_ne!(
            irq.read_reg(0x2C, AccessSize::U32).unwrap() & (1 << line::ATI_VIDEO.0),
            0
        );
        let frames = display.frames.lock().unwrap();
        assert_eq!(frames.len(), 1);
        let fb = &frames[0];
        assert_eq!((fb.width, fb.height), (640, 480));
        // Inside filled rect (3, 4): palette 7 = (0x11, 0x88, 0xEE, 0xFF).
        let p_rect = (4 * 640 + 3) * 4;
        assert_eq!(&fb.pixels[p_rect..p_rect + 4], &[0x11, 0x88, 0xEE, 0xFF]);
        // Cursor pixel at (4, 5): Color 0 = (0xFF, 0x00, 0x80, 0xFF).
        let p_cur = (5 * 640 + 4) * 4;
        assert_eq!(&fb.pixels[p_cur..p_cur + 4], &[0xFF, 0x00, 0x80, 0xFF]);
        drop(frames);

        // Acknowledge VBlank interrupt via W1C -> IRQ 22 deasserts.
        gpu.write_bar(
            0,
            mmio0(reg0::CRTC_INT_CNTL),
            AccessSize::U32,
            u64::from(CRTC_VBLANK_INT_EN | CRTC_VBLANK_INT),
        )
        .unwrap();
        assert_eq!(
            irq.read_reg(0x2C, AccessSize::U32).unwrap() & (1 << line::ATI_VIDEO.0),
            0
        );

        // Verify BE 32bpp Upper Aperture swap: PPC BE store 0x00112233 arrives via Grackle as
        // PCI LE 0x33221100; UPPER_APER_ENDIAN = 2 reverses bytes to LE [0x33, 0x22, 0x11, 0x00].
        gpu.write_bar(
            0,
            mmio0(reg0::MEM_CNTL),
            AccessSize::U32,
            (2 << 26) | (1 << 28) | 9,
        )
        .unwrap();
        gpu.write_bar(0, LOWER_APERTURE_LIMIT, AccessSize::U32, 0x3322_1100)
            .unwrap();
        assert_eq!(&gpu.vram()[0..4], &[0x33, 0x22, 0x11, 0x00]);
    }

    #[test]
    fn bar2_upper_half_mirrors_block1_and_block0_registers() {
        let mut gpu = AtiRagePro::new(AtiRageProConfig::default());

        // Block 0 CONFIG_CHIP_ID (0xE0) appears at BAR2 + 0x4E0 and mirrored at BAR2 + 0xCE0.
        let low_id = gpu
            .read_bar(
                2,
                BLOCK1_SIZE + (reg0::CONFIG_CHIP_ID as u64) * 4,
                AccessSize::U32,
            )
            .unwrap();
        let high_id = gpu
            .read_bar(
                2,
                0x800 + BLOCK1_SIZE + (reg0::CONFIG_CHIP_ID as u64) * 4,
                AccessSize::U32,
            )
            .unwrap();
        assert_eq!(low_id, 0x5C00_4750);
        assert_eq!(high_id, low_id);

        // Writes to mirrored Block 0 SCRATCH_REG1 (BAR2 + 0xC00 + 0x84*4) reflect in low BAR2.
        let scratch_off = (reg0::SCRATCH_REG1 as u64) * 4;
        gpu.write_bar(
            2,
            0x800 + BLOCK1_SIZE + scratch_off,
            AccessSize::U32,
            0xCAFE_BABE,
        )
        .unwrap();
        assert_eq!(
            gpu.read_bar(2, BLOCK1_SIZE + scratch_off, AccessSize::U32)
                .unwrap(),
            0xCAFE_BABE
        );
    }

    #[test]
    fn gui_stat_reports_fifo_free_depth_from_gui_cntl() {
        let mut gpu = AtiRagePro::new(AtiRageProConfig::default());
        let gui_cntl_off = (reg1::GUI_CNTL as u64) * 4;
        let gui_stat_off = mmio0(reg0::GUI_STAT);

        // Reset default GUI_CNTL[1:0] = 1 -> 128 free FIFO entries in GUI_STAT[23:16].
        assert_eq!(
            (gpu.read_bar(0, gui_stat_off, AccessSize::U32).unwrap() >> 16) & 0xFF,
            128
        );

        // GUI_CNTL = 0 -> 192 entries; GUI_CNTL = 2 -> 64 entries.
        gpu.write_bar(2, gui_cntl_off, AccessSize::U32, 0).unwrap();
        assert_eq!(
            (gpu.read_bar(0, gui_stat_off, AccessSize::U32).unwrap() >> 16) & 0xFF,
            192
        );
        gpu.write_bar(2, 0x800 + gui_cntl_off, AccessSize::U32, 2)
            .unwrap();
        assert_eq!(
            (gpu.read_bar(0, gui_stat_off, AccessSize::U32).unwrap() >> 16) & 0xFF,
            64
        );
    }

    #[test]
    fn mach64_2d_host_data_patterns_span_bresenham_and_color_compare_work() {
        let mut gpu = AtiRagePro::new(AtiRageProConfig::default());
        let pitch: usize = 64; // 8 * 8 pixels

        // Base 8bpp 64-pixel stride destination, full scissor, solid foreground copy.
        gpu.write_bar(0, mmio0(reg0::DST_OFF_PITCH), AccessSize::U32, 8 << 22)
            .unwrap();
        gpu.write_bar(0, mmio0(reg0::DP_PIX_WIDTH), AccessSize::U32, 2)
            .unwrap();
        gpu.write_bar(0, mmio0(reg0::DP_SRC), AccessSize::U32, 1 << 8)
            .unwrap();
        gpu.write_bar(0, mmio0(reg0::DP_MIX), AccessSize::U32, 0x07 << 16)
            .unwrap();
        gpu.write_bar(0, mmio0(reg0::DP_FRGD_CLR), AccessSize::U32, 0x33)
            .unwrap();
        gpu.write_bar(0, mmio0(reg0::DST_CNTL), AccessSize::U32, 0x03)
            .unwrap();

        // 1. DST_HEIGHT is setup-only (does not draw); DST_X_WIDTH initiates the horizontal span.
        gpu.write_bar(0, mmio0(reg0::DST_Y), AccessSize::U32, 1)
            .unwrap();
        gpu.write_bar(0, mmio0(reg0::DST_HEIGHT), AccessSize::U32, 1)
            .unwrap();
        assert_eq!(gpu.vram()[pitch + 4], 0x00);
        gpu.write_bar(0, mmio0(reg0::DST_X_WIDTH), AccessSize::U32, (6 << 16) | 4)
            .unwrap();
        assert_eq!(&gpu.vram()[pitch + 4..pitch + 10], &[0x33; 6]);
        assert_eq!(gpu.vram()[pitch + 10], 0x00);

        // 2. Color HOST_DATA blit (8x1 at (0, 2)) streamed via mirrored BAR2 + 0xE00..0xE04.
        gpu.write_bar(0, mmio0(reg0::DP_PIX_WIDTH), AccessSize::U32, (2 << 16) | 2)
            .unwrap();
        gpu.write_bar(0, mmio0(reg0::DP_SRC), AccessSize::U32, 2 << 8)
            .unwrap();
        gpu.write_bar(0, mmio0(reg0::DST_Y_X), AccessSize::U32, 2)
            .unwrap();
        gpu.write_bar(
            0,
            mmio0(reg0::DST_HEIGHT_WIDTH),
            AccessSize::U32,
            (8 << 16) | 1,
        )
        .unwrap();
        let host0_mirror = 0x800 + BLOCK1_SIZE + (reg0::HOST_DATA0 as u64) * 4;
        gpu.write_bar(2, host0_mirror, AccessSize::U32, 0x1413_1211)
            .unwrap();
        gpu.write_bar(2, host0_mirror + 4, AccessSize::U32, 0x1817_1615)
            .unwrap();
        assert_eq!(
            &gpu.vram()[2 * pitch..2 * pitch + 8],
            &[0x11, 0x12, 0x13, 0x14, 0x15, 0x16, 0x17, 0x18]
        );

        // 3. Monochrome 1bpp HOST_DATA expansion (8x1 at (0, 3), bit pattern 0b1010_0101).
        gpu.write_bar(0, mmio0(reg0::DP_FRGD_CLR), AccessSize::U32, 0xF1)
            .unwrap();
        gpu.write_bar(0, mmio0(reg0::DP_BKGD_CLR), AccessSize::U32, 0xB0)
            .unwrap();
        gpu.write_bar(
            0,
            mmio0(reg0::DP_SRC),
            AccessSize::U32,
            (2 << 16) | (1 << 8),
        )
        .unwrap();
        gpu.write_bar(0, mmio0(reg0::DP_MIX), AccessSize::U32, (0x07 << 16) | 0x07)
            .unwrap();
        gpu.write_bar(0, mmio0(reg0::DST_Y_X), AccessSize::U32, 3)
            .unwrap();
        gpu.write_bar(
            0,
            mmio0(reg0::DST_HEIGHT_WIDTH),
            AccessSize::U32,
            (8 << 16) | 1,
        )
        .unwrap();
        gpu.write_bar(2, host0_mirror, AccessSize::U32, 0x0000_00A5)
            .unwrap();
        assert_eq!(
            &gpu.vram()[3 * pitch..3 * pitch + 8],
            &[0xF1, 0xB0, 0xF1, 0xB0, 0xB0, 0xF1, 0xB0, 0xF1]
        );

        // 4. Bresenham 45-degree diagonal line from (0, 4) of length 5 pixels.
        gpu.write_bar(0, mmio0(reg0::DP_SRC), AccessSize::U32, 1 << 8)
            .unwrap();
        gpu.write_bar(0, mmio0(reg0::DP_FRGD_CLR), AccessSize::U32, 0x77)
            .unwrap();
        gpu.write_bar(0, mmio0(reg0::DST_CNTL), AccessSize::U32, 0x23) // X+, Y+, X major, DST_LAST_PEL
            .unwrap();
        gpu.write_bar(0, mmio0(reg0::DST_Y_X), AccessSize::U32, 4)
            .unwrap();
        gpu.write_bar(0, mmio0(reg0::DST_BRES_INC), AccessSize::U32, 8)
            .unwrap();
        gpu.write_bar(0, mmio0(reg0::DST_BRES_DEC), AccessSize::U32, 0)
            .unwrap();
        gpu.write_bar(0, mmio0(reg0::DST_BRES_ERR), AccessSize::U32, 4)
            .unwrap();
        gpu.write_bar(0, mmio0(reg0::DST_BRES_LNTH), AccessSize::U32, 5)
            .unwrap();
        for i in 0..5 {
            assert_eq!(gpu.vram()[(4 + i) * pitch + i], 0x77);
        }

        // 5. Color-compare source keying skips pixels matching CLR_CMP_CLR (0x12).
        gpu.write_bar(0, mmio0(reg0::SRC_OFF_PITCH), AccessSize::U32, 8 << 22)
            .unwrap();
        gpu.write_bar(0, mmio0(reg0::DP_SRC), AccessSize::U32, 3 << 8)
            .unwrap();
        gpu.write_bar(0, mmio0(reg0::CLR_CMP_CLR), AccessSize::U32, 0x12)
            .unwrap();
        gpu.write_bar(0, mmio0(reg0::CLR_CMP_MSK), AccessSize::U32, 0xFF)
            .unwrap();
        gpu.write_bar(0, mmio0(reg0::CLR_CMP_CNTL), AccessSize::U32, (1 << 24) | 5) // src == clr -> skip
            .unwrap();
        gpu.write_bar(0, mmio0(reg0::SRC_Y_X), AccessSize::U32, 2)
            .unwrap();
        gpu.write_bar(0, mmio0(reg0::SRC_WIDTH1), AccessSize::U32, 4)
            .unwrap();
        gpu.write_bar(0, mmio0(reg0::DST_Y_X), AccessSize::U32, 10)
            .unwrap();
        gpu.write_bar(
            0,
            mmio0(reg0::DST_HEIGHT_WIDTH),
            AccessSize::U32,
            (4 << 16) | 1,
        )
        .unwrap();
        assert_eq!(
            &gpu.vram()[10 * pitch..10 * pitch + 4],
            &[0x11, 0x00, 0x13, 0x14]
        );

        // 6. 24-bpp packed rotation (`DST_24_ROT_EN` = bit 7 of DST_CNTL, 8bpp mode).
        gpu.write_bar(0, mmio0(reg0::CLR_CMP_CNTL), AccessSize::U32, 0)
            .unwrap();
        gpu.write_bar(0, mmio0(reg0::DP_SRC), AccessSize::U32, 1 << 8)
            .unwrap();
        gpu.write_bar(0, mmio0(reg0::DP_FRGD_CLR), AccessSize::U32, 0x00AA_BBCC)
            .unwrap();
        gpu.write_bar(0, mmio0(reg0::DST_CNTL), AccessSize::U32, 0x83)
            .unwrap();
        gpu.write_bar(0, mmio0(reg0::DST_Y_X), AccessSize::U32, 12)
            .unwrap();
        gpu.write_bar(
            0,
            mmio0(reg0::DST_HEIGHT_WIDTH),
            AccessSize::U32,
            (6 << 16) | 1,
        )
        .unwrap();
        assert_eq!(
            &gpu.vram()[12 * pitch..12 * pitch + 6],
            &[0xCC, 0xBB, 0xAA, 0xCC, 0xBB, 0xAA]
        );
    }

    #[test]
    fn gp_io_monitor_sense_ddc2b_edid_and_dac_load_comparator_work() {
        let gp_off = mmio0(reg0::GP_IO);

        // Helper reproducing ATY,mach64_3DUPro FCode byte accesses at 0x79 (data) and 0x7B (dir).
        let read_sense3 = |gpu: &mut AtiRagePro| -> u8 {
            let b = gpu.read_bar(0, gp_off + 1, AccessSize::U8).unwrap() as u8;
            (b & 0x01) | ((b >> 3) & 0x06)
        };
        let write_sense_dir_data = |gpu: &mut AtiRagePro, dir3: u8, data3: u8| {
            let dir_byte = (dir3 & 0x01) | ((dir3 & 0x06) << 3);
            let data_byte = (data3 & 0x01) | ((data3 & 0x06) << 3);
            gpu.write_bar(0, gp_off + 3, AccessSize::U8, u64::from(dir_byte))
                .unwrap();
            gpu.write_bar(0, gp_off + 1, AccessSize::U8, u64::from(data_byte))
                .unwrap();
        };

        // 1. Classic Apple Extended Sense matrix via GP_IO bytes 0x79/0x7B.
        for &(preset, exp_std, exp_ext, exp_cmp) in &[
            (MonitorPreset::DdcMultisync, 7u8, 0x3Fu8, true),
            (MonitorPreset::AppleMs20, 6u8, 0x23u8, true),
            (MonitorPreset::AppleMs17, 6u8, 0x0Bu8, true),
            (MonitorPreset::Apple13Rgb, 6u8, 0x2Bu8, true),
            (MonitorPreset::VgaMultisync, 7u8, 0x17u8, true),
            (MonitorPreset::None, 7u8, 0x3Fu8, false),
        ] {
            let mut gpu = AtiRagePro::new(AtiRageProConfig {
                monitor: preset,
                ..AtiRageProConfig::default()
            });
            write_sense_dir_data(&mut gpu, 0, 7);
            let std_code = read_sense3(&mut gpu);
            write_sense_dir_data(&mut gpu, 4, 0);
            let p1 = read_sense3(&mut gpu) & 0x03;
            write_sense_dir_data(&mut gpu, 2, 0);
            let r2 = read_sense3(&mut gpu);
            let p2 = ((r2 & 0x04) >> 1) | (r2 & 0x01);
            write_sense_dir_data(&mut gpu, 1, 0);
            let p3 = (read_sense3(&mut gpu) >> 1) & 0x03;
            let ext_code = (p1 << 4) | (p2 << 2) | p3;
            assert_eq!(
                (std_code, ext_code),
                (exp_std, exp_ext),
                "preset={preset:?}"
            );

            // DAC comparator test (matching FCode `OVR_CLR <- 0x60606000` -> read `DAC_CNTL[7]`).
            gpu.write_bar(0, mmio0(reg0::OVR_CLR), AccessSize::U32, 0x6060_6000)
                .unwrap();
            let cmp = (gpu
                .read_bar(0, mmio0(reg0::DAC_CNTL), AccessSize::U32)
                .unwrap()
                & u64::from(DAC_CMP_OUTPUT))
                != 0;
            assert_eq!(cmp, exp_cmp, "dac cmp preset={preset:?}");
        }

        // 2. Full DDC2B+ bit-banged EDID read over GP_IO (GPIO[12]=SCL, GPIO[13]=SDA).
        let mut gpu = AtiRagePro::new(AtiRageProConfig {
            monitor: MonitorPreset::DdcMultisync,
            ..AtiRageProConfig::default()
        });
        let drive_i2c = |gpu: &mut AtiRagePro, scl_hi: bool, sda_hi: bool| {
            let dir = (u8::from(!scl_hi) << 1) | (u8::from(!sda_hi) << 2);
            write_sense_dir_data(gpu, dir, 0);
        };
        let tx_byte = |gpu: &mut AtiRagePro, byte: u8| -> bool {
            for bit in (0..8).rev() {
                let sda = ((byte >> bit) & 1) != 0;
                drive_i2c(gpu, false, sda);
                drive_i2c(gpu, true, sda);
                drive_i2c(gpu, false, sda);
            }
            drive_i2c(gpu, false, true);
            drive_i2c(gpu, true, true);
            let ack = (read_sense3(gpu) & 0x04) == 0;
            drive_i2c(gpu, false, true);
            ack
        };
        let rx_byte = |gpu: &mut AtiRagePro, ack: bool| -> u8 {
            let mut v = 0u8;
            for _ in 0..8 {
                drive_i2c(gpu, false, true);
                drive_i2c(gpu, true, true);
                v = (v << 1) | u8::from((read_sense3(gpu) & 0x04) != 0);
                drive_i2c(gpu, false, true);
            }
            drive_i2c(gpu, false, !ack);
            drive_i2c(gpu, true, !ack);
            drive_i2c(gpu, false, !ack);
            drive_i2c(gpu, false, true);
            v
        };

        drive_i2c(&mut gpu, true, true);
        drive_i2c(&mut gpu, true, false); // START
        drive_i2c(&mut gpu, false, false);
        assert!(tx_byte(&mut gpu, 0xA0));
        assert!(tx_byte(&mut gpu, 0x00));
        drive_i2c(&mut gpu, false, false);
        drive_i2c(&mut gpu, true, false);
        drive_i2c(&mut gpu, true, true); // STOP

        drive_i2c(&mut gpu, true, false); // START
        drive_i2c(&mut gpu, false, false);
        assert!(tx_byte(&mut gpu, 0xA1));
        let mut edid = [0u8; 128];
        for (i, slot) in edid.iter_mut().enumerate() {
            *slot = rx_byte(&mut gpu, i + 1 < 128);
        }
        drive_i2c(&mut gpu, false, false);
        drive_i2c(&mut gpu, true, false);
        drive_i2c(&mut gpu, true, true); // STOP

        assert_eq!(
            &edid[0..8],
            &[0x00, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0x00]
        );
        assert_eq!(edid.iter().fold(0u8, |a, &b| a.wrapping_add(b)), 0);
    }

    #[test]
    fn truecolor_gamma_lut_vline_irq_lock_regs_dbl_scan_and_dpms_work() {
        let irq = Arc::new(HeathrowIrq::new());
        let display = Arc::new(CaptureDisplay::default());
        let mut gpu = AtiRagePro::new(AtiRageProConfig {
            vram_size: RageProVramSize::Mib6,
            irq_sink: Some(irq.clone()),
            irq_id: line::ATI_VIDEO,
            display: display.clone(),
            ..AtiRageProConfig::default()
        });

        // 640x480 @ 32bpp (`pix_width = 6`), default 60 Hz, pitch = 640 (`80 * 8`).
        gpu.write_bar(
            0,
            mmio0(reg0::CRTC_H_TOTAL_DISP),
            AccessSize::U32,
            (79 << 16) | 99,
        )
        .unwrap();
        gpu.write_bar(
            0,
            mmio0(reg0::CRTC_V_TOTAL_DISP),
            AccessSize::U32,
            (479 << 16) | 524,
        )
        .unwrap();
        gpu.write_bar(0, mmio0(reg0::CRTC_OFF_PITCH), AccessSize::U32, 80 << 22)
            .unwrap();
        // Write 32bpp pixel (0, 0) = BGRx (B=0x10, G=0x20, R=0x30).
        gpu.write_bar(0, 0, AccessSize::U32, 0x0030_2010).unwrap();

        // Program custom DAC gamma LUT at R=0x30 -> 0x99, G=0x20 -> 0x66, B=0x10 -> 0x33.
        let dac_base = mmio0(reg0::DAC_REGS);
        for &(idx, r, g, b) in &[
            (0x10u8, 0x10u8, 0x10u8, 0x33u8),
            (0x20, 0x20, 0x66, 0x20),
            (0x30, 0x99, 0x30, 0x30),
        ] {
            gpu.write_bar(0, dac_base, AccessSize::U8, u64::from(idx))
                .unwrap();
            gpu.write_bar(0, dac_base + 1, AccessSize::U8, u64::from(r))
                .unwrap();
            gpu.write_bar(0, dac_base + 1, AccessSize::U8, u64::from(g))
                .unwrap();
            gpu.write_bar(0, dac_base + 1, AccessSize::U8, u64::from(b))
                .unwrap();
        }

        // Enable CRTC + VLINE interrupt at scanline 200.
        gpu.write_bar(0, mmio0(reg0::CRTC_VLINE_CRNT_VLINE), AccessSize::U32, 200)
            .unwrap();
        gpu.write_bar(
            0,
            mmio0(reg0::CRTC_INT_CNTL),
            AccessSize::U32,
            u64::from(CRTC_VLINE_INT_EN),
        )
        .unwrap();
        gpu.write_bar(
            0,
            mmio0(reg0::CRTC_GEN_CNTL),
            AccessSize::U32,
            u64::from(CRTC_ENABLE | CRTC_EXT_DISP_EN | (6 << 8)),
        )
        .unwrap();

        // Next deadline must be VLINE (< VBlank) and firing it asserts IRQ 22.
        let vline_dl = gpu.next_deadline(VirtTime::ZERO).expect("vline scheduled");
        assert!(vline_dl.as_nanos() < DEFAULT_FRAME_NS);
        gpu.tick(vline_dl);
        assert_ne!(
            gpu.read_bar(0, mmio0(reg0::CRTC_INT_CNTL), AccessSize::U32)
                .unwrap()
                & u64::from(CRTC_VLINE_INT),
            0
        );
        assert_ne!(
            irq.read_reg(0x2C, AccessSize::U32).unwrap() & (1 << line::ATI_VIDEO.0),
            0
        );

        // Rasterized 32bpp pixel passes through DAC gamma LUT.
        let fb = gpu.rasterize_frame().expect("active frame");
        assert_eq!(&fb.pixels[0..4], &[0x99, 0x66, 0x33, 0xFF]);

        // DAC_DIRECT bypasses gamma LUT and outputs raw RGB.
        gpu.write_bar(
            0,
            mmio0(reg0::DAC_CNTL),
            AccessSize::U32,
            u64::from(DAC_8BIT_EN | DAC_DIRECT),
        )
        .unwrap();
        let fb_direct = gpu.rasterize_frame().expect("direct frame");
        assert_eq!(&fb_direct.pixels[0..4], &[0x30, 0x20, 0x10, 0xFF]);

        // CRTC_DBL_SCAN_EN repeats VRAM row 0 onto screen row 1.
        gpu.write_bar(
            0,
            mmio0(reg0::CRTC_GEN_CNTL),
            AccessSize::U32,
            u64::from(CRTC_ENABLE | CRTC_EXT_DISP_EN | CRTC_DBL_SCAN_EN | (6 << 8)),
        )
        .unwrap();
        let fb_dbl = gpu.rasterize_frame().expect("dbl scan frame");
        assert_eq!(
            &fb_dbl.pixels[640 * 4..640 * 4 + 4],
            &[0x30, 0x20, 0x10, 0xFF]
        );

        // CRTC_LOCK_REGS protects CRTC_H_TOTAL_DISP against modification.
        gpu.write_bar(
            0,
            mmio0(reg0::CRTC_GEN_CNTL),
            AccessSize::U32,
            u64::from(CRTC_ENABLE | CRTC_EXT_DISP_EN | CRTC_LOCK_REGS | (6 << 8)),
        )
        .unwrap();
        gpu.write_bar(0, mmio0(reg0::CRTC_H_TOTAL_DISP), AccessSize::U32, 0)
            .unwrap();
        assert_eq!(gpu.active_resolution(), Some((640, 480)));

        // DPMS (HSYNC_DIS + VSYNC_DIS) blanks the rasterized frame to opaque black.
        gpu.write_bar(
            0,
            mmio0(reg0::CRTC_GEN_CNTL),
            AccessSize::U32,
            u64::from(CRTC_ENABLE | CRTC_EXT_DISP_EN | CRTC_HSYNC_DIS | CRTC_VSYNC_DIS | (6 << 8)),
        )
        .unwrap();
        let fb_dpms = gpu.rasterize_frame().expect("dpms frame");
        assert_eq!(&fb_dpms.pixels[0..4], &[0, 0, 0, 0xFF]);
    }
}
