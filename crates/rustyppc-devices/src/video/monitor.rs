//! Board-agnostic Apple Monitor Sense, VESA `EDID 1.3`, and `DDC1`/`DDC2B+` monitor emulation.
//!
//! Models the physical 3-pin Apple DB-15 monitor sense wiring (standard 3-bit sense and
//! cross-driven 6-bit extended sense matrix), 75-ohm analog `DAC` load termination, and a
//! standard 128-byte `EDID 1.3` EEPROM accessible over both bit-banged `DDC2B+` (`I2C` 7-bit
//! address `0x50`) and `VSync`-clocked `DDC1` serial output.

use rustyppc_core::snapshot::{
    SnapshotError, SnapshotReader, SnapshotResult, SnapshotWriter, Snapshotable,
};

/// 7-bit `I2C` slave address for standard VESA `DDC2B+` `EDID` EEPROMs (`0xA0`/`0xA1` on wire).
pub const DDC_EDID_I2C_ADDR7: u8 = 0x50;

/// Built-in physical monitor profiles attachable to a Macintosh video port.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
pub enum MonitorPreset {
    /// Multisync `DDC1`/`DDC2B+` monitor exposing a full `EDID 1.3` table (`640x480`..`1600x1200`).
    #[default]
    DdcMultisync,
    /// Classic non-DDC Apple Multiple Scan 20" (`std=6`, `ext=0x23`, up to `1280x1024`).
    AppleMs20,
    /// Classic non-DDC Apple Multiple Scan 17" (`std=6`, `ext=0x0B`, up to `1024x768`).
    AppleMs17,
    /// Classic Apple 13"/14" RGB fixed-frequency display (`std=6`, `ext=0x2B`, `640x480 @ 67 Hz`).
    Apple13Rgb,
    /// Passive VGA/SVGA multisync adapter without DDC (`std=7`, `ext=0x17`, up to `1024x768`).
    VgaMultisync,
    /// Unconnected video output (headless: open sense pins, no DDC, no 75-ohm DAC load).
    None,
}

impl MonitorPreset {
    /// All built-in monitor presets in deterministic UI display order.
    pub const ALL: [Self; 6] = [
        Self::DdcMultisync,
        Self::AppleMs20,
        Self::AppleMs17,
        Self::Apple13Rgb,
        Self::VgaMultisync,
        Self::None,
    ];

    /// Stable string identifiers accepted by configuration schemas and CLI flags.
    pub const ALL_IDS: [&'static str; 6] = [
        "ddc-multisync",
        "apple-ms20",
        "apple-ms17",
        "apple-13-rgb",
        "vga-multisync",
        "none",
    ];

    pub const fn id(self) -> &'static str {
        match self {
            Self::DdcMultisync => "ddc-multisync",
            Self::AppleMs20 => "apple-ms20",
            Self::AppleMs17 => "apple-ms17",
            Self::Apple13Rgb => "apple-13-rgb",
            Self::VgaMultisync => "vga-multisync",
            Self::None => "none",
        }
    }

    pub const fn label(self) -> &'static str {
        match self {
            Self::DdcMultisync => "DDC Multisync (EDID 1.3)",
            Self::AppleMs20 => "Apple Multiple Scan 20\"",
            Self::AppleMs17 => "Apple Multiple Scan 17\"",
            Self::Apple13Rgb => "Apple 13\" RGB (640x480)",
            Self::VgaMultisync => "VGA / SVGA Adapter (Non-DDC)",
            Self::None => "No Monitor (Headless)",
        }
    }

    pub fn from_id(id: &str) -> Option<Self> {
        match id {
            "ddc-multisync" => Some(Self::DdcMultisync),
            "apple-ms20" => Some(Self::AppleMs20),
            "apple-ms17" => Some(Self::AppleMs17),
            "apple-13-rgb" => Some(Self::Apple13Rgb),
            "vga-multisync" => Some(Self::VgaMultisync),
            "none" => Some(Self::None),
            _ => None,
        }
    }

    const fn snapshot_tag(self) -> u8 {
        match self {
            Self::DdcMultisync => 0,
            Self::AppleMs20 => 1,
            Self::AppleMs17 => 2,
            Self::Apple13Rgb => 3,
            Self::VgaMultisync => 4,
            Self::None => 5,
        }
    }

    const fn from_snapshot_tag(tag: u8) -> Option<Self> {
        match tag {
            0 => Some(Self::DdcMultisync),
            1 => Some(Self::AppleMs20),
            2 => Some(Self::AppleMs17),
            3 => Some(Self::Apple13Rgb),
            4 => Some(Self::VgaMultisync),
            5 => Some(Self::None),
            _ => None,
        }
    }

    /// Returns `true` if a 75-ohm analog RGB monitor load is present on the DAC outputs.
    pub const fn dac_load_connected(self) -> bool {
        !matches!(self, Self::None)
    }

    /// Returns `true` if this monitor responds to `DDC1` and `DDC2B+` (`0x50`) EDID probes.
    pub const fn has_ddc(self) -> bool {
        matches!(self, Self::DdcMultisync)
    }

    /// Evaluates the passive 3-pin Apple DB-15 sense lines `{SENSE2, SENSE1, SENSE0}` (bits `2:0`)
    /// given `driven_low_mask` (a `1` bit indicates the host controller is actively driving that
    /// sense pin low; a `0` bit leaves it floating high via pull-up).
    pub const fn sense_pins(self, driven_low_mask: u8) -> u8 {
        let low = driven_low_mask & 0x07;
        let mut pins = (!low) & 0x07;
        match self {
            Self::DdcMultisync | Self::None => {}
            Self::Apple13Rgb => {
                // SENSE0 tied to GND -> std=6, ext=0x2B.
                pins &= !0x01;
            }
            Self::AppleMs17 => {
                // SENSE0 tied to GND; diode S1 -> S2 pulls S1 low whenever host drives S2 low.
                // Produces std=6, ext=0x0B.
                pins &= !0x01;
                if (low & 0x04) != 0 {
                    pins &= !0x02;
                }
            }
            Self::AppleMs20 => {
                // SENSE0 tied to GND; diode S2 -> S1 pulls S2 low whenever host drives S1 low.
                // Produces std=6, ext=0x23.
                pins &= !0x01;
                if (low & 0x02) != 0 {
                    pins &= !0x04;
                }
            }
            Self::VgaMultisync => {
                // SENSE2 and SENSE1 shorted together; driving either low pulls the other low.
                // Produces std=7, ext=0x17.
                if (low & 0x06) != 0 {
                    pins &= !0x06;
                }
            }
        }
        pins
    }

    /// Builds the 128-byte VESA `EDID 1.3` block for DDC-capable presets.
    pub fn build_edid(self) -> [u8; 128] {
        if !self.has_ddc() {
            return [0xFF; 128];
        }
        build_multisync_edid_1_3()
    }
}

/// Builds a valid 128-byte VESA `EDID 1.3` block covering all Gossamer desktop display modes
/// (`640x480` through `1600x1200`, with Apple `832x624` and `1152x870` timings included).
fn build_multisync_edid_1_3() -> [u8; 128] {
    let mut e = [0u8; 128];

    // 0x00..=0x07: Standard EDID header.
    e[0..8].copy_from_slice(&[0x00, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0x00]);

    // 0x08..=0x09: Manufacturer ID "RPC" (big-endian 5-bit ASCII: R=18, P=16, C=3).
    let mfg: u16 = ((18u16) << 10) | ((16u16) << 5) | 3u16;
    e[8..10].copy_from_slice(&mfg.to_be_bytes());
    // 0x0A..=0x0B: Product code (LE).
    e[10..12].copy_from_slice(&0x0403u16.to_le_bytes());
    // 0x0C..=0x0F: Serial number (LE).
    e[12..16].copy_from_slice(&0x0000_0001u32.to_le_bytes());
    // 0x10..=0x11: Week 1, Year 1998 (1990 + 8).
    e[16] = 1;
    e[17] = 8;

    // 0x12..=0x13: EDID version 1.3.
    e[18] = 1;
    e[19] = 3;

    // 0x14..=0x18: Basic display parameters.
    // Analog 0.700/0.300V, separate + composite sync supported.
    e[20] = 0x0E;
    e[21] = 40; // 40 cm horizontal
    e[22] = 30; // 30 cm vertical
    e[23] = 120; // Gamma 2.20 ((2.20 * 100) - 100)
    // DPMS Standby/Suspend/Active-Off + RGB color + Preferred Timing Mode in DTD 1.
    e[24] = 0xEA;

    // 0x19..=0x22: Standard sRGB chromaticity coordinates.
    e[25..35].copy_from_slice(&[0xEE, 0x91, 0xA3, 0x54, 0x4C, 0x99, 0x26, 0x0F, 0x50, 0x54]);

    // 0x23: Established Timings 1 (720x400@70/88, 640x480@60/67/72/75, 800x600@56/60).
    e[35] = 0xFF;
    // 0x24: Established Timings 2 (800x600@72/75, 832x624@75, 1024x768@60/70/75, 1280x1024@75;
    // bit 4 = 1024x768 interlaced omitted).
    e[36] = 0xEF;
    // 0x25: Manufacturer's Timings (bit 7 = Apple 1152x870 @ 75 Hz).
    e[37] = 0x80;

    // 0x26..=0x35: 8 Standard Timing Identifications (2 bytes each).
    let std_timings: [(u16, u8, u8); 8] = [
        (640, 1, 85),  // 640x480 @ 85 Hz (4:3)
        (800, 1, 85),  // 800x600 @ 85 Hz (4:3)
        (1024, 1, 85), // 1024x768 @ 85 Hz (4:3)
        (1152, 1, 75), // 1152x864 @ 75 Hz (4:3)
        (1280, 1, 75), // 1280x960 @ 75 Hz (4:3)
        (1280, 2, 60), // 1280x1024 @ 60 Hz (5:4)
        (1280, 2, 85), // 1280x1024 @ 85 Hz (5:4)
        (1600, 1, 60), // 1600x1200 @ 60 Hz (4:3)
    ];
    for (idx, &(h_active, aspect_code, refresh_hz)) in std_timings.iter().enumerate() {
        let base = 38 + idx * 2;
        e[base] = ((h_active / 8) - 31) as u8;
        e[base + 1] = ((aspect_code & 0x03) << 6) | ((refresh_hz.saturating_sub(60)) & 0x3F);
    }

    // Descriptor 1 (0x36..=0x47): Preferred DTD — VESA DMT 1024x768 @ 75 Hz (78.75 MHz).
    write_dtd(
        &mut e[0x36..0x48],
        7875,
        1024,
        288,
        16,
        96,
        768,
        32,
        1,
        3,
        400,
        300,
        0x1E,
    );

    // Descriptor 2 (0x48..=0x59): DTD — VESA DMT 1280x1024 @ 60 Hz (108.00 MHz).
    write_dtd(
        &mut e[0x48..0x5A],
        10800,
        1280,
        408,
        48,
        112,
        1024,
        42,
        1,
        3,
        400,
        300,
        0x1E,
    );

    // Descriptor 3 (0x5A..=0x6B): Monitor Range Limits (tag 0xFD).
    // V: 50..=85 Hz, H: 30..=96 kHz, Max pixel clock: 170 MHz.
    e[0x5A..0x6C].copy_from_slice(&[
        0x00, 0x00, 0x00, 0xFD, 0x00, 50, 85, 30, 96, 17, 0x00, 0x0A, 0x20, 0x20, 0x20, 0x20, 0x20,
        0x20,
    ]);

    // Descriptor 4 (0x6C..=0x7D): Monitor Name (tag 0xFC).
    e[0x6C..0x7E].copy_from_slice(&[
        0x00, 0x00, 0x00, 0xFC, 0x00, b'R', b'u', b's', b't', b'y', b'P', b'P', b'C', b' ', b'D',
        b'D', b'C', b'\n',
    ]);

    // 0x7E: Extension flag (0 extension blocks).
    e[126] = 0;

    // 0x7F: Checksum so sum(e[0..128]) mod 256 == 0.
    let sum = e[0..127].iter().fold(0u8, |acc, &b| acc.wrapping_add(b));
    e[127] = 0u8.wrapping_sub(sum);
    e
}

#[allow(clippy::too_many_arguments)]
fn write_dtd(
    dst: &mut [u8],
    pixel_clock_10khz: u16,
    h_active: u16,
    h_blank: u16,
    h_sync_off: u16,
    h_sync_width: u16,
    v_active: u16,
    v_blank: u16,
    v_sync_off: u16,
    v_sync_width: u16,
    h_mm: u16,
    v_mm: u16,
    flags: u8,
) {
    let clk = pixel_clock_10khz.to_le_bytes();
    dst[0] = clk[0];
    dst[1] = clk[1];
    dst[2] = (h_active & 0xFF) as u8;
    dst[3] = (h_blank & 0xFF) as u8;
    dst[4] = (((h_active >> 8) & 0x0F) << 4 | ((h_blank >> 8) & 0x0F)) as u8;
    dst[5] = (v_active & 0xFF) as u8;
    dst[6] = (v_blank & 0xFF) as u8;
    dst[7] = (((v_active >> 8) & 0x0F) << 4 | ((v_blank >> 8) & 0x0F)) as u8;
    dst[8] = (h_sync_off & 0xFF) as u8;
    dst[9] = (h_sync_width & 0xFF) as u8;
    dst[10] = (((v_sync_off & 0x0F) << 4) | (v_sync_width & 0x0F)) as u8;
    dst[11] = ((((h_sync_off >> 8) & 0x03) << 6)
        | (((h_sync_width >> 8) & 0x03) << 4)
        | (((v_sync_off >> 4) & 0x03) << 2)
        | ((v_sync_width >> 4) & 0x03)) as u8;
    dst[12] = (h_mm & 0xFF) as u8;
    dst[13] = (v_mm & 0xFF) as u8;
    dst[14] = ((((h_mm >> 8) & 0x0F) << 4) | ((v_mm >> 8) & 0x0F)) as u8;
    dst[15] = 0; // H border
    dst[16] = 0; // V border
    dst[17] = flags;
}

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
enum I2cState {
    Idle,
    RecvAddr,
    AckAddr,
    RecvOffset,
    AckOffset,
    SendByte,
    WaitMasterAck,
}

impl I2cState {
    const fn to_u8(self) -> u8 {
        match self {
            Self::Idle => 0,
            Self::RecvAddr => 1,
            Self::AckAddr => 2,
            Self::RecvOffset => 3,
            Self::AckOffset => 4,
            Self::SendByte => 5,
            Self::WaitMasterAck => 6,
        }
    }

    const fn from_u8(v: u8) -> Option<Self> {
        match v {
            0 => Some(Self::Idle),
            1 => Some(Self::RecvAddr),
            2 => Some(Self::AckAddr),
            3 => Some(Self::RecvOffset),
            4 => Some(Self::AckOffset),
            5 => Some(Self::SendByte),
            6 => Some(Self::WaitMasterAck),
            _ => None,
        }
    }
}

/// Stateful virtual monitor combining Apple 3-pin Sense, `DDC2B+` `I2C` slave, and `DDC1` shifter.
pub struct DdcMonitor {
    preset: MonitorPreset,
    edid: [u8; 128],
    prev_scl: bool,
    prev_sda: bool,
    i2c_state: I2cState,
    is_read: bool,
    master_acked: bool,
    byte_offset: u8,
    shift_reg: u8,
    bit_idx: u8,
    slave_sda_low: bool,
    ddc1_active: bool,
    ddc1_bit_pos: u16,
    ddc1_sda_low: bool,
}

impl DdcMonitor {
    pub fn new(preset: MonitorPreset) -> Self {
        let edid = preset.build_edid();
        let ddc1_active = preset.has_ddc();
        Self {
            preset,
            edid,
            prev_scl: true,
            prev_sda: true,
            i2c_state: I2cState::Idle,
            is_read: false,
            master_acked: false,
            byte_offset: 0,
            shift_reg: 0,
            bit_idx: 0,
            slave_sda_low: false,
            ddc1_active,
            ddc1_bit_pos: 0,
            ddc1_sda_low: false,
        }
    }

    pub const fn preset(&self) -> MonitorPreset {
        self.preset
    }

    pub const fn edid(&self) -> &[u8; 128] {
        &self.edid
    }

    pub const fn dac_load_connected(&self) -> bool {
        self.preset.dac_load_connected()
    }

    /// Resets transient `DDC1`/`DDC2B+` bus state while preserving the attached monitor preset.
    pub fn reset(&mut self) {
        self.prev_scl = true;
        self.prev_sda = true;
        self.i2c_state = I2cState::Idle;
        self.is_read = false;
        self.master_acked = false;
        self.byte_offset = 0;
        self.shift_reg = 0;
        self.bit_idx = 0;
        self.slave_sda_low = false;
        self.ddc1_active = self.preset.has_ddc();
        self.ddc1_bit_pos = 0;
        self.ddc1_sda_low = false;
    }

    /// Updates the `DDC2B+` `I2C` slave from host-driven open-drain `SCL` (`SENSE1`) and `SDA`
    /// (`SENSE2`) levels (`true` = released/high, `false` = driven low).
    pub fn update_i2c_lines(&mut self, host_scl_high: bool, host_sda_high: bool) {
        if !self.preset.has_ddc() {
            self.prev_scl = host_scl_high;
            self.prev_sda = host_sda_high;
            return;
        }

        // Any low transition on SCL switches a dual-mode DDC1/2B monitor out of DDC1 mode.
        if !host_scl_high {
            self.ddc1_active = false;
            self.ddc1_sda_low = false;
        }

        let scl = host_scl_high;
        let sda = host_sda_high && !self.slave_sda_low;

        // Detect I2C START / STOP while SCL stays high.
        if self.prev_scl && scl {
            if self.prev_sda && !host_sda_high {
                self.i2c_state = I2cState::RecvAddr;
                self.shift_reg = 0;
                self.bit_idx = 0;
                self.is_read = false;
                self.slave_sda_low = false;
                self.prev_scl = scl;
                self.prev_sda = false;
                return;
            }
            if !self.prev_sda && host_sda_high && !self.slave_sda_low {
                self.i2c_state = I2cState::Idle;
                self.slave_sda_low = false;
                self.prev_scl = scl;
                self.prev_sda = true;
                return;
            }
        }

        // SCL rising edge: sample incoming master bits.
        if !self.prev_scl && scl {
            match self.i2c_state {
                I2cState::RecvAddr | I2cState::RecvOffset => {
                    self.shift_reg = (self.shift_reg << 1) | u8::from(host_sda_high);
                    self.bit_idx = self.bit_idx.saturating_add(1);
                }
                I2cState::WaitMasterAck => {
                    self.master_acked = !host_sda_high;
                }
                _ => {}
            }
        }

        // SCL falling edge: drive ACK or next outgoing data bit.
        if self.prev_scl && !scl {
            match self.i2c_state {
                I2cState::RecvAddr => {
                    if self.bit_idx >= 8 {
                        let addr7 = self.shift_reg >> 1;
                        self.is_read = (self.shift_reg & 0x01) != 0;
                        if addr7 == DDC_EDID_I2C_ADDR7 {
                            self.slave_sda_low = true;
                            self.i2c_state = I2cState::AckAddr;
                        } else {
                            self.slave_sda_low = false;
                            self.i2c_state = I2cState::Idle;
                        }
                    }
                }
                I2cState::AckAddr => {
                    if self.is_read {
                        self.shift_reg = self.edid[usize::from(self.byte_offset & 0x7F)];
                        self.bit_idx = 0;
                        self.slave_sda_low = (self.shift_reg & 0x80) == 0;
                        self.i2c_state = I2cState::SendByte;
                    } else {
                        self.slave_sda_low = false;
                        self.shift_reg = 0;
                        self.bit_idx = 0;
                        self.i2c_state = I2cState::RecvOffset;
                    }
                }
                I2cState::RecvOffset => {
                    if self.bit_idx >= 8 {
                        self.byte_offset = self.shift_reg & 0x7F;
                        self.slave_sda_low = true;
                        self.i2c_state = I2cState::AckOffset;
                    }
                }
                I2cState::AckOffset => {
                    self.slave_sda_low = false;
                    self.shift_reg = 0;
                    self.bit_idx = 0;
                    self.i2c_state = I2cState::RecvOffset;
                }
                I2cState::SendByte => {
                    self.bit_idx = self.bit_idx.saturating_add(1);
                    if self.bit_idx < 8 {
                        self.slave_sda_low = ((self.shift_reg << self.bit_idx) & 0x80) == 0;
                    } else {
                        self.slave_sda_low = false;
                        self.master_acked = false;
                        self.i2c_state = I2cState::WaitMasterAck;
                    }
                }
                I2cState::WaitMasterAck => {
                    if self.master_acked {
                        self.byte_offset = self.byte_offset.wrapping_add(1) & 0x7F;
                        self.shift_reg = self.edid[usize::from(self.byte_offset)];
                        self.bit_idx = 0;
                        self.slave_sda_low = (self.shift_reg & 0x80) == 0;
                        self.i2c_state = I2cState::SendByte;
                    } else {
                        self.slave_sda_low = false;
                        self.i2c_state = I2cState::Idle;
                    }
                }
                I2cState::Idle => {
                    self.slave_sda_low = false;
                }
            }
        }

        self.prev_scl = scl;
        self.prev_sda = sda && !self.slave_sda_low;
    }

    /// Advances the `VSync`-clocked `DDC1` serial stream by one bit when `DDC1` mode is active.
    pub fn on_vsync(&mut self) {
        if !self.ddc1_active || !self.preset.has_ddc() || self.i2c_state != I2cState::Idle {
            return;
        }
        let byte_idx = (self.ddc1_bit_pos / 9) as usize;
        let bit_in_slot = (self.ddc1_bit_pos % 9) as u8;
        let bit_high = if bit_in_slot < 8 {
            let byte = self.edid[byte_idx & 0x7F];
            ((byte >> (7 - bit_in_slot)) & 1) != 0
        } else {
            // 9th null/ACK bit is high per VESA DDC1.
            true
        };
        self.ddc1_sda_low = !bit_high;
        self.ddc1_bit_pos = (self.ddc1_bit_pos + 1) % (128 * 9);
    }

    /// Returns the observed 3-bit sense/DDC pin state `{SENSE2/SDA, SENSE1/SCL, SENSE0}` (bits `2:0`)
    /// given host output direction bits `dir_mask` (`1` = output, `0` = input) and output data
    /// bits `data_mask`.
    pub fn read_sense_pins(&self, dir_mask: u8, data_mask: u8) -> u8 {
        let driven_low = dir_mask & !data_mask & 0x07;
        let mut pins = self.preset.sense_pins(driven_low);
        if self.preset.has_ddc() && (self.slave_sda_low || (self.ddc1_active && self.ddc1_sda_low))
        {
            // Bit 2 is SENSE2 / DDC SDA.
            pins &= !0x04;
        }
        pins
    }

    /// Reads one EDID byte for hardware `I2C` engines (`I2C_CNTL_0`/`I2C_CNTL_1`), advancing the
    /// internal byte pointer, or returns `None` if no DDC monitor is attached.
    pub fn read_edid_byte_at(&mut self, offset: u8) -> Option<u8> {
        if !self.preset.has_ddc() {
            return None;
        }
        self.ddc1_active = false;
        self.ddc1_sda_low = false;
        let idx = offset & 0x7F;
        self.byte_offset = idx.wrapping_add(1) & 0x7F;
        Some(self.edid[usize::from(idx)])
    }
}

impl Snapshotable for DdcMonitor {
    fn snapshot_id(&self) -> &'static str {
        "video.ddc-monitor"
    }

    fn snapshot_version(&self) -> u32 {
        1
    }

    fn save_state(&self, writer: &mut dyn SnapshotWriter) -> SnapshotResult<()> {
        writer.write_u8(self.preset.snapshot_tag())?;
        writer.write_bool(self.prev_scl)?;
        writer.write_bool(self.prev_sda)?;
        writer.write_u8(self.i2c_state.to_u8())?;
        writer.write_bool(self.is_read)?;
        writer.write_bool(self.master_acked)?;
        writer.write_u8(self.byte_offset)?;
        writer.write_u8(self.shift_reg)?;
        writer.write_u8(self.bit_idx)?;
        writer.write_bool(self.slave_sda_low)?;
        writer.write_bool(self.ddc1_active)?;
        writer.write_u16(self.ddc1_bit_pos)?;
        writer.write_bool(self.ddc1_sda_low)?;
        Ok(())
    }

    fn load_state(&mut self, version: u32, reader: &mut dyn SnapshotReader) -> SnapshotResult<()> {
        if version != self.snapshot_version() {
            return Err(SnapshotError::VersionMismatch {
                id: self.snapshot_id(),
                found: version,
                expected: self.snapshot_version(),
            });
        }
        let tag = reader.read_u8()?;
        let preset = MonitorPreset::from_snapshot_tag(tag)
            .ok_or(SnapshotError::CorruptData("invalid monitor preset tag"))?;
        self.preset = preset;
        self.edid = preset.build_edid();
        self.prev_scl = reader.read_bool()?;
        self.prev_sda = reader.read_bool()?;
        let st_raw = reader.read_u8()?;
        self.i2c_state =
            I2cState::from_u8(st_raw).ok_or(SnapshotError::CorruptData("invalid DDC I2C state"))?;
        self.is_read = reader.read_bool()?;
        self.master_acked = reader.read_bool()?;
        self.byte_offset = reader.read_u8()?;
        self.shift_reg = reader.read_u8()?;
        self.bit_idx = reader.read_u8()?;
        self.slave_sda_low = reader.read_bool()?;
        self.ddc1_active = reader.read_bool()?;
        self.ddc1_bit_pos = reader.read_u16()?;
        self.ddc1_sda_low = reader.read_bool()?;
        Ok(())
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn probe_extended_sense(preset: MonitorPreset) -> (u8, u8) {
        let m = DdcMonitor::new(preset);
        let std_code = m.read_sense_pins(0x00, 0x07);
        let p1 = m.read_sense_pins(0x04, 0x00) & 0x03; // S2 low -> {S1, S0}
        let r2 = m.read_sense_pins(0x02, 0x00); // S1 low -> {S2, S0}
        let p2 = ((r2 & 0x04) >> 1) | (r2 & 0x01);
        let p3 = (m.read_sense_pins(0x01, 0x00) >> 1) & 0x03; // S0 low -> {S2, S1}
        let ext_code = (p1 << 4) | (p2 << 2) | p3;
        (std_code, ext_code)
    }

    fn i2c_write_byte(mon: &mut DdcMonitor, byte: u8) -> bool {
        for bit in (0..8).rev() {
            let sda = ((byte >> bit) & 1) != 0;
            mon.update_i2c_lines(false, sda);
            mon.update_i2c_lines(true, sda);
            mon.update_i2c_lines(false, sda);
        }
        // Release SDA and clock ACK bit.
        mon.update_i2c_lines(false, true);
        mon.update_i2c_lines(true, true);
        let acked = (mon.read_sense_pins(0x02, 0x02) & 0x04) == 0;
        mon.update_i2c_lines(false, true);
        acked
    }

    fn i2c_read_byte(mon: &mut DdcMonitor, send_ack: bool) -> u8 {
        let mut val = 0u8;
        for _ in 0..8 {
            mon.update_i2c_lines(false, true);
            mon.update_i2c_lines(true, true);
            let bit = u8::from((mon.read_sense_pins(0x02, 0x02) & 0x04) != 0);
            val = (val << 1) | bit;
            mon.update_i2c_lines(false, true);
        }
        let ack_sda = !send_ack;
        mon.update_i2c_lines(false, ack_sda);
        mon.update_i2c_lines(true, ack_sda);
        mon.update_i2c_lines(false, ack_sda);
        mon.update_i2c_lines(false, true);
        val
    }

    #[test]
    fn apple_sense_matrix_matches_classic_monitor_codes() {
        assert_eq!(probe_extended_sense(MonitorPreset::DdcMultisync), (7, 0x3F));
        assert_eq!(probe_extended_sense(MonitorPreset::AppleMs20), (6, 0x23));
        assert_eq!(probe_extended_sense(MonitorPreset::AppleMs17), (6, 0x0B));
        assert_eq!(probe_extended_sense(MonitorPreset::Apple13Rgb), (6, 0x2B));
        assert_eq!(probe_extended_sense(MonitorPreset::VgaMultisync), (7, 0x17));
        assert_eq!(probe_extended_sense(MonitorPreset::None), (7, 0x3F));
        assert!(MonitorPreset::DdcMultisync.dac_load_connected());
        assert!(!MonitorPreset::None.dac_load_connected());
    }

    #[test]
    fn ddc2b_i2c_bitbang_reads_valid_128_byte_edid_and_nacks_other_addresses() {
        let mut mon = DdcMonitor::new(MonitorPreset::DdcMultisync);

        // Start -> write 0xA0 (0x50 W) -> write offset 0x00 -> Stop.
        mon.update_i2c_lines(true, true);
        mon.update_i2c_lines(true, false); // START
        mon.update_i2c_lines(false, false);
        assert!(i2c_write_byte(&mut mon, 0xA0));
        assert!(i2c_write_byte(&mut mon, 0x00));
        mon.update_i2c_lines(false, false);
        mon.update_i2c_lines(true, false);
        mon.update_i2c_lines(true, true); // STOP

        // Start -> write 0xA1 (0x50 R) -> read 128 bytes -> Stop.
        mon.update_i2c_lines(true, false); // START
        mon.update_i2c_lines(false, false);
        assert!(i2c_write_byte(&mut mon, 0xA1));
        let mut buf = [0u8; 128];
        for (i, slot) in buf.iter_mut().enumerate() {
            *slot = i2c_read_byte(&mut mon, i + 1 < 128);
        }
        mon.update_i2c_lines(false, false);
        mon.update_i2c_lines(true, false);
        mon.update_i2c_lines(true, true); // STOP

        assert_eq!(
            &buf[0..8],
            &[0x00, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0x00]
        );
        assert_eq!(buf[18], 1);
        assert_eq!(buf[19], 3);
        let checksum = buf.iter().fold(0u8, |acc, &b| acc.wrapping_add(b));
        assert_eq!(checksum, 0);
        assert_eq!(&buf, mon.edid());

        // Non-EDID address (0x6E) must NACK.
        mon.update_i2c_lines(true, false); // START
        mon.update_i2c_lines(false, false);
        assert!(!i2c_write_byte(&mut mon, 0x6E));
    }

    #[test]
    fn ddc1_vsync_streams_edid_bits_and_disarms_on_scl_low() {
        let mut mon = DdcMonitor::new(MonitorPreset::DdcMultisync);
        // First EDID byte is 0x00 (all 8 bits low) followed by 9th ACK bit high; second byte is 0xFF.
        let mut first_byte = 0u8;
        for _ in 0..8 {
            mon.on_vsync();
            let bit = u8::from((mon.read_sense_pins(0x00, 0x07) & 0x04) != 0);
            first_byte = (first_byte << 1) | bit;
        }
        assert_eq!(first_byte, 0x00);
        mon.on_vsync(); // 9th bit = high
        assert_ne!(mon.read_sense_pins(0x00, 0x07) & 0x04, 0);

        let mut second_byte = 0u8;
        for _ in 0..8 {
            mon.on_vsync();
            let bit = u8::from((mon.read_sense_pins(0x00, 0x07) & 0x04) != 0);
            second_byte = (second_byte << 1) | bit;
        }
        assert_eq!(second_byte, 0xFF);

        // Pulling SCL low switches out of DDC1 mode.
        mon.update_i2c_lines(false, true);
        mon.update_i2c_lines(true, true);
        mon.on_vsync();
        assert_ne!(mon.read_sense_pins(0x00, 0x07) & 0x04, 0);
    }
}
