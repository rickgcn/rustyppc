//! Versioned binary snapshot wire codec (`RPS1`) with IEEE CRC32 integrity verification.
//!
//! Frame layout (all header integers little-endian):
//! - `0..4`: magic bytes `b"RPS1"`
//! - `4..8`: feature flags (`u32`, currently `0`; reserved for future compression)
//! - `8..12`: IEEE CRC32 over bytes `12..`
//! - `12..`: `machine_id` (length-prefixed UTF-8), `root_id` (length-prefixed UTF-8),
//!   `root_version` (`u32`), followed by [`rustyppc_core::snapshot::Snapshotable::save_state`] data.

use rustyppc_core::snapshot::{SnapshotError, SnapshotReader, SnapshotResult, SnapshotWriter};
use rustyppc_machine::machine::Machine;

use crate::error::VmmError;

/// Four-byte magic prefix identifying a `RustyPPC` binary snapshot frame.
pub const SNAPSHOT_MAGIC: [u8; 4] = *b"RPS1";

const HEADER_PREFIX_LEN: usize = 12;

/// Self-contained in-memory binary snapshot produced by [`encode_machine`].
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct SnapshotBlob {
    pub machine_id: String,
    pub root_id: String,
    pub root_version: u32,
    pub bytes: Vec<u8>,
}

impl SnapshotBlob {
    /// Parses and validates raw `RPS1` wire bytes (magic, flags, CRC32, and header metadata).
    pub fn from_bytes(bytes: Vec<u8>) -> Result<Self, VmmError> {
        let (machine_id, root_id, root_version, _) = parse_header(&bytes)?;
        Ok(Self {
            machine_id,
            root_id,
            root_version,
            bytes,
        })
    }
}

/// In-memory little-endian [`SnapshotWriter`] implementation.
#[derive(Debug, Default)]
pub struct MemorySnapshotWriter {
    buf: Vec<u8>,
}

impl MemorySnapshotWriter {
    pub fn new() -> Self {
        Self::default()
    }

    pub fn into_bytes(self) -> Vec<u8> {
        self.buf
    }

    pub fn as_slice(&self) -> &[u8] {
        &self.buf
    }
}

impl SnapshotWriter for MemorySnapshotWriter {
    fn write_bool(&mut self, val: bool) -> SnapshotResult<()> {
        self.write_u8(u8::from(val))
    }

    fn write_u8(&mut self, val: u8) -> SnapshotResult<()> {
        self.buf.push(val);
        Ok(())
    }

    fn write_u16(&mut self, val: u16) -> SnapshotResult<()> {
        self.buf.extend_from_slice(&val.to_le_bytes());
        Ok(())
    }

    fn write_u32(&mut self, val: u32) -> SnapshotResult<()> {
        self.buf.extend_from_slice(&val.to_le_bytes());
        Ok(())
    }

    fn write_u64(&mut self, val: u64) -> SnapshotResult<()> {
        self.buf.extend_from_slice(&val.to_le_bytes());
        Ok(())
    }

    fn write_i64(&mut self, val: i64) -> SnapshotResult<()> {
        self.buf.extend_from_slice(&val.to_le_bytes());
        Ok(())
    }

    fn write_bytes(&mut self, data: &[u8]) -> SnapshotResult<()> {
        let len = u32::try_from(data.len())
            .map_err(|_| SnapshotError::CorruptData("byte slice exceeds u32 length"))?;
        self.write_u32(len)?;
        self.buf.extend_from_slice(data);
        Ok(())
    }
}

/// In-memory little-endian [`SnapshotReader`] over an immutable byte slice.
#[derive(Debug)]
pub struct MemorySnapshotReader<'a> {
    data: &'a [u8],
    pos: usize,
}

impl<'a> MemorySnapshotReader<'a> {
    pub fn new(data: &'a [u8]) -> Self {
        Self { data, pos: 0 }
    }

    pub fn remaining(&self) -> usize {
        self.data.len().saturating_sub(self.pos)
    }

    pub fn is_exhausted(&self) -> bool {
        self.pos == self.data.len()
    }
}

impl SnapshotReader for MemorySnapshotReader<'_> {
    fn read_bool(&mut self) -> SnapshotResult<bool> {
        match self.read_u8()? {
            0 => Ok(false),
            1 => Ok(true),
            _ => Err(SnapshotError::CorruptData("invalid bool byte")),
        }
    }

    fn read_u8(&mut self) -> SnapshotResult<u8> {
        let mut b = [0u8; 1];
        self.read_exact(&mut b)?;
        Ok(b[0])
    }

    fn read_u16(&mut self) -> SnapshotResult<u16> {
        let mut b = [0u8; 2];
        self.read_exact(&mut b)?;
        Ok(u16::from_le_bytes(b))
    }

    fn read_u32(&mut self) -> SnapshotResult<u32> {
        let mut b = [0u8; 4];
        self.read_exact(&mut b)?;
        Ok(u32::from_le_bytes(b))
    }

    fn read_u64(&mut self) -> SnapshotResult<u64> {
        let mut b = [0u8; 8];
        self.read_exact(&mut b)?;
        Ok(u64::from_le_bytes(b))
    }

    fn read_i64(&mut self) -> SnapshotResult<i64> {
        let mut b = [0u8; 8];
        self.read_exact(&mut b)?;
        Ok(i64::from_le_bytes(b))
    }

    fn read_exact(&mut self, dst: &mut [u8]) -> SnapshotResult<()> {
        let end = self
            .pos
            .checked_add(dst.len())
            .ok_or(SnapshotError::UnexpectedEof)?;
        let slice = self
            .data
            .get(self.pos..end)
            .ok_or(SnapshotError::UnexpectedEof)?;
        dst.copy_from_slice(slice);
        self.pos = end;
        Ok(())
    }

    fn read_bytes(&mut self) -> SnapshotResult<Vec<u8>> {
        let len = self.read_u32()? as usize;
        let end = self
            .pos
            .checked_add(len)
            .ok_or(SnapshotError::UnexpectedEof)?;
        let slice = self
            .data
            .get(self.pos..end)
            .ok_or(SnapshotError::UnexpectedEof)?;
        self.pos = end;
        Ok(slice.to_vec())
    }
}

/// Serializes `machine` into a verified `RPS1` [`SnapshotBlob`].
pub fn encode_machine(machine: &dyn Machine) -> Result<SnapshotBlob, VmmError> {
    let machine_id = machine.machine_id().0;
    let root_id = machine.snapshot_id();
    let root_version = machine.snapshot_version();

    let mut payload = MemorySnapshotWriter::new();
    payload.write_bytes(machine_id.as_bytes())?;
    payload.write_bytes(root_id.as_bytes())?;
    payload.write_u32(root_version)?;
    machine.save_state(&mut payload)?;

    let payload_bytes = payload.into_bytes();
    let checksum = crc32(&payload_bytes);

    let mut bytes = Vec::with_capacity(HEADER_PREFIX_LEN + payload_bytes.len());
    bytes.extend_from_slice(&SNAPSHOT_MAGIC);
    bytes.extend_from_slice(&0u32.to_le_bytes()); // flags = 0
    bytes.extend_from_slice(&checksum.to_le_bytes());
    bytes.extend_from_slice(&payload_bytes);

    Ok(SnapshotBlob {
        machine_id: machine_id.to_owned(),
        root_id: root_id.to_owned(),
        root_version,
        bytes,
    })
}

/// Restores `machine` from a [`SnapshotBlob`], validating magic, flags, CRC32, and target identity.
pub fn decode_machine(machine: &mut dyn Machine, blob: &SnapshotBlob) -> Result<(), VmmError> {
    decode_bytes(machine, &blob.bytes)
}

fn parse_header(raw: &[u8]) -> Result<(String, String, u32, MemorySnapshotReader<'_>), VmmError> {
    if raw.len() < HEADER_PREFIX_LEN {
        return Err(VmmError::CorruptSnapshot("snapshot shorter than header"));
    }
    if raw[0..4] != SNAPSHOT_MAGIC {
        return Err(VmmError::CorruptSnapshot("invalid snapshot magic"));
    }
    let flags = u32::from_le_bytes([raw[4], raw[5], raw[6], raw[7]]);
    if flags != 0 {
        return Err(VmmError::UnsupportedSnapshotFlags { flags });
    }
    let expected_crc = u32::from_le_bytes([raw[8], raw[9], raw[10], raw[11]]);
    let payload = &raw[HEADER_PREFIX_LEN..];
    let found_crc = crc32(payload);
    if found_crc != expected_crc {
        return Err(VmmError::SnapshotChecksumMismatch {
            expected: expected_crc,
            found: found_crc,
        });
    }

    let mut reader = MemorySnapshotReader::new(payload);
    let saved_machine_id = read_utf8(&mut reader, "invalid machine_id UTF-8")?;
    let saved_root_id = read_utf8(&mut reader, "invalid root_id UTF-8")?;
    let root_version = reader.read_u32()?;
    Ok((saved_machine_id, saved_root_id, root_version, reader))
}

/// Restores `machine` directly from raw `RPS1` wire bytes.
pub fn decode_bytes(machine: &mut dyn Machine, raw: &[u8]) -> Result<(), VmmError> {
    let (saved_machine_id, saved_root_id, root_version, mut reader) = parse_header(raw)?;
    let expected_machine_id = machine.machine_id().0;
    if saved_machine_id != expected_machine_id {
        return Err(VmmError::MachineMismatch {
            expected: expected_machine_id.to_owned(),
            found: saved_machine_id,
        });
    }

    let expected_root_id = machine.snapshot_id();
    if saved_root_id != expected_root_id {
        return Err(VmmError::RootIdMismatch {
            expected: expected_root_id.to_owned(),
            found: saved_root_id,
        });
    }

    machine.load_state(root_version, &mut reader)?;
    if !reader.is_exhausted() {
        return Err(VmmError::CorruptSnapshot(
            "trailing bytes after snapshot payload",
        ));
    }
    Ok(())
}

fn read_utf8(
    reader: &mut MemorySnapshotReader<'_>,
    err_msg: &'static str,
) -> Result<String, VmmError> {
    let raw = reader.read_bytes()?;
    String::from_utf8(raw).map_err(|_| VmmError::CorruptSnapshot(err_msg))
}

/// Computes standard IEEE 802.3 CRC32 (reflected polynomial `0xEDB8_8320`).
pub fn crc32(data: &[u8]) -> u32 {
    let mut crc = 0xFFFF_FFFFu32;
    for &byte in data {
        crc ^= u32::from(byte);
        for _ in 0..8 {
            let mask = (crc & 1).wrapping_neg();
            crc = (crc >> 1) ^ (0xEDB8_8320 & mask);
        }
    }
    !crc
}

#[cfg(test)]
mod tests {
    use rustyppc_core::irq::CpuId;
    use rustyppc_core::snapshot::Snapshotable;
    use rustyppc_core::time::VirtTime;
    use rustyppc_cpu::cpu::{Cpu, StepStatus};
    use rustyppc_cpu::ppc::{Ppc32Cpu, mpc750};
    use rustyppc_machine::catalog::machine::MachineId;
    use rustyppc_machine::machine::StepOutcome;
    use rustyppc_machine::runtime::address_space::AddressSpace;

    use super::*;

    struct TestMachine {
        id: MachineId,
        root_id: &'static str,
        reg: u64,
        cpu: Cpu,
        bus: AddressSpace,
    }

    impl TestMachine {
        fn new(id: &'static str, root_id: &'static str, reg: u64) -> Self {
            Self {
                id: MachineId(id),
                root_id,
                reg,
                cpu: Cpu::ppc32(Ppc32Cpu::new(CpuId(0), &mpc750::PROFILE, 0)),
                bus: AddressSpace::new(),
            }
        }
    }

    impl Snapshotable for TestMachine {
        fn snapshot_id(&self) -> &'static str {
            self.root_id
        }
        fn save_state(&self, writer: &mut dyn SnapshotWriter) -> SnapshotResult<()> {
            writer.write_u64(self.reg)
        }
        fn load_state(
            &mut self,
            version: u32,
            reader: &mut dyn SnapshotReader,
        ) -> SnapshotResult<()> {
            if version != self.snapshot_version() {
                return Err(SnapshotError::VersionMismatch {
                    id: self.snapshot_id(),
                    expected: self.snapshot_version(),
                    found: version,
                });
            }
            self.reg = reader.read_u64()?;
            Ok(())
        }
    }

    impl Machine for TestMachine {
        fn machine_id(&self) -> MachineId {
            self.id
        }
        fn now(&self) -> VirtTime {
            VirtTime::ZERO
        }
        fn next_wakeup(&self) -> Option<VirtTime> {
            None
        }
        fn cpu_ids(&self) -> Vec<CpuId> {
            vec![CpuId(0)]
        }
        fn cpu(&self, id: CpuId) -> Option<&Cpu> {
            (id == CpuId(0)).then_some(&self.cpu)
        }
        fn cpu_mut(&mut self, id: CpuId) -> Option<&mut Cpu> {
            (id == CpuId(0)).then_some(&mut self.cpu)
        }
        fn cpu_and_bus_mut(&mut self, id: CpuId) -> Option<(&Cpu, &mut AddressSpace)> {
            (id == CpuId(0)).then_some((&self.cpu, &mut self.bus))
        }
        fn step_one(&mut self) -> StepOutcome {
            StepOutcome {
                cpu: CpuId(0),
                status: StepStatus::Idle,
                power: None,
            }
        }
        fn advance_idle(&mut self, _target: VirtTime) {}
        fn reset(&mut self, _hard: bool) {}
    }

    #[test]
    fn crc32_matches_standard_ieee_check_vector() {
        assert_eq!(crc32(b"123456789"), 0xCBF4_3926);
    }

    #[test]
    fn encode_decode_roundtrip_and_integrity_checks() {
        let src = TestMachine::new("test.board-a", "test.root", 0xDEAD_BEEF_CAFE_BABE);
        let blob = encode_machine(&src).unwrap();

        let mut dst = TestMachine::new("test.board-a", "test.root", 0);
        decode_machine(&mut dst, &blob).unwrap();
        assert_eq!(dst.reg, 0xDEAD_BEEF_CAFE_BABE);

        // Wrong magic.
        let mut bad_magic = blob.bytes.clone();
        bad_magic[0] = b'X';
        assert_eq!(
            decode_bytes(&mut dst, &bad_magic),
            Err(VmmError::CorruptSnapshot("invalid snapshot magic"))
        );

        // Unsupported flags.
        let mut bad_flags = blob.bytes.clone();
        bad_flags[4] = 1;
        assert_eq!(
            decode_bytes(&mut dst, &bad_flags),
            Err(VmmError::UnsupportedSnapshotFlags { flags: 1 })
        );

        // Single-bit payload flip fails CRC32 before touching machine state.
        let mut flipped = blob.bytes.clone();
        let last = flipped.len() - 1;
        flipped[last] ^= 0x01;
        assert!(matches!(
            decode_bytes(&mut dst, &flipped),
            Err(VmmError::SnapshotChecksumMismatch { .. })
        ));
        assert_eq!(dst.reg, 0xDEAD_BEEF_CAFE_BABE);

        // Wrong target machine_id rejected.
        let mut other_board = TestMachine::new("test.board-b", "test.root", 0);
        assert_eq!(
            decode_machine(&mut other_board, &blob),
            Err(VmmError::MachineMismatch {
                expected: "test.board-b".into(),
                found: "test.board-a".into(),
            })
        );

        // Extra trailing byte with recomputed valid CRC32 is still rejected.
        let mut trailing = blob.bytes.clone();
        trailing.push(0xAA);
        let new_crc = crc32(&trailing[HEADER_PREFIX_LEN..]);
        trailing[8..12].copy_from_slice(&new_crc.to_le_bytes());
        assert_eq!(
            decode_bytes(&mut dst, &trailing),
            Err(VmmError::CorruptSnapshot(
                "trailing bytes after snapshot payload"
            ))
        );
    }
}
