//! Object-safe state snapshot contracts.
//!
//! Concrete wire framing, compression, and integrity checks live in the VMM layer
//! rather than here.

use core::fmt;
use std::error::Error;

#[derive(Debug, Clone, PartialEq, Eq)]
pub enum SnapshotError {
    UnexpectedEof,
    VersionMismatch {
        id: &'static str,
        expected: u32,
        found: u32,
    },
    CorruptData(&'static str),
}

impl fmt::Display for SnapshotError {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        match self {
            Self::UnexpectedEof => f.write_str("unexpected end of snapshot stream"),
            Self::VersionMismatch {
                id,
                expected,
                found,
            } => write!(
                f,
                "snapshot version mismatch for '{id}': expected {expected}, found {found}"
            ),
            Self::CorruptData(reason) => write!(f, "corrupt snapshot data: {reason}"),
        }
    }
}

impl Error for SnapshotError {}

pub type SnapshotResult<T> = Result<T, SnapshotError>;

/// Sequential primitive writer implemented by the VMM snapshot encoder.
pub trait SnapshotWriter {
    fn write_bool(&mut self, val: bool) -> SnapshotResult<()>;
    fn write_u8(&mut self, val: u8) -> SnapshotResult<()>;
    fn write_u16(&mut self, val: u16) -> SnapshotResult<()>;
    fn write_u32(&mut self, val: u32) -> SnapshotResult<()>;
    fn write_u64(&mut self, val: u64) -> SnapshotResult<()>;
    fn write_i64(&mut self, val: i64) -> SnapshotResult<()>;
    fn write_bytes(&mut self, data: &[u8]) -> SnapshotResult<()>;
}

/// Sequential primitive reader implemented by the VMM snapshot decoder.
pub trait SnapshotReader {
    fn read_bool(&mut self) -> SnapshotResult<bool>;
    fn read_u8(&mut self) -> SnapshotResult<u8>;
    fn read_u16(&mut self) -> SnapshotResult<u16>;
    fn read_u32(&mut self) -> SnapshotResult<u32>;
    fn read_u64(&mut self) -> SnapshotResult<u64>;
    fn read_i64(&mut self) -> SnapshotResult<i64>;
    fn read_exact(&mut self, dst: &mut [u8]) -> SnapshotResult<()>;
    fn read_bytes(&mut self) -> SnapshotResult<Vec<u8>>;
}

/// Component capable of saving and restoring its deterministic hardware state.
pub trait Snapshotable {
    /// Stable identifier written into snapshot headers; must not change across refactors.
    fn snapshot_id(&self) -> &'static str;

    /// Schema version emitted by [`Self::save_state`].
    fn snapshot_version(&self) -> u32 {
        1
    }

    fn save_state(&self, writer: &mut dyn SnapshotWriter) -> SnapshotResult<()>;

    /// Restores state encoded with schema `version`, allowing forward migration of
    /// older snapshots.
    fn load_state(&mut self, version: u32, reader: &mut dyn SnapshotReader) -> SnapshotResult<()>;
}

#[cfg(test)]
mod tests {
    use super::*;

    struct MemBuf {
        data: Vec<u8>,
        pos: usize,
    }

    impl MemBuf {
        fn new() -> Self {
            Self {
                data: Vec::new(),
                pos: 0,
            }
        }
    }

    impl SnapshotWriter for MemBuf {
        fn write_bool(&mut self, val: bool) -> SnapshotResult<()> {
            self.write_u8(u8::from(val))
        }

        fn write_u8(&mut self, val: u8) -> SnapshotResult<()> {
            self.data.push(val);
            Ok(())
        }

        fn write_u16(&mut self, val: u16) -> SnapshotResult<()> {
            self.data.extend_from_slice(&val.to_le_bytes());
            Ok(())
        }

        fn write_u32(&mut self, val: u32) -> SnapshotResult<()> {
            self.data.extend_from_slice(&val.to_le_bytes());
            Ok(())
        }

        fn write_u64(&mut self, val: u64) -> SnapshotResult<()> {
            self.data.extend_from_slice(&val.to_le_bytes());
            Ok(())
        }

        fn write_i64(&mut self, val: i64) -> SnapshotResult<()> {
            self.data.extend_from_slice(&val.to_le_bytes());
            Ok(())
        }

        fn write_bytes(&mut self, data: &[u8]) -> SnapshotResult<()> {
            self.write_u32(data.len() as u32)?;
            self.data.extend_from_slice(data);
            Ok(())
        }
    }

    impl SnapshotReader for MemBuf {
        fn read_bool(&mut self) -> SnapshotResult<bool> {
            match self.read_u8()? {
                0 => Ok(false),
                1 => Ok(true),
                _ => Err(SnapshotError::CorruptData("invalid bool")),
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
            let mut out = vec![0u8; len];
            self.read_exact(&mut out)?;
            Ok(out)
        }
    }

    struct SampleDevice {
        enabled: bool,
        reg: u32,
        fifo: Vec<u8>,
    }

    impl Snapshotable for SampleDevice {
        fn snapshot_id(&self) -> &'static str {
            "test.sample"
        }

        fn save_state(&self, writer: &mut dyn SnapshotWriter) -> SnapshotResult<()> {
            writer.write_bool(self.enabled)?;
            writer.write_u32(self.reg)?;
            writer.write_bytes(&self.fifo)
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
            self.enabled = reader.read_bool()?;
            self.reg = reader.read_u32()?;
            self.fifo = reader.read_bytes()?;
            Ok(())
        }
    }

    #[test]
    fn snapshot_roundtrip_via_trait_objects() {
        let src: Box<dyn Snapshotable> = Box::new(SampleDevice {
            enabled: true,
            reg: 0xCAFE_BABE,
            fifo: vec![1, 2, 3, 4],
        });
        let mut buf = MemBuf::new();
        src.save_state(&mut buf).unwrap();

        let mut dst = SampleDevice {
            enabled: false,
            reg: 0,
            fifo: Vec::new(),
        };
        let dst_obj: &mut dyn Snapshotable = &mut dst;
        dst_obj.load_state(1, &mut buf).unwrap();
        assert!(dst.enabled);
        assert_eq!(dst.reg, 0xCAFE_BABE);
        assert_eq!(dst.fifo, vec![1, 2, 3, 4]);

        let err = dst.load_state(2, &mut buf).unwrap_err();
        assert_eq!(
            err,
            SnapshotError::VersionMismatch {
                id: "test.sample",
                expected: 1,
                found: 2,
            }
        );
    }
}
