//! Host raw disk and optical disc image storage backend ([`RawFileBackend`]) and sparse image creation.
//!
//! Uses OS-level advisory/mandatory file locks (`File::try_lock` / `File::try_lock_shared`) so
//! writable disk images cannot be corrupted by concurrent VM instances, while read-only optical
//! images can be safely shared across multiple VMs.

use std::error::Error;
use std::fmt;
use std::fs::{File, OpenOptions, TryLockError};
use std::io::{Read, Seek, SeekFrom, Write};
use std::path::{Path, PathBuf};

use rustyppc_devices::storage::{BlockBackend, BlockError, BlockResult};

/// Failure returned when opening, locking, or creating a host raw storage image.
#[derive(Debug, Clone, PartialEq, Eq)]
pub enum StorageError {
    /// Requested logical sector size or image size is invalid.
    InvalidGeometry(String),
    /// Image is currently locked by another VM instance or host process.
    Locked(PathBuf),
    /// Host filesystem operation failed.
    Io { path: PathBuf, message: String },
}

impl fmt::Display for StorageError {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        match self {
            Self::InvalidGeometry(reason) => write!(f, "invalid storage geometry: {reason}"),
            Self::Locked(path) => write!(
                f,
                "storage image '{}' is already in use by another VM",
                path.display()
            ),
            Self::Io { path, message } => {
                write!(f, "storage I/O error on '{}': {message}", path.display())
            }
        }
    }
}

impl Error for StorageError {}

/// Host-file-backed [`BlockBackend`] for raw `.img`, `.iso`, uncompressed `.dmg`, and `.toast` files.
///
/// Holds an exclusive OS file lock when opened read-write, or a shared lock when opened read-only;
/// the lock is released automatically when this backend is dropped.
pub struct RawFileBackend {
    file: File,
    size_bytes: u64,
    sector_size: u32,
    read_only: bool,
}

impl RawFileBackend {
    /// Opens an existing host raw image with OS-level cross-VM locking.
    pub fn open(
        path: impl AsRef<Path>,
        sector_size: u32,
        read_only: bool,
    ) -> Result<Self, StorageError> {
        if sector_size == 0 {
            return Err(StorageError::InvalidGeometry(
                "sector_size must be non-zero".to_string(),
            ));
        }
        let path_ref = path.as_ref();
        let file = OpenOptions::new()
            .read(true)
            .write(!read_only)
            .open(path_ref)
            .map_err(|e| io_err(path_ref, e))?;

        let lock_res = if read_only {
            file.try_lock_shared()
        } else {
            file.try_lock()
        };
        if let Err(err) = lock_res {
            return Err(match err {
                TryLockError::WouldBlock => StorageError::Locked(path_ref.to_path_buf()),
                TryLockError::Error(e) => io_err(path_ref, e),
            });
        }

        let size_bytes = file.metadata().map_err(|e| io_err(path_ref, e))?.len();

        Ok(Self {
            file,
            size_bytes,
            sector_size,
            read_only,
        })
    }

    fn check_bounds(&self, offset: u64, len: usize) -> BlockResult<()> {
        let end = offset
            .checked_add(len as u64)
            .ok_or(BlockError::OutOfBounds)?;
        if end > self.size_bytes {
            return Err(BlockError::OutOfBounds);
        }
        Ok(())
    }
}

impl BlockBackend for RawFileBackend {
    fn size_bytes(&self) -> u64 {
        self.size_bytes
    }

    fn sector_size(&self) -> u32 {
        self.sector_size
    }

    fn is_read_only(&self) -> bool {
        self.read_only
    }

    fn read_at(&mut self, offset: u64, dst: &mut [u8]) -> BlockResult<()> {
        self.check_bounds(offset, dst.len())?;
        if dst.is_empty() {
            return Ok(());
        }
        self.file
            .seek(SeekFrom::Start(offset))
            .map_err(|_| BlockError::Io)?;
        self.file.read_exact(dst).map_err(|_| BlockError::Io)
    }

    fn write_at(&mut self, offset: u64, src: &[u8]) -> BlockResult<()> {
        if self.read_only {
            return Err(BlockError::ReadOnly);
        }
        self.check_bounds(offset, src.len())?;
        if src.is_empty() {
            return Ok(());
        }
        self.file
            .seek(SeekFrom::Start(offset))
            .map_err(|_| BlockError::Io)?;
        self.file.write_all(src).map_err(|_| BlockError::Io)
    }

    fn flush(&mut self) -> BlockResult<()> {
        if self.read_only {
            return Ok(());
        }
        self.file.sync_data().map_err(|_| BlockError::Io)
    }
}

impl Drop for RawFileBackend {
    fn drop(&mut self) {
        if !self.read_only {
            let _ = self.file.sync_data();
        }
    }
}

/// Creates a new zero-filled raw disk image of `size_bytes` bytes (using sparse allocation where supported).
///
/// Fails if `path` already exists or `size_bytes` is zero or not a multiple of 512 bytes.
pub fn create_raw_disk_image(path: impl AsRef<Path>, size_bytes: u64) -> Result<(), StorageError> {
    if size_bytes == 0 || !size_bytes.is_multiple_of(512) {
        return Err(StorageError::InvalidGeometry(format!(
            "disk image size {size_bytes} must be a non-zero multiple of 512 bytes"
        )));
    }
    let path_ref = path.as_ref();
    if let Some(parent) = path_ref.parent()
        && !parent.as_os_str().is_empty()
    {
        std::fs::create_dir_all(parent).map_err(|e| io_err(path_ref, e))?;
    }

    // Create exclusively so existing disk images are never silently overwritten.
    {
        let _created = OpenOptions::new()
            .write(true)
            .create_new(true)
            .open(path_ref)
            .map_err(|e| io_err(path_ref, e))?;
    }

    enable_sparse_best_effort(path_ref);

    let init = (|| -> std::io::Result<()> {
        let file = OpenOptions::new().write(true).open(path_ref)?;
        file.set_len(size_bytes)?;
        file.sync_all()
    })();
    if let Err(err) = init {
        let _ = std::fs::remove_file(path_ref);
        return Err(io_err(path_ref, err));
    }
    Ok(())
}

/// Creates a new zero-filled 1.44 MB (`1_474_560`-byte) raw MFM floppy disk image.
///
/// Fails if `path` already exists.
pub fn create_raw_floppy_image(path: impl AsRef<Path>) -> Result<(), StorageError> {
    create_raw_disk_image(path, rustyppc_devices::storage::swim3::FLOPPY_HD_SIZE_BYTES)
}

fn io_err(path: &Path, err: std::io::Error) -> StorageError {
    StorageError::Io {
        path: path.to_path_buf(),
        message: err.to_string(),
    }
}

#[cfg(windows)]
fn enable_sparse_best_effort(path: &Path) {
    use std::os::windows::process::CommandExt;
    use std::process::Command;

    const CREATE_NO_WINDOW: u32 = 0x0800_0000;
    let _ = Command::new("fsutil")
        .arg("sparse")
        .arg("setflag")
        .arg(path)
        .creation_flags(CREATE_NO_WINDOW)
        .output();
}

#[cfg(not(windows))]
fn enable_sparse_best_effort(_path: &Path) {}

#[cfg(test)]
mod tests {
    use super::*;
    use std::sync::atomic::{AtomicU64, Ordering};

    static NEXT_TMP_ID: AtomicU64 = AtomicU64::new(1);

    fn temp_image_path(name: &str) -> PathBuf {
        let id = NEXT_TMP_ID.fetch_add(1, Ordering::Relaxed);
        std::env::temp_dir().join(format!(
            "rustyppc_vmm_storage_{}_{}_{}.img",
            std::process::id(),
            id,
            name
        ))
    }

    #[test]
    fn create_rw_roundtrip_and_cross_vm_file_locks() {
        let path = temp_image_path("locks");
        let _ = std::fs::remove_file(&path);

        // Rejects misaligned size and creates valid sparse image.
        assert!(matches!(
            create_raw_disk_image(&path, 100),
            Err(StorageError::InvalidGeometry(_))
        ));
        create_raw_disk_image(&path, 8 * 512).unwrap();
        // Refuses to clobber existing image.
        assert!(create_raw_disk_image(&path, 8 * 512).is_err());

        {
            let mut rw = RawFileBackend::open(&path, 512, false).unwrap();
            assert_eq!(rw.size_bytes(), 8 * 512);
            assert!(!rw.is_read_only());

            // Second RW or RO open must be rejected while RW lock is held.
            assert!(matches!(
                RawFileBackend::open(&path, 512, false),
                Err(StorageError::Locked(_))
            ));
            assert!(matches!(
                RawFileBackend::open(&path, 512, true),
                Err(StorageError::Locked(_))
            ));

            let sector = vec![0xA5u8; 512];
            rw.write_at(1024, &sector).unwrap();
            rw.flush().unwrap();
            let mut read_back = vec![0u8; 512];
            rw.read_at(1024, &mut read_back).unwrap();
            assert_eq!(read_back, sector);
            assert_eq!(
                rw.read_at(8 * 512, &mut read_back),
                Err(BlockError::OutOfBounds)
            );
        }

        // After RW backend drops, multiple RO opens share the image cleanly while RW is blocked.
        let mut ro1 = RawFileBackend::open(&path, 512, true).unwrap();
        let ro2 = RawFileBackend::open(&path, 512, true).unwrap();
        assert!(matches!(
            RawFileBackend::open(&path, 512, false),
            Err(StorageError::Locked(_))
        ));
        assert_eq!(ro1.write_at(0, &[0u8; 4]), Err(BlockError::ReadOnly));
        let mut check = [0u8; 4];
        ro1.read_at(1024, &mut check).unwrap();
        assert_eq!(check, [0xA5; 4]);
        drop(ro1);
        drop(ro2);

        // Once all RO locks drop, RW open succeeds again.
        let rw_again = RawFileBackend::open(&path, 512, false).unwrap();
        drop(rw_again);
        let _ = std::fs::remove_file(&path);
    }
}
