//! Sandboxed read-only host filesystem view and stable file-handle table for `NFS` v2/v3.

use std::collections::HashMap;
use std::fs::{self, File, Metadata};
use std::io::{Read, Seek, SeekFrom};
use std::path::{Component, Path, PathBuf};
use std::time::{SystemTime, UNIX_EPOCH};

/// Default export path advertised in `MOUNT::EXPORT` and `BOOTP`/`DHCPv4` Option 17.
pub const DEFAULT_NFS_EXPORT_PATH: &str = "/export";

/// Fixed `NFSv2` / `MOUNTv1` file handle size (RFC 1094).
pub const NFS_V2_FH_LEN: usize = 32;
/// Compact `NFSv3` / `MOUNTv3` file handle size (RFC 1813, up to 64 bytes allowed).
pub const NFS_V3_FH_LEN: usize = 16;

const ROOT_HANDLE_ID: u64 = 1;
const FH_MAGIC: [u8; 4] = *b"RPFS";
const FH_GENERATION: u32 = 1;

/// Read-only `NFS` status codes shared by v2 and v3 (identical numeric values for these variants).
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
#[repr(u32)]
pub enum NfsStatus {
    Ok = 0,
    NoEnt = 2,
    Io = 5,
    Acces = 13,
    NotDir = 20,
    IsDir = 21,
    Inval = 22,
    Rofs = 30,
    Stale = 70,
}

/// File type classification for `NFS` v2/v3 attributes.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum VfsFileType {
    Regular,
    Directory,
    Symlink,
}

/// Synthesized POSIX attributes for one host filesystem object.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct VfsAttr {
    pub file_type: VfsFileType,
    pub mode: u32,
    pub nlink: u32,
    pub size: u64,
    pub fileid: u64,
    pub atime_sec: u32,
    pub atime_nsec: u32,
    pub mtime_sec: u32,
    pub mtime_nsec: u32,
    pub ctime_sec: u32,
    pub ctime_nsec: u32,
}

/// One entry returned by [`ReadOnlyVfs::read_dir`].
#[derive(Debug, Clone)]
pub struct VfsDirEntry {
    pub name: String,
    pub handle_id: u64,
    pub attr: VfsAttr,
}

/// Read-only host directory tree with monotonic 64-bit file handles and sandbox enforcement.
pub struct ReadOnlyVfs {
    root: PathBuf,
    canonical_root: Option<PathBuf>,
    export_path: String,
    id_to_rel: HashMap<u64, PathBuf>,
    rel_to_id: HashMap<PathBuf, u64>,
    next_id: u64,
}

impl ReadOnlyVfs {
    /// Creates a new sandboxed read-only view rooted at `root` and exported at `export_path`.
    pub fn new(root: PathBuf, export_path: String) -> Self {
        let canonical_root = fs::canonicalize(&root).ok();
        let normalized_export = normalize_export_path(&export_path);
        let mut id_to_rel = HashMap::new();
        let mut rel_to_id = HashMap::new();
        id_to_rel.insert(ROOT_HANDLE_ID, PathBuf::new());
        rel_to_id.insert(PathBuf::new(), ROOT_HANDLE_ID);
        Self {
            root,
            canonical_root,
            export_path: normalized_export,
            id_to_rel,
            rel_to_id,
            next_id: ROOT_HANDLE_ID + 1,
        }
    }

    /// Returns the normalized export path (for example `"/export"`).
    pub fn export_path(&self) -> &str {
        &self.export_path
    }

    /// Encodes `handle_id` into a fixed 32-byte `NFSv2` / `MOUNTv1` file handle.
    pub fn encode_fh_v2(handle_id: u64) -> [u8; NFS_V2_FH_LEN] {
        let mut fh = [0u8; NFS_V2_FH_LEN];
        fh[0..8].copy_from_slice(&handle_id.to_be_bytes());
        fh[8..12].copy_from_slice(&FH_GENERATION.to_be_bytes());
        fh[12..16].copy_from_slice(&FH_MAGIC);
        fh
    }

    /// Encodes `handle_id` into a 16-byte `NFSv3` / `MOUNTv3` file handle.
    pub fn encode_fh_v3(handle_id: u64) -> [u8; NFS_V3_FH_LEN] {
        let mut fh = [0u8; NFS_V3_FH_LEN];
        fh[0..8].copy_from_slice(&handle_id.to_be_bytes());
        fh[8..12].copy_from_slice(&FH_GENERATION.to_be_bytes());
        fh[12..16].copy_from_slice(&FH_MAGIC);
        fh
    }

    /// Decodes a v2 (32-byte) or v3 (16-byte) file handle and validates that it belongs to this VFS.
    pub fn decode_fh(&self, fh: &[u8]) -> Result<u64, NfsStatus> {
        if fh.len() < 16 || fh[12..16] != FH_MAGIC {
            return Err(NfsStatus::Stale);
        }
        let generation = u32::from_be_bytes([fh[8], fh[9], fh[10], fh[11]]);
        if generation != FH_GENERATION {
            return Err(NfsStatus::Stale);
        }
        let id = u64::from_be_bytes(fh[0..8].try_into().unwrap());
        if self.id_to_rel.contains_key(&id) {
            Ok(id)
        } else {
            Err(NfsStatus::Stale)
        }
    }

    /// Resolves a `MOUNT` export request path into a handle inside this VFS.
    pub fn resolve_mount(&mut self, requested: &str) -> Result<u64, NfsStatus> {
        let canonical_root = self.ensure_root().ok_or(NfsStatus::NoEnt)?;
        let norm_req = normalize_export_path(requested);
        if norm_req == self.export_path {
            return Ok(ROOT_HANDLE_ID);
        }

        // Allow mounting a subdirectory under the exported path (for example `/export/netbsd`).
        let sub = if self.export_path == "/" {
            norm_req.trim_start_matches('/')
        } else if let Some(rest) = norm_req.strip_prefix(&self.export_path) {
            rest.strip_prefix('/').ok_or(NfsStatus::Acces)?
        } else {
            return Err(NfsStatus::Acces);
        };

        let mut rel = PathBuf::new();
        for seg in sub.split('/') {
            if seg.is_empty() || seg == "." {
                continue;
            }
            if !is_safe_name(seg) {
                return Err(NfsStatus::Acces);
            }
            rel.push(seg);
        }
        let full = self.resolve_checked_path(&canonical_root, &rel)?;
        let meta = fs::metadata(&full).map_err(|_| NfsStatus::NoEnt)?;
        if !meta.is_dir() {
            return Err(NfsStatus::NotDir);
        }
        Ok(self.intern_handle(rel))
    }

    /// Reads attributes for `handle_id`.
    pub fn getattr(&mut self, handle_id: u64) -> Result<VfsAttr, NfsStatus> {
        let full = self.full_path(handle_id)?;
        let meta = fs::symlink_metadata(&full).map_err(|_| NfsStatus::Stale)?;
        Ok(metadata_to_attr(handle_id, &meta))
    }

    /// Looks up child `name` inside directory `dir_id`.
    pub fn lookup(&mut self, dir_id: u64, name: &str) -> Result<(u64, VfsAttr), NfsStatus> {
        let canonical_root = self.ensure_root().ok_or(NfsStatus::Stale)?;
        let dir_rel = self
            .id_to_rel
            .get(&dir_id)
            .cloned()
            .ok_or(NfsStatus::Stale)?;
        let dir_full = self.resolve_checked_path(&canonical_root, &dir_rel)?;
        let dir_meta = fs::metadata(&dir_full).map_err(|_| NfsStatus::Stale)?;
        if !dir_meta.is_dir() {
            return Err(NfsStatus::NotDir);
        }

        if name == "." {
            return Ok((dir_id, metadata_to_attr(dir_id, &dir_meta)));
        }
        if name == ".." {
            let parent_rel = dir_rel.parent().map(Path::to_path_buf).unwrap_or_default();
            let parent_id = self.intern_handle(parent_rel);
            let attr = self.getattr(parent_id)?;
            return Ok((parent_id, attr));
        }
        if !is_safe_name(name) {
            return Err(NfsStatus::NoEnt);
        }

        let child_rel = dir_rel.join(name);
        let child_full = canonical_root.join(&child_rel);
        let meta = fs::symlink_metadata(&child_full).map_err(|_| NfsStatus::NoEnt)?;
        if !meta.file_type().is_symlink() {
            // Verify non-symlink paths resolve strictly inside `canonical_root`.
            let canon = fs::canonicalize(&child_full).map_err(|_| NfsStatus::NoEnt)?;
            if !canon.starts_with(&canonical_root) {
                return Err(NfsStatus::Acces);
            }
        }
        let child_id = self.intern_handle(child_rel);
        Ok((child_id, metadata_to_attr(child_id, &meta)))
    }

    /// Reads the target string of a symlink handle.
    pub fn readlink(&mut self, handle_id: u64) -> Result<String, NfsStatus> {
        let full = self.full_path(handle_id)?;
        let meta = fs::symlink_metadata(&full).map_err(|_| NfsStatus::Stale)?;
        if !meta.file_type().is_symlink() {
            return Err(NfsStatus::Inval);
        }
        let target = fs::read_link(&full).map_err(|_| NfsStatus::Io)?;
        target
            .to_str()
            .map(|s| s.replace('\\', "/"))
            .ok_or(NfsStatus::Io)
    }

    /// Reads up to `count` bytes from regular file `handle_id` starting at `offset`.
    ///
    /// Returns `(bytes, eof, post_op_attr)`.
    pub fn read_file(
        &mut self,
        handle_id: u64,
        offset: u64,
        count: usize,
    ) -> Result<(Vec<u8>, bool, VfsAttr), NfsStatus> {
        let full = self.full_path(handle_id)?;
        let meta = fs::symlink_metadata(&full).map_err(|_| NfsStatus::Stale)?;
        if meta.is_dir() {
            return Err(NfsStatus::IsDir);
        }
        if !meta.is_file() {
            return Err(NfsStatus::Inval);
        }
        let file_size = meta.len();
        let attr = metadata_to_attr(handle_id, &meta);
        if offset >= file_size || count == 0 {
            return Ok((Vec::new(), offset >= file_size, attr));
        }

        let mut file = File::open(&full).map_err(|_| NfsStatus::Io)?;
        file.seek(SeekFrom::Start(offset))
            .map_err(|_| NfsStatus::Io)?;
        let want = count.min((file_size - offset) as usize);
        let mut buf = vec![0u8; want];
        let mut filled = 0;
        while filled < want {
            match file.read(&mut buf[filled..]) {
                Ok(0) => break,
                Ok(n) => filled += n,
                Err(err) if err.kind() == std::io::ErrorKind::Interrupted => continue,
                Err(_) => return Err(NfsStatus::Io),
            }
        }
        buf.truncate(filled);
        let eof = offset.saturating_add(filled as u64) >= file_size;
        Ok((buf, eof, attr))
    }

    /// Lists all entries inside directory `dir_id` in deterministic order (`"."`, `".."`, sorted names).
    pub fn read_dir(&mut self, dir_id: u64) -> Result<(VfsAttr, Vec<VfsDirEntry>), NfsStatus> {
        let canonical_root = self.ensure_root().ok_or(NfsStatus::Stale)?;
        let dir_rel = self
            .id_to_rel
            .get(&dir_id)
            .cloned()
            .ok_or(NfsStatus::Stale)?;
        let dir_full = self.resolve_checked_path(&canonical_root, &dir_rel)?;
        let dir_meta = fs::metadata(&dir_full).map_err(|_| NfsStatus::Stale)?;
        if !dir_meta.is_dir() {
            return Err(NfsStatus::NotDir);
        }
        let dir_attr = metadata_to_attr(dir_id, &dir_meta);

        let parent_rel = dir_rel.parent().map(Path::to_path_buf).unwrap_or_default();
        let parent_id = self.intern_handle(parent_rel);
        let parent_attr = self.getattr(parent_id).unwrap_or(dir_attr);

        let mut entries = vec![
            VfsDirEntry {
                name: ".".to_owned(),
                handle_id: dir_id,
                attr: dir_attr,
            },
            VfsDirEntry {
                name: "..".to_owned(),
                handle_id: parent_id,
                attr: parent_attr,
            },
        ];

        let mut children = Vec::new();
        let rd = fs::read_dir(&dir_full).map_err(|_| NfsStatus::Io)?;
        for entry in rd.flatten() {
            let Ok(name) = entry.file_name().into_string() else {
                continue;
            };
            if !is_safe_name(&name) {
                continue;
            }
            let Ok(meta) = entry.metadata() else {
                continue;
            };
            children.push((name, meta));
        }
        children.sort_by(|a, b| a.0.cmp(&b.0));

        for (name, meta) in children {
            let child_rel = dir_rel.join(&name);
            let child_id = self.intern_handle(child_rel);
            entries.push(VfsDirEntry {
                name,
                handle_id: child_id,
                attr: metadata_to_attr(child_id, &meta),
            });
        }

        Ok((dir_attr, entries))
    }

    fn ensure_root(&mut self) -> Option<PathBuf> {
        if self.canonical_root.is_none() {
            self.canonical_root = fs::canonicalize(&self.root).ok();
        }
        self.canonical_root.clone()
    }

    fn full_path(&mut self, handle_id: u64) -> Result<PathBuf, NfsStatus> {
        let canonical_root = self.ensure_root().ok_or(NfsStatus::Stale)?;
        let rel = self
            .id_to_rel
            .get(&handle_id)
            .cloned()
            .ok_or(NfsStatus::Stale)?;
        self.resolve_checked_path(&canonical_root, &rel)
    }

    fn resolve_checked_path(
        &self,
        canonical_root: &Path,
        rel: &Path,
    ) -> Result<PathBuf, NfsStatus> {
        if rel.components().any(|c| !matches!(c, Component::Normal(_))) {
            return Err(NfsStatus::Acces);
        }
        let candidate = canonical_root.join(rel);
        let meta = fs::symlink_metadata(&candidate).map_err(|_| NfsStatus::NoEnt)?;
        if !meta.file_type().is_symlink() {
            let canon = fs::canonicalize(&candidate).map_err(|_| NfsStatus::NoEnt)?;
            if !canon.starts_with(canonical_root) {
                return Err(NfsStatus::Acces);
            }
        }
        Ok(candidate)
    }

    fn intern_handle(&mut self, rel: PathBuf) -> u64 {
        if let Some(&id) = self.rel_to_id.get(&rel) {
            return id;
        }
        let id = self.next_id;
        self.next_id = self.next_id.saturating_add(1);
        self.id_to_rel.insert(id, rel.clone());
        self.rel_to_id.insert(rel, id);
        id
    }
}

/// Normalizes an `NFS` export path into a leading-slash POSIX path without trailing slashes.
pub fn normalize_export_path(raw: &str) -> String {
    let trimmed = raw.trim().replace('\\', "/");
    let stripped = trimmed.trim_end_matches('/');
    if stripped.is_empty() {
        "/".to_owned()
    } else if stripped.starts_with('/') {
        stripped.to_owned()
    } else {
        format!("/{stripped}")
    }
}

/// Validates that an `NFS` root directory exists and is a directory.
pub fn validate_nfs_root(root: &Path) -> Result<(), String> {
    if !root.exists() {
        return Err(format!(
            "NFS root directory '{}' does not exist.",
            root.display()
        ));
    }
    if !root.is_dir() {
        return Err(format!("NFS root '{}' is not a directory.", root.display()));
    }
    Ok(())
}

/// Validates an `NFS` export path string.
pub fn validate_nfs_export_path(raw: &str) -> Result<String, String> {
    let trimmed = raw.trim();
    if trimmed.is_empty() {
        return Ok(DEFAULT_NFS_EXPORT_PATH.to_owned());
    }
    if trimmed.contains('\0') || trimmed.contains("..") {
        return Err("NFS export path must not contain '..' or NUL characters.".to_owned());
    }
    let norm = normalize_export_path(trimmed);
    if norm.len() > 200 {
        return Err("NFS export path must be 200 bytes or fewer.".to_owned());
    }
    Ok(norm)
}

fn is_safe_name(name: &str) -> bool {
    !name.is_empty()
        && name != "."
        && name != ".."
        && !name.contains('/')
        && !name.contains('\\')
        && !name.contains(':')
        && !name.contains('\0')
}

fn metadata_to_attr(fileid: u64, meta: &Metadata) -> VfsAttr {
    let (file_type, mode, nlink) = if meta.file_type().is_symlink() {
        (VfsFileType::Symlink, 0o120_777, 1)
    } else if meta.is_dir() {
        (VfsFileType::Directory, 0o040_555, 2)
    } else {
        (VfsFileType::Regular, 0o100_555, 1)
    };
    let (mtime_sec, mtime_nsec) = system_time_to_unix(meta.modified().ok());
    let (atime_sec, atime_nsec) =
        system_time_to_unix(meta.accessed().ok()).or_fallback((mtime_sec, mtime_nsec));
    VfsAttr {
        file_type,
        mode,
        nlink,
        size: meta.len(),
        fileid,
        atime_sec,
        atime_nsec,
        mtime_sec,
        mtime_nsec,
        ctime_sec: mtime_sec,
        ctime_nsec: mtime_nsec,
    }
}

trait FallbackZero {
    fn or_fallback(self, fallback: (u32, u32)) -> (u32, u32);
}

impl FallbackZero for (u32, u32) {
    fn or_fallback(self, fallback: (u32, u32)) -> (u32, u32) {
        if self.0 == 0 && self.1 == 0 {
            fallback
        } else {
            self
        }
    }
}

fn system_time_to_unix(ts: Option<SystemTime>) -> (u32, u32) {
    let Some(t) = ts else {
        return (0, 0);
    };
    match t.duration_since(UNIX_EPOCH) {
        Ok(d) => (
            d.as_secs().min(u64::from(u32::MAX)) as u32,
            d.subsec_nanos(),
        ),
        Err(_) => (0, 0),
    }
}
