//! Sans-I/O read-only `Portmap` v2, `MOUNT` v1/v3, and `NFS` v2/v3 server over UDP.
//!
//! Covers both legacy `NFSv2` / `MOUNTv1` clients (such as BSD `libsa` / `ofwboot.xcf` /
//! `ofwboot`) and `NFSv3` / `MOUNTv3` clients (modern NetBSD `libsa`, Linux `nfsroot`, and
//! `Mac OS X` `mount_nfs`) over a single sandboxed [`vfs::ReadOnlyVfs`].

pub mod vfs;
pub mod xdr;

use std::path::PathBuf;
use std::sync::mpsc::{self, Sender};
use std::thread::{self, JoinHandle};

use crate::net::nfs::vfs::{NFS_V2_FH_LEN, NfsStatus, ReadOnlyVfs, VfsAttr, VfsFileType};
use crate::net::nfs::xdr::{
    ACCEPT_GARBAGE_ARGS, ACCEPT_PROC_UNAVAIL, ACCEPT_PROG_UNAVAIL, ACCEPT_SUCCESS, AUTH_NONE,
    AUTH_SYS, RPC_VERSION, XdrReader, XdrWriter, decode_rpc_call, rpc_prog_mismatch,
    rpc_version_mismatch, write_rpc_accepted,
};

/// Standard `Portmapper` (`rpcbind` v2) UDP port (RFC 1833).
pub const PORTMAP_PORT: u16 = 111;
/// Standard `NFS` UDP port (RFC 1094 / RFC 1813).
pub const NFS_PORT: u16 = 2049;
/// Virtual `MOUNT` daemon UDP port advertised via `Portmap`.
pub const MOUNT_PORT: u16 = 2050;

const PROG_PORTMAP: u32 = 100_000;
const VERS_PORTMAP_V2: u32 = 2;

const PROG_NFS: u32 = 100_003;
const VERS_NFS_V2: u32 = 2;
const VERS_NFS_V3: u32 = 3;

const PROG_MOUNT: u32 = 100_005;
const VERS_MOUNT_V1: u32 = 1;
const VERS_MOUNT_V3: u32 = 3;

const IPPROTO_UDP: u32 = 17;

/// Maximum payload per UDP `NFS` `READ` reply (matches RFC 1094 `NFS_MAXDATA` and `FSINFO`).
const MAX_READ_SIZE: usize = 8192;

const ACCESS3_READ: u32 = 0x0001;
const ACCESS3_LOOKUP: u32 = 0x0002;
const ACCESS3_EXECUTE: u32 = 0x0020;

const FSF3_SYMLINK: u32 = 0x0002;
const FSF3_HOMOGENEOUS: u32 = 0x0008;

/// Returns `true` if `port` belongs to the built-in `Portmap`/`MOUNT`/`NFS` UDP services.
pub const fn handles_port(port: u16) -> bool {
    matches!(port, PORTMAP_PORT | NFS_PORT | MOUNT_PORT)
}

/// Inbound UDP `ONC RPC` request queued for [`NfsWorker`].
pub struct NfsRequest {
    pub src_mac: [u8; 6],
    pub src_ip: [u8; 4],
    pub src_port: u16,
    pub dst_port: u16,
    pub payload: Vec<u8>,
}

/// Outbound UDP `ONC RPC` reply emitted by [`NfsWorker`].
pub struct NfsReply {
    pub dst_mac: [u8; 6],
    pub dst_ip: [u8; 4],
    pub dst_port: u16,
    pub src_port: u16,
    pub payload: Vec<u8>,
}

/// Dedicated background worker running [`NfsServer`] off the NAT router event loop.
///
/// Dropping `NfsWorker` shuts down and joins its worker thread cleanly.
pub struct NfsWorker {
    tx: Option<Sender<NfsRequest>>,
    join: Option<JoinHandle<()>>,
}

impl NfsWorker {
    /// Spawns a single-threaded `NFS` worker rooted at `root` and forwards replies via `on_reply`.
    pub fn spawn<F>(root: PathBuf, export_path: String, on_reply: F) -> Self
    where
        F: Fn(NfsReply) + Send + 'static,
    {
        let (tx, rx) = mpsc::channel::<NfsRequest>();
        let join = thread::Builder::new()
            .name("rustyppc-nfs".to_owned())
            .spawn(move || {
                let mut srv = NfsServer::new(root, export_path);
                while let Ok(req) = rx.recv() {
                    if let Some(reply_payload) = srv.handle_rpc(&req.payload) {
                        on_reply(NfsReply {
                            dst_mac: req.src_mac,
                            dst_ip: req.src_ip,
                            dst_port: req.src_port,
                            src_port: req.dst_port,
                            payload: reply_payload,
                        });
                    }
                }
            })
            .expect("failed to spawn NFS worker thread");
        Self {
            tx: Some(tx),
            join: Some(join),
        }
    }

    /// Enqueues an inbound UDP `ONC RPC` datagram for asynchronous processing.
    pub fn submit(&self, req: NfsRequest) {
        if let Some(ref tx) = self.tx {
            let _ = tx.send(req);
        }
    }
}

impl Drop for NfsWorker {
    fn drop(&mut self) {
        self.tx.take();
        if let Some(join) = self.join.take() {
            let _ = join.join();
        }
    }
}

/// Synchronous Sans-I/O `Portmap` v2 + `MOUNT` v1/v3 + read-only `NFS` v2/v3 RPC dispatcher.
pub struct NfsServer {
    vfs: ReadOnlyVfs,
}

impl NfsServer {
    /// Creates a new server exporting `root` under `export_path`.
    pub fn new(root: PathBuf, export_path: String) -> Self {
        Self {
            vfs: ReadOnlyVfs::new(root, export_path),
        }
    }

    /// Handles one `ONC RPC` v2 datagram and returns the serialized reply payload if valid.
    pub fn handle_rpc(&mut self, data: &[u8]) -> Option<Vec<u8>> {
        let mut r = XdrReader::new(data);
        let hdr = decode_rpc_call(&mut r)?;
        if hdr.rpcvers != RPC_VERSION {
            return Some(rpc_version_mismatch(hdr.xid));
        }

        let reply = match hdr.prog {
            PROG_PORTMAP => self.handle_portmap(hdr.xid, hdr.vers, hdr.proc, &mut r),
            PROG_MOUNT => self.handle_mount(hdr.xid, hdr.vers, hdr.proc, &mut r),
            PROG_NFS => self.handle_nfs(hdr.xid, hdr.vers, hdr.proc, &mut r),
            _ => {
                let mut w = XdrWriter::with_capacity(24);
                write_rpc_accepted(&mut w, hdr.xid, ACCEPT_PROG_UNAVAIL);
                w.into_vec()
            }
        };
        Some(reply)
    }

    fn handle_portmap(&self, xid: u32, vers: u32, proc: u32, r: &mut XdrReader<'_>) -> Vec<u8> {
        if vers != VERS_PORTMAP_V2 {
            return rpc_prog_mismatch(xid, VERS_PORTMAP_V2, VERS_PORTMAP_V2);
        }
        let mut w = XdrWriter::with_capacity(128);
        match proc {
            0 => {
                // PMAPPROC_NULL
                write_rpc_accepted(&mut w, xid, ACCEPT_SUCCESS);
            }
            3 => {
                // PMAPPROC_GETPORT
                let (Some(prog), Some(pvers), Some(prot), Some(_port)) =
                    (r.read_u32(), r.read_u32(), r.read_u32(), r.read_u32())
                else {
                    write_rpc_accepted(&mut w, xid, ACCEPT_GARBAGE_ARGS);
                    return w.into_vec();
                };
                write_rpc_accepted(&mut w, xid, ACCEPT_SUCCESS);
                let mapped = if prot == IPPROTO_UDP {
                    match (prog, pvers) {
                        (PROG_PORTMAP, VERS_PORTMAP_V2) => u32::from(PORTMAP_PORT),
                        (PROG_MOUNT, VERS_MOUNT_V1 | VERS_MOUNT_V3) => u32::from(MOUNT_PORT),
                        (PROG_NFS, VERS_NFS_V2 | VERS_NFS_V3) => u32::from(NFS_PORT),
                        _ => 0,
                    }
                } else {
                    0
                };
                w.write_u32(mapped);
            }
            4 => {
                // PMAPPROC_DUMP
                write_rpc_accepted(&mut w, xid, ACCEPT_SUCCESS);
                let mappings = [
                    (
                        PROG_PORTMAP,
                        VERS_PORTMAP_V2,
                        IPPROTO_UDP,
                        u32::from(PORTMAP_PORT),
                    ),
                    (
                        PROG_MOUNT,
                        VERS_MOUNT_V1,
                        IPPROTO_UDP,
                        u32::from(MOUNT_PORT),
                    ),
                    (
                        PROG_MOUNT,
                        VERS_MOUNT_V3,
                        IPPROTO_UDP,
                        u32::from(MOUNT_PORT),
                    ),
                    (PROG_NFS, VERS_NFS_V2, IPPROTO_UDP, u32::from(NFS_PORT)),
                    (PROG_NFS, VERS_NFS_V3, IPPROTO_UDP, u32::from(NFS_PORT)),
                ];
                for (prog, pvers, prot, port) in mappings {
                    w.write_u32(1); // value_follows
                    w.write_u32(prog);
                    w.write_u32(pvers);
                    w.write_u32(prot);
                    w.write_u32(port);
                }
                w.write_u32(0); // end of list
            }
            _ => {
                write_rpc_accepted(&mut w, xid, ACCEPT_PROC_UNAVAIL);
            }
        }
        w.into_vec()
    }

    fn handle_mount(&mut self, xid: u32, vers: u32, proc: u32, r: &mut XdrReader<'_>) -> Vec<u8> {
        if vers != VERS_MOUNT_V1 && vers != VERS_MOUNT_V3 {
            return rpc_prog_mismatch(xid, VERS_MOUNT_V1, VERS_MOUNT_V3);
        }
        let mut w = XdrWriter::with_capacity(128);
        match proc {
            0 | 3 | 4 => {
                // NULL / UMNT / UMNTALL
                write_rpc_accepted(&mut w, xid, ACCEPT_SUCCESS);
            }
            1 => {
                // MNT
                let Some(dirpath) = r.read_string() else {
                    write_rpc_accepted(&mut w, xid, ACCEPT_GARBAGE_ARGS);
                    return w.into_vec();
                };
                write_rpc_accepted(&mut w, xid, ACCEPT_SUCCESS);
                match self.vfs.resolve_mount(dirpath) {
                    Ok(handle_id) => {
                        w.write_u32(NfsStatus::Ok as u32);
                        if vers == VERS_MOUNT_V1 {
                            w.write_fixed_opaque(&ReadOnlyVfs::encode_fh_v2(handle_id));
                        } else {
                            w.write_opaque(&ReadOnlyVfs::encode_fh_v3(handle_id));
                            w.write_u32(2); // auth_flavors length
                            w.write_u32(AUTH_NONE);
                            w.write_u32(AUTH_SYS);
                        }
                    }
                    Err(status) => {
                        w.write_u32(status as u32);
                    }
                }
            }
            5 => {
                // EXPORT
                write_rpc_accepted(&mut w, xid, ACCEPT_SUCCESS);
                w.write_u32(1); // exportnode follows
                w.write_string(self.vfs.export_path());
                w.write_u32(0); // empty groups list (= everyone)
                w.write_u32(0); // end of exports list
            }
            _ => {
                write_rpc_accepted(&mut w, xid, ACCEPT_PROC_UNAVAIL);
            }
        }
        w.into_vec()
    }

    fn handle_nfs(&mut self, xid: u32, vers: u32, proc: u32, r: &mut XdrReader<'_>) -> Vec<u8> {
        match vers {
            VERS_NFS_V2 => self.handle_nfs_v2(xid, proc, r),
            VERS_NFS_V3 => self.handle_nfs_v3(xid, proc, r),
            _ => rpc_prog_mismatch(xid, VERS_NFS_V2, VERS_NFS_V3),
        }
    }

    fn handle_nfs_v2(&mut self, xid: u32, proc: u32, r: &mut XdrReader<'_>) -> Vec<u8> {
        let mut w = XdrWriter::with_capacity(256);
        match proc {
            0 => {
                // NFSPROC_NULL
                write_rpc_accepted(&mut w, xid, ACCEPT_SUCCESS);
            }
            1 => {
                // NFSPROC_GETATTR
                let Some(fh) = r.read_fixed_opaque(NFS_V2_FH_LEN) else {
                    write_rpc_accepted(&mut w, xid, ACCEPT_GARBAGE_ARGS);
                    return w.into_vec();
                };
                write_rpc_accepted(&mut w, xid, ACCEPT_SUCCESS);
                match self.vfs.decode_fh(fh).and_then(|id| self.vfs.getattr(id)) {
                    Ok(attr) => {
                        w.write_u32(NfsStatus::Ok as u32);
                        write_fattr_v2(&mut w, &attr);
                    }
                    Err(st) => w.write_u32(st as u32),
                }
            }
            4 => {
                // NFSPROC_LOOKUP
                let (Some(dir_fh), Some(name)) =
                    (r.read_fixed_opaque(NFS_V2_FH_LEN), r.read_string())
                else {
                    write_rpc_accepted(&mut w, xid, ACCEPT_GARBAGE_ARGS);
                    return w.into_vec();
                };
                write_rpc_accepted(&mut w, xid, ACCEPT_SUCCESS);
                match self
                    .vfs
                    .decode_fh(dir_fh)
                    .and_then(|dir_id| self.vfs.lookup(dir_id, name))
                {
                    Ok((child_id, attr)) => {
                        w.write_u32(NfsStatus::Ok as u32);
                        w.write_fixed_opaque(&ReadOnlyVfs::encode_fh_v2(child_id));
                        write_fattr_v2(&mut w, &attr);
                    }
                    Err(st) => w.write_u32(st as u32),
                }
            }
            5 => {
                // NFSPROC_READLINK
                let Some(fh) = r.read_fixed_opaque(NFS_V2_FH_LEN) else {
                    write_rpc_accepted(&mut w, xid, ACCEPT_GARBAGE_ARGS);
                    return w.into_vec();
                };
                write_rpc_accepted(&mut w, xid, ACCEPT_SUCCESS);
                match self.vfs.decode_fh(fh).and_then(|id| self.vfs.readlink(id)) {
                    Ok(target) => {
                        w.write_u32(NfsStatus::Ok as u32);
                        w.write_string(&target);
                    }
                    Err(st) => w.write_u32(st as u32),
                }
            }
            6 => {
                // NFSPROC_READ
                let (Some(fh), Some(offset), Some(count), Some(_totalcount)) = (
                    r.read_fixed_opaque(NFS_V2_FH_LEN),
                    r.read_u32(),
                    r.read_u32(),
                    r.read_u32(),
                ) else {
                    write_rpc_accepted(&mut w, xid, ACCEPT_GARBAGE_ARGS);
                    return w.into_vec();
                };
                let clamped = (count as usize).min(MAX_READ_SIZE);
                write_rpc_accepted(&mut w, xid, ACCEPT_SUCCESS);
                match self
                    .vfs
                    .decode_fh(fh)
                    .and_then(|id| self.vfs.read_file(id, u64::from(offset), clamped))
                {
                    Ok((bytes, _eof, attr)) => {
                        w.write_u32(NfsStatus::Ok as u32);
                        write_fattr_v2(&mut w, &attr);
                        w.write_opaque(&bytes);
                    }
                    Err(st) => w.write_u32(st as u32),
                }
            }
            16 => {
                // NFSPROC_READDIR
                let (Some(dir_fh), Some(cookie), Some(count)) = (
                    r.read_fixed_opaque(NFS_V2_FH_LEN),
                    r.read_u32(),
                    r.read_u32(),
                ) else {
                    write_rpc_accepted(&mut w, xid, ACCEPT_GARBAGE_ARGS);
                    return w.into_vec();
                };
                write_rpc_accepted(&mut w, xid, ACCEPT_SUCCESS);
                match self
                    .vfs
                    .decode_fh(dir_fh)
                    .and_then(|id| self.vfs.read_dir(id))
                {
                    Ok((_dir_attr, entries)) => {
                        w.write_u32(NfsStatus::Ok as u32);
                        let max_bytes = (count as usize).clamp(64, MAX_READ_SIZE);
                        let start_len = w.len();
                        let start_idx = cookie as usize;
                        let mut emitted = 0usize;
                        for (idx, entry) in entries.iter().enumerate().skip(start_idx) {
                            let name_padded = (entry.name.len() + 3) & !3;
                            // 4 (follows) + 4 (fileid) + 4 (len) + name + 4 (cookie) + 8 (end+eof)
                            let entry_wire = 16 + name_padded;
                            if emitted > 0 && (w.len() - start_len) + entry_wire + 8 > max_bytes {
                                break;
                            }
                            w.write_u32(1);
                            w.write_u32(entry.attr.fileid as u32);
                            w.write_string(&entry.name);
                            w.write_u32((idx + 1) as u32);
                            emitted += 1;
                        }
                        w.write_u32(0); // end of entries
                        let eof = start_idx + emitted >= entries.len();
                        w.write_bool(eof);
                    }
                    Err(st) => w.write_u32(st as u32),
                }
            }
            17 => {
                // NFSPROC_STATFS
                let Some(fh) = r.read_fixed_opaque(NFS_V2_FH_LEN) else {
                    write_rpc_accepted(&mut w, xid, ACCEPT_GARBAGE_ARGS);
                    return w.into_vec();
                };
                write_rpc_accepted(&mut w, xid, ACCEPT_SUCCESS);
                match self.vfs.decode_fh(fh) {
                    Ok(_) => {
                        w.write_u32(NfsStatus::Ok as u32);
                        w.write_u32(MAX_READ_SIZE as u32); // tsize
                        w.write_u32(4096); // bsize
                        w.write_u32(262_144); // blocks (1 GiB nominal)
                        w.write_u32(0); // bfree (read-only)
                        w.write_u32(0); // bavail
                    }
                    Err(st) => w.write_u32(st as u32),
                }
            }
            2 | 8 | 9 | 10 | 11 | 12 | 13 | 14 | 15 => {
                // Mutating procedures on read-only export
                write_rpc_accepted(&mut w, xid, ACCEPT_SUCCESS);
                w.write_u32(NfsStatus::Rofs as u32);
            }
            _ => {
                write_rpc_accepted(&mut w, xid, ACCEPT_PROC_UNAVAIL);
            }
        }
        w.into_vec()
    }

    fn handle_nfs_v3(&mut self, xid: u32, proc: u32, r: &mut XdrReader<'_>) -> Vec<u8> {
        let mut w = XdrWriter::with_capacity(256);
        match proc {
            0 => {
                // NFSPROC3_NULL
                write_rpc_accepted(&mut w, xid, ACCEPT_SUCCESS);
            }
            1 => {
                // NFSPROC3_GETATTR
                let Some(fh) = r.read_opaque() else {
                    write_rpc_accepted(&mut w, xid, ACCEPT_GARBAGE_ARGS);
                    return w.into_vec();
                };
                write_rpc_accepted(&mut w, xid, ACCEPT_SUCCESS);
                match self.vfs.decode_fh(fh).and_then(|id| self.vfs.getattr(id)) {
                    Ok(attr) => {
                        w.write_u32(NfsStatus::Ok as u32);
                        write_fattr_v3(&mut w, &attr);
                    }
                    Err(st) => w.write_u32(st as u32),
                }
            }
            3 => {
                // NFSPROC3_LOOKUP
                let (Some(dir_fh), Some(name)) = (r.read_opaque(), r.read_string()) else {
                    write_rpc_accepted(&mut w, xid, ACCEPT_GARBAGE_ARGS);
                    return w.into_vec();
                };
                write_rpc_accepted(&mut w, xid, ACCEPT_SUCCESS);
                let dir_id = match self.vfs.decode_fh(dir_fh) {
                    Ok(id) => id,
                    Err(st) => {
                        w.write_u32(st as u32);
                        w.write_bool(false); // dir_attributes
                        return w.into_vec();
                    }
                };
                let dir_attr = self.vfs.getattr(dir_id).ok();
                match self.vfs.lookup(dir_id, name) {
                    Ok((child_id, child_attr)) => {
                        w.write_u32(NfsStatus::Ok as u32);
                        w.write_opaque(&ReadOnlyVfs::encode_fh_v3(child_id));
                        write_post_op_attr(&mut w, Some(&child_attr));
                        write_post_op_attr(&mut w, dir_attr.as_ref());
                    }
                    Err(st) => {
                        w.write_u32(st as u32);
                        write_post_op_attr(&mut w, dir_attr.as_ref());
                    }
                }
            }
            4 => {
                // NFSPROC3_ACCESS
                let (Some(fh), Some(req_access)) = (r.read_opaque(), r.read_u32()) else {
                    write_rpc_accepted(&mut w, xid, ACCEPT_GARBAGE_ARGS);
                    return w.into_vec();
                };
                write_rpc_accepted(&mut w, xid, ACCEPT_SUCCESS);
                match self.vfs.decode_fh(fh).and_then(|id| self.vfs.getattr(id)) {
                    Ok(attr) => {
                        let allowed = match attr.file_type {
                            VfsFileType::Directory => ACCESS3_READ | ACCESS3_LOOKUP,
                            VfsFileType::Regular | VfsFileType::Symlink => {
                                ACCESS3_READ | ACCESS3_EXECUTE
                            }
                        };
                        w.write_u32(NfsStatus::Ok as u32);
                        write_post_op_attr(&mut w, Some(&attr));
                        w.write_u32(req_access & allowed);
                    }
                    Err(st) => {
                        w.write_u32(st as u32);
                        w.write_bool(false);
                    }
                }
            }
            5 => {
                // NFSPROC3_READLINK
                let Some(fh) = r.read_opaque() else {
                    write_rpc_accepted(&mut w, xid, ACCEPT_GARBAGE_ARGS);
                    return w.into_vec();
                };
                write_rpc_accepted(&mut w, xid, ACCEPT_SUCCESS);
                let id = match self.vfs.decode_fh(fh) {
                    Ok(id) => id,
                    Err(st) => {
                        w.write_u32(st as u32);
                        w.write_bool(false);
                        return w.into_vec();
                    }
                };
                let attr = self.vfs.getattr(id).ok();
                match self.vfs.readlink(id) {
                    Ok(target) => {
                        w.write_u32(NfsStatus::Ok as u32);
                        write_post_op_attr(&mut w, attr.as_ref());
                        w.write_string(&target);
                    }
                    Err(st) => {
                        w.write_u32(st as u32);
                        write_post_op_attr(&mut w, attr.as_ref());
                    }
                }
            }
            6 => {
                // NFSPROC3_READ
                let (Some(fh), Some(offset), Some(count)) =
                    (r.read_opaque(), r.read_u64(), r.read_u32())
                else {
                    write_rpc_accepted(&mut w, xid, ACCEPT_GARBAGE_ARGS);
                    return w.into_vec();
                };
                let clamped = (count as usize).min(MAX_READ_SIZE);
                write_rpc_accepted(&mut w, xid, ACCEPT_SUCCESS);
                match self
                    .vfs
                    .decode_fh(fh)
                    .and_then(|id| self.vfs.read_file(id, offset, clamped))
                {
                    Ok((bytes, eof, attr)) => {
                        w.write_u32(NfsStatus::Ok as u32);
                        write_post_op_attr(&mut w, Some(&attr));
                        w.write_u32(bytes.len() as u32);
                        w.write_bool(eof);
                        w.write_opaque(&bytes);
                    }
                    Err(st) => {
                        w.write_u32(st as u32);
                        w.write_bool(false);
                    }
                }
            }
            16 => {
                // NFSPROC3_READDIR
                let (Some(dir_fh), Some(cookie), Some(_verf), Some(count)) = (
                    r.read_opaque(),
                    r.read_u64(),
                    r.read_fixed_opaque(8),
                    r.read_u32(),
                ) else {
                    write_rpc_accepted(&mut w, xid, ACCEPT_GARBAGE_ARGS);
                    return w.into_vec();
                };
                write_rpc_accepted(&mut w, xid, ACCEPT_SUCCESS);
                match self
                    .vfs
                    .decode_fh(dir_fh)
                    .and_then(|id| self.vfs.read_dir(id))
                {
                    Ok((dir_attr, entries)) => {
                        w.write_u32(NfsStatus::Ok as u32);
                        write_post_op_attr(&mut w, Some(&dir_attr));
                        w.write_fixed_opaque(&[0u8; 8]); // cookieverf
                        let max_bytes = (count as usize).clamp(128, MAX_READ_SIZE);
                        let start_len = w.len();
                        let start_idx = cookie as usize;
                        let mut emitted = 0usize;
                        for (idx, entry) in entries.iter().enumerate().skip(start_idx) {
                            let name_padded = (entry.name.len() + 3) & !3;
                            // 4 (follows) + 8 (fileid) + 4 (len) + name + 8 (cookie)
                            let entry_wire = 24 + name_padded;
                            if emitted > 0 && (w.len() - start_len) + entry_wire + 8 > max_bytes {
                                break;
                            }
                            w.write_u32(1);
                            w.write_u64(entry.attr.fileid);
                            w.write_string(&entry.name);
                            w.write_u64((idx + 1) as u64);
                            emitted += 1;
                        }
                        w.write_u32(0); // end of entries
                        w.write_bool(start_idx + emitted >= entries.len());
                    }
                    Err(st) => {
                        w.write_u32(st as u32);
                        w.write_bool(false);
                    }
                }
            }
            17 => {
                // NFSPROC3_READDIRPLUS
                let (Some(dir_fh), Some(cookie), Some(_verf), Some(_dircount), Some(maxcount)) = (
                    r.read_opaque(),
                    r.read_u64(),
                    r.read_fixed_opaque(8),
                    r.read_u32(),
                    r.read_u32(),
                ) else {
                    write_rpc_accepted(&mut w, xid, ACCEPT_GARBAGE_ARGS);
                    return w.into_vec();
                };
                write_rpc_accepted(&mut w, xid, ACCEPT_SUCCESS);
                match self
                    .vfs
                    .decode_fh(dir_fh)
                    .and_then(|id| self.vfs.read_dir(id))
                {
                    Ok((dir_attr, entries)) => {
                        w.write_u32(NfsStatus::Ok as u32);
                        write_post_op_attr(&mut w, Some(&dir_attr));
                        w.write_fixed_opaque(&[0u8; 8]); // cookieverf
                        let max_bytes = (maxcount as usize).clamp(256, MAX_READ_SIZE);
                        let start_len = w.len();
                        let start_idx = cookie as usize;
                        let mut emitted = 0usize;
                        for (idx, entry) in entries.iter().enumerate().skip(start_idx) {
                            let name_padded = (entry.name.len() + 3) & !3;
                            // 24 (header) + name + 88 (post_op_attr) + 24 (post_op_fh3)
                            let entry_wire = 136 + name_padded;
                            if emitted > 0 && (w.len() - start_len) + entry_wire + 8 > max_bytes {
                                break;
                            }
                            w.write_u32(1);
                            w.write_u64(entry.attr.fileid);
                            w.write_string(&entry.name);
                            w.write_u64((idx + 1) as u64);
                            write_post_op_attr(&mut w, Some(&entry.attr));
                            w.write_bool(true);
                            w.write_opaque(&ReadOnlyVfs::encode_fh_v3(entry.handle_id));
                            emitted += 1;
                        }
                        w.write_u32(0); // end of entries
                        w.write_bool(start_idx + emitted >= entries.len());
                    }
                    Err(st) => {
                        w.write_u32(st as u32);
                        w.write_bool(false);
                    }
                }
            }
            18 => {
                // NFSPROC3_FSSTAT
                let Some(fh) = r.read_opaque() else {
                    write_rpc_accepted(&mut w, xid, ACCEPT_GARBAGE_ARGS);
                    return w.into_vec();
                };
                write_rpc_accepted(&mut w, xid, ACCEPT_SUCCESS);
                match self.vfs.decode_fh(fh).and_then(|id| self.vfs.getattr(id)) {
                    Ok(attr) => {
                        w.write_u32(NfsStatus::Ok as u32);
                        write_post_op_attr(&mut w, Some(&attr));
                        w.write_u64(1024 * 1024 * 1024); // tbytes
                        w.write_u64(0); // fbytes
                        w.write_u64(0); // abytes
                        w.write_u64(65_536); // tfiles
                        w.write_u64(0); // ffiles
                        w.write_u64(0); // afiles
                        w.write_u32(0); // invarsec
                    }
                    Err(st) => {
                        w.write_u32(st as u32);
                        w.write_bool(false);
                    }
                }
            }
            19 => {
                // NFSPROC3_FSINFO
                let Some(fh) = r.read_opaque() else {
                    write_rpc_accepted(&mut w, xid, ACCEPT_GARBAGE_ARGS);
                    return w.into_vec();
                };
                write_rpc_accepted(&mut w, xid, ACCEPT_SUCCESS);
                match self.vfs.decode_fh(fh).and_then(|id| self.vfs.getattr(id)) {
                    Ok(attr) => {
                        w.write_u32(NfsStatus::Ok as u32);
                        write_post_op_attr(&mut w, Some(&attr));
                        w.write_u32(MAX_READ_SIZE as u32); // rtmax
                        w.write_u32(MAX_READ_SIZE as u32); // rtpref
                        w.write_u32(4096); // rtmult
                        w.write_u32(0); // wtmax (read-only)
                        w.write_u32(0); // wtpref
                        w.write_u32(4096); // wtmult
                        w.write_u32(4096); // dtpref
                        w.write_u64(u64::MAX); // maxfilesize
                        w.write_u32(1); // time_delta.seconds
                        w.write_u32(0); // time_delta.nseconds
                        w.write_u32(FSF3_SYMLINK | FSF3_HOMOGENEOUS);
                    }
                    Err(st) => {
                        w.write_u32(st as u32);
                        w.write_bool(false);
                    }
                }
            }
            20 => {
                // NFSPROC3_PATHCONF
                let Some(fh) = r.read_opaque() else {
                    write_rpc_accepted(&mut w, xid, ACCEPT_GARBAGE_ARGS);
                    return w.into_vec();
                };
                write_rpc_accepted(&mut w, xid, ACCEPT_SUCCESS);
                match self.vfs.decode_fh(fh).and_then(|id| self.vfs.getattr(id)) {
                    Ok(attr) => {
                        w.write_u32(NfsStatus::Ok as u32);
                        write_post_op_attr(&mut w, Some(&attr));
                        w.write_u32(1); // linkmax
                        w.write_u32(255); // name_max
                        w.write_bool(true); // no_trunc
                        w.write_bool(true); // chown_restricted
                        w.write_bool(cfg!(windows)); // case_insensitive
                        w.write_bool(true); // case_preserving
                    }
                    Err(st) => {
                        w.write_u32(st as u32);
                        w.write_bool(false);
                    }
                }
            }
            2 | 7 | 8 | 9 | 10 | 11 | 12 | 13 | 21 => {
                // Mutating procedures returning status + wcc_data (pre=false, post=false)
                write_rpc_accepted(&mut w, xid, ACCEPT_SUCCESS);
                w.write_u32(NfsStatus::Rofs as u32);
                w.write_bool(false);
                w.write_bool(false);
            }
            14 => {
                // NFSPROC3_RENAME: status + fromdir_wcc + todir_wcc
                write_rpc_accepted(&mut w, xid, ACCEPT_SUCCESS);
                w.write_u32(NfsStatus::Rofs as u32);
                w.write_bool(false);
                w.write_bool(false);
                w.write_bool(false);
                w.write_bool(false);
            }
            15 => {
                // NFSPROC3_LINK: status + file_attributes + linkdir_wcc
                write_rpc_accepted(&mut w, xid, ACCEPT_SUCCESS);
                w.write_u32(NfsStatus::Rofs as u32);
                w.write_bool(false);
                w.write_bool(false);
                w.write_bool(false);
            }
            _ => {
                write_rpc_accepted(&mut w, xid, ACCEPT_PROC_UNAVAIL);
            }
        }
        w.into_vec()
    }
}

fn write_fattr_v2(w: &mut XdrWriter, attr: &VfsAttr) {
    let ftype = match attr.file_type {
        VfsFileType::Regular => 1u32,
        VfsFileType::Directory => 2u32,
        VfsFileType::Symlink => 5u32,
    };
    let size32 = attr.size.min(u64::from(u32::MAX)) as u32;
    w.write_u32(ftype);
    w.write_u32(attr.mode);
    w.write_u32(attr.nlink);
    w.write_u32(0); // uid
    w.write_u32(0); // gid
    w.write_u32(size32);
    w.write_u32(4096); // blocksize
    w.write_u32(0); // rdev
    w.write_u32(size32.div_ceil(512)); // blocks
    w.write_u32(1); // fsid
    w.write_u32(attr.fileid as u32);
    w.write_u32(attr.atime_sec);
    w.write_u32(attr.atime_nsec / 1000);
    w.write_u32(attr.mtime_sec);
    w.write_u32(attr.mtime_nsec / 1000);
    w.write_u32(attr.ctime_sec);
    w.write_u32(attr.ctime_nsec / 1000);
}

fn write_fattr_v3(w: &mut XdrWriter, attr: &VfsAttr) {
    let ftype = match attr.file_type {
        VfsFileType::Regular => 1u32,
        VfsFileType::Directory => 2u32,
        VfsFileType::Symlink => 5u32,
    };
    w.write_u32(ftype);
    w.write_u32(attr.mode & 0x0FFF);
    w.write_u32(attr.nlink);
    w.write_u32(0); // uid
    w.write_u32(0); // gid
    w.write_u64(attr.size);
    w.write_u64(attr.size.div_ceil(512).saturating_mul(512)); // used
    w.write_u32(0); // rdev.specdata1
    w.write_u32(0); // rdev.specdata2
    w.write_u64(1); // fsid
    w.write_u64(attr.fileid);
    w.write_u32(attr.atime_sec);
    w.write_u32(attr.atime_nsec);
    w.write_u32(attr.mtime_sec);
    w.write_u32(attr.mtime_nsec);
    w.write_u32(attr.ctime_sec);
    w.write_u32(attr.ctime_nsec);
}

fn write_post_op_attr(w: &mut XdrWriter, attr: Option<&VfsAttr>) {
    match attr {
        Some(a) => {
            w.write_bool(true);
            write_fattr_v3(w, a);
        }
        None => w.write_bool(false),
    }
}

#[cfg(test)]
mod tests {
    use std::fs;
    use std::sync::atomic::{AtomicU64, Ordering};

    use super::*;
    use crate::net::nfs::xdr::{MSG_CALL, MSG_REPLY, REPLY_ACCEPTED};

    static NEXT_NFS_DIR: AtomicU64 = AtomicU64::new(1);

    fn temp_nfs_dir(tag: &str) -> PathBuf {
        let id = NEXT_NFS_DIR.fetch_add(1, Ordering::Relaxed);
        let dir =
            std::env::temp_dir().join(format!("rustyppc-nfs-{tag}-{}-{id}", std::process::id()));
        let _ = fs::remove_dir_all(&dir);
        fs::create_dir_all(&dir).unwrap();
        dir
    }

    fn build_rpc_call(xid: u32, prog: u32, vers: u32, proc: u32, body: &[u8]) -> Vec<u8> {
        let mut w = XdrWriter::with_capacity(64 + body.len());
        w.write_u32(xid);
        w.write_u32(MSG_CALL);
        w.write_u32(RPC_VERSION);
        w.write_u32(prog);
        w.write_u32(vers);
        w.write_u32(proc);
        w.write_u32(AUTH_NONE);
        w.write_u32(0);
        w.write_u32(AUTH_NONE);
        w.write_u32(0);
        let mut out = w.into_vec();
        out.extend_from_slice(body);
        out
    }

    fn expect_rpc_ok<'a>(reply: &'a [u8], expected_xid: u32) -> XdrReader<'a> {
        let mut r = XdrReader::new(reply);
        assert_eq!(r.read_u32().unwrap(), expected_xid);
        assert_eq!(r.read_u32().unwrap(), MSG_REPLY);
        assert_eq!(r.read_u32().unwrap(), REPLY_ACCEPTED);
        r.skip_auth().unwrap();
        assert_eq!(r.read_u32().unwrap(), ACCEPT_SUCCESS);
        r
    }

    #[test]
    fn portmap_mount_v1_and_nfs_v2_read_kernel_and_reject_writes() {
        let root = temp_nfs_dir("v2");
        let kernel: Vec<u8> = (0..6000u32).map(|i| ((i * 13 + 5) & 0xFF) as u8).collect();
        fs::write(root.join("netbsd"), &kernel).unwrap();

        let mut srv = NfsServer::new(root.clone(), "/export".to_owned());

        // 1. Portmap GETPORT for MOUNT v1 and NFS v2
        let mut gp = XdrWriter::with_capacity(16);
        gp.write_u32(PROG_MOUNT);
        gp.write_u32(VERS_MOUNT_V1);
        gp.write_u32(IPPROTO_UDP);
        gp.write_u32(0);
        let rep = srv
            .handle_rpc(&build_rpc_call(
                1,
                PROG_PORTMAP,
                VERS_PORTMAP_V2,
                3,
                &gp.into_vec(),
            ))
            .unwrap();
        let mut r = expect_rpc_ok(&rep, 1);
        assert_eq!(r.read_u32().unwrap(), u32::from(MOUNT_PORT));

        let mut gp2 = XdrWriter::with_capacity(16);
        gp2.write_u32(PROG_NFS);
        gp2.write_u32(VERS_NFS_V2);
        gp2.write_u32(IPPROTO_UDP);
        gp2.write_u32(0);
        let rep = srv
            .handle_rpc(&build_rpc_call(
                2,
                PROG_PORTMAP,
                VERS_PORTMAP_V2,
                3,
                &gp2.into_vec(),
            ))
            .unwrap();
        let mut r = expect_rpc_ok(&rep, 2);
        assert_eq!(r.read_u32().unwrap(), u32::from(NFS_PORT));

        // 2. MOUNT v1 MNT "/export" -> 32-byte root FH
        let mut mnt = XdrWriter::with_capacity(32);
        mnt.write_string("/export");
        let rep = srv
            .handle_rpc(&build_rpc_call(
                3,
                PROG_MOUNT,
                VERS_MOUNT_V1,
                1,
                &mnt.into_vec(),
            ))
            .unwrap();
        let mut r = expect_rpc_ok(&rep, 3);
        assert_eq!(r.read_u32().unwrap(), 0);
        let root_fh = r.read_fixed_opaque(NFS_V2_FH_LEN).unwrap().to_vec();

        // 3. NFSv2 LOOKUP "netbsd"
        let mut lu = XdrWriter::with_capacity(64);
        lu.write_fixed_opaque(&root_fh);
        lu.write_string("netbsd");
        let rep = srv
            .handle_rpc(&build_rpc_call(4, PROG_NFS, VERS_NFS_V2, 4, &lu.into_vec()))
            .unwrap();
        let mut r = expect_rpc_ok(&rep, 4);
        assert_eq!(r.read_u32().unwrap(), 0);
        let file_fh = r.read_fixed_opaque(NFS_V2_FH_LEN).unwrap().to_vec();
        assert_eq!(r.read_u32().unwrap(), 1); // NFREG

        // 4. NFSv2 READ 6000 bytes
        let mut rd = XdrWriter::with_capacity(64);
        rd.write_fixed_opaque(&file_fh);
        rd.write_u32(0);
        rd.write_u32(8192);
        rd.write_u32(0);
        let rep = srv
            .handle_rpc(&build_rpc_call(5, PROG_NFS, VERS_NFS_V2, 6, &rd.into_vec()))
            .unwrap();
        let mut r = expect_rpc_ok(&rep, 5);
        assert_eq!(r.read_u32().unwrap(), 0);
        let _fattr = r.read_fixed_opaque(68).unwrap();
        assert_eq!(r.read_opaque().unwrap(), kernel.as_slice());

        // 5. NFSv2 WRITE returns NFSERR_ROFS (30)
        let rep = srv
            .handle_rpc(&build_rpc_call(6, PROG_NFS, VERS_NFS_V2, 8, &[]))
            .unwrap();
        let mut r = expect_rpc_ok(&rep, 6);
        assert_eq!(r.read_u32().unwrap(), NfsStatus::Rofs as u32);

        let _ = fs::remove_dir_all(&root);
    }

    #[test]
    fn mount_v3_and_nfs_v3_lookup_readdirplus_read_and_sandbox() {
        let root = temp_nfs_dir("v3");
        fs::create_dir_all(root.join("boot")).unwrap();
        fs::write(root.join("boot").join("kernel.bin"), b"PPC-KERNEL-PAYLOAD").unwrap();

        let mut srv = NfsServer::new(root.clone(), "/export".to_owned());

        // 1. MOUNT v3 EXPORT lists "/export"
        let rep = srv
            .handle_rpc(&build_rpc_call(10, PROG_MOUNT, VERS_MOUNT_V3, 5, &[]))
            .unwrap();
        let mut r = expect_rpc_ok(&rep, 10);
        assert_eq!(r.read_u32().unwrap(), 1);
        assert_eq!(r.read_string().unwrap(), "/export");

        // 2. MOUNT v3 MNT "/export" -> opaque root FH + auth flavors
        let mut mnt = XdrWriter::with_capacity(32);
        mnt.write_string("/export");
        let rep = srv
            .handle_rpc(&build_rpc_call(
                11,
                PROG_MOUNT,
                VERS_MOUNT_V3,
                1,
                &mnt.into_vec(),
            ))
            .unwrap();
        let mut r = expect_rpc_ok(&rep, 11);
        assert_eq!(r.read_u32().unwrap(), 0);
        let root_fh = r.read_opaque().unwrap().to_vec();
        assert_eq!(r.read_u32().unwrap(), 2);

        // 3. Path traversal in LOOKUP ("..") stays clamped to root; "../escape" rejected
        let mut bad_lu = XdrWriter::with_capacity(64);
        bad_lu.write_opaque(&root_fh);
        bad_lu.write_string("../escape");
        let rep = srv
            .handle_rpc(&build_rpc_call(
                12,
                PROG_NFS,
                VERS_NFS_V3,
                3,
                &bad_lu.into_vec(),
            ))
            .unwrap();
        let mut r = expect_rpc_ok(&rep, 12);
        assert_eq!(r.read_u32().unwrap(), NfsStatus::NoEnt as u32);

        // 4. LOOKUP "boot" then READDIRPLUS
        let mut lu = XdrWriter::with_capacity(64);
        lu.write_opaque(&root_fh);
        lu.write_string("boot");
        let rep = srv
            .handle_rpc(&build_rpc_call(
                13,
                PROG_NFS,
                VERS_NFS_V3,
                3,
                &lu.into_vec(),
            ))
            .unwrap();
        let mut r = expect_rpc_ok(&rep, 13);
        assert_eq!(r.read_u32().unwrap(), 0);
        let boot_fh = r.read_opaque().unwrap().to_vec();

        let mut rdp = XdrWriter::with_capacity(64);
        rdp.write_opaque(&boot_fh);
        rdp.write_u64(0);
        rdp.write_fixed_opaque(&[0u8; 8]);
        rdp.write_u32(4096);
        rdp.write_u32(8192);
        let rep = srv
            .handle_rpc(&build_rpc_call(
                14,
                PROG_NFS,
                VERS_NFS_V3,
                17,
                &rdp.into_vec(),
            ))
            .unwrap();
        let mut r = expect_rpc_ok(&rep, 14);
        assert_eq!(r.read_u32().unwrap(), 0);
        assert_eq!(r.read_u32().unwrap(), 1); // dir post_op_attr present
        let _dir_fattr = r.read_fixed_opaque(84).unwrap();
        let _verf = r.read_fixed_opaque(8).unwrap();

        let mut names = Vec::new();
        let mut kernel_fh = None;
        while r.read_u32().unwrap() == 1 {
            let _fid = r.read_u64().unwrap();
            let name = r.read_string().unwrap().to_owned();
            let _cookie = r.read_u64().unwrap();
            assert_eq!(r.read_u32().unwrap(), 1);
            let _attr = r.read_fixed_opaque(84).unwrap();
            assert_eq!(r.read_u32().unwrap(), 1);
            let fh = r.read_opaque().unwrap().to_vec();
            if name == "kernel.bin" {
                kernel_fh = Some(fh);
            }
            names.push(name);
        }
        assert_eq!(r.read_u32().unwrap(), 1); // eof = true
        assert_eq!(names, vec![".", "..", "kernel.bin"]);

        // 5. READ kernel.bin via NFSv3
        let mut rd = XdrWriter::with_capacity(64);
        rd.write_opaque(kernel_fh.as_ref().unwrap());
        rd.write_u64(0);
        rd.write_u32(4096);
        let rep = srv
            .handle_rpc(&build_rpc_call(
                15,
                PROG_NFS,
                VERS_NFS_V3,
                6,
                &rd.into_vec(),
            ))
            .unwrap();
        let mut r = expect_rpc_ok(&rep, 15);
        assert_eq!(r.read_u32().unwrap(), 0);
        assert_eq!(r.read_u32().unwrap(), 1);
        let _attr = r.read_fixed_opaque(84).unwrap();
        assert_eq!(r.read_u32().unwrap(), 18);
        assert_eq!(r.read_u32().unwrap(), 1); // eof
        assert_eq!(r.read_opaque().unwrap(), b"PPC-KERNEL-PAYLOAD");

        let _ = fs::remove_dir_all(&root);
    }
}
