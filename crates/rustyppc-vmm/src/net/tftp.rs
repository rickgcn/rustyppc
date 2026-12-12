//! Sans-I/O read-only `TFTP` server (RFC 1350 + RFC 2347–2349 option negotiation).
//!
//! Designed to run inside [`crate::net::nat::NatUplink`] on virtual gateway port `69` with
//! ephemeral server Transfer IDs (TIDs), zero host socket privileges, strict directory sandboxing,
//! and strict compatibility with legacy Open Firmware `obp-tftp` clients (which send plain
//! RFC 1350 `RRQ` without options and expect `DATA #1` directly with no `OACK`).

use std::collections::HashMap;
use std::fs::{self, File};
use std::io::{self, Read};
use std::path::{Component, Path, PathBuf};
use std::time::{Duration, Instant};

/// Standard `TFTP` request port (RFC 1350).
pub const TFTP_PORT: u16 = 69;

const DEFAULT_BLKSIZE: usize = 512;
const MIN_BLKSIZE: usize = 512;
/// Largest single-frame `TFTP` block over 1500-byte Ethernet MTU (`1500 - 20 IP - 8 UDP - 4 TFTP`).
const MAX_BLKSIZE: usize = 1468;
const DEFAULT_TIMEOUT: Duration = Duration::from_secs(1);
const MIN_TIMEOUT_SECS: u64 = 1;
const MAX_TIMEOUT_SECS: u64 = 10;
const MAX_RETRIES: u8 = 5;
const MAX_SESSIONS: usize = 16;
const TID_START: u16 = 49_152;
const TID_END: u16 = 65_534;

const OP_RRQ: u16 = 1;
const OP_WRQ: u16 = 2;
const OP_DATA: u16 = 3;
const OP_ACK: u16 = 4;
const OP_ERROR: u16 = 5;
const OP_OACK: u16 = 6;

const ERR_NOT_DEFINED: u16 = 0;
const ERR_FILE_NOT_FOUND: u16 = 1;
const ERR_ACCESS_VIOLATION: u16 = 2;
const ERR_ILLEGAL_OP: u16 = 4;
const ERR_UNKNOWN_TID: u16 = 5;

/// Outbound UDP datagram emitted by [`TftpServer`].
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct TftpReply {
    pub dst_mac: [u8; 6],
    pub dst_ip: [u8; 4],
    pub dst_port: u16,
    pub src_port: u16,
    pub payload: Vec<u8>,
}

struct TftpSession {
    client_mac: [u8; 6],
    client_ip: [u8; 4],
    client_port: u16,
    file: File,
    blksize: usize,
    timeout: Duration,
    current_block: u16,
    is_final_block: bool,
    last_packet: Vec<u8>,
    last_sent: Instant,
    retries: u8,
}

/// Read-only Sans-I/O `TFTP` server rooted at a host directory.
pub struct TftpServer {
    root: PathBuf,
    canonical_root: Option<PathBuf>,
    next_tid: u16,
    sessions: HashMap<u16, TftpSession>,
}

impl TftpServer {
    /// Creates a new read-only server rooted at `root`.
    pub fn new(root: PathBuf) -> Self {
        let canonical_root = fs::canonicalize(&root).ok();
        Self {
            root,
            canonical_root,
            next_tid: TID_START,
            sessions: HashMap::new(),
        }
    }

    /// Returns `true` if `dst_port` belongs to the `TFTP` request port or an active transfer TID.
    pub fn handles_port(&self, dst_port: u16) -> bool {
        dst_port == TFTP_PORT || self.sessions.contains_key(&dst_port)
    }

    /// Returns `true` if there is at least one active transfer needing retransmission timers.
    pub fn has_active_sessions(&self) -> bool {
        !self.sessions.is_empty()
    }

    /// Processes an inbound UDP datagram addressed to `dst_port` and returns any reply packets.
    pub fn handle_packet(
        &mut self,
        src_mac: [u8; 6],
        src_ip: [u8; 4],
        src_port: u16,
        dst_port: u16,
        data: &[u8],
        now: Instant,
    ) -> Vec<TftpReply> {
        if data.len() < 2 {
            return Vec::new();
        }
        let opcode = u16::from_be_bytes([data[0], data[1]]);
        if dst_port == TFTP_PORT {
            return match opcode {
                OP_RRQ => self.handle_rrq(src_mac, src_ip, src_port, &data[2..], now),
                OP_WRQ => vec![TftpReply {
                    dst_mac: src_mac,
                    dst_ip: src_ip,
                    dst_port: src_port,
                    src_port: TFTP_PORT,
                    payload: encode_error(ERR_ACCESS_VIOLATION, "TFTP server is read-only"),
                }],
                _ => vec![TftpReply {
                    dst_mac: src_mac,
                    dst_ip: src_ip,
                    dst_port: src_port,
                    src_port: TFTP_PORT,
                    payload: encode_error(ERR_ILLEGAL_OP, "Illegal TFTP operation"),
                }],
            };
        }

        let Some(sess) = self.sessions.get_mut(&dst_port) else {
            return Vec::new();
        };
        if sess.client_ip != src_ip || sess.client_port != src_port {
            return vec![TftpReply {
                dst_mac: src_mac,
                dst_ip: src_ip,
                dst_port: src_port,
                src_port: dst_port,
                payload: encode_error(ERR_UNKNOWN_TID, "Unknown transfer ID"),
            }];
        }

        match opcode {
            OP_ACK if data.len() >= 4 => {
                let ack_block = u16::from_be_bytes([data[2], data[3]]);
                if ack_block != sess.current_block {
                    // Ignore duplicate/stale ACKs per RFC 1123 §4.2.3.1 (Sorcerer's Apprentice).
                    return Vec::new();
                }
                if sess.is_final_block {
                    self.sessions.remove(&dst_port);
                    return Vec::new();
                }
                let next_block = sess.current_block.wrapping_add(1);
                match read_exact_or_eof(&mut sess.file, sess.blksize) {
                    Ok(chunk) => {
                        let is_final = chunk.len() < sess.blksize;
                        let pkt = encode_data(next_block, &chunk);
                        sess.current_block = next_block;
                        sess.is_final_block = is_final;
                        sess.last_packet = pkt.clone();
                        sess.last_sent = now;
                        sess.retries = 0;
                        vec![TftpReply {
                            dst_mac: src_mac,
                            dst_ip: src_ip,
                            dst_port: src_port,
                            src_port: dst_port,
                            payload: pkt,
                        }]
                    }
                    Err(_) => {
                        self.sessions.remove(&dst_port);
                        vec![TftpReply {
                            dst_mac: src_mac,
                            dst_ip: src_ip,
                            dst_port: src_port,
                            src_port: dst_port,
                            payload: encode_error(ERR_NOT_DEFINED, "Host read error"),
                        }]
                    }
                }
            }
            OP_ERROR => {
                self.sessions.remove(&dst_port);
                Vec::new()
            }
            _ => {
                self.sessions.remove(&dst_port);
                vec![TftpReply {
                    dst_mac: src_mac,
                    dst_ip: src_ip,
                    dst_port: src_port,
                    src_port: dst_port,
                    payload: encode_error(ERR_ILLEGAL_OP, "Unexpected TFTP packet"),
                }]
            }
        }
    }

    /// Retransmits timed-out blocks and expires stalled transfer sessions.
    pub fn tick(&mut self, now: Instant) -> Vec<TftpReply> {
        let mut replies = Vec::new();
        let mut expired = Vec::new();

        for (&tid, sess) in &mut self.sessions {
            if now.duration_since(sess.last_sent) >= sess.timeout {
                if sess.retries >= MAX_RETRIES {
                    expired.push(tid);
                } else {
                    sess.retries += 1;
                    sess.last_sent = now;
                    replies.push(TftpReply {
                        dst_mac: sess.client_mac,
                        dst_ip: sess.client_ip,
                        dst_port: sess.client_port,
                        src_port: tid,
                        payload: sess.last_packet.clone(),
                    });
                }
            }
        }

        for tid in expired {
            self.sessions.remove(&tid);
        }
        replies
    }

    fn handle_rrq(
        &mut self,
        src_mac: [u8; 6],
        src_ip: [u8; 4],
        src_port: u16,
        body: &[u8],
        now: Instant,
    ) -> Vec<TftpReply> {
        let fields = parse_nul_fields(body);
        if fields.len() < 2 {
            return vec![TftpReply {
                dst_mac: src_mac,
                dst_ip: src_ip,
                dst_port: src_port,
                src_port: TFTP_PORT,
                payload: encode_error(ERR_ILLEGAL_OP, "Malformed RRQ"),
            }];
        }

        let filename = fields[0];
        let mode = fields[1];
        if !mode.eq_ignore_ascii_case("octet") && !mode.eq_ignore_ascii_case("netascii") {
            return vec![TftpReply {
                dst_mac: src_mac,
                dst_ip: src_ip,
                dst_port: src_port,
                src_port: TFTP_PORT,
                payload: encode_error(ERR_ILLEGAL_OP, "Unsupported transfer mode"),
            }];
        }

        let resolved = match self.resolve_sandboxed_file(filename) {
            Ok(path) => path,
            Err((code, msg)) => {
                return vec![TftpReply {
                    dst_mac: src_mac,
                    dst_ip: src_ip,
                    dst_port: src_port,
                    src_port: TFTP_PORT,
                    payload: encode_error(code, msg),
                }];
            }
        };

        let mut file = match File::open(&resolved) {
            Ok(f) => f,
            Err(_) => {
                return vec![TftpReply {
                    dst_mac: src_mac,
                    dst_ip: src_ip,
                    dst_port: src_port,
                    src_port: TFTP_PORT,
                    payload: encode_error(ERR_FILE_NOT_FOUND, "File not found"),
                }];
            }
        };
        let file_size = match file.metadata() {
            Ok(meta) if meta.is_file() => meta.len(),
            _ => {
                return vec![TftpReply {
                    dst_mac: src_mac,
                    dst_ip: src_ip,
                    dst_port: src_port,
                    src_port: TFTP_PORT,
                    payload: encode_error(ERR_FILE_NOT_FOUND, "File not found"),
                }];
            }
        };

        if self.sessions.len() >= MAX_SESSIONS {
            self.reap_oldest_session();
        }
        let Some(tid) = self.allocate_tid() else {
            return vec![TftpReply {
                dst_mac: src_mac,
                dst_ip: src_ip,
                dst_port: src_port,
                src_port: TFTP_PORT,
                payload: encode_error(ERR_NOT_DEFINED, "Too many active TFTP sessions"),
            }];
        };

        // Parse RFC 2347 option pairs (only emit OACK if client actually requested known options).
        let mut blksize = DEFAULT_BLKSIZE;
        let mut timeout = DEFAULT_TIMEOUT;
        let mut oack_opts: Vec<(&str, String)> = Vec::new();
        let mut i = 2;
        while i + 1 < fields.len() {
            let opt = fields[i];
            let val = fields[i + 1];
            i += 2;
            if opt.eq_ignore_ascii_case("blksize") {
                if let Ok(req) = val.parse::<usize>() {
                    blksize = req.clamp(MIN_BLKSIZE, MAX_BLKSIZE);
                    oack_opts.push(("blksize", blksize.to_string()));
                }
            } else if opt.eq_ignore_ascii_case("tsize") {
                if val == "0" {
                    oack_opts.push(("tsize", file_size.to_string()));
                }
            } else if opt.eq_ignore_ascii_case("timeout")
                && let Ok(secs) = val.parse::<u64>()
            {
                let clamped = secs.clamp(MIN_TIMEOUT_SECS, MAX_TIMEOUT_SECS);
                timeout = Duration::from_secs(clamped);
                oack_opts.push(("timeout", clamped.to_string()));
            }
        }

        let (current_block, is_final_block, first_packet) = if !oack_opts.is_empty() {
            (0u16, false, encode_oack(&oack_opts))
        } else {
            match read_exact_or_eof(&mut file, blksize) {
                Ok(chunk) => {
                    let is_final = chunk.len() < blksize;
                    (1u16, is_final, encode_data(1, &chunk))
                }
                Err(_) => {
                    return vec![TftpReply {
                        dst_mac: src_mac,
                        dst_ip: src_ip,
                        dst_port: src_port,
                        src_port: TFTP_PORT,
                        payload: encode_error(ERR_NOT_DEFINED, "Host read error"),
                    }];
                }
            }
        };

        self.sessions.insert(
            tid,
            TftpSession {
                client_mac: src_mac,
                client_ip: src_ip,
                client_port: src_port,
                file,
                blksize,
                timeout,
                current_block,
                is_final_block,
                last_packet: first_packet.clone(),
                last_sent: now,
                retries: 0,
            },
        );

        vec![TftpReply {
            dst_mac: src_mac,
            dst_ip: src_ip,
            dst_port: src_port,
            src_port: tid,
            payload: first_packet,
        }]
    }

    fn allocate_tid(&mut self) -> Option<u16> {
        let range = usize::from(TID_END - TID_START) + 1;
        for _ in 0..range {
            let tid = self.next_tid;
            self.next_tid = if tid >= TID_END { TID_START } else { tid + 1 };
            if !self.sessions.contains_key(&tid) {
                return Some(tid);
            }
        }
        None
    }

    fn reap_oldest_session(&mut self) {
        if let Some(&oldest_tid) = self
            .sessions
            .iter()
            .min_by_key(|(_, sess)| sess.last_sent)
            .map(|(tid, _)| tid)
        {
            self.sessions.remove(&oldest_tid);
        }
    }

    fn resolve_sandboxed_file(&mut self, raw_name: &str) -> Result<PathBuf, (u16, &'static str)> {
        if self.canonical_root.is_none() {
            self.canonical_root = fs::canonicalize(&self.root).ok();
        }
        let Some(ref canonical_root) = self.canonical_root else {
            return Err((ERR_FILE_NOT_FOUND, "TFTP root directory unavailable"));
        };

        let trimmed = raw_name.trim_start_matches(['/', '\\']);
        if trimmed.is_empty() {
            return Err((ERR_FILE_NOT_FOUND, "Empty filename"));
        }

        let mut rel = PathBuf::new();
        for segment in trimmed.split(['/', '\\']) {
            if segment.is_empty() || segment == "." {
                continue;
            }
            if segment == ".." || segment.contains(':') || segment.contains('\0') {
                return Err((ERR_ACCESS_VIOLATION, "Access violation"));
            }
            rel.push(segment);
        }
        if rel.as_os_str().is_empty() {
            return Err((ERR_FILE_NOT_FOUND, "Empty filename"));
        }
        if rel.components().any(|c| !matches!(c, Component::Normal(_))) {
            return Err((ERR_ACCESS_VIOLATION, "Access violation"));
        }

        let candidate = canonical_root.join(&rel);
        let canonical =
            fs::canonicalize(&candidate).map_err(|_| (ERR_FILE_NOT_FOUND, "File not found"))?;
        if !canonical.starts_with(canonical_root) {
            return Err((ERR_ACCESS_VIOLATION, "Access violation"));
        }
        Ok(canonical)
    }
}

fn parse_nul_fields(data: &[u8]) -> Vec<&str> {
    let mut fields = Vec::new();
    let mut start = 0;
    for (idx, &b) in data.iter().enumerate() {
        if b == 0 {
            if let Ok(s) = std::str::from_utf8(&data[start..idx]) {
                fields.push(s);
            } else {
                return Vec::new();
            }
            start = idx + 1;
        }
    }
    fields
}

fn read_exact_or_eof(file: &mut File, max_len: usize) -> io::Result<Vec<u8>> {
    let mut buf = vec![0u8; max_len];
    let mut filled = 0;
    while filled < max_len {
        match file.read(&mut buf[filled..]) {
            Ok(0) => break,
            Ok(n) => filled += n,
            Err(err) if err.kind() == io::ErrorKind::Interrupted => continue,
            Err(err) => return Err(err),
        }
    }
    buf.truncate(filled);
    Ok(buf)
}

fn encode_data(block: u16, chunk: &[u8]) -> Vec<u8> {
    let mut pkt = Vec::with_capacity(4 + chunk.len());
    pkt.extend_from_slice(&OP_DATA.to_be_bytes());
    pkt.extend_from_slice(&block.to_be_bytes());
    pkt.extend_from_slice(chunk);
    pkt
}

fn encode_oack(options: &[(&str, String)]) -> Vec<u8> {
    let mut pkt = Vec::with_capacity(64);
    pkt.extend_from_slice(&OP_OACK.to_be_bytes());
    for (key, val) in options {
        pkt.extend_from_slice(key.as_bytes());
        pkt.push(0);
        pkt.extend_from_slice(val.as_bytes());
        pkt.push(0);
    }
    pkt
}

fn encode_error(code: u16, msg: &str) -> Vec<u8> {
    let mut pkt = Vec::with_capacity(5 + msg.len());
    pkt.extend_from_slice(&OP_ERROR.to_be_bytes());
    pkt.extend_from_slice(&code.to_be_bytes());
    pkt.extend_from_slice(msg.as_bytes());
    pkt.push(0);
    pkt
}

/// Validates that `root` exists and is a directory (used when validating switch configs).
pub fn validate_tftp_root(root: &Path) -> Result<(), String> {
    if !root.exists() {
        return Err(format!(
            "TFTP root directory '{}' does not exist.",
            root.display()
        ));
    }
    if !root.is_dir() {
        return Err(format!(
            "TFTP root '{}' is not a directory.",
            root.display()
        ));
    }
    Ok(())
}

#[cfg(test)]
mod tests {
    use super::*;
    use std::sync::atomic::{AtomicU64, Ordering};

    static NEXT_TEST_DIR: AtomicU64 = AtomicU64::new(1);

    fn temp_tftp_dir(tag: &str) -> PathBuf {
        let id = NEXT_TEST_DIR.fetch_add(1, Ordering::Relaxed);
        let dir =
            std::env::temp_dir().join(format!("rustyppc-tftp-{tag}-{}-{id}", std::process::id()));
        let _ = fs::remove_dir_all(&dir);
        fs::create_dir_all(&dir).unwrap();
        dir
    }

    fn build_rrq(filename: &str, mode: &str, opts: &[(&str, &str)]) -> Vec<u8> {
        let mut pkt = Vec::new();
        pkt.extend_from_slice(&OP_RRQ.to_be_bytes());
        pkt.extend_from_slice(filename.as_bytes());
        pkt.push(0);
        pkt.extend_from_slice(mode.as_bytes());
        pkt.push(0);
        for (k, v) in opts {
            pkt.extend_from_slice(k.as_bytes());
            pkt.push(0);
            pkt.extend_from_slice(v.as_bytes());
            pkt.push(0);
        }
        pkt
    }

    fn build_ack(block: u16) -> Vec<u8> {
        let mut pkt = Vec::with_capacity(4);
        pkt.extend_from_slice(&OP_ACK.to_be_bytes());
        pkt.extend_from_slice(&block.to_be_bytes());
        pkt
    }

    #[test]
    fn plain_rrq_sends_data_without_oack_and_terminates_exact_multiple_with_empty_block() {
        let root = temp_tftp_dir("exact");
        let payload: Vec<u8> = (0..1024u32).map(|i| (i & 0xFF) as u8).collect();
        fs::write(root.join("ofwboot.xcf"), &payload).unwrap();

        let mut srv = TftpServer::new(root.clone());
        let t0 = Instant::now();
        let mac = [0x00, 0x05, 0x02, 0x11, 0x22, 0x33];
        let ip = [10, 0, 2, 10];

        // Leading slash should be stripped just like Open Firmware requests.
        let rrq = build_rrq("/ofwboot.xcf", "octet", &[]);
        let r1 = srv.handle_packet(mac, ip, 4000, TFTP_PORT, &rrq, t0);
        assert_eq!(r1.len(), 1);
        let tid = r1[0].src_port;
        assert_ne!(tid, TFTP_PORT);
        assert!(srv.handles_port(tid));
        assert_eq!(&r1[0].payload[0..4], &[0, 3, 0, 1]); // DATA #1 (no OACK)
        assert_eq!(&r1[0].payload[4..], &payload[0..512]);

        // Duplicate/stale ACK 0 must be ignored (no premature resend).
        assert!(
            srv.handle_packet(mac, ip, 4000, tid, &build_ack(0), t0)
                .is_empty()
        );

        // ACK #1 -> DATA #2
        let r2 = srv.handle_packet(mac, ip, 4000, tid, &build_ack(1), t0);
        assert_eq!(r2.len(), 1);
        assert_eq!(&r2[0].payload[0..4], &[0, 3, 0, 2]);
        assert_eq!(&r2[0].payload[4..], &payload[512..1024]);

        // ACK #2 -> empty terminating DATA #3
        let r3 = srv.handle_packet(mac, ip, 4000, tid, &build_ack(2), t0);
        assert_eq!(r3.len(), 1);
        assert_eq!(&r3[0].payload, &[0, 3, 0, 3]);

        // ACK #3 -> session closes cleanly
        assert!(
            srv.handle_packet(mac, ip, 4000, tid, &build_ack(3), t0)
                .is_empty()
        );
        assert!(!srv.has_active_sessions());
        assert!(!srv.handles_port(tid));

        let _ = fs::remove_dir_all(&root);
    }

    #[test]
    fn rfc2347_options_negotiate_blksize_and_tsize_via_oack() {
        let root = temp_tftp_dir("oack");
        let payload = vec![0xA5u8; 2000];
        fs::write(root.join("kernel"), &payload).unwrap();

        let mut srv = TftpServer::new(root.clone());
        let t0 = Instant::now();
        let mac = [0x00, 0x05, 0x02, 0xAA, 0xBB, 0xCC];
        let ip = [10, 0, 2, 11];

        let rrq = build_rrq(
            "kernel",
            "OCTET",
            &[("blksize", "4096"), ("tsize", "0"), ("timeout", "2")],
        );
        let r0 = srv.handle_packet(mac, ip, 5000, TFTP_PORT, &rrq, t0);
        assert_eq!(r0.len(), 1);
        let tid = r0[0].src_port;
        assert_eq!(&r0[0].payload[0..2], &OP_OACK.to_be_bytes());
        let fields = parse_nul_fields(&r0[0].payload[2..]);
        assert_eq!(
            fields,
            vec!["blksize", "1468", "tsize", "2000", "timeout", "2"]
        );

        // ACK #0 triggers DATA #1 with 1468 bytes.
        let r1 = srv.handle_packet(mac, ip, 5000, tid, &build_ack(0), t0);
        assert_eq!(r1[0].payload.len(), 4 + 1468);
        assert_eq!(&r1[0].payload[0..4], &[0, 3, 0, 1]);

        // ACK #1 triggers final DATA #2 with remaining 532 bytes.
        let r2 = srv.handle_packet(mac, ip, 5000, tid, &build_ack(1), t0);
        assert_eq!(r2[0].payload.len(), 4 + 532);
        assert_eq!(&r2[0].payload[0..4], &[0, 3, 0, 2]);

        let _ = fs::remove_dir_all(&root);
    }

    #[test]
    fn retransmission_and_security_guards_work() {
        let root = temp_tftp_dir("sec");
        fs::write(root.join("small.bin"), b"hello").unwrap();

        let mut srv = TftpServer::new(root.clone());
        let t0 = Instant::now();
        let mac = [0x00, 0x05, 0x02, 0x01, 0x02, 0x03];
        let ip = [10, 0, 2, 12];

        // Path traversal rejected with Access Violation (2).
        let bad = build_rrq("../secret.txt", "octet", &[]);
        let err = srv.handle_packet(mac, ip, 6000, TFTP_PORT, &bad, t0);
        assert_eq!(&err[0].payload[0..4], &[0, 5, 0, 2]);

        // WRQ rejected with Access Violation (2).
        let mut wrq = Vec::new();
        wrq.extend_from_slice(&OP_WRQ.to_be_bytes());
        wrq.extend_from_slice(b"upload.bin\0octet\0");
        let werr = srv.handle_packet(mac, ip, 6001, TFTP_PORT, &wrq, t0);
        assert_eq!(&werr[0].payload[0..4], &[0, 5, 0, 2]);

        // Valid transfer retransmits on timeout and expires after MAX_RETRIES.
        let r0 = srv.handle_packet(
            mac,
            ip,
            6002,
            TFTP_PORT,
            &build_rrq("small.bin", "octet", &[]),
            t0,
        );
        let tid = r0[0].src_port;
        assert!(srv.tick(t0 + Duration::from_millis(500)).is_empty());
        let mut cur = t0;
        for _ in 0..MAX_RETRIES {
            cur += DEFAULT_TIMEOUT;
            let retry = srv.tick(cur);
            assert_eq!(retry.len(), 1);
            assert_eq!(retry[0].src_port, tid);
            assert_eq!(retry[0].payload, r0[0].payload);
        }
        cur += DEFAULT_TIMEOUT;
        assert!(srv.tick(cur).is_empty());
        assert!(!srv.has_active_sessions());

        let _ = fs::remove_dir_all(&root);
    }
}
