//! Zero-dependency big-endian `XDR` (RFC 4506) and `ONC RPC` v2 (RFC 5531) wire codecs.

/// `ONC RPC` version 2 protocol identifier.
pub const RPC_VERSION: u32 = 2;

/// `ONC RPC` message direction (`CALL`).
pub const MSG_CALL: u32 = 0;
/// `ONC RPC` message direction (`REPLY`).
pub const MSG_REPLY: u32 = 1;

/// `ONC RPC` reply status (`MSG_ACCEPTED`).
pub const REPLY_ACCEPTED: u32 = 0;
/// `ONC RPC` reply status (`MSG_DENIED`).
pub const REPLY_DENIED: u32 = 1;

/// `ONC RPC` accept status codes.
pub const ACCEPT_SUCCESS: u32 = 0;
pub const ACCEPT_PROG_UNAVAIL: u32 = 1;
pub const ACCEPT_PROG_MISMATCH: u32 = 2;
pub const ACCEPT_PROC_UNAVAIL: u32 = 3;
pub const ACCEPT_GARBAGE_ARGS: u32 = 4;

/// `ONC RPC` reject status (`RPC_MISMATCH`).
pub const REJECT_RPC_MISMATCH: u32 = 0;

/// `ONC RPC` authentication flavors.
pub const AUTH_NONE: u32 = 0;
pub const AUTH_SYS: u32 = 1;

/// Cursor-based `XDR` deserializer enforcing 4-byte alignment.
pub struct XdrReader<'a> {
    buf: &'a [u8],
    pos: usize,
}

impl<'a> XdrReader<'a> {
    pub const fn new(buf: &'a [u8]) -> Self {
        Self { buf, pos: 0 }
    }

    pub fn read_u32(&mut self) -> Option<u32> {
        let end = self.pos.checked_add(4)?;
        let bytes: [u8; 4] = self.buf.get(self.pos..end)?.try_into().ok()?;
        self.pos = end;
        Some(u32::from_be_bytes(bytes))
    }

    pub fn read_u64(&mut self) -> Option<u64> {
        let hi = u64::from(self.read_u32()?);
        let lo = u64::from(self.read_u32()?);
        Some((hi << 32) | lo)
    }

    /// Reads a fixed-length opaque byte array and consumes its `XDR` 4-byte padding.
    pub fn read_fixed_opaque(&mut self, len: usize) -> Option<&'a [u8]> {
        let end = self.pos.checked_add(len)?;
        let slice = self.buf.get(self.pos..end)?;
        let pad = (4 - (len % 4)) % 4;
        let padded_end = end.checked_add(pad)?;
        if padded_end > self.buf.len() {
            return None;
        }
        self.pos = padded_end;
        Some(slice)
    }

    /// Reads a variable-length `XDR` opaque byte slice (`u32` length + payload + padding).
    pub fn read_opaque(&mut self) -> Option<&'a [u8]> {
        let len = self.read_u32()? as usize;
        self.read_fixed_opaque(len)
    }

    /// Reads a variable-length `XDR` UTF-8 string.
    pub fn read_string(&mut self) -> Option<&'a str> {
        let bytes = self.read_opaque()?;
        std::str::from_utf8(bytes).ok()
    }

    /// Skips an `ONC RPC` `opaque_auth` structure (`flavor: u32`, `body: opaque`).
    pub fn skip_auth(&mut self) -> Option<()> {
        let _flavor = self.read_u32()?;
        let _body = self.read_opaque()?;
        Some(())
    }
}

/// Growable `XDR` serializer enforcing 4-byte alignment.
pub struct XdrWriter {
    buf: Vec<u8>,
}

impl XdrWriter {
    pub fn with_capacity(cap: usize) -> Self {
        Self {
            buf: Vec::with_capacity(cap),
        }
    }

    pub fn len(&self) -> usize {
        self.buf.len()
    }

    pub fn is_empty(&self) -> bool {
        self.buf.is_empty()
    }

    pub fn into_vec(self) -> Vec<u8> {
        self.buf
    }

    pub fn write_u32(&mut self, value: u32) {
        self.buf.extend_from_slice(&value.to_be_bytes());
    }

    pub fn write_u64(&mut self, value: u64) {
        self.buf.extend_from_slice(&value.to_be_bytes());
    }

    pub fn write_bool(&mut self, value: bool) {
        self.write_u32(u32::from(value));
    }

    /// Writes a fixed-length opaque byte slice padded with zeroes to a 4-byte boundary.
    pub fn write_fixed_opaque(&mut self, bytes: &[u8]) {
        self.buf.extend_from_slice(bytes);
        let pad = (4 - (bytes.len() % 4)) % 4;
        for _ in 0..pad {
            self.buf.push(0);
        }
    }

    /// Writes a variable-length `XDR` opaque byte slice (`u32` length + bytes + padding).
    pub fn write_opaque(&mut self, bytes: &[u8]) {
        self.write_u32(bytes.len() as u32);
        self.write_fixed_opaque(bytes);
    }

    /// Writes a variable-length `XDR` string.
    pub fn write_string(&mut self, text: &str) {
        self.write_opaque(text.as_bytes());
    }
}

/// Decoded `ONC RPC` v2 call header.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct RpcCallHeader {
    pub xid: u32,
    pub rpcvers: u32,
    pub prog: u32,
    pub vers: u32,
    pub proc: u32,
}

/// Parses an `ONC RPC` `CALL` header from `r`, returning `None` if malformed or not a `CALL`.
pub fn decode_rpc_call(r: &mut XdrReader<'_>) -> Option<RpcCallHeader> {
    let xid = r.read_u32()?;
    let msg_type = r.read_u32()?;
    if msg_type != MSG_CALL {
        return None;
    }
    let rpcvers = r.read_u32()?;
    let prog = r.read_u32()?;
    let vers = r.read_u32()?;
    let proc = r.read_u32()?;
    r.skip_auth()?;
    r.skip_auth()?;
    Some(RpcCallHeader {
        xid,
        rpcvers,
        prog,
        vers,
        proc,
    })
}

/// Writes an `ONC RPC` `REPLY` header with `MSG_ACCEPTED` and `AUTH_NONE` verifier.
pub fn write_rpc_accepted(w: &mut XdrWriter, xid: u32, accept_stat: u32) {
    w.write_u32(xid);
    w.write_u32(MSG_REPLY);
    w.write_u32(REPLY_ACCEPTED);
    w.write_u32(AUTH_NONE);
    w.write_u32(0); // verifier length
    w.write_u32(accept_stat);
}

/// Builds an `ONC RPC` `PROG_MISMATCH` reply advertising `[low..=high]`.
pub fn rpc_prog_mismatch(xid: u32, low: u32, high: u32) -> Vec<u8> {
    let mut w = XdrWriter::with_capacity(32);
    write_rpc_accepted(&mut w, xid, ACCEPT_PROG_MISMATCH);
    w.write_u32(low);
    w.write_u32(high);
    w.into_vec()
}

/// Builds an `ONC RPC` `RPC_MISMATCH` reply advertising version 2.
pub fn rpc_version_mismatch(xid: u32) -> Vec<u8> {
    let mut w = XdrWriter::with_capacity(24);
    w.write_u32(xid);
    w.write_u32(MSG_REPLY);
    w.write_u32(REPLY_DENIED);
    w.write_u32(REJECT_RPC_MISMATCH);
    w.write_u32(RPC_VERSION);
    w.write_u32(RPC_VERSION);
    w.into_vec()
}
