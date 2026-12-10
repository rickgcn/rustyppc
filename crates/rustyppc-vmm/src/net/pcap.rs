//! Zero-dependency standard `libpcap` (`LINKTYPE_ETHERNET`) SPAN capture writer.

use std::fs::File;
use std::io::{self, BufWriter, Write};
use std::path::{Path, PathBuf};
use std::time::{SystemTime, UNIX_EPOCH};

const PCAP_MAGIC_LE: u32 = 0xA1B2_C3D4;
const PCAP_VERSION_MAJOR: u16 = 2;
const PCAP_VERSION_MINOR: u16 = 4;
const PCAP_SNAPLEN: u32 = 65535;
const LINKTYPE_ETHERNET: u32 = 1;

/// Appends raw Layer 2 Ethernet frames to a standard `.pcap` file readable by Wireshark/tcpdump.
pub struct PcapWriter {
    path: PathBuf,
    out: BufWriter<File>,
    packets_written: u64,
}

impl PcapWriter {
    /// Creates (or truncates) `path` and writes the 24-byte `libpcap` global header.
    pub fn create(path: impl AsRef<Path>) -> io::Result<Self> {
        let path = path.as_ref().to_path_buf();
        let file = File::create(&path)?;
        let mut out = BufWriter::new(file);

        // Standard 24-byte libpcap little-endian header.
        let mut hdr = [0u8; 24];
        hdr[0..4].copy_from_slice(&PCAP_MAGIC_LE.to_le_bytes());
        hdr[4..6].copy_from_slice(&PCAP_VERSION_MAJOR.to_le_bytes());
        hdr[6..8].copy_from_slice(&PCAP_VERSION_MINOR.to_le_bytes());
        // thiszone (8..12) = 0, sigfigs (12..16) = 0
        hdr[16..20].copy_from_slice(&PCAP_SNAPLEN.to_le_bytes());
        hdr[20..24].copy_from_slice(&LINKTYPE_ETHERNET.to_le_bytes());
        out.write_all(&hdr)?;
        out.flush()?;

        Ok(Self {
            path,
            out,
            packets_written: 0,
        })
    }

    pub fn path(&self) -> &Path {
        &self.path
    }

    pub const fn packets_written(&self) -> u64 {
        self.packets_written
    }

    /// Writes one Ethernet frame record with the current wall-clock microsecond timestamp.
    pub fn write_packet(&mut self, frame: &[u8]) -> io::Result<()> {
        let dur = SystemTime::now()
            .duration_since(UNIX_EPOCH)
            .unwrap_or_default();
        let ts_sec = dur.as_secs().min(u64::from(u32::MAX)) as u32;
        let ts_usec = dur.subsec_micros();
        let orig_len = frame.len().min(u32::MAX as usize) as u32;
        let incl_len = orig_len.min(PCAP_SNAPLEN);

        let mut rec = [0u8; 16];
        rec[0..4].copy_from_slice(&ts_sec.to_le_bytes());
        rec[4..8].copy_from_slice(&ts_usec.to_le_bytes());
        rec[8..12].copy_from_slice(&incl_len.to_le_bytes());
        rec[12..16].copy_from_slice(&orig_len.to_le_bytes());
        self.out.write_all(&rec)?;
        self.out.write_all(&frame[..incl_len as usize])?;
        self.out.flush()?;
        self.packets_written = self.packets_written.saturating_add(1);
        Ok(())
    }
}
