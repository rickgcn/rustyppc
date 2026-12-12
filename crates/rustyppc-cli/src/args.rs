//! Command-line argument definitions and metadata-driven DIMM allocation helpers.

use std::net::SocketAddr;
use std::path::PathBuf;
use std::str::FromStr;

use clap::{Args, Parser, Subcommand};
use rustyppc_machine::catalog::machine::MemoryTopology;
use rustyppc_machine::spec::CpuEngine;
use rustyppc_vmm::rtc::RtcClockMode;

/// Headless command-line client driving `rustyppc-vmm`.
#[derive(Debug, Parser)]
#[command(name = "rustyppc-cli", about = "Headless CLI client for RustyPPC")]
pub struct Cli {
    #[command(subcommand)]
    pub command: Command,
}

#[derive(Debug, Subcommand)]
pub enum Command {
    /// Lists all registered machine boards and their hardware constraints.
    ListMachines,
    /// Creates a new zero-filled sparse raw disk image.
    CreateDisk {
        /// Output path for the new `.img` disk image (must not already exist).
        #[arg(long)]
        path: PathBuf,
        /// Disk capacity in MiB (1 MiB = 1,048,576 bytes).
        #[arg(long)]
        size_mib: u64,
    },
    /// Boots a virtual machine from a firmware ROM image.
    Run(Box<RunArgs>),
}

#[derive(Debug, Args)]
pub struct RunArgs {
    /// Registered machine board identifier (see `list-machines`).
    #[arg(long, default_value = "apple.gossamer-rev-bc")]
    pub machine: String,

    /// CPU model override (defaults to the machine's first allowed model).
    #[arg(long)]
    pub cpu: Option<String>,

    /// Optional nominal CPU clock speed in MHz (for example `233`, `266`, `300`, or `333`).
    #[arg(long)]
    pub cpu_mhz: Option<u32>,

    /// CPU execution engine (`jit` or `interpreter`).
    #[arg(long = "cpu-engine", default_value = "jit")]
    pub cpu_engine: CpuEngineArg,

    /// Optional personality card device ID (or `none` to leave the personality slot empty).
    #[arg(long)]
    pub personality: Option<String>,

    /// Path to the firmware ROM image file.
    #[arg(long)]
    pub rom: PathBuf,

    /// Optional path to a persistent NVRAM image file (created on exit if absent).
    #[arg(long)]
    pub nvram: Option<PathBuf>,

    /// Optional path to a persistent PRAM image file (created on exit if absent).
    #[arg(long)]
    pub pram: Option<PathBuf>,

    /// Optional raw disk image attached to internal IDE 0 Master (`storage.ata-disk`).
    #[arg(long)]
    pub hda: Option<PathBuf>,

    /// Optional raw disk image attached to internal IDE 0 Slave (`storage.ata-disk`).
    #[arg(long)]
    pub hdb: Option<PathBuf>,

    /// Optional read-only CD-ROM image (`.iso` / `.toast` / raw `.dmg`) attached to IDE 1 Master.
    #[arg(long)]
    pub cdrom: Option<PathBuf>,

    /// Optional SCSI-2 hard disk (`<0..=6>:<path>`); may be passed multiple times.
    #[arg(long = "scsi-disk")]
    pub scsi_disks: Vec<ScsiAttachArg>,

    /// Optional SCSI-2 CD-ROM (`<0..=6>:<path>`); may be passed multiple times.
    #[arg(long = "scsi-cdrom")]
    pub scsi_cdroms: Vec<ScsiAttachArg>,

    /// Optional 1.44 MB raw floppy image (`.img` / `.dsk` / `.flp`) attached to the internal floppy drive.
    #[arg(long)]
    pub floppy: Option<PathBuf>,

    /// Total system RAM in MiB, distributed across the board's DIMM slots.
    #[arg(long, default_value_t = 128)]
    pub ram: u32,

    /// Optional onboard video memory size in MiB (for example `2`, `4`, or `6`).
    #[arg(long)]
    pub vram: Option<u32>,

    /// Optional attached monitor preset (`ddc-multisync`, `apple-ms20`, `apple-ms17`, `apple-13-rgb`, `vga-multisync`, or `none`).
    #[arg(long)]
    pub monitor: Option<String>,

    /// Host RTC clock source at boot (`utc` or `local`, overridden by `--rtc-mac-secs`).
    #[arg(long = "rtc", default_value = "utc")]
    pub rtc: RtcClockArg,

    /// Optional explicit Macintosh-epoch RTC timestamp (seconds since 1904-01-01).
    #[arg(long)]
    pub rtc_mac_secs: Option<u32>,

    /// Serial port 0 backend (`stdio`, `tcp:<ip:port>`, or `null`).
    #[arg(long, default_value = "stdio")]
    pub serial: SerialSpec,

    /// Network virtual switch attachment (`none`, `nat`, or `internal`).
    #[arg(long, default_value = "none")]
    pub net: NetSpec,

    /// Optional Ethernet MAC address override (`XX:XX:XX:XX:XX:XX`).
    #[arg(long)]
    pub mac: Option<MacAddrArg>,

    /// Optional `.pcap` capture output path mirroring all frames on the virtual switch.
    #[arg(long)]
    pub pcap: Option<PathBuf>,

    /// Optional host directory served over TFTP (UDP 69, requires `--net nat`).
    #[arg(long = "tftp-root")]
    pub tftp_root: Option<PathBuf>,

    /// Optional default boot filename advertised via BOOTP/DHCP (requires `--net nat`).
    #[arg(long = "boot-file")]
    pub boot_file: Option<String>,

    /// Optional host directory exported read-only over NFS v2/v3 (UDP 111/2049/2050, requires `--net nat`).
    #[arg(long = "nfs-root")]
    pub nfs_root: Option<PathBuf>,

    /// Optional NFS export path advertised in MOUNT and BOOTP/DHCP Option 17 (default `/export`).
    #[arg(long = "nfs-export")]
    pub nfs_export: Option<String>,

    /// Optional GDB Remote Serial Protocol TCP listen address (for example `127.0.0.1:1234`).
    #[arg(long)]
    pub gdb: Option<SocketAddr>,

    /// Leave the VM stopped at the reset vector until GDB issues continue or step.
    #[arg(long, default_value_t = false)]
    pub wait_gdb: bool,

    /// Fast-forward idle periods immediately instead of real-time parking.
    #[arg(long, default_value_t = false)]
    pub fast_idle: bool,
}

/// Parsed `--cpu-engine` CLI argument (`jit` or `interpreter`).
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct CpuEngineArg(pub CpuEngine);

impl FromStr for CpuEngineArg {
    type Err = String;

    fn from_str(s: &str) -> Result<Self, Self::Err> {
        CpuEngine::parse(s)
            .map(Self)
            .ok_or_else(|| format!("invalid CPU engine '{s}'; expected 'jit' or 'interpreter'"))
    }
}

/// Parsed `--rtc` CLI argument (`utc` or `local`).
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct RtcClockArg(pub RtcClockMode);

impl FromStr for RtcClockArg {
    type Err = String;

    fn from_str(s: &str) -> Result<Self, Self::Err> {
        RtcClockMode::parse(s)
            .map(Self)
            .ok_or_else(|| format!("invalid RTC mode '{s}'; expected 'utc' or 'local'"))
    }
}

/// Parsed `<id>:<path>` SCSI target attachment CLI argument (`id` in `0..=6`).
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct ScsiAttachArg {
    pub id: u8,
    pub path: PathBuf,
}

impl FromStr for ScsiAttachArg {
    type Err = String;

    fn from_str(s: &str) -> Result<Self, Self::Err> {
        let Some((id_str, path_str)) = s.split_once(':') else {
            return Err(format!(
                "invalid SCSI attachment '{s}'; expected '<0..=6>:<path>'"
            ));
        };
        let id = id_str
            .parse::<u8>()
            .map_err(|_| format!("invalid SCSI target ID '{id_str}'; expected 0..=6"))?;
        if id >= 7 {
            return Err(format!(
                "SCSI target ID {id} out of range; expected 0..=6 (ID 7 is host initiator)"
            ));
        }
        if path_str.trim().is_empty() {
            return Err(format!("missing image path in SCSI attachment '{s}'"));
        }
        Ok(Self {
            id,
            path: PathBuf::from(path_str),
        })
    }
}

/// Host attachment mode for a guest network interface.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum NetSpec {
    None,
    Nat,
    Internal,
}

impl FromStr for NetSpec {
    type Err = String;

    fn from_str(s: &str) -> Result<Self, Self::Err> {
        if s.eq_ignore_ascii_case("none") {
            Ok(Self::None)
        } else if s.eq_ignore_ascii_case("nat") {
            Ok(Self::Nat)
        } else if s.eq_ignore_ascii_case("internal") {
            Ok(Self::Internal)
        } else {
            Err(format!(
                "unsupported net mode '{s}'; expected 'none', 'nat', or 'internal'"
            ))
        }
    }
}

/// Parsed 6-byte Ethernet MAC address CLI argument (`XX:XX:XX:XX:XX:XX`).
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct MacAddrArg(pub [u8; 6]);

impl FromStr for MacAddrArg {
    type Err = String;

    fn from_str(s: &str) -> Result<Self, Self::Err> {
        let parts: Vec<&str> = s.split([':', '-']).collect();
        if parts.len() != 6 {
            return Err(format!(
                "invalid MAC address '{s}'; expected 6 hex octets like 00:05:02:11:22:33"
            ));
        }
        let mut out = [0u8; 6];
        for (i, part) in parts.iter().enumerate() {
            if part.len() != 2 {
                return Err(format!("invalid MAC octet '{part}' in '{s}'"));
            }
            out[i] = u8::from_str_radix(part, 16)
                .map_err(|_| format!("invalid hex octet '{part}' in '{s}'"))?;
        }
        Ok(Self(out))
    }
}

/// Host attachment mode for a guest serial channel.
#[derive(Debug, Clone, PartialEq, Eq)]
pub enum SerialSpec {
    Stdio,
    Tcp(SocketAddr),
    Null,
}

impl FromStr for SerialSpec {
    type Err = String;

    fn from_str(s: &str) -> Result<Self, Self::Err> {
        if s.eq_ignore_ascii_case("stdio") {
            return Ok(Self::Stdio);
        }
        if s.eq_ignore_ascii_case("null") {
            return Ok(Self::Null);
        }
        if let Some(addr_str) = s.strip_prefix("tcp:") {
            let addr = addr_str
                .parse::<SocketAddr>()
                .map_err(|e| format!("invalid TCP serial address '{addr_str}': {e}"))?;
            return Ok(Self::Tcp(addr));
        }
        Err(format!(
            "unsupported serial mode '{s}'; expected 'stdio', 'tcp:<ip:port>', or 'null'"
        ))
    }
}

/// Packs `total_mib` across `topology.dimm_slots` using only sizes in `topology.allowed_dimm_mib`.
///
/// Uses a bounded recursive search over non-increasing slot sizes so combinations such as
/// `96 MiB = [64, 32, 0]` or `384 MiB = [256, 128, 0]` resolve cleanly without hardcoding any
/// specific board's DIMM layout.
pub fn split_dimms_for_ram(total_mib: u32, topology: &MemoryTopology) -> Result<Vec<u32>, String> {
    if total_mib < topology.min_total_mib || total_mib > topology.max_total_mib {
        return Err(format!(
            "requested RAM {total_mib} MiB is outside board range {}..={} MiB",
            topology.min_total_mib, topology.max_total_mib
        ));
    }

    let mut sizes: Vec<u32> = topology.allowed_dimm_mib.to_vec();
    sizes.sort_unstable_by(|a, b| b.cmp(a));
    sizes.dedup();

    let mut chosen = Vec::with_capacity(topology.dimm_slots);
    if pack_slots(total_mib, topology.dimm_slots, &sizes, 0, &mut chosen) {
        return Ok(chosen);
    }

    Err(format!(
        "cannot represent {total_mib} MiB across {} DIMM slot(s) using allowed sizes {:?}",
        topology.dimm_slots, topology.allowed_dimm_mib
    ))
}

fn pack_slots(
    remaining: u32,
    slots_left: usize,
    sizes_desc: &[u32],
    start_idx: usize,
    chosen: &mut Vec<u32>,
) -> bool {
    if slots_left == 0 {
        return remaining == 0;
    }
    for (idx, &size) in sizes_desc.iter().enumerate().skip(start_idx) {
        if size > remaining {
            continue;
        }
        chosen.push(size);
        if pack_slots(remaining - size, slots_left - 1, sizes_desc, idx, chosen) {
            return true;
        }
        chosen.pop();
    }
    false
}

#[cfg(test)]
mod tests {
    use super::*;

    const TEST_MEM: MemoryTopology = MemoryTopology {
        dimm_slots: 3,
        allowed_dimm_mib: &[0, 16, 32, 64, 128, 256],
        min_total_mib: 32,
        max_total_mib: 768,
    };

    #[test]
    fn parses_serial_specs_and_cli_run_flags() {
        assert_eq!(SerialSpec::from_str("stdio").unwrap(), SerialSpec::Stdio);
        assert_eq!(SerialSpec::from_str("null").unwrap(), SerialSpec::Null);
        assert_eq!(
            SerialSpec::from_str("tcp:127.0.0.1:4444").unwrap(),
            SerialSpec::Tcp("127.0.0.1:4444".parse().unwrap())
        );
        assert!(SerialSpec::from_str("usb:0").is_err());
        assert_eq!(NetSpec::from_str("nat").unwrap(), NetSpec::Nat);
        assert_eq!(NetSpec::from_str("internal").unwrap(), NetSpec::Internal);
        assert_eq!(NetSpec::from_str("none").unwrap(), NetSpec::None);
        assert!(NetSpec::from_str("bridge").is_err());
        assert_eq!(
            MacAddrArg::from_str("00:05:02:AA:BB:CC").unwrap().0,
            [0x00, 0x05, 0x02, 0xAA, 0xBB, 0xCC]
        );
        assert!(MacAddrArg::from_str("00:05:02").is_err());
        assert_eq!(
            CpuEngineArg::from_str("jit").unwrap(),
            CpuEngineArg(CpuEngine::Jit)
        );
        assert_eq!(
            CpuEngineArg::from_str("interpreter").unwrap(),
            CpuEngineArg(CpuEngine::Interpreter)
        );
        assert!(CpuEngineArg::from_str("aot").is_err());

        let cli = Cli::try_parse_from([
            "rustyppc-cli",
            "run",
            "--rom",
            "fw.rom",
            "--ram",
            "256",
            "--cpu-mhz",
            "333",
            "--cpu-engine",
            "interpreter",
            "--personality",
            "none",
            "--vram",
            "4",
            "--monitor",
            "apple-ms17",
            "--hda",
            "disk0.img",
            "--hdb",
            "disk1.img",
            "--cdrom",
            "macos9.iso",
            "--scsi-disk",
            "0:scsi0.img",
            "--scsi-cdrom",
            "3:scsi3.iso",
            "--floppy",
            "boot.img",
            "--rtc",
            "local",
            "--serial",
            "tcp:127.0.0.1:4444",
            "--net",
            "nat",
            "--mac",
            "00:05:02:12:34:56",
            "--pcap",
            "capture.pcap",
            "--tftp-root",
            "tftpboot",
            "--boot-file",
            "ofwboot.xcf",
            "--nfs-root",
            "nfsroot",
            "--nfs-export",
            "/export/netbsd",
            "--gdb",
            "127.0.0.1:1234",
            "--wait-gdb",
        ])
        .unwrap();
        match cli.command {
            Command::Run(args) => {
                assert_eq!(args.machine, "apple.gossamer-rev-bc");
                assert_eq!(args.ram, 256);
                assert_eq!(args.cpu_mhz, Some(333));
                assert_eq!(args.cpu_engine, CpuEngineArg(CpuEngine::Interpreter));
                assert_eq!(args.personality.as_deref(), Some("none"));
                assert_eq!(args.vram, Some(4));
                assert_eq!(args.monitor.as_deref(), Some("apple-ms17"));
                assert_eq!(args.hda, Some(PathBuf::from("disk0.img")));
                assert_eq!(args.hdb, Some(PathBuf::from("disk1.img")));
                assert_eq!(args.cdrom, Some(PathBuf::from("macos9.iso")));
                assert_eq!(
                    args.scsi_disks,
                    vec![ScsiAttachArg {
                        id: 0,
                        path: PathBuf::from("scsi0.img")
                    }]
                );
                assert_eq!(
                    args.scsi_cdroms,
                    vec![ScsiAttachArg {
                        id: 3,
                        path: PathBuf::from("scsi3.iso")
                    }]
                );
                assert_eq!(args.floppy, Some(PathBuf::from("boot.img")));
                assert_eq!(args.rtc, RtcClockArg(RtcClockMode::HostLocal));
                assert_eq!(args.net, NetSpec::Nat);
                assert_eq!(
                    args.mac,
                    Some(MacAddrArg([0x00, 0x05, 0x02, 0x12, 0x34, 0x56]))
                );
                assert_eq!(args.pcap, Some(PathBuf::from("capture.pcap")));
                assert_eq!(args.tftp_root, Some(PathBuf::from("tftpboot")));
                assert_eq!(args.boot_file.as_deref(), Some("ofwboot.xcf"));
                assert_eq!(args.nfs_root, Some(PathBuf::from("nfsroot")));
                assert_eq!(args.nfs_export.as_deref(), Some("/export/netbsd"));
                assert!(args.wait_gdb);
                assert_eq!(args.gdb, Some("127.0.0.1:1234".parse().unwrap()));
            }
            _ => panic!("expected run subcommand"),
        }

        let mk = Cli::try_parse_from([
            "rustyppc-cli",
            "create-disk",
            "--path",
            "new.img",
            "--size-mib",
            "2048",
        ])
        .unwrap();
        match mk.command {
            Command::CreateDisk { path, size_mib } => {
                assert_eq!(path, PathBuf::from("new.img"));
                assert_eq!(size_mib, 2048);
            }
            _ => panic!("expected create-disk subcommand"),
        }
    }

    #[test]
    fn splits_ram_across_board_dimm_topology() {
        assert_eq!(split_dimms_for_ram(32, &TEST_MEM).unwrap(), vec![32, 0, 0]);
        assert_eq!(split_dimms_for_ram(96, &TEST_MEM).unwrap(), vec![64, 32, 0]);
        assert_eq!(
            split_dimms_for_ram(384, &TEST_MEM).unwrap(),
            vec![256, 128, 0]
        );
        assert_eq!(
            split_dimms_for_ram(768, &TEST_MEM).unwrap(),
            vec![256, 256, 256]
        );
        assert!(split_dimms_for_ram(16, &TEST_MEM).is_err());
        assert!(split_dimms_for_ram(100, &TEST_MEM).is_err());
    }
}
