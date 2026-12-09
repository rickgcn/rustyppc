//! Command-line argument definitions and metadata-driven DIMM allocation helpers.

use std::net::SocketAddr;
use std::path::PathBuf;
use std::str::FromStr;

use clap::{Args, Parser, Subcommand};
use rustyppc_machine::catalog::machine::MemoryTopology;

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

    /// Total system RAM in MiB, distributed across the board's DIMM slots.
    #[arg(long, default_value_t = 128)]
    pub ram: u32,

    /// Optional initial Macintosh-epoch RTC timestamp (seconds since 1904-01-01).
    #[arg(long)]
    pub rtc_mac_secs: Option<u32>,

    /// Serial port 0 backend (`stdio`, `tcp:<ip:port>`, or `null`).
    #[arg(long, default_value = "stdio")]
    pub serial: SerialSpec,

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

        let cli = Cli::try_parse_from([
            "rustyppc-cli",
            "run",
            "--rom",
            "fw.rom",
            "--ram",
            "256",
            "--hda",
            "disk0.img",
            "--hdb",
            "disk1.img",
            "--cdrom",
            "macos9.iso",
            "--serial",
            "tcp:127.0.0.1:4444",
            "--gdb",
            "127.0.0.1:1234",
            "--wait-gdb",
        ])
        .unwrap();
        match cli.command {
            Command::Run(args) => {
                assert_eq!(args.machine, "apple.gossamer-rev-bc");
                assert_eq!(args.ram, 256);
                assert_eq!(args.hda, Some(PathBuf::from("disk0.img")));
                assert_eq!(args.hdb, Some(PathBuf::from("disk1.img")));
                assert_eq!(args.cdrom, Some(PathBuf::from("macos9.iso")));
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
