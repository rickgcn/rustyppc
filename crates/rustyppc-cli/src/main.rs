//! Headless command-line client for `RustyPPC`.
//!
//! Interacts exclusively through `rustyppc-vmm` control-plane handles and registered metadata
//! catalogs without hardcoding board or chip implementations.

mod args;
mod gdb_tcp;
mod serial;

use std::fs;
use std::io;
use std::path::Path;
use std::process::ExitCode;
use std::sync::Arc;
use std::sync::mpsc::RecvTimeoutError;
use std::time::Duration;

use clap::Parser;
use rustyppc_devices::serial::{NullSerial, SerialBackend};
use rustyppc_machine::boards::register_default_boards;
use rustyppc_machine::catalog::device::{BusKind, DeviceCatalog, DeviceCategory, ParamValue};
use rustyppc_machine::catalog::register_default_devices;
use rustyppc_machine::catalog::storage::{
    ATA_DISK_ID, ATAPI_CDROM_ID, FLOPPY_DRIVE_ID, SCSI_CDROM_ID, SCSI_DISK_ID,
};
use rustyppc_machine::machine::{BuildResources, MachineFactory};
use rustyppc_machine::spec::{MachineSpec, SlotAttachment};
use rustyppc_vmm::manager::Vmm;
use rustyppc_vmm::net::nat::{NatConfig, NetbootConfig};
use rustyppc_vmm::net::nfs::vfs::{validate_nfs_export_path, validate_nfs_root};
use rustyppc_vmm::net::switch::SwitchConfig;
use rustyppc_vmm::net::tftp::validate_tftp_root;
use rustyppc_vmm::protocol::{IdlePolicy, VmOptions, VmmEvent};
use rustyppc_vmm::rtc::current_mac_epoch_secs;
use rustyppc_vmm::storage::create_raw_disk_image;

use crate::args::{Cli, Command, NetSpec, RunArgs, SerialSpec, split_dimms_for_ram};
use crate::gdb_tcp::GdbTcpServer;
use crate::serial::{StdioSerial, TcpSerial};

fn main() -> ExitCode {
    let cli = Cli::parse();
    match run_cli(cli) {
        Ok(()) => ExitCode::SUCCESS,
        Err(msg) => {
            eprintln!("error: {msg}");
            ExitCode::FAILURE
        }
    }
}

fn create_vmm() -> Vmm {
    let mut factory = MachineFactory::new();
    register_default_boards(&mut factory);
    let mut devices = DeviceCatalog::new();
    register_default_devices(&mut devices);
    Vmm::new(factory, devices)
}

fn run_cli(cli: Cli) -> Result<(), String> {
    let mut vmm = create_vmm();
    match cli.command {
        Command::ListMachines => {
            for desc in vmm.machine_catalog().iter() {
                println!(
                    "{}  ({}) [{}]  cpus={:?} ({}..={})  ram={}..={} MiB  rom={:?}",
                    desc.id,
                    desc.name,
                    desc.year,
                    desc.cpu.allowed_models,
                    desc.cpu.min_cpus,
                    desc.cpu.max_cpus,
                    desc.memory.min_total_mib,
                    desc.memory.max_total_mib,
                    desc.rom.allowed_sizes,
                );
            }
            Ok(())
        }
        Command::CreateDisk { path, size_mib } => {
            let size_bytes = size_mib
                .checked_mul(1024 * 1024)
                .ok_or_else(|| format!("disk size {size_mib} MiB overflows u64"))?;
            create_raw_disk_image(&path, size_bytes)
                .map_err(|e| format!("failed to create disk image '{}': {e}", path.display()))?;
            println!(
                "Created raw disk image '{}' ({size_mib} MiB)",
                path.display()
            );
            Ok(())
        }
        Command::Run(args) => run_vm(&mut vmm, *args),
    }
}

fn run_vm(vmm: &mut Vmm, args: RunArgs) -> Result<(), String> {
    let desc = vmm
        .machine_catalog()
        .get(&args.machine)
        .ok_or_else(|| format!("unknown machine '{}' (run `list-machines`)", args.machine))?;

    let cpu_model = match args.cpu {
        Some(model) => model,
        None => desc
            .cpu
            .allowed_models
            .first()
            .copied()
            .ok_or_else(|| format!("machine '{}' declares no CPU models", desc.id))?
            .to_string(),
    };
    let dimm_mib = split_dimms_for_ram(args.ram, &desc.memory)?;

    let rom_bytes = fs::read(&args.rom)
        .map_err(|e| format!("failed to read ROM '{}': {e}", args.rom.display()))?;
    let rom_len = rom_bytes.len();

    let mut spec = MachineSpec::new(desc.id.0, cpu_model);
    spec.cpu_clock_mhz = args.cpu_mhz;
    spec.cpu_engine = args.cpu_engine.0;
    spec.dimm_mib = dimm_mib;
    spec.rom_size_bytes = Some(rom_len);
    if let Some(path) = &args.hda {
        spec.slots.push(
            SlotAttachment::new("ide0-master", ATA_DISK_ID.0)
                .with_param("image", ParamValue::String(path.display().to_string())),
        );
    }
    if let Some(path) = &args.hdb {
        spec.slots.push(
            SlotAttachment::new("ide0-slave", ATA_DISK_ID.0)
                .with_param("image", ParamValue::String(path.display().to_string())),
        );
    }
    if let Some(path) = &args.cdrom {
        spec.slots.push(
            SlotAttachment::new("ide1-master", ATAPI_CDROM_ID.0)
                .with_param("image", ParamValue::String(path.display().to_string()))
                .with_param("read_only", ParamValue::Bool(true)),
        );
    }
    for scsi in &args.scsi_disks {
        spec.slots.push(
            SlotAttachment::new(format!("scsi-{}", scsi.id), SCSI_DISK_ID.0)
                .with_param("image", ParamValue::String(scsi.path.display().to_string())),
        );
    }
    for scsi in &args.scsi_cdroms {
        spec.slots.push(
            SlotAttachment::new(format!("scsi-{}", scsi.id), SCSI_CDROM_ID.0)
                .with_param("image", ParamValue::String(scsi.path.display().to_string()))
                .with_param("read_only", ParamValue::Bool(true)),
        );
    }
    if let Some(path) = &args.floppy {
        let floppy_slot = desc
            .slots
            .iter()
            .find(|s| s.bus == BusKind::FLOPPY)
            .ok_or_else(|| format!("machine '{}' has no floppy drive slot", desc.id))?;
        spec.slots.push(
            SlotAttachment::new(floppy_slot.id, FLOPPY_DRIVE_ID.0)
                .with_param("image", ParamValue::String(path.display().to_string())),
        );
    }
    if let Some(personality_slot) = desc.slots.iter().find(|s| s.bus == BusKind::PERSONALITY) {
        match args.personality.as_deref() {
            Some(v) if v.eq_ignore_ascii_case("none") => {}
            Some(device_id) => {
                spec.slots
                    .push(SlotAttachment::new(personality_slot.id, device_id));
            }
            None => {
                if let Some(default_card) = vmm
                    .device_catalog()
                    .compatible_for_slot(personality_slot.bus, personality_slot.allowed_categories)
                    .into_iter()
                    .next()
                {
                    spec.slots
                        .push(SlotAttachment::new(personality_slot.id, default_card.id.0));
                }
            }
        }
    } else if let Some(ref card) = args.personality
        && !card.eq_ignore_ascii_case("none")
    {
        return Err(format!(
            "machine '{}' has no personality card slot",
            desc.id
        ));
    }
    if args.vram.is_some() || args.monitor.is_some() {
        let video_slot = desc
            .slots
            .iter()
            .find(|s| {
                s.bus == BusKind::ONBOARD && s.allowed_categories.contains(&DeviceCategory::Video)
            })
            .ok_or_else(|| {
                format!(
                    "machine '{}' has no configurable onboard video slot",
                    desc.id
                )
            })?;
        let video_dev = vmm
            .device_catalog()
            .compatible_for_slot(video_slot.bus, video_slot.allowed_categories)
            .into_iter()
            .next()
            .ok_or_else(|| {
                format!(
                    "no registered video device is compatible with slot '{}'",
                    video_slot.id
                )
            })?;
        let mut att = SlotAttachment::new(video_slot.id, video_dev.id.0);
        if let Some(vram) = args.vram {
            att = att.with_param("vram_mib", ParamValue::String(vram.to_string()));
        }
        if let Some(ref monitor) = args.monitor {
            att = att.with_param("monitor", ParamValue::String(monitor.clone()));
        }
        spec.slots.push(att);
    }

    let mut resources = BuildResources::with_rom(Arc::from(rom_bytes));
    if let Some(nvram_path) = &args.nvram
        && let Some(nvram_bytes) = read_optional_state_file(nvram_path, "NVRAM")?
    {
        resources = resources.with_nvram(nvram_bytes);
    }
    if let Some(pram_path) = &args.pram
        && let Some(pram_bytes) = read_optional_state_file(pram_path, "PRAM")?
    {
        resources = resources.with_pram(pram_bytes);
    }
    let rtc_secs = args
        .rtc_mac_secs
        .unwrap_or_else(|| current_mac_epoch_secs(args.rtc.0));
    resources = resources.with_rtc(rtc_secs);

    let serial_backend: Box<dyn SerialBackend> = match args.serial {
        SerialSpec::Stdio => Box::new(StdioSerial::spawn()),
        SerialSpec::Tcp(addr) => {
            let tcp = TcpSerial::bind(addr)
                .map_err(|e| format!("failed to bind TCP serial on {addr}: {e}"))?;
            let bound = tcp.local_addr().unwrap_or(addr);
            eprintln!("[serial] listening on tcp://{bound}");
            Box::new(tcp)
        }
        SerialSpec::Null => Box::new(NullSerial),
    };
    resources = resources.with_serial(0, serial_backend);

    if let Some(mac) = args.mac {
        resources = resources.with_net_mac("ethernet0", mac.0);
    }
    if (args.tftp_root.is_some()
        || args.boot_file.is_some()
        || args.nfs_root.is_some()
        || args.nfs_export.is_some())
        && args.net != NetSpec::Nat
    {
        return Err(
            "--tftp-root, --boot-file, --nfs-root, and --nfs-export require --net nat".to_owned(),
        );
    }
    if let Some(ref tftp_root) = args.tftp_root {
        validate_tftp_root(tftp_root)?;
    }
    if let Some(ref nfs_root) = args.nfs_root {
        validate_nfs_root(nfs_root)?;
    }
    let validated_nfs_export = match args.nfs_export.as_deref() {
        Some(raw) => Some(validate_nfs_export_path(raw)?),
        None => None,
    };

    match args.net {
        NetSpec::None => {}
        NetSpec::Nat | NetSpec::Internal => {
            let sw_cfg = match args.net {
                NetSpec::Nat => {
                    let netboot = NetbootConfig {
                        tftp_root: args.tftp_root.clone(),
                        boot_file: args
                            .boot_file
                            .as_deref()
                            .map(str::trim)
                            .filter(|s| !s.is_empty())
                            .map(str::to_owned),
                        nfs_root: args.nfs_root.clone(),
                        nfs_export_path: validated_nfs_export.clone(),
                    };
                    if let Some(ref dir) = netboot.tftp_root {
                        eprintln!("[net] TFTP root: '{}'", dir.display());
                    }
                    if let Some(ref file) = netboot.boot_file {
                        eprintln!("[net] BOOTP/DHCP boot file: '{file}'");
                    }
                    if let Some(ref dir) = netboot.nfs_root {
                        eprintln!(
                            "[net] NFS root (read-only): '{}' exported as '{}'",
                            dir.display(),
                            netboot.effective_nfs_export_path()
                        );
                    }
                    SwitchConfig::nat(
                        "CLI NAT",
                        NatConfig {
                            netboot,
                            ..NatConfig::default()
                        },
                    )
                }
                NetSpec::Internal => SwitchConfig::internal("CLI Internal"),
                NetSpec::None => unreachable!(),
            };
            let sw = vmm
                .create_switch("cli-net", sw_cfg)
                .map_err(|e| format!("failed to create virtual switch: {e}"))?;
            if let Some(ref pcap_path) = args.pcap {
                sw.start_pcap_capture(pcap_path)?;
                eprintln!("[net] capturing SPAN frames to '{}'", pcap_path.display());
            }
            resources = resources.with_net_backend("ethernet0", Box::new(sw.attach_port("cli-vm")));
        }
    }

    let mut gdb_server = match args.gdb {
        Some(addr) => {
            let srv = GdbTcpServer::bind(addr)
                .map_err(|e| format!("failed to bind GDB server on {addr}: {e}"))?;
            let bound = srv.local_addr().unwrap_or(addr);
            eprintln!("[gdb] listening on tcp://{bound}");
            Some(srv)
        }
        None => None,
    };

    let mut options = VmOptions::default();
    if args.fast_idle {
        options.idle_policy = IdlePolicy::InstantFastForward;
    }

    let (vm_id, events) = vmm
        .create_vm(&spec, resources, options)
        .map_err(|e| format!("failed to create VM: {e}"))?;

    let result = {
        let handle = vmm.vm(vm_id).expect("newly created VM exists");
        if args.wait_gdb {
            eprintln!("[vmm] {vm_id} ({}) paused waiting for GDB", desc.id);
        } else {
            handle
                .start()
                .map_err(|e| format!("failed to start VM: {e}"))?;
            eprintln!(
                "[vmm] started {vm_id} ({}, {} MiB RAM, {} KiB ROM)",
                desc.id,
                args.ram,
                rom_len / 1024
            );
        }

        let run_result = loop {
            if let Some(srv) = &mut gdb_server {
                srv.poll(handle);
            }
            match events.recv_timeout(Duration::from_millis(5)) {
                Ok(VmmEvent::PowerOff { .. }) => {
                    eprintln!("[vmm] {vm_id} powered off");
                    break Ok(());
                }
                Ok(VmmEvent::GdbOutput { bytes, .. }) => {
                    if let Some(srv) = &mut gdb_server {
                        srv.send_async(&bytes);
                    }
                }
                Ok(VmmEvent::BreakpointHit { cpu, pc, .. }) => {
                    eprintln!("[vmm] breakpoint hit on cpu{} at {pc}", cpu.0);
                }
                Ok(VmmEvent::Faulted {
                    reason, trace_dump, ..
                }) => {
                    eprintln!("[vmm] FAULT: {reason}\n{trace_dump}");
                    break Err(reason);
                }
                Ok(VmmEvent::MediaEjected { slot_id, .. }) => {
                    eprintln!("[vmm] guest ejected media from slot '{slot_id}'");
                }
                Ok(VmmEvent::StateChanged { .. } | VmmEvent::Telemetry { .. }) => {}
                Err(RecvTimeoutError::Timeout) => {}
                Err(RecvTimeoutError::Disconnected) => break Ok(()),
            }
        };

        let persist_result = persist_vm_state(handle, args.nvram.as_deref(), args.pram.as_deref());
        run_result.and(persist_result)
    };

    let _ = vmm.destroy_vm(vm_id);
    result
}

fn read_optional_state_file(path: &Path, label: &str) -> Result<Option<Vec<u8>>, String> {
    match fs::read(path) {
        Ok(bytes) => Ok(Some(bytes)),
        Err(err) if err.kind() == io::ErrorKind::NotFound => {
            eprintln!(
                "[state] {label} file '{}' not found; starting blank and saving on exit",
                path.display()
            );
            Ok(None)
        }
        Err(err) => Err(format!(
            "failed to read {label} '{}': {err}",
            path.display()
        )),
    }
}

fn persist_vm_state(
    handle: &rustyppc_vmm::handle::VmHandle,
    nvram_path: Option<&Path>,
    pram_path: Option<&Path>,
) -> Result<(), String> {
    if let Some(path) = nvram_path
        && let Some(bytes) = handle
            .export_nvram()
            .map_err(|e| format!("failed to export NVRAM: {e}"))?
    {
        if let Some(parent) = path.parent().filter(|p| !p.as_os_str().is_empty()) {
            fs::create_dir_all(parent).map_err(|e| {
                format!(
                    "failed to create NVRAM directory '{}': {e}",
                    parent.display()
                )
            })?;
        }
        fs::write(path, &bytes)
            .map_err(|e| format!("failed to write NVRAM '{}': {e}", path.display()))?;
        eprintln!(
            "[state] saved {} bytes of NVRAM to '{}'",
            bytes.len(),
            path.display()
        );
    }
    if let Some(path) = pram_path
        && let Some(bytes) = handle
            .export_pram()
            .map_err(|e| format!("failed to export PRAM: {e}"))?
    {
        if let Some(parent) = path.parent().filter(|p| !p.as_os_str().is_empty()) {
            fs::create_dir_all(parent).map_err(|e| {
                format!(
                    "failed to create PRAM directory '{}': {e}",
                    parent.display()
                )
            })?;
        }
        fs::write(path, &bytes)
            .map_err(|e| format!("failed to write PRAM '{}': {e}", path.display()))?;
        eprintln!(
            "[state] saved {} bytes of PRAM to '{}'",
            bytes.len(),
            path.display()
        );
    }
    Ok(())
}
