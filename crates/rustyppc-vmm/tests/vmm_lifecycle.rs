use std::sync::Arc;
use std::sync::mpsc::Receiver;
use std::time::Duration;

use rustyppc_core::addr::{AddrRange, EffAddr};
use rustyppc_core::bus::{BusFault, BusResult, MmioDevice};
use rustyppc_core::endian::AccessSize;
use rustyppc_core::irq::{CpuId, InterruptController, IrqId};
use rustyppc_core::snapshot::{
    SnapshotError, SnapshotReader, SnapshotResult, SnapshotWriter, Snapshotable,
};
use rustyppc_core::time::{ClockDomain, VirtTime};
use rustyppc_cpu::cpu::{Cpu, StepStatus};
use rustyppc_cpu::ppc::{Ppc32Cpu, mpc750};
use rustyppc_debug::gdb::encode_packet;
use rustyppc_machine::catalog::device::DeviceCatalog;
use rustyppc_machine::catalog::machine::{
    CpuTopology, MachineDescriptor, MachineFamily, MachineId, MemoryTopology, RomSpec,
};
use rustyppc_machine::machine::{
    BuildError, BuildResources, Machine, MachineBuilder, MachineFactory, StepOutcome,
};
use rustyppc_machine::runtime::address_space::AddressSpace;
use rustyppc_machine::runtime::memory::GuestMemory;
use rustyppc_machine::runtime::power::{PowerControl, PowerRequest};
use rustyppc_machine::runtime::scheduler::EventScheduler;
use rustyppc_machine::spec::MachineSpec;
use rustyppc_vmm::error::VmmError;
use rustyppc_vmm::manager::Vmm;
use rustyppc_vmm::protocol::{IdlePolicy, VmOptions, VmmEvent};
use rustyppc_vmm::state::VmState;

const ROM_SIZE: usize = 0x1000;
const RAM_SIZE: usize = 0x4000;
const POWER_MMIO: u64 = 0xF000_0000;

const TEST_BOARD_DESC: MachineDescriptor = MachineDescriptor {
    id: MachineId("test.vmm-board"),
    name: "VMM Synthetic Board",
    year: 1998,
    family: MachineFamily::OldWorld,
    cpu: CpuTopology {
        allowed_models: &["mpc750"],
        allowed_clocks: &[],
        default_clock_mhz: 266,
        min_cpus: 1,
        max_cpus: 1,
        default_bus_clock: ClockDomain::new(200_000_000, 3).unwrap(),
        default_timebase_clock: ClockDomain::new(50_000_000, 3).unwrap(),
    },
    memory: MemoryTopology {
        dimm_slots: 1,
        allowed_dimm_mib: &[1],
        min_total_mib: 1,
        max_total_mib: 1,
    },
    rom: RomSpec {
        label: "ROM",
        allowed_sizes: &[ROM_SIZE],
        required: true,
    },
    slots: &[],
};

struct NoopIrq;

impl Snapshotable for NoopIrq {
    fn snapshot_id(&self) -> &'static str {
        "test.noop_irq"
    }
    fn save_state(&self, _writer: &mut dyn SnapshotWriter) -> SnapshotResult<()> {
        Ok(())
    }
    fn load_state(
        &mut self,
        _version: u32,
        _reader: &mut dyn SnapshotReader,
    ) -> SnapshotResult<()> {
        Ok(())
    }
}

impl InterruptController for NoopIrq {
    fn is_pending_for(&self, _cpu: CpuId) -> bool {
        false
    }
    fn acknowledge(&mut self, _cpu: CpuId) -> Option<IrqId> {
        None
    }
    fn reset(&mut self, _hard: bool) {}
}

struct PowerMmio {
    power: Arc<PowerControl>,
}

impl Snapshotable for PowerMmio {
    fn snapshot_id(&self) -> &'static str {
        "test.power_mmio"
    }
    fn save_state(&self, _writer: &mut dyn SnapshotWriter) -> SnapshotResult<()> {
        Ok(())
    }
    fn load_state(
        &mut self,
        _version: u32,
        _reader: &mut dyn SnapshotReader,
    ) -> SnapshotResult<()> {
        Ok(())
    }
}

impl MmioDevice for PowerMmio {
    fn read(&mut self, _offset: u64, _size: AccessSize) -> BusResult<u64> {
        Ok(0)
    }
    fn write(&mut self, offset: u64, size: AccessSize, value: u64) -> BusResult<()> {
        if offset == 0 && size == AccessSize::U32 && value != 0 {
            self.power.request(PowerRequest::PowerOff);
            Ok(())
        } else {
            Err(BusFault::Unmapped)
        }
    }
}

struct MiniBoard {
    cpu: Cpu,
    ram: Arc<GuestMemory>,
    bus: AddressSpace,
    scheduler: EventScheduler,
    irq: NoopIrq,
    power: Arc<PowerControl>,
    cycles: u64,
    cpu_clock: ClockDomain,
}

impl Snapshotable for MiniBoard {
    fn snapshot_id(&self) -> &'static str {
        "test.mini_board"
    }
    fn save_state(&self, writer: &mut dyn SnapshotWriter) -> SnapshotResult<()> {
        writer.write_u32(self.cpu.snapshot_version())?;
        self.cpu.save_state(writer)?;
        writer.write_u32(self.ram.snapshot_version())?;
        self.ram.save_state(writer)?;
        writer.write_u32(self.bus.snapshot_version())?;
        self.bus.save_state(writer)?;
        writer.write_u32(self.scheduler.snapshot_version())?;
        self.scheduler.save_state(writer)?;
        writer.write_u64(self.cycles)
    }
    fn load_state(&mut self, version: u32, reader: &mut dyn SnapshotReader) -> SnapshotResult<()> {
        if version != self.snapshot_version() {
            return Err(SnapshotError::VersionMismatch {
                id: self.snapshot_id(),
                expected: self.snapshot_version(),
                found: version,
            });
        }
        let cpu_v = reader.read_u32()?;
        self.cpu.load_state(cpu_v, reader)?;
        let ram_v = reader.read_u32()?;
        self.ram.load_state_shared(ram_v, reader)?;
        let bus_v = reader.read_u32()?;
        self.bus.load_state(bus_v, reader)?;
        let sched_v = reader.read_u32()?;
        self.scheduler.load_state(sched_v, reader)?;
        self.cycles = reader.read_u64()?;
        Ok(())
    }
}

impl Machine for MiniBoard {
    fn machine_id(&self) -> MachineId {
        TEST_BOARD_DESC.id
    }
    fn now(&self) -> VirtTime {
        self.scheduler.now()
    }
    fn next_wakeup(&self) -> Option<VirtTime> {
        self.scheduler.next_deadline()
    }
    fn cpu_ids(&self) -> Vec<CpuId> {
        vec![CpuId(0)]
    }
    fn cpu(&self, id: CpuId) -> Option<&Cpu> {
        (id == CpuId(0)).then_some(&self.cpu)
    }
    fn cpu_mut(&mut self, id: CpuId) -> Option<&mut Cpu> {
        (id == CpuId(0)).then_some(&mut self.cpu)
    }
    fn cpu_and_bus_mut(&mut self, id: CpuId) -> Option<(&Cpu, &mut AddressSpace)> {
        (id == CpuId(0)).then_some((&self.cpu, &mut self.bus))
    }
    fn step_one(&mut self) -> StepOutcome {
        let status = self.cpu.step(&mut self.bus, &self.irq);
        if let StepStatus::Retired { cycles } = status {
            self.cycles = self.cycles.saturating_add(u64::from(cycles));
            let t = self.cpu_clock.time_for_ticks(self.cycles);
            self.scheduler.advance_to(t);
        }
        StepOutcome {
            cpu: CpuId(0),
            status,
            power: self.power.take(),
        }
    }
    fn advance_idle(&mut self, target: VirtTime) {
        self.scheduler.advance_to(target);
    }
    fn reset(&mut self, hard: bool) {
        if hard {
            self.cpu.hard_reset();
            self.ram.clear_zero();
            self.bus.reset_devices(true);
            self.scheduler.reset();
            self.power.clear();
            self.cycles = 0;
        } else {
            self.cpu.soft_reset();
        }
    }
}

struct MiniBuilder;

impl MachineBuilder for MiniBuilder {
    fn descriptor(&self) -> &'static MachineDescriptor {
        &TEST_BOARD_DESC
    }
    fn build(
        &self,
        _spec: &MachineSpec,
        resources: BuildResources,
    ) -> Result<Box<dyn Machine>, BuildError> {
        let rom = resources.rom.ok_or(BuildError::MissingResource("rom"))?;
        let ram = Arc::new(GuestMemory::new(RAM_SIZE));
        let power = Arc::new(PowerControl::new());

        let mut bus = AddressSpace::new();
        bus.map_ram(
            AddrRange::new(0x0000_0000, RAM_SIZE as u64).unwrap(),
            0,
            Arc::clone(&ram),
            0,
        );
        bus.map_rom(
            AddrRange::new(0xFFF0_0000, ROM_SIZE as u64).unwrap(),
            0,
            rom,
            false,
        );
        bus.map_mmio(
            AddrRange::new(POWER_MMIO, 0x10).unwrap(),
            10,
            Box::new(PowerMmio {
                power: Arc::clone(&power),
            }),
        );

        Ok(Box::new(MiniBoard {
            cpu: Cpu::ppc32(Ppc32Cpu::new(CpuId(0), &mpc750::PROFILE, 0)),
            ram,
            bus,
            scheduler: EventScheduler::new(),
            irq: NoopIrq,
            power,
            cycles: 0,
            cpu_clock: ClockDomain::from_hz(266_000_000).unwrap(),
        }))
    }
}

fn ori(ra: u32, rs: u32, uimm: u16) -> u32 {
    (24 << 26) | (rs << 21) | (ra << 16) | u32::from(uimm)
}
fn addi(rd: u32, ra: u32, simm: i16) -> u32 {
    (14 << 26) | (rd << 21) | (ra << 16) | u32::from(simm as u16)
}
fn lis(rd: u32, simm: i16) -> u32 {
    (15 << 26) | (rd << 21) | u32::from(simm as u16)
}
fn stw(rs: u32, ra: u32, d: i16) -> u32 {
    (36 << 26) | (rs << 21) | (ra << 16) | u32::from(d as u16)
}
fn mtlr(rs: u32) -> u32 {
    (31 << 26) | (rs << 21) | (8 << 16) | (467 << 1)
}
fn blr() -> u32 {
    (19 << 26) | (20 << 21) | (16 << 1)
}

fn make_rom(words: &[u32]) -> Arc<[u8]> {
    let mut rom = vec![0u8; ROM_SIZE];
    for (i, &w) in words.iter().enumerate() {
        let pos = 0x100 + i * 4;
        rom[pos..pos + 4].copy_from_slice(&w.to_be_bytes());
    }
    Arc::from(rom)
}

fn make_vmm_and_spec() -> (Vmm, MachineSpec) {
    let mut factory = MachineFactory::new();
    assert!(factory.register(Box::new(MiniBuilder)));
    let vmm = Vmm::new(factory, DeviceCatalog::new());
    let mut spec = MachineSpec::new("test.vmm-board", "mpc750");
    spec.dimm_mib = vec![1];
    spec.rom_size_bytes = Some(ROM_SIZE);
    (vmm, spec)
}

fn fast_options() -> VmOptions {
    VmOptions {
        idle_policy: IdlePolicy::InstantFastForward,
        ..VmOptions::default()
    }
}

fn wait_for_event(rx: &Receiver<VmmEvent>, mut pred: impl FnMut(&VmmEvent) -> bool) -> VmmEvent {
    for _ in 0..64 {
        let ev = rx
            .recv_timeout(Duration::from_secs(2))
            .expect("timed out waiting for VmmEvent");
        if pred(&ev) {
            return ev;
        }
    }
    panic!("did not observe expected VmmEvent");
}

fn gdb_reply_text(raw: &[u8]) -> String {
    let start = raw.iter().position(|&b| b == b'$').unwrap();
    let end = raw[start + 1..].iter().position(|&b| b == b'#').unwrap() + start + 1;
    String::from_utf8(raw[start + 1..end].to_vec()).unwrap()
}

#[test]
fn lifecycle_breakpoints_gdb_and_snapshot_roundtrip() {
    let (mut vmm, spec) = make_vmm_and_spec();
    assert_eq!(vmm.machine_catalog().len(), 1);

    // Program at 0xFFF0_0100:
    // +0x00: ori r3, r0, 0x0010
    // +0x04: addi r3, r3, 1       (r3 = 0x11)
    // +0x08: addi r3, r3, 2       <-- breakpoint here (0xFFF0_0108), r3 = 0x11 on hit
    // +0x0C: addi r3, r3, 3       (r3 = 0x16 after executing +0x08 and +0x0C)
    // +0x10: lis r10, 0xF000
    // +0x14: ori r11, r0, 1
    // +0x18: stw r11, 0(r10)      -> PowerOff
    let rom = make_rom(&[
        ori(3, 0, 0x0010),
        addi(3, 3, 1),
        addi(3, 3, 2),
        addi(3, 3, 3),
        lis(10, 0xF000u16 as i16),
        ori(11, 0, 1),
        stw(11, 10, 0),
    ]);

    let (vm_id, events) = vmm
        .create_vm(&spec, BuildResources::with_rom(rom), fast_options())
        .unwrap();
    let handle = vmm.vm(vm_id).unwrap();
    assert_eq!(handle.telemetry().unwrap().state, VmState::Stopped);

    // Arm execution breakpoint at 0xFFF0_0108 and start VM.
    assert!(
        handle
            .add_exec_breakpoint(EffAddr::from_u32(0xFFF0_0108), None)
            .unwrap()
    );
    handle.start().unwrap();

    let hit = wait_for_event(&events, |e| matches!(e, VmmEvent::BreakpointHit { .. }));
    assert_eq!(
        hit,
        VmmEvent::BreakpointHit {
            vm_id,
            cpu: CpuId(0),
            pc: EffAddr::from_u32(0xFFF0_0108),
        }
    );
    assert_eq!(handle.telemetry().unwrap().state, VmState::Paused);

    // Read r3 via GDB RSP ('p3') -> must be 0x0000_0011.
    let out = handle.gdb_feed(&encode_packet(b"p3")).unwrap();
    assert_eq!(gdb_reply_text(&out.outgoing), "00000011");

    // Save RPS1 snapshot at breakpoint, then single-step twice via GDB ('s') so r3 becomes 0x16.
    let snap = handle.save_snapshot().unwrap();
    let step1 = handle.gdb_feed(&encode_packet(b"s")).unwrap();
    assert!(gdb_reply_text(&step1.outgoing).starts_with("T05"));
    let _ = handle.gdb_feed(&encode_packet(b"s")).unwrap();
    let after_steps = handle.gdb_feed(&encode_packet(b"p3")).unwrap();
    assert_eq!(gdb_reply_text(&after_steps.outgoing), "00000016");

    // Restore snapshot -> r3 rolls back to 0x11 and state remains Paused.
    handle.restore_snapshot(snap).unwrap();
    assert_eq!(handle.telemetry().unwrap().state, VmState::Paused);
    let rolled_back = handle.gdb_feed(&encode_packet(b"p3")).unwrap();
    assert_eq!(gdb_reply_text(&rolled_back.outgoing), "00000011");

    // Remove breakpoint, resume, and verify clean PowerOff -> Stopped.
    assert!(
        handle
            .remove_exec_breakpoint(EffAddr::from_u32(0xFFF0_0108), None)
            .unwrap()
    );
    handle.resume().unwrap();
    let _ = wait_for_event(&events, |e| matches!(e, VmmEvent::PowerOff { .. }));
    assert_eq!(handle.telemetry().unwrap().state, VmState::Stopped);

    let final_r3 = handle.gdb_feed(&encode_packet(b"p3")).unwrap();
    assert_eq!(gdb_reply_text(&final_r3.outgoing), "00000016");

    vmm.destroy_vm(vm_id).unwrap();
    assert_eq!(vmm.vm_count(), 0);
}

#[test]
fn checkstop_transitions_to_faulted_dumps_trace_and_recovers_via_hard_reset() {
    let (mut vmm, spec) = make_vmm_and_spec();

    // Jump to unmapped 0xDEAD_0000 while MSR[ME] == 0 (reset default) -> hardware Checkstop.
    let rom = make_rom(&[lis(4, 0xDEADu16 as i16), mtlr(4), blr()]);

    let (vm_id, events) = vmm
        .create_vm(&spec, BuildResources::with_rom(rom), fast_options())
        .unwrap();
    let handle = vmm.vm(vm_id).unwrap();
    handle.start().unwrap();

    let ev = wait_for_event(&events, |e| matches!(e, VmmEvent::Faulted { .. }));
    match ev {
        VmmEvent::Faulted {
            vm_id: got_id,
            cpu,
            reason,
            trace_dump,
        } => {
            assert_eq!(got_id, vm_id);
            assert_eq!(cpu, CpuId(0));
            assert!(reason.contains("checkstop"));
            assert!(trace_dump.contains("hardware checkstop"));
        }
        _ => unreachable!(),
    }

    assert_eq!(handle.telemetry().unwrap().state, VmState::Faulted);
    assert!(matches!(
        handle.resume(),
        Err(VmmError::InvalidTransition {
            from: VmState::Faulted,
            action: "resume",
        })
    ));

    // Hard reset recovers Faulted back into Paused.
    handle.reset(true).unwrap();
    assert_eq!(handle.telemetry().unwrap().state, VmState::Paused);
    vmm.destroy_vm(vm_id).unwrap();
}

#[test]
fn multi_vm_concurrent_isolation() {
    let (mut vmm, spec) = make_vmm_and_spec();
    let expected_vals: [u16; 3] = [0x1111, 0x2222, 0x3333];

    let mut launched = Vec::new();
    for &val in &expected_vals {
        let rom = make_rom(&[
            ori(3, 0, val),
            lis(10, 0xF000u16 as i16),
            ori(11, 0, 1),
            stw(11, 10, 0),
        ]);
        let (id, rx) = vmm
            .create_vm(&spec, BuildResources::with_rom(rom), fast_options())
            .unwrap();
        launched.push((id, rx, val));
    }
    assert_eq!(vmm.vm_count(), 3);

    // Start all 3 VMs concurrently on 3 independent OS threads.
    for &(id, _, _) in &launched {
        vmm.vm(id).unwrap().start().unwrap();
    }

    // Verify each VM finishes independently with its own isolated register state.
    for (id, rx, expected) in launched {
        let _ = wait_for_event(&rx, |e| matches!(e, VmmEvent::PowerOff { .. }));
        let handle = vmm.vm(id).unwrap();
        assert_eq!(handle.telemetry().unwrap().state, VmState::Stopped);
        let r3 = handle.gdb_feed(&encode_packet(b"p3")).unwrap();
        assert_eq!(gdb_reply_text(&r3.outgoing), format!("{expected:08x}"));
        vmm.destroy_vm(id).unwrap();
    }
    assert_eq!(vmm.vm_count(), 0);
}

#[test]
fn gossamer_exports_nvram_pram_and_accepts_host_input_via_handle() {
    use rustyppc_devices::input::{HostInputEvent, HostKey};
    use rustyppc_machine::boards::gossamer::{GOSSAMER_ID, GOSSAMER_ROM_SIZE};
    use rustyppc_machine::boards::register_default_boards;

    let mut factory = MachineFactory::new();
    register_default_boards(&mut factory);
    let mut vmm = Vmm::new(factory, DeviceCatalog::new());

    let mut spec = MachineSpec::new(GOSSAMER_ID.0, "mpc750");
    spec.dimm_mib = vec![64, 0, 0];
    spec.rom_size_bytes = Some(GOSSAMER_ROM_SIZE);

    let mut initial_nvram = vec![0u8; 8192];
    initial_nvram[0x1800] = 0x12;
    initial_nvram[0x1801] = 0x75;
    let mut initial_pram = vec![0u8; 256];
    initial_pram[0x10] = 0xAB;

    let rom = Arc::<[u8]>::from(vec![0u8; GOSSAMER_ROM_SIZE]);
    let resources = BuildResources::with_rom(rom)
        .with_nvram(initial_nvram.clone())
        .with_pram(initial_pram.clone());

    let (vm_id, events) = vmm.create_vm(&spec, resources, fast_options()).unwrap();
    let handle = vmm.vm(vm_id).unwrap();

    handle
        .send_input(HostInputEvent::Key {
            key: HostKey::LeftCommand,
            pressed: true,
        })
        .unwrap();
    assert_eq!(
        handle.export_nvram().unwrap().as_deref(),
        Some(initial_nvram.as_slice())
    );
    assert_eq!(
        handle.export_pram().unwrap().as_deref(),
        Some(initial_pram.as_slice())
    );

    // Hard reset preserves battery-backed NVRAM/PRAM; pause at reset vector for snapshot test.
    handle.reset(true).unwrap();
    assert_eq!(
        handle.export_nvram().unwrap().as_deref(),
        Some(initial_nvram.as_slice())
    );
    assert_eq!(
        handle.export_pram().unwrap().as_deref(),
        Some(initial_pram.as_slice())
    );
    assert!(
        handle
            .add_exec_breakpoint(EffAddr::from_u32(0xFFF0_0100), None)
            .unwrap()
    );
    handle.start().unwrap();
    let _ = wait_for_event(&events, |e| matches!(e, VmmEvent::BreakpointHit { .. }));
    let snap = handle.save_snapshot().unwrap();
    handle.restore_snapshot(snap).unwrap();

    // Verify VMM automatically provides an attachable DisplayViewport when caller supplies none.
    let viewport = handle
        .attach_display()
        .expect("vmm-managed display channel");
    assert_eq!(viewport.latest_seq(), 0);
    assert_eq!(viewport.resolution(), None);
    drop(viewport);

    vmm.destroy_vm(vm_id).unwrap();
}

#[test]
fn periodic_telemetry_reports_live_rates_and_zeroes_when_paused() {
    let (mut vmm, spec) = make_vmm_and_spec();

    // Tight spin loop (`b .` = 0x4800_0000) so the VM retires instructions continuously until paused.
    let rom = make_rom(&[0x4800_0000]);
    let options = VmOptions {
        idle_policy: IdlePolicy::InstantFastForward,
        telemetry_interval: Some(Duration::from_millis(40)),
        ..VmOptions::default()
    };

    let (vm_id, events) = vmm
        .create_vm(&spec, BuildResources::with_rom(rom), options)
        .unwrap();
    let handle = vmm.vm(vm_id).unwrap();
    handle.start().unwrap();

    let ev = wait_for_event(&events, |e| matches!(e, VmmEvent::Telemetry { .. }));
    match ev {
        VmmEvent::Telemetry {
            vm_id: got_id,
            telemetry,
        } => {
            assert_eq!(got_id, vm_id);
            assert_eq!(telemetry.state, VmState::Running);
            assert!(telemetry.retired_steps > 0);
            assert!(telemetry.mips_x10 > 0);
        }
        _ => unreachable!(),
    }

    // Pausing zeroes instantaneous rates while preserving cumulative step counts.
    handle.pause().unwrap();
    let paused = handle.telemetry().unwrap();
    assert_eq!(paused.state, VmState::Paused);
    assert!(paused.retired_steps > 0);
    assert_eq!(paused.mips_x10, 0);
    assert_eq!(paused.speed_percent, 0);
    assert_eq!(paused.guest_fps_x10, 0);

    vmm.destroy_vm(vm_id).unwrap();
}

#[test]
fn gossamer_storage_locks_hotswap_and_guest_eject_event() {
    use rustyppc_devices::storage::atapi::ATAPI_SECTOR_SIZE;
    use rustyppc_machine::boards::gossamer::{GOSSAMER_ID, GOSSAMER_ROM_SIZE};
    use rustyppc_machine::boards::register_default_boards;
    use rustyppc_machine::catalog::device::ParamValue;
    use rustyppc_machine::catalog::register_default_devices;
    use rustyppc_machine::catalog::storage::{ATA_DISK_ID, ATAPI_CDROM_ID};
    use rustyppc_machine::spec::SlotAttachment;
    use rustyppc_vmm::storage::create_raw_disk_image;

    let tmp_dir = std::env::temp_dir();
    let pid = std::process::id();
    let hdd_path = tmp_dir.join(format!("rustyppc_vmm_test_hdd_{pid}.img"));
    let iso_path = tmp_dir.join(format!("rustyppc_vmm_test_cd_{pid}.iso"));
    let _ = std::fs::remove_file(&hdd_path);
    let _ = std::fs::remove_file(&iso_path);

    create_raw_disk_image(&hdd_path, 32 * 512).unwrap();
    create_raw_disk_image(&iso_path, 4 * ATAPI_SECTOR_SIZE as u64).unwrap();

    // Assemble a 4 MiB Gossamer ROM whose reset vector (0xFFF0_0100) maps Heathrow BAR0 = 0xF300_0000
    // and issues an ATAPI PACKET START STOP UNIT (LoEj=1, Start=0) eject command on IDE1 Master.
    fn addi(rt: u32, ra: u32, imm: i16) -> u32 {
        (14 << 26) | (rt << 21) | (ra << 16) | (imm as u16 as u32)
    }
    fn addis(rt: u32, ra: u32, imm: i16) -> u32 {
        (15 << 26) | (rt << 21) | (ra << 16) | (imm as u16 as u32)
    }
    fn ori(ra: u32, rs: u32, imm: u16) -> u32 {
        (24 << 26) | (rs << 21) | (ra << 16) | u32::from(imm)
    }
    fn stw(rs: u32, ra: u32, d: i16) -> u32 {
        (36 << 26) | (rs << 21) | (ra << 16) | (d as u16 as u32)
    }
    fn stb(rs: u32, ra: u32, d: i16) -> u32 {
        (38 << 26) | (rs << 21) | (ra << 16) | (d as u16 as u32)
    }
    fn sth(rs: u32, ra: u32, d: i16) -> u32 {
        (44 << 26) | (rs << 21) | (ra << 16) | (d as u16 as u32)
    }

    let insns = [
        // r3 = 0xFEC0_0000 (Grackle CONFIG_ADDR), r4 = 0xFEE0_0000 (CONFIG_DATA)
        addis(3, 0, -320),
        addis(4, 0, -288),
        // Heathrow (00:10.0) BAR0 (0x10): LE 0x8000_8010 -> BE 0x1080_0080
        addis(5, 0, 0x1080),
        ori(5, 5, 0x0080),
        stw(5, 3, 0),
        // Write BAR0 = 0xF300_0000 (LE -> BE 0x0000_00F3)
        addi(5, 0, 0x00F3),
        stw(5, 4, 0),
        // Heathrow CMD (0x04): LE 0x8000_8004 -> BE 0x0480_0080
        addis(5, 0, 0x0480),
        ori(5, 5, 0x0080),
        stw(5, 3, 0),
        // Enable MEM + BUS_MASTER (LE 0x0006 -> BE 0x0600_0000)
        addis(5, 0, 0x0600),
        stw(5, 4, 0),
        // r6 = 0xF302_1000 (Heathrow IDE1 base)
        addis(6, 0, -3326),
        ori(6, 6, 0x1000),
        // First PACKET: TEST UNIT READY (clears UNIT ATTENTION raised by host insert_media_image)
        addi(5, 0, 0x00),
        stb(5, 6, 0x010),
        stb(5, 6, 0x060),
        addi(5, 0, 0x00FE),
        stb(5, 6, 0x040),
        addi(5, 0, 0x00FF),
        stb(5, 6, 0x050),
        addi(5, 0, 0x00A0),
        stb(5, 6, 0x070),
        addi(5, 0, 0x0000),
        sth(5, 6, 0x000),
        sth(5, 6, 0x000),
        sth(5, 6, 0x000),
        sth(5, 6, 0x000),
        sth(5, 6, 0x000),
        sth(5, 6, 0x000),
        // Second PACKET: START STOP UNIT (LoEj=1, Start=0) ejects the disc
        addi(5, 0, 0x00A0),
        stb(5, 6, 0x070),
        // Write 12-byte START STOP UNIT CDB: [0x1B, 0, 0, 0, 0x02, 0, 0, 0, 0, 0, 0, 0]
        addi(5, 0, 0x1B00),
        sth(5, 6, 0x000),
        addi(5, 0, 0x0000),
        sth(5, 6, 0x000),
        addi(5, 0, 0x0200),
        sth(5, 6, 0x000),
        addi(5, 0, 0x0000),
        sth(5, 6, 0x000),
        sth(5, 6, 0x000),
        sth(5, 6, 0x000),
        // Spin forever once eject completes.
        0x4800_0000,
    ];
    let mut rom_vec = vec![0u8; GOSSAMER_ROM_SIZE];
    let reset_off = 0x30_0100usize;
    for (i, &w) in insns.iter().enumerate() {
        let pos = reset_off + i * 4;
        rom_vec[pos..pos + 4].copy_from_slice(&w.to_be_bytes());
    }
    let rom = Arc::<[u8]>::from(rom_vec);

    let mut factory = MachineFactory::new();
    register_default_boards(&mut factory);
    let mut devices = DeviceCatalog::new();
    register_default_devices(&mut devices);
    let mut vmm = Vmm::new(factory, devices);

    let mut spec = MachineSpec::new(GOSSAMER_ID.0, "mpc750");
    spec.dimm_mib = vec![64, 0, 0];
    spec.rom_size_bytes = Some(GOSSAMER_ROM_SIZE);
    spec.slots = vec![
        SlotAttachment::new("ide0-master", ATA_DISK_ID.0)
            .with_param("image", ParamValue::String(hdd_path.display().to_string())),
        SlotAttachment::new("ide1-master", ATAPI_CDROM_ID.0)
            .with_param("image", ParamValue::String(iso_path.display().to_string())),
    ];

    let (vm1, events1) = vmm
        .create_vm(
            &spec,
            BuildResources::with_rom(Arc::clone(&rom)),
            fast_options(),
        )
        .unwrap();

    // A second VM attempting to mount the same writable HDD must fail with a lock error.
    let dup_err = vmm
        .create_vm(
            &spec,
            BuildResources::with_rom(Arc::clone(&rom)),
            fast_options(),
        )
        .unwrap_err();
    assert!(matches!(dup_err, VmmError::Storage(_)));

    // A second VM sharing only the read-only CD-ROM ISO succeeds cleanly.
    let mut cd_only_spec = spec.clone();
    cd_only_spec.slots.retain(|s| s.slot_id == "ide1-master");
    let (vm2, _events2) = vmm
        .create_vm(
            &cd_only_spec,
            BuildResources::with_rom(Arc::clone(&rom)),
            fast_options(),
        )
        .unwrap();
    vmm.destroy_vm(vm2).unwrap();

    // Runtime hot-swap API rejects fixed ATA disks and succeeds on ATAPI CD-ROM slots.
    let h1 = vmm.vm(vm1).unwrap();
    assert!(matches!(
        h1.eject_media("ide0-master"),
        Err(VmmError::Storage(_))
    ));
    h1.eject_media("ide1-master").unwrap();
    h1.insert_media_image("ide1-master", &iso_path).unwrap();

    // Running the synthetic Gossamer ROM executes ATAPI START STOP UNIT and emits MediaEjected!
    h1.start().unwrap();
    let ejected = wait_for_event(&events1, |e| matches!(e, VmmEvent::MediaEjected { .. }));
    assert_eq!(
        ejected,
        VmmEvent::MediaEjected {
            vm_id: vm1,
            slot_id: "ide1-master".to_string(),
        }
    );

    vmm.destroy_vm(vm1).unwrap();
    let _ = std::fs::remove_file(&hdd_path);
    let _ = std::fs::remove_file(&iso_path);
}

#[test]
fn two_gossamer_vms_exchange_l2_frames_over_virtual_switch() {
    use std::time::Instant;

    use rustyppc_machine::boards::gossamer::{GOSSAMER_ETH_SLOT, GOSSAMER_ID, GOSSAMER_ROM_SIZE};
    use rustyppc_machine::boards::register_default_boards;
    use rustyppc_machine::catalog::register_default_devices;
    use rustyppc_vmm::net::switch::SwitchConfig;

    fn addi(rt: u32, ra: u32, imm: i16) -> u32 {
        (14 << 26) | (rt << 21) | (ra << 16) | (imm as u16 as u32)
    }
    fn addis(rt: u32, ra: u32, imm: i16) -> u32 {
        (15 << 26) | (rt << 21) | (ra << 16) | (imm as u16 as u32)
    }
    fn ori(ra: u32, rs: u32, imm: u16) -> u32 {
        (24 << 26) | (rs << 21) | (ra << 16) | u32::from(imm)
    }
    fn stw(rs: u32, ra: u32, d: i16) -> u32 {
        (36 << 26) | (rs << 21) | (ra << 16) | (d as u16 as u32)
    }
    fn sth(rs: u32, ra: u32, d: i16) -> u32 {
        (44 << 26) | (rs << 21) | (ra << 16) | (d as u16 as u32)
    }
    fn load_u32(reg: u32, val: u32, out: &mut Vec<u32>) {
        out.push(addis(reg, 0, (val >> 16) as u16 as i16));
        out.push(ori(reg, reg, val as u16));
    }
    fn map_heathrow(out: &mut Vec<u32>) {
        // r3 = 0xFEC0_0000 (Grackle CONFIG_ADDR), r4 = 0xFEE0_0000 (CONFIG_DATA)
        out.push(addis(3, 0, -320));
        out.push(addis(4, 0, -288));
        // Heathrow (00:10.0) BAR0 (0x10): LE 0x8000_8010 -> BE 0x1080_0080
        load_u32(5, 0x1080_0080, out);
        out.push(stw(5, 3, 0));
        // BAR0 = 0xF300_0000 (LE -> BE 0x0000_00F3)
        out.push(addi(5, 0, 0x00F3));
        out.push(stw(5, 4, 0));
        // Heathrow CMD (0x04): LE 0x8000_8004 -> BE 0x0480_0080
        load_u32(5, 0x0480_0080, out);
        out.push(stw(5, 3, 0));
        // MEM | BUS_MASTER (LE 0x0006 -> BE 0x0600_0000)
        out.push(addis(5, 0, 0x0600));
        out.push(stw(5, 4, 0));
    }
    fn pack_rom(insns: &[u32]) -> Arc<[u8]> {
        let mut rom = vec![0u8; GOSSAMER_ROM_SIZE];
        let reset_off = 0x30_0100usize;
        for (i, &w) in insns.iter().enumerate() {
            let pos = reset_off + i * 4;
            rom[pos..pos + 4].copy_from_slice(&w.to_be_bytes());
        }
        Arc::from(rom)
    }

    let mac_a: [u8; 6] = [0x00, 0x05, 0x02, 0x00, 0x00, 0x0A];
    let mac_b: [u8; 6] = [0x00, 0x05, 0x02, 0x00, 0x00, 0x0B];

    // VM B ROM: enable BMAC RX (MACEnable | CRCNoStrip) and arm DBDMA Ch 3 (0xF300_8300) at 0x0300 -> RAM 0x2000.
    let mut rx_insns = Vec::new();
    map_heathrow(&mut rx_insns);
    // r6 = 0xF301_1000 (BMAC base)
    load_u32(6, 0xF301_1000, &mut rx_insns);
    // RXCFG (0x630): LE 0x0101 -> BE 0x0101 (symmetric!)
    rx_insns.push(addi(5, 0, 0x0101));
    rx_insns.push(sth(5, 6, 0x0630));
    // Build RX descriptor at RAM 0x0300: req_count=1520 (0x05F0), cmd=INPUT_LAST (0x3000)
    // LE word0 = 0x3000_05F0 -> BE bytes F0 05 00 30 = 0xF005_0030
    // LE word1 (addr=0x0000_2000) -> BE 0x0020_0000
    load_u32(7, 0x0000_0300, &mut rx_insns);
    load_u32(5, 0xF005_0030, &mut rx_insns);
    rx_insns.push(stw(5, 7, 0));
    load_u32(5, 0x0020_0000, &mut rx_insns);
    rx_insns.push(stw(5, 7, 4));
    rx_insns.push(addi(5, 0, 0));
    rx_insns.push(stw(5, 7, 8));
    rx_insns.push(stw(5, 7, 12));
    // STOP descriptor at RAM 0x0310: cmd=STOP (0x7000) -> LE word0 0x7000_0000 -> BE 0x0000_0070
    rx_insns.push(addi(5, 0, 0x0070));
    rx_insns.push(stw(5, 7, 16));
    // Arm DBDMA Ch 3 (0xF300_8300): cmdptr = 0x0300 (LE -> BE 0x0003_0000), control = RUN|WAKE (0x9000_9000 -> BE 0x0090_0090)
    load_u32(8, 0xF300_8300, &mut rx_insns);
    load_u32(5, 0x0003_0000, &mut rx_insns);
    rx_insns.push(stw(5, 8, 0x0C));
    load_u32(5, 0x0090_0090, &mut rx_insns);
    rx_insns.push(stw(5, 8, 0x00));
    rx_insns.push(0x4800_0000); // spin
    let rom_b = pack_rom(&rx_insns);

    // VM A ROM: enable BMAC TX, place 60B frame (dst=MAC_B, src=MAC_A, ethertype=0x88B5, "HELLO-L2") at 0x1000, arm Ch 2.
    let mut tx_insns = Vec::new();
    map_heathrow(&mut tx_insns);
    load_u32(6, 0xF301_1000, &mut tx_insns);
    // XIFC (0x000) = LE 0x0001 -> BE 0x0100
    tx_insns.push(addi(5, 0, 0x0100));
    tx_insns.push(sth(5, 6, 0x0000));
    // TXCFG (0x430) = LE 0x0001 -> BE 0x0100
    tx_insns.push(sth(5, 6, 0x0430));
    // Write Ethernet header + "HELLO-L2" payload at RAM 0x1000 (big-endian network order)
    load_u32(7, 0x0000_1000, &mut tx_insns);
    load_u32(5, 0x0005_0200, &mut tx_insns); // dst[0..4]
    tx_insns.push(stw(5, 7, 0));
    load_u32(5, 0x000B_0005, &mut tx_insns); // dst[4..6] | src[0..2]
    tx_insns.push(stw(5, 7, 4));
    load_u32(5, 0x0200_000A, &mut tx_insns); // src[2..6]
    tx_insns.push(stw(5, 7, 8));
    load_u32(5, 0x88B5_4845, &mut tx_insns); // EtherType 0x88B5 + "HE"
    tx_insns.push(stw(5, 7, 12));
    load_u32(5, 0x4C4C_4F2D, &mut tx_insns); // "LLO-"
    tx_insns.push(stw(5, 7, 16));
    load_u32(5, 0x4C32_0000, &mut tx_insns); // "L2\0\0"
    tx_insns.push(stw(5, 7, 20));
    // Build TX descriptor at RAM 0x0200: req_count=60 (0x003C), cmd=OUTPUT_LAST (0x1000)
    // LE word0 = 0x1000_003C -> BE 0x3C00_0010
    // LE word1 (addr=0x0000_1000) -> BE 0x0010_0000
    load_u32(7, 0x0000_0200, &mut tx_insns);
    load_u32(5, 0x3C00_0010, &mut tx_insns);
    tx_insns.push(stw(5, 7, 0));
    load_u32(5, 0x0010_0000, &mut tx_insns);
    tx_insns.push(stw(5, 7, 4));
    tx_insns.push(addi(5, 0, 0));
    tx_insns.push(stw(5, 7, 8));
    tx_insns.push(stw(5, 7, 12));
    // STOP at RAM 0x0210
    tx_insns.push(addi(5, 0, 0x0070));
    tx_insns.push(stw(5, 7, 16));
    // Arm DBDMA Ch 2 (0xF300_8200): cmdptr=0x0200 (BE 0x0002_0000), control=RUN|WAKE
    load_u32(8, 0xF300_8200, &mut tx_insns);
    load_u32(5, 0x0002_0000, &mut tx_insns);
    tx_insns.push(stw(5, 8, 0x0C));
    load_u32(5, 0x0090_0090, &mut tx_insns);
    tx_insns.push(stw(5, 8, 0x00));
    tx_insns.push(0x4800_0000); // spin
    let rom_a = pack_rom(&tx_insns);

    let mut factory = MachineFactory::new();
    register_default_boards(&mut factory);
    let mut devices = DeviceCatalog::new();
    register_default_devices(&mut devices);
    let mut vmm = Vmm::new(factory, devices);

    let sw = vmm
        .create_switch("lan", SwitchConfig::internal("Internal LAN"))
        .unwrap();

    let mut spec = MachineSpec::new(GOSSAMER_ID.0, "mpc750");
    spec.dimm_mib = vec![32, 0, 0];
    spec.rom_size_bytes = Some(GOSSAMER_ROM_SIZE);

    let (vm_b, _ev_b) = vmm
        .create_vm(
            &spec,
            BuildResources::with_rom(rom_b)
                .with_net_backend(GOSSAMER_ETH_SLOT, Box::new(sw.attach_port("vm-b")))
                .with_net_mac(GOSSAMER_ETH_SLOT, mac_b),
            fast_options(),
        )
        .unwrap();

    let (vm_a, _ev_a) = vmm
        .create_vm(
            &spec,
            BuildResources::with_rom(rom_a)
                .with_net_backend(GOSSAMER_ETH_SLOT, Box::new(sw.attach_port("vm-a")))
                .with_net_mac(GOSSAMER_ETH_SLOT, mac_a),
            fast_options(),
        )
        .unwrap();

    // Deleting a switch with attached ports must fail.
    assert!(matches!(
        vmm.delete_switch("lan"),
        Err(VmmError::Network(_))
    ));

    // Start VM B first so its RX descriptor ring is armed before VM A transmits.
    let hb = vmm.vm(vm_b).unwrap();
    hb.start().unwrap();
    let deadline = Instant::now() + Duration::from_secs(5);
    while hb.telemetry().unwrap().retired_steps < 500 && Instant::now() < deadline {
        std::thread::sleep(Duration::from_millis(2));
    }

    let ha = vmm.vm(vm_a).unwrap();
    ha.start().unwrap();

    // Wait until both VM A transmitted and VM B received the frame over the virtual switch.
    let deadline = Instant::now() + Duration::from_secs(5);
    while (ha.telemetry().unwrap().net_io_ops == 0 || hb.telemetry().unwrap().net_io_ops == 0)
        && Instant::now() < deadline
    {
        std::thread::sleep(Duration::from_millis(2));
    }
    assert!(ha.telemetry().unwrap().net_io_ops >= 1);
    assert!(hb.telemetry().unwrap().net_io_ops >= 1);

    // Pause VM B and inspect guest RAM at 0x2000 via GDB RSP to verify exact L2 frame + status word.
    hb.pause().unwrap();
    let rsp = hb.gdb_feed(&encode_packet(b"m2000,42")).unwrap();
    let text = String::from_utf8(rsp.outgoing).unwrap();
    let start = text.find('$').expect("RSP packet start") + 1;
    let end = text[start..].find('#').expect("RSP packet end") + start;
    let hex_body = &text[start..end];
    assert_eq!(hex_body.len(), 66 * 2);
    let mut rx_bytes = [0u8; 66];
    for i in 0..66 {
        rx_bytes[i] = u8::from_str_radix(&hex_body[i * 2..i * 2 + 2], 16).unwrap();
    }
    assert_eq!(&rx_bytes[0..6], &mac_b);
    assert_eq!(&rx_bytes[6..12], &mac_a);
    assert_eq!(&rx_bytes[12..14], &[0x88, 0xB5]);
    assert_eq!(&rx_bytes[14..22], b"HELLO-L2");
    assert_eq!(u16::from_be_bytes([rx_bytes[64], rx_bytes[65]]), 64);

    // Verify switch learned MAC_A in its FDB and counted the forwarded frame.
    let info = sw.info();
    assert_eq!(info.ports.len(), 2);
    assert!(info.total_frames >= 1);
    assert!(info.fdb.iter().any(|e| e.mac == mac_a));

    // Destroying both VMs detaches their switch ports, allowing clean switch removal.
    vmm.destroy_vm(vm_a).unwrap();
    vmm.destroy_vm(vm_b).unwrap();
    assert_eq!(sw.port_count(), 0);
    vmm.delete_switch("lan").unwrap();
    assert!(vmm.list_switches().is_empty());
}
