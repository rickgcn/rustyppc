use std::sync::Arc;
use std::sync::atomic::{AtomicBool, AtomicU64, Ordering};

use rustyppc_core::addr::{AddrRange, PhysAddr};
use rustyppc_core::bus::{BusFault, BusResult, DmaBus, MemoryBus, MmioDevice};
use rustyppc_core::endian::AccessSize;
use rustyppc_core::irq::{CpuId, InterruptController, IrqId};
use rustyppc_core::snapshot::{
    SnapshotError, SnapshotReader, SnapshotResult, SnapshotWriter, Snapshotable,
};
use rustyppc_core::time::{ClockDomain, VirtTime};
use rustyppc_cpu::cpu::{Cpu, StepStatus};
use rustyppc_cpu::ppc::exception::msr;
use rustyppc_cpu::ppc::{Ppc32Cpu, mpc750, spr};
use rustyppc_machine::catalog::device::DeviceCatalog;
use rustyppc_machine::catalog::machine::{
    CpuTopology, MachineDescriptor, MachineFamily, MachineId, MemoryTopology, RomSpec,
};
use rustyppc_machine::machine::{
    BuildError, BuildResources, Machine, MachineBuilder, MachineFactory,
};
use rustyppc_machine::runtime::address_space::AddressSpace;
use rustyppc_machine::runtime::memory::GuestMemory;
use rustyppc_machine::runtime::power::{PowerControl, PowerRequest};
use rustyppc_machine::runtime::scheduler::{EventScheduler, EventTag};
use rustyppc_machine::spec::MachineSpec;

const ROM_SIZE: usize = 0x1_0000; // 64 KiB synthetic ROM mapped at 0xFFF0_0000
const RAM_SIZE: usize = 0x2_0000; // 128 KiB synthetic RAM mapped at 0x0000_0000
const MMIO_BASE: u64 = 0xF000_0000;
const DMA_TARGET_PA: u64 = 0x0000_4000;
const DMA_MAGIC: u32 = 0xCAFE_BABE;
const TAG_DMA_TIMER: EventTag = EventTag(1);
const HID0_NAP: u32 = 1 << (31 - 9);

const SYNTHETIC_DESC: MachineDescriptor = MachineDescriptor {
    id: MachineId("test.synthetic-board"),
    name: "Synthetic Integration Board",
    year: 1998,
    family: MachineFamily::OldWorld,
    cpu: CpuTopology {
        allowed_models: &["mpc750"],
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
        label: "Synthetic ROM",
        allowed_sizes: &[ROM_SIZE],
        required: true,
    },
    slots: &[],
};

struct SimpleIrq {
    pending: Arc<AtomicBool>,
}

impl Snapshotable for SimpleIrq {
    fn snapshot_id(&self) -> &'static str {
        "test.simple_irq"
    }
    fn save_state(&self, writer: &mut dyn SnapshotWriter) -> SnapshotResult<()> {
        writer.write_bool(self.pending.load(Ordering::Acquire))
    }
    fn load_state(&mut self, _version: u32, reader: &mut dyn SnapshotReader) -> SnapshotResult<()> {
        self.pending.store(reader.read_bool()?, Ordering::Release);
        Ok(())
    }
}

impl InterruptController for SimpleIrq {
    fn is_pending_for(&self, _cpu: CpuId) -> bool {
        self.pending.load(Ordering::Acquire)
    }
    fn acknowledge(&mut self, _cpu: CpuId) -> Option<IrqId> {
        self.pending
            .swap(false, Ordering::AcqRel)
            .then_some(IrqId(0))
    }
    fn reset(&mut self, _hard: bool) {
        self.pending.store(false, Ordering::Release);
    }
}

/// Synthetic MMIO controller:
/// - `0x00` (W32): arm DES DMA timer for `value` nanoseconds
/// - `0x04` (W32): acknowledge external IRQ
/// - `0x08` (W32): write non-zero to request `PowerOff` via `PowerControl`
struct BoardController {
    pending_timer_ns: Arc<AtomicU64>,
    irq_pending: Arc<AtomicBool>,
    power: Arc<PowerControl>,
    writes: u32,
}

impl Snapshotable for BoardController {
    fn snapshot_id(&self) -> &'static str {
        "test.board_ctrl"
    }
    fn save_state(&self, writer: &mut dyn SnapshotWriter) -> SnapshotResult<()> {
        writer.write_u32(self.writes)
    }
    fn load_state(&mut self, _version: u32, reader: &mut dyn SnapshotReader) -> SnapshotResult<()> {
        self.writes = reader.read_u32()?;
        Ok(())
    }
}

impl MmioDevice for BoardController {
    fn read(&mut self, offset: u64, size: AccessSize) -> BusResult<u64> {
        if size != AccessSize::U32 {
            return Err(BusFault::TransferError);
        }
        match offset {
            0x04 => Ok(u64::from(self.irq_pending.load(Ordering::Acquire))),
            _ => Ok(0),
        }
    }

    fn write(&mut self, offset: u64, size: AccessSize, value: u64) -> BusResult<()> {
        if size != AccessSize::U32 {
            return Err(BusFault::TransferError);
        }
        self.writes = self.writes.wrapping_add(1);
        match offset {
            0x00 => {
                self.pending_timer_ns.store(value, Ordering::Release);
                Ok(())
            }
            0x04 => {
                self.irq_pending.store(false, Ordering::Release);
                Ok(())
            }
            0x08 => {
                if value != 0 {
                    self.power.request(PowerRequest::PowerOff);
                }
                Ok(())
            }
            _ => Err(BusFault::Unmapped),
        }
    }

    fn reset(&mut self, _hard: bool) {
        self.pending_timer_ns.store(0, Ordering::Release);
        self.irq_pending.store(false, Ordering::Release);
        self.writes = 0;
    }
}

struct SyntheticBoard {
    cpu: Cpu,
    ram: Arc<GuestMemory>,
    bus: AddressSpace,
    scheduler: EventScheduler,
    irq: SimpleIrq,
    irq_line: Arc<AtomicBool>,
    pending_timer_ns: Arc<AtomicU64>,
    power: Arc<PowerControl>,
    cpu_clock: ClockDomain,
    tb_clock: ClockDomain,
    cpu_cycles: u64,
    tb_ticks: u64,
}

impl SyntheticBoard {
    fn drain_events(&mut self) {
        let now = self.scheduler.now();
        while let Some(ev) = self.scheduler.pop_due(now) {
            if ev.tag == TAG_DMA_TIMER {
                let dma: &dyn DmaBus = self.ram.as_ref();
                dma.write_u32_be(PhysAddr::new(DMA_TARGET_PA), DMA_MAGIC)
                    .expect("DMA write failed");
                self.irq_line.store(true, Ordering::Release);
            }
        }
    }

    fn sync_timebase(&mut self) {
        let target_tb = self.tb_clock.ticks_at(self.scheduler.now());
        let delta = target_tb.saturating_sub(self.tb_ticks);
        if delta > 0 {
            self.cpu.tick_timebase(delta);
            self.tb_ticks = target_tb;
        }
    }
}

impl Snapshotable for SyntheticBoard {
    fn snapshot_id(&self) -> &'static str {
        "test.synthetic_board"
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
        writer.write_u32(self.irq.snapshot_version())?;
        self.irq.save_state(writer)?;
        writer.write_u64(self.cpu_cycles)?;
        writer.write_u64(self.tb_ticks)?;
        writer.write_u64(self.pending_timer_ns.load(Ordering::Acquire))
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
        let irq_v = reader.read_u32()?;
        self.irq.load_state(irq_v, reader)?;
        self.cpu_cycles = reader.read_u64()?;
        self.tb_ticks = reader.read_u64()?;
        self.pending_timer_ns
            .store(reader.read_u64()?, Ordering::Release);
        Ok(())
    }
}

impl Machine for SyntheticBoard {
    fn machine_id(&self) -> MachineId {
        SYNTHETIC_DESC.id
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

    fn step_one(&mut self) -> rustyppc_machine::machine::StepOutcome {
        let status = self.cpu.step(&mut self.bus, &self.irq);

        let arm_ns = self.pending_timer_ns.swap(0, Ordering::AcqRel);
        if arm_ns > 0 {
            self.scheduler.schedule_after(arm_ns, TAG_DMA_TIMER);
        }

        if let StepStatus::Retired { cycles } = status {
            self.cpu_cycles = self.cpu_cycles.saturating_add(u64::from(cycles));
            let target = self.cpu_clock.time_for_ticks(self.cpu_cycles);
            self.scheduler.advance_to(target);
            self.sync_timebase();
            self.drain_events();
        }

        rustyppc_machine::machine::StepOutcome {
            cpu: CpuId(0),
            status,
            power: self.power.take(),
        }
    }

    fn advance_idle(&mut self, target: VirtTime) {
        self.scheduler.advance_to(target);
        self.cpu_cycles = self.cpu_clock.ticks_at(self.scheduler.now());
        self.sync_timebase();
        self.drain_events();
    }

    fn reset(&mut self, hard: bool) {
        if hard {
            self.cpu.hard_reset();
            self.ram.clear_zero();
            self.bus.reset_devices(true);
            self.scheduler.reset();
            self.irq.reset(true);
            self.power.clear();
            self.cpu_cycles = 0;
            self.tb_ticks = 0;
        } else {
            self.cpu.soft_reset();
            self.bus.reset_devices(false);
        }
    }
}

struct SyntheticBuilder;

impl MachineBuilder for SyntheticBuilder {
    fn descriptor(&self) -> &'static MachineDescriptor {
        &SYNTHETIC_DESC
    }

    fn build(
        &self,
        _spec: &MachineSpec,
        resources: BuildResources,
    ) -> Result<Box<dyn Machine>, BuildError> {
        let rom = resources.rom.ok_or(BuildError::MissingResource("rom"))?;
        if rom.len() != ROM_SIZE {
            return Err(BuildError::InvalidResource("unexpected ROM length".into()));
        }

        let ram = Arc::new(GuestMemory::new(RAM_SIZE));
        let irq_line = Arc::new(AtomicBool::new(false));
        let pending_timer_ns = Arc::new(AtomicU64::new(0));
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
            AddrRange::new(MMIO_BASE, 0x100).unwrap(),
            10,
            Box::new(BoardController {
                pending_timer_ns: Arc::clone(&pending_timer_ns),
                irq_pending: Arc::clone(&irq_line),
                power: Arc::clone(&power),
                writes: 0,
            }),
        );

        Ok(Box::new(SyntheticBoard {
            cpu: Cpu::ppc32(Ppc32Cpu::new(CpuId(0), &mpc750::PROFILE, 0)),
            ram,
            bus,
            scheduler: EventScheduler::new(),
            irq: SimpleIrq {
                pending: Arc::clone(&irq_line),
            },
            irq_line,
            pending_timer_ns,
            power,
            cpu_clock: ClockDomain::from_hz(266_000_000).unwrap(),
            tb_clock: SYNTHETIC_DESC.cpu.default_timebase_clock,
            cpu_cycles: 0,
            tb_ticks: 0,
        }))
    }
}

fn encode_spr(id: u16) -> u32 {
    let lo = u32::from(id & 0x1F);
    let hi = u32::from((id >> 5) & 0x1F);
    (lo << 5) | hi
}

fn lis(rd: u32, simm: i16) -> u32 {
    (15 << 26) | (rd << 21) | u32::from(simm as u16)
}

fn ori(ra: u32, rs: u32, uimm: u16) -> u32 {
    (24 << 26) | (rs << 21) | (ra << 16) | u32::from(uimm)
}

fn stw(rs: u32, ra: u32, d: i16) -> u32 {
    (36 << 26) | (rs << 21) | (ra << 16) | u32::from(d as u16)
}

fn lwz(rd: u32, ra: u32, d: i16) -> u32 {
    (32 << 26) | (rd << 21) | (ra << 16) | u32::from(d as u16)
}

fn mtspr(id: u16, rs: u32) -> u32 {
    (31 << 26) | (rs << 21) | (encode_spr(id) << 11) | (467 << 1)
}

fn mtmsr(rs: u32) -> u32 {
    (31 << 26) | (rs << 21) | (146 << 1)
}

fn rfi() -> u32 {
    (19 << 26) | (50 << 1)
}

fn build_test_rom() -> Arc<[u8]> {
    let mut rom = vec![0u8; ROM_SIZE];
    let write_words = |buf: &mut [u8], offset: usize, words: &[u32]| {
        for (i, &w) in words.iter().enumerate() {
            let pos = offset + i * 4;
            buf[pos..pos + 4].copy_from_slice(&w.to_be_bytes());
        }
    };

    // Reset vector at 0xFFF0_0100 (offset 0x100):
    // 1. Arm DES DMA timer for 5000 ns at MMIO 0xF000_0000
    // 2. Enable HID0[NAP] and MSR[POW | EE | ME | IP] to enter low-power Idle
    let msr_nap = msr::POW | msr::EE | msr::ME | msr::IP;
    let boot = [
        lis(10, 0xF000u16 as i16),
        ori(3, 0, 5000),
        stw(3, 10, 0),
        lis(4, (HID0_NAP >> 16) as i16),
        ori(4, 4, HID0_NAP as u16),
        mtspr(spr::id::HID0, 4),
        lis(5, (msr_nap >> 16) as i16),
        ori(5, 5, msr_nap as u16),
        mtmsr(5),
        0x6000_0000, // nop (resumed after IRQ rfi)
    ];
    write_words(&mut rom, 0x100, &boot);

    // External interrupt handler at 0xFFF0_0500 (offset 0x500):
    // 1. Acknowledge IRQ at MMIO 0xF000_0004
    // 2. Load DMA result from RAM PA 0x0000_4000 into r20
    // 3. Request PowerOff at MMIO 0xF000_0008 and return via rfi
    let irq_handler = [
        lis(10, 0xF000u16 as i16),
        ori(11, 0, 1),
        stw(11, 10, 4), // ack IRQ
        lis(12, 0),
        lwz(20, 12, DMA_TARGET_PA as i16),
        stw(11, 10, 8), // request PowerOff
        rfi(),
    ];
    write_words(&mut rom, 0x500, &irq_handler);

    Arc::from(rom)
}

#[derive(Default)]
struct MemSnap {
    data: Vec<u8>,
    pos: usize,
}

impl SnapshotWriter for MemSnap {
    fn write_bool(&mut self, val: bool) -> SnapshotResult<()> {
        self.write_u8(u8::from(val))
    }
    fn write_u8(&mut self, val: u8) -> SnapshotResult<()> {
        self.data.push(val);
        Ok(())
    }
    fn write_u16(&mut self, val: u16) -> SnapshotResult<()> {
        self.data.extend_from_slice(&val.to_le_bytes());
        Ok(())
    }
    fn write_u32(&mut self, val: u32) -> SnapshotResult<()> {
        self.data.extend_from_slice(&val.to_le_bytes());
        Ok(())
    }
    fn write_u64(&mut self, val: u64) -> SnapshotResult<()> {
        self.data.extend_from_slice(&val.to_le_bytes());
        Ok(())
    }
    fn write_i64(&mut self, val: i64) -> SnapshotResult<()> {
        self.data.extend_from_slice(&val.to_le_bytes());
        Ok(())
    }
    fn write_bytes(&mut self, data: &[u8]) -> SnapshotResult<()> {
        self.write_u32(data.len() as u32)?;
        self.data.extend_from_slice(data);
        Ok(())
    }
}

impl SnapshotReader for MemSnap {
    fn read_bool(&mut self) -> SnapshotResult<bool> {
        Ok(self.read_u8()? != 0)
    }
    fn read_u8(&mut self) -> SnapshotResult<u8> {
        let mut b = [0u8; 1];
        self.read_exact(&mut b)?;
        Ok(b[0])
    }
    fn read_u16(&mut self) -> SnapshotResult<u16> {
        let mut b = [0u8; 2];
        self.read_exact(&mut b)?;
        Ok(u16::from_le_bytes(b))
    }
    fn read_u32(&mut self) -> SnapshotResult<u32> {
        let mut b = [0u8; 4];
        self.read_exact(&mut b)?;
        Ok(u32::from_le_bytes(b))
    }
    fn read_u64(&mut self) -> SnapshotResult<u64> {
        let mut b = [0u8; 8];
        self.read_exact(&mut b)?;
        Ok(u64::from_le_bytes(b))
    }
    fn read_i64(&mut self) -> SnapshotResult<i64> {
        let mut b = [0u8; 8];
        self.read_exact(&mut b)?;
        Ok(u64::from_le_bytes(b) as i64)
    }
    fn read_exact(&mut self, dst: &mut [u8]) -> SnapshotResult<()> {
        let end = self.pos + dst.len();
        let slice = self
            .data
            .get(self.pos..end)
            .ok_or(SnapshotError::UnexpectedEof)?;
        dst.copy_from_slice(slice);
        self.pos = end;
        Ok(())
    }
    fn read_bytes(&mut self) -> SnapshotResult<Vec<u8>> {
        let len = self.read_u32()? as usize;
        let mut out = vec![0u8; len];
        self.read_exact(&mut out)?;
        Ok(out)
    }
}

fn make_factory_and_spec() -> (MachineFactory, DeviceCatalog, MachineSpec, Arc<[u8]>) {
    let mut factory = MachineFactory::new();
    assert!(factory.register(Box::new(SyntheticBuilder)));
    let devices = DeviceCatalog::new();
    let mut spec = MachineSpec::new("test.synthetic-board", "mpc750");
    spec.dimm_mib = vec![1];
    spec.rom_size_bytes = Some(ROM_SIZE);
    let rom = build_test_rom();
    (factory, devices, spec, rom)
}

fn run_to_poweroff(machine: &mut dyn Machine) -> (usize, bool) {
    let mut saw_idle = false;
    for step in 0..100 {
        let out = machine.step_one();
        if out.power == Some(PowerRequest::PowerOff) {
            assert_eq!(out.status, StepStatus::Retired { cycles: 1 });
            return (step + 1, saw_idle);
        }
        if out.status == StepStatus::Idle {
            saw_idle = true;
            let wake = machine
                .next_wakeup()
                .expect("expected scheduled DES timer while idle");
            machine.advance_idle(wake);
        }
    }
    panic!("synthetic board did not power off within 100 steps");
}

#[test]
fn synthetic_board_idle_des_timer_dma_irq_and_poweroff() {
    let (factory, devices, spec, rom) = make_factory_and_spec();
    let mut machine = factory
        .build(&spec, &devices, BuildResources { rom: Some(rom) })
        .unwrap();

    let (steps, saw_idle) = run_to_poweroff(machine.as_mut());
    assert!(
        saw_idle,
        "board should enter low-power Idle before DES wakeup"
    );
    assert!(steps < 50);

    // Inspect CPU and physical RAM via disjoint borrow.
    let (cpu, bus) = machine.cpu_and_bus_mut(CpuId(0)).unwrap();
    let Cpu::Ppc32(core) = cpu;
    assert_eq!(core.state().gpr[20], DMA_MAGIC);
    assert_eq!(
        bus.read_u32(PhysAddr::new(DMA_TARGET_PA)).unwrap(),
        DMA_MAGIC
    );
}

#[test]
fn synthetic_board_full_machine_snapshot_roundtrip_is_bit_exact() {
    let (factory, devices, spec, rom) = make_factory_and_spec();

    // Instance A runs straight through to PowerOff.
    let mut machine_a = factory
        .build(
            &spec,
            &devices,
            BuildResources {
                rom: Some(Arc::clone(&rom)),
            },
        )
        .unwrap();
    let _ = run_to_poweroff(machine_a.as_mut());

    // Instance B runs 5 steps (right after arming the DES timer), then snapshots into Instance C.
    let mut machine_b = factory
        .build(
            &spec,
            &devices,
            BuildResources {
                rom: Some(Arc::clone(&rom)),
            },
        )
        .unwrap();
    for _ in 0..5 {
        let out = machine_b.step_one();
        assert_eq!(out.power, None);
    }
    assert!(machine_b.next_wakeup().is_some());

    let mut snap = MemSnap::default();
    let ver = machine_b.snapshot_version();
    machine_b.save_state(&mut snap).unwrap();

    let mut machine_c = factory
        .build(&spec, &devices, BuildResources { rom: Some(rom) })
        .unwrap();
    machine_c.load_state(ver, &mut snap).unwrap();
    assert_eq!(snap.pos, snap.data.len());

    let _ = run_to_poweroff(machine_c.as_mut());

    assert_eq!(machine_c.now(), machine_a.now());
    let Cpu::Ppc32(core_a) = machine_a.cpu(CpuId(0)).unwrap();
    let Cpu::Ppc32(core_c) = machine_c.cpu(CpuId(0)).unwrap();
    assert_eq!(core_c.state(), core_a.state());
}
