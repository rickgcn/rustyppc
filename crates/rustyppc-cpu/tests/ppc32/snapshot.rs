use rustyppc_core::snapshot::Snapshotable;
use rustyppc_cpu::cpu::StepStatus;
use rustyppc_cpu::ppc::exception::msr;
use rustyppc_cpu::ppc::spr;

use super::harness::{Asm, MemSnapshot, TestBus, TestIrq, new_mpc750, ppc32_mut, ppc32_ref};

/// Builds a mixed integer + FP + reservation + syscall + timebase program and returns `(bus, halt_pc)`.
fn build_mixed_workload() -> (TestBus, u32) {
    let mut bus = TestBus::new_ram_and_rom(0x2_0000, 0x1_0000);
    bus.write_be64(0x0000_4000, 3.5_f64.to_bits());
    bus.write_be64(0x0000_4008, 2.25_f64.to_bits());
    bus.write_be64(0x0000_4010, (-1.125_f64).to_bits());
    bus.write_be32(0x0000_4040, 100);

    let mut prog = Asm::new(0x0000_2000);
    prog.load_u32(4, 0x0000_4000);
    prog.lfd(1, 4, 0);
    prog.lfd(2, 4, 8);
    prog.lfd(3, 4, 16);
    prog.fmadd(4, 1, 2, 3, true); // updates FPSCR + CR1
    prog.stfd(4, 4, 0x20);

    // Acquire a reservation right around the midpoint of the workload.
    prog.load_u32(5, 0x0000_4040);
    prog.lwarx(6, 0, 5);
    prog.addi(6, 6, 7);
    prog.mftb(7, spr::id::TBL_RO);
    prog.add(6, 6, 7);
    prog.stwcx_rc(6, 0, 5);

    // Invoke syscall, then run a small loop.
    prog.sc();
    prog.li(8, 5);
    prog.mtctr(8);
    let loop_pc = prog.pc();
    prog.addi(6, 6, 3);
    prog.bdnz_to(loop_pc);
    prog.stw(6, 5, 4);
    let halt_pc = prog.pc();
    prog.nop();
    prog.load_into(&mut bus);

    // Syscall handler at 0x0000_0C00.
    let mut sc = Asm::new(0x0000_0C00);
    sc.addi(6, 6, 10);
    sc.rfi();
    sc.load_into(&mut bus);

    (bus, halt_pc)
}

#[test]
fn mid_execution_snapshot_roundtrip_is_bit_exact() {
    let (mut bus_ref, halt_pc) = build_mixed_workload();
    let mut bus_split = bus_ref.clone();
    let irq = TestIrq::default();

    let mut cpu_ref = new_mpc750();
    let mut cpu_split = new_mpc750();
    for cpu in [&mut cpu_ref, &mut cpu_split] {
        let st = ppc32_mut(cpu).state_mut();
        st.pc = 0x0000_2000;
        st.msr = msr::FP | msr::ME;
        st.dec = 8; // will cross 0 -> 0xFFFF_FFFF mid-run to exercise dec_pending in snapshot
    }

    // Run reference instance straight to halt, advancing timebase by 1 per step.
    let mut total_steps = 0usize;
    while ppc32_ref(&cpu_ref).state().pc != halt_pc {
        assert!(matches!(
            cpu_ref.step(&mut bus_ref, &irq),
            StepStatus::Retired { .. }
        ));
        cpu_ref.tick_timebase(1);
        total_steps += 1;
        assert!(total_steps < 200, "reference run did not halt");
    }

    // Run split instance halfway (cutting while reservation is active AND dec_pending is true).
    let cut_step = 10usize;
    assert!(cut_step < total_steps);
    for _ in 0..cut_step {
        assert!(matches!(
            cpu_split.step(&mut bus_split, &irq),
            StepStatus::Retired { .. }
        ));
        cpu_split.tick_timebase(1);
    }
    assert!(ppc32_ref(&cpu_split).state().reservation.is_some());
    assert!(ppc32_ref(&cpu_split).is_dec_pending());

    // Snapshot cpu_split into memory and restore into a brand-new Cpu instance.
    let mut snap = MemSnapshot::new();
    let version = cpu_split.snapshot_version();
    cpu_split.save_state(&mut snap).expect("save_state failed");

    let mut cpu_restored = new_mpc750();
    cpu_restored
        .load_state(version, &mut snap)
        .expect("load_state failed");
    assert!(
        snap.is_exhausted(),
        "snapshot stream had trailing unread bytes"
    );
    let mut bus_restored = bus_split.clone();

    // Advance restored instance for the remaining steps.
    for _ in cut_step..total_steps {
        assert!(matches!(
            cpu_restored.step(&mut bus_restored, &irq),
            StepStatus::Retired { .. }
        ));
        cpu_restored.tick_timebase(1);
    }

    // Restored instance must match continuous reference execution bit-for-bit.
    assert_eq!(
        ppc32_ref(&cpu_restored).state(),
        ppc32_ref(&cpu_ref).state()
    );
    assert_eq!(bus_restored, bus_ref);
    assert_eq!(ppc32_ref(&cpu_restored).state().pc, halt_pc);

    // Original frozen split instance must remain completely isolated and unchanged.
    assert_ne!(ppc32_ref(&cpu_split).state().pc, halt_pc);
}
