use super::harness::{Asm, TestBus, TestIrq, new_mpc750, ppc32_mut, ppc32_ref, run_until_pc};
use rustyppc_cpu::ppc::exception::msr;
use rustyppc_cpu::ppc::spr;

#[test]
fn lazy_fpu_unavailable_and_syscall_round_trip() {
    let mut cpu = new_mpc750();
    let mut bus = TestBus::new_ram_and_rom(0x2_0000, 0x1_0000);
    let irq = TestIrq::default();

    // Seed IEEE 754 doubles in RAM at PA 0x0000_4000: a = 1.5, b = 2.0, c = 0.25.
    bus.write_be64(0x0000_4000, 1.5_f64.to_bits());
    bus.write_be64(0x0000_4008, 2.0_f64.to_bits());
    bus.write_be64(0x0000_4010, 0.25_f64.to_bits());

    // Start directly in user mode with MSR[FP] == 0 so the first FP instruction traps.
    ppc32_mut(&mut cpu).state_mut().pc = 0x0000_2000;
    ppc32_mut(&mut cpu).state_mut().msr = msr::PR | msr::ME;

    let mut prog = Asm::new(0x0000_2000);
    prog.load_u32(4, 0x0000_4000);
    prog.lfd(1, 4, 0); // traps to 0x0800 -> handler sets SRR1[FP] -> retries cleanly
    prog.lfd(2, 4, 8);
    prog.lfd(3, 4, 16);
    // f4 = 1.5 * 2.0 + 0.25 = 3.25
    prog.fmadd(4, 1, 2, 3, false);
    // f5 = single(3.25 / 2.0) = 1.625
    prog.fdivs(5, 4, 2, false);
    // f6 = trunc_to_i32(3.25) = 3
    prog.fctiwz(6, 4, false);
    prog.stfd(4, 4, 0x20);
    prog.stfs(5, 4, 0x28);
    prog.li(5, 0x2C);
    prog.stfiwx(6, 4, 5);

    // Invoke system call: kernel adds 2 to r3 and returns to the next instruction.
    prog.li(3, 40);
    prog.sc();
    let halt_pc = prog.pc();
    prog.nop();
    prog.load_into(&mut bus);

    // --- FpUnavailable Handler at 0x0000_0800 ---
    let mut fp_exc = Asm::new(0x0000_0800);
    fp_exc.addi(20, 20, 1);
    fp_exc.mfspr(10, spr::id::SRR1);
    fp_exc.ori(10, 10, msr::FP as u16);
    fp_exc.mtspr(spr::id::SRR1, 10);
    fp_exc.rfi();
    fp_exc.load_into(&mut bus);

    // --- SystemCall Handler at 0x0000_0C00 ---
    let mut sc_exc = Asm::new(0x0000_0C00);
    sc_exc.addi(21, 21, 1);
    sc_exc.addi(3, 3, 2);
    sc_exc.rfi();
    sc_exc.load_into(&mut bus);

    run_until_pc(&mut cpu, &mut bus, &irq, halt_pc, 100);

    let st = ppc32_ref(&cpu).state();
    assert_eq!(st.gpr[20], 1, "lazy FPU handler must fire exactly once");
    assert_eq!(st.gpr[21], 1, "syscall handler must fire exactly once");
    assert_eq!(st.gpr[3], 42);
    assert_ne!(st.msr & msr::FP, 0);
    assert_ne!(st.msr & msr::PR, 0);

    assert_eq!(bus.read_be64(0x0000_4020), 3.25_f64.to_bits());
    assert_eq!(bus.read_be32(0x0000_4028), 1.625_f32.to_bits());
    assert_eq!(bus.read_be32(0x0000_402C), 3);
}

#[test]
fn iabr_breakpoint_and_branch_trace_exceptions() {
    let mut cpu = new_mpc750();
    let mut bus = TestBus::new_ram_and_rom(0x2_0000, 0x1_0000);
    let irq = TestIrq::default();

    let mut prog = Asm::new(0x0000_2000);
    prog.li(3, 10);
    let iabr_pc = prog.pc();
    prog.addi(3, 3, 5); // triggers IABR before executing; retries after handler clears IABR
    prog.cmpwi(0, 3, 99);
    // Not-taken conditional branch still fires Branch Trace (`MSR[BE]`).
    let skip_slot = prog.placeholder();
    prog.addi(3, 3, 1); // reached after Trace handler returns
    let halt_pc = prog.pc();
    prog.nop();
    prog.patch_bc(skip_slot, 12, 2, halt_pc); // beq cr0, halt_pc (not taken)
    prog.load_into(&mut bus);

    // --- IABR Handler at 0x0000_1300 ---
    let mut iabr = Asm::new(0x0000_1300);
    iabr.addi(20, 20, 1);
    iabr.li(10, 0);
    iabr.mtspr(spr::id::IABR, 10);
    iabr.rfi(); // rfi must suppress Trace even though SRR1 has BE=1
    iabr.load_into(&mut bus);

    // --- Trace Handler at 0x0000_0D00 ---
    let mut trace = Asm::new(0x0000_0D00);
    trace.addi(21, 21, 1);
    trace.mfspr(22, spr::id::SRR0);
    // Clear MSR[BE] (bit 22 MSB-0 = 0x0200) in SRR1 so execution finishes without re-tracing.
    trace.mfspr(10, spr::id::SRR1);
    trace.load_u32(11, !msr::BE);
    trace.emit((31 << 26) | (10 << 21) | (10 << 16) | (11 << 11) | (28 << 1)); // and r10, r10, r11
    trace.mtspr(spr::id::SRR1, 10);
    trace.rfi();
    trace.load_into(&mut bus);

    // Arm IABR (BE=1, TE=0 for real mode) and enable branch trace MSR[BE].
    let st = ppc32_mut(&mut cpu).state_mut();
    st.pc = 0x0000_2000;
    st.msr = msr::ME | msr::BE;
    st.iabr = iabr_pc | 0b10;

    run_until_pc(&mut cpu, &mut bus, &irq, halt_pc, 100);

    let st = ppc32_ref(&cpu).state();
    assert_eq!(st.gpr[20], 1, "IABR must fire once");
    assert_eq!(
        st.gpr[21], 1,
        "not-taken conditional branch must fire MSR[BE] Trace once"
    );
    assert_eq!(
        st.gpr[22],
        halt_pc - 4,
        "Trace SRR0 must point to the instruction after bc"
    );
    assert_eq!(st.gpr[3], 16);
}
