use rustyppc_core::addr::PhysAddr;
use rustyppc_cpu::cpu::StepStatus;
use rustyppc_cpu::ppc::exception::msr;
use rustyppc_cpu::ppc::spr;

use super::harness::{Asm, TestBus, TestIrq, new_mpc750, ppc32_mut, ppc32_ref, run_until_pc};

/// `HID0[NAP]` (MSB-0 bit 9; `MPC750UM Table 2-4`).
const HID0_NAP: u32 = 1 << (31 - 9);

#[test]
fn lwarx_stwcx_retries_after_cache_line_invalidation() {
    let mut cpu = new_mpc750();
    let mut bus = TestBus::new_ram_and_rom(0x2_0000, 0x1_0000);
    let irq = TestIrq::default();

    let counter_pa = 0x0000_4040u32;
    bus.write_be32(counter_pa, 10);

    // Atomic increment loop: `addi r6, r6, 1` does not modify CR0, preserving stwcx. result.
    let mut prog = Asm::new(0x0000_2000);
    prog.load_u32(4, counter_pa);
    prog.li(6, 0); // attempt counter
    let loop_pc = prog.pc();
    prog.lwarx(5, 0, 4);
    prog.addi(5, 5, 1);
    prog.stwcx_rc(5, 0, 4);
    prog.addi(6, 6, 1);
    prog.bne_to(loop_pc);
    let halt_pc = prog.pc();
    prog.nop();
    prog.load_into(&mut bus);

    ppc32_mut(&mut cpu).state_mut().pc = 0x0000_2000;
    ppc32_mut(&mut cpu).state_mut().msr = msr::ME;

    // Run through the first `lwarx` and `addi`, stopping right before `stwcx.`.
    run_until_pc(&mut cpu, &mut bus, &irq, loop_pc + 8, 20);
    assert_eq!(ppc32_ref(&cpu).state().reservation, Some(counter_pa));

    // Invalidate a different address in the same 32-byte granule (0x4040..0x4060).
    cpu.invalidate_reservation(PhysAddr::from_u32(counter_pa + 12));
    assert_eq!(ppc32_ref(&cpu).state().reservation, None);

    // Continue: first stwcx. fails (does not store), loop retries and commits on attempt 2.
    run_until_pc(&mut cpu, &mut bus, &irq, halt_pc, 40);

    assert_eq!(ppc32_ref(&cpu).state().gpr[6], 2);
    assert_eq!(bus.read_be32(counter_pa), 11);
    assert_eq!(ppc32_ref(&cpu).state().reservation, None);
}

#[test]
fn nap_idle_wakes_on_decrementer_and_handles_external_irq_priority() {
    let mut cpu = new_mpc750();
    let mut bus = TestBus::new_ram_and_rom(0x2_0000, 0x1_0000);
    let mut irq = TestIrq::default();

    // Main program: arm HID0[NAP], load DEC = 5, enable MSR[POW|EE|ME] -> enter Idle,
    // wait to be woken by Decrementer handler, then re-enable EE so pending INT# also delivers.
    let mut prog = Asm::new(0x0000_2000);
    prog.load_u32(3, HID0_NAP);
    prog.mtspr(spr::id::HID0, 3);
    prog.li(3, 5);
    prog.mtspr(spr::id::DEC, 3);
    prog.load_u32(3, msr::POW | msr::EE | msr::ME);
    prog.mtmsr(3);
    let after_nap_pc = prog.pc();
    prog.nop();
    prog.nop();
    let halt_pc = prog.pc();
    prog.nop();
    prog.load_into(&mut bus);

    // --- External Interrupt Handler at 0x0000_0500 ---
    let mut ext = Asm::new(0x0000_0500);
    ext.addi(21, 21, 1);
    // Clear EE in SRR1 so level-triggered INT# does not immediately re-enter until cleared.
    ext.mfspr(10, spr::id::SRR1);
    ext.load_u32(11, !msr::EE);
    ext.emit((31 << 26) | (10 << 21) | (10 << 16) | (11 << 11) | (28 << 1)); // and r10, r10, r11
    ext.mtspr(spr::id::SRR1, 10);
    ext.rfi();
    ext.load_into(&mut bus);

    // --- Decrementer Handler at 0x0000_0900 ---
    let mut dec = Asm::new(0x0000_0900);
    dec.addi(20, 20, 1);
    dec.load_u32(10, 0x0001_0000);
    dec.mtspr(spr::id::DEC, 10);
    dec.rfi();
    dec.load_into(&mut bus);

    ppc32_mut(&mut cpu).state_mut().pc = 0x0000_2000;
    ppc32_mut(&mut cpu).state_mut().msr = msr::ME;

    // Run up to `after_nap_pc` where `MSR[POW]` is now set.
    run_until_pc(&mut cpu, &mut bus, &irq, after_nap_pc, 20);
    assert_eq!(cpu.step(&mut bus, &irq), StepStatus::Idle);

    // Counting DEC down to 0 must stay Idle; crossing 0 -> 0xFFFF_FFFF latches DEC.
    cpu.tick_timebase(5);
    assert_eq!(cpu.step(&mut bus, &irq), StepStatus::Idle);

    cpu.tick_timebase(1);
    // Assert INT# simultaneously: INT# must preempt DEC while DEC remains latched.
    irq.pending = true;
    assert_eq!(cpu.step(&mut bus, &irq), StepStatus::Retired { cycles: 1 });
    assert_eq!(ppc32_ref(&cpu).state().pc, 0x0000_0500);
    assert!(ppc32_ref(&cpu).is_dec_pending());

    // Finish ExternalInterrupt handler -> returns to after_nap_pc with EE=0, POW=0.
    run_until_pc(&mut cpu, &mut bus, &irq, after_nap_pc, 20);
    assert_eq!(ppc32_ref(&cpu).state().gpr[21], 1);
    assert!(ppc32_ref(&cpu).is_dec_pending());

    // Clear external IRQ and re-enable EE: pending DEC fires immediately and resumes main flow.
    irq.pending = false;
    ppc32_mut(&mut cpu).state_mut().msr |= msr::EE;
    assert_eq!(cpu.step(&mut bus, &irq), StepStatus::Retired { cycles: 1 });
    assert_eq!(ppc32_ref(&cpu).state().pc, 0x0000_0900);
    assert!(!ppc32_ref(&cpu).is_dec_pending());

    run_until_pc(&mut cpu, &mut bus, &irq, halt_pc, 20);
    assert_eq!(ppc32_ref(&cpu).state().gpr[20], 1);
    assert_eq!(ppc32_ref(&cpu).state().dec, 0x0001_0000);
}
