use super::harness::{Asm, TestBus, TestIrq, new_mpc750, ppc32_ref, run_until_pc};
use rustyppc_cpu::ppc::spr;

/// `HID0[DCE]` (Data Cache Enable, MSB-0 bit 17; `MPC750UM Table 2-4`).
const HID0_DCE: u32 = 1 << (31 - 17);

#[test]
fn real_mode_boot_call_stack_loop_bitfield_and_dcbz() {
    let mut cpu = new_mpc750();
    let mut bus = TestBus::new_ram_and_rom(0x2_0000, 0x1_0000);
    let irq = TestIrq::default();

    // Seed input array at PA 0x0000_3000 (4 big-endian words).
    let inputs: [u32; 4] = [0x1122_3344, 0x0001_0002, 0x0003_0004, 0x0005_0006];
    for (i, &w) in inputs.iter().enumerate() {
        bus.write_be32(0x0000_3000 + (i as u32) * 4, w);
    }

    // Seed scratch buffer at PA 0x0000_4000..0x0000_4040 with non-zero sentinels for dcbz.
    for offset in (0..0x40u32).step_by(4) {
        bus.write_be32(0x0000_4000 + offset, 0xDEAD_BEEF);
    }

    // Boot code at the hard-reset vector 0xFFF0_0100 (MSR[IP] == 1 after reset).
    let mut rom = Asm::new(0xFFF0_0100);

    // Enable data cache so `dcbz` clears a 32-byte cache line instead of raising Alignment.
    rom.load_u32(3, HID0_DCE);
    rom.mtspr(spr::id::HID0, 3);
    rom.sync();

    // Clear the 32-byte line containing 0x0000_4008 (i.e. 0x0000_4000..0x0000_4020) and
    // synchronize so the zeroed cache line is written back to external bus RAM.
    rom.load_u32(4, 0x0000_4000);
    rom.li(5, 8);
    rom.dcbz(4, 5);
    rom.sync();

    // Initialize stack pointer and caller-saved sentinels in r28..r31.
    rom.load_u32(1, 0x0001_0000);
    rom.load_u32(28, 0xAAAA_0028);
    rom.load_u32(29, 0xAAAA_0029);
    rom.load_u32(30, 0xAAAA_0030);
    rom.load_u32(31, 0xAAAA_0031);

    // Call helper(src = 0x0000_3000, count = 4, out = 0x0000_5000).
    rom.load_u32(3, 0x0000_3000);
    rom.li(4, 4);
    rom.load_u32(5, 0x0000_5000);
    let call_slot = rom.placeholder();

    // Store returned sum at 0x0000_5008 and stop at halt_pc.
    rom.load_u32(6, 0x0000_5000);
    rom.stw(3, 6, 8);
    let halt_pc = rom.pc();
    rom.nop();

    // Subroutine: prologue saves LR and r28..r31 on stack.
    let helper_pc = rom.pc();
    rom.patch_bl(call_slot, helper_pc);
    rom.mflr(0);
    rom.stw(0, 1, 4);
    rom.stwu(1, 1, -64);
    rom.stmw(28, 1, 16);

    // Sum `count` words using `lwzu` + `mtctr`/`bdnz`.
    rom.addi(28, 3, -4); // cursor = src - 4
    rom.li(29, 0); // accumulator = 0
    rom.mtctr(4);
    let loop_pc = rom.pc();
    rom.lwzu(30, 28, 4);
    rom.add(29, 29, 30);
    rom.bdnz_to(loop_pc);

    // Byte-reverse load of inputs[0] (0x1122_3344 -> 0x4433_2211), store at out[0].
    rom.li(30, 0);
    rom.lwbrx(31, 3, 30);
    rom.stw(31, 5, 0);

    // Byte-reverse halfword store of low 16 bits (0x2211 -> bytes 0x11, 0x22) at out + 4.
    rom.li(30, 4);
    rom.sthbrx(31, 5, 30);

    // Pack bitfield with rlwinm + rlwimi:
    // Start with r30 = (0x4433_2211 << 8) & 0x00FF_FF00 = 0x0022_1100 (bits 8..=23 MSB-0).
    // Insert low byte of accumulator (r29) into bits 24..=31 MSB-0.
    rom.rlwinm(30, 31, 8, 8, 23, false);
    rom.rlwimi(30, 29, 0, 24, 31, false);
    rom.stw(30, 5, 12);

    // Return sum in r3, restore r28..r31, stack frame, and LR.
    rom.mr(3, 29);
    rom.lmw(28, 1, 16);
    rom.addi(1, 1, 64);
    rom.lwz(0, 1, 4);
    rom.mtlr(0);
    rom.blr();

    rom.load_into(&mut bus);

    assert_eq!(ppc32_ref(&cpu).state().pc, 0xFFF0_0100);
    run_until_pc(&mut cpu, &mut bus, &irq, halt_pc, 200);

    let expected_sum = inputs
        .iter()
        .copied()
        .fold(0u32, |acc, v| acc.wrapping_add(v));
    let expected_packed = 0x0022_1100 | (expected_sum & 0xFF);

    let st = ppc32_ref(&cpu).state();
    assert_eq!(st.gpr[3], expected_sum);
    assert_eq!(st.gpr[1], 0x0001_0000);
    assert_eq!(st.gpr[28], 0xAAAA_0028);
    assert_eq!(st.gpr[29], 0xAAAA_0029);
    assert_eq!(st.gpr[30], 0xAAAA_0030);
    assert_eq!(st.gpr[31], 0xAAAA_0031);

    assert_eq!(bus.read_be32(0x0000_5000), 0x4433_2211);
    assert_eq!(bus.read_bytes(0x0000_5004, 2), vec![0x11, 0x22]);
    assert_eq!(bus.read_be32(0x0000_5008), expected_sum);
    assert_eq!(bus.read_be32(0x0000_500C), expected_packed);

    // dcbz cleared 0x0000_4000..0x0000_4020 and left 0x0000_4020..0x0000_4040 untouched.
    assert!(bus.read_bytes(0x0000_4000, 32).iter().all(|&b| b == 0));
    assert_eq!(bus.read_be32(0x0000_4020), 0xDEAD_BEEF);
}
