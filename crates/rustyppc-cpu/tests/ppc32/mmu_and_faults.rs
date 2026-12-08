use super::harness::{Asm, TestBus, TestIrq, new_mpc750, ppc32_mut, ppc32_ref, run_until_pc};
use rustyppc_cpu::ppc::exception::{isi_srr1, msr};
use rustyppc_cpu::ppc::{mmu, spr};

/// Computes the primary PTEG physical address and `(pte0, pte1)` for a 32-bit HTAB entry.
fn make_primary_pte(
    sdr1: u32,
    vsid: u32,
    ea: u32,
    pa_page: u32,
    wimg: u32,
    pp: u32,
) -> (u32, u32, u32) {
    let page_index = (ea >> 12) & 0xFFFF;
    let api = (ea >> 22) & 0x3F;
    let hash = (vsid & 0x7_FFFF) ^ page_index;
    let htaborg = sdr1 & 0xFFFF_0000;
    let htabmask = sdr1 & 0x01FF;
    let pteg_pa = htaborg | (((hash >> 10) & htabmask) << 16) | ((hash & 0x3FF) << 6);
    let pte0 = 0x8000_0000 | (vsid << 7) | api;
    let pte1 = (pa_page & 0xFFFF_F000) | ((wimg & 0xF) << 3) | (pp & 0x3);
    (pteg_pa, pte0, pte1)
}

#[test]
fn mmu_bat_htab_dsi_demand_page_dabr_and_isi_no_exec() {
    let mut cpu = new_mpc750();
    // 256 KiB low RAM: vectors (0x0000..0x2000), setup (0x2000), user code (0x3000),
    // HTAB (0x1_0000..0x2_0000), data page (0x2_5000..0x2_6000).
    let mut bus = TestBus::new_ram_and_rom(0x4_0000, 0x1_0000);
    let irq = TestIrq::default();

    let sdr1 = 0x0001_0000u32; // 64 KiB HTAB at PA 0x0001_0000 (HTABMASK = 0)
    let vsid_data = 0x0000_0025u32;
    let data_va = 0x1000_5000u32;
    let data_pa = 0x0002_5000u32;
    let dabr_va = 0x1000_5010u32;
    let (pteg_pa, pte0, pte1) = make_primary_pte(sdr1, vsid_data, data_va, data_pa, 0b0010, 0b10);

    // Start in real supervisor mode with IP=0 (low vectors 0x0000_0xxx) and ME=1.
    ppc32_mut(&mut cpu).state_mut().pc = 0x0000_2000;
    ppc32_mut(&mut cpu).state_mut().msr = msr::ME;

    let done_pc = 0x0000_2F00u32;

    // --- Supervisor bootstrap at PA 0x0000_2000 ---
    let mut boot = Asm::new(0x0000_2000);
    // IBAT0: map VA 0x8000_0000..0x8002_0000 (128 KiB, Vs=1, Vp=1) -> PA 0x0000_0000 (WIMG=0010, PP=10).
    boot.load_u32(3, 0x8000_0003);
    boot.mtspr(spr::id::IBAT0U, 3);
    boot.load_u32(3, 0x0000_0012);
    boot.mtspr(spr::id::IBAT0U + 1, 3);

    // SDR1 = 0x0001_0000.
    boot.load_u32(3, sdr1);
    boot.mtspr(spr::id::SDR1, 3);

    // SR[1] (VA 0x1xxx_xxxx): T=0, Ks=0, Ku=1, N=0, VSID=0x25.
    boot.load_u32(3, 0x2000_0000 | vsid_data);
    boot.mtsr(1, 3);

    // SR[2] (VA 0x2xxx_xxxx): T=0, Ks=0, Ku=1, N=1 (no-execute), VSID=0x26.
    boot.load_u32(3, 0x3000_0026);
    boot.mtsr(2, 3);

    // DABR: match translated store to VA 0x1000_5010 (BT=1, DW=1, DR=0).
    boot.load_u32(3, dabr_va | 0b110);
    boot.mtspr(spr::id::DABR, 3);

    // Zero exception counters r21 (page fault), r22 (DABR), r23 (ISI).
    boot.li(21, 0);
    boot.li(22, 0);
    boot.li(23, 0);

    // Enter translated user mode at VA 0x8000_3000 via rfi.
    boot.load_u32(3, 0x8000_3000);
    boot.mtspr(spr::id::SRR0, 3);
    boot.load_u32(3, msr::IR | msr::DR | msr::PR | msr::ME);
    boot.mtspr(spr::id::SRR1, 3);
    boot.sync();
    boot.isync();
    boot.rfi();
    boot.load_into(&mut bus);

    // --- User code at PA 0x0000_3000 (executed via IBAT0 at VA 0x8000_3000) ---
    let mut user = Asm::new(0x0000_3000);
    user.load_u32(4, data_va);
    user.load_u32(3, 0x1357_2468);
    // 1. Store to unmapped page -> DSI (NOT_FOUND | STORE), repaired by handler, then retried.
    user.stw(3, 4, 0);
    // 2. Load back from newly mapped page -> verifies translation and R/C updates.
    user.lwz(5, 4, 0);
    // 3. Store to 0x1000_5010 -> triggers DABR match DSI; handler clears DABR and retries.
    user.load_u32(6, 0xCAFE_BABE);
    user.stw(6, 4, 0x10);
    // 4. Jump to no-execute segment VA 0x2000_0000 -> triggers ISI (NO_EXEC_OR_GUARDED).
    user.load_u32(7, 0x2000_0000);
    user.mtlr(7);
    user.blr();
    user.load_into(&mut bus);

    // --- DSI Handler at PA 0x0000_0300 (runs in real supervisor mode) ---
    let mut dsi = Asm::new(0x0000_0300);
    dsi.mfspr(10, spr::id::DSISR);
    dsi.mfspr(11, spr::id::DAR);
    // Check DABR_MATCH (MSB-0 bit 9 = 0x0040_0000).
    dsi.rlwinm(12, 10, 10, 31, 31, true); // CR0[EQ]=0 if bit 9 set
    let branch_to_dabr = dsi.placeholder();

    // Demand-paging branch: install PTE into primary PTEG slot 0 and retry faulting instruction.
    dsi.load_u32(13, pteg_pa);
    dsi.load_u32(14, pte0);
    dsi.load_u32(15, pte1);
    dsi.stw(14, 13, 0);
    dsi.stw(15, 13, 4);
    dsi.addi(21, 21, 1);
    dsi.sync();
    dsi.rfi();

    // DABR branch: clear DABR and retry faulting store.
    let dabr_handler_pc = dsi.pc();
    dsi.patch_bc(branch_to_dabr, 4, 2, dabr_handler_pc); // bne cr0, dabr_handler_pc
    dsi.li(13, 0);
    dsi.mtspr(spr::id::DABR, 13);
    dsi.addi(22, 22, 1);
    dsi.sync();
    dsi.rfi();
    dsi.load_into(&mut bus);

    // --- ISI Handler at PA 0x0000_0400 ---
    let mut isi = Asm::new(0x0000_0400);
    isi.addi(23, 23, 1);
    isi.mfspr(24, spr::id::SRR0);
    isi.mfspr(25, spr::id::SRR1);
    isi.b_to(done_pc);
    isi.load_into(&mut bus);

    // Stop marker at done_pc.
    bus.write_be32(done_pc, 0x6000_0000);

    run_until_pc(&mut cpu, &mut bus, &irq, done_pc, 200);

    let st = ppc32_ref(&cpu).state();
    assert_eq!(st.gpr[21], 1, "expected exactly 1 demand-paging DSI");
    assert_eq!(st.gpr[22], 1, "expected exactly 1 DABR DSI");
    assert_eq!(st.gpr[23], 1, "expected exactly 1 no-execute ISI");
    assert_eq!(st.gpr[5], 0x1357_2468);
    assert_eq!(st.gpr[24], 0x2000_0000);
    assert_ne!(st.gpr[25] & isi_srr1::NO_EXEC_OR_GUARDED, 0);

    // Verify physical data page contents written through virtual addresses.
    assert_eq!(bus.read_be32(data_pa), 0x1357_2468);
    assert_eq!(bus.read_be32(data_pa + 0x10), 0xCAFE_BABE);

    // Verify hardware updated both Referenced (bit 23) and Changed (bit 24) in PTE1.
    const PTE_R: u32 = 1 << (31 - 23);
    const PTE_C: u32 = 1 << (31 - 24);
    let stored_pte1 = bus.read_be32(pteg_pa + 4);
    assert_eq!(stored_pte1, pte1 | PTE_R | PTE_C);
    // Last DSI was DABR on a store to 0x1000_5010.
    assert_eq!(st.dar, dabr_va);
    assert_eq!(st.dsisr, mmu::dsisr::DABR_MATCH | mmu::dsisr::STORE);
}
