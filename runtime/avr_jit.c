#include "avr_jit.h"
#include "avr_interp.h"
#include "avr_ops.h"
#include <stddef.h>
#include <string.h>

/* ============================================================================
 * On-Device AVR8 -> ARM Cortex-M4 Thumb-2 Dynamic Recompiler (JIT)
 *
 * Register allocation inside JIT blocks (all AAPCS callee-saved!):
 *   r4  = ArduboyCPU *cpu (also &cpu->mem[0], so [r4, #0..31] == AVR r0..r31!)
 *   r5  = sreg (uint8_t)
 *   r6  = sp   (uint16_t)
 *   r7  = cyc  (uint32_t)
 *   r8  = cpu->flash (const uint8_t *)
 *   r9  = slice_limit (uint32_t: min(next_event_cyc, max_cycles))
 *   r10 = jit->pc_off (const uint16_t *)
 *   r11 = (uint32_t)jit->code | 1u (Thumb base address for O(1) block chaining)
 *   r0..r3, r12, lr = scratch
 *
 * Stack frame (set up by jit_enter):
 *   [sp, #0] = uint32_t *out_cyc
 *   [sp, #4] = saved r4..r11, lr
 * ============================================================================ */

#define JIT_OFF_SREG ((uint32_t)offsetof(ArduboyCPU, sreg))
#define JIT_OFF_SP   ((uint32_t)offsetof(ArduboyCPU, sp))

static inline void emit16(AvrJitState *j, uint16_t hw) {
    if (j->pos < JIT_CODE_HALFWORDS) j->code[j->pos++] = hw;
}

static inline void emit32(AvrJitState *j, uint16_t hw1, uint16_t hw2) {
    if (j->pos + 1u < JIT_CODE_HALFWORDS) {
        j->code[j->pos++] = hw1;
        j->code[j->pos++] = hw2;
    }
}

/* Thumb-1 / Thumb-2 primitive emitters */
static inline void e_movs_i8(AvrJitState *j, uint8_t rd, uint8_t imm8) { emit16(j, (uint16_t)(0x2000u | (rd << 8) | imm8)); }
static inline void e_cmp_i8(AvrJitState *j, uint8_t rn, uint8_t imm8)  { emit16(j, (uint16_t)(0x2800u | (rn << 8) | imm8)); }
static inline void e_adds_i8(AvrJitState *j, uint8_t rd, uint8_t imm8) { emit16(j, (uint16_t)(0x3000u | (rd << 8) | imm8)); }
static inline void e_subs_i8(AvrJitState *j, uint8_t rd, uint8_t imm8) { emit16(j, (uint16_t)(0x3800u | (rd << 8) | imm8)); }
static inline void e_adds_r(AvrJitState *j, uint8_t rd, uint8_t rn, uint8_t rm) { emit16(j, (uint16_t)(0x1800u | (rm << 6) | (rn << 3) | rd)); }
static inline void e_subs_r(AvrJitState *j, uint8_t rd, uint8_t rn, uint8_t rm) { emit16(j, (uint16_t)(0x1A00u | (rm << 6) | (rn << 3) | rd)); }
static inline void e_adcs_r(AvrJitState *j, uint8_t rd, uint8_t rm)             { emit16(j, (uint16_t)(0x4140u | (rm << 3) | rd)); }
static inline void e_sbcs_r(AvrJitState *j, uint8_t rd, uint8_t rm)             { emit16(j, (uint16_t)(0x4180u | (rm << 3) | rd)); }
static inline void e_adds_i3(AvrJitState *j, uint8_t rd, uint8_t rn, uint8_t i3){ emit16(j, (uint16_t)(0x1C00u | (i3 << 6) | (rn << 3) | rd)); }
static inline void e_subs_i3(AvrJitState *j, uint8_t rd, uint8_t rn, uint8_t i3){ emit16(j, (uint16_t)(0x1E00u | (i3 << 6) | (rn << 3) | rd)); }
static inline void e_lsls_i5(AvrJitState *j, uint8_t rd, uint8_t rm, uint8_t i5){ emit16(j, (uint16_t)(0x0000u | (i5 << 6) | (rm << 3) | rd)); }
static inline void e_lsrs_i5(AvrJitState *j, uint8_t rd, uint8_t rm, uint8_t i5){ emit16(j, (uint16_t)(0x0800u | (i5 << 6) | (rm << 3) | rd)); }
static inline void e_ands_r(AvrJitState *j, uint8_t rd, uint8_t rm) { emit16(j, (uint16_t)(0x4000u | (rm << 3) | rd)); }
static inline void e_eors_r(AvrJitState *j, uint8_t rd, uint8_t rm) { emit16(j, (uint16_t)(0x4040u | (rm << 3) | rd)); }
static inline void e_orrs_r(AvrJitState *j, uint8_t rd, uint8_t rm) { emit16(j, (uint16_t)(0x4300u | (rm << 3) | rd)); }
static inline void e_bics_r(AvrJitState *j, uint8_t rd, uint8_t rm) { emit16(j, (uint16_t)(0x4380u | (rm << 3) | rd)); }
static inline void e_mvns_r(AvrJitState *j, uint8_t rd, uint8_t rm) { emit16(j, (uint16_t)(0x43C0u | (rm << 3) | rd)); }
static inline void e_muls_r(AvrJitState *j, uint8_t rd, uint8_t rn) { emit16(j, (uint16_t)(0x4340u | (rn << 3) | rd)); }
static inline void e_tst_r(AvrJitState *j, uint8_t rn, uint8_t rm)  { emit16(j, (uint16_t)(0x4200u | (rm << 3) | rn)); }
static inline void e_cmp_r(AvrJitState *j, uint8_t rn, uint8_t rm)  { emit16(j, (uint16_t)(0x4280u | (rm << 3) | rn)); }
static inline void e_cmp_hi(AvrJitState *j, uint8_t rn, uint8_t rm) { emit16(j, (uint16_t)(0x4500u | ((rn & 8u) << 4) | (rm << 3) | (rn & 7u))); }
static inline void e_mov_reg(AvrJitState *j, uint8_t rd, uint8_t rm){ emit16(j, (uint16_t)(0x4600u | ((rd & 8u) << 4) | (rm << 3) | (rd & 7u))); }
static inline void e_bx(AvrJitState *j, uint8_t rm)                 { emit16(j, (uint16_t)(0x4700u | (rm << 3))); }
static inline void e_blx(AvrJitState *j, uint8_t rm)                { emit16(j, (uint16_t)(0x4780u | (rm << 3))); }
static inline void e_uxtb(AvrJitState *j, uint8_t rd, uint8_t rm)   { emit16(j, (uint16_t)(0xB2C0u | (rm << 3) | rd)); }
static inline void e_sxtb(AvrJitState *j, uint8_t rd, uint8_t rm)   { emit16(j, (uint16_t)(0xB240u | (rm << 3) | rd)); }
static inline void e_uxth(AvrJitState *j, uint8_t rd, uint8_t rm)   { emit16(j, (uint16_t)(0xB280u | (rm << 3) | rd)); }
static inline void e_sxth(AvrJitState *j, uint8_t rd, uint8_t rm)   { emit16(j, (uint16_t)(0xB200u | (rm << 3) | rd)); }
static inline void e_asrs_i5(AvrJitState *j, uint8_t rd, uint8_t rm, uint8_t i5){ emit16(j, (uint16_t)(0x1000u | (i5 << 6) | (rm << 3) | rd)); }

static inline void e_ldrb_i5(AvrJitState *j, uint8_t rt, uint8_t rn, uint8_t i5) { emit16(j, (uint16_t)(0x7800u | (i5 << 6) | (rn << 3) | rt)); }
static inline void e_strb_i5(AvrJitState *j, uint8_t rt, uint8_t rn, uint8_t i5) { emit16(j, (uint16_t)(0x7000u | (i5 << 6) | (rn << 3) | rt)); }
static inline void e_ldrh_i5(AvrJitState *j, uint8_t rt, uint8_t rn, uint8_t off){ emit16(j, (uint16_t)(0x8800u | ((off >> 1) << 6) | (rn << 3) | rt)); }
static inline void e_strh_i5(AvrJitState *j, uint8_t rt, uint8_t rn, uint8_t off){ emit16(j, (uint16_t)(0x8000u | ((off >> 1) << 6) | (rn << 3) | rt)); }
static inline void e_ldrb_reg(AvrJitState *j, uint8_t rt, uint8_t rn, uint8_t rm){ emit16(j, (uint16_t)(0x5C00u | (rm << 6) | (rn << 3) | rt)); }
static inline void e_strb_reg(AvrJitState *j, uint8_t rt, uint8_t rn, uint8_t rm){ emit16(j, (uint16_t)(0x5400u | (rm << 6) | (rn << 3) | rt)); }
static inline void e_ldrh_reg(AvrJitState *j, uint8_t rt, uint8_t rn, uint8_t rm){ emit16(j, (uint16_t)(0x5A00u | (rm << 6) | (rn << 3) | rt)); }
static inline void e_strh_reg(AvrJitState *j, uint8_t rt, uint8_t rn, uint8_t rm){ emit16(j, (uint16_t)(0x5200u | (rm << 6) | (rn << 3) | rt)); }

/* 32-bit Thumb-2 helpers */
static inline void e_movw(AvrJitState *j, uint8_t rd, uint16_t imm16) {
    uint16_t hw1 = (uint16_t)(0xF240u | ((imm16 >> 12) & 0xFu) | (((imm16 >> 11) & 1u) << 10));
    uint16_t hw2 = (uint16_t)((((imm16 >> 8) & 7u) << 12) | ((uint16_t)rd << 8) | (imm16 & 0xFFu));
    emit32(j, hw1, hw2);
}

static inline void e_movt(AvrJitState *j, uint8_t rd, uint16_t imm16) {
    uint16_t hw1 = (uint16_t)(0xF2C0u | ((imm16 >> 12) & 0xFu) | (((imm16 >> 11) & 1u) << 10));
    uint16_t hw2 = (uint16_t)((((imm16 >> 8) & 7u) << 12) | ((uint16_t)rd << 8) | (imm16 & 0xFFu));
    emit32(j, hw1, hw2);
}

static inline void e_mov32(AvrJitState *j, uint8_t rd, uint32_t val) {
    e_movw(j, rd, (uint16_t)(val & 0xFFFFu));
    if (val >> 16) e_movt(j, rd, (uint16_t)(val >> 16));
}

static inline void e_ldrb_w_reg(AvrJitState *j, uint8_t rt, uint8_t rn, uint8_t rm) {
    emit32(j, (uint16_t)(0xF810u | rn), (uint16_t)((rt << 12) | rm));
}

static inline void e_strb_w_i12(AvrJitState *j, uint8_t rt, uint8_t rn, uint16_t imm12) {
    emit32(j, (uint16_t)(0xF880u | rn), (uint16_t)((rt << 12) | (imm12 & 0xFFFu)));
}

static inline void e_strh_w_i12(AvrJitState *j, uint8_t rt, uint8_t rn, uint16_t imm12) {
    emit32(j, (uint16_t)(0xF8A0u | rn), (uint16_t)((rt << 12) | (imm12 & 0xFFFu)));
}

static inline void e_ldrb_w_i12(AvrJitState *j, uint8_t rt, uint8_t rn, uint16_t imm12) {
    emit32(j, (uint16_t)(0xF890u | rn), (uint16_t)((rt << 12) | (imm12 & 0xFFFu)));
}

static inline void e_ldrh_w_i12(AvrJitState *j, uint8_t rt, uint8_t rn, uint16_t imm12) {
    emit32(j, (uint16_t)(0xF8B0u | rn), (uint16_t)((rt << 12) | (imm12 & 0xFFFu)));
}

static inline void e_ldrh_w_lsl1(AvrJitState *j, uint8_t rt, uint8_t rn, uint8_t rm) {
    emit32(j, (uint16_t)(0xF830u | rn), (uint16_t)((rt << 12) | 0x0010u | rm));
}

static inline void e_add_w_lsl1(AvrJitState *j, uint8_t rd, uint8_t rn, uint8_t rm) {
    emit32(j, (uint16_t)(0xEB00u | rn), (uint16_t)((rd << 8) | 0x0040u | rm));
}

/* Conditional branch T1 (cond: 0=EQ, 1=NE, 2=CS/HS, 3=CC/LO) */
static inline uint32_t e_bcond_placeholder(AvrJitState *j, uint8_t cond) {
    uint32_t pos = j->pos;
    emit16(j, (uint16_t)(0xD000u | (cond << 8)));
    return pos;
}

static inline void e_patch_bcond(AvrJitState *j, uint32_t pos, uint32_t target_pos) {
    int32_t diff = (int32_t)target_pos - (int32_t)(pos + 2u); /* in halfwords */
    j->code[pos] = (uint16_t)((j->code[pos] & 0xFF00u) | ((uint16_t)diff & 0xFFu));
}

static inline uint32_t e_b_placeholder(AvrJitState *j) {
    uint32_t pos = j->pos;
    emit16(j, 0xE000u);
    return pos;
}

static inline void e_patch_b(AvrJitState *j, uint32_t pos, uint32_t target_pos) {
    int32_t diff = (int32_t)target_pos - (int32_t)(pos + 2u);
    j->code[pos] = (uint16_t)(0xE000u | ((uint16_t)diff & 0x7FFu));
}

/* 32-bit Thumb-2 unconditional branch B.W (T4 encoding, +-16MB range) */
static inline void e_write_b_w_at(AvrJitState *j, uint32_t at_pos, uint32_t target_pos) {
    int32_t rel = (int32_t)target_pos - (int32_t)(at_pos + 2u); /* in halfwords */
    uint32_t s  = ((uint32_t)rel >> 23) & 1u;
    uint32_t i1 = ((uint32_t)rel >> 22) & 1u;
    uint32_t i2 = ((uint32_t)rel >> 21) & 1u;
    uint32_t j1 = (~(i1 ^ s)) & 1u;
    uint32_t j2 = (~(i2 ^ s)) & 1u;
    uint32_t imm10 = ((uint32_t)rel >> 11) & 0x3FFu;
    uint32_t imm11 = (uint32_t)rel & 0x7FFu;
    j->code[at_pos]      = (uint16_t)(0xF000u | (s << 10) | imm10);
    j->code[at_pos + 1u] = (uint16_t)(0x9000u | (j1 << 13) | (j2 << 11) | imm11);
}

static inline void e_b_w_to(AvrJitState *j, uint32_t target_pos) {
    if (j->pos + 1u < JIT_CODE_HALFWORDS) {
        e_write_b_w_at(j, j->pos, target_pos);
        j->pos += 2u;
    }
}

/* 32-bit Thumb-2 MRS Rd, APSR (reads N,Z,C,V in bits 31..28) */
static inline void e_mrs_apsr(AvrJitState *j, uint8_t rd) {
    emit32(j, 0xF3EFu, (uint16_t)(0x8000u | ((uint16_t)rd << 8)));
}

/* 32-bit Thumb-2 SUB.W Rd, Rn, #imm8 (no flags) */
static inline void e_sub_w_i8(AvrJitState *j, uint8_t rd, uint8_t rn, uint8_t imm8) {
    emit32(j, (uint16_t)(0xF1A0u | rn), (uint16_t)(((uint16_t)rd << 8) | imm8));
}

/* 32-bit Thumb-2 branch-with-link BL.W (T1 encoding, +-16MB range) */
static inline void e_bl_w_to(AvrJitState *j, uint32_t target_pos) {
    int32_t rel = (int32_t)target_pos - (int32_t)(j->pos + 2u); /* in halfwords */
    uint32_t s  = ((uint32_t)rel >> 23) & 1u;
    uint32_t i1 = ((uint32_t)rel >> 22) & 1u;
    uint32_t i2 = ((uint32_t)rel >> 21) & 1u;
    uint32_t j1 = (~(i1 ^ s)) & 1u;
    uint32_t j2 = (~(i2 ^ s)) & 1u;
    uint32_t imm10 = ((uint32_t)rel >> 11) & 0x3FFu;
    uint32_t imm11 = (uint32_t)rel & 0x7FFu;
    uint16_t hw1 = (uint16_t)(0xF000u | (s << 10) | imm10);
    uint16_t hw2 = (uint16_t)(0xD000u | (j1 << 13) | (j2 << 11) | imm11);
    emit32(j, hw1, hw2);
}

static inline void e_call_c(AvrJitState *j, uintptr_t fn_addr) {
    e_mov32(j, 12, (uint32_t)fn_addr | 1u);
    e_blx(j, 12);
}

/* Emit shared exit epilogue & ultra-compact shared runtime stubs at jit->code[0..]:
 * Moving mem_read, mem_write, set_zn_s, and chain_r0 into shared stubs shrinks compiled
 * code by ~3.5x so the entire game fits in 96 KB SRAM with ZERO cache flushes! */
static void emit_shared_epilogue(AvrJitState *j) {
    j->pos = 0;
    /* [0] Shared exit epilogue: r0 = next_pc */
    e_strb_w_i12(j, 5, 4, (uint16_t)JIT_OFF_SREG); /* strb.w r5, [r4, #off_sreg] */
    e_strh_w_i12(j, 6, 4, (uint16_t)JIT_OFF_SP);   /* strh.w r6, [r4, #off_sp] */
    emit16(j, 0x9900u);                             /* ldr r1, [sp, #0]  (out_cyc) */
    emit16(j, 0x600Fu);                             /* str r7, [r1, #0]  (*out_cyc = cyc) */
    emit16(j, 0xB001u);                             /* add sp, #4        (restore 8-byte aligned frame) */
    emit32(j, 0xE8BDu, 0x8FF0u);                    /* pop {r4-r11, pc} */
    j->epilogue_addr = (uint32_t)(uintptr_t)&j->code[0] | 1u;

    /* [stub_mem_read] Input: r1 = addr (16-bit). Output: r0 = byte. Preserves r4-r11.
     * Ultra-fast 16-bit Thumb-1 SRAM path: 0x100 <= r1 < 0xB00 iff ((r1 >> 8) - 1) < 10! */
    j->stub_mem_read = j->pos;
    e_lsrs_i5(j, 3, 1, 8);
    e_subs_i8(j, 3, 1);
    e_cmp_i8(j, 3, 10);
    uint32_t mr_slow = e_bcond_placeholder(j, 2);   /* bcs slow_or_reg (NOT taken 99%!) */
    e_ldrb_reg(j, 0, 4, 1);                         /* r0 = cpu->mem[r1] */
    e_bx(j, 14);                                    /* bx lr */
    e_patch_bcond(j, mr_slow, j->pos);
    e_cmp_i8(j, 1, 0x20u);
    uint32_t mr_io = e_bcond_placeholder(j, 2);     /* bcs io */
    e_ldrb_reg(j, 0, 4, 1);
    e_bx(j, 14);
    e_patch_bcond(j, mr_io, j->pos);
    /* Slow I/O path: push {r3, lr} keeps 8-byte AAPCS stack alignment! */
    emit16(j, 0xB508u);                             /* push {r3, lr} */
    e_strb_w_i12(j, 5, 4, (uint16_t)JIT_OFF_SREG);
    e_strh_w_i12(j, 6, 4, (uint16_t)JIT_OFF_SP);
    e_mov_reg(j, 0, 4);
    e_call_c(j, (uintptr_t)arduboy_mem_read);
    emit16(j, 0xBD08u);                             /* pop {r3, pc} */

    /* [stub_mem_write] Input: r1 = addr (16-bit), r2 = val (8-bit). Preserves r4-r11. */
    j->stub_mem_write = j->pos;
    e_lsrs_i5(j, 0, 1, 8);
    e_subs_i8(j, 0, 1);
    e_cmp_i8(j, 0, 10);
    uint32_t mw_slow = e_bcond_placeholder(j, 2);   /* bcs slow_or_reg */
    e_strb_reg(j, 2, 4, 1);                         /* cpu->mem[r1] = r2 */
    e_bx(j, 14);                                    /* bx lr */
    e_patch_bcond(j, mw_slow, j->pos);
    e_cmp_i8(j, 1, 0x20u);
    uint32_t mw_io = e_bcond_placeholder(j, 2);     /* bcs io */
    e_strb_reg(j, 2, 4, 1);
    e_bx(j, 14);
    e_patch_bcond(j, mw_io, j->pos);
    emit16(j, 0xB508u);                             /* push {r3, lr} */
    e_strb_w_i12(j, 5, 4, (uint16_t)JIT_OFF_SREG);
    e_strh_w_i12(j, 6, 4, (uint16_t)JIT_OFF_SP);
    e_mov_reg(j, 0, 4);
    e_call_c(j, (uintptr_t)arduboy_mem_write);
    e_ldrb_w_i12(j, 5, 4, (uint16_t)JIT_OFF_SREG);
    e_ldrh_w_i12(j, 6, 4, (uint16_t)JIT_OFF_SP);
    emit16(j, 0xBD08u);                             /* pop {r3, pc} */

    /* [stub_mem_read16] Input: r1 = addr (16-bit). Output: r0 = uint16_t little-endian.
     * Fast path: 0x100 <= r1 <= 0xAFE -> 1-instruction unaligned ldrh r0, [r4, r1]! */
    j->stub_mem_read16 = j->pos;
    e_movw(j, 3, 0x0100u);
    e_subs_r(j, 3, 1, 3);
    e_movw(j, 2, 0x09FFu);                          /* r1 - 0x100 < 0x9FF iff 0x100 <= r1 <= 0xAFE */
    e_cmp_r(j, 3, 2);
    uint32_t mr16_slow = e_bcond_placeholder(j, 2); /* bcs slow16 */
    e_ldrh_reg(j, 0, 4, 1);                         /* r0 = *(uint16_t *)&cpu->mem[r1] */
    e_bx(j, 14);
    e_patch_bcond(j, mr16_slow, j->pos);
    emit16(j, 0xB502u);                             /* push {r1, lr} (8-byte aligned; [sp,#2] free!) */
    e_bl_w_to(j, j->stub_mem_read);
    e_strb_w_i12(j, 0, 13, 2);                      /* [sp, #2] = lo byte */
    e_ldrh_w_i12(j, 1, 13, 0);                      /* reload r1 */
    e_adds_i8(j, 1, 1); e_uxth(j, 1, 1);
    e_bl_w_to(j, j->stub_mem_read);
    e_lsls_i5(j, 0, 0, 8);
    e_ldrb_w_i12(j, 1, 13, 2);
    e_orrs_r(j, 0, 1);
    emit16(j, 0xBD02u);                             /* pop {r1, pc} */

    /* [stub_mem_write16] Input: r1 = addr (16-bit), r2 = val16.
     * Fast path: 0x100 <= r1 <= 0xAFE -> 1-instruction unaligned strh r2, [r4, r1]! */
    j->stub_mem_write16 = j->pos;
    e_movw(j, 3, 0x0100u);
    e_subs_r(j, 0, 1, 3);
    e_movw(j, 3, 0x09FFu);
    e_cmp_r(j, 0, 3);
    uint32_t mw16_slow = e_bcond_placeholder(j, 2); /* bcs slow16 */
    e_strh_reg(j, 2, 4, 1);                         /* *(uint16_t *)&cpu->mem[r1] = r2 */
    e_bx(j, 14);
    e_patch_bcond(j, mw16_slow, j->pos);
    emit16(j, 0xB50Eu);                             /* push {r1, r2, r3, lr} (16B = 8-byte aligned!) */
    e_uxtb(j, 2, 2);
    e_bl_w_to(j, j->stub_mem_write);
    e_ldrh_w_i12(j, 1, 13, 0);
    e_adds_i8(j, 1, 1); e_uxth(j, 1, 1);
    e_ldrb_w_i12(j, 2, 13, 5);                      /* high byte of saved r2 ([sp, #4] = r2_lo, [sp, #5] = r2_hi) */
    e_bl_w_to(j, j->stub_mem_write);
    emit16(j, 0xBD0Eu);                             /* pop {r1, r2, r3, pc} */

    /* [stub_set_zn_s] Input: r0 = result byte. Updates r5 (sreg), preserves r0. */
    j->stub_set_zn_s = j->pos;
    e_uxtb(j, 0, 0);
    e_movs_i8(j, 1, (uint8_t)(SREG_Z | SREG_N | SREG_V | SREG_S));
    e_bics_r(j, 5, 1);
    e_cmp_i8(j, 0, 0);
    uint32_t zn_nz = e_bcond_placeholder(j, 1);     /* bne nz */
    e_movs_i8(j, 1, SREG_Z);
    e_orrs_r(j, 5, 1);
    e_bx(j, 14);                                    /* bx lr */
    e_patch_bcond(j, zn_nz, j->pos);
    e_movs_i8(j, 1, 0x80u);
    e_tst_r(j, 0, 1);
    uint32_t zn_pos = e_bcond_placeholder(j, 0);    /* beq pos */
    e_movs_i8(j, 1, (uint8_t)(SREG_N | SREG_S));
    e_orrs_r(j, 5, 1);
    e_patch_bcond(j, zn_pos, j->pos);
    e_bx(j, 14);                                    /* bx lr */

    /* [stub_chain_r0_chk] Input: r0 = target_pc. Checks slice, masks r0 &= 0x3FFF, chains or exits. */
    j->stub_chain_r0_chk = j->pos;
    e_lsls_i5(j, 0, 0, 18);
    e_lsrs_i5(j, 0, 0, 18);                         /* r0 &= 0x3FFF */
    e_cmp_hi(j, 7, 9);                              /* cmp cyc, slice_limit */
    uint32_t ch_ok = e_bcond_placeholder(j, 3);     /* blo ok */
    e_bx(j, 11);                                    /* exit to C */
    e_patch_bcond(j, ch_ok, j->pos);
    /* Fall through to stub_chain_r0_nochk */
    j->stub_chain_r0_nochk = j->pos;
    e_ldrh_w_lsl1(j, 3, 10, 0);                     /* r3 = pc_off[r0] */
    e_movw(j, 2, 0xFFFFu);
    e_cmp_r(j, 3, 2);
    uint32_t ch_hit = e_bcond_placeholder(j, 1);    /* bne hit */
    e_bx(j, 11);                                    /* exit to C */
    e_patch_bcond(j, ch_hit, j->pos);
    e_add_w_lsl1(j, 3, 11, 3);                      /* r3 = jit_base + (off << 1) */
    e_bx(j, 3);

    /* [stub_inc] Native Thumb-1 INC(r0) -> r0=(r0+1)&0xFF, updates S,V,N,Z in r5, preserves C */
    j->stub_inc = j->pos;
    e_adds_i8(j, 0, 1); e_uxtb(j, 0, 0);
    e_movs_i8(j, 1, 0x1Eu); e_bics_r(j, 5, 1);
    e_cmp_i8(j, 0, 0);
    uint32_t inc_nz = e_bcond_placeholder(j, 1);
    e_movs_i8(j, 1, SREG_Z); e_orrs_r(j, 5, 1); e_bx(j, 14);
    e_patch_bcond(j, inc_nz, j->pos);
    e_cmp_i8(j, 0, 0x80u);
    uint32_t inc_no = e_bcond_placeholder(j, 1);
    e_movs_i8(j, 1, (uint8_t)(SREG_N | SREG_V)); e_orrs_r(j, 5, 1); e_bx(j, 14);
    e_patch_bcond(j, inc_no, j->pos);
    e_movs_i8(j, 1, 0x80u); e_tst_r(j, 0, 1);
    uint32_t inc_pos = e_bcond_placeholder(j, 0);
    e_movs_i8(j, 1, (uint8_t)(SREG_N | SREG_S)); e_orrs_r(j, 5, 1);
    e_patch_bcond(j, inc_pos, j->pos);
    e_bx(j, 14);

    /* [stub_dec] Native Thumb-1 DEC(r0) -> r0=(r0-1)&0xFF, updates S,V,N,Z in r5, preserves C */
    j->stub_dec = j->pos;
    e_subs_i8(j, 0, 1); e_uxtb(j, 0, 0);
    e_movs_i8(j, 1, 0x1Eu); e_bics_r(j, 5, 1);
    e_cmp_i8(j, 0, 0);
    uint32_t dec_nz = e_bcond_placeholder(j, 1);
    e_movs_i8(j, 1, SREG_Z); e_orrs_r(j, 5, 1); e_bx(j, 14);
    e_patch_bcond(j, dec_nz, j->pos);
    e_cmp_i8(j, 0, 0x7Fu);
    uint32_t dec_no = e_bcond_placeholder(j, 1);
    e_movs_i8(j, 1, (uint8_t)(SREG_V | SREG_S)); e_orrs_r(j, 5, 1); e_bx(j, 14);
    e_patch_bcond(j, dec_no, j->pos);
    e_movs_i8(j, 1, 0x80u); e_tst_r(j, 0, 1);
    uint32_t dec_pos = e_bcond_placeholder(j, 0);
    e_movs_i8(j, 1, (uint8_t)(SREG_N | SREG_S)); e_orrs_r(j, 5, 1);
    e_patch_bcond(j, dec_pos, j->pos);
    e_bx(j, 14);

    /* [stub_lsr] Native Thumb-1 LSR(r0) -> r0=r0>>1, updates S,V,N,Z,C in r5 */
    j->stub_lsr = j->pos;
    e_movs_i8(j, 1, 0x1Fu); e_bics_r(j, 5, 1);
    e_lsrs_i5(j, 0, 0, 1);
    uint32_t lsr_nc = e_bcond_placeholder(j, 3); /* bcc no_c */
    e_movs_i8(j, 1, (uint8_t)(SREG_C | SREG_V | SREG_S)); e_orrs_r(j, 5, 1);
    e_patch_bcond(j, lsr_nc, j->pos);
    e_cmp_i8(j, 0, 0);
    uint32_t lsr_nz = e_bcond_placeholder(j, 1);
    e_movs_i8(j, 1, SREG_Z); e_orrs_r(j, 5, 1);
    e_patch_bcond(j, lsr_nz, j->pos);
    e_bx(j, 14);

    /* [stub_asr] Native Thumb-1 ASR(r0) -> r0=((int8_t)r0)>>1, exact S,V,N,Z,C in r5 */
    j->stub_asr = j->pos;
    e_movs_i8(j, 1, 0x1Fu); e_bics_r(j, 5, 1);
    e_sxtb(j, 0, 0);
    e_asrs_i5(j, 0, 0, 1);
    e_movs_i8(j, 3, 0);
    uint32_t asr_nc = e_bcond_placeholder(j, 3);
    e_movs_i8(j, 3, (uint8_t)(SREG_C | SREG_V | SREG_S));
    e_patch_bcond(j, asr_nc, j->pos);
    e_uxtb(j, 0, 0);
    e_cmp_i8(j, 0, 0);
    uint32_t asr_nz = e_bcond_placeholder(j, 1);
    e_movs_i8(j, 1, SREG_Z); e_orrs_r(j, 3, 1);
    e_patch_bcond(j, asr_nz, j->pos);
    e_movs_i8(j, 1, 0x80u); e_tst_r(j, 0, 1);
    uint32_t asr_pos = e_bcond_placeholder(j, 0);
    e_movs_i8(j, 1, SREG_N); e_orrs_r(j, 3, 1);
    e_movs_i8(j, 1, SREG_V); e_eors_r(j, 3, 1); /* V = N ^ C */
    e_patch_bcond(j, asr_pos, j->pos);
    e_orrs_r(j, 5, 3);
    e_bx(j, 14);

    /* [stub_ror] Native Thumb-1 ROR(r0) -> r0=(r0>>1)|(oldC<<7), exact S,V,N,Z,C in r5 */
    j->stub_ror = j->pos;
    e_movs_i8(j, 2, 1); e_ands_r(j, 2, 5); e_lsls_i5(j, 2, 2, 7); /* r2 = oldC << 7 */
    e_movs_i8(j, 1, 0x1Fu); e_bics_r(j, 5, 1);
    e_lsrs_i5(j, 0, 0, 1);
    e_movs_i8(j, 3, 0);
    uint32_t ror_nc = e_bcond_placeholder(j, 3);
    e_movs_i8(j, 3, (uint8_t)(SREG_C | SREG_V | SREG_S));
    e_patch_bcond(j, ror_nc, j->pos);
    e_orrs_r(j, 0, 2);
    e_cmp_i8(j, 0, 0);
    uint32_t ror_nz = e_bcond_placeholder(j, 1);
    e_movs_i8(j, 1, SREG_Z); e_orrs_r(j, 3, 1);
    e_patch_bcond(j, ror_nz, j->pos);
    e_movs_i8(j, 1, 0x80u); e_tst_r(j, 0, 1);
    uint32_t ror_pos = e_bcond_placeholder(j, 0);
    e_movs_i8(j, 1, SREG_N); e_orrs_r(j, 3, 1);
    e_movs_i8(j, 1, SREG_V); e_eors_r(j, 3, 1); /* V = N ^ C */
    e_patch_bcond(j, ror_pos, j->pos);
    e_orrs_r(j, 5, 3);
    e_bx(j, 14);

    /* [stub_add0] Native Thumb-2 ADD(r0,r1) -> r0=(a+b)&0xFF, exact S,V,N,Z,C in r5 (12 cyc!) */
    j->stub_add0 = j->pos;
    e_lsls_i5(j, 2, 0, 24);
    e_lsls_i5(j, 3, 1, 24);
    e_adds_r(j, 2, 2, 3);
    uint32_t add_tail = j->pos;
    e_mrs_apsr(j, 3);
    e_lsrs_i5(j, 0, 2, 24);
    e_lsrs_i5(j, 3, 3, 28);
    e_sub_w_i8(j, 2, 10, 32); /* r2 = &jit->lut_add[0] (r10 - 32) */
    e_ldrb_reg(j, 3, 2, 3);
    e_movs_i8(j, 1, 0x3Fu);
    e_bics_r(j, 5, 1);
    e_orrs_r(j, 5, 3);
    e_bx(j, 14);

    /* [stub_add1] Native Thumb-2 ADC(r0,r1) -> r0=(a+b+C)&0xFF, exact S,V,N,Z,C in r5 (14-16 cyc!) */
    j->stub_add1 = j->pos;
    e_lsrs_i5(j, 2, 5, 1);                          /* ARM C = AVR C */
    uint32_t adc_c1 = e_bcond_placeholder(j, 2);    /* bcs c1 */
    e_b_w_to(j, j->stub_add0);                      /* C==0 -> fast ADD! */
    e_patch_bcond(j, adc_c1, j->pos);
    e_lsls_i5(j, 2, 0, 24);
    e_mov32(j, 0, 0x00FFFFFFu);
    e_orrs_r(j, 2, 0);                              /* r2 = (a << 24) | 0x00FFFFFF */
    e_lsls_i5(j, 3, 1, 24);
    e_lsrs_i5(j, 0, 5, 1);                          /* restore ARM C = 1 */
    e_adcs_r(j, 2, 3);                              /* r2 = (a + b + 1) << 24 with exact N,Z,C,V! */
    e_b_w_to(j, add_tail);

    /* [stub_sub0] Native Thumb-2 SUB/CP/CPI/SUBI(r0,r1) -> r0=(a-b)&0xFF, exact S,V,N,Z,C in r5 (12 cyc!) */
    j->stub_sub0 = j->pos;
    e_lsls_i5(j, 2, 0, 24);
    e_lsls_i5(j, 3, 1, 24);
    e_subs_r(j, 2, 2, 3);
    e_mrs_apsr(j, 3);
    e_lsrs_i5(j, 0, 2, 24);
    e_lsrs_i5(j, 3, 3, 28);
    e_sub_w_i8(j, 2, 10, 16); /* r2 = &jit->lut_sub[0] (r10 - 16) */
    e_ldrb_reg(j, 3, 2, 3);
    e_movs_i8(j, 1, 0x3Fu);
    e_bics_r(j, 5, 1);
    e_orrs_r(j, 5, 3);
    e_bx(j, 14);

    /* [stub_sub1] Native Thumb-2 SBC/SBCI/CPC(r0,r1) -> r0=(a-b-C)&0xFF, exact S,V,N,Z(&=oldZ),C (16 cyc!) */
    j->stub_sub1 = j->pos;
    e_lsls_i5(j, 2, 0, 24);
    e_lsls_i5(j, 3, 1, 24);
    e_lsrs_i5(j, 0, 5, 1);                          /* ARM C = AVR C */
    uint32_t sbc_c1 = e_bcond_placeholder(j, 2);    /* bcs c1 */
    e_subs_r(j, 2, 2, 3);                           /* AVR C == 0 */
    uint32_t sbc_join = e_b_placeholder(j);
    e_patch_bcond(j, sbc_c1, j->pos);
    e_mov32(j, 0, 0x00FFFFFFu);
    e_orrs_r(j, 3, 0);                              /* r3 = (b << 24) | 0x00FFFFFF */
    e_movs_i8(j, 0, 0);
    e_cmp_i8(j, 0, 1);                              /* ARM C = 0 (borrow = 1) */
    e_sbcs_r(j, 2, 3);                              /* r2 = (a - b - 1) << 24 with exact N,Z,C,V! */
    e_patch_b(j, sbc_join, j->pos);
    e_mrs_apsr(j, 3);
    e_lsrs_i5(j, 0, 2, 24);
    e_lsrs_i5(j, 3, 3, 28);
    e_sub_w_i8(j, 2, 10, 16);
    e_ldrb_reg(j, 3, 2, 3);                         /* r3 = new SREG flags */
    e_movs_i8(j, 1, SREG_Z);
    e_tst_r(j, 5, 1);                               /* keep Z only if old Z was set! */
    uint32_t sbc_kz = e_bcond_placeholder(j, 1);    /* bne keep_z */
    e_bics_r(j, 3, 1);                              /* clear Z */
    e_patch_bcond(j, sbc_kz, j->pos);
    e_movs_i8(j, 1, 0x3Fu);
    e_bics_r(j, 5, 1);
    e_orrs_r(j, 5, 3);
    e_bx(j, 14);

    /* [stub_adiw] Native Thumb-2 ADIW(r0=val16, r1=k) -> r0=res16, updates S,V,N,Z,C (preserves H!) */
    j->stub_adiw = j->pos;
    e_lsls_i5(j, 2, 0, 16);
    e_lsls_i5(j, 3, 1, 16);
    e_adds_r(j, 2, 2, 3);
    e_mrs_apsr(j, 3);
    e_lsrs_i5(j, 0, 2, 16);
    e_lsrs_i5(j, 3, 3, 28);
    e_sub_w_i8(j, 2, 10, 32);
    e_ldrb_reg(j, 3, 2, 3);
    e_movs_i8(j, 1, 0x1Fu);
    e_bics_r(j, 5, 1);
    e_orrs_r(j, 5, 3);
    e_bx(j, 14);

    /* [stub_sbiw] Native Thumb-2 SBIW(r0=val16, r1=k) -> r0=res16, updates S,V,N,Z,C (preserves H!) */
    j->stub_sbiw = j->pos;
    e_lsls_i5(j, 2, 0, 16);
    e_lsls_i5(j, 3, 1, 16);
    e_subs_r(j, 2, 2, 3);
    e_mrs_apsr(j, 3);
    e_lsrs_i5(j, 0, 2, 16);
    e_lsrs_i5(j, 3, 3, 28);
    e_sub_w_i8(j, 2, 10, 16);
    e_ldrb_reg(j, 3, 2, 3);
    e_movs_i8(j, 1, 0x1Fu);
    e_bics_r(j, 5, 1);
    e_orrs_r(j, 5, 3);
    e_bx(j, 14);
}

/* Jump to shared epilogue with next_pc already in r0 */
static void e_exit_to_c(AvrJitState *j) {
    e_bx(j, 11); /* r11 == &jit->code[0] | 1u == epilogue_addr! */
}

/* Emit O(1) direct block chain to target_pc already in r0 (1 single B.W instruction!) */
static void e_chain_r0(AvrJitState *j, int check_slice) {
    e_b_w_to(j, check_slice ? j->stub_chain_r0_chk : j->stub_chain_r0_nochk);
}

static void e_chain_imm(AvrJitState *j, uint16_t target_pc, int check_slice, uint16_t block_start_pc, uint32_t block_entry_off) {
    uint32_t direct_off = 0xFFFFu;
    if (target_pc == block_start_pc) {
        direct_off = block_entry_off;
    } else if (j->pc_off[target_pc & 0x3FFFu] != 0xFFFFu) {
        direct_off = j->pc_off[target_pc & 0x3FFFu];
    }

    if (check_slice) {
        e_cmp_hi(j, 7, 9); /* cmp cyc, slice_limit */
        uint32_t b_ok = e_bcond_placeholder(j, 3); /* blo ok */
        e_movw(j, 0, target_pc);
        e_exit_to_c(j);
        e_patch_bcond(j, b_ok, j->pos);
    }

    if (direct_off != 0xFFFFu) {
        e_b_w_to(j, direct_off); /* 1 instruction direct B.W! */
        return;
    }

    /* Record BOTH forward and backward uncompiled branches for O(1) direct B.W backpatching! */
    if (j->num_patches < JIT_MAX_PATCHES) {
        j->patches[j->num_patches].patch_hw = (uint16_t)j->pos;
        j->patches[j->num_patches].tgt_pc   = target_pc & 0x3FFFu;
        j->num_patches++;
    }
    e_movw(j, 0, target_pc);
    e_chain_r0(j, 0); /* Slice already checked above if check_slice != 0 */
}

/* Helper: emit cyc += n (n > 0) */
static void e_add_cyc(AvrJitState *j, uint32_t n) {
    if (n == 0) return;
    if (n <= 255u) {
        e_adds_i8(j, 7, (uint8_t)n);
    } else {
        e_movw(j, 3, (uint16_t)n);
        e_adds_r(j, 7, 7, 3);
    }
}

/* Emit compact BL.W to shared MEM_READ stub: addr in r1 -> result in r0 */
static void e_mem_read_r1(AvrJitState *j) {
    e_bl_w_to(j, j->stub_mem_read);
}

/* Emit compact BL.W to shared MEM_WRITE stub: addr in r1, val in r2 */
static void e_mem_write_r1_r2(AvrJitState *j) {
    e_bl_w_to(j, j->stub_mem_write);
}

/* Emit PUSH8 (val in r0): sp stays in SRAM 0x100..0xAFF so no uxth needed! */
static void e_push8_r0(AvrJitState *j) {
    e_strb_reg(j, 0, 4, 6); /* cpu->mem[sp] = r0 */
    e_subs_i8(j, 6, 1);
}

/* Emit POP8 -> result in r0 */
static void e_pop8_r0(AvrJitState *j) {
    e_adds_i8(j, 6, 1);
    e_ldrb_reg(j, 0, 4, 6);
}

/* Emit PUSH16 of immediate word address */
static void e_push16_imm(AvrJitState *j, uint16_t v) {
    e_movs_i8(j, 0, (uint8_t)(v & 0xFFu));
    e_push8_r0(j);
    e_movs_i8(j, 0, (uint8_t)(v >> 8));
    e_push8_r0(j);
}

/* Emit POP16 -> result in r0 */
static void e_pop16_r0(AvrJitState *j) {
    e_pop8_r0(j);
    e_lsls_i5(j, 1, 0, 8); /* r1 = hi << 8 */
    e_pop8_r0(j);
    e_orrs_r(j, 0, 1);     /* r0 = (hi << 8) | lo */
}

/* Emit compact BL.W to shared _set_zn_s stub on r0 (updates r5 = sreg, preserves r0!) */
static void e_set_zn_s_r0(AvrJitState *j) {
    e_bl_w_to(j, j->stub_set_zn_s);
}

/* Emit compact 4-byte BL.W to shared ALU stub (avr_op_add / avr_op_sub): a in r0, b in r1 */
static void e_call_alu4(AvrJitState *j, uintptr_t fn, uint8_t flag, int store_rd) {
    uint32_t stub = (fn == (uintptr_t)avr_op_add)
        ? (flag ? j->stub_add1 : j->stub_add0)
        : (flag ? j->stub_sub1 : j->stub_sub0);
    e_bl_w_to(j, stub);
    if (store_rd >= 0) {
        e_strb_i5(j, 0, 4, (uint8_t)store_rd);
    }
}

/* Emit native Thumb-1 stub for ALL 2-arg ALU ops (inc/dec/lsr/asr/ror): a in r0 */
static void e_call_alu2(AvrJitState *j, uintptr_t fn, uint8_t rd) {
    uint32_t stub = (fn == (uintptr_t)avr_op_inc) ? j->stub_inc
                  : (fn == (uintptr_t)avr_op_dec) ? j->stub_dec
                  : (fn == (uintptr_t)avr_op_lsr) ? j->stub_lsr
                  : (fn == (uintptr_t)avr_op_asr) ? j->stub_asr
                  :                                 j->stub_ror;
    e_bl_w_to(j, stub);
    e_strb_i5(j, 0, 4, rd);
}

static inline uint16_t rd_word(const uint8_t *flash, uint32_t flash_size, uint16_t waddr) {
    uint32_t b = ((uint32_t)waddr & 0x3FFFu) << 1;
    if (b + 1u >= flash_size) return 0xFFFFu;
    return (uint16_t)((uint16_t)flash[b] | ((uint16_t)flash[b + 1u] << 8));
}

static inline int16_t jit_sext7(uint16_t v)  { return (v & 0x40u)  ? (int16_t)(v | 0xFF80u) : (int16_t)v; }
static inline int16_t jit_sext12(uint16_t v) { return (v & 0x800u) ? (int16_t)(v | 0xF000u) : (int16_t)v; }
static inline int jit_is32(uint16_t op)      { return ((op & 0xFC0Fu) == 0x9000u) || ((op & 0xFE0Cu) == 0x940Cu); }

/* Returns 1 if AVR arithmetic flags (H,S,V,N,Z,C) are definitely overwritten before any read. */
static int sreg_dead_after(const uint8_t *flash, uint32_t flash_size, uint16_t pc) {
    for (int k = 0; k < 8; k++) {
        uint16_t op = rd_word(flash, flash_size, pc);
        uint8_t hi4 = (uint8_t)(op >> 12);
        /* Full arithmetic flag overwriters (write H,S,V,N,Z,C without reading any flag) */
        if (hi4 == 0x3 || hi4 == 0x5 || (op & 0xFC00u) == 0x0C00u ||
            (op & 0xFC00u) == 0x1400u || (op & 0xFC00u) == 0x1800u) {
            return 1;
        }
        /* Flag-preserving instructions (safe to look past) */
        if (op == 0x0000u || hi4 == 0xE || (op & 0xFF00u) == 0x0100u ||
            (op & 0xFC00u) == 0x2C00u || hi4 == 0x8 || hi4 == 0xA ||
            (op & 0xFC00u) == 0x9000u ||
            (op & 0xFF00u) == 0x9800u || (op & 0xFF00u) == 0x9A00u ||
            op == 0x95C8u || op == 0x95D8u) {
            pc = (uint16_t)((pc + (jit_is32(op) ? 2u : 1u)) & 0x3FFFu);
            continue;
        }
        /* IN/OUT except SREG (0x3F) */
        if (hi4 == 0xB) {
            uint8_t a = (uint8_t)(((op & 0x0600u) >> 5) | (op & 0xFu));
            if (a != 0x3Fu) { pc = (uint16_t)((pc + 1u) & 0x3FFFu); continue; }
        }
        return 0;
    }
    return 0;
}

/* Returns 1 if AVR Z,N,V,S flags (NOT C) are definitely overwritten before any read.
 * Safe for instructions that preserve C (AND/OR/EOR/ANDI/ORI/CLR/INC/DEC)! */
static int znvs_dead_after(const uint8_t *flash, uint32_t flash_size, uint16_t pc) {
    for (int k = 0; k < 8; k++) {
        uint16_t op = rd_word(flash, flash_size, pc);
        uint8_t hi4 = (uint8_t)(op >> 12);
        /* Full overwriters OR Z,N,V,S overwriters (AND/OR/EOR/ANDI/ORI/INC/DEC/LSR/ASR/COM) */
        if (hi4 == 0x3 || hi4 == 0x5 || hi4 == 0x6 || hi4 == 0x7 ||
            (op & 0xFC00u) == 0x0C00u || (op & 0xFC00u) == 0x1400u || (op & 0xFC00u) == 0x1800u ||
            (op & 0xFC00u) == 0x2000u || (op & 0xFC00u) == 0x2400u || (op & 0xFC00u) == 0x2800u ||
            (op & 0xFE0Fu) == 0x9400u || (op & 0xFE0Fu) == 0x9403u ||
            (op & 0xFE0Fu) == 0x9405u || (op & 0xFE0Fu) == 0x9406u || (op & 0xFE0Fu) == 0x940Au) {
            return 1;
        }
        if (op == 0x0000u || hi4 == 0xE || (op & 0xFF00u) == 0x0100u ||
            (op & 0xFC00u) == 0x2C00u || hi4 == 0x8 || hi4 == 0xA ||
            (op & 0xFC00u) == 0x9000u ||
            (op & 0xFF00u) == 0x9800u || (op & 0xFF00u) == 0x9A00u ||
            op == 0x95C8u || op == 0x95D8u) {
            pc = (uint16_t)((pc + (jit_is32(op) ? 2u : 1u)) & 0x3FFFu);
            continue;
        }
        if (hi4 == 0xB) {
            uint8_t a = (uint8_t)(((op & 0x0600u) >> 5) | (op & 0xFu));
            if (a != 0x3Fu) { pc = (uint16_t)((pc + 1u) & 0x3FFFu); continue; }
        }
        return 0;
    }
    return 0;
}

/* Emit a fused branch on ARM condition `arm_cond` (0=EQ,1=NE,2=CS,3=CC) after inline compare/ALU */
static void e_emit_fused_br(AvrJitState *j, uint8_t arm_cond, uint32_t cyc_before,
                            uint16_t tgt, uint16_t after_br, uint16_t br_pc,
                            uint16_t start_pc, uint32_t entry_off) {
    /* Note: do NOT clobber ARM flags before conditional branch! */
    uint32_t b_not_taken = e_bcond_placeholder(j, (uint8_t)(arm_cond ^ 1u));
    e_add_cyc(j, cyc_before + 2u);
    e_chain_imm(j, tgt, tgt <= br_pc, start_pc, entry_off);
    e_patch_bcond(j, b_not_taken, j->pos);
    e_add_cyc(j, cyc_before + 1u);
    e_chain_imm(j, after_br, 0, start_pc, entry_off);
}

/* Helper: check if op at next_pc is BRBS/BRBC on Z (s=1), C (s=0), or S (s=4: BRLT/BRGE),
 * AND verify that SREG is definitely dead on BOTH the branch-taken and fallthrough paths!
 * Sets *out_is_signed = 1 when s == 4 (caller must sign-extend operands before CMP). */
static int match_br_cond(const uint8_t *flash, uint32_t flash_size, uint16_t op2,
                         int allow_c, int allow_s,
                         uint8_t *out_arm_cond, int *out_is_signed, uint16_t *out_tgt, uint16_t next_pc) {
    if ((op2 & 0xFC00u) != 0xF000u && (op2 & 0xFC00u) != 0xF400u) return 0;
    uint8_t s = (uint8_t)(op2 & 7u);
    int is_brbs = ((op2 & 0xFC00u) == 0xF000u);
    int is_signed = 0;
    if (s == 1u) {
        *out_arm_cond = is_brbs ? 0u : 1u; /* BREQ=0(EQ), BRNE=1(NE) */
    } else if (s == 0u && allow_c) {
        /* ARM CMP/SUBS sets C=1 when a>=b (NO borrow), AVR sets C=1 when a<b (borrow)! */
        *out_arm_cond = is_brbs ? 3u : 2u; /* BRLO=3(CC/LO), BRSH=2(CS/HS) */
    } else if (s == 4u && allow_s) {
        *out_arm_cond = is_brbs ? 0xBu : 0xAu; /* BRLT=0xB(LT), BRGE=0xA(GE) */
        is_signed = 1;
    } else {
        return 0;
    }
    uint16_t after_br = (uint16_t)((next_pc + 1u) & 0x3FFFu);
    uint16_t tgt = (uint16_t)((after_br + jit_sext7((op2 >> 3) & 0x7Fu)) & 0x3FFFu);
    /* CRITICAL: Only skip updating r5 (SREG) if BOTH paths overwrite SREG before reading it! */
    if (!sreg_dead_after(flash, flash_size, after_br) || !sreg_dead_after(flash, flash_size, tgt)) {
        return 0;
    }
    if (out_is_signed) *out_is_signed = is_signed;
    *out_tgt = tgt;
    return 1;
}

static int match_br_zc(const uint8_t *flash, uint32_t flash_size, uint16_t op2, int allow_c,
                       uint8_t *out_arm_cond, uint16_t *out_tgt, uint16_t next_pc) {
    return match_br_cond(flash, flash_size, op2, allow_c, 0, out_arm_cond, NULL, out_tgt, next_pc);
}

/* Fail-safe 2-register (r0 + r12) write-through cache helpers.
 * - r0 and r12 only ever cache unsigned 8-bit values (0..255) already written to cpu->mem[reg].
 * - r12 is NEVER touched by native ALU stubs, and is strictly invalidated on any C/IO/indirect op
 *   or any write to the cached register (including 16-bit pair writes and MUL). */
static inline void e_ld_r0(AvrJitState *j, uint8_t d, int cached_r0, int cached_r12) {
    if (cached_r0 == (int)d) return;
    if (cached_r12 == (int)d) { e_mov_reg(j, 0, 12); return; }
    e_ldrb_i5(j, 0, 4, d);
}

static inline void e_ld_r0_r1(AvrJitState *j, uint8_t d, uint8_t rr, int cached_r0, int cached_r12) {
    if (d == rr) {
        e_ld_r0(j, d, cached_r0, cached_r12);
        e_mov_reg(j, 1, 0);
        return;
    }
    if (cached_r0 == (int)rr) {
        e_mov_reg(j, 1, 0);
        e_ld_r0(j, d, -1, cached_r12);
        return;
    }
    e_ld_r0(j, d, cached_r0, cached_r12);
    if (cached_r12 == (int)rr) e_mov_reg(j, 1, 12);
    else                       e_ldrb_i5(j, 1, 4, rr);
}

/* Compile one AVR basic block starting at `start_pc`. Returns halfword offset in jit->code[]. */
uint32_t avr_jit_compile_block(AvrJitState *j, const uint8_t *flash, uint32_t flash_size, uint16_t start_pc) {
    if (j->pos + 1024u >= JIT_CODE_HALFWORDS) {
        avr_jit_flush(j);
    }

    uint32_t entry_off = j->pos;
    uint16_t pc = start_pc & 0x3FFFu;
    uint32_t pending_cyc = 0;
    int cached_r0 = -1;
    int cached_r12 = -1;

    uint16_t spc = start_pc & 0x3FFFu;
    for (int step = 0; step < 64; step++) {
        if (j->pos + 160u >= JIT_CODE_HALFWORDS) {
            e_add_cyc(j, pending_cyc);
            e_chain_imm(j, pc, 0, spc, entry_off);
            break;
        }

        uint16_t op = rd_word(flash, flash_size, pc);
        uint16_t next_pc = (uint16_t)((pc + 1u) & 0x3FFFu);
        uint16_t op2 = rd_word(flash, flash_size, next_pc);
        uint8_t hi4 = (uint8_t)(op >> 12);
        uint8_t fcond = 0;
        uint16_t ftgt = 0;
        int next_r0 = -1;     /* Fail-safe: invalidate r0 unless explicitly preserved */
        int next_r12 = -1;    /* Fail-safe: invalidate r12 unless explicitly preserved */

        /* Fast-path fused CPI/CP/TST/DEC/INC/SUBI + immediate BRBS/BRBC? Handled via normal flags
         * or direct branch — still 5x faster than interpreter because zero decode loop! */
        switch (hi4) {
            case 0x0:
                if (op == 0x0000u) {
                    pending_cyc += 1u;
                } else if ((op & 0xFF00u) == 0x0100u) { /* MOVW */
                    uint8_t d = (uint8_t)(((op >> 4) & 0xFu) << 1);
                    uint8_t rr = (uint8_t)((op & 0xFu) << 1);
                    e_ldrh_i5(j, 0, 4, rr);
                    e_strh_i5(j, 0, 4, d);
                    pending_cyc += 1u;
                } else if ((op & 0xFC00u) == 0x0400u) { /* CPC */
                    uint8_t d = (uint8_t)((op >> 4) & 0x1Fu);
                    uint8_t rr = (uint8_t)(((op & 0x200u) >> 5) | (op & 0xFu));
                    e_ld_r0_r1(j, d, rr, cached_r0, cached_r12);
                    e_call_alu4(j, (uintptr_t)avr_op_sub, 1u, -1);
                    next_r12 = cached_r12;
                    pending_cyc += 1u;
                } else if ((op & 0xFC00u) == 0x0800u) { /* SBC */
                    uint8_t d = (uint8_t)((op >> 4) & 0x1Fu);
                    uint8_t rr = (uint8_t)(((op & 0x200u) >> 5) | (op & 0xFu));
                    e_ld_r0_r1(j, d, rr, cached_r0, cached_r12);
                    e_call_alu4(j, (uintptr_t)avr_op_sub, 1u, d);
                    next_r0 = d;
                    next_r12 = (cached_r12 == (int)d) ? -1 : cached_r12;
                    pending_cyc += 1u;
                } else if ((op & 0xFC00u) == 0x0C00u) { /* ADD / LSL */
                    uint8_t d = (uint8_t)((op >> 4) & 0x1Fu);
                    uint8_t rr = (uint8_t)(((op & 0x200u) >> 5) | (op & 0xFu));
                    /* Shift-by-N fusion: consecutive LSL Rd (ADD Rd, Rd) when SREG dead after chain */
                    if (d == rr && op2 == op) {
                        uint32_t sh = 2u;
                        uint16_t end_pc = (uint16_t)((next_pc + 1u) & 0x3FFFu);
                        while (sh < 7u && rd_word(flash, flash_size, end_pc) == op) {
                            sh++;
                            end_pc = (uint16_t)((end_pc + 1u) & 0x3FFFu);
                        }
                        if (sreg_dead_after(flash, flash_size, end_pc)) {
                            e_ld_r0(j, d, cached_r0, cached_r12);
                            e_lsls_i5(j, 0, 0, (uint8_t)sh);
                            e_uxtb(j, 0, 0);
                            e_strb_i5(j, 0, 4, d);
                            next_r0 = d;
                            next_r12 = (cached_r12 == (int)d) ? -1 : cached_r12;
                            next_pc = end_pc;
                            pending_cyc += sh;
                            break;
                        }
                    }
                    /* 16-bit pair fusion: ADD Rd,Rr + ADC Rd+1,Rr+1 when SREG dead after pair */
                    if ((d & 1u) == 0 && (rr & 1u) == 0 && (op2 & 0xFC00u) == 0x1C00u) {
                        uint8_t d2 = (uint8_t)((op2 >> 4) & 0x1Fu);
                        uint8_t rr2 = (uint8_t)(((op2 & 0x200u) >> 5) | (op2 & 0xFu));
                        uint16_t pc2 = (uint16_t)((next_pc + 1u) & 0x3FFFu);
                        if (d2 == d + 1u && rr2 == rr + 1u && sreg_dead_after(flash, flash_size, pc2)) {
                            e_ldrh_i5(j, 0, 4, d); e_ldrh_i5(j, 1, 4, rr);
                            e_adds_r(j, 0, 0, 1); e_strh_i5(j, 0, 4, d);
                            next_r12 = (cached_r12 == (int)d || cached_r12 == (int)d + 1) ? -1 : cached_r12;
                            next_pc = pc2;
                            pending_cyc += 2u;
                            break;
                        }
                    }
                    e_ld_r0_r1(j, d, rr, cached_r0, cached_r12);
                    if (sreg_dead_after(flash, flash_size, next_pc)) {
                        e_adds_r(j, 0, 0, 1);
                        e_strb_i5(j, 0, 4, d);
                    } else {
                        e_call_alu4(j, (uintptr_t)avr_op_add, 0u, d);
                        next_r0 = d;
                    }
                    next_r12 = (cached_r12 == (int)d) ? -1 : cached_r12;
                    pending_cyc += 1u;
                } else if ((op & 0xFF00u) == 0x0200u) { /* MULS Rd(16..31), Rr(16..31) */
                    uint8_t d  = (uint8_t)(16u + ((op >> 4) & 0xFu));
                    uint8_t rr = (uint8_t)(16u + (op & 0xFu));
                    e_ld_r0_r1(j, d, rr, cached_r0, cached_r12);
                    e_sxtb(j, 0, 0);
                    e_sxtb(j, 1, 1);
                    e_muls_r(j, 0, 1); e_uxth(j, 0, 0);
                    e_strh_i5(j, 0, 4, 0u);
                    if (!sreg_dead_after(flash, flash_size, next_pc)) {
                        e_movs_i8(j, 1, (uint8_t)(SREG_C | SREG_Z)); e_bics_r(j, 5, 1);
                        e_lsrs_i5(j, 2, 0, 15); e_orrs_r(j, 5, 2);
                        e_cmp_i8(j, 0, 0);
                        uint32_t b_nz = e_bcond_placeholder(j, 1);
                        e_movs_i8(j, 1, SREG_Z); e_orrs_r(j, 5, 1);
                        e_patch_bcond(j, b_nz, j->pos);
                    }
                    next_r12 = (cached_r12 == 0 || cached_r12 == 1) ? -1 : cached_r12;
                    pending_cyc += 2u;
                } else if ((op & 0xFF88u) == 0x0300u) { /* MULSU Rd(16..23), Rr(16..23) */
                    uint8_t d  = (uint8_t)(16u + ((op >> 4) & 7u));
                    uint8_t rr = (uint8_t)(16u + (op & 7u));
                    e_ld_r0_r1(j, d, rr, cached_r0, cached_r12);
                    e_sxtb(j, 0, 0);
                    e_muls_r(j, 0, 1); e_uxth(j, 0, 0);
                    e_strh_i5(j, 0, 4, 0u);
                    if (!sreg_dead_after(flash, flash_size, next_pc)) {
                        e_movs_i8(j, 1, (uint8_t)(SREG_C | SREG_Z)); e_bics_r(j, 5, 1);
                        e_lsrs_i5(j, 2, 0, 15); e_orrs_r(j, 5, 2);
                        e_cmp_i8(j, 0, 0);
                        uint32_t b_nz = e_bcond_placeholder(j, 1);
                        e_movs_i8(j, 1, SREG_Z); e_orrs_r(j, 5, 1);
                        e_patch_bcond(j, b_nz, j->pos);
                    }
                    next_r12 = (cached_r12 == 0 || cached_r12 == 1) ? -1 : cached_r12;
                    pending_cyc += 2u;
                } else {
                    /* Rare FMUL*: exit to C for 1-insn fallback (0xC000 tag) */
                    e_add_cyc(j, pending_cyc);
                    e_movw(j, 0, (uint16_t)(pc | 0xC000u));
                    e_exit_to_c(j);
                    goto block_done;
                }
                break;

            case 0x1: {
                uint8_t d = (uint8_t)((op >> 4) & 0x1Fu);
                uint8_t rr = (uint8_t)(((op & 0x200u) >> 5) | (op & 0xFu));
                uint16_t grp = op & 0xFC00u;
                if (grp == 0x1000u) { /* CPSE */
                    uint16_t nop2 = rd_word(flash, flash_size, next_pc);
                    uint16_t sz = jit_is32(nop2) ? 2u : 1u;
                    uint16_t skip_pc = (uint16_t)((next_pc + sz) & 0x3FFFu);
                    e_add_cyc(j, pending_cyc + 1u);
                    e_ld_r0_r1(j, d, rr, cached_r0, cached_r12);
                    e_cmp_r(j, 0, 1);
                    uint32_t b_ne = e_bcond_placeholder(j, 1);
                    e_add_cyc(j, sz);
                    e_chain_imm(j, skip_pc, 0, spc, entry_off);
                    e_patch_bcond(j, b_ne, j->pos);
                    e_chain_imm(j, next_pc, 0, spc, entry_off);
                    goto block_done;
                } else if (grp == 0x1400u) { /* CP */
                    int fsigned = 0;
                    /* 16-bit pair fusion: CP Rd,Rr + CPC Rd+1,Rr+1 + BREQ/BRNE/BRLO/BRSH/BRLT/BRGE */
                    if ((d & 1u) == 0 && (rr & 1u) == 0 && (op2 & 0xFC00u) == 0x0400u) {
                        uint8_t d2 = (uint8_t)((op2 >> 4) & 0x1Fu);
                        uint8_t rr2 = (uint8_t)(((op2 & 0x200u) >> 5) | (op2 & 0xFu));
                        uint16_t pc2 = (uint16_t)((next_pc + 1u) & 0x3FFFu);
                        uint16_t op3 = rd_word(flash, flash_size, pc2);
                        if (d2 == d + 1u && rr2 == rr + 1u &&
                            match_br_cond(flash, flash_size, op3, 1, 1, &fcond, &fsigned, &ftgt, pc2)) {
                            e_ldrh_i5(j, 0, 4, d); e_ldrh_i5(j, 1, 4, rr);
                            if (fsigned) { e_sxth(j, 0, 0); e_sxth(j, 1, 1); }
                            e_cmp_r(j, 0, 1);
                            e_emit_fused_br(j, fcond, pending_cyc + 2u, ftgt, (uint16_t)((pc2 + 1u) & 0x3FFFu), pc2, spc, entry_off);
                            goto block_done;
                        }
                    }
                    if (match_br_cond(flash, flash_size, op2, 1, 1, &fcond, &fsigned, &ftgt, next_pc)) {
                        e_ld_r0_r1(j, d, rr, cached_r0, cached_r12);
                        if (fsigned) { e_sxtb(j, 0, 0); e_sxtb(j, 1, 1); }
                        e_cmp_r(j, 0, 1);
                        e_emit_fused_br(j, fcond, pending_cyc + 1u, ftgt, (uint16_t)((next_pc + 1u) & 0x3FFFu), next_pc, spc, entry_off);
                        goto block_done;
                    }
                    e_ld_r0_r1(j, d, rr, cached_r0, cached_r12);
                    e_call_alu4(j, (uintptr_t)avr_op_sub, 0u, -1);
                    next_r12 = cached_r12;
                } else if (grp == 0x1800u) { /* SUB */
                    /* 16-bit pair fusion: SUB Rd,Rr + SBC Rd+1,Rr+1 (+ optional BR*) */
                    if ((d & 1u) == 0 && (rr & 1u) == 0 && (op2 & 0xFC00u) == 0x0800u) {
                        uint8_t d2 = (uint8_t)((op2 >> 4) & 0x1Fu);
                        uint8_t rr2 = (uint8_t)(((op2 & 0x200u) >> 5) | (op2 & 0xFu));
                        uint16_t pc2 = (uint16_t)((next_pc + 1u) & 0x3FFFu);
                        if (d2 == d + 1u && rr2 == rr + 1u) {
                            uint16_t op3 = rd_word(flash, flash_size, pc2);
                            int fsigned = 0;
                            if (match_br_cond(flash, flash_size, op3, 1, 1, &fcond, &fsigned, &ftgt, pc2)) {
                                e_ldrh_i5(j, 0, 4, d); e_ldrh_i5(j, 1, 4, rr);
                                e_subs_r(j, 2, 0, 1); e_strh_i5(j, 2, 4, d);
                                if (fsigned) { e_sxth(j, 0, 0); e_sxth(j, 1, 1); }
                                e_cmp_r(j, 0, 1);
                                e_emit_fused_br(j, fcond, pending_cyc + 2u, ftgt, (uint16_t)((pc2 + 1u) & 0x3FFFu), pc2, spc, entry_off);
                                goto block_done;
                            }
                            if (sreg_dead_after(flash, flash_size, pc2)) {
                                e_ldrh_i5(j, 0, 4, d); e_ldrh_i5(j, 1, 4, rr);
                                e_subs_r(j, 0, 0, 1); e_strh_i5(j, 0, 4, d);
                                next_pc = pc2;
                                pending_cyc += 2u;
                                break;
                            }
                        }
                    }
                    if (match_br_zc(flash, flash_size, op2, 1, &fcond, &ftgt, next_pc)) {
                        e_ld_r0_r1(j, d, rr, cached_r0, cached_r12);
                        e_subs_r(j, 0, 0, 1);
                        e_strb_i5(j, 0, 4, d);
                        e_emit_fused_br(j, fcond, pending_cyc + 1u, ftgt, (uint16_t)((next_pc + 1u) & 0x3FFFu), next_pc, spc, entry_off);
                        goto block_done;
                    }
                    e_ld_r0_r1(j, d, rr, cached_r0, cached_r12);
                    if (sreg_dead_after(flash, flash_size, next_pc)) {
                        e_subs_r(j, 0, 0, 1);
                        e_strb_i5(j, 0, 4, d);
                    } else {
                        e_call_alu4(j, (uintptr_t)avr_op_sub, 0u, d);
                        next_r0 = d;
                    }
                    next_r12 = (cached_r12 == (int)d) ? -1 : cached_r12;
                } else { /* ADC */
                    e_ld_r0_r1(j, d, rr, cached_r0, cached_r12);
                    e_call_alu4(j, (uintptr_t)avr_op_add, 1u, d);
                    next_r0 = d;
                    next_r12 = (cached_r12 == (int)d) ? -1 : cached_r12;
                }
                pending_cyc += 1u;
                break;
            }

            case 0x2: {
                uint8_t d = (uint8_t)((op >> 4) & 0x1Fu);
                uint8_t rr = (uint8_t)(((op & 0x200u) >> 5) | (op & 0xFu));
                uint16_t grp = op & 0xFC00u;
                if (grp == 0x2C00u) { /* MOV */
                    if (cached_r0 >= 0 && cached_r0 != (int)d && cached_r0 != (int)rr && cached_r12 < 0) {
                        e_mov_reg(j, 12, 0);
                        cached_r12 = cached_r0;
                    }
                    e_ld_r0(j, rr, cached_r0, cached_r12);
                    e_strb_i5(j, 0, 4, d);
                    next_r0 = d;
                    next_r12 = (cached_r12 == (int)d) ? -1 : cached_r12;
                } else if (grp == 0x2000u && d == rr && match_br_zc(flash, flash_size, op2, 0, &fcond, &ftgt, next_pc)) { /* TST Rd + BREQ/BRNE */
                    e_ld_r0(j, d, cached_r0, cached_r12);
                    e_cmp_i8(j, 0, 0);
                    e_emit_fused_br(j, fcond, pending_cyc + 1u, ftgt, (uint16_t)((next_pc + 1u) & 0x3FFFu), next_pc, spc, entry_off);
                    goto block_done;
                } else if (grp == 0x2400u && d == rr) { /* CLR (EOR d,d) */
                    if (cached_r0 >= 0 && cached_r0 != (int)d && cached_r12 < 0) {
                        e_mov_reg(j, 12, 0);
                        cached_r12 = cached_r0;
                    }
                    e_movs_i8(j, 0, 0);
                    e_strb_i5(j, 0, 4, d);
                    next_r0 = d;
                    next_r12 = (cached_r12 == (int)d) ? -1 : cached_r12;
                    if (!znvs_dead_after(flash, flash_size, next_pc)) {
                        e_movs_i8(j, 1, (uint8_t)(SREG_N | SREG_V | SREG_S));
                        e_bics_r(j, 5, 1);
                        e_movs_i8(j, 1, SREG_Z);
                        e_orrs_r(j, 5, 1);
                    }
                } else {
                    e_ld_r0_r1(j, d, rr, cached_r0, cached_r12);
                    if (grp == 0x2000u)      e_ands_r(j, 0, 1);
                    else if (grp == 0x2400u) e_eors_r(j, 0, 1);
                    else                     e_orrs_r(j, 0, 1);
                    e_strb_i5(j, 0, 4, d);
                    if (match_br_zc(flash, flash_size, op2, 0, &fcond, &ftgt, next_pc)) {
                        e_emit_fused_br(j, fcond, pending_cyc + 1u, ftgt, (uint16_t)((next_pc + 1u) & 0x3FFFu), next_pc, spc, entry_off);
                        goto block_done;
                    }
                    if (!znvs_dead_after(flash, flash_size, next_pc)) e_set_zn_s_r0(j);
                    next_r0 = d;
                    next_r12 = (cached_r12 == (int)d) ? -1 : cached_r12;
                }
                pending_cyc += 1u;
                break;
            }

            case 0x3: { /* CPI */
                uint8_t d = (uint8_t)(16u + ((op >> 4) & 0xFu));
                uint8_t k = (uint8_t)(((op & 0x0F00u) >> 4) | (op & 0xFu));
                int fsigned = 0;
                /* 16-bit pair fusion: CPI Rd,K + CPC Rd+1,Rr2 + BREQ/BRNE/BRLO/BRSH/BRLT/BRGE */
                if ((d & 1u) == 0 && (op2 & 0xFC00u) == 0x0400u) {
                    uint8_t d2 = (uint8_t)((op2 >> 4) & 0x1Fu);
                    uint8_t rr2 = (uint8_t)(((op2 & 0x200u) >> 5) | (op2 & 0xFu));
                    uint16_t pc2 = (uint16_t)((next_pc + 1u) & 0x3FFFu);
                    uint16_t op3 = rd_word(flash, flash_size, pc2);
                    if (d2 == d + 1u &&
                        match_br_cond(flash, flash_size, op3, 1, 1, &fcond, &fsigned, &ftgt, pc2)) {
                        e_ldrh_i5(j, 0, 4, d);
                        e_ldrb_i5(j, 1, 4, rr2);
                        e_lsls_i5(j, 1, 1, 8);
                        if (k > 0) e_adds_i8(j, 1, k);
                        if (fsigned) { e_sxth(j, 0, 0); e_sxth(j, 1, 1); }
                        e_cmp_r(j, 0, 1);
                        e_emit_fused_br(j, fcond, pending_cyc + 2u, ftgt, (uint16_t)((pc2 + 1u) & 0x3FFFu), pc2, spc, entry_off);
                        goto block_done;
                    }
                }
                if (match_br_cond(flash, flash_size, op2, 1, 1, &fcond, &fsigned, &ftgt, next_pc)) {
                    e_ld_r0(j, d, cached_r0, cached_r12);
                    if (fsigned) {
                        e_sxtb(j, 0, 0);
                        if (k < 128u) {
                            e_cmp_i8(j, 0, k);
                        } else {
                            e_movs_i8(j, 1, k); e_sxtb(j, 1, 1); e_cmp_r(j, 0, 1);
                        }
                    } else {
                        e_cmp_i8(j, 0, k);
                    }
                    e_emit_fused_br(j, fcond, pending_cyc + 1u, ftgt, (uint16_t)((next_pc + 1u) & 0x3FFFu), next_pc, spc, entry_off);
                    goto block_done;
                }
                e_ld_r0(j, d, cached_r0, cached_r12); e_movs_i8(j, 1, k);
                e_call_alu4(j, (uintptr_t)avr_op_sub, 0u, -1);
                next_r12 = cached_r12;
                pending_cyc += 1u;
                break;
            }

            case 0x4: { /* SBCI */
                uint8_t d = (uint8_t)(16u + ((op >> 4) & 0xFu));
                uint8_t k = (uint8_t)(((op & 0x0F00u) >> 4) | (op & 0xFu));
                e_ld_r0(j, d, cached_r0, cached_r12); e_movs_i8(j, 1, k);
                e_call_alu4(j, (uintptr_t)avr_op_sub, 1u, d);
                next_r0 = d;
                next_r12 = (cached_r12 == (int)d) ? -1 : cached_r12;
                pending_cyc += 1u;
                break;
            }

            case 0x5: { /* SUBI */
                uint8_t d = (uint8_t)(16u + ((op >> 4) & 0xFu));
                uint8_t k = (uint8_t)(((op & 0x0F00u) >> 4) | (op & 0xFu));
                /* 16-bit pair fusion: SUBI Rd,K1 + SBCI Rd+1,K2 (+ optional BR*) */
                if ((d & 1u) == 0 && (op2 >> 12) == 0x4u) {
                    uint8_t d2 = (uint8_t)(16u + ((op2 >> 4) & 0xFu));
                    uint8_t k2 = (uint8_t)(((op2 & 0x0F00u) >> 4) | (op2 & 0xFu));
                    uint16_t pc2 = (uint16_t)((next_pc + 1u) & 0x3FFFu);
                    if (d2 == d + 1u) {
                        uint16_t k16 = (uint16_t)k | ((uint16_t)k2 << 8);
                        uint16_t op3 = rd_word(flash, flash_size, pc2);
                        int fsigned = 0;
                        if (match_br_cond(flash, flash_size, op3, 1, 1, &fcond, &fsigned, &ftgt, pc2)) {
                            e_ldrh_i5(j, 0, 4, d);
                            e_movw(j, 1, k16);
                            e_subs_r(j, 2, 0, 1); e_strh_i5(j, 2, 4, d);
                            if (fsigned) { e_sxth(j, 0, 0); e_sxth(j, 1, 1); }
                            e_cmp_r(j, 0, 1);
                            e_emit_fused_br(j, fcond, pending_cyc + 2u, ftgt, (uint16_t)((pc2 + 1u) & 0x3FFFu), pc2, spc, entry_off);
                            goto block_done;
                        }
                        if (sreg_dead_after(flash, flash_size, pc2)) {
                            e_ldrh_i5(j, 0, 4, d);
                            e_movw(j, 1, k16);
                            e_subs_r(j, 0, 0, 1); e_strh_i5(j, 0, 4, d);
                            next_pc = pc2;
                            pending_cyc += 2u;
                            break;
                        }
                    }
                }
                if (match_br_zc(flash, flash_size, op2, 1, &fcond, &ftgt, next_pc)) {
                    e_ld_r0(j, d, cached_r0, cached_r12);
                    e_subs_i8(j, 0, k);
                    e_strb_i5(j, 0, 4, d);
                    e_emit_fused_br(j, fcond, pending_cyc + 1u, ftgt, (uint16_t)((next_pc + 1u) & 0x3FFFu), next_pc, spc, entry_off);
                    goto block_done;
                }
                if (sreg_dead_after(flash, flash_size, next_pc)) {
                    e_ld_r0(j, d, cached_r0, cached_r12);
                    e_subs_i8(j, 0, k);
                    e_strb_i5(j, 0, 4, d);
                } else {
                    e_ld_r0(j, d, cached_r0, cached_r12); e_movs_i8(j, 1, k);
                    e_call_alu4(j, (uintptr_t)avr_op_sub, 0u, d);
                    next_r0 = d;
                }
                next_r12 = (cached_r12 == (int)d) ? -1 : cached_r12;
                pending_cyc += 1u;
                break;
            }

            case 0x6: { /* ORI */
                uint8_t d = (uint8_t)(16u + ((op >> 4) & 0xFu));
                uint8_t k = (uint8_t)(((op & 0x0F00u) >> 4) | (op & 0xFu));
                e_ld_r0(j, d, cached_r0, cached_r12); e_movs_i8(j, 1, k);
                e_orrs_r(j, 0, 1);
                e_strb_i5(j, 0, 4, d);
                if (match_br_zc(flash, flash_size, op2, 0, &fcond, &ftgt, next_pc)) {
                    e_emit_fused_br(j, fcond, pending_cyc + 1u, ftgt, (uint16_t)((next_pc + 1u) & 0x3FFFu), next_pc, spc, entry_off);
                    goto block_done;
                }
                if (!znvs_dead_after(flash, flash_size, next_pc)) e_set_zn_s_r0(j);
                next_r0 = d;
                next_r12 = (cached_r12 == (int)d) ? -1 : cached_r12;
                pending_cyc += 1u;
                break;
            }

            case 0x7: { /* ANDI */
                uint8_t d = (uint8_t)(16u + ((op >> 4) & 0xFu));
                uint8_t k = (uint8_t)(((op & 0x0F00u) >> 4) | (op & 0xFu));
                e_ld_r0(j, d, cached_r0, cached_r12); e_movs_i8(j, 1, k);
                e_ands_r(j, 0, 1);
                e_strb_i5(j, 0, 4, d);
                if (match_br_zc(flash, flash_size, op2, 0, &fcond, &ftgt, next_pc)) {
                    e_emit_fused_br(j, fcond, pending_cyc + 1u, ftgt, (uint16_t)((next_pc + 1u) & 0x3FFFu), next_pc, spc, entry_off);
                    goto block_done;
                }
                if (!znvs_dead_after(flash, flash_size, next_pc)) e_set_zn_s_r0(j);
                next_r0 = d;
                next_r12 = (cached_r12 == (int)d) ? -1 : cached_r12;
                pending_cyc += 1u;
                break;
            }

            case 0x8:
            case 0xA: { /* LDD / STD (Y or Z + q) — with 16-bit pair fusion! */
                uint8_t q = (uint8_t)(((op & 0x2000u) >> 8) | ((op & 0x0C00u) >> 7) | (op & 7u));
                uint8_t d = (uint8_t)((op >> 4) & 0x1Fu);
                uint8_t ptr_off = (op & 0x0008u) ? 28u : 30u;
                int is_st = (op & 0x0200u) ? 1 : 0;
                /* Fuse consecutive 16-bit LDD/STD on even register pair (when d != ptr_off!) */
                uint8_t hi4_2 = (uint8_t)(op2 >> 12);
                if ((d & 1u) == 0 && d != ptr_off && (hi4_2 == 0x8u || hi4_2 == 0xAu)) {
                    uint8_t q2 = (uint8_t)(((op2 & 0x2000u) >> 8) | ((op2 & 0x0C00u) >> 7) | (op2 & 7u));
                    uint8_t d2 = (uint8_t)((op2 >> 4) & 0x1Fu);
                    uint8_t ptr_off2 = (op2 & 0x0008u) ? 28u : 30u;
                    int is_st2 = (op2 & 0x0200u) ? 1 : 0;
                    if (is_st2 == is_st && ptr_off2 == ptr_off && d2 == d + 1u && q2 == q + 1u) {
                        e_ldrh_i5(j, 1, 4, ptr_off);
                        if (q > 0) e_adds_i8(j, 1, q);
                        if (is_st) {
                            e_ldrh_i5(j, 2, 4, d);
                            e_bl_w_to(j, j->stub_mem_write16);
                        } else {
                            e_bl_w_to(j, j->stub_mem_read16);
                            e_strh_i5(j, 0, 4, d);
                        }
                        next_pc = (uint16_t)((next_pc + 1u) & 0x3FFFu);
                        pending_cyc += 4u;
                        break;
                    }
                }
                e_ldrh_i5(j, 1, 4, ptr_off);
                if (q > 0) { e_adds_i8(j, 1, q); }
                if (is_st) {
                    e_ldrb_i5(j, 2, 4, d);
                    e_mem_write_r1_r2(j);
                } else {
                    e_mem_read_r1(j);
                    e_strb_i5(j, 0, 4, d);
                    next_r0 = d;
                }
                pending_cyc += 2u;
                break;
            }

            case 0x9: {
                if ((op & 0xFE0Fu) == 0x9000u) { /* LDS (with 16-bit pair fusion!) */
                    uint16_t addr = rd_word(flash, flash_size, next_pc);
                    next_pc = (uint16_t)((next_pc + 1u) & 0x3FFFu);
                    uint8_t d = (uint8_t)((op >> 4) & 0x1Fu);
                    if ((d & 1u) == 0 && addr >= 0x100u && addr + 1u < AVR_DATA_SIZE) {
                        uint16_t op_n = rd_word(flash, flash_size, next_pc);
                        if ((op_n & 0xFE0Fu) == 0x9000u && ((op_n >> 4) & 0x1Fu) == d + 1u) {
                            uint16_t addr2 = rd_word(flash, flash_size, (uint16_t)((next_pc + 1u) & 0x3FFFu));
                            if (addr2 == addr + 1u) {
                                e_ldrh_w_i12(j, 0, 4, addr);
                                e_strh_i5(j, 0, 4, d);
                                next_pc = (uint16_t)((next_pc + 2u) & 0x3FFFu);
                                pending_cyc += 4u;
                                break;
                            }
                        }
                    }
                    if ((addr >= 0x100u && addr < AVR_DATA_SIZE) || addr < 0x20u) {
                        if (cached_r0 >= 0 && cached_r0 != (int)d && cached_r12 < 0) {
                            e_mov_reg(j, 12, 0);
                            cached_r12 = cached_r0;
                        }
                        e_ldrb_w_i12(j, 0, 4, addr);
                        e_strb_i5(j, 0, 4, d);
                        next_r12 = (cached_r12 == (int)d) ? -1 : cached_r12;
                    } else {
                        e_movw(j, 1, addr);
                        e_mem_read_r1(j);
                        e_strb_i5(j, 0, 4, d);
                    }
                    next_r0 = d;
                    pending_cyc += 2u;
                } else if ((op & 0xFE0Fu) == 0x9200u) { /* STS (with 16-bit pair fusion!) */
                    uint16_t addr = rd_word(flash, flash_size, next_pc);
                    next_pc = (uint16_t)((next_pc + 1u) & 0x3FFFu);
                    uint8_t d = (uint8_t)((op >> 4) & 0x1Fu);
                    if ((d & 1u) == 0 && addr >= 0x100u && addr + 1u < AVR_DATA_SIZE) {
                        uint16_t op_n = rd_word(flash, flash_size, next_pc);
                        if ((op_n & 0xFE0Fu) == 0x9200u && ((op_n >> 4) & 0x1Fu) == d + 1u) {
                            uint16_t addr2 = rd_word(flash, flash_size, (uint16_t)((next_pc + 1u) & 0x3FFFu));
                            if (addr2 == addr + 1u) {
                                e_ldrh_i5(j, 0, 4, d);
                                e_strh_w_i12(j, 0, 4, addr);
                                next_pc = (uint16_t)((next_pc + 2u) & 0x3FFFu);
                                pending_cyc += 4u;
                                break;
                            }
                        }
                    }
                    if ((addr >= 0x100u && addr < AVR_DATA_SIZE) || addr < 0x20u) {
                        e_ld_r0(j, d, cached_r0, cached_r12);
                        e_strb_w_i12(j, 0, 4, addr);
                        if (addr >= 0x100u) { next_r0 = d; next_r12 = cached_r12; }
                    } else {
                        e_movw(j, 1, addr);
                        e_ldrb_i5(j, 2, 4, d);
                        e_mem_write_r1_r2(j);
                    }
                    pending_cyc += 2u;
                } else if ((op & 0xFE00u) == 0x9000u) { /* LD / LPM / POP */
                    uint8_t d = (uint8_t)((op >> 4) & 0x1Fu);
                    uint8_t sub = (uint8_t)(op & 0xFu);
                    if (sub == 0xFu) { /* POP Rd */
                        e_pop8_r0(j);
                        e_strb_i5(j, 0, 4, d);
                        next_r0 = d;
                        pending_cyc += 2u;
                    } else if (sub == 0x4u || sub == 0x5u || sub == 0x6u || sub == 0x7u) { /* LPM/ELPM */
                        e_ldrh_i5(j, 1, 4, 30u); /* r1 = Z */
                        e_lsls_i5(j, 2, 1, 17);  /* r2 = Z & 0x7FFF (bounds-safe for 32KB flash) */
                        e_lsrs_i5(j, 2, 2, 17);
                        e_ldrb_w_reg(j, 0, 8, 2); /* r0 = flash[Z & 0x7FFF] */
                        e_strb_i5(j, 0, 4, d);
                        if (sub == 0x5u || sub == 0x7u) {
                            e_adds_i3(j, 1, 1, 1);
                            e_strh_i5(j, 1, 4, 30u);
                        }
                        if (d != 30u && d != 31u) next_r0 = d;
                        pending_cyc += 3u;
                    } else if (sub == 0x1u || sub == 0x2u || sub == 0x9u || sub == 0xAu ||
                               sub == 0xCu || sub == 0xDu || sub == 0xEu) {
                        uint8_t po = (sub <= 0x2u) ? 30u : (sub <= 0xAu) ? 28u : 26u;
                        int pre_dec = (sub == 0x2u || sub == 0xAu || sub == 0xEu);
                        int post_inc = (sub == 0x1u || sub == 0x9u || sub == 0xDu);
                        e_ldrh_i5(j, 1, 4, po);
                        if (pre_dec) { e_subs_i3(j, 1, 1, 1); e_uxth(j, 1, 1); e_strh_i5(j, 1, 4, po); }
                        if (post_inc) { e_adds_i3(j, 2, 1, 1); e_strh_i5(j, 2, 4, po); }
                        e_mem_read_r1(j);
                        e_strb_i5(j, 0, 4, d);
                        next_r0 = d;
                        pending_cyc += 2u;
                    } else {
                        pending_cyc += 2u;
                    }
                } else if ((op & 0xFE00u) == 0x9200u) { /* ST / PUSH */
                    uint8_t d = (uint8_t)((op >> 4) & 0x1Fu);
                    uint8_t sub = (uint8_t)(op & 0xFu);
                    if (sub == 0xFu) { /* PUSH Rr */
                        e_ld_r0(j, d, cached_r0, cached_r12);
                        e_push8_r0(j);
                        next_r0 = d;
                        next_r12 = cached_r12;
                        pending_cyc += 2u;
                    } else if (sub == 0x1u || sub == 0x2u || sub == 0x9u || sub == 0xAu ||
                               sub == 0xCu || sub == 0xDu || sub == 0xEu) {
                        uint8_t po = (sub <= 0x2u) ? 30u : (sub <= 0xAu) ? 28u : 26u;
                        int pre_dec = (sub == 0x2u || sub == 0xAu || sub == 0xEu);
                        int post_inc = (sub == 0x1u || sub == 0x9u || sub == 0xDu);
                        e_ldrh_i5(j, 1, 4, po);
                        e_ldrb_i5(j, 2, 4, d);
                        if (pre_dec) { e_subs_i3(j, 1, 1, 1); e_uxth(j, 1, 1); e_strh_i5(j, 1, 4, po); }
                        if (post_inc) { e_adds_i3(j, 3, 1, 1); e_strh_i5(j, 3, 4, po); }
                        e_mem_write_r1_r2(j);
                        pending_cyc += 2u;
                    } else {
                        pending_cyc += 2u;
                    }
                } else if ((op & 0xFE00u) == 0x9400u) {
                    uint8_t sub = (uint8_t)(op & 0xFu);
                    uint8_t d = (uint8_t)((op >> 4) & 0x1Fu);
                    if (sub == 0x0u) { /* COM */
                        e_ld_r0(j, d, cached_r0, cached_r12); e_mvns_r(j, 0, 0); e_uxtb(j, 0, 0);
                        e_strb_i5(j, 0, 4, d); e_set_zn_s_r0(j);
                        e_movs_i8(j, 1, SREG_C); e_orrs_r(j, 5, 1);
                        next_r0 = d; next_r12 = (cached_r12 == (int)d) ? -1 : cached_r12;
                        pending_cyc += 1u;
                    } else if (sub == 0x1u) { /* NEG */
                        if (cached_r0 == (int)d) e_mov_reg(j, 1, 0);
                        else if (cached_r12 == (int)d) e_mov_reg(j, 1, 12);
                        else e_ldrb_i5(j, 1, 4, d);
                        e_movs_i8(j, 0, 0);
                        e_call_alu4(j, (uintptr_t)avr_op_sub, 0u, d);
                        next_r0 = d; next_r12 = (cached_r12 == (int)d) ? -1 : cached_r12;
                        pending_cyc += 1u;
                    } else if (sub == 0x2u) { /* SWAP */
                        e_ld_r0(j, d, cached_r0, cached_r12);
                        e_lsls_i5(j, 1, 0, 4); e_lsrs_i5(j, 0, 0, 4); e_orrs_r(j, 0, 1); e_uxtb(j, 0, 0);
                        e_strb_i5(j, 0, 4, d);
                        next_r0 = d; next_r12 = (cached_r12 == (int)d) ? -1 : cached_r12;
                        pending_cyc += 1u;
                    } else if (sub == 0x3u) { /* INC */
                        if (match_br_zc(flash, flash_size, op2, 0, &fcond, &ftgt, next_pc)) {
                            e_ld_r0(j, d, cached_r0, cached_r12); e_adds_i8(j, 0, 1); e_uxtb(j, 0, 0);
                            e_strb_i5(j, 0, 4, d); e_cmp_i8(j, 0, 0);
                            e_emit_fused_br(j, fcond, pending_cyc + 1u, ftgt, (uint16_t)((next_pc + 1u) & 0x3FFFu), next_pc, spc, entry_off);
                            goto block_done;
                        }
                        if (znvs_dead_after(flash, flash_size, next_pc)) {
                            e_ld_r0(j, d, cached_r0, cached_r12); e_adds_i8(j, 0, 1); e_strb_i5(j, 0, 4, d);
                        } else {
                            e_ld_r0(j, d, cached_r0, cached_r12); e_call_alu2(j, (uintptr_t)avr_op_inc, d);
                            next_r0 = d;
                        }
                        next_r12 = (cached_r12 == (int)d) ? -1 : cached_r12;
                        pending_cyc += 1u;
                    } else if (sub == 0x5u) { /* ASR */
                        /* 16-bit pair fusion: ASR Rd+1 + ROR Rd (signed >> 1) */
                        if ((d & 1u) == 1u && (op2 & 0xFE0Fu) == 0x9407u && ((op2 >> 4) & 0x1Fu) == (d - 1u)) {
                            uint16_t pc2 = (uint16_t)((next_pc + 1u) & 0x3FFFu);
                            if (sreg_dead_after(flash, flash_size, pc2)) {
                                e_ldrh_i5(j, 0, 4, (uint8_t)(d - 1u));
                                e_sxth(j, 0, 0); e_asrs_i5(j, 0, 0, 1);
                                e_strh_i5(j, 0, 4, (uint8_t)(d - 1u));
                                next_r12 = (cached_r12 == (int)d || cached_r12 == (int)d - 1) ? -1 : cached_r12;
                                next_pc = pc2;
                                pending_cyc += 2u;
                                break;
                            }
                        }
                        /* Shift-by-N fusion (1..7 consecutive ASR Rd) when SREG dead */
                        {
                            uint32_t sh = 1u;
                            uint16_t end_pc = next_pc;
                            while (sh < 7u && rd_word(flash, flash_size, end_pc) == op) {
                                sh++;
                                end_pc = (uint16_t)((end_pc + 1u) & 0x3FFFu);
                            }
                            if (sreg_dead_after(flash, flash_size, end_pc)) {
                                e_ld_r0(j, d, cached_r0, cached_r12);
                                e_sxtb(j, 0, 0);
                                e_asrs_i5(j, 0, 0, (uint8_t)sh);
                                e_uxtb(j, 0, 0);
                                e_strb_i5(j, 0, 4, d);
                                next_r0 = d;
                                next_r12 = (cached_r12 == (int)d) ? -1 : cached_r12;
                                next_pc = end_pc;
                                pending_cyc += sh;
                                break;
                            }
                        }
                        e_ld_r0(j, d, cached_r0, cached_r12); e_call_alu2(j, (uintptr_t)avr_op_asr, d);
                        next_r0 = d; next_r12 = (cached_r12 == (int)d) ? -1 : cached_r12;
                        pending_cyc += 1u;
                    } else if (sub == 0x6u)   { /* LSR */
                        /* 16-bit pair fusion: LSR Rd+1 + ROR Rd (unsigned >> 1) */
                        if ((d & 1u) == 1u && (op2 & 0xFE0Fu) == 0x9407u && ((op2 >> 4) & 0x1Fu) == (d - 1u)) {
                            uint16_t pc2 = (uint16_t)((next_pc + 1u) & 0x3FFFu);
                            if (sreg_dead_after(flash, flash_size, pc2)) {
                                e_ldrh_i5(j, 0, 4, (uint8_t)(d - 1u));
                                e_lsrs_i5(j, 0, 0, 1);
                                e_strh_i5(j, 0, 4, (uint8_t)(d - 1u));
                                next_r12 = (cached_r12 == (int)d || cached_r12 == (int)d - 1) ? -1 : cached_r12;
                                next_pc = pc2;
                                pending_cyc += 2u;
                                break;
                            }
                        }
                        /* Shift-by-N fusion (1..7 consecutive LSR Rd) when SREG dead */
                        {
                            uint32_t sh = 1u;
                            uint16_t end_pc = next_pc;
                            while (sh < 7u && rd_word(flash, flash_size, end_pc) == op) {
                                sh++;
                                end_pc = (uint16_t)((end_pc + 1u) & 0x3FFFu);
                            }
                            if (sreg_dead_after(flash, flash_size, end_pc)) {
                                e_ld_r0(j, d, cached_r0, cached_r12);
                                e_lsrs_i5(j, 0, 0, (uint8_t)sh);
                                e_strb_i5(j, 0, 4, d);
                                next_r0 = d;
                                next_r12 = (cached_r12 == (int)d) ? -1 : cached_r12;
                                next_pc = end_pc;
                                pending_cyc += sh;
                                break;
                            }
                        }
                        e_ld_r0(j, d, cached_r0, cached_r12); e_call_alu2(j, (uintptr_t)avr_op_lsr, d);
                        next_r0 = d; next_r12 = (cached_r12 == (int)d) ? -1 : cached_r12;
                        pending_cyc += 1u;
                    }
                    else if (sub == 0x7u)   {
                        e_ld_r0(j, d, cached_r0, cached_r12); e_call_alu2(j, (uintptr_t)avr_op_ror, d);
                        next_r0 = d; next_r12 = (cached_r12 == (int)d) ? -1 : cached_r12;
                        pending_cyc += 1u;
                    }
                    else if (sub == 0xAu)   { /* DEC */
                        if (match_br_zc(flash, flash_size, op2, 0, &fcond, &ftgt, next_pc)) {
                            e_ld_r0(j, d, cached_r0, cached_r12); e_subs_i8(j, 0, 1); e_strb_i5(j, 0, 4, d);
                            e_emit_fused_br(j, fcond, pending_cyc + 1u, ftgt, (uint16_t)((next_pc + 1u) & 0x3FFFu), next_pc, spc, entry_off);
                            goto block_done;
                        }
                        if (znvs_dead_after(flash, flash_size, next_pc)) {
                            e_ld_r0(j, d, cached_r0, cached_r12); e_subs_i8(j, 0, 1); e_strb_i5(j, 0, 4, d);
                        } else {
                            e_ld_r0(j, d, cached_r0, cached_r12); e_call_alu2(j, (uintptr_t)avr_op_dec, d);
                            next_r0 = d;
                        }
                        next_r12 = (cached_r12 == (int)d) ? -1 : cached_r12;
                        pending_cyc += 1u;
                    }
                    else if ((op & 0xFF8Fu) == 0x9408u) { /* BSET */
                        uint8_t s = (uint8_t)((op >> 4) & 7u);
                        e_movs_i8(j, 1, (uint8_t)(1u << s));
                        e_orrs_r(j, 5, 1);
                        pending_cyc += 1u;
                        if (s == 7u) { /* SEI: return to C so pending IRQs fire cleanly */
                            e_add_cyc(j, pending_cyc);
                            e_movw(j, 0, (uint16_t)(next_pc | 0x4000u));
                            e_exit_to_c(j);
                            goto block_done;
                        }
                    } else if ((op & 0xFF8Fu) == 0x9488u) { /* BCLR */
                        uint8_t s = (uint8_t)((op >> 4) & 7u);
                        e_movs_i8(j, 1, (uint8_t)(1u << s));
                        e_bics_r(j, 5, 1);
                        pending_cyc += 1u;
                    } else if (op == 0x9508u) { /* RET: skip slice check (backward branches enforce slices) */
                        e_add_cyc(j, pending_cyc + 4u);
                        e_pop16_r0(j);
                        e_lsls_i5(j, 0, 0, 18);
                        e_lsrs_i5(j, 0, 0, 18);
                        e_chain_r0(j, 0);
                        goto block_done;
                    } else if (op == 0x9518u) { /* RETI */
                        e_movs_i8(j, 1, SREG_I); e_orrs_r(j, 5, 1);
                        e_add_cyc(j, pending_cyc + 4u);
                        e_pop16_r0(j);
                        e_chain_r0(j, 1);
                        goto block_done;
                    } else if (op == 0x9588u) { /* SLEEP */
                        e_add_cyc(j, pending_cyc + 1u);
                        e_movw(j, 0, (uint16_t)(next_pc | 0x8000u));
                        e_exit_to_c(j);
                        goto block_done;
                    } else if (op == 0x95C8u || op == 0x95D8u) { /* LPM R0, Z */
                        e_ldrh_i5(j, 1, 4, 30u);
                        e_lsls_i5(j, 2, 1, 17);
                        e_lsrs_i5(j, 2, 2, 17);
                        e_ldrb_w_reg(j, 0, 8, 2);
                        e_strb_i5(j, 0, 4, 0u);
                        pending_cyc += 3u;
                    } else if (op == 0x9409u) { /* IJMP */
                        e_add_cyc(j, pending_cyc + 2u);
                        e_ldrh_i5(j, 0, 4, 30u);
                        e_chain_r0(j, 1);
                        goto block_done;
                    } else if (op == 0x9509u) { /* ICALL */
                        e_add_cyc(j, pending_cyc + 3u);
                        e_push16_imm(j, next_pc);
                        e_ldrh_i5(j, 0, 4, 30u);
                        e_chain_r0(j, 1);
                        goto block_done;
                    } else if ((op & 0xFE0Eu) == 0x940Cu) { /* JMP */
                        uint16_t tgt = (uint16_t)(rd_word(flash, flash_size, next_pc) & 0x3FFFu);
                        e_add_cyc(j, pending_cyc + 3u);
                        e_chain_imm(j, tgt, tgt <= pc, spc, entry_off);
                        goto block_done;
                    } else if ((op & 0xFE0Eu) == 0x940Eu) { /* CALL */
                        uint16_t tgt = (uint16_t)(rd_word(flash, flash_size, next_pc) & 0x3FFFu);
                        uint16_t ret_pc = (uint16_t)((next_pc + 1u) & 0x3FFFu);
                        e_add_cyc(j, pending_cyc + 4u);
                        e_push16_imm(j, ret_pc);
                        e_chain_imm(j, tgt, tgt <= pc, spc, entry_off);
                        goto block_done;
                    } else {
                        pending_cyc += 1u; /* WDR/BREAK/SPM */
                    }
                } else if ((op & 0xFF00u) == 0x9600u) { /* ADIW */
                    uint8_t d = (uint8_t)(24u + (((op >> 4) & 3u) << 1));
                    uint8_t k = (uint8_t)(((op & 0xC0u) >> 2) | (op & 0xFu));
                    if (match_br_zc(flash, flash_size, op2, 0, &fcond, &ftgt, next_pc)) {
                        e_ldrh_i5(j, 0, 4, d); e_adds_i8(j, 0, k); e_uxth(j, 0, 0);
                        e_strh_i5(j, 0, 4, d); e_cmp_i8(j, 0, 0);
                        e_emit_fused_br(j, fcond, pending_cyc + 2u, ftgt, (uint16_t)((next_pc + 1u) & 0x3FFFu), next_pc, spc, entry_off);
                        goto block_done;
                    }
                    if (sreg_dead_after(flash, flash_size, next_pc)) {
                        e_ldrh_i5(j, 0, 4, d); e_adds_i8(j, 0, k); e_strh_i5(j, 0, 4, d);
                    } else {
                        e_ldrh_i5(j, 0, 4, d); e_movs_i8(j, 1, k);
                        e_bl_w_to(j, j->stub_adiw);
                        e_strh_i5(j, 0, 4, d);
                    }
                    pending_cyc += 2u;
                } else if ((op & 0xFF00u) == 0x9700u) { /* SBIW */
                    uint8_t d = (uint8_t)(24u + (((op >> 4) & 3u) << 1));
                    uint8_t k = (uint8_t)(((op & 0xC0u) >> 2) | (op & 0xFu));
                    if (match_br_zc(flash, flash_size, op2, 0, &fcond, &ftgt, next_pc)) {
                        e_ldrh_i5(j, 0, 4, d); e_subs_i8(j, 0, k); e_uxth(j, 0, 0);
                        e_strh_i5(j, 0, 4, d); e_cmp_i8(j, 0, 0);
                        e_emit_fused_br(j, fcond, pending_cyc + 2u, ftgt, (uint16_t)((next_pc + 1u) & 0x3FFFu), next_pc, spc, entry_off);
                        goto block_done;
                    }
                    if (sreg_dead_after(flash, flash_size, next_pc)) {
                        e_ldrh_i5(j, 0, 4, d); e_subs_i8(j, 0, k); e_strh_i5(j, 0, 4, d);
                    } else {
                        e_ldrh_i5(j, 0, 4, d); e_movs_i8(j, 1, k);
                        e_bl_w_to(j, j->stub_sbiw);
                        e_strh_i5(j, 0, 4, d);
                    }
                    pending_cyc += 2u;
                } else if ((op & 0xFF00u) == 0x9800u || (op & 0xFF00u) == 0x9A00u) { /* CBI / SBI */
                    uint8_t a = (uint8_t)((op >> 3) & 0x1Fu);
                    uint8_t b = (uint8_t)(op & 7u);
                    /* Single C call instead of separate io_read + io_write! */
                    e_mov_reg(j, 0, 4);
                    e_movs_i8(j, 1, a);
                    e_movs_i8(j, 2, (uint8_t)(1u << b));
                    e_movs_i8(j, 3, ((op & 0xFF00u) == 0x9A00u) ? 1u : 0u);
                    e_call_c(j, (uintptr_t)arduboy_io_bitop);
                    pending_cyc += 2u;
                } else if ((op & 0xFF00u) == 0x9900u || (op & 0xFF00u) == 0x9B00u) { /* SBIC / SBIS */
                    uint8_t a = (uint8_t)((op >> 3) & 0x1Fu);
                    uint8_t b = (uint8_t)(op & 7u);
                    uint16_t nop2 = rd_word(flash, flash_size, next_pc);
                    uint16_t sz = jit_is32(nop2) ? 2u : 1u;
                    uint16_t skip_pc = (uint16_t)((next_pc + sz) & 0x3FFFu);
                    /* Fast-path SPSR (0x2D) bit 7 (SPIF): SPI transfer completes immediately! */
                    if (a == 0x2Du && b == 7u) {
                        if ((op & 0xFF00u) == 0x9B00u) { /* SBIS SPSR, 7 -> always skip! */
                            pending_cyc += 1u + sz;
                            next_pc = skip_pc;
                            break;
                        } else { /* SBIC SPSR, 7 -> never skip! */
                            pending_cyc += 1u;
                            break;
                        }
                    }
                    e_add_cyc(j, pending_cyc + 1u);
                    e_mov_reg(j, 0, 4); e_movs_i8(j, 1, a);
                    e_call_c(j, (uintptr_t)arduboy_io_read);
                    e_movs_i8(j, 1, (uint8_t)(1u << b));
                    e_tst_r(j, 0, 1);
                    uint32_t b_noskip = e_bcond_placeholder(j, ((op & 0xFF00u) == 0x9900u) ? 1 : 0);
                    e_add_cyc(j, sz);
                    e_chain_imm(j, skip_pc, 0, spc, entry_off);
                    e_patch_bcond(j, b_noskip, j->pos);
                    e_chain_imm(j, next_pc, 0, spc, entry_off);
                    goto block_done;
                } else { /* MUL */
                    uint8_t d = (uint8_t)((op >> 4) & 0x1Fu);
                    uint8_t rr = (uint8_t)(((op & 0x200u) >> 5) | (op & 0xFu));
                    e_ld_r0_r1(j, d, rr, cached_r0, cached_r12);
                    e_muls_r(j, 0, 1); e_uxth(j, 0, 0);
                    e_strh_i5(j, 0, 4, 0u); /* r1:r0 = product */
                    if (!sreg_dead_after(flash, flash_size, next_pc)) {
                        e_movs_i8(j, 1, (uint8_t)(SREG_C | SREG_Z)); e_bics_r(j, 5, 1);
                        e_lsrs_i5(j, 2, 0, 15); e_orrs_r(j, 5, 2); /* C = bit 15 */
                        e_cmp_i8(j, 0, 0);
                        uint32_t b_nz = e_bcond_placeholder(j, 1);
                        e_movs_i8(j, 1, SREG_Z); e_orrs_r(j, 5, 1);
                        e_patch_bcond(j, b_nz, j->pos);
                    }
                    next_r12 = (cached_r12 == 0 || cached_r12 == 1) ? -1 : cached_r12;
                    pending_cyc += 2u;
                }
                break;
            }

            case 0xB: { /* IN / OUT */
                uint8_t d = (uint8_t)((op >> 4) & 0x1Fu);
                uint8_t a = (uint8_t)(((op & 0x0600u) >> 5) | (op & 0xFu));
                if (op & 0x0800u) { /* OUT */
                    if (a == 0x3Fu)      { e_ldrb_i5(j, 5, 4, d); }
                    else if (a == 0x3Du) { e_ldrb_i5(j, 0, 4, d); e_movw(j, 1, 0xFF00u); e_ands_r(j, 6, 1); e_orrs_r(j, 6, 0); }
                    else if (a == 0x3Eu) { e_ldrb_i5(j, 0, 4, d); e_lsls_i5(j, 0, 0, 8); e_uxtb(j, 6, 6); e_orrs_r(j, 6, 0); }
                    else if (a == 0x2Eu) { /* OUT SPDR: direct call, bypasses 40-case switch! */
                        if (cached_r0 == (int)d)       { e_mov_reg(j, 1, 0); e_mov_reg(j, 0, 4); }
                        else if (cached_r12 == (int)d) { e_mov_reg(j, 1, 12); e_mov_reg(j, 0, 4); }
                        else                           { e_mov_reg(j, 0, 4); e_ldrb_i5(j, 1, 4, d); }
                        e_call_c(j, (uintptr_t)arduboy_spdr_write);
                    }
                    else {
                        /* SPL/SPH/SREG (0x3D..0x3F) already handled above -> no sreg/sp sync needed! */
                        if (cached_r0 == (int)d)       { e_mov_reg(j, 2, 0); }
                        else if (cached_r12 == (int)d) { e_mov_reg(j, 2, 12); }
                        else                           { e_ldrb_i5(j, 2, 4, d); }
                        e_mov_reg(j, 0, 4); e_movs_i8(j, 1, a);
                        e_call_c(j, (uintptr_t)arduboy_io_write);
                    }
                } else { /* IN */
                    if (a == 0x3Fu)      { e_strb_i5(j, 5, 4, d); }
                    else if (a == 0x3Du) { e_strb_i5(j, 6, 4, d); }
                    else if (a == 0x3Eu) { e_lsrs_i5(j, 0, 6, 8); e_strb_i5(j, 0, 4, d); next_r0 = d; }
                    else if (a == 0x2Du) { /* SPSR: SPIF (bit 7) always ready -> 2 cycles! */
                        e_movs_i8(j, 0, 0x80u);
                        e_strb_i5(j, 0, 4, d);
                        next_r0 = d;
                    }
                    else if (a == 0x2Eu) { /* SPDR (0x4E): direct 2-cycle read (17x faster FX reads!) */
                        e_ldrb_w_i12(j, 0, 4, 0x4Eu);
                        e_strb_i5(j, 0, 4, d);
                        next_r0 = d;
                    }
                    else if (a == 0x26u) { /* TCNT0 (0x46): direct 2-cycle load (speeds up micros/delay!) */
                        e_ldrb_w_i12(j, 0, 4, 0x46u);
                        e_strb_i5(j, 0, 4, d);
                        next_r0 = d;
                    }
                    else {
                        e_mov_reg(j, 0, 4); e_movs_i8(j, 1, a);
                        e_call_c(j, (uintptr_t)arduboy_io_read);
                        e_strb_i5(j, 0, 4, d);
                        next_r0 = d;
                    }
                }
                pending_cyc += 1u;
                break;
            }

            case 0xC: { /* RJMP */
                uint16_t tgt = (uint16_t)((next_pc + jit_sext12(op & 0x0FFFu)) & 0x3FFFu);
                e_add_cyc(j, pending_cyc + 2u);
                e_chain_imm(j, tgt, tgt <= pc, spc, entry_off);
                goto block_done;
            }

            case 0xD: { /* RCALL */
                uint16_t tgt = (uint16_t)((next_pc + jit_sext12(op & 0x0FFFu)) & 0x3FFFu);
                e_add_cyc(j, pending_cyc + 3u);
                e_push16_imm(j, next_pc);
                e_chain_imm(j, tgt, tgt <= pc, spc, entry_off);
                goto block_done;
            }

            case 0xE: { /* LDI (with 16-bit pair fusion!) */
                uint8_t d = (uint8_t)(16u + ((op >> 4) & 0xFu));
                uint8_t k = (uint8_t)(((op & 0x0F00u) >> 4) | (op & 0xFu));
                if ((d & 1u) == 0 && (op2 >> 12) == 0xEu) {
                    uint8_t d2 = (uint8_t)(16u + ((op2 >> 4) & 0xFu));
                    if (d2 == d + 1u) {
                        uint8_t k2 = (uint8_t)(((op2 & 0x0F00u) >> 4) | (op2 & 0xFu));
                        e_movw(j, 0, (uint16_t)k | ((uint16_t)k2 << 8));
                        e_strh_i5(j, 0, 4, d);
                        next_pc = (uint16_t)((next_pc + 1u) & 0x3FFFu);
                        pending_cyc += 2u;
                        break;
                    }
                }
                if (cached_r0 >= 0 && cached_r0 != (int)d && cached_r12 < 0) {
                    e_mov_reg(j, 12, 0);
                    cached_r12 = cached_r0;
                }
                e_movs_i8(j, 0, k);
                e_strb_i5(j, 0, 4, d);
                next_r0 = d;
                next_r12 = (cached_r12 == (int)d) ? -1 : cached_r12;
                pending_cyc += 1u;
                break;
            }

            case 0xF: {
                if ((op & 0xFC00u) == 0xF000u || (op & 0xFC00u) == 0xF400u) { /* BRBS / BRBC */
                    uint8_t s = (uint8_t)(op & 7u);
                    uint16_t tgt = (uint16_t)((next_pc + jit_sext7((op >> 3) & 0x7Fu)) & 0x3FFFu);
                    int is_brbs = ((op & 0xFC00u) == 0xF000u);
                    e_add_cyc(j, pending_cyc + 1u);
                    e_movs_i8(j, 1, (uint8_t)(1u << s));
                    e_tst_r(j, 5, 1);
                    uint32_t b_not_taken = e_bcond_placeholder(j, is_brbs ? 0 : 1);
                    e_add_cyc(j, 1u);
                    e_chain_imm(j, tgt, tgt <= pc, spc, entry_off);
                    e_patch_bcond(j, b_not_taken, j->pos);
                    e_chain_imm(j, next_pc, 0, spc, entry_off);
                    goto block_done;
                } else if ((op & 0xFE08u) == 0xF800u) { /* BLD */
                    uint8_t d = (uint8_t)((op >> 4) & 0x1Fu);
                    uint8_t b = (uint8_t)(op & 7u);
                    e_ldrb_i5(j, 0, 4, d);
                    e_movs_i8(j, 1, (uint8_t)(1u << b));
                    e_movs_i8(j, 2, SREG_T);
                    e_tst_r(j, 5, 2);
                    uint32_t b_clr = e_bcond_placeholder(j, 0);
                    e_orrs_r(j, 0, 1);
                    uint32_t b_end = e_b_placeholder(j);
                    e_patch_bcond(j, b_clr, j->pos);
                    e_bics_r(j, 0, 1);
                    e_patch_b(j, b_end, j->pos);
                    e_strb_i5(j, 0, 4, d);
                    pending_cyc += 1u;
                } else if ((op & 0xFE08u) == 0xFA00u) { /* BST */
                    uint8_t d = (uint8_t)((op >> 4) & 0x1Fu);
                    uint8_t b = (uint8_t)(op & 7u);
                    e_ldrb_i5(j, 0, 4, d);
                    e_movs_i8(j, 1, (uint8_t)(1u << b));
                    e_movs_i8(j, 2, SREG_T);
                    e_tst_r(j, 0, 1);
                    uint32_t b_clr = e_bcond_placeholder(j, 0);
                    e_orrs_r(j, 5, 2);
                    uint32_t b_end = e_b_placeholder(j);
                    e_patch_bcond(j, b_clr, j->pos);
                    e_bics_r(j, 5, 2);
                    e_patch_b(j, b_end, j->pos);
                    pending_cyc += 1u;
                } else if ((op & 0xFE08u) == 0xFC00u || (op & 0xFE08u) == 0xFE00u) { /* SBRC / SBRS */
                    uint8_t rr = (uint8_t)((op >> 4) & 0x1Fu);
                    uint8_t b = (uint8_t)(op & 7u);
                    uint16_t nop2 = rd_word(flash, flash_size, next_pc);
                    uint16_t sz = jit_is32(nop2) ? 2u : 1u;
                    uint16_t skip_pc = (uint16_t)((next_pc + sz) & 0x3FFFu);
                    int is_sbrc = ((op & 0xFE08u) == 0xFC00u);
                    e_add_cyc(j, pending_cyc + 1u);
                    e_ld_r0(j, rr, cached_r0, cached_r12);
                    e_movs_i8(j, 1, (uint8_t)(1u << b));
                    e_tst_r(j, 0, 1);
                    uint32_t b_noskip = e_bcond_placeholder(j, is_sbrc ? 1 : 0);
                    e_add_cyc(j, sz);
                    e_chain_imm(j, skip_pc, 0, spc, entry_off);
                    e_patch_bcond(j, b_noskip, j->pos);
                    e_chain_imm(j, next_pc, 0, spc, entry_off);
                    goto block_done;
                } else {
                    pending_cyc += 1u;
                }
                break;
            }
        }

        cached_r0 = next_r0;
        cached_r12 = next_r12;
        pc = next_pc;
        if (step == 63) {
            e_add_cyc(j, pending_cyc);
            e_chain_imm(j, pc, 0, spc, entry_off);
        }
    }

block_done:
    j->pc_off[spc] = (uint16_t)entry_off;
    j->compiled_blocks++;
    /* Backpatch any earlier forward branches waiting for `spc` into a single 2-cycle B.W! */
    for (uint32_t pi = 0; pi < j->num_patches; ) {
        if (j->patches[pi].tgt_pc == spc) {
            e_write_b_w_at(j, j->patches[pi].patch_hw, entry_off);
            j->patches[pi] = j->patches[--j->num_patches];
        } else {
            pi++;
        }
    }
#if defined(__arm__) || defined(__thumb__)
    __asm__ volatile ("dsb; isb" ::: "memory");
#endif
    return entry_off;
}

void avr_jit_flush(AvrJitState *j) {
    memset(j->pc_off, 0xFF, sizeof(j->pc_off));
    j->num_patches = 0;
    emit_shared_epilogue(j);
    j->flushes++;
#if defined(__arm__) || defined(__thumb__)
    __asm__ volatile ("dsb; isb" ::: "memory");
#endif
}

void avr_jit_init(AvrJitState *j) {
    /* Precompute APSR[31:28] (N:Z:C:V) -> AVR SREG (S:V:N:Z:C) tables */
    for (uint32_t i = 0; i < 16u; i++) {
        uint8_t n = (uint8_t)((i >> 3) & 1u);
        uint8_t z = (uint8_t)((i >> 2) & 1u);
        uint8_t c = (uint8_t)((i >> 1) & 1u);
        uint8_t v = (uint8_t)(i & 1u);
        uint8_t s = (uint8_t)(n ^ v);
        j->lut_add[i] = (uint8_t)((s << 4) | (v << 3) | (n << 2) | (z << 1) | c);
        j->lut_sub[i] = (uint8_t)((s << 4) | (v << 3) | (n << 2) | (z << 1) | (c ^ 1u));
    }
    j->flushes = 0;
    j->compiled_blocks = 0;
    avr_jit_flush(j);
}

#if defined(__arm__) || defined(__thumb__)
/* Naked Thumb-2 trampoline: loads r4..r11 and jumps into compiled SRAM block! */
static uint32_t __attribute__((naked, noinline)) jit_enter(
    ArduboyCPU *cpu,       /* r0 -> r4 */
    AvrJitState *jit,      /* r1 -> r10 (pc_off), r11 (code|1) */
    uint32_t slice_limit,  /* r2 -> r9 */
    uint32_t *out_cyc,     /* r3 -> [sp, #0] */
    uint32_t entry_addr    /* [sp, #0] -> r12 */
) {
    __asm__ volatile (
        "ldr    r12, [sp, #0]\n"          /* r12 = entry_addr */
        "push   {r4-r11, lr}\n"           /* 9 regs = 36 bytes */
        "sub    sp, sp, #4\n"             /* 36 + 4 = 40 bytes (8-byte AAPCS aligned!); [sp, #0] = out_cyc */
        "str    r3, [sp, #0]\n"
        "mov    r4, r0\n"                 /* r4 = cpu (&cpu->mem[0]) */
        "ldrb   r5, [r4, %[off_sreg]]\n"  /* r5 = cpu->sreg */
        "ldrh   r6, [r4, %[off_sp]]\n"    /* r6 = cpu->sp */
        "movs   r7, #0\n"                 /* r7 = cyc = 0 */
        "ldr    r8, [r4, %[off_flash]]\n" /* r8 = cpu->flash */
        "mov    r9, r2\n"                 /* r9 = slice_limit */
        "ldr    r11, [r1, %[off_epi]]\n"  /* r11 = jit->epilogue_addr (code|1) */
        "add    r10, r1, %[off_pcoff]\n"  /* r10 = &jit->pc_off[0] */
        "bx     r12\n"                    /* enter JIT block! */
        :
        : [off_sreg]  "i" (offsetof(ArduboyCPU, sreg)),
          [off_sp]    "i" (offsetof(ArduboyCPU, sp)),
          [off_flash] "i" (offsetof(ArduboyCPU, flash)),
          [off_epi]   "i" (offsetof(AvrJitState, epilogue_addr)),
          [off_pcoff] "i" (offsetof(AvrJitState, pc_off))
    );
}

void avr_jit_run(ArduboyCPU *cpu, AvrJitState *jit, uint32_t max_cycles) {
    uint16_t idle_pcs[4] = {0xFFFFu, 0xFFFFu, 0xFFFFu, 0xFFFFu};
    uint8_t idle_idx = 0;
    uint32_t last_io_writes = cpu->io_write_count;
    uint8_t same_pc_hits = 0;

    while (max_cycles > 0) {
        uint16_t pc = cpu->pc & 0x3FFFu;
        uint16_t off = jit->pc_off[pc];
        if (off == 0xFFFFu) {
            off = (uint16_t)avr_jit_compile_block(jit, cpu->flash, cpu->flash_size, pc);
        }

        uint32_t slice = cpu->next_event_cyc;
        if (slice > max_cycles) slice = max_cycles;
        uint32_t cyc = 0;
        uint32_t entry = jit->epilogue_addr + ((uint32_t)off << 1);
        uint32_t ret = jit_enter(cpu, jit, slice, &cyc, entry);

        uint16_t next_pc = (uint16_t)(ret & 0x3FFFu);
        cpu->pc = next_pc;

        if ((ret & 0xC000u) == 0x8000u) {
            /* SLEEP: fast-forward to next timer event */
            uint32_t jump = (cpu->next_event_cyc > cyc) ? (cpu->next_event_cyc - cyc) : 1u;
            if (jump > max_cycles) jump = max_cycles;
            uint32_t consumed = cyc + jump + cpu->extra_cyc;
            cpu->extra_cyc = 0;
            if (consumed >= max_cycles) max_cycles = 0; else max_cycles -= consumed;
            arduboy_tick(cpu, consumed);
            continue;
        } else if ((ret & 0xC000u) == 0xC000u) {
            /* Rare opcode (MULS/FMUL*): execute 1 step via interpreter */
            uint32_t consumed = cyc + cpu->extra_cyc;
            cpu->extra_cyc = 0;
            if (consumed >= max_cycles) max_cycles = 0; else max_cycles -= consumed;
            if (consumed > 0) arduboy_tick(cpu, consumed);
            if (max_cycles > 0) {
                avr_interp_run(cpu, 2u);
                if (max_cycles >= 2u) max_cycles -= 2u; else max_cycles = 0;
            }
            continue;
        }

        uint32_t consumed = cyc + cpu->extra_cyc;
        cpu->extra_cyc = 0;
        if (consumed == 0 && !(ret & 0x4000u)) continue; /* Just hit uncompiled target -> compile & continue! */

        if (consumed >= max_cycles) max_cycles = 0; else max_cycles -= consumed;
        uint8_t sreg_before = cpu->sreg;
        uint8_t irq = arduboy_tick(cpu, consumed);

        if (cpu->io_write_count != last_io_writes) {
            last_io_writes = cpu->io_write_count;
            idle_pcs[0] = next_pc; idle_pcs[1] = idle_pcs[2] = idle_pcs[3] = 0xFFFFu;
            idle_idx = 1;
            same_pc_hits = 0;
        } else if (max_cycles > 0 && !(ret & 0x4000u)) {
            int in_idle = (next_pc == idle_pcs[0] || next_pc == idle_pcs[1] ||
                           next_pc == idle_pcs[2] || next_pc == idle_pcs[3]);
            /* Also detect Arduino delay()/micros() busy-wait polling TCNT0 (IN Rd, 0x26 = 0xB406) */
            if (!in_idle) {
                for (int d = -6; d <= 6; d++) {
                    uint16_t w = rd_word(cpu->flash, cpu->flash_size, (uint16_t)((next_pc + d) & 0x3FFFu));
                    if ((w & 0xFE0Fu) == 0xB406u) { in_idle = 1; break; }
                }
            }
            if (in_idle && (sreg_before & SREG_I)) {
                if (same_pc_hits < 255u) same_pc_hits++;
                if (same_pc_hits >= 2u) {
                    if (!irq) {
                        uint32_t jump = cpu->next_event_cyc;
                        if (jump > max_cycles) jump = max_cycles;
                        if (jump >= max_cycles) max_cycles = 0; else max_cycles -= jump;
                        irq = arduboy_tick(cpu, jump);
                    }
                    if (irq && cpu->next_event_cyc > 384u) cpu->next_event_cyc = 384u;
                }
            } else if (!in_idle) {
                idle_pcs[idle_idx++ & 3u] = next_pc;
                same_pc_hits = 0;
            }
        }
    }
}
#else
void avr_jit_run(ArduboyCPU *cpu, AvrJitState *jit, uint32_t max_cycles) {
    (void)jit;
    avr_interp_run(cpu, max_cycles);
}
#endif
