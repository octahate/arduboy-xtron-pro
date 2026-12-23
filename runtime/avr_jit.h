#pragma once

#include "arduboy_rt.h"

#ifdef __cplusplus
extern "C" {
#endif

/* 96 KB executable Thumb-2 code cache + 32 KB O(1) PC->offset map (128 KB total) */
#define JIT_CODE_HALFWORDS (49152u) /* 96 KB */
#define JIT_PC_SLOTS       (16384u) /* 32 KB */

#define JIT_MAX_PATCHES    (1536u)

typedef struct {
    uint16_t patch_hw; /* Halfword offset of movw+b.w site in code[] */
    uint16_t tgt_pc;   /* AVR word PC this site jumps to */
} JitPatchEntry;

typedef struct {
    uint32_t epilogue_addr;        /* Offset 0: Thumb address of shared exit epilogue (code[0] | 1) */
    uint32_t pos;                  /* Offset 4: Next free halfword in code[] */
    uint32_t flushes;              /* Offset 8 */
    uint32_t compiled_blocks;      /* Offset 12 */
    uint8_t  lut_add[16];          /* Offset 16: APSR[31:28] -> AVR SREG for ADD (r10 - 32) */
    uint8_t  lut_sub[16];          /* Offset 32: APSR[31:28] -> AVR SREG for SUB (r10 - 16) */
    uint16_t pc_off[JIT_PC_SLOTS]; /* Offset 48: Halfword offset into code[], 0xFFFF = uncompiled */
    uint16_t code[JIT_CODE_HALFWORDS];
    uint32_t stub_mem_read;        /* Halfword offset of shared mem_read(r1->r0) stub */
    uint32_t stub_mem_write;       /* Halfword offset of shared mem_write(r1,r2) stub */
    uint32_t stub_mem_read16;      /* Halfword offset of shared mem_read16(r1->r0) stub */
    uint32_t stub_mem_write16;     /* Halfword offset of shared mem_write16(r1,r2) stub */
    uint32_t stub_set_zn_s;        /* Halfword offset of shared set_zn_s(r0) stub */
    uint32_t stub_chain_r0_chk;    /* Halfword offset of shared chain_r0(check_slice=1) stub */
    uint32_t stub_chain_r0_nochk;  /* Halfword offset of shared chain_r0(check_slice=0) stub */
    uint32_t stub_inc;             /* Native Thumb-1 INC(r0) -> r0, updates r5 */
    uint32_t stub_dec;             /* Native Thumb-1 DEC(r0) -> r0, updates r5 */
    uint32_t stub_lsr;             /* Native Thumb-1 LSR(r0) -> r0, updates r5 */
    uint32_t stub_asr;             /* Native Thumb-1 ASR(r0) -> r0, updates r5 */
    uint32_t stub_ror;             /* Native Thumb-1 ROR(r0) -> r0, updates r5 */
    uint32_t stub_add0;            /* Native Thumb-2 ADD(r0,r1) -> r0, updates r5 (12 cyc!) */
    uint32_t stub_add1;            /* Native Thumb-2 ADC(r0,r1) -> r0, updates r5 (15 cyc!) */
    uint32_t stub_sub0;            /* Native Thumb-2 SUB(r0,r1) -> r0, updates r5 (12 cyc!) */
    uint32_t stub_sub1;            /* Native Thumb-2 SBC/CPC(r0,r1) -> r0, updates r5 (16 cyc!) */
    uint32_t stub_adiw;            /* Native Thumb-2 ADIW(r0,r1) -> r0, updates r5 (12 cyc!) */
    uint32_t stub_sbiw;            /* Native Thumb-2 SBIW(r0,r1) -> r0, updates r5 (12 cyc!) */
    uint32_t num_patches;
    JitPatchEntry patches[JIT_MAX_PATCHES];
} AvrJitState;

void avr_jit_init(AvrJitState *jit);
void avr_jit_flush(AvrJitState *jit);
void avr_jit_run(ArduboyCPU *cpu, AvrJitState *jit, uint32_t max_cycles);

/* Expose single-block compiler for host-side Thumb-2 disassembly verification */
uint32_t avr_jit_compile_block(AvrJitState *jit, const uint8_t *flash, uint32_t flash_size, uint16_t start_pc);

#ifdef __cplusplus
}
#endif
