#include "avr_interp.h"
#include "avr_ops.h"

static inline uint16_t fetch_word(const uint16_t *flash16, uint32_t max_words, uint16_t waddr) {
    uint32_t idx = (uint32_t)waddr & 0x3FFFu;
    return (idx < max_words) ? flash16[idx] : 0xFFFFu;
}

static inline int is_32bit_op(uint16_t op) {
    return ((op & 0xFC0Fu) == 0x9000u) || ((op & 0xFE0Cu) == 0x940Cu);
}

static inline int16_t sext7(uint16_t v) {
    return (v & 0x40u) ? (int16_t)(v | 0xFF80u) : (int16_t)v;
}

static inline int16_t sext12(uint16_t v) {
    return (v & 0x800u) ? (int16_t)(v | 0xF000u) : (int16_t)v;
}

void avr_interp_run(ArduboyCPU *cpu, uint32_t max_cycles) {
    uint8_t * const r = cpu->r;
    uint8_t sreg = cpu->sreg;
    uint16_t sp = cpu->sp;
    uint16_t pc = cpu->pc;
    const uint8_t * const flash = cpu->flash;
    const uint16_t * const flash16 = (const uint16_t *)flash;
    const uint32_t flash_size = cpu->flash_size;
    const uint32_t max_words = flash_size >> 1;

    uint32_t cyc = 0;
    uint8_t sei_pending = 0;
    uint16_t idle_pcs[4] = {0xFFFFu, 0xFFFFu, 0xFFFFu, 0xFFFFu};
    uint8_t idle_idx = 0;
    uint32_t last_io_writes = cpu->io_write_count;
    uint8_t same_pc_hits = 0;

    while (max_cycles > 0) {
        uint16_t op = fetch_word(flash16, max_words, pc);
        pc = (uint16_t)((pc + 1u) & 0x3FFFu);
        uint32_t next_ev = cpu->next_event_cyc;

        switch (op >> 12) {
            case 0x0: {
                if (op == 0x0000u) {
                    cyc += 1u;
                } else if ((op & 0xFF00u) == 0x0100u) { /* MOVW */
                    uint8_t d = (uint8_t)(((op >> 4) & 0xFu) << 1);
                    uint8_t rr = (uint8_t)((op & 0xFu) << 1);
                    r[d] = r[rr]; r[d + 1u] = r[rr + 1u];
                    cyc += 1u;
                } else if ((op & 0xFF00u) == 0x0200u) { /* MULS */
                    OP_MULS(16u + ((op >> 4) & 0xFu), 16u + (op & 0xFu));
                    cyc += 2u;
                } else if ((op & 0xFF00u) == 0x0300u) { /* MULSU / FMUL* */
                    uint8_t d = (uint8_t)(16u + ((op >> 4) & 7u));
                    uint8_t rr = (uint8_t)(16u + (op & 7u));
                    uint8_t sub = (uint8_t)(((op >> 6) & 2u) | ((op >> 3) & 1u));
                    if (sub == 0u)      { OP_MULSU(d, rr); }
                    else if (sub == 1u) { OP_FMUL(d, rr); }
                    else if (sub == 2u) { OP_FMULS(d, rr); }
                    else                { OP_FMULSU(d, rr); }
                    cyc += 2u;
                } else {
                    uint8_t d = (uint8_t)((op >> 4) & 0x1Fu);
                    uint8_t rr = (uint8_t)(((op & 0x200u) >> 5) | (op & 0xFu));
                    uint16_t grp = op & 0xFC00u;
                    if (grp == 0x0400u)      { OP_CPC(r[d], r[rr]); }
                    else if (grp == 0x0800u) { r[d] = OP_SBC(r[d], r[rr]); }
                    else                     { r[d] = OP_ADD(r[d], r[rr]); }
                    cyc += 1u;
                }
                break;
            }

            case 0x1: {
                uint8_t d = (uint8_t)((op >> 4) & 0x1Fu);
                uint8_t rr = (uint8_t)(((op & 0x200u) >> 5) | (op & 0xFu));
                uint16_t grp = op & 0xFC00u;
                if (grp == 0x1000u) { /* CPSE */
                    cyc += 1u;
                    if (r[d] == r[rr]) {
                        uint16_t nop2 = fetch_word(flash16, max_words, pc);
                        uint16_t sz = is_32bit_op(nop2) ? 2u : 1u;
                        pc = (uint16_t)((pc + sz) & 0x3FFFu);
                        cyc += sz;
                    }
                } else if (grp == 0x1400u) {
                    OP_CP(r[d], r[rr]); cyc += 1u;
                } else if (grp == 0x1800u) {
                    r[d] = OP_SUB(r[d], r[rr]); cyc += 1u;
                } else {
                    r[d] = OP_ADC(r[d], r[rr]); cyc += 1u;
                }
                break;
            }

            case 0x2: {
                uint8_t d = (uint8_t)((op >> 4) & 0x1Fu);
                uint8_t rr = (uint8_t)(((op & 0x200u) >> 5) | (op & 0xFu));
                uint16_t grp = op & 0xFC00u;
                if (grp == 0x2000u)      { r[d] = OP_LOGIC(r[d] & r[rr]); }
                else if (grp == 0x2400u) {
                    if (d == rr) { r[d] = 0u; SREG_LOGIC_ZERO(); }
                    else         { r[d] = OP_LOGIC(r[d] ^ r[rr]); }
                } else if (grp == 0x2800u) { r[d] = OP_LOGIC(r[d] | r[rr]); }
                else                     { r[d] = r[rr]; }
                cyc += 1u;
                break;
            }

            case 0x3: { /* CPI */
                uint8_t d = (uint8_t)(16u + ((op >> 4) & 0xFu));
                uint8_t k = (uint8_t)(((op & 0x0F00u) >> 4) | (op & 0xFu));
                OP_CP(r[d], k);
                cyc += 1u;
                break;
            }

            case 0x4: { /* SBCI */
                uint8_t d = (uint8_t)(16u + ((op >> 4) & 0xFu));
                uint8_t k = (uint8_t)(((op & 0x0F00u) >> 4) | (op & 0xFu));
                r[d] = OP_SBC(r[d], k);
                cyc += 1u;
                break;
            }

            case 0x5: { /* SUBI */
                uint8_t d = (uint8_t)(16u + ((op >> 4) & 0xFu));
                uint8_t k = (uint8_t)(((op & 0x0F00u) >> 4) | (op & 0xFu));
                r[d] = OP_SUB(r[d], k);
                cyc += 1u;
                break;
            }

            case 0x6: { /* ORI */
                uint8_t d = (uint8_t)(16u + ((op >> 4) & 0xFu));
                uint8_t k = (uint8_t)(((op & 0x0F00u) >> 4) | (op & 0xFu));
                r[d] = OP_LOGIC(r[d] | k);
                cyc += 1u;
                break;
            }

            case 0x7: { /* ANDI */
                uint8_t d = (uint8_t)(16u + ((op >> 4) & 0xFu));
                uint8_t k = (uint8_t)(((op & 0x0F00u) >> 4) | (op & 0xFu));
                r[d] = OP_LOGIC(r[d] & k);
                cyc += 1u;
                break;
            }

            case 0x8:
            case 0xA: { /* LDD / STD (Y or Z + q) */
                uint8_t q = (uint8_t)(((op & 0x2000u) >> 8) | ((op & 0x0C00u) >> 7) | (op & 7u));
                uint8_t d = (uint8_t)((op >> 4) & 0x1Fu);
                uint16_t base = (op & 0x0008u) ? REG_Y() : REG_Z();
                uint16_t addr = (uint16_t)(base + q);
                if (op & 0x0200u) { MEM_WRITE(addr, r[d]); }
                else              { r[d] = MEM_READ(addr); }
                cyc += 2u;
                break;
            }

            case 0x9: {
                if ((op & 0xFE0Fu) == 0x9000u) { /* LDS */
                    uint16_t addr = fetch_word(flash16, max_words, pc);
                    pc = (uint16_t)((pc + 1u) & 0x3FFFu);
                    r[(op >> 4) & 0x1Fu] = MEM_READ(addr);
                    cyc += 2u;
                } else if ((op & 0xFE0Fu) == 0x9200u) { /* STS */
                    uint16_t addr = fetch_word(flash16, max_words, pc);
                    pc = (uint16_t)((pc + 1u) & 0x3FFFu);
                    MEM_WRITE(addr, r[(op >> 4) & 0x1Fu]);
                    cyc += 2u;
                } else if ((op & 0xFE00u) == 0x9000u) { /* LD / LPM / POP */
                    uint8_t d = (uint8_t)((op >> 4) & 0x1Fu);
                    uint8_t sub = (uint8_t)(op & 0xFu);
                    cyc += 2u;
                    switch (sub) {
                        case 0x1: { uint16_t a = REG_Z(); r[d] = MEM_READ(a); SET_Z(a + 1u); break; }
                        case 0x2: { uint16_t a = (uint16_t)(REG_Z() - 1u); SET_Z(a); r[d] = MEM_READ(a); break; }
                        case 0x4: case 0x6: { r[d] = FLASH_READ(REG_Z()); cyc += 1u; break; }
                        case 0x5: case 0x7: { uint16_t a = REG_Z(); r[d] = FLASH_READ(a); SET_Z(a + 1u); cyc += 1u; break; }
                        case 0x9: { uint16_t a = REG_Y(); r[d] = MEM_READ(a); SET_Y(a + 1u); break; }
                        case 0xA: { uint16_t a = (uint16_t)(REG_Y() - 1u); SET_Y(a); r[d] = MEM_READ(a); break; }
                        case 0xC: { r[d] = MEM_READ(REG_X()); break; }
                        case 0xD: { uint16_t a = REG_X(); r[d] = MEM_READ(a); SET_X(a + 1u); break; }
                        case 0xE: { uint16_t a = (uint16_t)(REG_X() - 1u); SET_X(a); r[d] = MEM_READ(a); break; }
                        case 0xF: { r[d] = POP8(); break; }
                        default: break;
                    }
                } else if ((op & 0xFE00u) == 0x9200u) { /* ST / PUSH */
                    uint8_t d = (uint8_t)((op >> 4) & 0x1Fu);
                    uint8_t sub = (uint8_t)(op & 0xFu);
                    cyc += 2u;
                    switch (sub) {
                        case 0x1: { uint16_t a = REG_Z(); MEM_WRITE(a, r[d]); SET_Z(a + 1u); break; }
                        case 0x2: { uint16_t a = (uint16_t)(REG_Z() - 1u); SET_Z(a); MEM_WRITE(a, r[d]); break; }
                        case 0x9: { uint16_t a = REG_Y(); MEM_WRITE(a, r[d]); SET_Y(a + 1u); break; }
                        case 0xA: { uint16_t a = (uint16_t)(REG_Y() - 1u); SET_Y(a); MEM_WRITE(a, r[d]); break; }
                        case 0xC: { MEM_WRITE(REG_X(), r[d]); break; }
                        case 0xD: { uint16_t a = REG_X(); MEM_WRITE(a, r[d]); SET_X(a + 1u); break; }
                        case 0xE: { uint16_t a = (uint16_t)(REG_X() - 1u); SET_X(a); MEM_WRITE(a, r[d]); break; }
                        case 0xF: { PUSH8(r[d]); break; }
                        default: break;
                    }
                } else if ((op & 0xFE00u) == 0x9400u) {
                    uint8_t sub = (uint8_t)(op & 0xFu);
                    uint8_t d = (uint8_t)((op >> 4) & 0x1Fu);
                    if (sub == 0x0u)      { r[d] = OP_COM(r[d]); cyc += 1u; }
                    else if (sub == 0x1u) { r[d] = OP_NEG(r[d]); cyc += 1u; }
                    else if (sub == 0x2u) { r[d] = (uint8_t)((r[d] >> 4) | (r[d] << 4)); cyc += 1u; }
                    else if (sub == 0x3u) { r[d] = OP_INC(r[d]); cyc += 1u; }
                    else if (sub == 0x5u) { r[d] = OP_ASR(r[d]); cyc += 1u; }
                    else if (sub == 0x6u) { r[d] = OP_LSR(r[d]); cyc += 1u; }
                    else if (sub == 0x7u) { r[d] = OP_ROR(r[d]); cyc += 1u; }
                    else if (sub == 0xAu) { r[d] = OP_DEC(r[d]); cyc += 1u; }
                    else if ((op & 0xFF8Fu) == 0x9408u) { /* BSET */
                        uint8_t s = (uint8_t)((op >> 4) & 7u);
                        sreg |= (uint8_t)(1u << s);
                        if (s == 7u) sei_pending = 1u;
                        cyc += 1u;
                    } else if ((op & 0xFF8Fu) == 0x9488u) { /* BCLR */
                        uint8_t s = (uint8_t)((op >> 4) & 7u);
                        sreg &= (uint8_t)~(1u << s);
                        cyc += 1u;
                    } else if (op == 0x9508u) { /* RET */
                        pc = POP16(); cyc += 4u;
                    } else if (op == 0x9518u) { /* RETI */
                        sreg |= SREG_I; pc = POP16(); cyc += 4u;
                    } else if (op == 0x9588u) { /* SLEEP */
                        cyc += 1u;
                        cpu->sreg = sreg; cpu->sp = sp; cpu->pc = pc;
                        uint32_t jump = (cpu->next_event_cyc > cyc) ? (cpu->next_event_cyc - cyc) : 1u;
                        if (jump > max_cycles) jump = max_cycles;
                        uint32_t consumed = cyc + jump;
                        cyc = 0;
                        if (consumed >= max_cycles) max_cycles = 0; else max_cycles -= consumed;
                        arduboy_tick(cpu, consumed);
                        sreg = cpu->sreg; sp = cpu->sp; pc = cpu->pc;
                        continue;
                    } else if (op == 0x95C8u || op == 0x95D8u) { /* LPM/ELPM R0, Z */
                        r[0] = FLASH_READ(REG_Z()); cyc += 3u;
                    } else if (op == 0x9409u) { /* IJMP */
                        pc = REG_Z(); cyc += 2u;
                    } else if (op == 0x9509u) { /* ICALL */
                        PUSH16(pc); pc = REG_Z(); cyc += 3u;
                    } else if ((op & 0xFE0Eu) == 0x940Cu) { /* JMP */
                        uint16_t op2 = fetch_word(flash16, max_words, pc);
                        pc = (uint16_t)(op2 & 0x3FFFu);
                        cyc += 3u;
                    } else if ((op & 0xFE0Eu) == 0x940Eu) { /* CALL */
                        uint16_t op2 = fetch_word(flash16, max_words, pc);
                        PUSH16((uint16_t)((pc + 1u) & 0x3FFFu));
                        pc = (uint16_t)(op2 & 0x3FFFu);
                        cyc += 4u;
                    } else {
                        cyc += 1u; /* WDR / BREAK / SPM */
                    }
                } else if ((op & 0xFF00u) == 0x9600u) { /* ADIW */
                    uint8_t d = (uint8_t)(24u + (((op >> 4) & 3u) << 1));
                    uint8_t k = (uint8_t)(((op & 0xC0u) >> 2) | (op & 0xFu));
                    OP_ADIW(d, k); cyc += 2u;
                } else if ((op & 0xFF00u) == 0x9700u) { /* SBIW */
                    uint8_t d = (uint8_t)(24u + (((op >> 4) & 3u) << 1));
                    uint8_t k = (uint8_t)(((op & 0xC0u) >> 2) | (op & 0xFu));
                    OP_SBIW(d, k); cyc += 2u;
                } else if ((op & 0xFF00u) == 0x9800u) { /* CBI */
                    uint8_t a = (uint8_t)((op >> 3) & 0x1Fu);
                    uint8_t b = (uint8_t)(op & 7u);
                    IO_WRITE(a, IO_READ(a) & ~(1u << b)); cyc += 2u;
                } else if ((op & 0xFF00u) == 0x9900u) { /* SBIC */
                    uint8_t a = (uint8_t)((op >> 3) & 0x1Fu);
                    uint8_t b = (uint8_t)(op & 7u);
                    cyc += 1u;
                    if (!(IO_READ(a) & (1u << b))) {
                        uint16_t nop2 = fetch_word(flash16, max_words, pc);
                        uint16_t sz = is_32bit_op(nop2) ? 2u : 1u;
                        pc = (uint16_t)((pc + sz) & 0x3FFFu);
                        cyc += sz;
                    }
                } else if ((op & 0xFF00u) == 0x9A00u) { /* SBI */
                    uint8_t a = (uint8_t)((op >> 3) & 0x1Fu);
                    uint8_t b = (uint8_t)(op & 7u);
                    IO_WRITE(a, IO_READ(a) | (1u << b)); cyc += 2u;
                } else if ((op & 0xFF00u) == 0x9B00u) { /* SBIS */
                    uint8_t a = (uint8_t)((op >> 3) & 0x1Fu);
                    uint8_t b = (uint8_t)(op & 7u);
                    cyc += 1u;
                    if (IO_READ(a) & (1u << b)) {
                        uint16_t nop2 = fetch_word(flash16, max_words, pc);
                        uint16_t sz = is_32bit_op(nop2) ? 2u : 1u;
                        pc = (uint16_t)((pc + sz) & 0x3FFFu);
                        cyc += sz;
                    }
                } else { /* MUL */
                    uint8_t d = (uint8_t)((op >> 4) & 0x1Fu);
                    uint8_t rr = (uint8_t)(((op & 0x200u) >> 5) | (op & 0xFu));
                    OP_MUL(d, rr); cyc += 2u;
                }
                break;
            }

            case 0xB: { /* IN / OUT */
                uint8_t d = (uint8_t)((op >> 4) & 0x1Fu);
                uint8_t a = (uint8_t)(((op & 0x0600u) >> 5) | (op & 0xFu));
                if (op & 0x0800u) { IO_WRITE(a, r[d]); }
                else              { r[d] = IO_READ(a); }
                cyc += 1u;
                break;
            }

            case 0xC: { /* RJMP */
                pc = (uint16_t)((pc + sext12(op & 0x0FFFu)) & 0x3FFFu);
                cyc += 2u;
                break;
            }

            case 0xD: { /* RCALL */
                PUSH16(pc);
                pc = (uint16_t)((pc + sext12(op & 0x0FFFu)) & 0x3FFFu);
                cyc += 3u;
                break;
            }

            case 0xE: { /* LDI */
                uint8_t d = (uint8_t)(16u + ((op >> 4) & 0xFu));
                uint8_t k = (uint8_t)(((op & 0x0F00u) >> 4) | (op & 0xFu));
                r[d] = k;
                cyc += 1u;
                break;
            }

            case 0xF: { /* BRBS / BRBC / BLD / BST / SBRC / SBRS */
                if ((op & 0xFC00u) == 0xF000u) { /* BRBS */
                    cyc += 1u;
                    if (sreg & (1u << (op & 7u))) {
                        pc = (uint16_t)((pc + sext7((op >> 3) & 0x7Fu)) & 0x3FFFu);
                        cyc += 1u;
                    }
                } else if ((op & 0xFC00u) == 0xF400u) { /* BRBC */
                    cyc += 1u;
                    if (!(sreg & (1u << (op & 7u)))) {
                        pc = (uint16_t)((pc + sext7((op >> 3) & 0x7Fu)) & 0x3FFFu);
                        cyc += 1u;
                    }
                } else if ((op & 0xFE08u) == 0xF800u) { /* BLD */
                    uint8_t d = (uint8_t)((op >> 4) & 0x1Fu);
                    uint8_t b = (uint8_t)(op & 7u);
                    if (sreg & SREG_T) r[d] |= (uint8_t)(1u << b);
                    else               r[d] &= (uint8_t)~(1u << b);
                    cyc += 1u;
                } else if ((op & 0xFE08u) == 0xFA00u) { /* BST */
                    uint8_t d = (uint8_t)((op >> 4) & 0x1Fu);
                    uint8_t b = (uint8_t)(op & 7u);
                    if (r[d] & (1u << b)) sreg |= SREG_T;
                    else                  sreg &= (uint8_t)~SREG_T;
                    cyc += 1u;
                } else if ((op & 0xFE08u) == 0xFC00u) { /* SBRC */
                    uint8_t rr = (uint8_t)((op >> 4) & 0x1Fu);
                    uint8_t b = (uint8_t)(op & 7u);
                    cyc += 1u;
                    if (!(r[rr] & (1u << b))) {
                        uint16_t nop2 = fetch_word(flash16, max_words, pc);
                        uint16_t sz = is_32bit_op(nop2) ? 2u : 1u;
                        pc = (uint16_t)((pc + sz) & 0x3FFFu);
                        cyc += sz;
                    }
                } else if ((op & 0xFE08u) == 0xFE00u) { /* SBRS */
                    uint8_t rr = (uint8_t)((op >> 4) & 0x1Fu);
                    uint8_t b = (uint8_t)(op & 7u);
                    cyc += 1u;
                    if (r[rr] & (1u << b)) {
                        uint16_t nop2 = fetch_word(flash16, max_words, pc);
                        uint16_t sz = is_32bit_op(nop2) ? 2u : 1u;
                        pc = (uint16_t)((pc + sz) & 0x3FFFu);
                        cyc += sz;
                    }
                } else {
                    cyc += 1u;
                }
                break;
            }
        }

        if (__builtin_expect(cyc >= next_ev || cyc >= max_cycles || sei_pending, 0)) {
            sei_pending = 0;
            cpu->sreg = sreg; cpu->sp = sp; cpu->pc = pc;
            uint32_t consumed = cyc + cpu->extra_cyc;
            cpu->extra_cyc = 0;
            cyc = 0;
            if (consumed >= max_cycles) max_cycles = 0; else max_cycles -= consumed;
            uint8_t irq = arduboy_tick(cpu, consumed);
            if (cpu->io_write_count != last_io_writes) {
                last_io_writes = cpu->io_write_count;
                idle_pcs[0] = pc; idle_pcs[1] = idle_pcs[2] = idle_pcs[3] = 0xFFFFu;
                idle_idx = 1;
                same_pc_hits = 0;
            } else if (max_cycles > 0 && (sreg & SREG_I)) {
                if (pc == idle_pcs[0] || pc == idle_pcs[1] || pc == idle_pcs[2] || pc == idle_pcs[3]) {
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
                } else {
                    idle_pcs[idle_idx++ & 3u] = pc;
                    same_pc_hits = 0;
                }
            }
            sreg = cpu->sreg; sp = cpu->sp; pc = cpu->pc;
        }
    }

    cpu->sreg = sreg;
    cpu->sp = sp;
    cpu->pc = pc;
}
