#pragma once

#include "arduboy_rt.h"

/* Pointer register helpers */
#define REG_X() ((uint16_t)(r[26] | ((uint16_t)r[27] << 8)))
#define REG_Y() ((uint16_t)(r[28] | ((uint16_t)r[29] << 8)))
#define REG_Z() ((uint16_t)(r[30] | ((uint16_t)r[31] << 8)))

#define SET_X(v) do { uint16_t _v = (uint16_t)(v); r[26] = (uint8_t)_v; r[27] = (uint8_t)(_v >> 8); } while (0)
#define SET_Y(v) do { uint16_t _v = (uint16_t)(v); r[28] = (uint8_t)_v; r[29] = (uint8_t)(_v >> 8); } while (0)
#define SET_Z(v) do { uint16_t _v = (uint16_t)(v); r[30] = (uint8_t)_v; r[31] = (uint8_t)(_v >> 8); } while (0)

/* Fast SRAM/IO/Flash access — always inline SRAM path, never take &sreg or &sp! */
#define FLASH_READ(addr) (((uint32_t)(addr) < flash_size) ? flash[(uint32_t)(addr)] : 0xFFu)

#define MEM_READ(addr) (__extension__({ \
    uint16_t _a = (uint16_t)(addr); \
    uint8_t _v; \
    if (__builtin_expect((_a >= 0x0100u && _a < AVR_DATA_SIZE) || _a < 0x0020u, 1)) { \
        _v = cpu->mem[_a]; \
    } else { \
        cpu->sreg = sreg; cpu->sp = sp; \
        _v = arduboy_mem_read(cpu, _a); \
    } \
    _v; \
}))

#define MEM_WRITE(addr, val) do { \
    uint16_t _a = (uint16_t)(addr); \
    uint8_t _v = (uint8_t)(val); \
    if (__builtin_expect((_a >= 0x0100u && _a < AVR_DATA_SIZE) || _a < 0x0020u, 1)) { \
        cpu->mem[_a] = _v; \
    } else { \
        cpu->sreg = sreg; cpu->sp = sp; \
        arduboy_mem_write(cpu, _a, _v); \
        sreg = cpu->sreg; sp = cpu->sp; \
    } \
} while (0)

#define IO_READ(a) (__extension__({ \
    uint8_t _io = (uint8_t)(a); \
    uint8_t _v; \
    if (_io == 0x3Fu) _v = sreg; \
    else if (_io == 0x3Du) _v = (uint8_t)(sp & 0xFFu); \
    else if (_io == 0x3Eu) _v = (uint8_t)(sp >> 8); \
    else { cpu->sreg = sreg; cpu->sp = sp; _v = arduboy_io_read(cpu, _io); } \
    _v; \
}))

#define IO_WRITE(a, val) do { \
    uint8_t _io = (uint8_t)(a); \
    uint8_t _v = (uint8_t)(val); \
    if (_io == 0x3Fu) sreg = _v; \
    else if (_io == 0x3Du) sp = (uint16_t)((sp & 0xFF00u) | _v); \
    else if (_io == 0x3Eu) sp = (uint16_t)((sp & 0x00FFu) | ((uint16_t)_v << 8)); \
    else { cpu->sreg = sreg; cpu->sp = sp; arduboy_io_write(cpu, _io, _v); sreg = cpu->sreg; sp = cpu->sp; } \
} while (0)

/* Stack operations (ATmega32U4: post-decrement on push, pre-increment on pop) */
#define PUSH8(v) do { \
    if (__builtin_expect(sp < AVR_DATA_SIZE, 1)) cpu->mem[sp] = (uint8_t)(v); \
    sp--; \
} while (0)

#define POP8() (__extension__({ \
    sp++; \
    (__builtin_expect(sp < AVR_DATA_SIZE, 1)) ? cpu->mem[sp] : 0u; \
}))

#define PUSH16(v) do { \
    uint16_t _pv = (uint16_t)(v); \
    PUSH8(_pv & 0xFFu); \
    PUSH8(_pv >> 8); \
} while (0)

#define POP16() (__extension__({ \
    uint8_t _hi = POP8(); \
    uint8_t _lo = POP8(); \
    (uint16_t)(((uint16_t)_hi << 8) | _lo); \
}))

/* SREG flag helpers */
static inline uint8_t _set_zn_s(uint8_t sreg, uint8_t res) {
    sreg &= (uint8_t)~(SREG_Z | SREG_N | SREG_V | SREG_S);
    if (res == 0) sreg |= SREG_Z;
    if (res & 0x80u) sreg |= (SREG_N | SREG_S);
    return sreg;
}

#define SREG_LOGIC_ZERO() do { \
    sreg = (uint8_t)((sreg & ~(SREG_N | SREG_V | SREG_S)) | SREG_Z); \
} while (0)

#define OP_LOGIC(expr) (__extension__({ \
    uint8_t _res = (uint8_t)(expr); \
    sreg = _set_zn_s(sreg, _res); \
    _res; \
}))

#define _UNPACK_OP(call) (__extension__({ uint16_t _p = (call); sreg = (uint8_t)(_p >> 8); (uint8_t)_p; }))

#define OP_ADD(a, b)  _UNPACK_OP(avr_op_add((a), (b), sreg, 0u))
#define OP_ADC(a, b)  _UNPACK_OP(avr_op_add((a), (b), sreg, 1u))
#define OP_SUB(a, b)  _UNPACK_OP(avr_op_sub((a), (b), sreg, 0u))
#define OP_SBC(a, b)  _UNPACK_OP(avr_op_sub((a), (b), sreg, 1u))
#define OP_CP(a, b)   ((void)_UNPACK_OP(avr_op_sub((a), (b), sreg, 0u)))
#define OP_CPC(a, b)  ((void)_UNPACK_OP(avr_op_sub((a), (b), sreg, 1u)))

#define OP_COM(a) (__extension__({ \
    uint8_t _res = (uint8_t)(0xFFu - (a)); \
    sreg = (uint8_t)(_set_zn_s(sreg, _res) | SREG_C); \
    _res; \
}))

#define OP_NEG(a)     _UNPACK_OP(avr_op_sub(0u, (a), sreg, 0u))
#define OP_INC(a)     _UNPACK_OP(avr_op_inc((a), sreg))
#define OP_DEC(a)     _UNPACK_OP(avr_op_dec((a), sreg))
#define OP_LSR(a)     _UNPACK_OP(avr_op_lsr((a), sreg))
#define OP_ASR(a)     _UNPACK_OP(avr_op_asr((a), sreg))
#define OP_ROR(a)     _UNPACK_OP(avr_op_ror((a), sreg))
#define OP_ADIW(d, k) do { sreg = avr_op_adiw(r, (d), (k), sreg); } while (0)
#define OP_SBIW(d, k) do { sreg = avr_op_sbiw(r, (d), (k), sreg); } while (0)

#define OP_MUL(d, rr) do { \
    uint16_t _p = (uint16_t)r[(d)] * (uint16_t)r[(rr)]; \
    r[0] = (uint8_t)_p; r[1] = (uint8_t)(_p >> 8); \
    sreg &= (uint8_t)~(SREG_C | SREG_Z); \
    if (_p & 0x8000u) sreg |= SREG_C; \
    if (_p == 0) sreg |= SREG_Z; \
} while (0)

#define OP_MULS(d, rr) do { \
    uint16_t _p = (uint16_t)((int16_t)(int8_t)r[(d)] * (int16_t)(int8_t)r[(rr)]); \
    r[0] = (uint8_t)_p; r[1] = (uint8_t)(_p >> 8); \
    sreg &= (uint8_t)~(SREG_C | SREG_Z); \
    if (_p & 0x8000u) sreg |= SREG_C; \
    if (_p == 0) sreg |= SREG_Z; \
} while (0)

#define OP_MULSU(d, rr) do { \
    uint16_t _p = (uint16_t)((int16_t)(int8_t)r[(d)] * (int16_t)(uint16_t)r[(rr)]); \
    r[0] = (uint8_t)_p; r[1] = (uint8_t)(_p >> 8); \
    sreg &= (uint8_t)~(SREG_C | SREG_Z); \
    if (_p & 0x8000u) sreg |= SREG_C; \
    if (_p == 0) sreg |= SREG_Z; \
} while (0)

#define OP_FMUL(d, rr) do { \
    uint16_t _p = (uint16_t)r[(d)] * (uint16_t)r[(rr)]; \
    uint16_t _sh = (uint16_t)(_p << 1); \
    r[0] = (uint8_t)_sh; r[1] = (uint8_t)(_sh >> 8); \
    sreg &= (uint8_t)~(SREG_C | SREG_Z); \
    if (_p & 0x8000u) sreg |= SREG_C; \
    if (_sh == 0) sreg |= SREG_Z; \
} while (0)

#define OP_FMULS(d, rr) do { \
    uint16_t _p = (uint16_t)((int16_t)(int8_t)r[(d)] * (int16_t)(int8_t)r[(rr)]); \
    uint16_t _sh = (uint16_t)(_p << 1); \
    r[0] = (uint8_t)_sh; r[1] = (uint8_t)(_sh >> 8); \
    sreg &= (uint8_t)~(SREG_C | SREG_Z); \
    if (_p & 0x8000u) sreg |= SREG_C; \
    if (_sh == 0) sreg |= SREG_Z; \
} while (0)

#define OP_FMULSU(d, rr) do { \
    uint16_t _p = (uint16_t)((int16_t)(int8_t)r[(d)] * (int16_t)(uint16_t)r[(rr)]); \
    uint16_t _sh = (uint16_t)(_p << 1); \
    r[0] = (uint8_t)_sh; r[1] = (uint8_t)(_sh >> 8); \
    sreg &= (uint8_t)~(SREG_C | SREG_Z); \
    if (_p & 0x8000u) sreg |= SREG_C; \
    if (_sh == 0) sreg |= SREG_Z; \
} while (0)
