#pragma once

#include <stdint.h>
#include <stddef.h>

#ifdef __cplusplus
extern "C" {
#endif

/* ATmega32U4 SREG bits */
#define SREG_C (1u << 0)
#define SREG_Z (1u << 1)
#define SREG_N (1u << 2)
#define SREG_V (1u << 3)
#define SREG_S (1u << 4)
#define SREG_H (1u << 5)
#define SREG_T (1u << 6)
#define SREG_I (1u << 7)

/* Arduboy button bitmask (active high in host API; converted to active-low AVR pins) */
#define AB_BTN_UP     (1u << 0)
#define AB_BTN_DOWN   (1u << 1)
#define AB_BTN_LEFT   (1u << 2)
#define AB_BTN_RIGHT  (1u << 3)
#define AB_BTN_A      (1u << 4)
#define AB_BTN_B      (1u << 5)

/* ATmega32U4 memory sizes */
#define AVR_DATA_SIZE   0x0B00u  /* 32 regs + 224 I/O + 2560 SRAM */
#define AVR_EEPROM_SIZE 1024u
#define SSD1306_FB_SIZE 1024u    /* 128 x 64 / 8 */

/* ATmega32U4 clock = 16 MHz */
#define AVR_CPU_HZ      16000000u
#define AVR_FRAME_CYC   266667u  /* ~60 Hz */

typedef struct ArduboyCPU ArduboyCPU;

typedef struct {
    const char *name;
    const uint8_t *flash;
    uint32_t flash_size;
    const uint8_t *fx_data;
    uint32_t fx_size;
    uint32_t fx_base_addr;
    void (*run)(ArduboyCPU *cpu, uint32_t max_cycles);
} ArduboyGame;

typedef struct {
    uint8_t addr_mode;      /* 0=horiz, 1=vert, 2=page */
    uint8_t col_start;
    uint8_t col_end;
    uint8_t page_start;
    uint8_t page_end;
    uint8_t col;
    uint8_t page;
    uint8_t cmd;
    uint8_t cmd_args_left;
    uint8_t cmd_arg_idx;
    uint8_t cmd_args[4];
    uint8_t display_on;
    uint8_t invert;
    uint8_t all_on;
    uint8_t flip_h;
    uint8_t flip_v;
    uint8_t contrast;
    uint8_t start_line;
} SSD1306State;

typedef struct {
    uint8_t cmd;
    uint8_t state;          /* 0=idle, 1=addr2, 2=addr1, 3=addr0, 4=read */
    uint32_t addr;
    uint8_t power_down;
} FXFlashState;

struct ArduboyCPU {
    /* Unified data space: r[0..31] == mem[0..31], I/O == mem[0x20..0xFF], SRAM == mem[0x100..0xAFF] */
    uint8_t mem[AVR_DATA_SIZE];
    uint8_t *r;             /* Always points to &mem[0] */
    uint8_t sreg;
    uint16_t sp;
    uint16_t pc;

    /* Program flash & optional FX external flash (memory pointer OR live SPI callback) */
    const uint8_t *flash;
    uint32_t flash_size;
    const uint8_t *fx_data;
    uint32_t fx_size;
    uint32_t fx_base_addr;
    uint32_t (*fx_read_cb)(void *ctx, uint32_t addr, uint8_t *dst, uint32_t len);
    void *fx_read_ctx;
    uint8_t  fx_cache[32][256]; /* 8 KB 32-slot direct-mapped FX sprite page cache */
    uint32_t fx_cache_page[32]; /* 0xFFFFFFFF = invalid */

    /* Peripherals */
    uint8_t eeprom[AVR_EEPROM_SIZE];
    uint32_t eeprom_write_count; /* Incremented on every EEPE write for debounced auto-save */
    uint8_t fb[SSD1306_FB_SIZE];
    uint8_t fb_display[SSD1306_FB_SIZE]; /* Complete tear-free latched frame */
    uint8_t fb_dirty;

    SSD1306State oled;
    FXFlashState fx;

    /* Input & RGB LED */
    uint8_t buttons;
    uint8_t led_r;
    uint8_t led_g;
    uint8_t led_b;

    /* Timers & cycle accounting */
    uint64_t total_cycles;
    uint32_t next_event_cyc;
    uint32_t extra_cyc;      /* Authentic peripheral cycle cost (e.g. 16 cyc per SPI byte) */
    uint32_t io_write_count; /* Incremented on peripheral I/O writes (busy-wait idle detection) */
    uint32_t t0_ovf_count;   /* Diagnostic: Timer0 overflows (real Arduboy = ~976/sec) */
    uint32_t t0_accum;
    uint32_t t1_accum;
    uint32_t t3_accum;
    uint16_t t1_cnt;
    uint16_t t3_cnt;

    /* Audio state (Timer3 hardware OC3A on PC6 + software PORTC bit 6/7 toggle detector) */
    uint32_t tone_hz;
    uint8_t  tone_active;
    uint32_t spk_toggles;
    uint32_t spk_sw_hz;
    uint64_t spk_last_cyc;

    /* PRNG for ADC noise */
    uint32_t rng;
};

void arduboy_init(ArduboyCPU *cpu, const ArduboyGame *game);
void arduboy_set_buttons(ArduboyCPU *cpu, uint8_t buttons);
void arduboy_run_frame(ArduboyCPU *cpu, const ArduboyGame *game);

/* Runtime hooks called by AOT/JIT game code */
uint8_t arduboy_io_read(ArduboyCPU *cpu, uint8_t io_addr);
void arduboy_io_write(ArduboyCPU *cpu, uint8_t io_addr, uint8_t val);
void arduboy_io_bitop(ArduboyCPU *cpu, uint8_t io_addr, uint8_t mask, uint8_t is_set);
void arduboy_spdr_write(ArduboyCPU *cpu, uint8_t val);
uint8_t arduboy_mem_read(ArduboyCPU *cpu, uint16_t addr);
void arduboy_mem_write(ArduboyCPU *cpu, uint16_t addr, uint8_t val);
uint8_t arduboy_tick(ArduboyCPU *cpu, uint32_t cycles);
void arduboy_step_fallback(ArduboyCPU *cpu);

/* Out-of-line compact ALU helpers returning packed (new_sreg << 8) | result (keeps sreg in ARM register!) */
uint16_t avr_op_add(uint8_t a, uint8_t b, uint8_t sreg, uint8_t use_c);
uint16_t avr_op_sub(uint8_t a, uint8_t b, uint8_t sreg, uint8_t use_c_keep_z);
uint16_t avr_op_inc(uint8_t a, uint8_t sreg);
uint16_t avr_op_dec(uint8_t a, uint8_t sreg);
uint16_t avr_op_lsr(uint8_t a, uint8_t sreg);
uint16_t avr_op_asr(uint8_t a, uint8_t sreg);
uint16_t avr_op_ror(uint8_t a, uint8_t sreg);
uint8_t  avr_op_adiw(uint8_t *r, uint8_t d, uint8_t k, uint8_t sreg);
uint8_t  avr_op_sbiw(uint8_t *r, uint8_t d, uint8_t k, uint8_t sreg);

#ifdef __cplusplus
}
#endif
