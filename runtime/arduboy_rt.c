#include "arduboy_rt.h"
#include <string.h>

/* ATmega32U4 Data-Space I/O Addresses */
#define REG_PINB    0x23u
#define REG_DDRB    0x24u
#define REG_PORTB   0x25u
#define REG_PINC    0x26u
#define REG_DDRC    0x27u
#define REG_PORTC   0x28u
#define REG_PIND    0x29u
#define REG_DDRD    0x2Au
#define REG_PORTD   0x2Bu
#define REG_PINE    0x2Cu
#define REG_DDRE    0x2Du
#define REG_PORTE   0x2Eu
#define REG_PINF    0x2Fu
#define REG_DDRF    0x30u
#define REG_PORTF   0x31u

#define REG_TIFR0   0x35u
#define REG_TIFR1   0x36u
#define REG_TIFR3   0x38u

#define REG_EECR    0x3Fu
#define REG_EEDR    0x40u
#define REG_EEARL   0x41u
#define REG_EEARH   0x42u

#define REG_TCCR0A  0x44u
#define REG_TCCR0B  0x45u
#define REG_TCNT0   0x46u
#define REG_OCR0A   0x47u
#define REG_OCR0B   0x48u
#define REG_PLLCSR  0x49u

#define REG_SPCR    0x4Cu
#define REG_SPSR    0x4Du
#define REG_SPDR    0x4Eu

#define REG_SPL     0x5Du
#define REG_SPH     0x5Eu
#define REG_SREG    0x5Fu

#define REG_TIMSK0  0x6Eu
#define REG_TIMSK1  0x6Fu
#define REG_TIMSK3  0x71u

#define REG_ADCL    0x78u
#define REG_ADCH    0x79u
#define REG_ADCSRA  0x7Au

#define REG_TCCR1A  0x80u
#define REG_TCCR1B  0x81u
#define REG_TCNT1L  0x84u
#define REG_TCNT1H  0x85u
#define REG_OCR1AL  0x88u
#define REG_OCR1AH  0x89u

#define REG_TCCR3A  0x90u
#define REG_TCCR3B  0x91u
#define REG_TCNT3L  0x94u
#define REG_TCNT3H  0x95u
#define REG_OCR3AL  0x98u
#define REG_OCR3AH  0x99u

/* ATmega32U4 Interrupt Vector Word Addresses */
#define VEC_TIMER1_COMPA  0x0022u
#define VEC_TIMER1_OVF    0x0028u
#define VEC_TIMER0_COMPA  0x002Au
#define VEC_TIMER0_OVF    0x002Eu
#define VEC_TIMER3_COMPA  0x0040u
#define VEC_TIMER3_OVF    0x0046u

static inline uint8_t prescaler_shift_from_cs(uint8_t cs) {
    /* Returns shift amount (0,3,6,8,10), or 0xFF when timer stopped */
    static const uint8_t SH[8] = { 0xFFu, 0u, 3u, 6u, 8u, 10u, 0xFFu, 0xFFu };
    return SH[cs & 7u];
}

static uint32_t prescaler_from_cs(uint8_t cs) {
    uint8_t sh = prescaler_shift_from_cs(cs);
    return (sh == 0xFFu) ? 0u : (1u << sh);
}

static void ssd1306_reset(SSD1306State *s) {
    memset(s, 0, sizeof(*s));
    s->addr_mode = 2; /* Page addressing default on reset */
    s->col_start = 0;
    s->col_end = 127;
    s->page_start = 0;
    s->page_end = 7;
    s->contrast = 0x7F;
}

static void ssd1306_write_cmd(ArduboyCPU *cpu, uint8_t b) {
    SSD1306State *s = &cpu->oled;

    if (s->cmd_args_left > 0) {
        s->cmd_args[s->cmd_arg_idx++] = b;
        s->cmd_args_left--;
        if (s->cmd_args_left == 0) {
            switch (s->cmd) {
                case 0x20u: /* Set Memory Addressing Mode */
                    s->addr_mode = s->cmd_args[0] & 3u;
                    break;
                case 0x21u: /* Set Column Address */
                    s->col_start = s->cmd_args[0] & 0x7Fu;
                    s->col_end = s->cmd_args[1] & 0x7Fu;
                    s->col = s->col_start;
                    break;
                case 0x22u: /* Set Page Address */
                    s->page_start = s->cmd_args[0] & 0x07u;
                    s->page_end = s->cmd_args[1] & 0x07u;
                    s->page = s->page_start;
                    break;
                case 0x81u: /* Set Contrast */
                    s->contrast = s->cmd_args[0];
                    break;
                default:
                    break;
            }
        }
        return;
    }

    s->cmd = b;
    s->cmd_arg_idx = 0;

    if (b <= 0x0Fu) {
        /* Set Lower Column Start Address (Page mode) */
        s->col = (uint8_t)((s->col & 0x70u) | (b & 0x0Fu));
    } else if (b <= 0x1Fu) {
        /* Set Higher Column Start Address (Page mode) */
        s->col = (uint8_t)((s->col & 0x0Fu) | ((b & 0x07u) << 4));
    } else if (b == 0x20u || b == 0x81u || b == 0x8Du || b == 0xA8u ||
               b == 0xD3u || b == 0xD5u || b == 0xD9u || b == 0xDAu || b == 0xDBu) {
        s->cmd_args_left = 1;
    } else if (b == 0x21u || b == 0x22u) {
        s->cmd_args_left = 2;
    } else if (b >= 0x40u && b <= 0x7Fu) {
        s->start_line = b & 0x3Fu;
        cpu->fb_dirty = 1;
    } else if (b == 0xA0u) {
        s->flip_h = 0;
        cpu->fb_dirty = 1;
    } else if (b == 0xA1u) {
        s->flip_h = 1;
        cpu->fb_dirty = 1;
    } else if (b == 0xA4u) {
        s->all_on = 0;
        cpu->fb_dirty = 1;
    } else if (b == 0xA5u) {
        s->all_on = 1;
        cpu->fb_dirty = 1;
    } else if (b == 0xA6u) {
        s->invert = 0;
        cpu->fb_dirty = 1;
    } else if (b == 0xA7u) {
        s->invert = 1;
        cpu->fb_dirty = 1;
    } else if (b == 0xAEu) {
        s->display_on = 0;
        cpu->fb_dirty = 1;
    } else if (b == 0xAFu) {
        s->display_on = 1;
        cpu->fb_dirty = 1;
    } else if (b >= 0xB0u && b <= 0xB7u) {
        s->page = b & 0x07u;
    } else if (b == 0xC0u) {
        s->flip_v = 0;
        cpu->fb_dirty = 1;
    } else if (b == 0xC8u) {
        s->flip_v = 1;
        cpu->fb_dirty = 1;
    }
}

static void ssd1306_write_data(ArduboyCPU *cpu, uint8_t b) {
    SSD1306State *s = &cpu->oled;
    uint16_t idx = (uint16_t)((s->page & 7u) * 128u + (s->col & 127u));
    cpu->fb[idx] = b;

    if (s->addr_mode == 0) {
        /* Horizontal addressing mode (standard Arduboy2): latch complete frame on wrap */
        if (s->col >= s->col_end) {
            s->col = s->col_start;
            if (s->page >= s->page_end) {
                s->page = s->page_start;
                memcpy(cpu->fb_display, cpu->fb, SSD1306_FB_SIZE);
                cpu->fb_dirty = 1;
            } else {
                s->page++;
            }
        } else {
            s->col++;
        }
    } else if (s->addr_mode == 1) {
        /* Vertical addressing mode */
        if (s->page >= s->page_end) {
            s->page = s->page_start;
            if (s->col >= s->col_end) {
                s->col = s->col_start;
                memcpy(cpu->fb_display, cpu->fb, SSD1306_FB_SIZE);
                cpu->fb_dirty = 1;
            } else {
                s->col++;
            }
        } else {
            s->page++;
        }
    } else {
        /* Page addressing mode */
        s->col = (uint8_t)((s->col + 1u) & 0x7Fu);
        cpu->fb_display[idx] = b;
        cpu->fb_dirty = 1;
    }
}

static uint8_t fx_spi_transfer(ArduboyCPU *cpu, uint8_t b) {
    FXFlashState *fx = &cpu->fx;
    uint8_t out = 0xFFu;

    if (fx->state == 0) {
        fx->cmd = b;
        if (b == 0x03u) { /* Read Data */
            fx->state = 1;
            fx->addr = 0;
        } else if (b == 0x0Bu) { /* Fast Read */
            fx->state = 1;
            fx->addr = 0;
        } else if (b == 0xABu) { /* Release Power-Down / Device ID */
            fx->power_down = 0;
            fx->state = 0;
        } else if (b == 0xB9u) { /* Power-Down */
            fx->power_down = 1;
            fx->state = 0;
        } else if (b == 0x9Fu) { /* JEDEC ID (W25Q128: EF 40 18) */
            fx->state = 10;
        } else if (b == 0x05u) { /* Read Status Register 1 (not busy) */
            fx->state = 20;
        }
        return out;
    }

    switch (fx->state) {
        case 1: fx->addr = (uint32_t)b << 16; fx->state = 2; break;
        case 2: fx->addr |= (uint32_t)b << 8; fx->state = 3; break;
        case 3:
            fx->addr |= (uint32_t)b;
            fx->state = (fx->cmd == 0x0Bu) ? 5 : 4;
            break;
        case 5: /* Dummy byte for Fast Read (0x0B) */
            fx->state = 4;
            break;
        case 4: /* Streaming read */
            if (cpu->fx_read_cb) {
                uint32_t page = cpu->fx.addr >> 8;
                uint32_t slot = page & 31u;
                if (page != cpu->fx_cache_page[slot]) {
                    if (cpu->fx_read_cb(cpu->fx_read_ctx, page << 8, cpu->fx_cache[slot], 256u) == 256u) {
                        cpu->fx_cache_page[slot] = page;
                    } else {
                        memset(cpu->fx_cache[slot], 0xFF, 256u);
                        cpu->fx_cache_page[slot] = page;
                    }
                }
                out = cpu->fx_cache[slot][cpu->fx.addr & 0xFFu];
            } else if (cpu->fx_data && cpu->fx_size > 0) {
                uint32_t rel = (cpu->fx.addr >= cpu->fx_base_addr)
                    ? (cpu->fx.addr - cpu->fx_base_addr)
                    : cpu->fx.addr;
                out = (rel < cpu->fx_size) ? cpu->fx_data[rel] : 0xFFu;
            } else {
                out = 0xFFu;
            }
            fx->addr++;
            break;
        case 10: out = 0xEFu; fx->state = 11; break;
        case 11: out = 0x40u; fx->state = 12; break;
        case 12: out = 0x18u; fx->state = 0;  break;
        case 20: out = 0x00u; break;
        default: break;
    }
    return out;
}

static void update_next_event(ArduboyCPU *cpu) {
    uint32_t next = 16384u; /* Up to 1 Timer0 overflow (1.024 ms) per slice */

    uint32_t p0 = prescaler_from_cs(cpu->mem[REG_TCCR0B]);
    if (p0 > 0) {
        uint32_t rem0 = (256u - cpu->mem[REG_TCNT0]) * p0;
        if (rem0 > cpu->t0_accum) rem0 -= cpu->t0_accum; else rem0 = 1u;
        if (rem0 < next) next = rem0;
    }

    uint32_t p1 = prescaler_from_cs(cpu->mem[REG_TCCR1B]);
    if (p1 > 0 && (cpu->mem[REG_TIMSK1] & 0x03u)) {
        uint16_t ocr1a = (uint16_t)(cpu->mem[REG_OCR1AL] | ((uint16_t)cpu->mem[REG_OCR1AH] << 8));
        uint32_t top = (cpu->mem[REG_TCCR1B] & 0x08u) ? ((uint32_t)ocr1a + 1u) : 65536u;
        uint32_t dist = (cpu->t1_cnt < top) ? (top - cpu->t1_cnt) : 1u;
        uint32_t rem1 = dist * p1;
        if (rem1 > cpu->t1_accum) rem1 -= cpu->t1_accum; else rem1 = 1u;
        if (rem1 < next) next = rem1;
    }

    uint32_t p3 = prescaler_from_cs(cpu->mem[REG_TCCR3B]);
    if (p3 > 0 && (cpu->mem[REG_TIMSK3] & 0x03u)) {
        uint16_t ocr3a = (uint16_t)(cpu->mem[REG_OCR3AL] | ((uint16_t)cpu->mem[REG_OCR3AH] << 8));
        uint32_t top = (cpu->mem[REG_TCCR3B] & 0x08u) ? ((uint32_t)ocr3a + 1u) : 65536u;
        uint32_t dist = (cpu->t3_cnt < top) ? (top - cpu->t3_cnt) : 1u;
        uint32_t rem3 = dist * p3;
        if (rem3 > cpu->t3_accum) rem3 -= cpu->t3_accum; else rem3 = 1u;
        if (rem3 < next) next = rem3;
    }

    if (next == 0) next = 1u;
    cpu->next_event_cyc = next;
}

static void update_tone(ArduboyCPU *cpu) {
    /* Hardware speaker pin 1 = PC6 (OC3A): active ONLY in Timer3 CTC toggle mode (COM3A=1, WGM32=1)
     * with PC6 configured as output in DDRC. Timer1 (PB5) is the Red LED, not the speaker. */
    uint32_t p3 = prescaler_from_cs(cpu->mem[REG_TCCR3B]);
    uint8_t com3a = (cpu->mem[REG_TCCR3A] >> 6) & 3u;
    uint8_t ctc3  = (cpu->mem[REG_TCCR3B] & 0x08u) ? 1u : 0u;
    if (p3 > 0 && com3a == 1u && ctc3 && (cpu->mem[REG_DDRC] & (1u << 6))) {
        uint16_t ocr3a = (uint16_t)(cpu->mem[REG_OCR3AL] | ((uint16_t)cpu->mem[REG_OCR3AH] << 8));
        if (ocr3a > 0) {
            uint32_t hz = AVR_CPU_HZ / (2u * p3 * ((uint32_t)ocr3a + 1u));
            if (hz >= 20u && hz <= 20000u) {
                cpu->tone_hz = hz;
                cpu->tone_active = 1u;
                return;
            }
        }
    }
    cpu->tone_active = 0;
    cpu->tone_hz = 0;
}

static inline void track_speaker_portc(ArduboyCPU *cpu, uint8_t prev, uint8_t next) {
    /* Arduboy speaker pins are PC6 (bit 6) and PC7 (bit 7) */
    uint8_t spk_mask = (uint8_t)(cpu->mem[REG_DDRC] & 0xC0u);
    if (((prev ^ next) & spk_mask) != 0) {
        cpu->spk_toggles++;
        if (cpu->spk_last_cyc > 0 && cpu->total_cycles > cpu->spk_last_cyc) {
            uint64_t dt = cpu->total_cycles - cpu->spk_last_cyc;
            if (dt >= 400u && dt <= 400000u) {
                cpu->spk_sw_hz = (uint32_t)(AVR_CPU_HZ / (2u * dt));
            }
        }
        cpu->spk_last_cyc = cpu->total_cycles;
    }
}

void arduboy_init(ArduboyCPU *cpu, const ArduboyGame *game) {
    memset(cpu, 0, sizeof(*cpu));
    cpu->r = &cpu->mem[0];
    cpu->sp = 0x0AFFu; /* RAMEND on ATmega32U4 */
    cpu->pc = 0x0000u;
    cpu->flash = game->flash;
    cpu->flash_size = game->flash_size;
    cpu->fx_data = game->fx_data;
    cpu->fx_size = game->fx_size;
    cpu->fx_base_addr = game->fx_base_addr;
    for (int i = 0; i < 32; i++) cpu->fx_cache_page[i] = 0xFFFFFFFFu;
    memset(cpu->eeprom, 0xFF, sizeof(cpu->eeprom));
    ssd1306_reset(&cpu->oled);
    /* Default Ports: CS high (inactive), RST high */
    cpu->mem[REG_PORTD] = 0xFFu;
    cpu->mem[REG_PORTE] = 0xFFu;
    cpu->mem[REG_PORTB] = 0xFFu;
    cpu->rng = 0x12345678u;
    cpu->next_event_cyc = 4096u;
}

void arduboy_set_buttons(ArduboyCPU *cpu, uint8_t buttons) {
    cpu->buttons = buttons;
}

uint8_t arduboy_mem_read(ArduboyCPU *cpu, uint16_t addr) {
    if (addr >= AVR_DATA_SIZE) return 0u;
    if (addr < 0x20u || addr >= 0x100u) return cpu->mem[addr];

    switch (addr) {
        case REG_PINB: {
            /* B button = PB4 (active low) */
            uint8_t v = (uint8_t)((cpu->mem[REG_PORTB] & cpu->mem[REG_DDRB]) | (~cpu->mem[REG_DDRB]));
            if (cpu->buttons & AB_BTN_B) v &= (uint8_t)~(1u << 4);
            else v |= (uint8_t)(1u << 4);
            return v;
        }
        case REG_PINE: {
            /* A button = PE6 (active low) */
            uint8_t v = 0xFFu;
            if (cpu->buttons & AB_BTN_A) v &= (uint8_t)~(1u << 6);
            return v;
        }
        case REG_PINF: {
            /* Down=PF4, Left=PF5, Right=PF6, Up=PF7 (active low) */
            uint8_t v = 0xFFu;
            if (cpu->buttons & AB_BTN_DOWN)  v &= (uint8_t)~(1u << 4);
            if (cpu->buttons & AB_BTN_LEFT)  v &= (uint8_t)~(1u << 5);
            if (cpu->buttons & AB_BTN_RIGHT) v &= (uint8_t)~(1u << 6);
            if (cpu->buttons & AB_BTN_UP)    v &= (uint8_t)~(1u << 7);
            return v;
        }
        case REG_PIND:
            return cpu->mem[REG_PORTD];
        case REG_PINC:
            return cpu->mem[REG_PORTC];
        case REG_PLLCSR:
            /* Report PLL locked immediately so Arduino USB init never hangs */
            return (uint8_t)(cpu->mem[REG_PLLCSR] | 0x01u);
        case REG_SPSR:
            /* SPIF always ready after SPDR write */
            return (uint8_t)(cpu->mem[REG_SPSR] | 0x80u);
        case REG_ADCSRA:
            /* ADSC (bit 6) clears immediately -> conversion complete */
            return (uint8_t)(cpu->mem[REG_ADCSRA] & ~0x40u);
        case REG_ADCL:
            cpu->rng = cpu->rng * 1664525u + 1013904223u;
            return (uint8_t)(cpu->rng >> 16);
        case REG_ADCH:
            return (uint8_t)((cpu->rng >> 24) & 0x03u);
        case REG_TCNT1L:
            return (uint8_t)(cpu->t1_cnt & 0xFFu);
        case REG_TCNT1H:
            return (uint8_t)(cpu->t1_cnt >> 8);
        case REG_TCNT3L:
            return (uint8_t)(cpu->t3_cnt & 0xFFu);
        case REG_TCNT3H:
            return (uint8_t)(cpu->t3_cnt >> 8);
        case REG_SPL:
            return (uint8_t)(cpu->sp & 0xFFu);
        case REG_SPH:
            return (uint8_t)(cpu->sp >> 8);
        case REG_SREG:
            return cpu->sreg;
        default:
            return cpu->mem[addr];
    }
}

void arduboy_mem_write(ArduboyCPU *cpu, uint16_t addr, uint8_t val) {
    if (addr >= AVR_DATA_SIZE) return;
    if (addr < 0x20u || addr >= 0x100u) {
        cpu->mem[addr] = val;
        return;
    }
    if (addr != REG_SREG && addr != REG_SPL && addr != REG_SPH) {
        cpu->io_write_count++;
    }

    switch (addr) {
        case REG_PINB: cpu->mem[REG_PORTB] ^= val; break;
        case REG_DDRC:
            cpu->mem[REG_DDRC] = val;
            update_tone(cpu);
            break;
        case REG_PORTC: {
            uint8_t prev = cpu->mem[REG_PORTC];
            cpu->mem[REG_PORTC] = val;
            track_speaker_portc(cpu, prev, val);
            break;
        }
        case REG_PINC: {
            uint8_t prev = cpu->mem[REG_PORTC];
            uint8_t next = (uint8_t)(prev ^ val);
            cpu->mem[REG_PORTC] = next;
            track_speaker_portc(cpu, prev, next);
            break;
        }
        case REG_PIND: {
            uint8_t next = (uint8_t)(cpu->mem[REG_PORTD] ^ val);
            uint8_t prev = cpu->mem[REG_PORTD];
            uint8_t ddrd = cpu->mem[REG_DDRD];
            cpu->mem[REG_PORTD] = next;
            if (!(next & (1u << 7)) && (prev & (1u << 7))) ssd1306_reset(&cpu->oled);
            uint8_t fx_cs_mask = (ddrd & (1u << 2)) ? (1u << 2) : ((ddrd & (1u << 1)) ? (1u << 1) : (1u << 2));
            if ((next & fx_cs_mask) && !(prev & fx_cs_mask)) cpu->fx.state = 0;
            break;
        }
        case REG_PINE: {
            uint8_t next = (uint8_t)(cpu->mem[REG_PORTE] ^ val);
            uint8_t prev = cpu->mem[REG_PORTE];
            cpu->mem[REG_PORTE] = next;
            /* Arduboy FX production CS = PE2 (CART_CS_HWB) rising edge -> end SPI transaction */
            if ((next & (1u << 2)) && !(prev & (1u << 2))) cpu->fx.state = 0;
            break;
        }
        case REG_PORTE: {
            uint8_t prev = cpu->mem[REG_PORTE];
            cpu->mem[REG_PORTE] = val;
            /* Arduboy FX production CS = PE2 (CART_CS_HWB) rising edge -> end SPI transaction */
            if ((val & (1u << 2)) && !(prev & (1u << 2))) cpu->fx.state = 0;
            break;
        }
        case REG_PINF: cpu->mem[REG_PORTF] ^= val; break;

        case REG_PORTB:
            cpu->mem[REG_PORTB] = val;
            /* Arduboy RGB LEDs on PB5(B), PB6(R), PB7(G) are active low */
            cpu->led_b = (val & (1u << 5)) ? 0u : 1u;
            cpu->led_r = (val & (1u << 6)) ? 0u : 1u;
            cpu->led_g = (val & (1u << 7)) ? 0u : 1u;
            break;

        case REG_PORTD: {
            uint8_t prev = cpu->mem[REG_PORTD];
            uint8_t ddrd = cpu->mem[REG_DDRD];
            cpu->mem[REG_PORTD] = val;
            /* OLED RST low -> reset SSD1306 */
            if (!(val & (1u << 7)) && (prev & (1u << 7))) {
                ssd1306_reset(&cpu->oled);
            }
            /* FX CS rising edge (PD2 on Arduboy FX, PD1 on Arduboy Mini) -> end SPI transaction */
            uint8_t fx_cs_mask = (ddrd & (1u << 2)) ? (1u << 2) : ((ddrd & (1u << 1)) ? (1u << 1) : (1u << 2));
            if ((val & fx_cs_mask) && !(prev & fx_cs_mask)) {
                cpu->fx.state = 0;
            }
            break;
        }

        case REG_SPDR:
            arduboy_spdr_write(cpu, val);
            break;

        case REG_EECR: {
            cpu->mem[REG_EECR] = val;
            uint16_t eea = (uint16_t)(cpu->mem[REG_EEARL] | ((uint16_t)(cpu->mem[REG_EEARH] & 3u) << 8));
            if (val & 0x01u) { /* EERE: Read */
                cpu->mem[REG_EEDR] = cpu->eeprom[eea & (AVR_EEPROM_SIZE - 1u)];
                cpu->mem[REG_EECR] &= (uint8_t)~0x01u;
            }
            if (val & 0x02u) { /* EEPE: Write */
                cpu->eeprom[eea & (AVR_EEPROM_SIZE - 1u)] = cpu->mem[REG_EEDR];
                cpu->eeprom_write_count++;
                cpu->mem[REG_EECR] &= (uint8_t)~0x06u;
            }
            break;
        }

        case REG_TIFR0: cpu->mem[REG_TIFR0] &= (uint8_t)~val; break;
        case REG_TIFR1: cpu->mem[REG_TIFR1] &= (uint8_t)~val; break;
        case REG_TIFR3: cpu->mem[REG_TIFR3] &= (uint8_t)~val; break;

        case REG_TCCR0B:
        case REG_TCNT0:
        case REG_TIMSK0:
            cpu->mem[addr] = val;
            update_next_event(cpu);
            break;

        case REG_TCNT1L:
            cpu->t1_cnt = (uint16_t)((cpu->t1_cnt & 0xFF00u) | val);
            cpu->mem[addr] = val;
            break;
        case REG_TCNT1H:
            cpu->t1_cnt = (uint16_t)((cpu->t1_cnt & 0x00FFu) | ((uint16_t)val << 8));
            cpu->mem[addr] = val;
            break;
        case REG_TCNT3L:
            cpu->t3_cnt = (uint16_t)((cpu->t3_cnt & 0xFF00u) | val);
            cpu->mem[addr] = val;
            break;
        case REG_TCNT3H:
            cpu->t3_cnt = (uint16_t)((cpu->t3_cnt & 0x00FFu) | ((uint16_t)val << 8));
            cpu->mem[addr] = val;
            break;

        case REG_TCCR1A:
        case REG_TCCR1B:
        case REG_OCR1AL:
        case REG_OCR1AH:
        case REG_TIMSK1:
        case REG_TCCR3A:
        case REG_TCCR3B:
        case REG_OCR3AL:
        case REG_OCR3AH:
        case REG_TIMSK3:
            cpu->mem[addr] = val;
            update_tone(cpu);
            update_next_event(cpu);
            break;

        case REG_SPL:
            cpu->sp = (uint16_t)((cpu->sp & 0xFF00u) | val);
            break;
        case REG_SPH:
            cpu->sp = (uint16_t)((cpu->sp & 0x00FFu) | ((uint16_t)val << 8));
            break;
        case REG_SREG:
            cpu->sreg = val;
            break;

        default:
            cpu->mem[addr] = val;
            break;
    }
}

void arduboy_spdr_write(ArduboyCPU *cpu, uint8_t val) {
    cpu->io_write_count++;
    uint8_t portd = cpu->mem[REG_PORTD];
    uint8_t ddrd = cpu->mem[REG_DDRD];
    uint8_t rx = 0xFFu;
    /* Fast-path OLED CS (PD6 active low) */
    if (!(portd & (1u << 6))) {
        if (portd & (1u << 4)) {
            SSD1306State *s = &cpu->oled;
            if (s->addr_mode == 0 && s->col < s->col_end) {
                cpu->fb[(uint16_t)((s->page & 7u) * 128u + (s->col & 127u))] = val;
                s->col++;
            } else {
                ssd1306_write_data(cpu, val);
            }
        } else {
            ssd1306_write_cmd(cpu, val);
        }
    }
    /* Fast-path FX Flash CS: PE2 (Arduboy FX production), PD2, or PD1 */
    uint8_t porte = cpu->mem[REG_PORTE];
    if (!(porte & (1u << 2)) ||
        ((ddrd & (1u << 2)) && !(portd & (1u << 2))) ||
        ((ddrd & (1u << 1)) && !(portd & (1u << 1)))) {
        FXFlashState *fx = &cpu->fx;
        if (fx->state == 4u && cpu->fx_read_cb) {
            uint32_t addr = fx->addr;
            uint32_t page = addr >> 8;
            uint32_t slot = page & 31u;
            if (page == cpu->fx_cache_page[slot]) {
                rx = cpu->fx_cache[slot][addr & 0xFFu];
                fx->addr = addr + 1u;
            } else {
                rx = fx_spi_transfer(cpu, val);
            }
        } else {
            rx = fx_spi_transfer(cpu, val);
        }
    }
    cpu->mem[REG_SPDR] = rx;
    cpu->mem[REG_SPSR] |= 0x80u; /* Set SPIF */
    /* Real ATmega32U4 SPI at 8 MHz (SPI2X) takes 16 AVR cycles per byte */
    cpu->extra_cyc += 16u;
}

uint8_t arduboy_io_read(ArduboyCPU *cpu, uint8_t io_addr) {
    return arduboy_mem_read(cpu, (uint16_t)(io_addr + 0x20u));
}

void arduboy_io_write(ArduboyCPU *cpu, uint8_t io_addr, uint8_t val) {
    arduboy_mem_write(cpu, (uint16_t)(io_addr + 0x20u), val);
}

void arduboy_io_bitop(ArduboyCPU *cpu, uint8_t io_addr, uint8_t mask, uint8_t is_set) {
    uint16_t addr = (uint16_t)(io_addr + 0x20u);
    uint8_t v = arduboy_mem_read(cpu, addr);
    v = is_set ? (uint8_t)(v | mask) : (uint8_t)(v & ~mask);
    arduboy_mem_write(cpu, addr, v);
}

static void push_irq(ArduboyCPU *cpu, uint16_t vector_word) {
    uint16_t ret_pc = cpu->pc;
    if (cpu->sp < AVR_DATA_SIZE) cpu->mem[cpu->sp] = (uint8_t)(ret_pc & 0xFFu);
    cpu->sp--;
    if (cpu->sp < AVR_DATA_SIZE) cpu->mem[cpu->sp] = (uint8_t)(ret_pc >> 8);
    cpu->sp--;
    cpu->sreg &= (uint8_t)~SREG_I;
    cpu->pc = vector_word;
}

uint8_t arduboy_tick(ArduboyCPU *cpu, uint32_t cycles) {
    cpu->total_cycles += cycles;

    /* Timer 0 (Arduino millis / micros) — power-of-2 bit shifts, zero divisions! */
    uint8_t sh0 = prescaler_shift_from_cs(cpu->mem[REG_TCCR0B]);
    if (sh0 != 0xFFu) {
        cpu->t0_accum += cycles;
        uint32_t ticks = cpu->t0_accum >> sh0;
        if (ticks > 0) {
            cpu->t0_accum &= (1u << sh0) - 1u;
            uint32_t next_cnt = (uint32_t)cpu->mem[REG_TCNT0] + ticks;
            if (next_cnt >= 256u) {
                cpu->mem[REG_TIFR0] |= 0x01u; /* TOV0 */
                cpu->t0_ovf_count++;
            }
            cpu->mem[REG_TCNT0] = (uint8_t)(next_cnt & 0xFFu);
        }
    }

    /* Timer 1 */
    uint8_t sh1 = prescaler_shift_from_cs(cpu->mem[REG_TCCR1B]);
    if (sh1 != 0xFFu) {
        cpu->t1_accum += cycles;
        uint32_t ticks = cpu->t1_accum >> sh1;
        if (ticks > 0) {
            cpu->t1_accum &= (1u << sh1) - 1u;
            uint8_t ctc1 = (cpu->mem[REG_TCCR1B] & 0x08u) != 0;
            uint16_t ocr1a = (uint16_t)(cpu->mem[REG_OCR1AL] | ((uint16_t)cpu->mem[REG_OCR1AH] << 8));
            uint32_t top = ctc1 ? ((uint32_t)ocr1a + 1u) : 65536u;
            uint32_t next_cnt = (uint32_t)cpu->t1_cnt + ticks;
            if (next_cnt >= top) {
                if (ctc1) cpu->mem[REG_TIFR1] |= 0x02u; /* OCF1A */
                else      cpu->mem[REG_TIFR1] |= 0x01u; /* TOV1 */
                next_cnt = (next_cnt < top + top) ? (next_cnt - top) : (next_cnt % top);
            }
            cpu->t1_cnt = (uint16_t)next_cnt;
        }
    }

    /* Timer 3 */
    uint8_t sh3 = prescaler_shift_from_cs(cpu->mem[REG_TCCR3B]);
    if (sh3 != 0xFFu) {
        cpu->t3_accum += cycles;
        uint32_t ticks = cpu->t3_accum >> sh3;
        if (ticks > 0) {
            cpu->t3_accum &= (1u << sh3) - 1u;
            uint8_t ctc3 = (cpu->mem[REG_TCCR3B] & 0x08u) != 0;
            uint16_t ocr3a = (uint16_t)(cpu->mem[REG_OCR3AL] | ((uint16_t)cpu->mem[REG_OCR3AH] << 8));
            uint32_t top = ctc3 ? ((uint32_t)ocr3a + 1u) : 65536u;
            uint32_t next_cnt = (uint32_t)cpu->t3_cnt + ticks;
            if (next_cnt >= top) {
                if (ctc3) cpu->mem[REG_TIFR3] |= 0x02u; /* OCF3A */
                else      cpu->mem[REG_TIFR3] |= 0x01u; /* TOV3 */
                next_cnt = (next_cnt < top + top) ? (next_cnt - top) : (next_cnt % top);
            }
            cpu->t3_cnt = (uint16_t)next_cnt;
        }
    }

    update_next_event(cpu);

    /* Dispatch highest-priority pending interrupt if global interrupts enabled */
    if (cpu->sreg & SREG_I) {
        if ((cpu->mem[REG_TIFR1] & 0x02u) && (cpu->mem[REG_TIMSK1] & 0x02u)) {
            cpu->mem[REG_TIFR1] &= (uint8_t)~0x02u;
            push_irq(cpu, VEC_TIMER1_COMPA);
            return 1u;
        }
        if ((cpu->mem[REG_TIFR1] & 0x01u) && (cpu->mem[REG_TIMSK1] & 0x01u)) {
            cpu->mem[REG_TIFR1] &= (uint8_t)~0x01u;
            push_irq(cpu, VEC_TIMER1_OVF);
            return 1u;
        }
        if ((cpu->mem[REG_TIFR0] & 0x01u) && (cpu->mem[REG_TIMSK0] & 0x01u)) {
            cpu->mem[REG_TIFR0] &= (uint8_t)~0x01u;
            push_irq(cpu, VEC_TIMER0_OVF);
            return 1u;
        }
        if ((cpu->mem[REG_TIFR3] & 0x02u) && (cpu->mem[REG_TIMSK3] & 0x02u)) {
            cpu->mem[REG_TIFR3] &= (uint8_t)~0x02u;
            push_irq(cpu, VEC_TIMER3_COMPA);
            return 1u;
        }
        if ((cpu->mem[REG_TIFR3] & 0x01u) && (cpu->mem[REG_TIMSK3] & 0x01u)) {
            cpu->mem[REG_TIFR3] &= (uint8_t)~0x01u;
            push_irq(cpu, VEC_TIMER3_OVF);
            return 1u;
        }
    }
    return 0u;
}

void arduboy_run_frame(ArduboyCPU *cpu, const ArduboyGame *game) {
    cpu->spk_toggles = 0;
    cpu->spk_sw_hz = 0;
    game->run(cpu, AVR_FRAME_CYC);
    update_tone(cpu);
    if (!cpu->tone_active && cpu->spk_toggles >= 2u) {
        uint32_t hz = (cpu->spk_sw_hz >= 20u && cpu->spk_sw_hz <= 20000u)
            ? cpu->spk_sw_hz
            : (cpu->spk_toggles * 30u);
        if (hz >= 20u && hz <= 20000u) {
            cpu->tone_hz = hz;
            cpu->tone_active = 1u;
        }
    }
}

void arduboy_step_fallback(ArduboyCPU *cpu) {
    /* Safety fallback: if a dynamic jump lands on an unlabelled word, advance past NOP/0xFFFF */
    cpu->pc = (uint16_t)((cpu->pc + 1u) & 0x3FFFu);
}

uint16_t avr_op_add(uint8_t a, uint8_t b, uint8_t sreg, uint8_t use_c) {
    uint32_t cin = use_c ? (sreg & 1u) : 0u;
    uint32_t sum = (uint32_t)a + (uint32_t)b + cin;
    uint32_t res = sum & 0xFFu;
    uint32_t h = (((a & b) | (b & ~res) | (~res & a)) & 0x08u) << 2; /* bit 5 = SREG_H */
    uint32_t c = (sum >> 8) & 1u;                                    /* bit 0 = SREG_C */
    uint32_t z = (res == 0u) ? 2u : 0u;                              /* bit 1 = SREG_Z */
    uint32_t n = (res >> 5) & 4u;                                    /* bit 2 = SREG_N */
    uint32_t v = (((a & b & ~res) | (~a & ~b & res)) >> 4) & 8u;     /* bit 3 = SREG_V */
    uint32_t sv = ((n << 2) ^ (v << 1)) & 16u;                       /* bit 4 = SREG_S */
    uint32_t s = (sreg & 0xC0u) | h | sv | v | n | z | c;
    return (uint16_t)((s << 8) | res);
}

uint16_t avr_op_sub(uint8_t a, uint8_t b, uint8_t sreg, uint8_t use_c_keep_z) {
    uint32_t cin = use_c_keep_z ? (sreg & 1u) : 0u;
    uint32_t diff = (uint32_t)a - (uint32_t)b - cin;
    uint32_t res = diff & 0xFFu;
    uint32_t h = (((~a & b) | (b & res) | (res & ~a)) & 0x08u) << 2; /* bit 5 = SREG_H */
    uint32_t c = (diff >> 8) & 1u;                                   /* bit 0 = SREG_C */
    uint32_t z = (res == 0u) ? (use_c_keep_z ? (sreg & 2u) : 2u) : 0u;
    uint32_t n = (res >> 5) & 4u;                                    /* bit 2 = SREG_N */
    uint32_t v = (((a & ~b & ~res) | (~a & b & res)) >> 4) & 8u;     /* bit 3 = SREG_V */
    uint32_t sv = ((n << 2) ^ (v << 1)) & 16u;                       /* bit 4 = SREG_S */
    uint32_t s = (sreg & 0xC0u) | h | sv | v | n | z | c;
    return (uint16_t)((s << 8) | res);
}

uint16_t avr_op_inc(uint8_t a, uint8_t sreg) {
    uint8_t res = (uint8_t)(a + 1u);
    uint8_t s = sreg & (uint8_t)~(SREG_S | SREG_V | SREG_N | SREG_Z);
    if (res == 0) s |= SREG_Z;
    uint8_t n = (res >> 7) & 1u;
    uint8_t v = (res == 0x80u) ? 1u : 0u;
    if (n) s |= SREG_N;
    if (v) s |= SREG_V;
    if (n ^ v) s |= SREG_S;
    return (uint16_t)(((uint16_t)s << 8) | res);
}

uint16_t avr_op_dec(uint8_t a, uint8_t sreg) {
    uint8_t res = (uint8_t)(a - 1u);
    uint8_t s = sreg & (uint8_t)~(SREG_S | SREG_V | SREG_N | SREG_Z);
    if (res == 0) s |= SREG_Z;
    uint8_t n = (res >> 7) & 1u;
    uint8_t v = (a == 0x80u) ? 1u : 0u;
    if (n) s |= SREG_N;
    if (v) s |= SREG_V;
    if (n ^ v) s |= SREG_S;
    return (uint16_t)(((uint16_t)s << 8) | res);
}

uint16_t avr_op_lsr(uint8_t a, uint8_t sreg) {
    uint8_t c = a & 1u;
    uint8_t res = (uint8_t)(a >> 1);
    uint8_t s = sreg & (uint8_t)~(SREG_S | SREG_V | SREG_N | SREG_Z | SREG_C);
    if (c) s |= (SREG_C | SREG_V | SREG_S);
    if (res == 0) s |= SREG_Z;
    return (uint16_t)(((uint16_t)s << 8) | res);
}

uint16_t avr_op_asr(uint8_t a, uint8_t sreg) {
    uint8_t c = a & 1u;
    uint8_t res = (uint8_t)((a >> 1) | (a & 0x80u));
    uint8_t n = (res >> 7) & 1u;
    uint8_t v = n ^ c;
    uint8_t s = sreg & (uint8_t)~(SREG_S | SREG_V | SREG_N | SREG_Z | SREG_C);
    if (c) s |= SREG_C;
    if (res == 0) s |= SREG_Z;
    if (n) s |= SREG_N;
    if (v) s |= SREG_V;
    if (n ^ v) s |= SREG_S;
    return (uint16_t)(((uint16_t)s << 8) | res);
}

uint16_t avr_op_ror(uint8_t a, uint8_t sreg) {
    uint8_t oldc = sreg & SREG_C;
    uint8_t c = a & 1u;
    uint8_t res = (uint8_t)((a >> 1) | (oldc << 7));
    uint8_t n = (res >> 7) & 1u;
    uint8_t v = n ^ c;
    uint8_t s = sreg & (uint8_t)~(SREG_S | SREG_V | SREG_N | SREG_Z | SREG_C);
    if (c) s |= SREG_C;
    if (res == 0) s |= SREG_Z;
    if (n) s |= SREG_N;
    if (v) s |= SREG_V;
    if (n ^ v) s |= SREG_S;
    return (uint16_t)(((uint16_t)s << 8) | res);
}

uint8_t avr_op_adiw(uint8_t *r, uint8_t d, uint8_t k, uint8_t sreg) {
    uint16_t a = (uint16_t)(r[d] | ((uint16_t)r[d + 1] << 8));
    uint32_t sum = (uint32_t)a + (uint32_t)k;
    uint16_t res = (uint16_t)sum;
    r[d] = (uint8_t)res;
    r[d + 1] = (uint8_t)(res >> 8);
    uint8_t s = sreg & (uint8_t)~(SREG_S | SREG_V | SREG_N | SREG_Z | SREG_C);
    uint8_t n = (uint8_t)((res >> 15) & 1u);
    uint8_t v = (uint8_t)(((~a & res) >> 15) & 1u);
    if (sum > 0xFFFFu) s |= SREG_C;
    if (res == 0) s |= SREG_Z;
    if (n) s |= SREG_N;
    if (v) s |= SREG_V;
    if (n ^ v) s |= SREG_S;
    return s;
}

uint8_t avr_op_sbiw(uint8_t *r, uint8_t d, uint8_t k, uint8_t sreg) {
    uint16_t a = (uint16_t)(r[d] | ((uint16_t)r[d + 1] << 8));
    uint32_t diff = (uint32_t)a - (uint32_t)k;
    uint16_t res = (uint16_t)diff;
    r[d] = (uint8_t)res;
    r[d + 1] = (uint8_t)(res >> 8);
    uint8_t s = sreg & (uint8_t)~(SREG_S | SREG_V | SREG_N | SREG_Z | SREG_C);
    uint8_t n = (uint8_t)((res >> 15) & 1u);
    uint8_t v = (uint8_t)(((a & ~res) >> 15) & 1u);
    if (diff > 0xFFFFu) s |= SREG_C;
    if (res == 0) s |= SREG_Z;
    if (n) s |= SREG_N;
    if (v) s |= SREG_V;
    if (n ^ v) s |= SREG_S;
    return s;
}
