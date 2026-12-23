#include "arduboy_rt.h"
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <time.h>

/* Linked with one generated game_*.c file; GAME_SYMBOL defines the ArduboyGame symbol */
#ifndef GAME_SYMBOL
#error "Define -DGAME_SYMBOL=game_<name>"
#endif

extern const ArduboyGame GAME_SYMBOL;

static uint8_t get_pixel(const ArduboyCPU *cpu, int x, int y) {
    if (x < 0 || x >= 128 || y < 0 || y >= 64) return 0;
    if (!cpu->oled.display_on) return 0;
    if (cpu->oled.all_on) return 1;
    int sy = (y + cpu->oled.start_line) & 63;
    uint8_t byte = cpu->fb[(sy >> 3) * 128 + x];
    uint8_t px = (byte >> (sy & 7)) & 1u;
    if (cpu->oled.invert) px ^= 1u;
    return px;
}

static void save_ppm(const ArduboyCPU *cpu, const char *path) {
    FILE *f = fopen(path, "wb");
    if (!f) return;
    fprintf(f, "P6\n128 64\n255\n");
    for (int y = 0; y < 64; y++) {
        for (int x = 0; x < 128; x++) {
            uint8_t c = get_pixel(cpu, x, y) ? 255u : 0u;
            uint8_t rgb[3] = {c, c, c};
            fwrite(rgb, 1, 3, f);
        }
    }
    fclose(f);
}

static void print_ascii(const ArduboyCPU *cpu) {
    /* 2x2 half-block / braille-like compact 64x32 preview */
    for (int y = 0; y < 64; y += 2) {
        for (int x = 0; x < 128; x += 2) {
            int on = get_pixel(cpu, x, y) + get_pixel(cpu, x + 1, y) +
                     get_pixel(cpu, x, y + 1) + get_pixel(cpu, x + 1, y + 1);
            putchar(on >= 3 ? '#' : on >= 1 ? '+' : '.');
        }
        putchar('\n');
    }
}

int main(int argc, char **argv) {
    int frames = (argc > 1) ? atoi(argv[1]) : 180;
    const char *out_ppm = (argc > 2) ? argv[2] : "frame.ppm";

    ArduboyCPU cpu;
    arduboy_init(&cpu, &GAME_SYMBOL);

    struct timespec t0, t1;
    clock_gettime(CLOCK_MONOTONIC, &t0);

    int dirty_frames = 0;
    for (int f = 0; f < frames; f++) {
        /* Tap A button briefly around frame 90 to advance past splash/title if needed */
        if (f >= 90 && f < 95) {
            arduboy_set_buttons(&cpu, AB_BTN_A);
        } else {
            arduboy_set_buttons(&cpu, 0);
        }
        cpu.fb_dirty = 0;
        arduboy_run_frame(&cpu, &GAME_SYMBOL);
        if (cpu.fb_dirty) dirty_frames++;
    }

    clock_gettime(CLOCK_MONOTONIC, &t1);
    double elapsed = (t1.tv_sec - t0.tv_sec) + (t1.tv_nsec - t0.tv_nsec) * 1e-9;
    double sim_secs = (double)cpu.total_cycles / (double)AVR_CPU_HZ;

    int lit_pixels = 0;
    for (int y = 0; y < 64; y++)
        for (int x = 0; x < 128; x++)
            lit_pixels += get_pixel(&cpu, x, y);

    printf("Game: %s\n", GAME_SYMBOL.name);
    printf("Frames: %d (dirty: %d), Cycles: %llu (%.2fs simulated in %.4fs host -> %.1fx realtime)\n",
           frames, dirty_frames, (unsigned long long)cpu.total_cycles,
           sim_secs, elapsed, sim_secs / (elapsed > 0 ? elapsed : 1e-9));
    printf("Display: on=%u invert=%u lit_pixels=%d/8192, PC=0x%04x, SP=0x%04x\n",
           cpu.oled.display_on, cpu.oled.invert, lit_pixels, cpu.pc, cpu.sp);

    save_ppm(&cpu, out_ppm);
    print_ascii(&cpu);
    return 0;
}
