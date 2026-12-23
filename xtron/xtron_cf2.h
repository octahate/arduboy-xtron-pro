#pragma once

#include <stdint.h>
#include <stddef.h>

/* Official MakeCode Arcade CF2 bootloader configuration keys (from pxt-common-packages/libs/base/configkeys.h) */
#define CFG_PIN_NAME_MSK         0x0000FFFFu
#define CFG_PIN_CONFIG_MSK       0xFFFF0000u
#define CFG_PIN_CONFIG_ACTIVE_LO 0x00010000u

#define CFG_PIN_BTN_A           4
#define CFG_PIN_BTN_B           5
#define CFG_PIN_SPEAKER_AMP     26
#define CFG_PIN_DISPLAY_SCK     32
#define CFG_PIN_DISPLAY_MISO    33
#define CFG_PIN_DISPLAY_MOSI    34
#define CFG_PIN_DISPLAY_CS      35
#define CFG_PIN_DISPLAY_DC      36
#define CFG_DISPLAY_WIDTH       37
#define CFG_DISPLAY_HEIGHT      38
#define CFG_DISPLAY_CFG0        39
#define CFG_DISPLAY_CFG1        40
#define CFG_DISPLAY_CFG2        41
#define CFG_PIN_DISPLAY_RST     43
#define CFG_PIN_DISPLAY_BL      44
#define CFG_PIN_BTN_LEFT        47
#define CFG_PIN_BTN_RIGHT       48
#define CFG_PIN_BTN_UP          49
#define CFG_PIN_BTN_DOWN        50
#define CFG_PIN_BTN_MENU        51
#define CFG_PIN_JACK_SND        65

#define CF2_MAGIC0 0x1e9e10f1u
#define CF2_MAGIC1 0x20227a79u

/* Exact MakeCode CF2 layout: 4 header words followed immediately by (key, value) pairs */
struct CF2ConfigTable {
    uint32_t magic0;
    uint32_t magic1;
    uint32_t usedEntries;
    uint32_t totalEntries;
    uint32_t pairs[2]; /* key, value pairs start at offset +16 */
};

static inline const CF2ConfigTable *cf2_find_table() {
    /* Scan full STM32F4 bootloader + config region (0x08000000 .. 0x08010000) on 4-byte boundaries */
    for (uint32_t addr = 0x08000000u; addr < 0x0800FFC0u; addr += 4u) {
        const uint32_t *p = (const uint32_t *)addr;
        if (p[0] == CF2_MAGIC0 && p[1] == CF2_MAGIC1) {
            return (const CF2ConfigTable *)p;
        }
    }
    return NULL;
}

static inline int32_t cf2_get(const CF2ConfigTable *tbl, uint32_t key, int32_t fallback) {
    if (!tbl) return fallback;
    uint32_t n = tbl->usedEntries;
    if (n > 256u) n = 256u;
    for (uint32_t i = 0; i < n; i++) {
        uint32_t k = tbl->pairs[i * 2u];
        if (k == 0) break;
        if (k == key) {
            return (int32_t)tbl->pairs[i * 2u + 1u];
        }
    }
    return fallback;
}
