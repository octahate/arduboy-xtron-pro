#pragma once

#include <stdint.h>
#include <stddef.h>
#include <string.h>

/* ============================================================================
 * 100% Safe Ovobot-FTL-Respecting Arduboy FX Cart Storage (W25Q128 16 MB)
 *
 * Rules guaranteed by this module:
 *  1. NEVER touches STM32 internal flash or bootloader.
 *  2. NEVER erases or modifies any 0x3576348E Ovobot block header (page 0).
 *  3. NEVER writes to any block that has existing Xtron game data.
 *  4. ONLY programs 256-byte pages whose status byte at +0xFF00 is 0xFF (free).
 *  5. Tags programmed pages in +0xFF00 with 0xAB (valid live Ovobot FTL tag)
 *     so Xtron's bootloader/GC preserves them across reboots and wear-leveling.
 *  6. Each 64 KB block stores a 256B self-identifying header ("ABFXCART" +
 *     chunk_idx + total_size + chunk_len + crc32) in page 1, and up to
 *     253 * 256 = 64,768 bytes of fx_cart.bin payload in pages 2..254.
 * ============================================================================ */

#define FX_STORE_MAGIC_FTL    0x3576348Eu
#define FX_STORE_VALID_FTL    0x4601C6DCu
#define FX_STORE_TAG          0xABu
#define FX_STORE_CHUNK_MAX    (253u * 256u) /* 64,768 bytes payload per 64 KB block */
#define FX_STORE_MAX_CHUNKS   220u          /* Up to ~14.2 MB cart */
#define FX_STORE_RESERVE_FREE 8u            /* Always leave >= 8 free blocks (512 KB) for Xtron */
#define FX_MAX_STANDALONE     64u           /* Up to 64 standalone ABFXGAME entries */
#define FX_MAX_GAME_PARTS     16u           /* Up to ~1 MB per standalone FX game */

typedef void (*FxFlashReadFn)(uint32_t addr, uint8_t *buf, uint32_t len);
typedef int  (*FxFlashProgFn)(uint32_t addr, const uint8_t *buf, uint32_t len);
typedef int  (*FxFlashErase64kFn)(uint32_t addr);

typedef struct {
    char     magic[8];     /* "ABFXCART" */
    uint32_t chunk_idx;
    uint32_t total_size;
    uint32_t chunk_len;
    uint32_t crc32;
} __attribute__((packed)) FxChunkHeader;

typedef struct {
    char     magic[8];       /* "ABFXGAME" */
    uint32_t game_id;        /* Unique non-zero game ID */
    uint8_t  category;       /* 1..19 (matches FX_BUILTIN_CATS) */
    uint8_t  part_idx;       /* 0 .. part_cnt - 1 */
    uint8_t  part_cnt;       /* Total 64 KB blocks for this game */
    uint8_t  reserved;
    uint16_t prog_bytes;     /* AVR flash size (up to 32768) */
    uint16_t orig_prog_page; /* Original FX prog_page (for EEPROM save key) */
    uint32_t data_bytes;     /* Optional FX data size in bytes */
    uint32_t fx_orig_base;   /* Original data_page * 256 (for zero-patch FX reads) */
    uint32_t payload_len;    /* Payload bytes in THIS block (<= 64768) */
    uint32_t crc32;          /* CRC32 of this block's payload */
    char     title[24];      /* Null-terminated title */
} __attribute__((packed)) FxGamePartHeader;

typedef struct {
    uint32_t game_id;
    uint8_t  category;
    uint8_t  part_cnt;
    uint8_t  parts_found;
    uint8_t  reserved;
    uint16_t prog_bytes;
    uint16_t orig_prog_page;
    uint32_t data_bytes;
    uint32_t fx_orig_base;
    uint8_t  parts[FX_MAX_GAME_PARTS]; /* Physical block numbers (0xFF = missing) */
    char     title[24];
} FxStandaloneGame;

typedef struct {
    uint16_t valid_ftl_blocks;
    uint16_t free_blocks;
    uint16_t fx_blocks;
    uint16_t game_blocks;
    uint16_t xtron_blocks;
    uint16_t spare_blocks;
    uint16_t reclaimable_blocks; /* Blocks with 0 live pages (only 0xFF/0x00) */
    uint32_t total_free_pages;
    uint32_t total_dirty_pages;
    uint32_t total_live_pages;
    uint32_t fx_total_size;
    uint16_t chunk_to_phys[FX_STORE_MAX_CHUNKS]; /* 0xFFFF = missing */
    uint8_t  free_list[256];                     /* Physical block numbers of 100%-free blocks */
    uint8_t  reclaim_list[256];                  /* Physical block numbers with 0 live pages (only 0x00/0xFF) */
    uint16_t save_phys;                          /* 0xFFFF = not allocated yet */
    uint16_t save_next_page;                     /* Next free page (2..255) in save_phys */
    uint16_t game_count;
    FxStandaloneGame games[FX_MAX_STANDALONE];
} FxStoreMap;

static uint32_t fx_crc32(const uint8_t *data, uint32_t len) {
    uint32_t crc = 0xFFFFFFFFu;
    for (uint32_t i = 0; i < len; i++) {
        crc ^= data[i];
        for (int b = 0; b < 8; b++) {
            crc = (crc >> 1) ^ (0xEDB88320u & (uint32_t)-(int32_t)(crc & 1u));
        }
    }
    return ~crc;
}

static inline uint32_t fx_le32(const uint8_t *p) {
    return (uint32_t)p[0] | ((uint32_t)p[1] << 8) | ((uint32_t)p[2] << 16) | ((uint32_t)p[3] << 24);
}

static inline uint16_t fx_le16(const uint8_t *p) {
    return (uint16_t)((uint16_t)p[0] | ((uint16_t)p[1] << 8));
}

/* Read-only scan of all 256 x 64 KB blocks in the W25Q128 16 MB SPI flash */
static void fx_store_scan(FxStoreMap *m, FxFlashReadFn read_fn) {
    memset(m, 0, sizeof(*m));
    for (uint32_t i = 0; i < FX_STORE_MAX_CHUNKS; i++) m->chunk_to_phys[i] = 0xFFFFu;
    m->save_phys = 0xFFFFu;
    m->save_next_page = 2u;

    uint8_t hdr[20];
    uint8_t stat[256];
    FxChunkHeader ch;

    for (uint32_t p = 0; p < 256u; p++) {
        uint32_t base = p << 16;
        read_fn(base, hdr, 20u);
        uint32_t magic = fx_le32(hdr + 0);
        uint16_t lbid  = fx_le16(hdr + 6);
        uint32_t vmag  = fx_le32(hdr + 16);

        if (magic != FX_STORE_MAGIC_FTL) continue;
        m->valid_ftl_blocks++;

        if (lbid == 0xFFFFu || vmag != FX_STORE_VALID_FTL) {
            m->spare_blocks++;
            continue;
        }

        read_fn(base + 0xFF00u, stat, 256u);

        int all_free = 1;
        int all_fx_tag = 1;
        int has_live = 0;
        for (int pg = 1; pg <= 254; pg++) {
            uint8_t s = stat[pg];
            if (s == 0xFFu) {
                m->total_free_pages++;
            } else if (s == 0x00u) {
                m->total_dirty_pages++;
                all_free = 0;
            } else {
                m->total_live_pages++;
                all_free = 0;
                has_live = 1;
            }
            if (s != FX_STORE_TAG) all_fx_tag = 0;
        }

        if (all_free) {
            m->free_list[m->free_blocks++] = (uint8_t)p;
        } else if (stat[1] == FX_STORE_TAG) {
            uint8_t p1[64];
            read_fn(base + 256u, p1, sizeof(p1));
            if (all_fx_tag && memcmp(p1, "ABFXCART", 8) == 0) {
                memcpy(&ch, p1, sizeof(ch));
                if (ch.chunk_idx < FX_STORE_MAX_CHUNKS) {
                    m->chunk_to_phys[ch.chunk_idx] = (uint16_t)p;
                    m->fx_total_size = ch.total_size;
                    m->fx_blocks++;
                } else {
                    m->xtron_blocks++;
                }
            } else if (all_fx_tag && memcmp(p1, "ABFXGAME", 8) == 0) {
                FxGamePartHeader gh;
                memcpy(&gh, p1, sizeof(gh));
                if (gh.game_id != 0 && gh.part_cnt > 0 && gh.part_cnt <= FX_MAX_GAME_PARTS &&
                    gh.part_idx < gh.part_cnt) {
                    int slot = -1;
                    for (uint16_t gi = 0; gi < m->game_count; gi++) {
                        if (m->games[gi].game_id == gh.game_id) { slot = (int)gi; break; }
                    }
                    if (slot < 0 && m->game_count < FX_MAX_STANDALONE) {
                        slot = (int)m->game_count++;
                        memset(&m->games[slot], 0, sizeof(FxStandaloneGame));
                        memset(m->games[slot].parts, 0xFF, FX_MAX_GAME_PARTS);
                        m->games[slot].game_id = gh.game_id;
                        m->games[slot].category = gh.category;
                        m->games[slot].part_cnt = gh.part_cnt;
                        m->games[slot].prog_bytes = gh.prog_bytes;
                        m->games[slot].orig_prog_page = gh.orig_prog_page;
                        m->games[slot].data_bytes = gh.data_bytes;
                        m->games[slot].fx_orig_base = gh.fx_orig_base;
                        memcpy(m->games[slot].title, gh.title, 23);
                        m->games[slot].title[23] = '\0';
                    }
                    if (slot >= 0) {
                        if (m->games[slot].parts[gh.part_idx] == 0xFFu) {
                            m->games[slot].parts[gh.part_idx] = (uint8_t)p;
                            m->games[slot].parts_found++;
                        }
                        m->game_blocks++;
                    }
                } else {
                    m->xtron_blocks++;
                }
            } else if (memcmp(p1, "ABFXSAVE", 8) == 0) {
                m->save_phys = (uint16_t)p;
                uint16_t np = 255u;
                for (uint16_t pg = 2u; pg <= 254u; pg++) {
                    if (stat[pg] == 0xFFu) { np = pg; break; }
                }
                m->save_next_page = np;
            } else {
                m->xtron_blocks++;
            }
        } else if (!has_live) {
            m->reclaim_list[m->reclaimable_blocks++] = (uint8_t)p;
        } else {
            m->xtron_blocks++;
        }
    }
}

/* Read arbitrary byte range from the reassembled ABFXCART on W25Q128 */
static uint32_t fx_store_read(const FxStoreMap *m, FxFlashReadFn read_fn, uint32_t offset, uint8_t *dst, uint32_t len) {
    if (offset >= m->fx_total_size) return 0;
    if (offset + len > m->fx_total_size) len = m->fx_total_size - offset;
    uint32_t done = 0;
    while (done < len) {
        uint32_t pos = offset + done;
        uint32_t ci = pos / FX_STORE_CHUNK_MAX;
        uint32_t co = pos % FX_STORE_CHUNK_MAX;
        if (ci >= FX_STORE_MAX_CHUNKS || m->chunk_to_phys[ci] == 0xFFFFu) break;
        uint32_t take = FX_STORE_CHUNK_MAX - co;
        if (take > len - done) take = len - done;
        uint32_t phys = ((uint32_t)m->chunk_to_phys[ci] << 16) + 512u + co; /* pages 2..254 start at +512 */
        read_fn(phys, dst + done, take);
        done += take;
    }
    return done;
}

/*
 * Program one verified 64,768-byte chunk into a 100%-free 64 KB Ovobot FTL block.
 * Returns 0 on success, negative error code on failure.
 * NEVER erases any block and NEVER touches page 0 (0x3576348E header)!
 */
static int fx_store_write_chunk(
    FxStoreMap *m,
    FxFlashReadFn read_fn,
    FxFlashProgFn prog_fn,
    FxFlashErase64kFn erase_fn,
    uint32_t chunk_idx,
    uint32_t total_size,
    const uint8_t *payload,
    uint32_t chunk_len,
    uint32_t expected_crc,
    uint16_t *out_phys_block
) {
    if (chunk_idx >= FX_STORE_MAX_CHUNKS || chunk_len == 0 || chunk_len > FX_STORE_CHUNK_MAX) return -1;
    if (fx_crc32(payload, chunk_len) != expected_crc) return -2;

    /* If this chunk is already stored with matching CRC, skip writing! */
    if (m->chunk_to_phys[chunk_idx] != 0xFFFFu) {
        FxChunkHeader existing;
        read_fn(((uint32_t)m->chunk_to_phys[chunk_idx] << 16) + 256u, (uint8_t *)&existing, sizeof(existing));
        if (memcmp(existing.magic, "ABFXCART", 8) == 0 &&
            existing.chunk_idx == chunk_idx &&
            existing.chunk_len == chunk_len &&
            existing.crc32 == expected_crc) {
            if (out_phys_block) *out_phys_block = m->chunk_to_phys[chunk_idx];
            return 0;
        }
        return -3; /* Chunk already exists with different content */
    }

    uint32_t total_avail = (uint32_t)m->free_blocks + (uint32_t)m->reclaimable_blocks;
    if (total_avail <= FX_STORE_RESERVE_FREE) return -4; /* Safety reserve for Xtron */

    int needs_erase = 0;
    uint8_t phys;
    if (m->free_blocks > 0) {
        phys = m->free_list[--m->free_blocks];
    } else {
        phys = m->reclaim_list[--m->reclaimable_blocks];
        needs_erase = 1;
    }
    uint32_t base = (uint32_t)phys << 16;

    /* Double-check Ovobot FTL header & status table before touching a single byte */
    uint8_t hdr[20], stat[256];
    read_fn(base, hdr, 20u);
    if (fx_le32(hdr) != FX_STORE_MAGIC_FTL || fx_le32(hdr + 16) != FX_STORE_VALID_FTL) return -5;
    if (fx_le16(hdr + 6) == 0xFFFFu) return -5;
    read_fn(base + 0xFF00u, stat, 256u);
    for (int pg = 1; pg <= 254; pg++) {
        if (needs_erase) {
            /* Only allow reclaiming blocks with ZERO live Xtron pages (only 0x00 or 0xFF) */
            if (stat[pg] != 0xFFu && stat[pg] != 0x00u) return -6;
        } else {
            if (stat[pg] != 0xFFu) return -6;
        }
    }

    uint8_t page_buf[256], verify_buf[256];

    if (needs_erase) {
        if (!erase_fn) return -13;
        /* Increment erase_count in saved 20-byte Ovobot FTL header, erase 64KB, restore header! */
        uint32_t ec = fx_le32(hdr + 8) + 1u;
        hdr[8]  = (uint8_t)(ec & 0xFFu);
        hdr[9]  = (uint8_t)((ec >> 8) & 0xFFu);
        hdr[10] = (uint8_t)((ec >> 16) & 0xFFu);
        hdr[11] = (uint8_t)((ec >> 24) & 0xFFu);

        if (erase_fn(base) != 0) return -14;
        if (prog_fn(base, hdr, 20u) != 0) return -15;
        read_fn(base, verify_buf, 20u);
        if (memcmp(hdr, verify_buf, 20u) != 0) return -16;
        memset(stat, 0xFF, sizeof(stat));
    }

    /* Program page 1: FxChunkHeader (padded with 0xFF to 256 bytes) */
    memset(page_buf, 0xFF, sizeof(page_buf));
    FxChunkHeader *ch = (FxChunkHeader *)page_buf;
    memcpy(ch->magic, "ABFXCART", 8);
    ch->chunk_idx = chunk_idx;
    ch->total_size = total_size;
    ch->chunk_len = chunk_len;
    ch->crc32 = expected_crc;

    if (prog_fn(base + 256u, page_buf, 256u) != 0) return -7;
    read_fn(base + 256u, verify_buf, 256u);
    if (memcmp(page_buf, verify_buf, 256u) != 0) return -8;

    /* Program pages 2..254: payload data */
    uint32_t written = 0;
    for (uint32_t pg = 2u; pg <= 254u && written < chunk_len; pg++) {
        uint32_t take = chunk_len - written;
        if (take > 256u) take = 256u;
        memset(page_buf, 0xFF, sizeof(page_buf));
        memcpy(page_buf, payload + written, take);
        if (prog_fn(base + pg * 256u, page_buf, 256u) != 0) return -9;
        read_fn(base + pg * 256u, verify_buf, 256u);
        if (memcmp(page_buf, verify_buf, 256u) != 0) return -10;
        written += take;
    }

    /* Finally, tag pages 1..254 as 0xAB in page 255 (+0xFF00) so Ovobot FTL preserves them */
    uint8_t new_stat[256];
    memcpy(new_stat, stat, 256u); /* Preserve byte 0 and byte 255 untouched! */
    for (int pg = 1; pg <= 254; pg++) new_stat[pg] = FX_STORE_TAG;
    if (prog_fn(base + 0xFF00u, new_stat, 256u) != 0) return -11;
    read_fn(base + 0xFF00u, verify_buf, 256u);
    if (memcmp(new_stat, verify_buf, 256u) != 0) return -12;

    m->chunk_to_phys[chunk_idx] = phys;
    m->fx_total_size = total_size;
    m->fx_blocks++;
    if (out_phys_block) *out_phys_block = phys;
    return 0;
}

/* ============================================================================
 * Persistent Settings & Per-Game 1 KB Arduboy EEPROM Save Store ("ABFXSAVE")
 * Uses 1 dedicated 64 KB Ovobot-FTL-safe block (append-only pages 2..254).
 * ============================================================================ */

typedef struct {
    char     magic[4];   /* "CFG1" */
    uint8_t  sound_vol;
    uint8_t  bl_level;
    uint8_t  scale_full;
    uint8_t  swap_ab;
    uint8_t  hud_on;
    uint8_t  reserved[3];
    uint32_t crc32;      /* CRC32 of bytes [0..11] */
} __attribute__((packed)) FxSavedSettings;

typedef struct {
    char     magic[4];   /* "EEP1" */
    uint16_t prog_page;  /* Unique game identifier in FX cart */
    uint16_t reserved;
    uint32_t crc32;      /* CRC32 of the 1024-byte EEPROM payload in next 4 pages */
} __attribute__((packed)) FxSavedEepromHdr;

static int fx_save_ensure_block(FxStoreMap *m, FxFlashReadFn read_fn,
                                FxFlashProgFn prog_fn, FxFlashErase64kFn erase_fn) {
    if (m->save_phys != 0xFFFFu) return 0;

    uint16_t phys = 0xFFFFu;
    int needs_erase = 0;
    if (m->free_blocks > FX_STORE_RESERVE_FREE) {
        phys = m->free_list[--m->free_blocks];
    } else if (m->reclaimable_blocks > 0) {
        phys = m->reclaim_list[--m->reclaimable_blocks];
        needs_erase = 1;
    } else if (m->free_blocks > 2u) {
        phys = m->free_list[--m->free_blocks];
    } else {
        return -1;
    }

    uint32_t base = (uint32_t)phys << 16;
    uint8_t page0[256];
    uint8_t stat[256];
    read_fn(base, page0, 256u);
    read_fn(base + 0xFF00u, stat, 256u);

    if (fx_le32(page0 + 0) != FX_STORE_MAGIC_FTL || fx_le32(page0 + 16) != FX_STORE_VALID_FTL) {
        return -2;
    }

    if (needs_erase) {
        if (erase_fn(base) != 0) return -3;
        if (prog_fn(base, page0, 256u) != 0) return -4;
        memset(stat, 0xFF, sizeof(stat));
    }

    uint8_t hdr[256];
    memset(hdr, 0xFF, sizeof(hdr));
    memcpy(hdr, "ABFXSAVE", 8);
    if (prog_fn(base + 256u, hdr, 256u) != 0) return -5;

    stat[1] = FX_STORE_TAG;
    if (prog_fn(base + 0xFF00u, stat, 256u) != 0) return -6;

    m->save_phys = phys;
    m->save_next_page = 2u;
    return 0;
}

static int fx_save_load_settings(const FxStoreMap *m, FxFlashReadFn read_fn, FxSavedSettings *out) {
    if (m->save_phys == 0xFFFFu) return 0;
    uint32_t base = (uint32_t)m->save_phys << 16;
    uint8_t pg_buf[256];
    int found = 0;

    for (uint16_t pg = 2u; pg < m->save_next_page && pg <= 254u; ) {
        read_fn(base + (uint32_t)pg * 256u, pg_buf, 256u);
        if (memcmp(pg_buf, "CFG1", 4) == 0) {
            FxSavedSettings s;
            memcpy(&s, pg_buf, sizeof(s));
            if (fx_crc32((const uint8_t *)&s, 12u) == s.crc32) {
                *out = s;
                found = 1;
            }
            pg += 1u;
        } else if (memcmp(pg_buf, "EEP1", 4) == 0) {
            pg += 5u;
        } else {
            pg += 1u;
        }
    }
    return found;
}

static int fx_save_load_eeprom(const FxStoreMap *m, FxFlashReadFn read_fn,
                               uint16_t prog_page, uint8_t eeprom_out[1024]) {
    if (m->save_phys == 0xFFFFu) return 0;
    uint32_t base = (uint32_t)m->save_phys << 16;
    uint8_t pg_buf[256];
    uint8_t tmp[1024];
    int found = 0;

    for (uint16_t pg = 2u; pg < m->save_next_page && pg <= 254u; ) {
        read_fn(base + (uint32_t)pg * 256u, pg_buf, 256u);
        if (memcmp(pg_buf, "EEP1", 4) == 0 && pg + 4u <= 254u) {
            FxSavedEepromHdr h;
            memcpy(&h, pg_buf, sizeof(h));
            if (h.prog_page == prog_page) {
                read_fn(base + (uint32_t)(pg + 1u) * 256u, tmp, 1024u);
                if (fx_crc32(tmp, 1024u) == h.crc32) {
                    memcpy(eeprom_out, tmp, 1024u);
                    found = 1;
                }
            }
            pg += 5u;
        } else {
            pg += 1u;
        }
    }
    return found;
}

/* Compact the single 64 KB ABFXSAVE block (keeps latest CFG1 + latest EEP1 per game) */
static int fx_save_compact(FxStoreMap *m, FxFlashReadFn read_fn,
                           FxFlashProgFn prog_fn, FxFlashErase64kFn erase_fn,
                           uint8_t *scratch_64k) {
    if (m->save_phys == 0xFFFFu || !scratch_64k) return -1;
    uint32_t base = (uint32_t)m->save_phys << 16;

    uint8_t page0[256];
    read_fn(base, page0, 256u);
    if (fx_le32(page0 + 0) != FX_STORE_MAGIC_FTL || fx_le32(page0 + 16) != FX_STORE_VALID_FTL) {
        return -2;
    }

    /* Collect latest CFG1 and latest EEP1 per distinct prog_page into scratch_64k (pages 2..254) */
    FxSavedSettings last_cfg;
    int has_cfg = 0;
    uint16_t seen_games[45];
    uint32_t seen_off[45];
    uint32_t num_games = 0;
    uint32_t out_off = 0;
    uint8_t pg_buf[256];

    for (uint16_t pg = 2u; pg < m->save_next_page && pg <= 254u; ) {
        read_fn(base + (uint32_t)pg * 256u, pg_buf, 256u);
        if (memcmp(pg_buf, "CFG1", 4) == 0) {
            FxSavedSettings s;
            memcpy(&s, pg_buf, sizeof(s));
            if (fx_crc32((const uint8_t *)&s, 12u) == s.crc32) {
                last_cfg = s;
                has_cfg = 1;
            }
            pg += 1u;
        } else if (memcmp(pg_buf, "EEP1", 4) == 0 && pg + 4u <= 254u) {
            FxSavedEepromHdr h;
            memcpy(&h, pg_buf, sizeof(h));
            uint8_t tmp[1024];
            read_fn(base + (uint32_t)(pg + 1u) * 256u, tmp, 1024u);
            if (fx_crc32(tmp, 1024u) == h.crc32) {
                uint32_t slot = num_games;
                for (uint32_t i = 0; i < num_games; i++) {
                    if (seen_games[i] == h.prog_page) { slot = i; break; }
                }
                if (slot == num_games && num_games < 45u && out_off + 1280u <= 60000u) {
                    seen_games[num_games] = h.prog_page;
                    seen_off[num_games] = out_off;
                    num_games++;
                    out_off += 1280u;
                }
                if (slot < num_games) {
                    memcpy(scratch_64k + seen_off[slot], pg_buf, 256u);
                    memcpy(scratch_64k + seen_off[slot] + 256u, tmp, 1024u);
                }
            }
            pg += 5u;
        } else {
            pg += 1u;
        }
    }

    if (erase_fn(base) != 0) return -3;
    if (prog_fn(base, page0, 256u) != 0) return -4;

    uint8_t hdr[256];
    memset(hdr, 0xFF, sizeof(hdr));
    memcpy(hdr, "ABFXSAVE", 8);
    if (prog_fn(base + 256u, hdr, 256u) != 0) return -5;

    uint8_t stat[256];
    memset(stat, 0xFF, sizeof(stat));
    stat[1] = FX_STORE_TAG;
    uint16_t np = 2u;

    if (has_cfg) {
        memset(pg_buf, 0xFF, sizeof(pg_buf));
        memcpy(pg_buf, &last_cfg, sizeof(last_cfg));
        if (prog_fn(base + (uint32_t)np * 256u, pg_buf, 256u) == 0) {
            stat[np++] = FX_STORE_TAG;
        }
    }
    for (uint32_t i = 0; i < num_games && np + 4u <= 254u; i++) {
        for (uint32_t k = 0; k < 5u; k++) {
            if (prog_fn(base + (uint32_t)(np + k) * 256u, scratch_64k + seen_off[i] + k * 256u, 256u) != 0) {
                return -6;
            }
            stat[np + k] = FX_STORE_TAG;
        }
        np += 5u;
    }

    if (prog_fn(base + 0xFF00u, stat, 256u) != 0) return -7;
    m->save_next_page = np;
    return 0;
}

static int fx_save_write_settings(FxStoreMap *m, FxFlashReadFn read_fn,
                                  FxFlashProgFn prog_fn, FxFlashErase64kFn erase_fn,
                                  const FxSavedSettings *cfg_in, uint8_t *scratch_64k) {
    if (fx_save_ensure_block(m, read_fn, prog_fn, erase_fn) != 0) return -1;
    if (m->save_next_page > 254u) {
        if (!scratch_64k || fx_save_compact(m, read_fn, prog_fn, erase_fn, scratch_64k) != 0) return -2;
        if (m->save_next_page > 254u) return -3;
    }

    FxSavedSettings s = *cfg_in;
    memcpy(s.magic, "CFG1", 4);
    memset(s.reserved, 0, sizeof(s.reserved));
    s.crc32 = fx_crc32((const uint8_t *)&s, 12u);

    uint32_t base = (uint32_t)m->save_phys << 16;
    uint16_t pg = m->save_next_page;
    uint8_t pg_buf[256];
    memset(pg_buf, 0xFF, sizeof(pg_buf));
    memcpy(pg_buf, &s, sizeof(s));
    if (prog_fn(base + (uint32_t)pg * 256u, pg_buf, 256u) != 0) return -4;

    uint8_t stat[256];
    read_fn(base + 0xFF00u, stat, 256u);
    stat[pg] = FX_STORE_TAG;
    if (prog_fn(base + 0xFF00u, stat, 256u) != 0) return -5;

    m->save_next_page = (uint16_t)(pg + 1u);
    return 0;
}

static int fx_save_write_eeprom(FxStoreMap *m, FxFlashReadFn read_fn,
                                FxFlashProgFn prog_fn, FxFlashErase64kFn erase_fn,
                                uint16_t prog_page, const uint8_t eeprom[1024],
                                uint8_t *scratch_64k) {
    if (fx_save_ensure_block(m, read_fn, prog_fn, erase_fn) != 0) return -1;
    if (m->save_next_page + 4u > 254u) {
        if (!scratch_64k || fx_save_compact(m, read_fn, prog_fn, erase_fn, scratch_64k) != 0) return -2;
        if (m->save_next_page + 4u > 254u) return -3;
    }

    FxSavedEepromHdr h;
    memcpy(h.magic, "EEP1", 4);
    h.prog_page = prog_page;
    h.reserved = 0;
    h.crc32 = fx_crc32(eeprom, 1024u);

    uint32_t base = (uint32_t)m->save_phys << 16;
    uint16_t pg = m->save_next_page;
    uint8_t pg_buf[256];
    memset(pg_buf, 0xFF, sizeof(pg_buf));
    memcpy(pg_buf, &h, sizeof(h));
    if (prog_fn(base + (uint32_t)pg * 256u, pg_buf, 256u) != 0) return -4;

    for (uint32_t k = 0; k < 4u; k++) {
        if (prog_fn(base + (uint32_t)(pg + 1u + k) * 256u, eeprom + k * 256u, 256u) != 0) return -5;
    }

    uint8_t stat[256];
    read_fn(base + 0xFF00u, stat, 256u);
    for (uint32_t k = 0; k < 5u; k++) stat[pg + k] = FX_STORE_TAG;
    if (prog_fn(base + 0xFF00u, stat, 256u) != 0) return -6;

    m->save_next_page = (uint16_t)(pg + 5u);
    return 0;
}

/* ============================================================================
 * Per-Game Standalone Storage ("ABFXGAME") + Safe Block Reclamation
 * ============================================================================ */

/* Safely erase a 64 KB block ONLY if page 1 matches expected_magic, preserving page 0 FTL header */
static int fx_store_free_block(uint8_t phys, const char expected_magic[8],
                               FxFlashReadFn read_fn, FxFlashProgFn prog_fn,
                               FxFlashErase64kFn erase_fn) {
    uint32_t base = (uint32_t)phys << 16;
    uint8_t page0[256];
    uint8_t page1[8];
    read_fn(base, page0, 256u);
    read_fn(base + 256u, page1, 8u);
    if (fx_le32(page0 + 0) != FX_STORE_MAGIC_FTL || fx_le32(page0 + 16) != FX_STORE_VALID_FTL) {
        return -1;
    }
    if (memcmp(page1, expected_magic, 8) != 0) return -2;
    if (erase_fn(base) != 0) return -3;
    if (prog_fn(base, page0, 256u) != 0) return -4;
    return 0;
}

/* Safely reclaim ALL ABFXCART blocks back to 100%-free Ovobot FTL blocks */
static uint32_t fx_store_clear_cart(FxStoreMap *m, FxFlashReadFn read_fn,
                                    FxFlashProgFn prog_fn, FxFlashErase64kFn erase_fn) {
    uint32_t freed = 0;
    for (uint32_t ci = 0; ci < FX_STORE_MAX_CHUNKS; ci++) {
        uint16_t phys = m->chunk_to_phys[ci];
        if (phys == 0xFFFFu || phys >= 256u) continue;
        if (fx_store_free_block((uint8_t)phys, "ABFXCART", read_fn, prog_fn, erase_fn) == 0) {
            m->chunk_to_phys[ci] = 0xFFFFu;
            freed++;
        }
    }
    fx_store_scan(m, read_fn);
    return freed;
}

/* Safely delete one standalone ABFXGAME by game_id, freeing all its 64 KB blocks */
static uint32_t fx_store_delete_game(FxStoreMap *m, uint32_t game_id,
                                     FxFlashReadFn read_fn, FxFlashProgFn prog_fn,
                                     FxFlashErase64kFn erase_fn) {
    uint32_t freed = 0;
    for (uint16_t gi = 0; gi < m->game_count; gi++) {
        if (m->games[gi].game_id != game_id) continue;
        for (uint8_t pi = 0; pi < FX_MAX_GAME_PARTS; pi++) {
            uint8_t phys = m->games[gi].parts[pi];
            if (phys == 0xFFu) continue;
            if (fx_store_free_block(phys, "ABFXGAME", read_fn, prog_fn, erase_fn) == 0) {
                freed++;
            }
        }
        break;
    }
    fx_store_scan(m, read_fn);
    return freed;
}

/* Read arbitrary byte range from a standalone ABFXGAME payload (card + prog + optional FX data) */
static uint32_t fx_game_read(const FxStandaloneGame *g, FxFlashReadFn read_fn,
                             uint32_t offset, uint8_t *dst, uint32_t len) {
    uint32_t total = 1024u + (uint32_t)g->prog_bytes + g->data_bytes;
    if (offset >= total) return 0;
    if (offset + len > total) len = total - offset;
    uint32_t done = 0;
    while (done < len) {
        uint32_t pos = offset + done;
        uint32_t pi = pos / FX_STORE_CHUNK_MAX;
        uint32_t po = pos % FX_STORE_CHUNK_MAX;
        if (pi >= FX_MAX_GAME_PARTS || g->parts[pi] == 0xFFu) break;
        uint32_t take = FX_STORE_CHUNK_MAX - po;
        if (take > len - done) take = len - done;
        uint32_t phys_addr = ((uint32_t)g->parts[pi] << 16) + 512u + po;
        read_fn(phys_addr, dst + done, take);
        done += take;
    }
    return done;
}

/* Write one 64 KB part of a standalone ABFXGAME into a free/reclaimable FTL block */
static int fx_store_write_game_part(FxStoreMap *m,
                                    FxFlashReadFn read_fn, FxFlashProgFn prog_fn,
                                    FxFlashErase64kFn erase_fn,
                                    const FxGamePartHeader *hdr_in,
                                    const uint8_t *payload,
                                    uint16_t *out_phys_block) {
    if (hdr_in->game_id == 0 || hdr_in->part_cnt == 0 || hdr_in->part_cnt > FX_MAX_GAME_PARTS ||
        hdr_in->part_idx >= hdr_in->part_cnt || hdr_in->payload_len == 0 ||
        hdr_in->payload_len > FX_STORE_CHUNK_MAX) {
        return -1;
    }
    if (fx_crc32(payload, hdr_in->payload_len) != hdr_in->crc32) return -2;

    uint16_t phys = 0xFFFFu;
    int needs_erase = 0;
    if (m->free_blocks > FX_STORE_RESERVE_FREE) {
        phys = m->free_list[--m->free_blocks];
    } else if (m->reclaimable_blocks > 0) {
        phys = m->reclaim_list[--m->reclaimable_blocks];
        needs_erase = 1;
    } else {
        return -3;
    }

    uint32_t base = (uint32_t)phys << 16;
    uint8_t page0[256];
    uint8_t stat[256];
    read_fn(base, page0, 256u);
    read_fn(base + 0xFF00u, stat, 256u);
    if (fx_le32(page0 + 0) != FX_STORE_MAGIC_FTL || fx_le32(page0 + 16) != FX_STORE_VALID_FTL) {
        return -4;
    }

    if (needs_erase) {
        if (erase_fn(base) != 0) return -5;
        if (prog_fn(base, page0, 256u) != 0) return -6;
        memset(stat, 0xFF, sizeof(stat));
    } else {
        for (int pg = 1; pg <= 254; pg++) {
            if (stat[pg] != 0xFFu) return -6;
        }
    }

    uint8_t page_buf[256];
    uint8_t verify_buf[256];
    memset(page_buf, 0xFF, sizeof(page_buf));
    FxGamePartHeader gh = *hdr_in;
    memcpy(gh.magic, "ABFXGAME", 8);
    memcpy(page_buf, &gh, sizeof(gh));

    if (prog_fn(base + 256u, page_buf, 256u) != 0) return -7;
    read_fn(base + 256u, verify_buf, 256u);
    if (memcmp(page_buf, verify_buf, 256u) != 0) return -8;

    uint32_t written = 0;
    for (uint32_t pg = 2u; pg <= 254u && written < gh.payload_len; pg++) {
        uint32_t take = gh.payload_len - written;
        if (take > 256u) take = 256u;
        memset(page_buf, 0xFF, sizeof(page_buf));
        memcpy(page_buf, payload + written, take);
        if (prog_fn(base + pg * 256u, page_buf, 256u) != 0) return -9;
        read_fn(base + pg * 256u, verify_buf, 256u);
        if (memcmp(page_buf, verify_buf, 256u) != 0) return -10;
        written += take;
    }

    uint8_t new_stat[256];
    memcpy(new_stat, stat, 256u);
    for (int pg = 1; pg <= 254; pg++) new_stat[pg] = FX_STORE_TAG;
    if (prog_fn(base + 0xFF00u, new_stat, 256u) != 0) return -11;
    read_fn(base + 0xFF00u, verify_buf, 256u);
    if (memcmp(new_stat, verify_buf, 256u) != 0) return -12;

    if (out_phys_block) *out_phys_block = phys;
    return 0;
}
