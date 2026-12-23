#pragma once

#include <stdint.h>
#include <stddef.h>
#include <string.h>

/* ============================================================================
 * Minimal Read-Only FAT12 / FAT16 / FAT32 + Arduboy FX Cart Reader
 * Zero writes, supports 512B and 4096B sectors, MBR or superfloppy, and
 * builds an O(1) cluster map for fast random-access FX streaming.
 * ============================================================================ */

typedef void (*FatReadFn)(void *ctx, uint32_t byte_addr, uint8_t *buf, uint32_t len);

#define FAT_MAX_CLUSTERS 4096u  /* 4096 * 4KB = 16MB max file size */

typedef struct {
    FatReadFn read_fn;
    void *ctx;

    uint8_t  fat_type;        /* 0=none, 12=FAT12, 16=FAT16, 32=FAT32 */
    uint32_t part_lba_bytes;  /* Byte offset of partition start */
    uint16_t bytes_per_sec;
    uint8_t  secs_per_clus;
    uint32_t clus_bytes;
    uint32_t fat_start_bytes;
    uint32_t fat_size_bytes;
    uint32_t root_start_bytes; /* FAT12/16 root dir byte offset */
    uint32_t root_dir_bytes;   /* FAT12/16 root dir size in bytes */
    uint32_t root_cluster;     /* FAT32 root cluster */
    uint32_t data_start_bytes;
    uint32_t total_clusters;
} FatVolume;

typedef struct {
    char     name[13];        /* "FILENAME.EXT" */
    uint8_t  attr;
    uint32_t first_cluster;
    uint32_t size;
} FatDirEntry;

typedef struct {
    const FatVolume *vol;
    uint32_t size;
    uint32_t num_clusters;
    uint32_t clusters[FAT_MAX_CLUSTERS];
} FatFile;

typedef struct {
    uint16_t header_page;     /* Title 128x64 bitmap is at (header_page + 1) * 256 (1024 bytes) */
    uint16_t prog_page;
    uint16_t data_page;
    uint16_t prog_bytes;
    uint8_t  category;
    char     title[20];
} FXGameEntry;

typedef struct {
    uint16_t header_page;     /* Category cover 128x64 bitmap is at (header_page + 1) * 256 */
    uint16_t first_game_idx;  /* Index in g_fx_games[] of first game in this category */
    uint16_t game_count;
    uint8_t  category;
    char     title[20];
} FXCategoryEntry;

static inline uint16_t fat_le16(const uint8_t *p) {
    return (uint16_t)((uint16_t)p[0] | ((uint16_t)p[1] << 8));
}

static inline uint32_t fat_le32(const uint8_t *p) {
    return (uint32_t)p[0] | ((uint32_t)p[1] << 8) | ((uint32_t)p[2] << 16) | ((uint32_t)p[3] << 24);
}

static inline uint16_t fat_be16(const uint8_t *p) {
    return (uint16_t)(((uint16_t)p[0] << 8) | (uint16_t)p[1]);
}

static int fat_is_valid_bpb(const uint8_t *sec) {
    if (sec[510] != 0x55u || sec[511] != 0xAAu) return 0;
    uint16_t bps = fat_le16(sec + 11);
    if (bps != 512u && bps != 1024u && bps != 2048u && bps != 4096u) return 0;
    uint8_t spc = sec[13];
    if (spc == 0 || (spc & (spc - 1u)) != 0) return 0;
    uint8_t nfats = sec[16];
    if (nfats == 0 || nfats > 2) return 0;
    uint16_t rsvd = fat_le16(sec + 14);
    if (rsvd == 0) return 0;
    return 1;
}

static int fat_mount_at(FatVolume *vol, FatReadFn read_fn, void *ctx, uint32_t base_off) {
    memset(vol, 0, sizeof(*vol));
    vol->read_fn = read_fn;
    vol->ctx = ctx;

    uint8_t sec[512];
    read_fn(ctx, base_off, sec, 512);

    uint32_t part_off = base_off;
    if (!fat_is_valid_bpb(sec)) {
        if (base_off != 0) return 0;
        /* Check MBR partition table (entries at 0x1BE, 0x1CE, 0x1DE, 0x1EE) */
        if (sec[510] != 0x55u || sec[511] != 0xAAu) return 0;
        int found = 0;
        for (int p = 0; p < 4; p++) {
            uint8_t ptype = sec[0x1BE + p * 16 + 4];
            uint32_t lba = fat_le32(sec + 0x1BE + p * 16 + 8);
            if (ptype != 0 && lba > 0 && lba < 32768u) {
                /* Try 512-byte LBA first, then 4096-byte LBA */
                read_fn(ctx, lba * 512u, sec, 512);
                if (fat_is_valid_bpb(sec)) {
                    part_off = lba * 512u;
                    found = 1;
                    break;
                }
                read_fn(ctx, lba * 4096u, sec, 512);
                if (fat_is_valid_bpb(sec)) {
                    part_off = lba * 4096u;
                    found = 1;
                    break;
                }
            }
        }
        if (!found) return 0;
    }

    uint16_t bps = fat_le16(sec + 11);
    uint8_t  spc = sec[13];
    uint16_t rsvd = fat_le16(sec + 14);
    uint8_t  nfats = sec[16];
    uint16_t root_ents = fat_le16(sec + 17);
    uint32_t tot_sec = fat_le16(sec + 19);
    if (tot_sec == 0) tot_sec = fat_le32(sec + 32);
    uint32_t fat_sz = fat_le16(sec + 22);
    if (fat_sz == 0) fat_sz = fat_le32(sec + 36);

    uint32_t root_secs = ((uint32_t)root_ents * 32u + (bps - 1u)) / bps;
    uint32_t data_secs = tot_sec - (rsvd + nfats * fat_sz + root_secs);
    uint32_t tot_clus = data_secs / spc;

    vol->part_lba_bytes = part_off;
    vol->bytes_per_sec = bps;
    vol->secs_per_clus = spc;
    vol->clus_bytes = (uint32_t)bps * (uint32_t)spc;
    vol->fat_start_bytes = part_off + (uint32_t)rsvd * bps;
    vol->fat_size_bytes = fat_sz * bps;
    vol->root_start_bytes = vol->fat_start_bytes + nfats * vol->fat_size_bytes;
    vol->root_dir_bytes = root_secs * bps;
    vol->data_start_bytes = vol->root_start_bytes + vol->root_dir_bytes;
    vol->total_clusters = tot_clus;

    if (tot_clus < 4085u) {
        vol->fat_type = 12;
    } else if (tot_clus < 65525u) {
        vol->fat_type = 16;
    } else {
        vol->fat_type = 32;
        vol->root_cluster = fat_le32(sec + 44);
    }
    return 1;
}

static int fat_mount(FatVolume *vol, FatReadFn read_fn, void *ctx) {
    return fat_mount_at(vol, read_fn, ctx, 0);
}

static uint32_t fat_next_cluster(const FatVolume *vol, uint32_t c) {
    uint8_t b[4];
    if (vol->fat_type == 12) {
        uint32_t off = c + (c >> 1);
        vol->read_fn(vol->ctx, vol->fat_start_bytes + off, b, 2);
        uint16_t v = fat_le16(b);
        v = (c & 1u) ? (v >> 4) : (v & 0x0FFFu);
        return (v >= 0x0FF8u) ? 0xFFFFFFFFu : (uint32_t)v;
    } else if (vol->fat_type == 16) {
        vol->read_fn(vol->ctx, vol->fat_start_bytes + c * 2u, b, 2);
        uint16_t v = fat_le16(b);
        return (v >= 0xFFF8u) ? 0xFFFFFFFFu : (uint32_t)v;
    } else {
        vol->read_fn(vol->ctx, vol->fat_start_bytes + c * 4u, b, 4);
        uint32_t v = fat_le32(b) & 0x0FFFFFFFu;
        return (v >= 0x0FFFFFF8u) ? 0xFFFFFFFFu : v;
    }
}

static void fat_format_83(const uint8_t *e, char out[13]) {
    int p = 0;
    for (int i = 0; i < 8; i++) {
        if (e[i] != ' ') out[p++] = (char)e[i];
    }
    if (e[8] != ' ' || e[9] != ' ' || e[10] != ' ') {
        out[p++] = '.';
        for (int i = 8; i < 11; i++) {
            if (e[i] != ' ') out[p++] = (char)e[i];
        }
    }
    out[p] = '\0';
}

/* List up to `max_out` entries from the root directory. Returns count found. */
static uint32_t fat_list_root(const FatVolume *vol, FatDirEntry *out, uint32_t max_out) {
    uint32_t count = 0;
    uint8_t buf[512];

    if (vol->fat_type == 12 || vol->fat_type == 16) {
        for (uint32_t off = 0; off < vol->root_dir_bytes && count < max_out; off += 512u) {
            uint32_t chunk = (vol->root_dir_bytes - off > 512u) ? 512u : (vol->root_dir_bytes - off);
            vol->read_fn(vol->ctx, vol->root_start_bytes + off, buf, chunk);
            for (uint32_t i = 0; i < chunk && count < max_out; i += 32u) {
                const uint8_t *e = buf + i;
                if (e[0] == 0x00u) return count;
                if (e[0] == 0xE5u) continue;
                uint8_t attr = e[11];
                if ((attr & 0x0Fu) == 0x0Fu || (attr & 0x08u)) continue; /* LFN or Volume ID */
                fat_format_83(e, out[count].name);
                out[count].attr = attr;
                out[count].first_cluster = (uint32_t)fat_le16(e + 26);
                out[count].size = fat_le32(e + 28);
                count++;
            }
        }
    } else if (vol->fat_type == 32) {
        uint32_t c = vol->root_cluster;
        uint32_t guard = 0;
        while (c >= 2u && c < 0x0FFFFFF8u && count < max_out && guard++ < 64u) {
            uint32_t base = vol->data_start_bytes + (c - 2u) * vol->clus_bytes;
            for (uint32_t off = 0; off < vol->clus_bytes && count < max_out; off += 512u) {
                uint32_t chunk = (vol->clus_bytes - off > 512u) ? 512u : (vol->clus_bytes - off);
                vol->read_fn(vol->ctx, base + off, buf, chunk);
                for (uint32_t i = 0; i < chunk && count < max_out; i += 32u) {
                    const uint8_t *e = buf + i;
                    if (e[0] == 0x00u) return count;
                    if (e[0] == 0xE5u) continue;
                    uint8_t attr = e[11];
                    if ((attr & 0x0Fu) == 0x0Fu || (attr & 0x08u)) continue;
                    fat_format_83(e, out[count].name);
                    out[count].attr = attr;
                    out[count].first_cluster = ((uint32_t)fat_le16(e + 20) << 16) | (uint32_t)fat_le16(e + 26);
                    out[count].size = fat_le32(e + 28);
                    count++;
                }
            }
            c = fat_next_cluster(vol, c);
        }
    }
    return count;
}

static int fat_open_file(const FatVolume *vol, const FatDirEntry *ent, FatFile *f) {
    f->vol = vol;
    f->size = ent->size;
    f->num_clusters = 0;
    uint32_t c = ent->first_cluster;
    while (c >= 2u && c < 0x0FFFFFF8u && f->num_clusters < FAT_MAX_CLUSTERS) {
        f->clusters[f->num_clusters++] = c;
        c = fat_next_cluster(vol, c);
    }
    return f->num_clusters > 0;
}

static uint32_t fat_file_read(const FatFile *f, uint32_t offset, uint8_t *dst, uint32_t len) {
    if (offset >= f->size) return 0;
    if (offset + len > f->size) len = f->size - offset;
    uint32_t done = 0;
    uint32_t cb = f->vol->clus_bytes;
    while (done < len) {
        uint32_t pos = offset + done;
        uint32_t ci = pos / cb;
        uint32_t co = pos % cb;
        if (ci >= f->num_clusters) break;
        uint32_t take = cb - co;
        if (take > len - done) take = len - done;
        uint32_t phys = f->vol->data_start_bytes + (f->clusters[ci] - 2u) * cb + co;
        f->vol->read_fn(f->vol->ctx, phys, dst + done, take);
        done += take;
    }
    return done;
}

/* Scan an Arduboy FX cart image inside a FatFile and populate `games[0..max_games-1]`. */
static uint32_t fx_scan_cart(const FatFile *f, FXGameEntry *games, uint32_t max_games) {
    uint8_t h[256];
    uint32_t page = 0;
    uint32_t count = 0;
    uint32_t guard = 0;

    while ((page + 1u) * 256u <= f->size && guard++ < 512u) {
        if (fat_file_read(f, page * 256u, h, 256u) != 256u) break;
        if (memcmp(h, "ARDUBOY", 7) != 0) break;

        uint8_t cat = h[7];
        uint16_t next_p = fat_be16(h + 10);
        uint16_t prog_bytes = (uint16_t)h[14] * 128u;
        uint16_t prog_p = fat_be16(h + 15);
        uint16_t data_p = fat_be16(h + 17);

        if (cat > 0 && prog_bytes > 0 && count < max_games) {
            FXGameEntry *g = &games[count++];
            g->header_page = (uint16_t)page;
            g->prog_page = prog_p;
            g->data_page = data_p;
            g->prog_bytes = prog_bytes;
            g->category = cat;
            /* Copy NUL-terminated title starting at offset 57 */
            int ti = 0;
            for (int k = 57; k < 256 && ti < (int)sizeof(g->title) - 1; k++) {
                if (h[k] == 0) break;
                g->title[ti++] = (h[k] >= 32 && h[k] < 127) ? (char)h[k] : ' ';
            }
            g->title[ti] = '\0';
        }

        if (next_p == 0xFFFFu || next_p == 0u || next_p == page) break;
        page = next_p;
    }
    return count;
}
