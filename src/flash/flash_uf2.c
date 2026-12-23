/*
 * frank-kickstart - writing a UF2 image from the SD card into the flash
 *
 * Copyright (c) 2026 Mikhail Matveev <xtreme@rh1.tech>
 * https://rh1.tech
 * SPDX-License-Identifier: GPL-3.0-or-later
 * (the sector-0 scheme from pico-launcher's m1p2-uf2 branch)
 *
 * The image's sector 0 is written with the launcher's stack pointer and entry
 * (fw_boot.c), so every start begins in the launcher; its own goes to
 * ZERO_BLOCK, last of all: an install cut short leaves no firmware to start,
 * only the launcher.
 *
 * The video runs on through it all: core 1 only runs from SRAM, and each flash
 * operation runs from RAM with core 0's interrupts off (PIO-USB kept alive),
 * putting the QMI timing back before anything is fetched from the flash again.
 * 64 KB at a time: the chip erases that much in the time of three sectors.
 */
#include <stdio.h>
#include <string.h>
#include "ff.h"
#include "catalog.h"
#include "flash_uf2.h"
#include "frank/input.h"
#include "frank/platform.h"
#include "fw_boot.h"
#include "hardware/flash.h"
#include "hardware/structs/qmi.h"
#include "hardware/sync.h"
#include "hardware/xip_cache.h"
#include "pico/stdlib.h"

typedef struct {
    uint32_t magicStart0;
    uint32_t magicStart1;
    uint32_t flags;
    uint32_t targetAddr;
    uint32_t payloadSize;
    uint32_t blockNo;
    uint32_t numBlocks;
    uint32_t fileSize;
    uint8_t data[476];
    uint32_t magicEnd;
} uf2_block_t;

#define SECTOR FLASH_SECTOR_SIZE
#define BLOCK  FLASH_BLOCK_SIZE
#define NREAD  32               /* UF2 blocks a read: 16 KB */

static uint8_t sram[SECTOR] __attribute__((aligned(4)));    /* what is programmed: the PSRAM cannot be read then */
static uint8_t *block;                                      /* 64 KB of the image, in PSRAM */
static uint32_t have;                                       /* its sectors that the image has, a bit each */
static uint32_t zero[SECTOR / 4];                           /* the image's own sector 0 */
static uint32_t flushed;                                    /* where the blocks written so far end */
static bool failed;

static void __no_inline_not_in_flash_func(flash_op)(uint32_t offs, const uint8_t *data, uint32_t size) {
    const uint32_t t0 = qmi_hw->m[0].timing, c0 = qmi_hw->m[0].rcmd, f0 = qmi_hw->m[0].rfmt;
    const uint32_t t1 = qmi_hw->m[1].timing, c1 = qmi_hw->m[1].rcmd, f1 = qmi_hw->m[1].rfmt;
    const uint32_t s = frank_input_flash_begin();
    if (data) flash_range_program(offs, data, size);
    else flash_range_erase(offs, size);
    qmi_hw->m[0].timing = t0, qmi_hw->m[0].rcmd = c0, qmi_hw->m[0].rfmt = f0;
    qmi_hw->m[1].timing = t1, qmi_hw->m[1].rcmd = c1, qmi_hw->m[1].rfmt = f1;
    __dsb();
    __isb();
    frank_input_flash_end(s);
}

/* the ROM drops the XIP cache: PSRAM writes still in it must land first */
static void erase(uint32_t offs, uint32_t size) {
    xip_cache_clean_all();
    flash_op(offs, NULL, size);
}
static bool same(uint32_t offs, const void *data) { return !memcmp((const void *)(XIP_BASE + offs), data, SECTOR); }

static void program(uint32_t offs, const void *data) {
    memcpy(sram, data, SECTOR);
    xip_cache_clean_all();
    flash_op(offs, sram, SECTOR);
    if (!same(offs, data)) {
        printf("flash: 0x%06lx does not read back\n", (unsigned long)offs);
        failed = true;
    }
}

static void write_sector(uint32_t offs, const void *data) {
    if (same(offs, data)) return;
    erase(offs, SECTOR);
    program(offs, data);
}

static void flush_block(uint32_t base) {
    if (!base && (have & 1)) {
        uint32_t *v = (uint32_t *)block;
        memcpy(zero, block, SECTOR);
        zero[1023] = FLASH_MAGIC_OVER;
        extern uint32_t __StackTop;
        v[0] = (uint32_t)&__StackTop;
        v[1] = (uint32_t)&fw_entry | 1;
    }
    uint32_t todo = 0;
    for (uint32_t i = 0; i < BLOCK / SECTOR; i++)
        if ((have >> i & 1) && !same(base + i * SECTOR, block + i * SECTOR)) todo |= 1u << i;
    /* the first 64 KB a sector at a time: the launcher starts from sector 0,
     * which is to be missing for as short a time as can be */
    const bool whole = base >= flushed && base && __builtin_popcount(todo) > 3;
    if (whole) erase(base, BLOCK);
    for (uint32_t i = 0; i < BLOCK / SECTOR; i++) {
        if (!(whole ? have : todo) >> i & 1) continue;
        if (whole) program(base + i * SECTOR, block + i * SECTOR);
        else write_sector(base + i * SECTOR, block + i * SECTOR);
    }
    if (base + BLOCK > flushed) flushed = base + BLOCK;
    have = 0;
    memset(block, 0xFF, BLOCK);
    frank_watchdog_feed();
}

bool flash_uf2(const char *path, flash_progress_cb progress) {
    static uf2_block_t *in;
    if (!in) in = pmem_alloc(NREAD * sizeof *in);
    if (!block) block = pmem_alloc(BLOCK);
    FIL f;
    if (!in || !block || f_open(&f, path, FA_READ) != FR_OK) return false;
    const uint32_t total = (uint32_t)(f_size(&f) / sizeof *in);
    int32_t base = -1;
    bool any = false;
    failed = false;
    flushed = 0;
    have = 0;
    memset(block, 0xFF, BLOCK);
    /* nothing installed until it is whole */
    if (((const uint32_t *)(XIP_BASE + ZERO_BLOCK_OFFSET))[1023] == FLASH_MAGIC_OVER) erase(ZERO_BLOCK_OFFSET, SECTOR);

    for (uint32_t done = 0; done < total && !failed;) {
        UINT br = 0;
        const uint32_t n = total - done < NREAD ? total - done : NREAD;
        if (f_read(&f, in, n * sizeof *in, &br) != FR_OK || br != n * sizeof *in) {
            failed = true;
            break;
        }
        for (uint32_t i = 0; i < n; i++) {
            const uf2_block_t *b = &in[i];
            if (b->magicStart0 != 0x0A324655u || b->magicStart1 != 0x9E5D5157u) continue;
            if (b->flags & 0x1) continue; /* "not main flash" */
            const uint32_t off = b->targetAddr - XIP_BASE;
            /* nothing at or above ZERO_BLOCK: that is the launcher's (the
             * RP2350-E10 workaround block lands at 0x10FFFF00) */
            if (b->targetAddr < XIP_BASE || off + b->payloadSize > ZERO_BLOCK_OFFSET) continue;
            if (b->payloadSize > 256 || (off & 255)) continue;
            const uint32_t at = off & ~(BLOCK - 1);
            if ((int32_t)at != base) {
                if (base >= 0) flush_block((uint32_t)base);
                base = (int32_t)at;
            }
            memcpy(block + (off - at), b->data, b->payloadSize);
            have |= 1u << ((off - at) / SECTOR);
            any |= off < SECTOR;
        }
        done += n;
        if (progress) progress(done, total);
    }
    if (base >= 0 && !failed) flush_block((uint32_t)base);
    f_close(&f);
    if (failed || !any) return false;
    write_sector(ZERO_BLOCK_OFFSET, zero);
    if (progress) progress(total, total);
    return !failed;
}
