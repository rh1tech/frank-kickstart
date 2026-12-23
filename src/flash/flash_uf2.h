/*
 * frank-kickstart - writing a UF2 image from the SD card into the flash
 *
 * Copyright (c) 2026 Mikhail Matveev <xtreme@rh1.tech>
 * https://rh1.tech
 * SPDX-License-Identifier: GPL-3.0-or-later
 */
#ifndef FK_FLASH_UF2_H
#define FK_FLASH_UF2_H

#include <stdbool.h>
#include <stdint.h>

typedef void (*flash_progress_cb)(uint32_t done, uint32_t total);

/* Writes path (a UF2 for the RP2350) into the user area of the flash; the
 * video keeps running on core 1 (all its code and data are in SRAM). False if
 * the file cannot be read to its end or the flash does not take it: nothing is
 * installed then, and the launcher still starts. After true: fw_boot(). */
bool flash_uf2(const char *path, flash_progress_cb progress);

#endif
