/*
 * frank-kickstart - the constants tools/pack.py compressed, into the PSRAM
 *
 * Copyright (c) 2026 Mikhail Matveev <xtreme@rh1.tech>
 * https://rh1.tech
 * SPDX-License-Identifier: GPL-3.0-or-later
 */
#ifndef FK_UNPACK_H
#define FK_UNPACK_H

#include <stdbool.h>
#include <stdint.h>

typedef struct {
    uint8_t *to;
    const uint8_t *from;
    uint32_t size, packed;
} pack_t;
extern const pack_t packs[];
extern const int npacks;

/* All of them; false if one is damaged. Before the first drawing. */
bool unpack_all(void);

#endif
