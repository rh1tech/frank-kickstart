/*
 * frank-kickstart - input from every source, merged
 *
 * Copyright (c) 2026 Mikhail Matveev <xtreme@rh1.tech>
 * https://rh1.tech
 * SPDX-License-Identifier: GPL-3.0-or-later
 */
#include <stdlib.h>
#include <string.h>
#include "frank/input.h"
#include "frank/platform.h"
#include "input.h"
#include "pico/stdlib.h"

/* ---- the console: "~C k left a~", each held 100 ms, the next 80 ms after ---- */

#define QUEUE 16
static uint32_t queue[QUEUE], queue_now;
static int q_head, q_n;
static uint64_t q_next;

static void cmd_k(const char *a) {
    static const struct { const char *name; uint32_t bit; } names[] = {
        {"left", IN_LEFT}, {"right", IN_RIGHT}, {"up", IN_UP}, {"down", IN_DOWN}, {"a", IN_OK}, {"b", IN_BACK}, {"m", IN_MUSIC},
    };
    char buf[64];
    strncpy(buf, a, sizeof buf - 1);
    buf[sizeof buf - 1] = 0;
    char *save = NULL;
    for (char *w = strtok_r(buf, " ", &save); w; w = strtok_r(NULL, " ", &save))
        for (unsigned i = 0; i < sizeof names / sizeof names[0]; i++)
            if (!strcmp(w, names[i].name) && q_n < QUEUE) queue[(q_head + q_n++) % QUEUE] = names[i].bit;
}

static uint32_t queued(void) {
    const uint64_t t = time_us_64();
    if (t < q_next) return queue_now;
    if (queue_now) {
        queue_now = 0;
        q_next = t + 80000;
    } else if (q_n) {
        queue_now = queue[q_head];
        q_head = (q_head + 1) % QUEUE, q_n--;
        q_next = t + 100000;
    }
    return queue_now;
}

void input_init(void) {
    frank_input_init();
    frank_console_add("k", cmd_k, "NAME...: press left right up down a b m");
}

uint32_t input_poll(void) {
    static const struct { uint8_t key; uint8_t bit; } keys[] = {     /* HID usages */
        {0x50, IN_LEFT}, {0x4F, IN_RIGHT}, {0x52, IN_UP}, {0x51, IN_DOWN}, {0x28, IN_OK}, {0x58, IN_OK}, {0x2C, IN_OK},
        {0x29, IN_BACK}, {0x2A, IN_BACK}, {0x10, IN_MUSIC},
    };
    uint32_t in = 0;
    frank_console_poll(NULL, NULL);
    frank_input_poll();
    uint32_t p = frank_input_pad(0) | frank_input_pad(1);
    int8_t axes[4];
    frank_input_pad_axes(0, axes);
    if (p & FRANK_PAD_LEFT || axes[0] < -64) in |= IN_LEFT;
    if (p & FRANK_PAD_RIGHT || axes[0] > 64) in |= IN_RIGHT;
    if (p & FRANK_PAD_UP || axes[1] < -64) in |= IN_UP;
    if (p & FRANK_PAD_DOWN || axes[1] > 64) in |= IN_DOWN;
    /* A is the right-hand button of a Nintendo pad and the lower of an Xbox one */
    const uint32_t nes = 0
#ifdef FRANK_HAS_NESPAD
        | frank_input_pad_nes(0) | frank_input_pad_nes(1)
#endif
        ;
    const uint32_t usb = frank_input_pad_usb();
    if (usb & (FRANK_PAD_SOUTH | FRANK_PAD_START) || nes & (FRANK_PAD_EAST | FRANK_PAD_START)) in |= IN_OK;
    if (usb & FRANK_PAD_EAST || nes & FRANK_PAD_SOUTH) in |= IN_BACK;
    p = usb | nes;
    if ((p & (FRANK_PAD_SELECT | FRANK_PAD_START)) == (FRANK_PAD_SELECT | FRANK_PAD_START)) in |= IN_BOOTSEL_COMBO;
    for (unsigned i = 0; i < sizeof keys / sizeof keys[0]; i++)
        if (frank_input_key_held(keys[i].key)) in |= keys[i].bit;
    frank_key_t ev;
    while (frank_input_key(&ev)) {}
    return in | queued();
}
