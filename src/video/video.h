/*
 * frank-kickstart - 640x480@60 8-bit indexed video over frank-sdk (video.c)
 *
 * Copyright (c) 2026 Mikhail Matveev <xtreme@rh1.tech>
 * https://rh1.tech
 * SPDX-License-Identifier: GPL-3.0-or-later
 */
#ifndef FK_VIDEO_API_H
#define FK_VIDEO_API_H

#include <stdbool.h>
#include <stdint.h>

#define VIDEO_W 640
#define VIDEO_H 480

/* The framebuffer the screen is scanned out of: one palette index per pixel. */
extern uint8_t video_fb[VIDEO_W * VIDEO_H];

/* Starts the picture, on core 1: HDMI, for sound over it, or plain DVI, which
 * every monitor shows. After frank_init(). */
void video_init(bool hdmi);

/* Stages palette entries [first, first+n) from 0xRRGGBB values; all staged
 * changes take effect together at the next vblank (video_commit_palette). */
void video_stage_palette(int first, int n, const uint32_t *rgb888);
void video_commit_palette(void);
bool video_palette_pending(void);

/* The colour the output really shows for 0xRRGGBB (HSTX: that one; PIO: the
 * DC-balanced levels). Smooth gradients dither between such colours. */
uint32_t video_quantize(uint32_t rgb888);

/* Called by video_wait_vblank() on its way out, on the waiting core (the
 * music's SD reads); NULL: none. */
void video_set_frame_hook(void (*hook)(void));

/* Frame counter, incremented at the start of every vblank. */
uint32_t video_frame_count(void);
void video_wait_vblank(void);

#endif
