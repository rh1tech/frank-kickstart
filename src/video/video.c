/*
 * frank-kickstart - 640x480@60 8-bit indexed video on frank-sdk (see video.h)
 *
 * Copyright (c) 2026 Mikhail Matveev <xtreme@rh1.tech>
 * https://rh1.tech
 * SPDX-License-Identifier: GPL-3.0-or-later
 *
 * On the HSTX the lines are the launcher's own, 24-bit pixels through a
 * palette (the driver patched for them: CMakeLists.txt); on the PIO boards
 * they are frank-sdk's hi-res mode, whose colours are DC-balanced levels.
 */
#include <stdio.h>
#include "frank/platform.h"
#include "frank/video.h"
#include "hardware/sync.h"
#include "pico/stdlib.h"
#include "music.h"
#include "video.h"
#if FRANK_VIDEO_HDMI_BACKEND_HSTX
#include "psx_video.h"
#else
#include "tmds_balanced.h"
#endif

#define HOT(f) __not_in_flash_func(f)

uint8_t video_fb[VIDEO_W * VIDEO_H] __attribute__((aligned(4)));

static volatile uint32_t vsync_count;
static volatile bool pal_pending;
static uint32_t pal_stage[256];

#if FRANK_VIDEO_HDMI_BACKEND_HSTX
#define NSLOT 4 /* line buffers: the DMA reads a slot up to two lines after the callback */
static uint32_t pal[256], line_buf[NSLOT][VIDEO_W];

static void HOT(on_line)(uint32_t y, psxv_line_t *line) {
    uint32_t *d = line_buf[y & (NSLOT - 1)];
    const uint32_t *s = (const uint32_t *)(video_fb + y * VIDEO_W), *const end = s + VIDEO_W / 4;
    const uint32_t *const p = pal;
    for (; s < end; d += 4) {
        const uint32_t v = *s++;
        d[0] = p[v & 0xff], d[1] = p[v >> 8 & 0xff], d[2] = p[v >> 16 & 0xff], d[3] = p[v >> 24];
    }
    line->pixels = (const uint16_t *)line_buf[y & (NSLOT - 1)];
    line->mode = PSXV_LINE_NATIVE;
}
#endif

static void HOT(on_vsync)(void) {
#if FRANK_VIDEO_HDMI_BACKEND_HSTX
    if (pal_pending) {
        for (int i = 0; i < 256; i++) pal[i] = pal_stage[i];
        pal_pending = false;
    }
#endif
    vsync_count++;
}

/* Core 1 only scans the video out and decodes the music. It must not touch
 * the flash after the start (the flash is written with the video running),
 * so its loop is in RAM. The line IRQs wake it often enough. */
static void __no_inline_not_in_flash_func(core1_idle)(void) {
    while (true) {
        music_core1();
        __wfe();
    }
}
static void core1_main(void) {
    frank_video_start();
    core1_idle();
}

void video_init(bool hdmi) {
    frank_video_init();
    frank_video_set_dvi(!hdmi);
    frank_video_set_vsync_callback(on_vsync);
#if FRANK_VIDEO_HDMI_BACKEND_HSTX
    psxv_set_line_callback(on_line);
#else
    tmds_balanced_init();
    frank_video_set_framebuffer(video_fb);
    if (!frank_video_set_mode(VIDEO_W, VIDEO_H)) printf("video: no 640x480 mode\n");
#endif
    frank_launch_core1(core1_main);
}

void video_stage_palette(int first, int n, const uint32_t *rgb888) {
    /* pal_stage always holds the latest wanted palette; a commit in flight
     * is copying it, so wait for the vblank to take it first */
    while (pal_pending) tight_loop_contents();
    for (int i = 0; i < n && first + i < 256; i++) pal_stage[first + i] = rgb888[i] & 0xFFFFFF;
}

void video_commit_palette(void) {
#if FRANK_VIDEO_HDMI_BACKEND_HSTX
    pal_pending = true;
#else
    static uint8_t rgb[256][3];
    for (int i = 0; i < 256; i++) rgb[i][0] = pal_stage[i] >> 16, rgb[i][1] = pal_stage[i] >> 8, rgb[i][2] = pal_stage[i];
    frank_video_set_palette(rgb[0], 3);
#endif
}

bool video_palette_pending(void) { return pal_pending; }

uint32_t video_quantize(uint32_t c) {
#if FRANK_VIDEO_HDMI_BACKEND_HSTX
    return c;
#else
    return (uint32_t)tmds_balanced_snap(c >> 16 & 255) << 16 | (uint32_t)tmds_balanced_snap(c >> 8 & 255) << 8 |
           tmds_balanced_snap(c & 255);
#endif
}

uint32_t video_frame_count(void) { return vsync_count; }

static void (*frame_hook)(void);
void video_set_frame_hook(void (*hook)(void)) { frame_hook = hook; }

/* The hook (the music's SD reads) runs first, in what is left of the frame,
 * so the caller still gets the whole vblank for its drawing. */
void video_wait_vblank(void) {
    if (frame_hook) frame_hook();
    frank_watchdog_feed();
    frank_crumb_tick();
    const uint32_t n = vsync_count;
    while (vsync_count == n) tight_loop_contents();
}
