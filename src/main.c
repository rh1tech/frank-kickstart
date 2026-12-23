/*
 * Frank-Kickstart - UF2 firmware launcher for RP2350 boards, on frank-sdk
 *
 * Lists the .uf2 files in /kickstart on the SD card with their cover art
 * (X.bmp) and metadata (X.xml) on 640x480 HDMI, and writes the chosen one
 * into the flash. PSRAM is required.
 *
 * Copyright (c) 2025-2026 Mikhail Matveev <xtreme@rh1.tech>
 * https://rh1.tech
 * SPDX-License-Identifier: GPL-3.0-or-later
 */
#include <stdio.h>
#include <string.h>
#include "pico/stdlib.h"
#include "hardware/structs/bus_ctrl.h"
#include "catalog.h"
#include "flash_uf2.h"
#include "frank/platform.h"
#include "frank/video.h"
#include "fsio.h"
#include "fw_boot.h"
#include "input.h"
#include "music.h"
#include "ui.h"
#include "unpack.h"
#include "video.h"

#define LAST_FILE CAT_DIR "/.last"
#define MUSIC_FILE CAT_DIR "/music.wav"
#define CONFIG_FILE CAT_DIR "/.config"
#define COUNTDOWN_S 4

/* The name in /kickstart/.last: the firmware in the flash now. */
static int read_last(void) {
    char name[96];
    int n = fsio_read(LAST_FILE, 0, name, sizeof name - 1);
    if (n <= 0) return -1;
    name[n] = 0;
    while (n > 0 && (name[n - 1] == '\n' || name[n - 1] == '\r' || name[n - 1] == ' ')) name[--n] = 0;
    return cat_find(name);
}

/* /kickstart/.config:
 *   music=0  no music (M), 1 over HDMI, 2 from the board's own output
 *   menu=1   the start countdown was cut short: the next start goes to the
 *            menu, until a firmware is launched from it */
static music_out_t cfg_music = MUSIC_HDMI;
static bool cfg_menu;

static void config_load(void) {
    char s[64];
    int n = fsio_read(CONFIG_FILE, 0, s, sizeof s - 1);
    if (n <= 0) return;
    s[n] = 0;
    const char *m = strstr(s, "music=");
    if (m && m[6] >= '0' && m[6] <= '2') cfg_music = (music_out_t)(m[6] - '0');
    cfg_menu = strstr(s, "menu=1") != NULL;
}

static void config_save(void) {
    char s[32];
    int n = snprintf(s, sizeof s, "music=%d\nmenu=%d\n", cfg_music, cfg_menu);
    fsio_write(CONFIG_FILE, s, n);
}

/* A firmware launched from the menu: the countdown is back on resets. */
static void config_launched(void) {
    if (!cfg_menu) return;
    cfg_menu = false;
    config_save();
}

/* Shows the message and keeps polling (the console still takes ~BOOT~). */
static void __attribute__((noreturn)) halt(const char *title, const char *l1, const char *l2) {
    ui_message(title, l1, l2);
    printf("%s: %s %s\n", title, l1 ? l1 : "", l2 ? l2 : "");
    while (true) {
        input_poll();
        sleep_ms(16);
    }
}

static void launch(int sel) {
    const cat_entry_t *e = &cat[sel];
    if (sel == ui_installed) {
        printf("Starting %s (already in the flash)\n", e->filename);
        music_stop();
        config_launched();
        ui_flash_begin(sel, true);
        sleep_ms(300);
        fw_boot();
    }
    char path[160];
    cat_path(sel, path, sizeof path);
    printf("Installing %s\n", path);
    music_stop();
    ui_flash_begin(sel, false);
    absolute_time_t t0 = get_absolute_time();
    if (!flash_uf2(path, ui_flash_progress)) {
        halt("Install failed", "The file could not be read, or the flash not written.", "Restart the board to try again.");
    }
    printf("Installed in %lld ms\n", absolute_time_diff_us(t0, get_absolute_time()) / 1000);
    fsio_write(LAST_FILE, path, (int)strlen(path));
    config_launched();
    fsio_unmount();
    sleep_ms(200);
    fw_boot();
}

/* "~C run FILE~": as if chosen in the menu; a path on the card, or the name in
 * /kickstart */
static char run_file[96];
static void cmd_run(const char *a) { strncpy(run_file, a, sizeof run_file - 1); }

static music_out_t music_wanted(void) {
    /* DEL held at power-on (frank-sdk): the monitor does not show HDMI */
    return cfg_music == MUSIC_HDMI && frank_video_dvi_forced() ? MUSIC_BOARD : cfg_music;
}

int main(void) {
    frank_init("FRANK Kickstart", FRANK_VERSION);
    hw_set_bits(&bus_ctrl_hw->priority, BUSCTRL_BUS_PRIORITY_PROC1_BITS |
                BUSCTRL_BUS_PRIORITY_DMA_R_BITS | BUSCTRL_BUS_PRIORITY_DMA_W_BITS);
    const bool psram_ok = pmem_init();
    const bool sd_ok = psram_ok && fsio_mount();
    if (sd_ok) config_load();
    /* HDMI from the first frame if the music goes there: changing over later
     * costs the monitor a few seconds of black */
    video_init(sd_ok && music_wanted() == MUSIC_HDMI);
    input_init();
    frank_console_add("run", cmd_run, "FILE: install it and start it");
    frank_boot_ok();

    if (!psram_ok) {
        printf("No PSRAM\n");
        halt("PSRAM required", "This launcher needs the board's 8 MB PSRAM chip.", "Fit the PSRAM and restart the board.");
    }
    if (!unpack_all()) printf("unpack: damaged\n");
    ui_init();

    int sel = 0;
    const bool installed = fw_installed();
    if (sd_ok) {
        uint32_t ts = to_ms_since_boot(get_absolute_time());
        cat_scan();
        printf("%d firmware file(s), scanned in %lu ms\n", cat_count,
               (unsigned long)(to_ms_since_boot(get_absolute_time()) - ts));
        for (int i = 0; i < cat_count; i++)
            printf("  %s/%s: %s (boards 0x%x)\n", cat[i].dir, cat[i].filename, cat[i].title, cat[i].boards);
        /* .last names the firmware in the flash */
        if (installed) ui_installed = read_last();
        if (ui_installed >= 0) sel = ui_installed;
        /* the first covers, before the welcome screen ends */
        cat_art(sel);
    }

    if (installed && !boot_ui_requested && !cfg_menu) {
        /* a reset or power-on with a firmware in the flash: it starts after
         * the countdown, unless a key asks for the menu */
        printf("Starting %s in %d s (any key: menu)\n", ui_installed >= 0 ? cat[ui_installed].filename : "the firmware",
               COUNTDOWN_S);
        if (!ui_countdown(ui_installed, COUNTDOWN_S)) {
            printf("Starting the firmware\n");
            if (sd_ok) fsio_unmount();
            fw_boot();
        }
        if (sd_ok) {
            cfg_menu = true;
            config_save();
            music_start(MUSIC_FILE, music_wanted());
        }
    } else if (boot_gave_up) {
        printf("The firmware did not start three times in a row\n");
        ui_message("The firmware did not start", "It was tried three times. Choose it again,", "or another one.");
        for (int i = 0; i < 300 && !input_poll(); i++) video_wait_vblank();
    } else {
        /* background music */
        if (sd_ok) music_start(MUSIC_FILE, music_wanted());
        ui_welcome();
    }

    if (!sd_ok) halt("No SD card", "Insert an SD card with a /kickstart folder", "and restart the board.");
    if (!cat_count) halt("No firmware found", "Copy .uf2 files into /kickstart on the SD card", "and restart the board.");

    ui_browser_show(sel);
    cat_art((sel + 1) % cat_count);
    cat_art((sel + cat_count - 1) % cat_count);

    /* nothing until every key has been let go once (no launch from a key
     * still held, or PS/2 noise, after the reboot) */
    while (input_poll()) sleep_ms(16);

    uint32_t prev = 0, repeat = 0, combo_frames = 0;
    bool confirm = false;
    while (true) {
        video_wait_vblank();
        uint32_t in = input_poll();
        uint32_t pressed = in & ~prev;
        if (in && in == prev) {
            if (++repeat > 20 && repeat % 5 == 0) pressed = in & (IN_LEFT | IN_RIGHT | IN_UP | IN_DOWN);
        } else {
            repeat = 0;
        }
        prev = in;

        /* Select+Start held for 3 s: BOOTSEL (to reflash the launcher) */
        combo_frames = (in & IN_BOOTSEL_COMBO) ? combo_frames + 1 : 0;
        if (combo_frames > 180) {
            ui_message("USB boot mode", "Connect the board's USB port to a computer", "to flash new firmware.");
            frank_reboot_clean(true);
        }

        if (run_file[0]) {
            const int i = cat_find(run_file);
            printf("run %s: %s\n", run_file, i < 0 ? "not in the list" : "yes");
            run_file[0] = 0;
            if (i >= 0) launch(i);
        }

        int step = 0;
        if (pressed & (IN_LEFT | IN_UP)) step = -1;
        if (pressed & (IN_RIGHT | IN_DOWN)) step = 1;
        if (step && cat_count > 1) {
            sel = (sel + step + cat_count) % cat_count;
            confirm = false;
            ui_browser_move(sel, step);
            /* the neighbours' covers, while nothing moves */
            cat_art((sel + step + cat_count) % cat_count);
            printf("Selected %s (%d/%d)\n", cat[sel].filename, sel + 1, cat_count);
            continue;
        }
        if ((pressed & IN_MUSIC) && music_available()) {
            cfg_music = music_next_out();
            music_set_out(cfg_music);
            ui_browser_footer(sel, confirm);
            config_save();
        }
        if (pressed & IN_BACK) {
            confirm = false;
            ui_browser_confirm(sel, false);
        }
        if (pressed & IN_OK) {
            cat_check(sel);
            if (cat[sel].status != UF2_OK) continue;
            if (cat_wrong_board(sel) && sel != ui_installed && !confirm) {
                confirm = true;
                ui_browser_confirm(sel, true);
                continue;
            }
            launch(sel);
        }
    }
}
