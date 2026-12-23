/*
 * frank-kickstart - which of the two firmwares in the flash a start is for
 *
 * Copyright (c) 2026 Mikhail Matveev <xtreme@rh1.tech>
 * https://rh1.tech
 * SPDX-License-Identifier: GPL-3.0-or-later
 */
#ifndef FK_FW_BOOT_H
#define FK_FW_BOOT_H

#include <stdbool.h>
#include <stdint.h>

/* The flash (16 MB): the installed firmware from 0 (its sector 0 with the
 * launcher's stack and entry), ZERO_BLOCK (its own sector 0), the launcher. */
#define ZERO_BLOCK_OFFSET   ((16ul << 20) - (256ul << 10) - (4ul << 10))
#define FLASH_MAGIC_OVER    0x3836d91au     /* ZERO_BLOCK's last word: a firmware is installed */

/* watchdog scratch[0]: what the next start is for */
#define SCRATCH_MAGIC_BOOT  0x383da910u     /* the installed firmware */
#define SCRATCH_MAGIC_UI    0x17F00FFFu     /* the launcher's menu, no countdown: a firmware may ask for it */
/* watchdog scratch[2]: the installed firmware was started by the launcher */
#define SCRATCH_RUNNING     0x4c41554eu

/* A firmware asked for the launcher, or could not be started three times. */
extern bool boot_ui_requested, boot_gave_up;

/* A whole firmware is in the flash. */
bool fw_installed(void);

/* Every start with a firmware installed begins here (its sector 0's reset
 * vector): straight into the firmware, or the launcher's own start. */
void fw_entry(void);

/* Restarts into the installed firmware. */
void __attribute__((noreturn)) fw_boot(void);

#endif
