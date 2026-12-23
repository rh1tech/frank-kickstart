/*
 * frank-kickstart - which of the two firmwares in the flash a start is for
 *
 * Copyright (c) 2026 Mikhail Matveev <xtreme@rh1.tech>
 * https://rh1.tech
 * SPDX-License-Identifier: GPL-3.0-or-later
 *
 * The scheme is pico-launcher's (xrip, DnCraptor). The choice is made at the
 * very first instruction, before the C runtime touches the SRAM or a clock:
 * the firmware starts as if the boot ROM had started it, and one that restarts
 * itself (new clocks, a game copied into the flash, a crash to report) finds
 * its uninitialised data as it left it.
 */
#include "fw_boot.h"
#include "frank/platform.h"
#include "hardware/regs/intctrl.h"
#include "hardware/structs/scb.h"
#include "hardware/watchdog.h"
#include "pico/runtime_init.h"

#define ZERO_BLOCK ((const uint32_t *)(XIP_BASE + ZERO_BLOCK_OFFSET))
#define SECTOR0    ((const uint32_t *)XIP_BASE)

/* frank-sdk's boot guard (platform/recovery.c), in scratch[0]: this tag, 0x100
 * while a start is not known to be good, and the starts that failed */
#define GUARD_TAG  0xF4A1u

/* The launcher's image has ZERO_BLOCK empty: writing the launcher forgets
 * whatever was installed. */
const uint8_t frank_zero_block[4096] __attribute__((aligned(4096), section(".frank_zero_block"), used)) = {0};

bool boot_ui_requested, boot_gave_up;

extern void _reset_handler(void);

void __attribute__((noreturn, used)) fw_entry(void) {
    const uint32_t why = watchdog_hw->scratch[0];
    bool go = why == SCRATCH_MAGIC_BOOT;
    if (go) {
        watchdog_hw->scratch[0] = 0;
    } else if (watchdog_hw->reason && watchdog_hw->scratch[2] == SCRATCH_RUNNING && why >> 16 == GUARD_TAG) {
        /* not the reset button nor the power, but a frank-sdk firmware
         * restarting itself: it goes on. After three failed starts it would
         * go to BOOTSEL: the menu instead. */
        go = !(why & 0x100) || (why & 0xFF) < 2;
        if (!go) watchdog_hw->scratch[0] = SCRATCH_MAGIC_UI, watchdog_hw->scratch[3] = GUARD_TAG;
    }
    if (go && ZERO_BLOCK[1023] == FLASH_MAGIC_OVER) {
        watchdog_hw->scratch[2] = SCRATCH_RUNNING;
        __asm volatile("msr msp, %0\n"
                       "bx %1\n" ::"r"(ZERO_BLOCK[0]), "r"(ZERO_BLOCK[1]));
        __builtin_unreachable();
    }
    if (watchdog_hw->scratch[2] == SCRATCH_RUNNING) {
        /* the firmware's traces are not the launcher's: its boot count, and
         * its last words in the SRAM */
        if (watchdog_hw->scratch[0] != SCRATCH_MAGIC_UI) watchdog_hw->scratch[0] = 0;
        for (volatile uint32_t *p = (uint32_t *)SRAM_BASE; p < (uint32_t *)(SRAM_BASE + 0x8000); p++) *p = 0;
    }
    watchdog_hw->scratch[2] = 0;
    _reset_handler();
    __builtin_unreachable();
}

/* The launcher's own start. The RAM vector table was copied from 0x10000000:
 * with a firmware installed, that firmware's. Its handlers go back to the
 * launcher's. And scratch[0] is read before frank-sdk's boot guard takes it. */
extern void isr_nmi(void), isr_hardfault(void), isr_memmanage(void), isr_busfault(void), isr_usagefault(void),
    isr_securefault(void), isr_svcall(void), isr_debugmonitor(void), isr_pendsv(void), isr_systick(void),
    isr_invalid(void), __unhandled_user_irq(void);

static void fw_own_start(void) {
    void (*const sys[16])(void) = {
        0, 0, isr_nmi, isr_hardfault, isr_memmanage, isr_busfault, isr_usagefault, isr_securefault,
        isr_invalid, isr_invalid, isr_invalid, isr_svcall, isr_debugmonitor, isr_invalid, isr_pendsv, isr_systick,
    };
    uint32_t *vt = (uint32_t *)scb_hw->vtor;
    for (int i = 2; i < 16 + NUM_IRQS; i++)
        if (vt[i] == SECTOR0[i]) vt[i] = (uint32_t)(i < 16 ? sys[i] : __unhandled_user_irq);
    if (watchdog_hw->scratch[0] == SCRATCH_MAGIC_UI) {
        boot_ui_requested = true;
        boot_gave_up = watchdog_hw->scratch[3] == GUARD_TAG;
        watchdog_hw->scratch[0] = 0;
    }
    watchdog_hw->scratch[3] = 0;
}
PICO_RUNTIME_INIT_FUNC_HW(fw_own_start, "10081");   /* after the SDK's copy (10080) */

/* ZERO_BLOCK is written last (flash_uf2.c). Sector 0 must still be that
 * firmware's (all but the stack, the entry and the last word): another one
 * written over it over USB leaves ZERO_BLOCK as it was. */
bool fw_installed(void) {
    if (ZERO_BLOCK[1023] != FLASH_MAGIC_OVER) return false;
    for (int i = 2; i < 1023; i++)
        if (SECTOR0[i] != ZERO_BLOCK[i]) return false;
    return true;
}

/* frank_reboot(), not frank_reboot_clean(): that one puts the boot guard's
 * tag into scratch[0] */
void fw_boot(void) {
    watchdog_hw->scratch[0] = SCRATCH_MAGIC_BOOT;
    frank_reboot(false);
}
