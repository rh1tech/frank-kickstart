#!/usr/bin/env python3
"""frank-kickstart - nothing that runs on core 1 (or with the flash away) may
touch the flash: core 1 draws and plays while core 0 erases and writes it, and a
single fetch then crashes the board with the firmware's sector 0 missing.

  tools/check_ram.py FIRMWARE.elf      (build.sh runs it; exit 1 and a list if not)

It follows the calls from the roots through the disassembly, and looks for flash
addresses among the constants of each function on the way.

Copyright (c) 2026 Mikhail Matveev <xtreme@rh1.tech>
SPDX-License-Identifier: GPL-3.0-or-later
"""
import re
import subprocess
import sys

ROOTS = ["core1_idle", "music_core1", "on_vsync", "on_line", "dma_irq_handler", "frank_hdmi_audio_write",
         "frank_audio_write", "frank_audio_free", "i2s_fill", "i2s_dma_irq_handler", "pwm_dma_irq", "flash_op",
         "hdmi_pio_line_irq", "hdmi_pio_dma_irq"]
# called only once something has already gone wrong, or before the flash goes
FINE = {"hard_assertion_failure", "frank_reboot", "watchdog_get_time_remaining_us",
        "irq_set_enabled", "irq_set_exclusive_handler", "irq_set_priority"}

text = subprocess.run(["arm-none-eabi-objdump", "-d", sys.argv[1]], capture_output=True, text=True, check=True).stdout
funcs, cur = {}, None
for line in text.split("\n"):
    m = re.match(r"^([0-9a-f]{8}) <(.+)>:", line)
    if m:
        cur = funcs.setdefault(m[2], {"at": int(m[1], 16), "calls": set(), "words": set()})
        continue
    if not cur:
        continue
    m = re.search(r"\t(?:bl?|bl?x|b[a-z]{0,2})(?:\.[nw])?\s+[0-9a-f]{8} <([^+>]+)>", line)
    if m:
        cur["calls"].add(m[1])
    m = re.search(r"\.word\s+0x([0-9a-f]{8})", line)
    if m:
        cur["words"].add(int(m[1], 16))
bad, seen, todo = [], set(), [(r, r) for r in ROOTS if r in funcs]
# the video driver's line interrupt, whatever the back-end calls it
todo += [(f, f) for f in funcs if re.search(r"(^|_)(dma|line)_?(irq|isr)|irq_handler$", f) and
         0x20000000 <= funcs[f]["at"] < 0x20082000 and not re.search(r"hcd|dcd|usb|frank_stall|prof", f)]
while todo:
    f, path = todo.pop()
    if f in seen or f not in funcs:
        continue
    seen.add(f)
    name = re.sub(r"^__|_veneer$", "", f)
    if name in FINE:
        continue
    fn = funcs[f]
    if 0x10000000 <= fn["at"] < 0x11000000:
        bad.append("%s is in the flash (%s)" % (f, path))
        continue
    for w in fn["words"]:
        if 0x10FC0000 <= w < 0x11000000:
            callee = next((k for k, v in funcs.items() if v["at"] == (w & ~1)), None)
            if not (callee and callee in FINE):
                bad.append("%s uses 0x%08x%s in the flash (%s)" % (f, w, " (%s)" % callee if callee else "", path))
    todo += [(c, path + " > " + c) for c in fn["calls"]]
if bad:
    print("check_ram: core 1 would touch the flash:\n  " + "\n  ".join(sorted(set(bad))))
    sys.exit(1)
print("check_ram: %d functions, none touches the flash" % len(seen))
