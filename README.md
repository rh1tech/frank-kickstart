<a href="https://frank2350.com/"><img src="https://raw.githubusercontent.com/rh1tech/frank/master/.github/frank-banner.svg" alt="FRANK: small boards that run old computers and consoles. frank2350.com, rh1.tech, by Mikhail Matveev" width="100%"></a>

<p align="center"><a href="https://frank2350.com/"><b>frank2350.com</b></a> · <a href="https://frank2350.com/firmware">All firmware</a> · <a href="https://rh1.tech/">rh1.tech</a></p>

# FRANK Kickstart

UF2 firmware launcher for RP2350 boards with HDMI output, on [frank-sdk](https://github.com/rh1tech/frank-sdk): an SD card browser with cover art, for gamepads (NES, SNES, USB) and PS/2 and USB keyboards.

It lists the `.uf2` firmware files in `/kickstart` and `/uf2/<board>` of an SD card, shows their cover art and details on a 640x480 HDMI screen, and writes the chosen one into the board's flash, without BOOTSEL mode or a computer. Based on the boot redirect mechanism from [pico-launcher](https://github.com/DnCraptor/pico-launcher) by [xrip](https://github.com/xrip) and [DnCraptor](https://github.com/DnCraptor).

## Supported Boards

| Board | Release file | Video |
|-------|--------------|-------|
| **M1** -- [Murmulator](https://murmulator.ru) 1.x layout | `m1_frank-kickstart_X_YY.uf2` | PIO |
| **M2** -- [FRANK](https://rh1.tech/projects/frank?area=about) / Murmulator 2 layout | `m2_frank-kickstart_X_YY.uf2` | HSTX |
| **NA** -- FRANK Next rev A | `na_...` | HSTX |
| **NB** -- FRANK Next rev B | `nb_...` | HSTX |
| **FZ** -- FRANK Z0 | `fz_...` | HSTX |
| **FN** -- FRANK Nano | `fn_...` | HSTX |
| **Z0** -- Waveshare RP2350-PiZero | `z0_...` | PIO |
| **OP** -- Olimex PICO-OP (Pico 2) | `op_...` | HSTX |
| **AF** -- Adafruit Fruit Jam | `af_...` | HSTX |
| **OL** -- Olimex RP2350pc | `ol_...` | HSTX |
| **PB** -- FRANK PGA rev B | `pb_...` | HSTX |

The pins are the ones of frank-sdk's board files (`frank-sdk/boards/*.yaml`). 3.00 has been tried on an M2; the other images are built from the same source and not tried yet.

Every board needs **16 MB of flash** and **8 MB of PSRAM**.

## Features

- 640x480@60 HDMI: 24-bit colours on the HSTX boards; on M1 and Z0, DC-balanced levels, so lines are 640 real pixels
- Anti-aliased proportional fonts (Inter, Latin and Cyrillic), cover art up to 240x320 with 128 colours, slide and fade transitions
- An animated welcome screen
- Background music, over HDMI or from the board's own sound output: `kickstart/music.wav`, looped
- UF2 checks before flashing: RP2040 and RISC-V images, and images that would reach the launcher's flash area, are refused; firmware built for another board asks for a second press
- Writes the firmware with the screen still running (progress bar)
- Up to 256 firmware entries
- NES and SNES gamepads, USB gamepads, USB and PS/2 keyboards

## How It Works

FRANK Kickstart lives in the last 256 KB of a 16 MB flash chip (at `0x10FC0000`). The installed firmware has the beginning. Every start goes through the launcher's entry (`src/fw/fw_boot.c`), which looks at the watchdog scratch registers and goes on into the firmware or the launcher.

### Flash Layout (16MB)

| Region | Address | Size | Purpose |
|--------|---------|------|---------|
| Sector 0 | `0x10000000` | 4KB | The firmware's vectors + IMAGE_DEF, with the launcher's entry as the reset vector |
| Firmware | `0x10001000` | ~15.7MB | User firmware area |
| ZERO_BLOCK | `0x10FBF000` | 4KB | The firmware's own sector 0; its last word says that a whole firmware is installed |
| FRANK Kickstart | `0x10FC0000` | 256KB | Launcher code |

A firmware must not write flash at or above `0x10FBF000`; see [docs/FIRMWARE.md](docs/FIRMWARE.md) for which ones do.

### Boot Flow

1. The entry is the first code of every start, before the C runtime: no clock and no SRAM has been touched
2. Watchdog scratch[0] has `SCRATCH_MAGIC_BOOT` (set by the launcher just before it reboots) -- into the firmware
3. The firmware restarted itself (a frank-sdk one: new clocks, a game copied into the flash, a crash to report) -- back into the firmware, as it was; after three starts that failed, the launcher's menu
4. Otherwise (power-on, reset, or `SCRATCH_MAGIC_UI` 0x17F00FFF from a firmware) -- the launcher
5. With a firmware in the flash, after a power-on or reset, the launcher shows "Loading <name>" with a 4-second countdown and then starts it; any key opens the menu instead. A firmware that asks for the launcher (`SCRATCH_MAGIC_UI`) gets the menu at once.

Once the countdown has been cut short, later starts go straight to the menu (`menu=1` in `kickstart/.config`) until a firmware is launched from it again. Choosing the firmware that is already in the flash starts it at once, without writing anything.

## SD Card Setup

1. Format an SD card as **FAT32** or **exFAT**
2. Create a `kickstart` directory in the root
3. For each firmware, place up to three files in `kickstart/` (the `.uf2` may be in `/uf2/<board>/` instead, `/uf2/m2` for example, so that one card serves several boards):
   - `name.uf2` -- the firmware binary
   - `name.bmp` -- cover art (8-bit indexed BMP, uncompressed, 200x300 recommended, at most 240x320; older 100x150 covers are shown at 2x)
   - `name.xml` -- metadata:

```xml
<firmware>
  <title>Firmware Name</title>
  <version>1.00</version>
  <author>Author Name</author>
  <website>https://example.com</website>
  <description>Description of the firmware.</description>
  <controls>Control scheme description.</controls>
  <boards>m1 m2 z0 na nb fz fn op af ol pb</boards>
</firmware>
```

`<boards>` is optional: the boards the UF2 is built for. Without it the launcher reads board names in the file name (`frank-nes_m2p2_hstx.uf2` is for M2). The `sdcard/` folder of this repository has metadata and covers for the FRANK firmware; [docs/FIRMWARE.md](docs/FIRMWARE.md) lists them with the release file to use on each board.

### Background Music

The launcher plays `kickstart/music.wav` in a loop (it fades out before installing). The file must be IMA ADPCM, stereo, 44.1 kHz, 1024-byte blocks (about 44 KB/s):

```bash
ffmpeg -i track.mp3 -ac 2 -ar 44100 -c:a adpcm_ima_wav -block_size 1024 kickstart/music.wav
```

Without the file the launcher is silent. The **M** key steps through HDMI, the board's own output (its DAC or PWM) and off; the choice is kept in `kickstart/.config`. While the music is not on HDMI, the picture is plain DVI.

The bundled `sdcard/kickstart/music.wav` is "Echoes of Neon Dreams". Song by <a href="https://stocktune.com/free-music/echoes-of-neon-dreams-263948-157491?signup=true">StockTune</a>.

### Cover Art

```bash
# any picture, cropped to 200x300 and reduced to 128 colours
tools/mkcover.py image input.png kickstart/name.bmp
# a generated cover from a screenshot
tools/mkcover.py screenshot screen.png kickstart/name.bmp --title "Name" --kind GAME
```

```bash
# an object cut out from its background (a PNG with alpha, or a photo on a
# plain background): shown floating on the page with a soft shadow
tools/mkcover.py cutout photo.png kickstart/name.bmp --remove-bg 40
```

Transparency is the palette colour `#FF00FF`; covers with more than 128 colours are reduced on the board. The sources and licences of the bundled covers are listed in [docs/COVERS.md](docs/COVERS.md).

## Controls

| Gamepad | Keyboard | Action |
|---------|----------|--------|
| Left / Right (Up / Down) | Arrow keys | Browse firmware |
| A / Start | Enter | Install and launch (or launch, if it is already in the flash) |
| B | Esc | Cancel the "install anyway" question |
| -- | M | Music: HDMI, board, off |
| Select + Start for 3 s | -- | Reboot into BOOTSEL (USB) mode |

## Building

### Prerequisites

1. Install the [Raspberry Pi Pico SDK](https://github.com/raspberrypi/pico-sdk) (version 2.1+)
2. Set environment variable: `export PICO_SDK_PATH=/path/to/pico-sdk`
3. Install ARM GCC toolchain

### Build

```bash
git clone --recursive https://github.com/rh1tech/frank-kickstart.git
cd frank-kickstart
./build.sh            # M2; a USB keyboard or pad on the native port
./build.sh M1         # or another board
./build.sh M2 usb     # the console on the native USB port, no USB keyboard there
```

Output: `build/<board>[-usb]/<board>_frank-kickstart.uf2`.

### Release Build

```bash
./release.sh
```

Output files are placed in `release/` as `<board>_frank-kickstart_<version>.uf2`.

### Flashing

```bash
./flash.sh                       # M2, picotool; ./flash.sh M1, ./flash.sh m2-usb
```

To reach BOOTSEL without the button: send `~BOOT~` on the console, or hold Select + Start for 3 seconds in the launcher. Other console commands: `~C k right a~` presses keys, `~C run FILE~` installs and starts a firmware, `~C help~` lists the rest.

### Screens without a board

```bash
tools/host_render.sh             # PNGs of every screen in build-host/ (FK_PIO=1: M1/Z0 colours)
```

## Technical Notes

- The CPU runs at 252 MHz on the HSTX boards (many TVs take no HDMI from 378 MHz) and at 504 MHz on M1 and Z0.
- The launcher has 256 KB of flash: the big fonts and the board's picture are compressed (`tools/pack.py`) and unpacked into the PSRAM at the start.
- Core 1 runs only the video scan-out and the music's decoder, entirely from SRAM, so the flash is written while the picture stays up (each erase/program runs from RAM with core 0's interrupts off, the QMI timing restored after). `tools/check_ram.py`, run by every build, follows what core 1 calls and stops the build if any of it is in the flash.
- The 300 KB framebuffer is in SRAM; screens are composed in PSRAM and copied in, the catalogue and a 16-cover cache are in PSRAM too.
- Every software reboot stops core 1 and takes the PSRAM out of QPI mode first, or the boot ROM cannot read the flash after a warm reset.
- An install takes ZERO_BLOCK away first and writes it last: cut short, it leaves the launcher and no firmware. Files are written 64 KB at a time (0.8 MB of UF2 in 3 seconds).
- At its start the launcher puts its own exception handlers back in the vector table that the SDK copied from the firmware's sector 0.
- Watchdog scratch registers are used for boot state instead of SRAM, as SRAM near the top can be corrupted by the RP2350 boot ROM's stack during reboot.
- Fonts are generated from Inter by `tools/mkfonts.sh` (the C headers are committed).

## License

Copyright (c) 2026 Mikhail Matveev <<xtreme@rh1.tech>>

This project is licensed under the GNU General Public License v3.0. See [LICENSE](LICENSE) for details.

Note: Individual drivers and libraries included in this project may have their own licenses as noted in the acknowledgments below.

## Acknowledgments

This project incorporates code and ideas from the following projects:

| Project | Author(s) | License | Used For |
|---------|-----------|---------|----------|
| [pico-launcher](https://github.com/DnCraptor/pico-launcher) | [xrip](https://github.com/xrip), [DnCraptor](https://github.com/DnCraptor) | GPL-2.0 | Boot redirect mechanism, UF2 flashing pattern, flash layout |
| [frank-sdk](https://github.com/rh1tech/frank-sdk) | Mikhail Matveev and the authors it names | GPL-3.0-or-later | Boards, video, sound, input, SD card |
| [pico_hdmi](https://github.com/fliperama86/pico_hdmi) | fliperama86 | Public domain | HSTX HDMI output (in frank-sdk) |
| [Inter](https://github.com/rsms/inter) | Rasmus Andersson | SIL OFL 1.1 | The UI fonts (`fonts/OFL.txt`) |
| [FatFS](http://elm-chan.org/fsw/ff/) | ChaN | Custom permissive | FAT32 filesystem for SD card |
| [pico-infonesPlus](https://github.com/fhoedemakers/pico-infonesPlus) | shuichitakano, fhoedemakers | MIT | NES/SNES gamepad PIO driver |
| [TinyUSB](https://github.com/hathach/tinyusb) | Ha Thach | MIT | USB HID host driver |
| [Raspberry Pi Pico SDK](https://github.com/raspberrypi/pico-sdk) | Raspberry Pi Foundation | BSD-3-Clause | Hardware abstraction layer |

Background music: "Echoes of Neon Dreams". Song by <a href="https://stocktune.com/free-music/echoes-of-neon-dreams-263948-157491?signup=true">StockTune</a>.

Special thanks to:

- **[xrip](https://github.com/xrip)** and **[DnCraptor](https://github.com/DnCraptor)** for [pico-launcher](https://github.com/DnCraptor/pico-launcher), whose boot redirect and UF2 flashing mechanism forms the foundation of this project
- **Luke Wren** for PicoDVI, which this launcher used up to version 1.04
- **shuichitakano** and **fhoedemakers** for the NES/SNES gamepad PIO driver
- The Raspberry Pi Foundation for the RP2350 and Pico SDK
- The Murmulator community for hardware designs and testing

## Author

Mikhail Matveev <<xtreme@rh1.tech>>

[https://rh1.tech](https://rh1.tech) | [GitHub](https://github.com/rh1tech/frank-kickstart)
