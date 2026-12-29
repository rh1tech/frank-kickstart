# Firmware compatibility

What frank-kickstart can install and launch. The rh1tech firmware was checked
against the repositories on 23 December 2026, the other authors' against their
releases of 16 November 2026. The launcher runs on the RP2350 boards of
frank-sdk with HDMI, 16 MB of flash and 8 MB of PSRAM: **M1 M2 Z0 NA NB FZ FN
OP AF OL PB**. RP2040 and RISC-V images are refused, and so is any image that
reaches the launcher's flash area.

Flash layout (16 MB): the user image starts at `0x10000000`. The launcher owns
`0x10FBF000`–`0x10FFFFFF`: a 4 KB ZERO_BLOCK at `0x10FBF000`, which holds the
image's original sector 0, then 256 KB of launcher code at `0x10FC0000`. A
firmware that erases or programs anything in that range at run time destroys
the launcher. The launcher's own UF2 check only covers the image, not what the
firmware writes later.

## Current releases

From the [FRANK firmware hub](https://github.com/rh1tech/frank-firmware),
rewritten by `tools/sync_catalog.py` for every launcher release.
`tools/sync_catalog.py --uf2 m2 /Volumes/CARD` puts the files for a board on a
card.

<!-- hub:begin (tools/sync_catalog.py) -->
| SD entry | Firmware | Version | Boards | File for M2 (or the first board) |
|---|---|---|---|---|
| `386` | [rh1tech/frank-386](https://github.com/rh1tech/frank-386) | [1.09](https://github.com/rh1tech/frank-386/releases/tag/v1.09) | M1 M2 Z0 OP | `frank-386_m2_1_09.uf2` |
| `apple` | [rh1tech/frank-apple](https://github.com/rh1tech/frank-apple) | [3.01](https://github.com/rh1tech/frank-apple/releases/tag/release_3_01) | M1 M2 Z0 NA NB FZ FN OP AF OL PB | `frank_apple_m2_hdmi_504_3_01.uf2` |
| `athena` | [rh1tech/athena](https://github.com/rh1tech/athena) | [1.03](https://github.com/rh1tech/athena/releases/tag/v1.03) | M2 Z0 | `m2_athena_504_1_03.uf2` |
| `build` | [rh1tech/frank-build](https://github.com/rh1tech/frank-build) | [1.01](https://github.com/rh1tech/frank-build/releases/tag/v1.01) | M1 M2 NA NB FZ FN OP AF OL PB | `m2_frank-build_hdmi_1_01.uf2` |
| `c64` | [rh1tech/frank-c64](https://github.com/rh1tech/frank-c64) | [3.01](https://github.com/rh1tech/frank-c64/releases/tag/v3.01) | M1 M2 Z0 NA NB FZ FN OP AF OL PB | `frank-c64_m2_hdmi_504_3_01.uf2` |
| `carma` | [rh1tech/frank-carma](https://github.com/rh1tech/frank-carma) | [2.02](https://github.com/rh1tech/frank-carma/releases/tag/v2.02) | M1 M2 Z0 NA NB FZ FN OP AF OL PB | `m2_frank-carma_hdmi_504_2_02.uf2` |
| `cpc` | [rh1tech/frank-cpc](https://github.com/rh1tech/frank-cpc) | [3.01](https://github.com/rh1tech/frank-cpc/releases/tag/v3.01) | M1 M2 Z0 NA NB FZ FN OP AF OL PB | `m2_frank-cpc_hdmi_504_3_01.uf2` |
| `dev` | [rh1tech/frank-dev](https://github.com/rh1tech/frank-dev) | [1.01](https://github.com/rh1tech/frank-dev/releases/tag/v1.01) | M1 | `m1_frank-dev_1_01.uf2` |
| `diablo` | [rh1tech/frank-diablo](https://github.com/rh1tech/frank-diablo) | [1.08](https://github.com/rh1tech/frank-diablo/releases/tag/v1.08) | M2 Z0 NA NB FZ FN OL | `m2_frank-diablo_504_1_08.uf2` |
| `digger` | [rh1tech/frank-digger](https://github.com/rh1tech/frank-digger) | [1.02](https://github.com/rh1tech/frank-digger/releases/tag/v1.02) | M1 M2 | `frank-digger_m2_1_02.uf2` |
| `dk1` | [rh1tech/frank-dk1](https://github.com/rh1tech/frank-dk1) | [2.01](https://github.com/rh1tech/frank-dk1/releases/tag/v2.01) | M2 Z0 NA NB FZ FN OL | `m2_frank-dk1_2_01.uf2` |
| `ecat-agat` | [rh1tech/frank-ecat](https://github.com/rh1tech/frank-ecat) | [2.01](https://github.com/rh1tech/frank-ecat/releases/tag/v2.01) | M1 M2 Z0 NA NB FZ FN OP AF OL PB | `m2_frank-ecat-agat_hdmi_2_01.uf2` |
| `ecat-bk` | [rh1tech/frank-ecat](https://github.com/rh1tech/frank-ecat) | [2.01](https://github.com/rh1tech/frank-ecat/releases/tag/v2.01) | M1 M2 Z0 NA NB FZ FN OP AF OL PB | `m2_frank-ecat-bk_hdmi_2_01.uf2` |
| `ecat-dvk` | [rh1tech/frank-ecat](https://github.com/rh1tech/frank-ecat) | [2.01](https://github.com/rh1tech/frank-ecat/releases/tag/v2.01) | M1 M2 Z0 NA NB FZ FN OP AF OL PB | `m2_frank-ecat-dvk_hdmi_2_01.uf2` |
| `ecat-e85` | [rh1tech/frank-ecat](https://github.com/rh1tech/frank-ecat) | [2.01](https://github.com/rh1tech/frank-ecat/releases/tag/v2.01) | M1 M2 Z0 NA NB FZ FN OP AF OL PB | `m2_frank-ecat-e85_hdmi_2_01.uf2` |
| `ecat-irisha` | [rh1tech/frank-ecat](https://github.com/rh1tech/frank-ecat) | [2.01](https://github.com/rh1tech/frank-ecat/releases/tag/v2.01) | M1 M2 Z0 NA NB FZ FN OP AF OL PB | `m2_frank-ecat-irisha_hdmi_2_01.uf2` |
| `ecat-orion` | [rh1tech/frank-ecat](https://github.com/rh1tech/frank-ecat) | [2.01](https://github.com/rh1tech/frank-ecat/releases/tag/v2.01) | M1 M2 Z0 NA NB FZ FN OP AF OL PB | `m2_frank-ecat-orion_hdmi_2_01.uf2` |
| `ecat-poisk` | [rh1tech/frank-ecat](https://github.com/rh1tech/frank-ecat) | [2.01](https://github.com/rh1tech/frank-ecat/releases/tag/v2.01) | M1 M2 Z0 NA NB FZ FN OP AF OL PB | `m2_frank-ecat-poisk_hdmi_2_01.uf2` |
| `ecat-pravetz` | [rh1tech/frank-ecat](https://github.com/rh1tech/frank-ecat) | [2.01](https://github.com/rh1tech/frank-ecat/releases/tag/v2.01) | M1 M2 Z0 NA NB FZ FN OP AF OL PB | `m2_frank-ecat-pravetz_hdmi_2_01.uf2` |
| `ecat-rk86` | [rh1tech/frank-ecat](https://github.com/rh1tech/frank-ecat) | [2.01](https://github.com/rh1tech/frank-ecat/releases/tag/v2.01) | M1 M2 Z0 NA NB FZ FN OP AF OL PB | `m2_frank-ecat-rk86_hdmi_2_01.uf2` |
| `ecat-uknc` | [rh1tech/frank-ecat](https://github.com/rh1tech/frank-ecat) | [2.01](https://github.com/rh1tech/frank-ecat/releases/tag/v2.01) | M1 M2 Z0 NA NB FZ FN OP AF OL PB | `m2_frank-ecat-uknc_hdmi_2_01.uf2` |
| `ecat-unior` | [rh1tech/frank-ecat](https://github.com/rh1tech/frank-ecat) | [2.01](https://github.com/rh1tech/frank-ecat/releases/tag/v2.01) | M1 M2 Z0 NA NB FZ FN OP AF OL PB | `m2_frank-ecat-unior_hdmi_2_01.uf2` |
| `emu80-bashkiria` | [rh1tech/frank-emu80](https://github.com/rh1tech/frank-emu80) | [1.01](https://github.com/rh1tech/frank-emu80/releases/tag/v1.01) | M1 M2 Z0 NA NB FZ FN OP AF OL PB | `m2_frank-emu80-bashkiria_hdmi_1_01.uf2` |
| `emu80-byte` | [rh1tech/frank-emu80](https://github.com/rh1tech/frank-emu80) | [1.01](https://github.com/rh1tech/frank-emu80/releases/tag/v1.01) | M1 M2 Z0 NA NB FZ FN OP AF OL PB | `m2_frank-emu80-byte_hdmi_1_01.uf2` |
| `emu80-korvet` | [rh1tech/frank-emu80](https://github.com/rh1tech/frank-emu80) | [1.01](https://github.com/rh1tech/frank-emu80/releases/tag/v1.01) | M1 M2 Z0 NA NB FZ FN OP AF OL PB | `m2_frank-emu80-korvet_hdmi_1_01.uf2` |
| `emu80-lvov` | [rh1tech/frank-emu80](https://github.com/rh1tech/frank-emu80) | [1.01](https://github.com/rh1tech/frank-emu80/releases/tag/v1.01) | M1 M2 Z0 NA NB FZ FN OP AF OL PB | `m2_frank-emu80-lvov_hdmi_1_01.uf2` |
| `emu80-mikro80` | [rh1tech/frank-emu80](https://github.com/rh1tech/frank-emu80) | [1.01](https://github.com/rh1tech/frank-emu80/releases/tag/v1.01) | M1 M2 Z0 NA NB FZ FN OP AF OL PB | `m2_frank-emu80-mikro80_hdmi_1_01.uf2` |
| `emu80-okean` | [rh1tech/frank-emu80](https://github.com/rh1tech/frank-emu80) | [1.01](https://github.com/rh1tech/frank-emu80/releases/tag/v1.01) | M1 M2 Z0 NA NB FZ FN OP AF OL PB | `m2_frank-emu80-okean_hdmi_1_01.uf2` |
| `emu80-partner` | [rh1tech/frank-emu80](https://github.com/rh1tech/frank-emu80) | [1.01](https://github.com/rh1tech/frank-emu80/releases/tag/v1.01) | M1 M2 Z0 NA NB FZ FN OP AF OL PB | `m2_frank-emu80-partner_hdmi_1_01.uf2` |
| `emu80-pk8000` | [rh1tech/frank-emu80](https://github.com/rh1tech/frank-emu80) | [1.01](https://github.com/rh1tech/frank-emu80/releases/tag/v1.01) | M1 M2 Z0 NA NB FZ FN OP AF OL PB | `m2_frank-emu80-pk8000_hdmi_1_01.uf2` |
| `emu80-rk` | [rh1tech/frank-emu80](https://github.com/rh1tech/frank-emu80) | [1.01](https://github.com/rh1tech/frank-emu80/releases/tag/v1.01) | M1 M2 Z0 NA NB FZ FN OP AF OL PB | `m2_frank-emu80-rk_hdmi_1_01.uf2` |
| `emu80-spec` | [rh1tech/frank-emu80](https://github.com/rh1tech/frank-emu80) | [1.01](https://github.com/rh1tech/frank-emu80/releases/tag/v1.01) | M1 M2 Z0 NA NB FZ FN OP AF OL PB | `m2_frank-emu80-spec_hdmi_1_01.uf2` |
| `emu80-spmx` | [rh1tech/frank-emu80](https://github.com/rh1tech/frank-emu80) | [1.01](https://github.com/rh1tech/frank-emu80/releases/tag/v1.01) | M1 M2 Z0 NA NB FZ FN OP AF OL PB | `m2_frank-emu80-spmx_hdmi_1_01.uf2` |
| `emu80-vector` | [rh1tech/frank-emu80](https://github.com/rh1tech/frank-emu80) | [1.01](https://github.com/rh1tech/frank-emu80/releases/tag/v1.01) | M1 M2 Z0 NA NB FZ FN OP AF OL PB | `m2_frank-emu80-vector_hdmi_1_01.uf2` |
| `fodder` | [rh1tech/frank-fodder](https://github.com/rh1tech/frank-fodder) | [2.01](https://github.com/rh1tech/frank-fodder/releases/tag/v2.01) | M1 M2 Z0 NA NB FZ FN OP AF OL PB | `m2_frank-fodder_2_01.uf2` |
| `frank-amiga` | [rh1tech/frank-amiga](https://github.com/rh1tech/frank-amiga) | [2.05](https://github.com/rh1tech/frank-amiga/releases/tag/v2.05) | M1 M2 Z0 NA NB FZ FN OP AF OL | `frank-amiga_m2_hdmi_504_2_05.uf2` |
| `gamepad` | [rh1tech/frank-gamepad](https://github.com/rh1tech/frank-gamepad) | [1.03](https://github.com/rh1tech/frank-gamepad/releases/tag/v1.03) | M2 | `frank-gamepad.uf2` |
| `genesis` | [rh1tech/frank-genesis](https://github.com/rh1tech/frank-genesis) | [2.03](https://github.com/rh1tech/frank-genesis/releases/tag/v2.03) | M1 M2 Z0 NA NB OP OL PB | `m2_frank-genesis_2_03.uf2` |
| `idtech1` | [rh1tech/frank-idtech1](https://github.com/rh1tech/frank-idtech1) | [3.02](https://github.com/rh1tech/frank-idtech1/releases/tag/v3.02) | M1 M2 Z0 NA NB FZ FN OP AF OL | `m2_frank-idtech1_3_02.uf2` |
| `mac` | [rh1tech/frank-mac](https://github.com/rh1tech/frank-mac) | [1.12](https://github.com/rh1tech/frank-mac/releases/tag/v1.12) | M1 M2 Z0 NA NB FZ FN OP AF OL | `m2_frank-mac_1_12.uf2` |
| `micro` | [rh1tech/frank-micro](https://github.com/rh1tech/frank-micro) | [3.01](https://github.com/rh1tech/frank-micro/releases/tag/v3.01) | M1 M2 Z0 NA NB FZ FN OP AF OL PB | `m2_frank-micro_hdmi_504_3_01.uf2` |
| `msx` | [rh1tech/frank-msx](https://github.com/rh1tech/frank-msx) | [2.01](https://github.com/rh1tech/frank-msx/releases/tag/v2.01) | M1 M2 Z0 NA NB FZ FN OP AF OL PB | `frank_msx_m2_hdmi_504_2_01.uf2` |
| `neogeo` | [rh1tech/frank-neogeo](https://github.com/rh1tech/frank-neogeo) | [1.02](https://github.com/rh1tech/frank-neogeo/releases/tag/v1.02) | M1 M2 Z0 NA NB FZ FN OP AF OL PB | `m2_frank-neogeo_1_02.uf2` |
| `nes` | [rh1tech/frank-nes](https://github.com/rh1tech/frank-nes) | [2.03](https://github.com/rh1tech/frank-nes/releases/tag/v2.03) | M1 M2 Z0 NA NB FZ FN OP AF OL PB | `m2_frank-nes_hdmi_2_03.uf2` |
| `prince` | [rh1tech/frank-prince](https://github.com/rh1tech/frank-prince) | [2.00](https://github.com/rh1tech/frank-prince/releases/tag/release_2_00) | M1 M2 Z0 NA NB FZ FN OP AF OL | `m2_frank-prince_2_00.uf2` |
| `quake2` | [rh1tech/frank-quake2](https://github.com/rh1tech/frank-quake2) | [2.02](https://github.com/rh1tech/frank-quake2/releases/tag/v2.02) | M1 M2 Z0 NA NB FZ FN OP AF OL PB | `m2_frank-quake2_2_02.uf2` |
| `quest` | [rh1tech/frank-quest](https://github.com/rh1tech/frank-quest) | [2.11](https://github.com/rh1tech/frank-quest/releases/tag/v2.11) | M1 M2 Z0 NA NB FZ FN OP AF OL PB | `m2_frank-quest_hdmi_504_2_11.uf2` |
| `redalert` | [rh1tech/frank-redalert](https://github.com/rh1tech/frank-redalert) | [2.01](https://github.com/rh1tech/frank-redalert/releases/tag/v2.01) | M2 Z0 NA NB FZ FN AF OL | `m2_frank-redalert_504_2_01.uf2` |
| `snes` | [rh1tech/frank-snes](https://github.com/rh1tech/frank-snes) | [2.03](https://github.com/rh1tech/frank-snes/releases/tag/v2.03) | M1 M2 Z0 NA NB FZ FN OP OL PB | `m2_frank-snes_2_03.uf2` |
| `speccy` | [drewpo28/pico-speccy](https://github.com/drewpo28/pico-speccy) | [1.1.7](https://github.com/drewpo28/pico-speccy/releases/tag/v1.1.7) | M1 M2 Z0 OP OL | `UVp2-speccy-VGA-HDMI-4MB-1.1.7.uf2` |
| `speccyp` | [billgilbert7000/SpeccyP](https://github.com/billgilbert7000/SpeccyP) | [1.8.0](https://github.com/billgilbert7000/SpeccyP/tree/main/release) | M1 M2 Z0 | `SpeccyP_1.8.0_m2p2_hdmi_audio.uf2` |
| `video` | [rh1tech/frank-video](https://github.com/rh1tech/frank-video) | [2.03](https://github.com/rh1tech/frank-video/releases/tag/v2.03) | M1 M2 Z0 NA NB FZ FN OP AF OL PB | `m2_frank-video_hdmi_2_03.uf2` |
| `war1` | [rh1tech/frank-war1](https://github.com/rh1tech/frank-war1) | [2.02](https://github.com/rh1tech/frank-war1/releases/tag/v2.02) | M1 M2 Z0 NA NB FZ FN OP AF OL PB | `m2_frank-war1_2_02.uf2` |
| `wolf3d` | [rh1tech/frank-wolf3d](https://github.com/rh1tech/frank-wolf3d) | [2.01](https://github.com/rh1tech/frank-wolf3d/releases/tag/v2.01) | M1 M2 Z0 NA NB FZ FN OP AF OL PB | `m2_frank-wolf3d_2_01.uf2` |
<!-- hub:end -->

The tables below are the hand-made notes of what each firmware does to the
flash; their versions are the ones that were checked.

## All rh1tech firmware repositories

Board tokens come from the release asset names: `m1`/`m1p2` → M1,
`m2`/`m2p2` → M2, `z0`/`z0p2` → Z0. Core 2 (`core2`, `c2`), `z2`, `pc`, `dv`,
`tw`, `s2`, RP2040 (`p1`, `rp2040`) and RISC-V builds are ignored. The asset
shown is the one to use: the HDMI build with sound over HDMI where one exists
(HSTX on M2, `hdmi-pio-audio` on M1/Z0), otherwise the plain HDMI build. "+N"
counts the other variants for that board (VGA, TV, PIO/HSTX, audio path or
clock).

| Firmware | Boards | Release asset per board (latest) | Flash collision | Status | Notes |
|---|---|---|---|---|---|
| frank-386 (v1.08) | M1 M2 | M1 `frank-386_m1_1_08.uf2`; M2 `frank-386_m2_1_08.uf2` | none | Supported | SD entry `386`. Needs 8 MB PSRAM. `frank-386_z2_1_08.uf2` is built for the Waveshare RP2350-PiZero, the same board as Z0, so it is a Z0 candidate; the token rules ignore `z2` and it is untested with the launcher |
| frank-amiga | – | no release | – | Out of scope | FRANK Core 2 (dual RP2350) only. For M1/M2/Z0 see drewpo28/pico-amiga below |
| frank-apple (v2.03) | M1 M2 Z0 NA NB FZ FN AF OL | `frank_apple_<board>_hdmi_504_2_03.uf2` | none | Supported | SD entry `apple` |
| frank-blood (v1.06) | M1 M2 Z0 NA NB FZ FN AF OL | `<board>_frank-blood_hdmi_504_1_06.uf2` | none | Supported | SD entry `blood` |
| frank-c64 (v2.03) | M1 M2 Z0 NA NB FZ FN AF OL | `frank-c64_<board>_hdmi_504_2_03.uf2` | none (cartridges from `0x100000`) | Supported | SD entry `c64` |
| frank-castle (v2.00) | M2 NA NB FZ FN OP AF OL PB | `<board>_frank-castle_2_00.uf2` | none (14 MB image, ends below `0x10FBF000`) | Supported | SD entry `castle` |
| frank-cabal | – | no release | – | Out of scope | ScummVM work in progress; frank-quest is the released ScummVM port |
| frank-cpc (v2.01) | M1 M2 Z0 NA NB FZ FN AF OL | `<board>_frank-cpc_hdmi_504_2_01.uf2` | none | Supported | SD entry `cpc` |
| frank-digger (v1.01) | M1 M2 | M1 `frank-digger_m1_1_01.uf2`; M2 `frank-digger_m2_1_01.uf2` | conditional: high scores at `PICO_FLASH_SIZE_BYTES - 4K` | Supported | The release is built with a 4 MB flash size, so scores land at `0x3FF000`, well below the launcher. A 16 MB build would erase `0xFFF000` (launcher code) |
| frank-dino (v1.00) | own board | `frank-dino-1.00.uf2` | – | Out of scope | dino_z80 board (real Z80), not M1/M2/Z0 |
| frank-doom (release_1_12) | M1 M2 | archived | – | Out of scope | Archived; superseded by frank-idtech1 |
| frank-duke3d (v2.06) | M1 M2 Z0 NA NB FZ FN AF OL | `<board>_frank-duke3d_hdmi_504_2_06.uf2` | none | Supported | SD entry `duke3d` |
| frank-ecat (v1.00) | M2 | M2 `m2p2_frank-ecat-<machine>_1_00.uf2`, 11 machines | none (its own data hole at `0x10F00000`, below the launcher) | Supported | SD entries `ecat-agat`, `ecat-bk`, `ecat-dvk`, `ecat-e85`, `ecat-irisha`, `ecat-orion`, `ecat-poisk`, `ecat-pravetz`, `ecat-rk86`, `ecat-uknc`, `ecat-unior`. Software from `frank-ecat-sdcard_1_00.zip` goes in `/ecat/` |
| frank-fodder (v2.00) | M1 M2 Z0 NA NB FZ FN OP AF OL | `<board>_frank-fodder_2_00.uf2` | none | Supported | SD entry `fodder` |
| frank-gamepad (v1.02) | M2 | `frank-gamepad.uf2` (no board token; the README says M2 only) | none | Supported | SD entry `gamepad` |
| frank-genesis (v1.02) | M1 M2 | `frank-genesis_<m1\|m2>_378_133_1_02.uf2` (+1 each, 504 MHz) | none | Supported | SD entry `genesis` |
| frank-heretic (release_1_03) | M1 M2 | archived | – | Out of scope | Archived; superseded by frank-idtech1 |
| frank-idtech1 (v3.01) | M1 M2 Z0 NA NB FZ FN OP AF OL PB | `<board>_frank-idtech1_3_01.uf2` | none | Supported | SD entry `idtech1` (DOOM, Heretic, Hexen, Strife) |
| frank-linux | – | no release | – | Out of scope | FRANK Core 2 only |
| frank-manul (after v1.00) | M2 | `frank-manul_m2_X_YY.uf2` | none after 1.00: started from here, its storage is `0xFAF000`-`0xFBEFFF`. **1.00 writes over the launcher** | Supported | No SD entry |
| frank-micro (v2.01) | M1 M2 Z0 NA NB FZ FN AF OL | `<board>_frank-micro_hdmi_504_2_01.uf2` | none | Supported | SD entry `micro` |
| frank-msx (v1.00) | M1 M2 Z0 NA NB FZ FN AF OL | `frank_msx_<board>_dvi_504_1_00.uf2` | none (cartridges in `0x100000`-`0x380000`) | Supported | SD entry `msx` |
| frank-nes (v1.12) | M1 M2 Z0 | M1 `m1p2_frank-nes_1_12_hdmi_vga.uf2`; M2 `m2p2_frank-nes_1_12_hdmi_hstx.uf2`; Z0 `z0p2_frank-nes_1_12_hdmi_vga.uf2` (+1 M1, +3 M2) | none | Supported | SD entry `nes`. HSTX on M2 carries HDMI audio |
| frank-netcard (v1.01) | – | `frank-netcard_1_01.bin` | – | Out of scope | ESP8266 firmware |
| frank-os (v1.04) | M2 | M2 `frankos_m2_1_04_hdmi.uf2` (+1 VGA) | **yes**: a rival launcher with its own layout in the top 1 MB | Unsupported | See the fixes below |
| frank-prince (v2.00) | M1 M2 Z0 NA NB FZ FN OP AF OL | `<board>_frank-prince_2_00.uf2` | none | Supported | SD entry `prince` |
| frank-quake2 (v2.00) | M1 M2 Z0 NA NB FZ FN OP AF OL PB | `<board>_frank-quake2_2_00.uf2` | none since 2.00: the asset image ends at `0xFBF000`. **1.04 and older write over the launcher** | Supported | SD entry `quake2` |
| frank-quest (v1.00) | M1 M2 | `<m1p2\|m2p2>_frank-quest_1_00.uf2` | none | Supported | SD entry `quest` |
| frank-snes (v1.11) | M1 M2 | `frank-snes_<m1\|m2>_1_11.uf2` | none | Supported | SD entry `snes` |
| frank-test (after v1.13) | (all RP2350) | `frank-test_X_YY_rp2350a.uf2`, `..._rp2350b.uf2` | none after 1.13: started from here, its settings go to `0xFBE000`. **1.13 and older write over the launcher** | Supported | No SD entry |
| frank-video (v2.00) | M1 M2 Z0 NA NB FZ FN OP AF OL PB | `<board>_frank-video_2_00.uf2` | none | Supported | SD entry `video` |
| frank-war1 (v2.00) | M1 M2 Z0 NA NB FZ FN OP AF OL | `<board>_frank-war1_2_00.uf2` | none | Supported | SD entry `war1` |
| frank-wolf3d (v1.01) | M1 M2 | `frank-wolf3d_<m1\|m2>_1_01.uf2` (+1 each, 504 MHz) | none | Supported | SD entry `wolf3d` |
| frank-xt8086 (v1.00) | own board | `frank-xt8086-1.00.uf2` | – | Out of scope | xt8086 beta board (real 8086) |
| frank-neogeo (after v1.00) | M1 M2 NA NB FZ FN AF OL | `<board>_frank-neogeo_X_YY.uf2` | none since the `__frank_flash_reserve` in its CMakeLists.txt: games end at `0xFB0000`. **1.00 writes over the launcher** with a big game | Supported | SD entry `neogeo` |
| frank-mac (v1.10) | M1 M2 NA NB FZ FN OP AF OL | `<board>_frank-mac_1_10.uf2` | none | Supported | SD entry `mac` |
| frank-dk1 (v2.00) | M2 NA NB FZ FN OL | `<board>_frank-dk1_2_00.uf2` | none (its cache ends at `0xFBF000`) | Supported | SD entry `dk1` |
| frank-redalert (v1.10) | M2 NA NB FZ FN AF OL | `<board>_frank-redalert_504_1_10.uf2` | none (its cache ends at `0xFBF000`) | Supported | SD entry `redalert` |
| frank-diablo (v1.07) | M2 Z0 NA NB FZ FN OL | `<board>_frank-diablo_504_1_07.uf2` | none (its cache ends at `0xFBF000`) | Supported | SD entry `diablo` |
| frank-xcom (0.02) | M2 | `<board>_frank-xcom_0_02.uf2` | none (its cache ends at `0xFBF000`) | Supported | SD entry `xcom` |
| frank-build (v1.00) | M1 M2 NA NB FZ FN OP AF OL PB | `<board>_frank-build_hdmi_1_00.uf2` | none | Supported | SD entry `build` |
| frank-carma (v1.05) | M1 M2 Z0 NA NB FZ FN AF OL | `<board>_frank-carma_hdmi_504_1_05.uf2` | none | Supported | SD entry `carma` |
| frank-redneck (v1.03) | M1 M2 Z0 NA NB FZ FN AF OL | `<board>_frank-redneck_hdmi_504_1_03.uf2` | none | Supported | SD entry `redneck` |
| frank-shadowwarrior (v1.04) | M1 M2 Z0 NA NB FZ FN AF OL | `<board>_frank-shadowwarrior_hdmi_504_1_04.uf2` | none | Supported | SD entry `shadowwarrior` |
| frank-emu80 (v1.00) | M1 M2 Z0 NA NB FZ FN OP AF OL PB | `<board>_frank-emu80-<family>_1_00.uf2`, 12 families | none (its hot code from `0x3C0000`) | Supported | SD entries `emu80-<family>` |
| murmulator-os2 (fork) | – | no release in the fork | – | Out of scope | Fork of DnCraptor's OS, which is its own launcher (see the incompatible list) |
| SpeccyP (fork) | – | no release in the fork | – | (see below) | The catalogue uses upstream billgilbert7000/SpeccyP |

Not firmware, so not listed above: frank, frank-lab, frank-archive,
frank-firmware, frank-rh1-tech, frank-hdmi-audio (a library), frank-kickstart
itself, sotn-decomp and psyz (game-code forks used by frank-castle), and the
RP2040/ESP32 projects (hecate, iris, hermes, nyx, echo, keyboard, ps2lib,
protea32).

### Other authors

Only pico-speccy and SpeccyP are listed. Murmulator OS is kept out: it is its
own launcher and uses the same flash. Other authors looked at for this list:
DnCraptor, drewpo28, xrip and billgilbert7000. xrip's own releases are 2023–2024
RP2040 builds without a board token; the current RP2350 builds of his emulators
are published from the DnCraptor forks, so they are listed under DnCraptor.
"Image end" is the highest address in the M2 UF2 (the single RP2350-E10
"absolute" block at `0x10FFFF00` ignored); every image listed is RP2350 ARM-S.

| Firmware (version) | SD entry | M1 asset | M2 asset | Z0 asset | Flash risk | Notes |
|---|---|---|---|---|---|---|
| drewpo28/pico-speccy (1.1.1) | `speccy` | `m1p2-speccy-VGA-HDMI-4MB-1.1.1.uf2` | `m2p2-speccy-VGA-HDMI-HSTX-4MB-1.1.1.uf2` | `z0p2-speccy-VGA-HDMI-4MB-1.1.1.uf2` | low with the **-4MB** builds (see below); **the -16MB builds collide** | Successor of pico-spec: 48K to +3, Pentagon, Profi, Quorum, ALF; MIDI and Betadisk. PSRAM recommended. 1.1.2 is a pre-release |
| billgilbert7000/SpeccyP (1.8.0, `release/` folder) | `speccyp` | `SpeccyP_1.8.0_m1p2.uf2` | `SpeccyP_1.8.0_m2p2.uf2` (+1 HDMI audio) | `SpeccyP_1.8.0_z0p2.uf2` (+1 PCM5122) | none (no flash writes) | No GitHub releases; the `release/` folder still tops out at 1.8.0 |

Skipped although compatible: DnCraptor/pico-nes v.3.0.4 (`dendy`; InfoNES, a
duplicate of frank-nes), and DnCraptor's forks of frank-386 (murm386 v.1.18),
frank-c64 (murmc64 v.1.05, older than 1.07) and frank-apple (murmapple RC6),
which duplicate the rh1tech entries.

**pico-speccy: use the `-4MB` builds.** Without PSRAM it writes its General
MIDI wavetable bank into flash, from the end of the image up to the build's
flash size. In the `-4MB` builds that ends at the 4 MB mark, far below the
launcher. The `-16MB` builds run the bank up to 16 MB and overwrite the
launcher at `0x10FBF000`+ the first time the bank is written; do not use them
with frank-kickstart.

## Firmware that writes flash

A firmware that keeps something in the flash stays below `0xFBF000`. On
frank-sdk that is one line, and a limit on a 64 KB boundary suits block erases:

```cmake
add_link_options(-Wl,--defsym=__frank_flash_reserve=0xFB0000)
```

One that must keep an old address when it is flashed by itself can ask whether
the launcher is there: `*(uint32_t *)0x10FBFFFC == 0x3836D91A` (frank-test and
frank-manul do).

A frank-sdk firmware may restart itself (new clocks, a game copied into the
flash): the launcher lets it go on, with its SRAM as it left it.

## Unsupported

- **frank-os** (local clone `rhea`). It is a launcher too: its system table is
  at `0x10FFF000` (`rhea/src/sys_table.h:39`), its own ZERO_BLOCK is at
  `0xEFF000` (`rhea/src/app.c:158-159`), and the OS and its apps live in the
  top 1 MB. That overlaps the launcher, and the two boot redirects fight.
  **Fix:** none that is small. Use frank-os instead of frank-kickstart, not
  with it, or move its whole reserved area below `0xFBF000` and drop its boot
  redirect.

### Incompatible third-party firmware

- **DnCraptor/murmulator-os2** (v.2.3.2). The UF2 itself is placed at
  `0x10FBF000`–`0x10FEC000` and `0x10FFF000` (`ZERO_BLOCK_OFFSET` =
  16 MB − 256 KB − 4 KB): it is a launcher/OS living in the same slot, and its
  built-in UF2 flasher rewrites flash. The same goes for murmulator-os
  (v.0.3.5) and pico-launcher (v3), which are launchers too.
- **DnCraptor/pico-mm** (PicoMite MMBasic, V7.0.00b9 RC5). Its `A:` drive
  (LittleFS) runs from the system area to the detected flash size, so it
  formats and writes over `0xFBF000`. It would need a build with a capped
  flash size. The older PicoMiteAllVersions has the same drive.
- **DnCraptor/atari800** (v.3.2.6). The released builds are VGA only; HDMI
  code exists in the source but is not released. Recheck later.
- **M1 VGA only, no HDMI or M2 build**: pico-pce (v.1.1.1), pc (286 PC, RC1,
  superseded by frank-386), pico-mac- (Macintosh 128K/512K).
- **Other**: PicoVoxel (ST7789 LCD only), pico-rk86 (one RP2040 VGA build;
  ecat-rk86 covers the machine).

Not checked here (other authors, M2 builds published): PicoPlus-devel's
pico-outrun, pico-galagino and pico-genesisPlus.

## SD card layout & naming convention

```
/kickstart/<name>.uf2    the firmware (any release build, renamed)
/kickstart/<name>.xml    metadata (optional)
/kickstart/<name>.bmp    cover art (optional)
/kickstart/.last         written by the launcher: the firmware now in flash
```

**Convention: `<name>` is the firmware's short name, which is the repository
name without `frank-`.** For example `nes`, `snes`, `idtech1`, `war1`,
`castle`. frank-ecat has one firmware per machine family, so it gets one entry
per family: `ecat-<machine>` (`ecat-bk`, `ecat-uknc`, …), the machine part of
`frank-ecat-<machine>`. Third-party firmware gets a short name for what it
runs: `speccy` (pico-speccy), `speccyp`. Download the build for your board from the
tables above and rename the release UF2 to `<name>.uf2`, for example:

```
m2p2_frank-nes_1_12_hdmi_hstx.uf2           ->  /kickstart/nes.uf2
frank-idtech1_z0_1_01.uf2                   ->  /kickstart/idtech1.uf2
m2p2_frank-ecat-uknc_1_00.uf2               ->  /kickstart/ecat-uknc.uf2
m2p2-speccy-VGA-HDMI-HSTX-4MB-1.1.1.uf2     ->  /kickstart/speccy.uf2
```

The other option was to keep the release file name minus the version. It was
rejected for these reasons:

- The release names carry the board and build variant (`m1p2_…_hdmi_vga`,
  `…_378_133_…`) and follow a different pattern in almost every repository. One
  metadata pair per build would mean 9 XML files for NES alone.
- One file per firmware also means a new release only needs the UF2 swapped.
- The existing entries and `tools/host_render.sh` (which uses `apple`, `nes`
  and `bk`) already work this way.

Every XML lists its boards in `<boards>`. The launcher shows them as pills
and warns when the running board is not listed. When an XML has no `<boards>`,
the launcher reads board tokens from the file name. So someone who keeps the
release file name and has no XML still gets the per-build warning. With a
`<boards>` list, a wrong-board build (an M1 file on an M2 board, say) is not
caught. Pick the right build when you download.

XML format (UTF-8, under 4 KB, `&amp; &lt; &gt;` for `& < >`):

```xml
<firmware>
  <title>NES</title>
  <version>1.12</version>
  <author>Mikhail Matveev; QuickNES</author>
  <website>https://github.com/rh1tech/frank-nes</website>
  <description>Two or three plain sentences.</description>
  <controls>One short line.</controls>
  <boards>m1 m2 z0</boards>
</firmware>
```

What fits on screen (measured with `tools/host_render.sh`): the title on one
line is about 20 characters; a two-line title costs a line of description.
The `v<version> · <author>` line is about 40 characters. With the board pills
shown, the description gets 3 lines of about 45 characters (roughly 130
characters) and the controls 2 lines (about 90). Anything longer is cut with
an ellipsis.

Cover art: `python3 tools/mkcover.py image IN.png OUT.bmp` (fills the card),
`… cutout IN.png OUT.bmp [--remove-bg TOL]` (an object with transparency,
shown floating with a shadow), or
`… screenshot IN.png OUT.bmp --title "…" --kind GAME|CONSOLE|COMPUTER|OS|TOOL`
(200x300 at most 240x320, 8-bit, 128 colours; `#FF00FF` is transparent).
Bottom-up and top-down BMPs both load. Sources and licences of the bundled
covers: [COVERS.md](COVERS.md).

## Return to launcher

No firmware has a "back to the launcher" command yet. Power-cycling always
returns to the launcher. The flashed image's reset vector points at the
launcher (`src/flash/flash_uf2.c:73-80`), and the launcher's boot redirect
(`src/fw_boot_redirect.c:25-52`) jumps into the firmware only when
`watchdog_hw->scratch[0]` holds the one-shot boot magic `0x383DA910` that the
launcher sets just before it reboots into the firmware. In the launcher, the
installed firmware is preselected, and starting it again does not reflash it.

This also means any software reset by a firmware (a watchdog reboot) already
lands in the launcher, not back in the firmware. A firmware author can add an
explicit menu item. Set the launcher's UI magic and reboot, after the same
clean-up every warm reset needs (frank-ecat's `platform_reboot`):

```c
#include "hardware/watchdog.h"
#include "pico/multicore.h"

void return_to_launcher(void) {
    multicore_reset_core1();          /* stop core 1 first */
    psram_leave_qpi();                /* board code: PSRAM back to SPI mode,
                                         or the boot ROM cannot read flash */
    watchdog_hw->scratch[0] = 0x17F00FFF;   /* SCRATCH_MAGIC_UI */
    watchdog_reboot(0, 0, 0);
    for (;;) tight_loop_contents();
}
```

`0x17F00FFF` tells the launcher to show its UI (it clears the register). It
works the same on a board without the launcher, where it is just a reboot.
