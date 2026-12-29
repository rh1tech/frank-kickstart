#
# frank-kickstart - a UF2 firmware launcher for the RP2350, on frank-sdk
#
# Copyright (c) 2026 Mikhail Matveev <xtreme@rh1.tech>
#
# Licensed under the GNU General Public License v3.0 or later.
#
cmake_minimum_required(VERSION 3.19)

# The board: the frank-sdk boards with HDMI, 8 MB of PSRAM and room for a
# 16 MB flash (frank-sdk/boards/*.yaml); the same list in src/data/catalog.h
set(KS_BOARDS M1 M2 Z0 NA NB FZ FN OP AF OL PB TW)
set(FRANK_BOARD "M2" CACHE STRING "Board: ${KS_BOARDS}")
string(TOUPPER "${FRANK_BOARD}" FRANK_BOARD)
if(NOT FRANK_BOARD IN_LIST KS_BOARDS)
    message(FATAL_ERROR "frank-kickstart: FRANK_BOARD must be one of ${KS_BOARDS}")
endif()

# 256 KB of flash: small code (what has to be fast has its own options)
if(NOT CMAKE_BUILD_TYPE)
    set(CMAKE_BUILD_TYPE MinSizeRel CACHE STRING "Build type" FORCE)
endif()

# frank-sdk: the submodule, or a checkout next to it while both change
set(FRANK_SDK_PATH "${CMAKE_CURRENT_LIST_DIR}/frank-sdk" CACHE PATH "frank-sdk checkout")

# The USB ports. Where the native port is the only USB host it is the
# keyboard's, mouse's and pads': no console on M1/M2/OP/PB (their UART0 pins
# are a PS/2 port), the UART on NA/NB/TW/OL. A bench build takes
# -DFRANK_CONSOLE=usb (the native port is then the console, PS/2 the
# keyboard). FN, FZ, AF, Z0 have the host on PIO-USB: no console there.
if(NOT DEFINED FRANK_CONSOLE)
    if(FRANK_BOARD MATCHES "^(M1|M2|OP|PB|FN|FZ|AF|Z0)$")
        set(FRANK_CONSOLE none CACHE STRING "Console: usb, uart or none")
    elseif(FRANK_BOARD MATCHES "^(NA|NB|TW|OL)$")
        set(FRANK_CONSOLE uart CACHE STRING "Console: usb, uart or none")
    endif()
endif()
if(NOT DEFINED FRANK_USB_HOST AND FRANK_BOARD MATCHES "^(M1|M2|OP|PB|NA|NB|TW|OL)$")
    if(FRANK_CONSOLE STREQUAL "usb")
        set(FRANK_USB_HOST none CACHE STRING "USB host: native, pio or none")
    else()
        set(FRANK_USB_HOST native CACHE STRING "USB host: native, pio or none")
    endif()
endif()

if(NOT DEFINED FRANK_HDMI_BACKEND AND FRANK_BOARD MATCHES "^(M1|Z0)$")
    set(FRANK_HDMI_BACKEND pio CACHE STRING "HDMI back-end: hstx or pio")
endif()

include(${FRANK_SDK_PATH}/cmake/board.cmake)

set(FRANK_VIDEO_OUT "hdmi" CACHE STRING "Video output: hdmi")
if(NOT FRANK_VIDEO_OUT STREQUAL "hdmi" OR FRANK_HDMI_BACKEND MATCHES "^(murm|lut)$")
    message(FATAL_ERROR "frank-kickstart: the picture is HDMI, on the HSTX or the PIO")
endif()

# The launcher lives at the top of a 16 MB chip on every board (M1's board
# file says 4 MB, the stock Pico 2's)
set(PICO_FLASH_SIZE_BYTES 16777216)

# version.txt: "3 0" is 3.00
file(READ "${CMAKE_CURRENT_LIST_DIR}/version.txt" _v)
string(REGEX MATCHALL "[0-9]+" _v "${_v}")
list(GET _v 0 _major)
list(GET _v 1 _minor)
math(EXPR _minor "${_minor}")
if(_minor LESS 10)
    set(_minor "0${_minor}")
endif()
set(FRANK_VERSION "${_major}.${_minor}")

include(${FRANK_SDK_DIR}/pico_sdk_import.cmake)
project(frank-kickstart C CXX ASM)
set(CMAKE_C_STANDARD 11)
set(CMAKE_CXX_STANDARD 17)
pico_sdk_init()
add_subdirectory(${FRANK_SDK_PATH} frank-sdk)

# the PIO makes its pixels at 252 or 504 MHz only; HSTX at 252: many TVs
# take no HDMI from 378 MHz. -DKS_CPU_MHZ=... for another clock on the bench
if(KS_CPU_MHZ)
    set(KS_CLOCK FRANK_CPU_MHZ=${KS_CPU_MHZ})
elseif(FRANK_HDMI_BACKEND STREQUAL "hstx")
    set(KS_CLOCK FRANK_CPU_MHZ=252)
else()
    set(KS_CLOCK FRANK_CPU_MHZ=504 FRANK_VREG=VREG_VOLTAGE_1_60)
endif()

# the biggest pictures and fonts compressed (src/fw/unpack.c)
set(KS_PACK src/fonts/font_title.h:font_title_bitmap src/fonts/font_huge.h:font_huge_bitmap
    src/fonts/font_count.h:font_count_bitmap src/ui/board_art_rle.h:board_art_rle)
string(REGEX REPLACE ":[a-z_]+" "" _pack_in "${KS_PACK}")
find_package(Python3 REQUIRED COMPONENTS Interpreter)
file(MAKE_DIRECTORY ${CMAKE_CURRENT_BINARY_DIR}/packed)
add_custom_command(OUTPUT ${CMAKE_CURRENT_BINARY_DIR}/packed/packed.h
    COMMAND ${Python3_EXECUTABLE} tools/pack.py ${CMAKE_CURRENT_BINARY_DIR}/packed/packed.h ${KS_PACK}
    WORKING_DIRECTORY ${CMAKE_CURRENT_LIST_DIR}
    DEPENDS tools/pack.py ${_pack_in})

add_executable(frank-kickstart
    src/main.c
    src/audio/music.c
    src/data/catalog.c
    src/data/fsio_fatfs.c
    src/flash/flash_uf2.c
    src/fonts/fonts.c
    src/fw/fw_boot.c
    src/fw/small.c
    src/fw/unpack.c
    ${CMAKE_CURRENT_BINARY_DIR}/packed/packed.h
    src/gfx/gfx.c
    src/gfx/palette.c
    src/ui/input.c
    src/ui/ui.c
    src/ui/welcome.c
    src/video/video.c)
if(NOT FRANK_HDMI_BACKEND STREQUAL "hstx")
    target_sources(frank-kickstart PRIVATE src/video/tmds_balanced.c)
endif()
# code that runs while the flash is written: no loops turned into newlib calls
set_source_files_properties(src/video/video.c src/audio/music.c
    PROPERTIES COMPILE_OPTIONS "-O2;-fno-tree-loop-distribute-patterns")
target_include_directories(frank-kickstart PRIVATE src src/audio src/data src/flash src/fw src/gfx src/ui src/video
    ${CMAKE_CURRENT_BINARY_DIR}/packed
    ${FRANK_SDK_PATH}/drivers/video/hstx)
target_compile_options(frank-kickstart PRIVATE -Wall)
target_compile_definitions(frank-kickstart PRIVATE
    FRANK_VERSION="${FRANK_VERSION}"
    BOARD_NAME="${FRANK_BOARD}"
    ${KS_CLOCK}
    FK_PACKED=1
    FRANK_CORE1_STACK=3072
    PICO_FLASH_SIZE_BYTES=16777216
    PICO_MALLOC_PANIC=0
    PICO_HEAP_SIZE=0
    PICO_CORE1_STACK_SIZE=0
    FRANK_PSRAM_MHZ=100
    FRANK_FLASH_MHZ=66
    FRANK_AUDIO_RING=4096
    FRANK_HDMI_AUDIO_RING=4096
    FRANK_VIDEO_CRT=0
    FRANK_CONSOLE_LINE=256)
target_link_libraries(frank-kickstart
    pico_stdlib pico_multicore pico_sync hardware_clocks hardware_dma hardware_pio hardware_irq hardware_vreg
    hardware_watchdog hardware_xip_cache hardware_flash frank_video frank_audio frank_storage frank_input)

# The HSTX driver with 32-bit pixels, 8 bits a channel (src/video/video.c), for
# 16-bit ones: a copy in the build folder, as the SDK is used as it is
function(ks_hstx32)
    get_target_property(_all frank_video INTERFACE_SOURCES)
    set(_src ${_all})
    list(FILTER _src INCLUDE REGEX "hstx/psx_video\\.c$")
    list(LENGTH _src _n)
    if(NOT _n EQUAL 1)
        message(FATAL_ERROR "frank-kickstart: where is frank-sdk's psx_video.c? (${_src})")
    endif()
    file(READ ${_src} _c)
    function(_patch from to)
        string(FIND "${_c}" "${from}" _at)
        if(_at LESS 0)
            message(FATAL_ERROR "frank-kickstart: frank-sdk's psx_video.c no longer has: ${from}")
        endif()
        string(REPLACE "${from}" "${to}" _c "${_c}")
        set(_c "${_c}" PARENT_SCOPE)
    endfunction()
    _patch("set_dma_size(ch, DMA_SIZE_32);\n        ch->transfer_count = MODE_H_ACTIVE_PIXELS / 2;"
           "set_dma_size(ch, DMA_SIZE_32);\n        ch->transfer_count = MODE_H_ACTIVE_PIXELS;")
    _patch("static uint16_t blank_line[" "static uint32_t blank_line[")
    _patch("next_line.pixels = blank_line;" "next_line.pixels = (const uint16_t *)blank_line;")
    _patch("4 << HSTX_CTRL_EXPAND_TMDS_L2_NBITS_LSB | PSXV_ROT_R <<" "7 << HSTX_CTRL_EXPAND_TMDS_L2_NBITS_LSB | 16 <<")
    _patch("4 << HSTX_CTRL_EXPAND_TMDS_L1_NBITS_LSB | PSXV_ROT_G <<" "7 << HSTX_CTRL_EXPAND_TMDS_L1_NBITS_LSB | 8 <<")
    _patch("4 << HSTX_CTRL_EXPAND_TMDS_L0_NBITS_LSB | PSXV_ROT_B <<" "7 << HSTX_CTRL_EXPAND_TMDS_L0_NBITS_LSB | 0 <<")
    _patch("2 << HSTX_CTRL_EXPAND_SHIFT_ENC_N_SHIFTS_LSB | 16 <<" "1 << HSTX_CTRL_EXPAND_SHIFT_ENC_N_SHIFTS_LSB | 0 <<")
    set(_out ${CMAKE_CURRENT_BINARY_DIR}/psx_video.c)
    file(WRITE ${_out} "${_c}")
    list(REMOVE_ITEM _all ${_src})
    set_property(TARGET frank_video PROPERTY INTERFACE_SOURCES ${_all} ${_out})
endfunction()

# The launcher's own boot (src/fw/fw_boot.c, with the choice before the C
# runtime) for frank-sdk's (drivers/storage/frank_launch.c)
get_target_property(_src frank_storage INTERFACE_SOURCES)
list(FILTER _src EXCLUDE REGEX "/frank_launch\\.c$")
set_property(TARGET frank_storage PROPERTY INTERFACE_SOURCES ${_src})
# crt0's reset handler, which that boot goes on to
get_target_property(_crt0 pico_crt0 INTERFACE_SOURCES)
list(FILTER _crt0 INCLUDE REGEX "crt0\\.S$")
set_source_files_properties(${_crt0} PROPERTIES COMPILE_OPTIONS "-include;${CMAKE_CURRENT_LIST_DIR}/src/fw/globals.inc")

frank_firmware(frank-kickstart NAME frank-kickstart)
frank_linker_script(frank-kickstart STACK_KB 16 LAUNCHER_KB 256)
if(FRANK_HDMI_BACKEND STREQUAL "hstx")
    ks_hstx32()
endif()

# The rest is built small (-Os); the picture and the sound at -O2: at -Os GCC
# leaves helpers of the line interrupt in the flash, and core 1 runs it while
# the flash is erased (tools/check_ram.py looks for such calls)
set(_hot "")
foreach(_lib frank_video frank_audio)
    get_target_property(_src ${_lib} INTERFACE_SOURCES)
    list(FILTER _src INCLUDE REGEX "\\.c$")
    list(APPEND _hot ${_src})
endforeach()
set_property(SOURCE ${_hot} APPEND PROPERTY COMPILE_OPTIONS -O2)
target_link_options(frank-kickstart PRIVATE -Wl,-Map=frank-kickstart.map -Wl,--no-enum-size-warning)

message(STATUS "frank-kickstart: ${FRANK_VERSION} for ${FRANK_BOARD}: console ${FRANK_CONSOLE}, USB host ${FRANK_USB_HOST}")
