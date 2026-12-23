#!/bin/bash
#
# frank-kickstart — a UF2 firmware launcher for RP2350
#
# Copyright (c) 2026 Mikhail Matveev <xtreme@rh1.tech>
# https://github.com/rh1tech/frank-kickstart
#
# Licensed under the GNU General Public License v3.0 or later.
# See LICENSE for the full license text.
#
# The release images, one a board.
#
# Usage: ./release.sh [A.BB] [--publish] [--no-sync]   (asks when the version is not given)
# Output: release/<board>_frank-kickstart_A_BB.uf2 and release/frank-kickstart_sdcard_A_BB.zip
#
# The SD card's firmware list is brought up to date from the FRANK firmware hub
# first (tools/sync_catalog.py); --no-sync leaves it as it is.


set -e

SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
cd "$SCRIPT_DIR"

# Colors
RED='\033[0;31m'
GREEN='\033[0;32m'
YELLOW='\033[1;33m'
CYAN='\033[0;36m'
NC='\033[0m' # No Color

# --publish: also tag vVERSION, push the tag and make a GitHub release (gh)
PUBLISH=0
SYNC=1
ARGS=()
for a in "$@"; do
    case "$a" in
        --publish) PUBLISH=1 ;;
        --no-sync) SYNC=0 ;;
        *) ARGS+=("$a") ;;
    esac
done
set -- ${ARGS[@]+"${ARGS[@]}"}

# Version file
VERSION_FILE="version.txt"

# Read last version or initialize
if [[ -f "$VERSION_FILE" ]]; then
    read -r LAST_MAJOR LAST_MINOR < "$VERSION_FILE"
else
    LAST_MAJOR=1
    LAST_MINOR=0
fi

# Calculate next version (for default suggestion)
NEXT_MINOR=$((LAST_MINOR + 1))
NEXT_MAJOR=$LAST_MAJOR
if [[ $NEXT_MINOR -ge 100 ]]; then
    NEXT_MAJOR=$((NEXT_MAJOR + 1))
    NEXT_MINOR=0
fi

# Version input: from command line arg or interactive prompt
echo ""
echo -e "${CYAN}┌─────────────────────────────────────────────────────────────────┐${NC}"
echo -e "${CYAN}│                    frank-kickstart Release Builder              │${NC}"
echo -e "${CYAN}└─────────────────────────────────────────────────────────────────┘${NC}"
echo ""
echo -e "Last version: ${YELLOW}${LAST_MAJOR}.$(printf '%02d' $LAST_MINOR)${NC}"
echo ""

DEFAULT_VERSION="${NEXT_MAJOR}.$(printf '%02d' $NEXT_MINOR)"
if [[ -n "$1" ]]; then
    INPUT_VERSION="$1"
    echo -e "Version from command line: ${GREEN}${INPUT_VERSION}${NC}"
else
    read -p "Enter version [default: $DEFAULT_VERSION]: " INPUT_VERSION
    INPUT_VERSION=${INPUT_VERSION:-$DEFAULT_VERSION}
fi

# Parse version (handle both "1.00" and "1 00" formats)
if [[ "$INPUT_VERSION" == *"."* ]]; then
    MAJOR="${INPUT_VERSION%%.*}"
    MINOR="${INPUT_VERSION##*.}"
else
    read -r MAJOR MINOR <<< "$INPUT_VERSION"
fi

# Remove leading zeros for arithmetic, then re-pad
MINOR=$((10#$MINOR))
MAJOR=$((10#$MAJOR))

# Validate
if [[ $MAJOR -lt 1 ]]; then
    echo -e "${RED}Error: Major version must be >= 1${NC}"
    exit 1
fi
if [[ $MINOR -lt 0 || $MINOR -ge 100 ]]; then
    echo -e "${RED}Error: Minor version must be 0-99${NC}"
    exit 1
fi

# Format version string
VERSION="${MAJOR}_$(printf '%02d' $MINOR)"
echo ""
echo -e "${GREEN}Building release version: ${MAJOR}.$(printf '%02d' $MINOR)${NC}"

if [[ $SYNC -eq 1 ]]; then
    echo ""
    echo -e "${CYAN}Firmware list from the hub${NC}"
    python3 tools/sync_catalog.py || { echo -e "${RED}The hub could not be read (--no-sync: release without it)${NC}"; exit 1; }
fi

# Save new version
echo "$MAJOR $MINOR" > "$VERSION_FILE"

# Create release directory
RELEASE_DIR="$SCRIPT_DIR/release"
mkdir -p "$RELEASE_DIR"

# One image a board. The UKTailwind (TW) is left out: frank-sdk marks it unstable.
CONFIGS=()
for b in ${BOARDS:-M1 M2 NA NB FZ FN Z0 OP AF OL PB}; do CONFIGS+=("$b hdmi"); done

BUILD=build/release
BUILD_COUNT=0
SUCCEEDED=()
FAILED=0
TOTAL_BUILDS=${#CONFIGS[@]}

echo ""
echo -e "${YELLOW}Building $TOTAL_BUILDS firmware variants...${NC}"
echo "━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━"

for config in "${CONFIGS[@]}"; do
    read -r BOARD OUT BACKEND <<< "$config"
    BUILD_COUNT=$((BUILD_COUNT + 1))
    EXTRA=()
    [[ -n "$BACKEND" ]] && EXTRA=(-DFRANK_VGA_BACKEND="$BACKEND")

    echo ""
    echo -e "${CYAN}[$BUILD_COUNT/$TOTAL_BUILDS] $BOARD $OUT $BACKEND${NC}"

    rm -rf "$BUILD"
    if cmake -S . -B "$BUILD" -G Ninja -DFRANK_BOARD="$BOARD" -DFRANK_VIDEO_OUT="$OUT" \
            "${EXTRA[@]}" > /dev/null 2>&1 && cmake --build "$BUILD" -j8 > /dev/null 2>&1 &&
            python3 tools/check_ram.py "$BUILD"/*_frank-kickstart.elf; then
        UF2=$(ls "$BUILD"/*_frank-kickstart.uf2 | head -1)
        NAME=$(basename "$UF2" .uf2)
        OUTPUT_NAME="${NAME}_${VERSION}.uf2"
        cp "$UF2" "$RELEASE_DIR/$OUTPUT_NAME"
        SUCCEEDED+=("$OUTPUT_NAME")
        echo -e "  ${GREEN}✓ Success${NC} → release/$OUTPUT_NAME"
    else
        echo -e "  ${RED}✗ Build failed${NC}"
        FAILED=$((FAILED + 1))
    fi
done

# Clean up
rm -rf "$BUILD"

echo ""
echo "━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━"
if [[ $FAILED -gt 0 ]]; then echo -e "${RED}$FAILED variant(s) failed${NC}"; exit 1; fi
# The kickstart folder for the SD card: texts, covers, music; no UF2s
SDZIP="frank-kickstart_sdcard_${VERSION}.zip"
rm -f "$RELEASE_DIR/$SDZIP"
(cd sdcard && zip -rq "$RELEASE_DIR/$SDZIP" kickstart -x '*/.*' '*.uf2')
SUCCEEDED+=("$SDZIP")
echo -e "${GREEN}Release build complete!${NC}"
echo ""
echo "Release files in: $RELEASE_DIR/"
echo ""
ls -la "$RELEASE_DIR"/*frank-kickstart*_${VERSION}.{uf2,zip} 2>/dev/null | awk '{print "  " $9 " (" $5 " bytes)"}'
echo ""
echo -e "Version: ${CYAN}${MAJOR}.$(printf '%02d' $MINOR)${NC}"

if [[ $PUBLISH -eq 1 ]]; then
    VDOT="${MAJOR}.$(printf '%02d' $MINOR)"
    TAG="v${VDOT}"
    NOTES="$RELEASE_DIR/notes_${VERSION}.md"
    cat > "$NOTES" <<NOTES_EOF
A UF2 firmware launcher for the FRANK boards and their relatives (RP2350, 16 MB flash, 8 MB PSRAM, HDMI).

**Install**

1. Pick the image of your board (the first letters of its name; the README lists them).
   Hold BOOTSEL, plug the board in, and copy it to the RP2350 drive (or
   \`picotool load -f FILE.uf2\`).
2. Unpack \`${SDZIP}\` onto the SD card (FAT32 or exFAT), and put the
   firmware you want into its \`kickstart\` folder, or into \`/uf2/<board>\` (docs/FIRMWARE.md).
3. Start the board and choose.
NOTES_EOF
    git add "$VERSION_FILE" sdcard/kickstart docs/FIRMWARE.md docs/COVERS.md
    git commit -m "Release ${VDOT}" -- "$VERSION_FILE" sdcard/kickstart docs/FIRMWARE.md docs/COVERS.md || true
    git tag -a "$TAG" -m "frank-kickstart ${VDOT}"
    git push origin HEAD "$TAG"
    gh release create "$TAG" "${SUCCEEDED[@]/#/$RELEASE_DIR/}" --title "frank-kickstart ${VDOT}" --notes-file "$NOTES"
    echo -e "${GREEN}Published ${TAG}${NC}"
fi
