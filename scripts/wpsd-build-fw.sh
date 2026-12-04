#!/bin/bash
#
# wpsd-build-fw.sh - build every WPSD MMDVM_HS firmware image
#
# Usage: scripts/wpsd-build-fw.sh [--install <WPSD-Binaries>/firmware]
#
# Builds from this checkout (no fixed paths) into out/, then writes
# out/MD5SUMS.txt. With --install, copies the images into the given
# firmware directory and sets mmdvm_hs= in its versions.txt. Nothing is
# committed; review and commit the binaries yourself.
#
# Needs: gcc-arm-none-eabi libnewlib-arm-none-eabi libstdc++-arm-none-eabi-newlib
# and the STM32F10X_Lib submodule (git submodule update --init).

set -euo pipefail

cd "$(dirname "$0")/.."
REPO=$(pwd)
OUT=$REPO/out
INSTALL_DIR=""
if [ "${1:-}" = "--install" ]; then
    INSTALL_DIR=$(cd "${2:?usage: $0 [--install <firmware dir>]}" && pwd)
fi

[ -d STM32F10X_Lib/CMSIS ] || git submodule update --init STM32F10X_Lib
command -v arm-none-eabi-gcc >/dev/null || { echo "arm-none-eabi-gcc not installed" >&2; exit 1; }
[ -n "${ALLOW_DIRTY:-}" ] || [ -z "$(git status --porcelain --untracked-files=no -- . ':!Config.h')" ] \
    || { echo "uncommitted changes: the GitID in the firmware would not match a commit" >&2
         echo "(ALLOW_DIRTY=1 builds anyway, for testing only)" >&2; exit 1; }

# config file             make target  output file
BOARDS="
ZUMspot_Libre.h            bl   zumspot_libre_fw.bin
ZUMspot_RPi.h              -    zumspot_rpi_fw.bin
ZUMspot_USB.h              bl   zumspot_usb_fw.hex
ZUMspot_duplex.h           -    zumspot_duplex_fw.bin
ZUMspot_dualband.h         -    zumspot_dualband_fw.bin
MMDVM_HS_Hat.h             -    mmdvm_hs_hat_fw.bin
MMDVM_HS_Hat-12mhz.h       -    mmdvm_hs_hat_fw-12mhz.bin
MMDVM_HS_Dual_Hat.h        -    mmdvm_hs_dual_hat_fw.bin
MMDVM_HS_Dual_Hat-12mhz.h  -    mmdvm_hs_dual_hat_fw-12mhz.bin
Nano_hotSPOT.h             -    nano_hotspot_fw.bin
NanoDV_NPI.h               -    nanodv_npi_fw.bin
NanoDV_USB.h               bl   nanodv_usb_fw.bin
D2RG_MMDVM_HS.h            -    d2rg_mmdvm_hs.bin
generic_gpio.h             -    generic_gpio_fw.bin
generic_duplex_gpio.h      -    generic_duplex_gpio_fw.bin
generic_duplex_usb.h       bl   generic_duplex_usb_fw.bin
SkyBridge_RPi.h            -    skybridge_rpi_fw.bin
LoneStar_USB.h             bl   lonestar_usb_fw.bin
DVMega_Euronode.h          -    euronode_pi_fw.bin
"

cp Config.h "$OUT.Config.h.saved" 2>/dev/null || true
trap 'cp "$OUT.Config.h.saved" Config.h 2>/dev/null; rm -f "$OUT.Config.h.saved"' EXIT
rm -rf "$OUT"; mkdir -p "$OUT"

while read -r cfg target file; do
    [ -n "$cfg" ] || continue
    echo "=== $file ($cfg)"
    cp "configs/$cfg" Config.h
    make clean >/dev/null
    if [ "$target" = bl ]; then make -j"$(nproc)" bl >/dev/null; base=bin/mmdvm_f1bl
    else make -j"$(nproc)" >/dev/null; base=bin/mmdvm_f1; fi
    cp "$base.${file##*.}" "$OUT/$file"
done <<< "$BOARDS"
make clean >/dev/null

version=$(sed -n 's/^#define VER_MAJOR *"\(.*\)"/\1/p' version.h).$(sed -n 's/^#define VER_MINOR *"\(.*\)"/\1/p' version.h).$(sed -n 's/^#define VER_REV *"\(.*\)"/\1/p' version.h)
(cd "$OUT" && md5sum * > MD5SUMS.txt)
echo "built $(($(wc -l < "$OUT/MD5SUMS.txt"))) images, version $version, GitID $(git rev-parse --short HEAD | cut -c1-10)"
strings "$OUT/mmdvm_hs_hat_fw.bin" | grep -m1 "FW by" || true

if [ -n "$INSTALL_DIR" ]; then
    cp "$OUT"/*.bin "$OUT"/*.hex "$INSTALL_DIR/"
    sed -i "s/^mmdvm_hs=.*/mmdvm_hs=$version/" "$INSTALL_DIR/versions.txt"
    echo "installed into $INSTALL_DIR (mmdvm_hs=$version)"
fi
