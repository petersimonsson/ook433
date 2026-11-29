#!/usr/bin/env bash
# Downloads third-party reference material for `cargo test --test interop`
# into target/interop/. Nothing fetched here is committed to this repository:
# rtl_433_tests has no license and NewRemoteSwitch is GPL-3.0.
#
# Usage: scripts/fetch-interop.sh [DEST]   (default: target/interop)
set -euo pipefail

DEST=${1:-"$(dirname "$0")/../target/interop"}

# Pinned for reproducibility.
RTL433_TESTS_REV=38fe4dabbe6e7646941f0e0802bf886796e3fc74
NEWREMOTESWITCH_REV=c3ca4cb5f4171245306bd719d37c98381949e248

SAMPLES=(
  proove/01/gfile002 proove/01/gfile003 proove/01/gfile004
  proove/02/gfile002 proove/02/gfile004 proove/02/gfile005
  nexa_LMST-606/gfile001 nexa_LMST-606/gfile002
  newkaku/01/gfile001 newkaku/01/gfile002 newkaku/01/gfile003
  newkaku/01/gfile004 newkaku/01/gfile005 newkaku/01/gfile006
  newkaku/01/gfile007
)

fetch() { # url dest
  if [[ ! -s $2 ]]; then
    mkdir -p "$(dirname "$2")"
    curl -fsSL --retry 3 -o "$2.part" "$1"
    mv "$2.part" "$2"
  fi
}

base=https://raw.githubusercontent.com/merbanan/rtl_433_tests/$RTL433_TESTS_REV/tests
for s in "${SAMPLES[@]}"; do
  for ext in cu8 json; do
    fetch "$base/$s.$ext" "$DEST/rtl_433_tests/$s.$ext"
  done
done

base=https://raw.githubusercontent.com/1technophile/NewRemoteSwitch/$NEWREMOTESWITCH_REV
for f in NewRemoteTransmitter.cpp NewRemoteTransmitter.h license.txt; do
  fetch "$base/$f" "$DEST/NewRemoteSwitch/$f"
done

echo "reference material in $DEST"
