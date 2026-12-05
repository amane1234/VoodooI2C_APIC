#!/bin/bash
# Applies Patches/VoodooGPIO-*.patch to Dependencies/VoodooGPIO in name order.
# Fails loudly if a patch no longer applies, e.g. after a submodule bump.
set -euo pipefail
cd "$(dirname "$0")/.."

shopt -s nullglob
for p in Patches/VoodooGPIO-*.patch; do
  echo "Applying $p"
  if ! git -C Dependencies/VoodooGPIO apply --check "$PWD/$p"; then
    echo "::error file=$p::Patch does not apply to the current VoodooGPIO submodule commit"
    exit 1
  fi
  git -C Dependencies/VoodooGPIO apply "$PWD/$p"
done
