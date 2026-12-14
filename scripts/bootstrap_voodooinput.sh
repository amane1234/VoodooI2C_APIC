#!/bin/bash
# Fetches and builds the VoodooInput that this branch needs into Dependencies/VoodooInput (Debug and Release).
#
# It is the amane1234 fork, not acidanthera's: the fork has the memory safety fixes and the core that the
# multitouch path of this branch is tested against. The pinned commit is on the fork's rust-core branch: its core
# is the Rust crate VoodooInputCoreRust, so building needs a Rust toolchain with the x86_64-apple-darwin target
# (rustup target add x86_64-apple-darwin). Run it in the repository root, MacKernelSDK must exist there:
#   git clone --depth 1 https://github.com/acidanthera/MacKernelSDK.git
#   bash ./scripts/bootstrap_voodooinput.sh
# VOODOOINPUT_REF overrides the pinned commit.
set -euo pipefail

REPO="https://github.com/amane1234/VoodooInput.git"
REF="${VOODOOINPUT_REF:-b6ab2d53746d659eb3ba08c1cea0ac7c18d3daaf}"

cd "$(dirname "$0")/.."
root="$PWD"
target="$root/Dependencies/VoodooInput"

if [ ! -d "$root/MacKernelSDK" ]; then
  echo "ERROR: MacKernelSDK is missing in $root (git clone --depth 1 https://github.com/acidanthera/MacKernelSDK.git)" >&2
  exit 1
fi
if [ -e "$target" ]; then
  echo "ERROR: $target exists already, remove it first" >&2
  exit 1
fi

git clone --quiet "$REPO" "$target"
git -C "$target" checkout --quiet "$REF"
ln -sfn ../../MacKernelSDK "$target/MacKernelSDK"

for configuration in Debug Release; do
  echo "-> Building VoodooInput $configuration"
  (cd "$target" && xcodebuild -project VoodooInput.xcodeproj -configuration "$configuration" -sdk macosx \
    ARCHS=x86_64 ONLY_ACTIVE_ARCH=NO CODE_SIGNING_ALLOWED=NO \
    CONFIGURATION_BUILD_DIR="$target/$configuration" build >"$target/build-$configuration.log" 2>&1) || {
    echo "ERROR: building VoodooInput $configuration failed, see $target/build-$configuration.log" >&2
    exit 1
  }
  test -d "$target/$configuration/VoodooInput.kext"
done
echo "VoodooInput $REF is in Dependencies/VoodooInput"
