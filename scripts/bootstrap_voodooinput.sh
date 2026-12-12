#!/bin/bash
# Fetches and builds the VoodooInput that this branch needs into Dependencies/VoodooInput (Debug and Release).
#
# It is the amane1234 fork, not acidanthera's: the fork has the memory safety fixes and the C core that the
# multitouch path of this branch is tested against. Run it in the repository root, MacKernelSDK must exist there:
#   git clone --depth 1 https://github.com/acidanthera/MacKernelSDK.git
#   bash ./scripts/bootstrap_voodooinput.sh
# VOODOOINPUT_REF overrides the pinned commit.
set -euo pipefail

REPO="https://github.com/amane1234/VoodooInput.git"
REF="${VOODOOINPUT_REF:-52312f06ba3828a3188bce0322a35157010b70c1}"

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
