#!/bin/sh
# Builds target/obj/vi2c_irq_policy.o: one object with the vi2c_irq_* functions and nothing else, the file to
# link into the kext in place of VoodooI2CIrqPolicy.c.
#
#   ./build-object.sh                              # for the host
#   TARGET=x86_64-apple-darwin ./build-object.sh   # for the kext (needs: rustup target add x86_64-apple-darwin)
#
# It fails if the object has any undefined symbol: the policy needs nothing from the kernel, so one
# would mean a panic or formatting path was pulled in.
set -eu
cd "$(dirname "$0")"
mkdir -p target/obj
out=target/obj/vi2c_irq_policy.o
rm -f "$out"
# cargo does not run rustc again for an unchanged crate, and then no object is written
touch src/lib.rs
cargo rustc --release --lib --crate-type=staticlib ${TARGET:+--target "$TARGET"} -- \
    -C lto=fat -C embed-bitcode=yes --emit=obj="$out"
undefined=$(nm -u "$out" | awk '{print $NF}' | sort -u)
if [ -n "$undefined" ]; then
    echo "unexpected undefined symbols: $(echo $undefined | tr '\n' ' ')" >&2
    exit 1
fi
echo "exported symbols: $(nm -g --defined-only "$out" | awk '{print $NF}' | sort | tr '\n' ' ')"
