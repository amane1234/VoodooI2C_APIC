#!/bin/sh
# Builds target/obj/voodoo_i2c_core.o: one object with the vi2c_* and dwi2c_* functions of the
# crate and nothing else, the file to link into the kext.
#
#   ./build-object.sh                              # for the host
#   TARGET=x86_64-apple-darwin ./build-object.sh   # for the kext (needs: rustup target add x86_64-apple-darwin)
#
# It fails if the object needs a symbol other than the memory functions and strlen of libkern (LLVM turns the
# search for a NUL into a strlen call): a panic, unwinding,
# formatting or 128-bit division helper would mean a change pulled in the Rust runtime.
set -eu
cd "$(dirname "$0")"
mkdir -p target/obj
out=target/obj/voodoo_i2c_core.o
rm -f "$out"
# no-redzone: interrupts in the kernel run on the same stack and overwrite what is below rsp (clang -mkernel
# turns it off for the C++ side, the macOS Rust targets leave it on)
# cargo does not run rustc again for an unchanged crate, and then no object is written
touch src/lib.rs
cargo rustc --release --lib --crate-type=staticlib ${TARGET:+--target "$TARGET"} -- \
    -C lto=fat -C embed-bitcode=yes -C no-redzone=yes --emit=obj="$out"
undefined=$(nm -u "$out" | awk '{print $NF}' | sort -u)
echo "undefined symbols: $(echo $undefined | tr '\n' ' ')"
for symbol in $undefined; do
    case $symbol in
        memset|memcpy|memmove|memcmp|bcmp|___bzero|_memset|_memcpy|_memmove|_memcmp|_bcmp|strlen|_strlen) ;;
        *) echo "unexpected undefined symbol: $symbol" >&2; exit 1 ;;
    esac
done
echo "exported symbols: $(nm -g --defined-only "$out" | awk '{print $NF}' | sort | tr '\n' ' ')"
