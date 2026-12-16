// The precompiled Rust core library names the unwinder's personality routine. The crate is built with
// panic=abort, so it is never called; this definition only satisfies the linker of the libFuzzer targets.
void rust_eh_personality(void);
void rust_eh_personality(void) {}
