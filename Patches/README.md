# Patches

Patches for submodules that this fork does not have its own copy of. `scripts/apply_patches.sh` (called from both CI workflows) applies every `VoodooGPIO-*.patch` here to `Dependencies/VoodooGPIO` before building, in name order, and fails if one no longer applies. The numbers set that order: each patch applies on top of the ones before it.

## VoodooGPIO-1-wake-reprogram.patch

Re-programs GPIO interrupt pads after S3/S4 resume. Applies to the VoodooGPIO commit the submodule points to (currently `fa247b0`); `scripts/apply_patches.sh` and CI check this on every build.

On S3/S4 resume the BIOS runs before macOS and reprograms GPIO pads, often to its own defaults (for example ACPI ownership and APIC-routing polarity when the BIOS "Interrupt mode" setting is APIC). VoodooGPIO restored a snapshot taken at suspend, but:

- the GPIO controller and the I2C devices are in different branches of the power tree, so a client could re-enable its interrupt before VoodooGPIO resumed, and the snapshot (taken after the client had disabled it) then masked it again;
- `intel_gpio_irq_set_type()` never read the pad back, so a write ignored by a locked pad was reported as success;
- `enableInterrupt()` did not check the pad configuration.

The GPIO work loop serializes client operations, interrupt delivery and power transitions. Each pin keeps its requested enable state separately from its hardware state. The shared parent line is enabled for the first armed pin and explicitly disabled for the last. Normal re-enables reuse the verified configuration. Sleep invalidates verification.

On resume the driver restores the interrupt-enable snapshot only for unmanaged pins. A requested GPIO pin must pass PAD_OWN, HOSTSW_OWN and IRQ-type checks before it can be unmasked. A locked or unowned pin stays masked; other pins continue. An explicit enable can retry later. Look for `host ownership unavailable`, `IRQ type ... rejected` or `remains masked after wake` in the kernel log.

Hardware validation is pending.

## VoodooGPIO-2-pad-lock-query.patch

Adds a read-only query that tells whether a GPIO interrupt pad can be set up for an IRQ type. Clients call it through `callPlatformFunction("VoodooGPIOQueryPinIRQType", false, pin, irq_type, &state, nullptr)`, so they need no new symbols. The answer is one of:

- usable: the pad is already configured for the type, or `PADCFGLOCK` is clear;
- pad locked: `PADCFGLOCK` is set and `PADCFG0` (RXEVCFG, RXINV, PMODE) differs from what the type needs;
- not host owned: `PAD_OWN` gives the pad to another agent.

The query does not write any register. Only the Intel controller answers it; the AMD controller returns `kIOReturnUnsupported`.

VoodooI2C uses it when a device declares both an APIC pin above `0x2f` and a GPIO interrupt. It tries GPIO first. If the pad cannot be set up, for example the BIOS locked it for APIC routing with `RXINV = 0`, it switches to the APIC pin. Look for `cannot be set up for IRQ type` in the kernel log, and for the `GPIO Pad Unusable` property on the device nub.

## Local build with the patches

```bash
git clone --recursive -b main https://github.com/amane1234/VoodooI2C_APIC.git
```

```bash
cd VoodooI2C_APIC && for p in Patches/VoodooGPIO-*.patch; do git -C Dependencies/VoodooGPIO apply "../../$p"; done
```

Then follow the "Building" steps in the main README.
