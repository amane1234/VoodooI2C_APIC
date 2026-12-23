/* The original bus speed decision, now in VoodooI2CCoreRust/src/speed.rs; PinSpeedDiff.cpp compares the two.
 * Include VoodooI2CBusSpeed.h first for the constants and the struct. */
/* Rounds a speed from the firmware down to a standard one; 0 if it is below 100 kHz (Linux: ignored) */
static inline uint32_t vi2c_round_bus_speed(uint32_t hz) {
    static const uint32_t speeds[] = {VI2C_SPEED_HIGH, VI2C_SPEED_FAST_PLUS, VI2C_SPEED_FAST, VI2C_SPEED_STANDARD};
    for (unsigned i = 0; i < sizeof(speeds) / sizeof(speeds[0]); i++) {
        if (hz >= speeds[i])
            return speeds[i];
    }
    return 0;
}

/* Linux i2c_acpi_force_400khz_device_ids: these only work at 400 kHz, and the other devices on their bus
 * that claim 100 kHz work fine at 400 kHz */
static inline bool vi2c_device_needs_400khz(const char* hid) {
    return hid && !strcmp(hid, "MSSL1680");
}

/* Linux i2c_acpi_force_100khz_device_ids: ELAN touchpads that smooth excessively at 400 kHz */
static inline bool vi2c_device_needs_100khz(const char* hid) {
    static const char* const ids[] = {"ASUE140D", "DELL0A86", "DLL0945", "ELAN0678", "ELAN06FA", "ELAN1300"};
    if (!hid)
        return false;
    for (unsigned i = 0; i < sizeof(ids) / sizeof(ids[0]); i++) {
        if (!strcmp(hid, ids[i]))
            return true;
    }
    return false;
}

static inline void vi2c_bus_speed_init(vi2c_bus_speed_lookup* l) {
    l->min_speed = UINT32_MAX;
    l->force_speed = 0;
}

/* speed_hz: the ConnectionSpeed of the device's I2cSerialBus; hid: its hardware ID or NULL */
static inline void vi2c_bus_speed_add(vi2c_bus_speed_lookup* l, uint32_t speed_hz, const char* hid) {
    if (speed_hz <= l->min_speed)
        l->min_speed = speed_hz;
    if (vi2c_device_needs_400khz(hid))
        l->force_speed = VI2C_SPEED_FAST;
    if (vi2c_device_needs_100khz(hid))
        l->force_speed = VI2C_SPEED_STANDARD;
}

/* The bus speed in Hz that the devices ask for, rounded; 0 if no device said anything usable. The caller
 * runs a bus in fast mode when this is 0. */
static inline uint32_t vi2c_bus_speed_result(const vi2c_bus_speed_lookup* l) {
    if (l->force_speed)
        return l->force_speed;
    if (l->min_speed != UINT32_MAX)
        return vi2c_round_bus_speed(l->min_speed);
    return 0;
}
