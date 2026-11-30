#pragma once
// Shared LSM6DS3 diagnostic helpers. Internal linkage for standalone test programs.
#include <cstdio>
#include <cmath>
#include <initializer_list>
#include "pico/stdlib.h"
#include "hardware/i2c.h"

namespace {
constexpr uint SDA = 12, SCL = 13;
constexpr uint32_t TIMEOUT_US = 5000;
uint8_t address = 0;

bool read_registers(uint8_t addr, uint8_t reg, uint8_t *data, size_t count) {
    return i2c_write_timeout_us(i2c0, addr, &reg, 1, true, TIMEOUT_US) == 1 &&
           i2c_read_timeout_us(i2c0, addr, data, count, false, TIMEOUT_US) == (int)count;
}

bool write_register(uint8_t reg, uint8_t value) {
    uint8_t data[] = {reg, value};
    return i2c_write_timeout_us(i2c0, address, data, 2, false, TIMEOUT_US) == 2;
}

bool initialize() {
    address = 0;
    for (uint8_t candidate : {0x6A, 0x6B}) {
        uint8_t id = 0;
        if (!read_registers(candidate, 0x0F, &id, 1)) {
            printf("0x%02X: no response\n", candidate);
            continue;
        }
        printf("0x%02X: WHO_AM_I=0x%02X (LSM6DS3 expects 0x69)\n", candidate, id);
        if (id == 0x69 && !address) address = candidate;
    }
    if (!address) {
        printf("No supported IMU found. Check 3V3, GND, SDA=GP12, SCL=GP13, and sensor model.\n");
        return false;
    }
    if (!write_register(0x12, 0x01)) return false; // Software reset.
    bool reset_done = false;
    for (int attempt = 0; attempt < 100; ++attempt) {
        sleep_ms(5);
        uint8_t control = 0;
        if (!read_registers(address, 0x12, &control, 1)) return false;
        if (!(control & 1)) { reset_done = true; break; }
    }
    if (!reset_done) { printf("IMU reset timed out\n"); return false; }
    // Block data update + register auto-increment; 104 Hz, +/-2 g and +/-245 dps.
    if (!write_register(0x12, 0x44) || !write_register(0x10, 0x40) ||
        !write_register(0x11, 0x40)) return false;
    uint8_t settings[3] = {};
    if (!read_registers(address, 0x10, settings, 3) || settings[0] != 0x40 ||
        settings[1] != 0x40 || settings[2] != 0x44) {
        printf("IMU configuration readback failed\n");
        return false;
    }
    printf("IMU OK at 0x%02X. Accel in g, gyro in deg/s; gyro is uncalibrated.\n", address);
    return true;
}

int16_t signed_word(const uint8_t *data) {
    return static_cast<int16_t>(static_cast<uint16_t>(data[0]) |
                                (static_cast<uint16_t>(data[1]) << 8));
}
}


