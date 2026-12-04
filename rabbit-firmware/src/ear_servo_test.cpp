#include <cstdio>
#include "hardware/clocks.h"
#include "hardware/pwm.h"
#include "pico/stdlib.h"
#include "drivers/servo.hpp"

static constexpr uint LEFT_PIN = 8;
static constexpr uint RIGHT_PIN = 9;

static void report_pwm() {
    if (!stdio_usb_connected()) return;

    const auto& timer = pwm_hw->slice[pwm_gpio_to_slice_num(LEFT_PIN)];
    const uint compare = timer.cc;
    const uint left_ticks = compare & 0xffff;
    const uint right_ticks = compare >> 16;
    const uint divider = timer.div;
    const uint system_hz = clock_get_hz(clk_sys);
    const bool enabled = (timer.csr & PWM_CH0_CSR_EN_BITS) != 0;
    // RP2040 stores the divider in sixteenths. Convert timer counts to us.
    const auto to_us = [divider, system_hz](uint ticks) {
        return static_cast<unsigned>(
            (uint64_t{ticks} * divider * 1'000'000 + uint64_t{system_hz} * 8)
            / (uint64_t{system_hz} * 16));
    };
    printf("EAR TEST | GP8 (pin 11): %u us [%s] | GP9 (pin 12): %u us [%s] | frame: %u us\n",
           to_us(left_ticks), enabled && gpio_get_function(LEFT_PIN) == GPIO_FUNC_PWM ? "PWM on" : "PWM off",
           to_us(right_ticks), enabled && gpio_get_function(RIGHT_PIN) == GPIO_FUNC_PWM ? "PWM on" : "PWM off",
           to_us(timer.top + 1));
}

// MG90S positional servos: signals GP8/GP9, external 5 V, common ground.
// Starts automatically. Disconnect ear linkages for the initial test.
int main() {
    stdio_init_all();
    Servo left(LEFT_PIN, 1250, 1750), right(RIGHT_PIN, 1250, 1750);
    left.init();
    right.init();
    sleep_ms(2000);

    const uint16_t positions[] = {1250, 1500, 1750, 1500};
    while (true) {
        for (auto pulse : positions) {
            left.setPulse(pulse);
            report_pwm();
            sleep_ms(1000);
        }
        for (auto pulse : positions) {
            right.setPulse(pulse);
            report_pwm();
            sleep_ms(1000);
        }
        left.setPulse(1250);
        right.setPulse(1750);
        report_pwm();
        sleep_ms(1000);
        left.setPulse(1750);
        right.setPulse(1250);
        report_pwm();
        sleep_ms(1000);
        left.setPulse(1500);
        right.setPulse(1500);
        report_pwm();
        sleep_ms(1000);
    }
}
