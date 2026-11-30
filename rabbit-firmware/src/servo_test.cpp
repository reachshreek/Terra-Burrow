#include <cstdio>
#include "pico/stdlib.h"
#include "drivers/servo.hpp"
#include "hardware/pwm.h"
#include "hardware/clocks.h"

static void report_pwm() {
    const uint pin = 16;
    const uint slice = pwm_gpio_to_slice_num(pin);
    const uint channel = pwm_gpio_to_channel(pin);
    const uint level = (pwm_hw->slice[slice].cc >> (channel * 16)) & 0xffff;
    const float divider = pwm_hw->slice[slice].div / 16.0f;
    const float tick_us = divider * 1000000.0f / clock_get_hz(clk_sys);
    printf("PWM CHECK: GP16 mux=%u (PWM=%u), enabled=%u, compare=%u, configured pulse=%.1f us, period=%.1f us\n",
        (unsigned)gpio_get_function(pin), (unsigned)GPIO_FUNC_PWM,
        (unsigned)((pwm_hw->slice[slice].csr & PWM_CH0_CSR_EN_BITS) != 0),
        level, level * tick_us, (pwm_hw->slice[slice].top + 1) * tick_us);
}

int main() {
    stdio_init_all();
    Servo servo(16);
    servo.init();
    while (true) {
        servo.stop();
        while (!stdio_usb_connected()) sleep_ms(10);
        printf("\nSERVO TEST on GP16. w = run for 2 seconds; x = stop; r = reverse.\n");
        printf("1-9 = speed demand 0.1-0.9 while stopped. Starts at 0.1.\n");
        printf("PWM diagnostic v2: reports hardware settings, not a measurement of the wire.\n");
        report_pwm();
        float speed = 0.1f;
        int direction = 1;
        bool moving = false;
        absolute_time_t deadline = get_absolute_time();
        while (stdio_usb_connected()) {
            if (moving && time_reached(deadline)) {
                servo.stop();
                moving = false;
                printf("Stopped after 2 seconds.\n");
                report_pwm();
            }
            int key = getchar_timeout_us(0);
            if (key != PICO_ERROR_TIMEOUT) {
                if (moving || key == 'x') {
                    servo.stop();
                    moving = false;
                    printf("Stopped.\n");
                    report_pwm();
                } else if (key == 'w') {
                    servo.setSpeed(direction * speed);
                    moving = true;
                    deadline = make_timeout_time_ms(2000);
                    printf("Running: direction %+d, demand %.1f\n", direction, speed);
                    report_pwm();
                } else if (key == 'r') {
                    direction = -direction;
                    printf("Direction %+d\n", direction);
                } else if (key >= '1' && key <= '9') {
                    speed = (key - '0') / 10.0f;
                    printf("Speed demand %.1f\n", speed);
                }
            }
            sleep_ms(5);
        }
        servo.stop();
    }
}
