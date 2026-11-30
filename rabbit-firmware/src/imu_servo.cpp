#include "imu_diagnostic.hpp"
#include "drivers/servo.hpp"
#include "tilt_control.hpp"

namespace {
constexpr uint SERVO_PIN = 16;
constexpr uint16_t NEUTRAL_US = 1500; // Adjust if this individual servo creeps at neutral.
constexpr int64_t STALE_US = 200000;
constexpr float RAD_TO_DEG = 57.2957795f;
}

int main() {
    stdio_init_all();
    Servo servo(SERVO_PIN, 500, 2500, NEUTRAL_US);
    servo.init();
    servo.stop();
    i2c_init(i2c0, 100000);
    gpio_set_function(SDA, GPIO_FUNC_I2C);
    gpio_set_function(SCL, GPIO_FUNC_I2C);
    gpio_pull_up(SDA);
    gpio_pull_up(SCL);

    while (true) {
        servo.stop();
        while (!stdio_usb_connected()) sleep_ms(10);
        printf("\nIMU SERVO: signal GP16, SDA GP12, SCL GP13. Starts DISARMED.\n");
        printf("Hold IMU flat and still, then a = arm/set center; x = stop; r = reverse while disarmed.\n");
        printf("Roll about sensor X axis controls speed: +/-8 deg dead zone, 20%% demand at 35 deg.\n");
        if (!initialize()) { sleep_ms(2000); continue; }

        bool armed = false, valid = false;
        float filtered_y = 0, filtered_z = 1, roll = 0, center = 0, speed = 0;
        int direction = 1;
        absolute_time_t last_sample = get_absolute_time(), last_print = get_absolute_time();
        while (stdio_usb_connected()) {
            uint8_t status = 0, bytes[12] = {};
            if (!read_registers(address, 0x1E, &status, 1)) {
                servo.stop();
                printf("STOP: IMU communication failed. Reinitializing; re-arm required.\n");
                break;
            }
            if ((status & 3) == 3) {
                if (!read_registers(address, 0x22, bytes, sizeof(bytes))) {
                    servo.stop();
                    printf("STOP: sample read failed. Reinitializing; re-arm required.\n");
                    break;
                }
                float accel[3];
                for (int axis = 0; axis < 3; ++axis)
                    accel[axis] = signed_word(bytes + 6 + 2*axis) * 0.000061f;
                const float magnitude = sqrtf(accel[0]*accel[0] + accel[1]*accel[1] + accel[2]*accel[2]);
                const float yz = sqrtf(accel[1]*accel[1] + accel[2]*accel[2]);
                // Large acceleration or an almost vertical X axis makes gravity-based roll unreliable.
                const bool reliable = magnitude >= 0.75f && magnitude <= 1.25f && yz >= 0.4f;
                if (!reliable) {
                    servo.stop();
                    if (armed) printf("STOP: unstable acceleration/orientation. Hold still and re-arm.\n");
                    armed = false;
                    valid = false;
                    speed = 0;
                } else {
                    if (!valid) { filtered_y = accel[1]; filtered_z = accel[2]; }
                    else {
                        filtered_y += 0.15f * (accel[1] - filtered_y);
                        filtered_z += 0.15f * (accel[2] - filtered_z);
                    }
                    roll = atan2f(filtered_y, filtered_z) * RAD_TO_DEG;
                    valid = true;
                }
                last_sample = get_absolute_time();
            }
            if (absolute_time_diff_us(last_sample, get_absolute_time()) > STALE_US) {
                servo.stop();
                printf("STOP: IMU data stale for 200 ms. Reinitializing; re-arm required.\n");
                break;
            }

            // Drain the input queue so an already-queued stop takes effect before updating PWM.
            int key;
            while ((key = getchar_timeout_us(0)) != PICO_ERROR_TIMEOUT) {
                if (key == 'x' || key == 27) {
                    armed = false;
                    servo.stop();
                    printf("DISARMED\n");
                } else if (key == 'a' && !armed) {
                    if (valid) { center = roll; armed = true; printf("ARMED: center %.1f deg\n", center); }
                    else printf("Cannot arm: wait for stable IMU readings.\n");
                } else if (key == 'r' && !armed) {
                    direction = -direction;
                    printf("Direction: %+d\n", direction);
                }
            }
            if (!stdio_usb_connected()) { servo.stop(); break; }
            const float tilt = remainderf(roll - center, 360.0f);
            speed = armed && valid ? direction * tilt_speed(tilt) : 0;
            servo.setSpeed(speed);
            if (absolute_time_diff_us(last_print, get_absolute_time()) >= 200000) {
                printf("%s | IMU %s | roll=%+.1f deg | tilt=%+.1f deg | demand=%+.0f%% | pulse=%u us\n",
                    armed ? "ARMED" : "disarmed", valid ? "OK" : "unstable", roll, tilt, speed*100, servo.pulse());
                last_print = get_absolute_time();
            }
            sleep_ms(5);
        }
        servo.stop();
    }
}
