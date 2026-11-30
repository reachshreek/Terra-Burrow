// Standalone IMU diagnostic; no servo outputs.
#include "imu_diagnostic.hpp"

int main() {
    stdio_init_all();
    i2c_init(i2c0, 100000);
    gpio_set_function(SDA, GPIO_FUNC_I2C);
    gpio_set_function(SCL, GPIO_FUNC_I2C);
    gpio_pull_up(SDA);
    gpio_pull_up(SCL);

    while (true) {
        while (!stdio_usb_connected()) sleep_ms(100);
        printf("\nIMU TEST: SDA=GP12, SCL=GP13, power=3.3V. Servo outputs disabled.\n");
        if (!initialize()) {
            printf("Initialization failed; retrying in 2 seconds.\n");
            sleep_ms(2000);
            continue;
        }
        absolute_time_t last_sample = get_absolute_time();
        while (stdio_usb_connected()) {
            uint8_t status = 0, bytes[12] = {};
            if (!read_registers(address, 0x1E, &status, 1)) {
                printf("I2C read failed; reconnecting.\n");
                break;
            }
            if ((status & 3) == 3) {
                if (!read_registers(address, 0x22, bytes, sizeof(bytes))) {
                    printf("Sample read failed; reconnecting.\n");
                    break;
                }
                float gyro[3], accel[3];
                for (int axis = 0; axis < 3; ++axis) {
                    gyro[axis] = signed_word(bytes + axis * 2) * 0.00875f;
                    accel[axis] = signed_word(bytes + 6 + axis * 2) * 0.000061f;
                }
                const float magnitude = sqrtf(accel[0]*accel[0] + accel[1]*accel[1] + accel[2]*accel[2]);
                printf("accel[g] X=%+.3f Y=%+.3f Z=%+.3f | total=%.3f g | gyro[deg/s] X=%+.2f Y=%+.2f Z=%+.2f\n",
                       accel[0], accel[1], accel[2], magnitude, gyro[0], gyro[1], gyro[2]);
                last_sample = get_absolute_time();
            } else if (absolute_time_diff_us(last_sample, get_absolute_time()) > 2000000) {
                printf("No fresh samples for 2 seconds; reconnecting.\n");
                break;
            }
            sleep_ms(200);
        }
        sleep_ms(500);
    }
}

