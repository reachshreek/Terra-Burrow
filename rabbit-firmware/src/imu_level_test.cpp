#include "drivers/servo.hpp"
#include "imu_diagnostic.hpp"

namespace {
constexpr uint SERVO_PIN = 16;
constexpr uint16_t NEUTRAL_US = 1500; // Tune if this servo creeps at neutral.
constexpr uint16_t RUN_US = 1650;
constexpr uint64_t LEVEL_DWELL_US = 200'000;
constexpr uint64_t STALE_US = 60'000;
constexpr float RESUME_DEG = 7.0f;
constexpr float PAUSE_DEG = 10.0f;
constexpr float DEG_TO_RAD = 0.0174532925f;

// Ears: continuous servos on GP8 (left) / GP9 (right), same wiggle as the main firmware's ear test.
constexpr uint EAR_PIN[2] = {8, 9};
constexpr int EAR_STRENGTH_US = 60;  // speed: distance from 1500 us (stop)
constexpr uint64_t EAR_PUSH_MS = 100, EAR_REST_MS = 300;

struct Gravity {
    float x = 0, y = 0, z = 0;

    float dot(const Gravity& other) const {
        return x * other.x + y * other.y + z * other.z;
    }

    void normalize(float length) {
        x /= length;
        y /= length;
        z /= length;
    }
};

enum class Sample { waiting, invalid, ready };

Sample read_gravity(Gravity& gravity, bool& still) {
    uint8_t status;
    if (!read_registers(address, 0x1E, &status, 1)) return Sample::invalid;
    if ((status & 3) != 3) return Sample::waiting;

    uint8_t bytes[12]; // LSM6DS3 gyroscope XYZ followed by accelerometer XYZ.
    if (!read_registers(address, 0x22, bytes, sizeof(bytes))) return Sample::invalid;

    gravity = {signed_word(bytes + 6) * 0.000061f,
               signed_word(bytes + 8) * 0.000061f,
               signed_word(bytes + 10) * 0.000061f};
    const float length = sqrtf(gravity.dot(gravity));
    if (length < 0.85f || length > 1.15f) return Sample::invalid;
    gravity.normalize(length);

    const Gravity gyro = {signed_word(bytes) * 0.00875f,
                          signed_word(bytes + 2) * 0.00875f,
                          signed_word(bytes + 4) * 0.00875f};
    still = gyro.dot(gyro) < 8.0f * 8.0f;
    return Sample::ready;
}

bool zero_imu(Gravity& level) {
    const float stable_dot = cosf(3.0f * DEG_TO_RAD);
    const auto deadline = make_timeout_time_ms(4000);
    Gravity first, sum;
    int count = 0;
    while (!time_reached(deadline)) {
        sleep_ms(20);
        Gravity gravity;
        bool still;
        if (read_gravity(gravity, still) != Sample::ready || !still) {
            count = 0;
            continue;
        }
        if (count == 0 || first.dot(gravity) < stable_dot) {
            first = gravity;
            sum = {};
            count = 0;
        }
        sum.x += gravity.x;
        sum.y += gravity.y;
        sum.z += gravity.z;
        if (++count == 50) {
            sum.normalize(sqrtf(sum.dot(sum)));
            level = sum;
            return true;
        }
    }
    return false;
}
}

int main() {
    stdio_init_all();
    Servo servo(SERVO_PIN, 500, 2500, NEUTRAL_US);
    servo.init();
    Servo ears[2] = {Servo(EAR_PIN[0]), Servo(EAR_PIN[1])};
    for (auto &e : ears) { e.init(); e.off(); }  // limp until the loop starts wiggling

    i2c_init(i2c0, 100'000);
    gpio_set_function(SDA, GPIO_FUNC_I2C);
    gpio_set_function(SCL, GPIO_FUNC_I2C);
    gpio_pull_up(SDA);
    gpio_pull_up(SCL);

    Gravity level;
    while (true) {
        if (initialize()) {
            printf("Zeroing IMU: keep it flat and still.\n");
            if (zero_imu(level)) break;
            printf("IMU did not stay still. Retrying zero.\n");
        }
        sleep_ms(1000);
    }

    const float resume_dot = cosf(RESUME_DEG * DEG_TO_RAD);
    const float pause_dot = cosf(PAUSE_DEG * DEG_TO_RAD);
    bool running = false;
    uint64_t level_since = 0;
    uint64_t last_sample = time_us_64();
    printf("IMU zeroed. GP16 runs only while near level.\n");

    while (true) {
        Gravity gravity;
        bool still;
        const Sample sample = read_gravity(gravity, still);
        const uint64_t now = time_us_64();
        // Check the previous sample's age before accepting any new data.
        if (sample == Sample::invalid || now - last_sample >= STALE_US) {
            if (running) {
                servo.stop();
                running = false;
                printf("GP16 stopped: unreliable IMU data.\n");
            }
            level_since = 0;
        }
        if (sample == Sample::ready) {
            last_sample = now;
            const float alignment = level.dot(gravity);
            if (running && alignment < pause_dot) {
                servo.stop();
                running = false;
                level_since = 0;
                printf("GP16 stopped: IMU tilted.\n");
            } else if (!running) {
                if (alignment < resume_dot) {
                    level_since = 0;
                } else if (level_since == 0) {
                    level_since = now;
                } else if (now - level_since >= LEVEL_DWELL_US) {
                    servo.setPulse(RUN_US);
                    running = true;
                    printf("GP16 running: IMU level.\n");
                }
            }
        }

        // Ear wiggle, from the clock so it doesn't block the IMU: push one way, rest, push back, rest.
        const uint64_t step_ms = EAR_PUSH_MS + EAR_REST_MS, t = now / 1000 % (2 * step_ms);
        const int dir = t < step_ms ? 1 : -1;
        if (t % step_ms < EAR_PUSH_MS) {
            ears[0].setPulse(1500 + dir * EAR_STRENGTH_US);
            ears[1].setPulse(1500 - dir * EAR_STRENGTH_US);  // right: opposite way
        } else {
            for (auto &e : ears) e.off();
        }
        sleep_ms(5);
    }
}
