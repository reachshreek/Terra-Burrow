#include "rabbit-firmware.hpp"
#include "drivers/imu.hpp"
#include "drivers/servo.hpp"
#include "drivers/winder.hpp"
#include <cmath>

// Hop in place forever, sequenced by the IMU like physics-sim/sim/piston_hop.py:
//
//   Wait (still + upright START_DELAY_MS) -> Winding --free fall--> Air --steady 1 g SETTLE_MS--> Winding ...
//   Winding too long -> Fault (jammed/stalled).  Steady but tilted -> Fallen.  IMU stops answering -> Fault.
//   Fault / Fallen stop the legs for good: power-cycle to retry.
//
// Legs: the 4 winder servos all on GP16, spun at LEG_SPEED only while Winding; the slip gears release them.
// Ears: continuous servos on GP8 (left) / GP9 (right), wiggling in opposite directions the whole time.
// IMU: LSM6DS3 at 0x6B on I2C0 GP12/13. USB optional: any key pauses/resumes, + / - change ear speed.
// The old test blocks (winder test, IMU tilt servo, battery) are in git history (commit 9a55953).

// true = flash runs the interactive winder test below instead of hopping
const bool RUN_WINDER_TEST = true;

// --- legs (tune on the bench) ---
const uint PIN_LEGS = 16;
const float LEG_SPEED = -0.5f;         // -1..1; sign = direction (-1 was winding in the bench test), flip if wrong
const uint32_t WIND_TIMEOUT_MS = 5000; // longest a full wind + release may take; time a real one and set ~1.5x
const uint32_t START_DELAY_MS = 3000;  // after power-up / unpause: hands off before the first wind
const uint32_t SETTLE_MS = 250;        // steady 1 g this long after landing before winding again (sim value)
const float FREEFALL_G = 0.3f;         // below this = in the air (sim value)
const int FREEFALL_SAMPLES = 3;        // 15 ms in a row, so one noisy sample doesn't count
const float STEADY_TOL_G = 0.2f;       // |a| within 1 g +- this = standing still
const float MAX_TILT_DEG = 30.0f;      // steady but tilted more than this = fell over

// --- ears ---
const uint EAR_PIN[2] = {8, 9};
const uint32_t EAR_PUSH_MS = 100, EAR_REST_MS = 300;  // turn one way this long, then rest before reversing

enum class St { Wait, Winding, Air, Paused, Fault, Fallen };
static const char *NAMES[] = {"wait", "WINDING", "air", "paused", "FAULT", "FALLEN"};

// ---- Winder + spring test (leg servos on GP16): nothing moves until you press "w"; any key while winding = limp ----
// Restored from commit 9a55953. Interactive: waits for USB. Never returns.
static void winder_test() {
    gpio_init(PICO_DEFAULT_LED_PIN);
    gpio_set_dir(PICO_DEFAULT_LED_PIN, GPIO_OUT);
    gpio_put(PICO_DEFAULT_LED_PIN, 1);

    const uint W_PIN = 16, SW_PIN = PIN_LATCH_SW[0];  // shortcut: winder signal on GP16 (rear-left foot switch pin), back to PIN_WINDER[0] (GP12) once the IMU moves off GP12/13
    const uint32_t TIMEOUT_MS = 3000;  // stall guard: gives up (limp) if the latch doesn't close in time
    int dir = -1;  // starts reversed; r flips it
    float speed = 0.4f;
    Winder w(W_PIN, SW_PIN, dir, speed, TIMEOUT_MS);
    w.init();  // limp

    while (!stdio_usb_connected()) sleep_ms(100);  // interactive: needs the USB log, does nothing on VSYS alone
    printf("\nwinder test: GP%d, latch switch GP%d\n", W_PIN, SW_PIN);
    printf("  w = wind   any key while winding = STOP (limp)\n");
    printf("  r = flip direction   1-9 = speed 0.1-0.9   (only while stopped)\n");

    const char *names[] = {"idle", "WINDING", "paying out", "LATCHED", "FAULT (timeout or latch let go)"};
    Winder::State last = w.state();
    bool last_sw = w.latchClosed();
    uint32_t t = 0;
    while (true) {
        w.update();
        int c = getchar_timeout_us(0);

        if (c != PICO_ERROR_TIMEOUT) {
            if (w.state() == Winder::State::Winding || w.state() == Winder::State::PayingOut) {
                w.release();
                printf("STOPPED by key\n");
            } else if (c == 'w') {
                if (w.latchClosed()) printf("latch switch already closed, not winding\n");
                else { printf("winding: dir %+d speed %.1f\n", dir, speed); w.wind(); }
            } else if (c == 'r' || (c >= '1' && c <= '9')) {
                if (c == 'r') dir = -dir; else speed = (c - '0') / 10.0f;
                w = Winder(W_PIN, SW_PIN, dir, speed, TIMEOUT_MS);
                w.init();
                printf("dir %+d speed %.1f\n", dir, speed);
            }
        }

        if (w.state() != last) { last = w.state(); printf("state: %s\n", names[(int)last]); }
        if (w.latchClosed() != last_sw) { last_sw = w.latchClosed(); printf("latch switch: %s\n", last_sw ? "CLOSED" : "open"); }
        if (w.state() == Winder::State::Winding && ++t % 50 == 0) printf("  winding...\n");
        sleep_ms(5);
    }
}

int main() {
    stdio_init_all();
    if (RUN_WINDER_TEST) winder_test();
    gpio_init(PICO_DEFAULT_LED_PIN);
    gpio_set_dir(PICO_DEFAULT_LED_PIN, GPIO_OUT);

    Servo legs(PIN_LEGS);
    legs.init();
    legs.off();  // limp until the IMU says go

    Servo ears[2] = {Servo(EAR_PIN[0]), Servo(EAR_PIN[1])};
    for (auto &e : ears) { e.init(); e.off(); }  // init() outputs 1500 (stop); off() = no pulses at all
    int ear_strength_us = 60;  // ear speed: distance from 1500 us (stop)

    i2c_init(I2C_PORT, 400 * 1000);
    gpio_set_function(I2C_SDA, GPIO_FUNC_I2C);
    gpio_set_function(I2C_SCL, GPIO_FUNC_I2C);
    gpio_pull_up(I2C_SDA);
    gpio_pull_up(I2C_SCL);
    sleep_ms(500);

    IMU imu;
    bool imu_ok = imu.init() && imu.calibrate();  // calibrate() wants the robot still for ~2 s
    printf("hop: IMU %s\n", imu_ok ? "ok" : "FAIL (legs stay off)");

    St st = imu_ok ? St::Wait : St::Fault, last = St::Paused;
    uint32_t tick = 0, last_good = 0, still_ms = 0, state_ms = 0, hops = 0;
    int freefall = 0;
    auto next = get_absolute_time();

    while (true) {
        // ---- IMU ----
        if (imu_ok && imu.dataReady() && imu.readRaw()) last_good = tick;
        float a[3];
        for (int i = 0; i < 3; i++) a[i] = imu.accel_raw[i] * 0.000488f;  // g, +-16 g range
        float g = sqrtf(a[0] * a[0] + a[1] * a[1] + a[2] * a[2]);
        float tilt = acosf(fminf(1.0f, fabsf(a[2]) / fmaxf(g, 1e-3f))) * 57.2958f;  // assumes IMU z is up

        bool steady = fabsf(g - 1.0f) < STEADY_TOL_G;
        bool upright = tilt < MAX_TILT_DEG;
        still_ms = steady ? still_ms + 5 : 0;
        freefall = g < FREEFALL_G ? freefall + 1 : 0;
        state_ms += 5;

        // ---- USB keys ----
        int c = getchar_timeout_us(0);
        if (c == '+' || c == '-') {
            if (c == '+' && ear_strength_us < 300) ear_strength_us += 5;
            if (c == '-' && ear_strength_us > 5) ear_strength_us -= 5;
            printf("ear strength %d us\n", ear_strength_us);
        } else if (c != PICO_ERROR_TIMEOUT && st != St::Fault && st != St::Fallen) {
            st = st == St::Paused ? St::Wait : St::Paused;
            still_ms = 0;
        }

        // ---- hop sequence ----
        if (imu_ok && tick - last_good > 20) st = St::Fault;  // no IMU data for 100 ms: blind, stop
        if (steady && !upright && (st == St::Winding || st == St::Air)) st = St::Fallen;

        switch (st) {
            case St::Wait:
                if (!upright) still_ms = 0;  // held tilted / on its side: don't start
                else if (still_ms >= START_DELAY_MS) st = St::Winding;
                break;
            case St::Winding:
                if (freefall >= FREEFALL_SAMPLES) { st = St::Air; hops++; }
                else if (state_ms > WIND_TIMEOUT_MS) st = St::Fault;
                break;
            case St::Air:  // includes the landing bounce: only a steady 1 g ends it
                if (still_ms >= SETTLE_MS) st = St::Winding;
                break;
            default:
                break;
        }

        if (st != last) {
            // Legs spin only while Winding. Stopping at free fall leaves the slip gears in their gap.
            if (st == St::Winding) legs.setSpeed(LEG_SPEED);
            else legs.off();
            printf("%s  (hops %lu, tilt %.0f deg)\n", NAMES[(int)st], (unsigned long)hops, tilt);
            last = st;
            state_ms = 0;
        }

        // ---- ears: wiggle from the clock, always ----
        const uint32_t step_ms = EAR_PUSH_MS + EAR_REST_MS, t = to_ms_since_boot(get_absolute_time()) % (2 * step_ms);
        const int dir = t < step_ms ? 1 : -1;
        if (t % step_ms < EAR_PUSH_MS) {
            ears[0].setPulse(1500 + dir * ear_strength_us);  // left
            ears[1].setPulse(1500 - dir * ear_strength_us);  // right: opposite way
        } else {
            for (auto &e : ears) e.off();
        }

        // LED: slow blink waiting/paused, solid while hopping, fast blink on fault/fallen
        bool on = (st == St::Winding || st == St::Air) ? true
                : (st == St::Fault || st == St::Fallen) ? (tick / 20) % 2 : (tick / 100) % 2;
        gpio_put(PICO_DEFAULT_LED_PIN, on);

        tick++;
        next = delayed_by_ms(next, 5);
        sleep_until(next);
    }
}
