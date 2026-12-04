
#include "rabbit-firmware.hpp"
#include "drivers/battery.hpp"
#include "drivers/imu.hpp"
#include "drivers/servo.hpp"
#include "estimator.hpp"
#include "drivers/winder.hpp"
#include <hardware/i2c.h>
#include <pico/time.h>

int main() {
    stdio_init_all();

    // ---- Winder + spring test (leg 0): nothing moves until you press "w"; any key while winding = limp ----
    // Never returns, so the IMU/servo code below doesn't run. Delete this block to get it back.
    {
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

    i2c_init(I2C_PORT, 100 * 1000);
    gpio_set_function(I2C_SDA, GPIO_FUNC_I2C);
    gpio_set_function(I2C_SCL, GPIO_FUNC_I2C);
    gpio_pull_up(I2C_SDA);
    gpio_pull_up(I2C_SCL);

    gpio_init(PICO_DEFAULT_LED_PIN);  // LED blinks only while the IMU is answering (see main loop)
    gpio_set_dir(PICO_DEFAULT_LED_PIN, GPIO_OUT);
    gpio_put(PICO_DEFAULT_LED_PIN, 1);

    IMU imu;
    float gyro_r[3], accel_ms2[3];

    sleep_ms(500);  // let USB and the servos come up
    bool imu_ok = imu.init();

    // while (true) {  // logic analyzer test: SDA/SCL toggle high/low every 500 ms
    //     gpio_pull_up(I2C_SDA);
    //     gpio_pull_up(I2C_SCL);
    //     sleep_ms(500);
    //     gpio_pull_down(I2C_SDA);
    //     gpio_pull_down(I2C_SCL);
    //     sleep_ms(500);
    // }

    // for (int i = 0; i < 30 && !stdio_usb_connected(); i++) sleep_ms(100);  // wait up to 3 s for the log, then run anyway (no USB = on battery/VSYS)
    printf("IMU init: %s\n", imu_ok ? "ok" : "fail");
    printf("IMU whoami: 0x%02X\n", imu.whoami());
    if (imu_ok) imu_ok = imu.calibrate();  // a failed init or calibration = LED stays off for good (no retry)
    printf("IMU calibration: %s\n", imu_ok ? "ok" : "fail");

    Servo tilt(16);  // servo on GP8 (IMU is on GP12/13 now)
    tilt.init();

    AttitudeEstimator att;
    float a0[3];
    for (int i = 0; i < 3; i++) a0[i] = imu.accel_raw[i] * 0.000488f * 9.80665f;  // last sample from calibrate()
    att.init(a0);

    auto next = get_absolute_time();
    uint32_t tick = 0, last_good = 0;
    while (true) {
        if (imu_ok && imu.dataReady() && imu.readRaw()) last_good = tick;

        bool imu_good = imu_ok && tick - last_good < 20;  // a good read in the last 100 ms
        gpio_put(PICO_DEFAULT_LED_PIN, imu_good && (tick / 50) % 2);  // 2 Hz blink when good, dark otherwise

        for (int i = 0; i < 3; i++) {
            gyro_r[i] = (imu.gyro_raw[i] - imu.gyro_bias[i]) * 0.070f * 0.0174533f;
            accel_ms2[i] = imu.accel_raw[i] * 0.000488f * 9.80665f  /* ±16 g: 0.488 mg/LSB */;
        }
        
        att.update(gyro_r, accel_ms2, 0.005f);

        next = delayed_by_ms(next, 5);
        sleep_until(next);

        float us = 1500 + att.roll() * 57.2958f * (1000.0f / 90.0f);  // roll -> angle: level = 1500 µs, ±90° = 500/2500 µs
        tilt.setPulse((uint16_t)(us < 500 ? 500 : us > 2500 ? 2500 : us));  // clamp before the cast: roll goes to ±180°

        if (++tick % 200 == 0) {  // print once a second (loop runs at 200 Hz)
            printf("servo %4u us | roll %+7.1f pitch %+7.1f yaw %+7.1f deg | accel %+7.2f %+7.2f %+7.2f m/s2 | gyro %+7.2f %+7.2f %+7.2f rad/s\n",
                tilt.pulse(),
                att.roll() * 57.2958f, att.pitch() * 57.2958f, att.yaw() * 57.2958f,
                accel_ms2[0], accel_ms2[1], accel_ms2[2], gyro_r[0], gyro_r[1], gyro_r[2]);
        }
    }

    return 0;

    Battery battery;
    battery.init();

    bool batteryFatal = false;
    while (true) {
        if (batteryFatal) {
            sleep_ms(1000);
            continue;
        }

        if (imu_ok && imu.dataReady()) imu.readRaw();

        for (int i = 0; i < 3; i++) {
            gyro_r[i] = (imu.gyro_raw[i] - imu.gyro_bias[i]) * 0.070f * 0.0174533f;
            accel_ms2[i] = imu.accel_raw[i] * 0.000488f * 9.80665f  /* ±16 g: 0.488 mg/LSB */;
        }
        
        next = delayed_by_ms(next, 5);
        sleep_until(next);
        
        batteryFatal = battery.check();
    }

    printf("SDA=%d SCL=%d\n", gpio_get(I2C_SDA), gpio_get(I2C_SCL));
    uint8_t b;
    printf("0x6A -> %d\n", i2c_read_timeout_us(I2C_PORT, 0x6A, &b, 1, false, 2000));

    while (!stdio_usb_connected()) sleep_ms(100);
    for (int addr = 0x08; addr < 0x78; addr++) {
        uint8_t b;
        if (i2c_read_timeout_us(I2C_PORT, addr, &b, 1, false, 2000) >= 0)
            printf("found device at 0x%02X\n", addr);
        
    }
    printf("scan done\n");

     while (true) {
        printf("imu status: %s\n", imu.init() ? "ok" : "fail");
        sleep_ms(1000);
    }

    // TD-8135MG winder bring-up: each winder in turn spins slow forward, stops, slow reverse, goes limp.
    Servo winders[1] = {Servo(PIN_WINDER[0])};  // single-servo test on GP16
    for (auto &w : winders) { w.init(); w.off(); }

    while (!stdio_usb_connected()) sleep_ms(100);
    const float SPEED = 0.3f;  // keep it slow until the legs are unloaded and direction is known

    while (true) {
        for (int i = 0; i < 1; i++) {
            printf("winder %d (GP%u): forward\n", i, PIN_WINDER[0]);
            winders[i].setSpeed(SPEED);
            sleep_ms(1000);
            printf("winder %d: stop (if it creeps, neutral_us needs trimming)\n", i);
            winders[i].stop();
            sleep_ms(1000);
            printf("winder %d: reverse\n", i);
            winders[i].setSpeed(-SPEED);
            sleep_ms(1000);
            winders[i].off();
            printf("winder %d: off\n\n", i);
            sleep_ms(1000);
        }
    }
}
