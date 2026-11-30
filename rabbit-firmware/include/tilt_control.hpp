#pragma once

// Continuous-rotation speed demand, not a target shaft angle.
constexpr float tilt_speed(float degrees) {
    constexpr float dead_zone = 8.0f, full_speed_angle = 35.0f, max_speed = 0.20f;
    const float magnitude = degrees < 0 ? -degrees : degrees;
    if (magnitude <= dead_zone) return 0;
    const float speed = magnitude >= full_speed_angle ? max_speed :
        max_speed * (magnitude - dead_zone) / (full_speed_angle - dead_zone);
    return degrees < 0 ? -speed : speed;
}

static_assert(tilt_speed(0) == 0 && tilt_speed(8) == 0 && tilt_speed(-8) == 0);
static_assert(tilt_speed(35) == 0.20f && tilt_speed(-35) == -0.20f);
static_assert(tilt_speed(180) == 0.20f && tilt_speed(-180) == -0.20f);
static_assert(tilt_speed(20) > 0 && tilt_speed(20) < 0.20f);
static_assert(tilt_speed(-20) == -tilt_speed(20));
