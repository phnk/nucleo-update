#pragma once

#include "config.h"

constexpr float PI_KP = 2.0f;
constexpr float PI_KI = 0.2f * PERIOD_MS / 10;

struct PiController {
    float integral;
};

float clamp01(float v) {
    if (v < 0) {
        return 0;
    }
    if (v > 1) {
        return 1;
    }
    return v;
}

void pi_init(PiController& c) {
    c.integral = 0.5f;
}

float pi_step(PiController& c, float y, float target) {
    const float error = target - y;
    c.integral = clamp01(c.integral + PI_KI * error);
    return clamp01(PI_KP * error + c.integral);
}
