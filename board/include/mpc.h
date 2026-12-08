#pragma once

#include "config.h"

constexpr float VDD = 3.3f;
constexpr float R1 = 10e3f;
constexpr float R2 = 33e3f;
constexpr float R3 = 10e3f;
constexpr float C1 = 10e-6f;
constexpr float C2 = 10e-6f;

constexpr int N = 20;

constexpr float Q = 1.0f;
constexpr float RHO = 0.05f;

#ifndef MPC_ROUNDS
#define MPC_ROUNDS 10
#endif
constexpr int ROUNDS = MPC_ROUNDS;

constexpr float D_GAIN = 0.2f;

struct Model {
    float A[2][2];
    float B[2];
    float E[2];
    float step;
};

struct Controller {
    float U[N];
    float u_prev;
    float d_hat;
    float x2_pred;
    bool have_pred;
};

void derivatives(float x1, float x2, float u, float d, float& dx1, float& dx2) {
    dx1 = (VDD * u - x1) / (R1 * C1) - (x1 - x2) / (R3 * C1);
    dx2 = (x1 - x2) / (R3 * C2) + (d - x2) / (R2 * C2);
}

void simulate_period(float x1, float x2, float u, float d, float& x1_out, float& x2_out) {
    const float dt = 0.0001f;
    for (int i = 0; i < PERIOD_MS * 10; i++) {
        float dx1, dx2;
        derivatives(x1, x2, u, d, dx1, dx2);
        x1 += dt * dx1;
        x2 += dt * dx2;
    }

    x1_out = x1;
    x2_out = x2;
}

Model make_model() {
    Model m;

    simulate_period(1, 0, 0, 0, m.A[0][0], m.A[1][0]);
    simulate_period(0, 1, 0, 0, m.A[0][1], m.A[1][1]);
    simulate_period(0, 0, 1, 0, m.B[0], m.B[1]);
    simulate_period(0, 0, 0, 1, m.E[0], m.E[1]);

    return m;
}

void model_step(const Model& m, float& x1, float& x2, float u, float d) {
    const float next1 = m.A[0][0] * x1 + m.A[0][1] * x2 + m.B[0] * u + m.E[0] * d;
    const float next2 = m.A[1][0] * x1 + m.A[1][1] * x2 + m.B[1] * u + m.E[1] * d;

    x1 = next1;
    x2 = next2;
}

void make_pulse_response(const Model& m, float g[N]) {
    float x1 = 0;
    float x2 = 0;
    for (int i = 0; i < N; i++) {
        model_step(m, x1, x2, i == 0 ? 1.0f : 0.0f, 0.0f);
        g[i] = x2;
    }
}

void predict_split(const Model& m, const float g[N], float x1, float x2, const float U[N], float d, float Y[N]) {
    for (int i = 0; i < N; i++) {
        model_step(m, x1, x2, 0.0f, d);
        Y[i] = x2;
    }

    for (int i = 0; i < N; i++) {
        for (int j = 0; j <= i; j++) {
            Y[i] += g[i - j] * U[j];
        }
    }
}

void gradient(const Model& m, const float g[N], float x1, float x2, float d,
        const float U[N], float u_prev, float target, float grad[N]) {
    float Y[N];
    predict_split(m, g, x1, x2, U, d, Y);
    for (int j = 0; j < N; j++) {
        float s = 0;
        for (int i = j; i < N; i++) {
            s += (Y[i] - target) * g[i - j];
        }
        const float before = (j == 0) ? u_prev : U[j - 1];
        float jumps = U[j] - before;
        if (j + 1 < N) {
            jumps -= U[j + 1] - U[j];
        }
        grad[j] = 2 * Q * s + 2 * RHO * jumps;
    }
}

float compute_step(const Model& m, const float g[N]) {
    float v[N];
    float hv[N];
    for (int i = 0; i < N; i++) {
        v[i] = 1.0f;
    }

    float lambda = 1.0f;
    for (int it = 0; it < 100; it++) {
        gradient(m, g, 0.0f, 0.0f, 0.0f, v, 0.0f, 0.0f, hv);
        float vhv = 0.0f;
        float vv = 0.0f;
        float biggest = 0.0f;
        for (int i = 0; i < N; i++) {
            vhv += v[i] * hv[i];
            vv += v[i] * v[i];
            const float a = hv[i] < 0 ? -hv[i] : hv[i];
            if (a > biggest) {
                biggest = a;
            }
        }
        lambda = vhv / vv;
        for (int i = 0; i < N; i++) {
            v[i] = hv[i] / biggest;
        }
    }
    return 1.0f / lambda;                 // the safe limit is 2 / lambda: use half of it
}

void controller_init(Controller& c) {
    for (int i = 0; i < N; i++) {
        c.U[i] = 0.5f;
    }
    c.u_prev = 0.5f;
    c.d_hat = 0.0f;
    c.have_pred = false;
}

float control_step(Controller& c, const Model& m, const float g[N], float x1, float x2, float target) {
    if (c.have_pred) {
        const float suprise = x2 - c.x2_pred;
        c.d_hat += D_GAIN * suprise / m.E[1];
    }

    float p1 = x1;
    float p2 = x2;
    model_step(m, p1, p2, c.u_prev, c.d_hat);
    c.x2_pred = p2;
    c.have_pred = true;

    for (int i = 0; i < N - 1; i++) {
        c.U[i] = c.U[i + 1];
    }

    float grad[N];
    for (int k = 0; k < ROUNDS; k++) {
        gradient(m, g, p1, p2, c.d_hat, c.U, c.u_prev, target, grad);
        for (int j = 0; j < N; j++) {
            c.U[j] -= m.step * grad[j];
            if (c.U[j] < 0) {
                c.U[j] = 0;
            }

            if (c.U[j] > 1) {
                c.U[j] = 1;
            }
        }
    }
    const float u = c.U[0];
    c.u_prev = u;
    return u;
}
