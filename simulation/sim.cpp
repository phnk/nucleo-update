#include <cstdio>
#include <cmath>

constexpr float VDD = 3.3f;

constexpr float R1 = 10e3f;
constexpr float R2 = 33e3f;
constexpr float R3 = 10e3f;

constexpr float C1 = 10e-6f;
constexpr float C2 = 10e-6f;

constexpr int N = 20;

constexpr float Q = 1.0f;
constexpr float RHO = 0.05f;

constexpr int ROUNDS = 20;
constexpr float STEP = 0.6f;

constexpr float D_GAIN = 0.2f;

constexpr float REAL_R1 = 11e3f;
constexpr float REAL_R2 = 30e3f;
constexpr float REAL_R3 = 9.5e3f;

constexpr float REAL_C1 = 12e-6f;
constexpr float REAL_C2 = 8.5e-6f;

struct Model {
    float A[2][2];
    float B[2];
    float E[2];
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

void simulate_10ms(float x1, float x2, float u, float d, float& x1_out, float& x2_out) {
    const float dt = 0.0001f;
    for (int i = 0; i < 100; i++) {
        float dx1, dx2;
        derivatives(x1, x2, u, d, dx1, dx2);
        x1 += dt * dx1;
        x2 += dt * dx2;
    }

    x1_out = x1;
    x2_out = x2;
}

void simulate_real_10ms(float x1, float x2, float u, float d, float& x1_out, float& x2_out) {
    const float dt = 0.0001f;
    for (int i = 0; i < 100; i++) {
        const float dx1 = (VDD * u - x1) / (REAL_R1 * REAL_C1) - (x1 - x2) / (REAL_R3 * REAL_C1);
        const float dx2 = (x1 - x2) / (REAL_R3 * REAL_C2) + (d - x2) / (REAL_R2 * REAL_C2);
        x1 += dt * dx1;
        x2 += dt * dx2;
    }

    x1_out = x1;
    x2_out = x2;
}

Model make_model() {
    Model m;

    simulate_10ms(1, 0, 0, 0, m.A[0][0], m.A[0][1]);
    simulate_10ms(0, 1, 0, 0, m.A[1][0], m.A[1][1]);
    simulate_10ms(0, 0, 1, 0, m.B[0], m.B[1]);
    simulate_10ms(0, 0, 0, 1, m.E[0], m.E[1]);

    return m;
}

void model_step(const Model& m, float& x1, float& x2, float u, float d) {
    const float next1 = m.A[0][0] * x1 + m.A[0][1] * x2 + m.B[0] * u + m.E[0] * d;
    const float next2 = m.A[1][0] * x1 + m.A[1][1] * x2 + m.B[1] * u + m.E[1] * d;

    x1 = next1;
    x2 = next2;
}


void predict(const Model& m, float x1, float x2, const float U[N], float d, float Y[N]) {
    for (int i = 0; i < N; i++) {
        model_step(m, x1, x2, U[i], d);
        Y[i] = x2;
    }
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
    const float zero[N] = {};
    predict(m, x1, x2, zero, d, Y);

    for (int i = 0; i < N; i++) {
        for (int j = 0; j <= i; j++) {
            Y[i] += g[i - j] * U[j];
        }
    }
}


float cost(const Model& m, const float g[N], float x1, float x2, float d,
        const float U[N], float u_prev, float target, 
        float& tracking, float& smoothness) {
    float Y[N];
    predict_split(m, g, x1, x2, U, d, Y);
    tracking = 0;
    smoothness = 0;
    for (int i = 0; i < N; i++) {
        tracking += (Y[i] - target) * (Y[i] - target);
        const float before = (i == 0) ? u_prev : U[i - 1];
        smoothness += (U[i] - before) * (U[i] - before);
    }

    return Q * tracking + RHO * smoothness;
}

void show(const char* name, const Model& m, const float g[N], const float U[N]) {
    const float x1 = 1.0f;
    const float x2 = 0.8f;
    const float d = 0.0f;
    const float target = 1.5f;
    const float u_prev = 0.5f;
    float tracking;
    float smoothness;
    const float J = cost(m, g, x1, x2, d, U, u_prev, target, tracking, smoothness);
    printf("%-26s tracking %.3f   smoothness %.3f   cost %.3f\n", name, tracking, smoothness, J);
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

float control_step(Controller& c, const Model& m, const float g[N], float x1, float x2, float target) {
    if (c.have_pred) {
        const float suprise = x2 - c.x2_pred;
        c.d_hat += D_GAIN * suprise / m.E[1];
    }

    for (int i = 0; i < N - 1; i++) {
        c.U[i] = c.U[i + 1];
    }

    float grad[N];
    for (int k = 0; k < ROUNDS; k++) {
        gradient(m, g, x1, x2, c.d_hat, c.U, c.u_prev, target, grad);
        for (int j = 0; j < N; j++) {
            c.U[j] -= STEP * grad[j];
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

    float p1 = x1;
    float p2 = x2;
    model_step(m, p1, p2, u, c.d_hat);
    c.x2_pred = p2;
    c.have_pred = true;
    return u;
}



int main() {
    const Model m = make_model();
    float g[N];
    make_pulse_response(m, g);

    Controller c;
    for (int i = 0; i < N; i++) {
        c.U[i] = 0.5f;
    }
    c.u_prev = 0.5f;
    c.d_hat = 0.0f;
    c.have_pred = false;

    float x1 = 0;
    float x2 = 0;

    printf("t,target,y,x1,u,d,d_hat\n");

    for (int i = 0; i < 600; i++) {
        const float t = i * 0.01f;
        const float target = (t < 3.0f) ? 1.4f : 1.9f;
        const float d = ((i / 100) % 2) ? 3.3f : 0.0f;

        const float u = control_step(c, m, g, x1, x2, target);
        simulate_real_10ms(x1, x2, u, d, x1, x2);

        printf("%.2f,%.3f,%.4f,%.4f,%.3f,%.1f,%.3f\n", t + 0.01f, target, x2, x1, u, d, c.d_hat);
    }

    return 0;
}
