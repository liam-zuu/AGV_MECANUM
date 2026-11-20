#include "wheel_ctrl.h"
#include "kinematics.h"   // kinematics_radps_to_pwm
#include "motor.h"        // PWM_MAX
#include <string.h>

// Vòng tốc độ bánh (thử khả thi): xem wheel_ctrl.h. Không gọi ESP-IDF.

static wheel_ctrl_params_t g_p = WHEEL_CTRL_PARAMS_DEFAULT;
static wheel_ctrl_state_t  g_s;
static bool                g_filt_init;

static const float NULL_SIGN[4] = { 1.0f, 1.0f, -1.0f, -1.0f };

void wheel_ctrl_init(const wheel_ctrl_params_t *p) {
    g_p = p ? *p : (wheel_ctrl_params_t)WHEEL_CTRL_PARAMS_DEFAULT;
    wheel_ctrl_reset();
}

wheel_ctrl_params_t      *wheel_ctrl_params(void) { return &g_p; }
const wheel_ctrl_state_t *wheel_ctrl_state(void)  { return &g_s; }

void wheel_ctrl_reset(void) {
    memset(&g_s, 0, sizeof(g_s));
    g_filt_init = false;
}

static float clampf(float v, float lim) {
    return v > lim ? lim : (v < -lim ? -lim : v);
}

void wheel_ctrl_step(const float w_ref[4], const float w_meas[4], float dt, int pwm[4]) {
    for (int i = 0; i < 4; i++) {
        g_s.w_ref[i] = w_ref[i];
        if (!g_filt_init) g_s.w_f[i] = w_meas[i];
        else              g_s.w_f[i] += g_p.alpha * (w_meas[i] - g_s.w_f[i]);
    }
    g_filt_init = true;
    g_s.n = 0.25f * (g_s.w_f[0] + g_s.w_f[1] - g_s.w_f[2] - g_s.w_f[3]);

    if (g_p.mode == WHEEL_LOOP_PI4) {
        for (int i = 0; i < 4; i++) {
            float e  = w_ref[i] - g_s.w_f[i];
            float in = clampf(g_s.integ[i] + g_p.ki * e * dt, g_p.i_limit);
            float u  = w_ref[i] + g_p.kp * e + in;
            int   q  = kinematics_radps_to_pwm(u);
            // Chống tích lũy: PWM đã bão hòa và sai số còn đẩy thêm về phía đó thì không tích phân
            bool sat = (q >= PWM_MAX && e > 0.0f) || (q <= -PWM_MAX && e < 0.0f);
            if (!sat) g_s.integ[i] = in;
            g_s.u[i] = u;
            pwm[i] = q;
        }
    } else if (g_p.mode == WHEEL_LOOP_NULL) {
        float e  = -g_s.n;   // n_ref = 0: động học ngược không sinh thành phần n
        float in = clampf(g_s.integ[0] + g_p.ki * e * dt, g_p.i_limit);
        float un = g_p.kp * e + in;
        bool  sat = false;
        for (int i = 0; i < 4; i++) {
            float u = w_ref[i] + NULL_SIGN[i] * un;
            int   q = kinematics_radps_to_pwm(u);
            float push = NULL_SIGN[i] * e;
            if ((q >= PWM_MAX && push > 0.0f) || (q <= -PWM_MAX && push < 0.0f)) sat = true;
            g_s.u[i] = u;
            pwm[i] = q;
        }
        if (!sat) g_s.integ[0] = in;
    } else {
        for (int i = 0; i < 4; i++) {
            g_s.u[i] = w_ref[i];
            pwm[i] = kinematics_radps_to_pwm(w_ref[i]);
        }
    }
}
