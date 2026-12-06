// S07 P2 encoder-loss detector and latch: rule and sources in enc_guard.h.
#include "enc_guard.h"

static volatile int s_written[ENC_GUARD_WHEELS];   // duty of the last motor_set write per wheel
static int32_t s_prev_count[ENC_GUARD_WHEELS];
static int64_t s_still_from[ENC_GUARD_WHEELS] = {-1, -1, -1, -1};   // t of the tick before the first held tick; -1 none
static int     s_sign[ENC_GUARD_WHEELS];
static int64_t s_prev_t;
static bool    s_prev_on, s_have_prev;
static volatile bool s_latched;
static bool    s_seen_off;                          // latched: a valid frame with SWA off was seen

static int sgn(int v) { return (v > 0) - (v < 0); }

void enc_guard_reset(void)
{
    for (int i = 0; i < ENC_GUARD_WHEELS; i++) {
        s_written[i] = 0;
        s_prev_count[i] = 0;
        s_still_from[i] = -1;
        s_sign[i] = 0;
    }
    s_prev_t = 0;
    s_prev_on = s_have_prev = false;
    s_latched = s_seen_off = false;
}

void enc_guard_note_written(int wheel, int duty)
{
    if (wheel >= 0 && wheel < ENC_GUARD_WHEELS) s_written[wheel] = duty;
}

bool enc_guard_tick(int64_t t_us, const int32_t count[ENC_GUARD_WHEELS], bool motor_on,
                    enc_guard_event_t *ev)
{
    bool latch_now = false;
    for (int i = 0; i < ENC_GUARD_WHEELS; i++) {
        int d = s_written[i];   // written at the previous tick: this tick has not called motor_set yet
        int a = d < 0 ? -d : d;
        bool held = s_have_prev && s_prev_on && motor_on && a > ENC_GUARD_DUTY_MIN &&
                    count[i] == s_prev_count[i];
        if (held) {
            // A sign change ends the old run and this tick starts the new one (S7C4-4: the new
            // sign was written at the previous tick, so the new run starts there)
            if (s_still_from[i] < 0 || sgn(d) != s_sign[i]) {
                s_still_from[i] = s_prev_t;
                s_sign[i] = sgn(d);
            }
            int64_t still = t_us - s_still_from[i];
            if (!s_latched && still >= ENC_GUARD_T_US) {
                s_latched = true;
                s_seen_off = false;
                latch_now = true;
                if (ev) {
                    ev->wheel = i;
                    ev->t_us = t_us;
                    ev->still_us = still;
                    ev->duty = d;
                    ev->count = count[i];
                }
            }
        } else {
            s_still_from[i] = -1;
        }
        s_prev_count[i] = count[i];
    }
    s_prev_t = t_us;
    s_prev_on = motor_on;
    s_have_prev = true;
    return latch_now;
}

bool enc_guard_rc(bool rc_valid, bool swa_on)
{
    if (!s_latched || !rc_valid) return false;
    if (!swa_on) {
        s_seen_off = true;
        return false;
    }
    if (!s_seen_off) return false;
    s_latched = s_seen_off = false;
    for (int i = 0; i < ENC_GUARD_WHEELS; i++) s_still_from[i] = -1;
    return true;
}

bool enc_guard_latched(void) { return s_latched; }
