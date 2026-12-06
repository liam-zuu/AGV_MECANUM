#ifndef ENC_GUARD_H
#define ENC_GUARD_H
/* S07 P2 encoder-loss detector and latch (spec S07 v5 P2 section 3, thesis repo
 * 06_SPECS/2026-12-06_Spec_S07_Bom_loi_kiem_co_che_an_toan.md lines 93-97). Only the envs
 * s07_p2_pid and s07_p2_ladrc define S07_ENC_GUARD; the campaign binary f8bd538 has none of it.
 * Plain C, no ESP-IDF: host test test/host/test_enc_guard.c.
 *
 * Wheel i is held at control tick k when the motor is on at ticks k-1 and k, the duty written to
 * motor_set for wheel i at tick k-1 (after every cut) has |duty| > ENC_GUARD_DUTY_MIN, and the count
 * the control loop uses (g_enc_count) did not change from tick k-1. A run is a sequence of held ticks
 * whose duty keeps one sign; a held tick with the other sign ends the run and starts a new one there
 * (S7C4-4). The standstill length is t[k] - t[s], s = the tick before the first held tick of the run:
 * the definition of hil tools/s07_p2_nguong.py, which set T_enc from the A-PID and A-LADRC floor logs
 * (Liam 06/12 "Lay T_enc ca hai"). On the four-wheel mean plant (hil 3973662, L202) duty_min = 116 per mille
 * (largest dead zone of rpi5/params.py) and T_enc = 560.297 ms longest (A-PID_G01_O1-F08_1, FL, pwm 150)
 * + one 10 ms tick = 570 ms; thesis repo 05_DATA/results/S07/2026-12-06_run08_P2_nguong_4tb; Liam 06/12 at
 * CODE_S07 local_5a03546d: "Doi 116 va 570" (was 151, 434 on the per-wheel plant, run03_P2_nguong_hai).
 * A length >= ENC_GUARD_T_US latches. While latched every motor_set writes 0 (all wheels, all paths).
 * The latch holds until a valid iBUS frame has SWA off and a later valid frame has SWA on. */
#include <stdbool.h>
#include <stdint.h>

#define ENC_GUARD_WHEELS    4
#define ENC_GUARD_DUTY_MIN  116        /* per mille, motor_set unit (PWM_MAX 1000) */
#define ENC_GUARD_T_US      570000LL   /* T_enc [us] */

typedef struct {
    int     wheel;      /* 0 FL, 1 FR, 2 RL, 3 RR (motor_id_t) */
    int64_t t_us;       /* tick time of the latch */
    int64_t still_us;   /* standstill length at the latch */
    int     duty;       /* duty written at the previous tick */
    int32_t count;      /* the frozen count */
} enc_guard_event_t;

void enc_guard_reset(void);                              /* boot state, used by the host test */
void enc_guard_note_written(int wheel, int duty);        /* motor_set: final duty of the write */
/* Once per control tick, before this tick's motor_set calls. True at the tick that latches. */
bool enc_guard_tick(int64_t t_us, const int32_t count[ENC_GUARD_WHEELS], bool motor_on,
                    enc_guard_event_t *ev);
/* Once per control tick with the raw iBUS state. True at the tick that releases the latch. */
bool enc_guard_rc(bool rc_valid, bool swa_on);
bool enc_guard_latched(void);

#endif
