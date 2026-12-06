/* PC test of the S07 P2 encoder-loss detector (no ESP-IDF, no board):
 *   gcc -Wall -Wextra -Werror -I src/motor src/motor/enc_guard.c test/host/test_enc_guard.c -o <exe>
 * Exit code 0 = all passed. */
#include <stdio.h>
#include "enc_guard.h"

static int s_fail = 0;

static void expect(const char *name, long long got, long long want)
{
    if (got != want) {
        printf("FAIL %s: got %lld, want %lld\n", name, got, want);
        s_fail++;
    }
}

static int32_t s_cnt[4];
static enc_guard_event_t s_ev;

/* One control tick: detector first, then this tick's four motor_set writes (as main.c). */
static bool tick(long long t_ms, bool on, int duty_fl)
{
    bool latch = enc_guard_tick(t_ms * 1000, s_cnt, on, &s_ev);
    int d = enc_guard_latched() ? 0 : (on ? duty_fl : 0);
    enc_guard_note_written(0, d);
    for (int i = 1; i < 4; i++) enc_guard_note_written(i, 0);
    return latch;
}

/* FL frozen from tick 0 with duty set at tick 0; returns the first latch time [ms] or -1. */
static long long run_frozen(int duty, int ticks, long long period_ms)
{
    enc_guard_reset();
    for (int i = 0; i < 4; i++) s_cnt[i] = 100;
    for (int k = 0; k <= ticks; k++)
        if (tick(k * period_ms, true, duty)) return k * period_ms;
    return -1;
}

int main(void)
{
    /* Length t[k] - t[s], s = tick before the first held tick: 430 ms no, 440 ms yes (T_enc 434) */
    expect("latch at 440 ms", run_frozen(200, 100, 10), 440);
    expect("event wheel", s_ev.wheel, 0);
    expect("event still", s_ev.still_us, 440000);
    expect("event duty", s_ev.duty, 200);
    expect("event count", s_ev.count, 100);
    expect("negative duty", run_frozen(-200, 100, 10), 440);
    /* duty_min is strict: 151 never holds, 152 does */
    expect("duty 151", run_frozen(151, 100, 10), -1);
    expect("duty -151", run_frozen(-151, 100, 10), -1);
    expect("duty 152", run_frozen(152, 100, 10), 440);
    /* 424 ms longest standstill of the floor logs: a count change at 430 ms resets the run */
    enc_guard_reset();
    for (int i = 0; i < 4; i++) s_cnt[i] = 0;
    long long first = -1;
    for (int k = 0; k <= 100 && first < 0; k++) {
        if (k == 43) s_cnt[0]++;               /* moves at 430 ms */
        if (tick(k * 10, true, 300)) first = k * 10;
    }
    expect("reset by count change", first, 430 + 440);
    /* Sign change ends the run; the new run starts at the tick before its first held tick */
    enc_guard_reset();
    for (int i = 0; i < 4; i++) s_cnt[i] = 0;
    first = -1;
    for (int k = 0; k <= 120 && first < 0; k++)
        if (tick(k * 10, true, k < 30 ? 300 : -300)) first = k * 10;
    expect("sign change", first, 300 + 440);   /* S7C4-4: new run from the tick the new sign was written */
    /* Motor off at one tick resets (held needs the motor on at k-1 and k) */
    enc_guard_reset();
    first = -1;
    for (int k = 0; k <= 120 && first < 0; k++)
        if (tick(k * 10, k != 20, 300)) first = k * 10;
    expect("motor off resets", first, 210 + 440);
    /* The latch blocks: written duty is 0 while latched, so the run does not latch again */
    expect("latched", enc_guard_latched(), 1);
    /* Release: valid SWA off, then valid SWA on; invalid frames do not count */
    expect("rc on only", enc_guard_rc(true, true), 0);
    expect("rc invalid", enc_guard_rc(false, false), 0);
    expect("still latched", enc_guard_latched(), 1);
    expect("rc off", enc_guard_rc(true, false), 0);
    expect("rc invalid between", enc_guard_rc(false, true), 0);
    expect("rc on releases", enc_guard_rc(true, true), 1);
    expect("released", enc_guard_latched(), 0);
    expect("rc not latched", enc_guard_rc(true, true), 0);
    /* After release a new run needs a full T_enc again */
    first = -1;
    for (int k = 200; k <= 300 && first < 0; k++)
        if (tick(k * 10, true, 300)) first = k * 10;
    expect("after release", first, 2000 + 440);
    /* Tick jitter: 10.2 ms period, latch at the first tick with length >= 434 ms */
    enc_guard_reset();
    for (int i = 0; i < 4; i++) s_cnt[i] = 0;
    first = -1;
    for (int k = 0; k <= 100 && first < 0; k++) {
        bool l = enc_guard_tick((long long)k * 10200, s_cnt, true, &s_ev);
        enc_guard_note_written(0, l || enc_guard_latched() ? 0 : 300);
        if (l) first = k;
    }
    expect("jitter tick", first, 43);          /* 43 x 10.2 = 438.6 >= 434; 42 x 10.2 = 428.4 */
    if (s_fail) printf("%d failed\n", s_fail);
    else printf("all passed\n");
    return s_fail ? 1 : 0;
}
