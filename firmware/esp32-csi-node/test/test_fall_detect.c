/* SYNTHETIC: exercises the production fall detector and its wiring into
 * process_frame(). Proves reachability and bookkeeping, NOT that real falls are
 * detected; that needs labelled recordings from hardware. */
#define _USE_MATH_DEFINES
#ifndef M_PI
#define M_PI 3.14159265358979323846
#endif
#define TickType_t unsigned
#define portNUM_PROCESSORS 2
#include "../main/edge_processing.c"
#include <stdio.h>
#include <stdlib.h>

nvs_config_t g_nvs_config;
uint8_t csi_collector_get_node_id(void) { return 1; }

/* Independent of NDEBUG. */
#define CHECK(c) do { if (!(c)) { \
    fprintf(stderr, "FAIL %s:%d: %s\n", __FILE__, __LINE__, #c); exit(1); } } while (0)

#define COOLDOWN_US ((int64_t)EDGE_FALL_COOLDOWN_MS * 1000)
#define PI_F ((float)M_PI)

static uint32_t s_rng = 1;
static float rand_phase(void)
{
    s_rng ^= s_rng << 13; s_rng ^= s_rng >> 17; s_rng ^= s_rng << 5;
    return ((float)(s_rng >> 8) / 16777216.0f * 2.0f - 1.0f) * PI_F;
}

static bool step(fall_detect_t *st, uint16_t sc, float ph, float th, int64_t t, float *a)
{
    return fall_detect_step(st, sc, ph, th, EDGE_FALL_CONSEC_MIN, COOLDOWN_US, t, a);
}

static void test_bound(void)
{
    fall_detect_t st = {0};
    float a, max = 0.0f;
    for (int i = 0; i < 2000000; i++) {
        step(&st, 0, rand_phase(), 100.0f, 0, &a);
        if (a > max) max = a;
    }
    CHECK(max <= FALL_ACCEL_MAX + 1e-3f);
    CHECK(max > 6.0f); /* bound is tight, so a threshold just below it is usable */
    CHECK(!fall_detect_threshold_reachable(15.0f));
    CHECK(!fall_detect_threshold_reachable(FALL_ACCEL_MAX));
    CHECK(!fall_detect_threshold_reachable(NAN));
    CHECK(fall_detect_threshold_reachable(5.0f));
}

static void test_steady_rotation_is_not_acceleration(void)
{
    /* The old single-correction unwrap lost track after ~3*pi. */
    fall_detect_t st = {0};
    float a;
    for (int i = 0; i < 5000; i++) {
        step(&st, 0, remainderf(0.7f * (float)i, FALL_TWO_PI), 1.0f, 0, &a);
        CHECK(a < 1e-2f);
    }
}

static void test_subcarrier_switch_is_not_motion(void)
{
    fall_detect_t st = {0};
    float a;
    for (int i = 0; i < 300; i++) {
        CHECK(!step(&st, (uint16_t)(i / 3 % 2), (i / 3 % 2) ? 3.0f : 0.0f,
                    0.1f, COOLDOWN_US * 2, &a));
        CHECK(a == 0.0f);
    }
}

static void test_debounce_and_cooldown(void)
{
    /* Phase 0,0,pi/2,... velocity alternates sign: accel stays ~pi. */
    fall_detect_t st = {0};
    int64_t t = COOLDOWN_US;
    int alerts = 0, first = -1;
    for (int i = 0; i < 200; i++, t += 50000) { /* 10 s at 20 Hz */
        if (step(&st, 0, (i & 1) ? PI_F / 2 : 0.0f, 2.0f, t, NULL)) {
            if (first < 0) first = i;
            alerts++;
        }
    }
    CHECK(first == 1 + EDGE_FALL_CONSEC_MIN); /* two frames fill the history */
    CHECK(alerts == 2);                       /* one per 5 s cooldown */
    CHECK(st.detected);
    for (int i = 0; i < 3; i++) step(&st, 0, 0.0f, 2.0f, t, NULL);
    CHECK(!st.detected);
}

/* Whole DSP path: same violent synthetic motion, two thresholds. */
static unsigned run_pipeline(float threshold)
{
    edge_config_t cfg = {.tier = 2, .top_k_count = EDGE_TOP_K,
                         .vital_interval_ms = 1000, .fall_thresh = threshold};
    CHECK(edge_processing_init(&cfg) == ESP_OK);
    edge_ring_slot_t slot = {0};
    slot.iq_len = 128;
    unsigned frames_detected = 0;
    for (unsigned f = 1; f <= 1000; f++) {
        for (unsigned sc = 0; sc < 64; sc++) {
            float ph = (f & 1) ? 1.5f : -1.0f;
            slot.iq_data[2 * sc]     = (uint8_t)(int8_t)(100.0f * cosf(ph));
            slot.iq_data[2 * sc + 1] = (uint8_t)(int8_t)(100.0f * sinf(ph));
        }
        slot.timestamp_us = f * 50000;
        process_frame(&slot);
        if (s_fall.detected) frames_detected++;
    }
    return frames_detected;
}

int main(void)
{
    test_bound();
    test_steady_rotation_is_not_acceleration();
    test_subcarrier_switch_is_not_motion();
    test_debounce_and_cooldown();
    CHECK(run_pipeline(4.0f) > 0);
    CHECK(run_pipeline(15.0f) == 0); /* shipped default: explicitly inactive */
    puts("PASS: fall metric is bounded by 2*pi, reachable below it, and debounced");
    return 0;
}
