#ifdef ENCODER_HOST_TEST
#include "../encoder.h"

#include <assert.h>
#include <math.h>
#include <stdio.h>

extern void Encoder_TestSetEdges(EncoderSnapshot counts, uint32_t edge_1, uint32_t edge_2, uint32_t now);

#define TICKS_PER_US (CPUCLK_FREQ / 1000000U)

static void test_steady_mt_speed_accuracy(void)
{
    const EncoderSpeedConfig cfg = {
        .counts_per_rev_1 = 1768.0f,
        .counts_per_rev_2 = 1768.0f,
        .filter_time_us = ENCODER_SPEED_FILTER_DEFAULT_US,
    };
    uint32_t tick = 100000000U;
    uint32_t now_us = 0U;
    EncoderSnapshot snap = {0, 0, 0, 0};
    Encoder_TestSetEdges(snap, tick, tick, tick);
    assert(Encoder_SpeedInit(&cfg, now_us));

    /* 60 RPM: 18 counts per 10181 us; 20 RPM: 6 counts per 10181 us. */
    EncoderSpeedSample sample = {0};
    for (unsigned i = 0U; i < 20U; ++i) {
        now_us += 10000U;
        snap.count_1 += 18;
        snap.count_2 += 6;
        tick -= 10181U * TICKS_PER_US;
        Encoder_TestSetEdges(snap, tick, tick, tick);
        assert(Encoder_SpeedUpdate(now_us, &sample) == ENCODER_SPEED_READY);
    }
    assert(fabsf(sample.filtered_rpm_1 - 60.0f) < 0.5f);
    assert(fabsf(sample.filtered_rpm_2 - 20.0f) < 0.5f);
}

static void test_backlash_spike_clamped_by_edge_age(void)
{
    const EncoderSpeedConfig cfg = {
        .counts_per_rev_1 = 1768.0f,
        .counts_per_rev_2 = 1768.0f,
        .filter_time_us = ENCODER_SPEED_FILTER_DEFAULT_US,
    };
    const uint32_t tick0 = 200000000U;
    EncoderSnapshot snap = {0, 0, 0, 0};
    Encoder_TestSetEdges(snap, tick0, tick0, tick0);
    assert(Encoder_SpeedInit(&cfg, 0U));

    EncoderSpeedSample sample = {0};
    /* Seed prev_edge_tick cleanly with 1 slow count. */
    snap.count_1 = 1;
    const uint32_t tick1 = tick0 - 10000U * TICKS_PER_US;
    Encoder_TestSetEdges(snap, tick1, tick0, tick1);
    assert(Encoder_SpeedUpdate(10000U, &sample) == ENCODER_SPEED_READY);

    /* Backlash burst: +1 count 600 us after tick1, then idle for 9400 us. */
    snap.count_1 = 2;
    const uint32_t edge1 = tick1 - 600U * TICKS_PER_US;
    const uint32_t now_tick = tick1 - 10000U * TICKS_PER_US;
    Encoder_TestSetEdges(snap, edge1, tick0, now_tick);
    assert(Encoder_SpeedUpdate(20000U, &sample) == ENCODER_SPEED_READY);
    assert(fabsf(sample.filtered_rpm_1) <= 4.0f);
}

static void test_zero_edge_decay_and_stop_timeout(void)
{
    const EncoderSpeedConfig cfg = {
        .counts_per_rev_1 = 1768.0f,
        .counts_per_rev_2 = 1768.0f,
        .filter_time_us = ENCODER_SPEED_FILTER_DEFAULT_US,
    };
    uint32_t tick = 300000000U;
    uint32_t now_us = 0U;
    EncoderSnapshot snap = {0, 0, 0, 0};
    Encoder_TestSetEdges(snap, tick, tick, tick);
    assert(Encoder_SpeedInit(&cfg, now_us));

    EncoderSpeedSample sample = {0};
    for (unsigned i = 0U; i < 10U; ++i) {
        now_us += 10000U;
        snap.count_1 += 18;
        tick -= 10181U * TICKS_PER_US;
        Encoder_TestSetEdges(snap, tick, tick, tick);
        assert(Encoder_SpeedUpdate(now_us, &sample) == ENCODER_SPEED_READY);
    }
    const uint32_t last_edge = tick;
    const float moving_rpm = sample.filtered_rpm_1;
    assert(moving_rpm > 50.0f);

    /* Zero edges for 20 ms decays speed below moving_rpm. */
    for (unsigned i = 0U; i < 2U; ++i) {
        now_us += 10000U;
        tick -= 10000U * TICKS_PER_US;
        Encoder_TestSetEdges(snap, last_edge, last_edge, tick);
        assert(Encoder_SpeedUpdate(now_us, &sample) == ENCODER_SPEED_READY);
    }
    assert(sample.filtered_rpm_1 > 0.0f && sample.filtered_rpm_1 < moving_rpm);

    /* Once edge age crosses 100 ms timeout, speed snaps cleanly to 0. */
    for (unsigned i = 0U; i < 10U; ++i) {
        now_us += 10000U;
        tick -= 10000U * TICKS_PER_US;
        Encoder_TestSetEdges(snap, last_edge, last_edge, tick);
        assert(Encoder_SpeedUpdate(now_us, &sample) == ENCODER_SPEED_READY);
    }
    assert(sample.filtered_rpm_1 == 0.0f);
}

static void test_direction_reversal_resets_filtered_speed(void)
{
    const EncoderSpeedConfig cfg = {
        .counts_per_rev_1 = 1768.0f,
        .counts_per_rev_2 = 1768.0f,
        .filter_time_us = ENCODER_SPEED_FILTER_DEFAULT_US,
    };
    uint32_t tick = 400000000U;
    uint32_t now_us = 0U;
    EncoderSnapshot snap = {0, 0, 0, 0};
    Encoder_TestSetEdges(snap, tick, tick, tick);
    assert(Encoder_SpeedInit(&cfg, now_us));

    EncoderSpeedSample sample = {0};
    for (unsigned i = 0U; i < 10U; ++i) {
        now_us += 10000U;
        snap.count_1 += 18;
        tick -= 10000U * TICKS_PER_US;
        Encoder_TestSetEdges(snap, tick, tick, tick);
        assert(Encoder_SpeedUpdate(now_us, &sample) == ENCODER_SPEED_READY);
    }
    assert(sample.filtered_rpm_1 > 50.0f);

    now_us += 10000U;
    snap.count_1 -= 10;
    tick -= 10000U * TICKS_PER_US;
    Encoder_TestSetEdges(snap, tick, tick, tick);
    assert(Encoder_SpeedUpdate(now_us, &sample) == ENCODER_SPEED_READY);
    assert(sample.filtered_rpm_1 < 0.0f);
}

int main(void)
{
    test_steady_mt_speed_accuracy();
    test_backlash_spike_clamped_by_edge_age();
    test_zero_edge_decay_and_stop_timeout();
    test_direction_reversal_resets_filtered_speed();
    puts("encoder host tests passed");
    return 0;
}
#endif
