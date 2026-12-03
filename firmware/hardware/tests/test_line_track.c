#ifdef LINE_TRACK_HOST_TEST
#include "../line_track.h"

#include <assert.h>
#include <math.h>
#include <stdio.h>

static LineTrackState make_track_with_adaptive(float kp, float kd, float limit,
                                               uint32_t lost_ms, bool adaptive)
{
    LineTrackState state;
    const LineTrackConfig config = {
        .kp_rpm_per_unit = kp,
        .kd_rpm_s_per_unit = kd,
        .max_diff_rpm = limit,
        .speed_cms = 30.0f,
        .lost_timeout_ms = lost_ms,
        .adaptive = adaptive,
    };
    assert(LineTrack_Init(&state, &config));
    return state;
}

static LineTrackState make_track(float kp, float kd, float limit, uint32_t lost_ms)
{
    return make_track_with_adaptive(kp, kd, limit, lost_ms, false);
}

static LineTrackResult update(LineTrackState *state, uint8_t bits, bool active_high)
{
    LineTrackResult result;
    assert(LineTrack_Update(state, bits, active_high, 0.01f, &result));
    return result;
}

static void test_active_high_low_weighted_position(void)
{
    LineTrackState high = make_track(1.0f, 0.0f, 100.0f, 600U);
    LineTrackResult result = update(&high, 0x05U, true);
    assert(result.active_mask == 0x05U && result.active_count == 2U);
    assert(result.position_valid && fabsf(result.position + 2.5f) < 0.001f);

    LineTrackState low = make_track(1.0f, 0.0f, 100.0f, 600U);
    result = update(&low, 0xFAU, false);
    assert(result.active_mask == 0x05U && result.active_count == 2U);
    assert(result.position_valid && fabsf(result.position + 2.5f) < 0.001f);

    result = update(&high, 0x80U, true);
    assert(result.active_count == 1U && fabsf(result.position - 3.5f) < 0.001f);
    assert(result.diff_rpm > 0.0f);
    result = update(&low, 0x7FU, false);
    assert(result.active_count == 1U && fabsf(result.position - 3.5f) < 0.001f);
    assert(result.diff_rpm > 0.0f);
}

static void test_lost_line_memory_timeout_and_reacquire(void)
{
    LineTrackState state = make_track(1.0f, 1.0f, 100.0f, 100U);
    LineTrackResult result = update(&state, 0x40U, true);
    assert(result.position > 0.0f);
    result = update(&state, 0U, true);
    assert(result.active_count == 0U && result.diff_rpm > 0.0f && result.lost_ms == 10U);
    for (unsigned i = 0U; i < 8U; ++i) result = update(&state, 0U, true);
    assert(!result.lost_timeout && result.diff_rpm > 0.0f);
    result = update(&state, 0U, true);
    assert(result.lost_timeout && result.lost_ms == 100U);

    result = update(&state, 0x10U, true);
    assert(result.lost_ms == 0U && result.active_count == 1U);
    assert(fabsf(result.diff_rpm - 0.5f) < 0.001f);
}

static void test_junction_debounce_straight_and_single_count(void)
{
    LineTrackState state = make_track(5.0f, 1.0f, 40.0f, 500U);
    LineTrackResult result = update(&state, 0x18U, true);
    result = update(&state, 0x3FU, true);
    assert(result.active_count == 6U && result.junction_count == 0U);
    assert(fabsf(result.diff_rpm) < 0.001f);
    result = update(&state, 0x3FU, true);
    assert(result.junction_count == 0U);
    result = update(&state, 0x3FU, true);
    assert(result.in_junction && result.junction_count == 1U);
    for (unsigned i = 0U; i < 20U; ++i) result = update(&state, 0x3FU, true);
    assert(result.junction_count == 1U && fabsf(result.diff_rpm) < 0.001f);

    for (unsigned i = 0U; i < 4U; ++i) {
        result = update(&state, 0x3CU, true);
        assert(result.in_junction);
    }
    result = update(&state, 0x3CU, true);
    assert(!result.in_junction && result.junction_count == 1U);
}

static void test_starting_on_stripe_and_five_sensor_exit_bridge(void)
{
    LineTrackState state = make_track(4.0f, 0.0f, 40.0f, 600U);
    LineTrackResult result = update(&state, 0x3FU, true);
    assert(result.in_junction && result.junction_count == 0U);
    result = update(&state, 0x3FU, true);
    assert(result.in_junction && result.junction_count == 0U);

    for (unsigned i = 0U; i < 4U; ++i) result = update(&state, 0x0FU, true);
    assert(result.in_junction);
    result = update(&state, 0x1FU, true);
    assert(result.in_junction && result.active_count == 5U);
    assert(fabsf(result.diff_rpm) > 0.1f);
    result = update(&state, 0x0FU, true);
    assert(!result.in_junction);

    for (unsigned i = 0U; i < 3U; ++i) result = update(&state, 0x3FU, true);
    assert(result.in_junction && result.junction_count == 1U);
}

static void test_eight_active_channels_times_out(void)
{
    LineTrackState state = make_track(4.0f, 0.0f, 40.0f, 1200U);
    LineTrackResult result;
    for (unsigned i = 0U; i < 49U; ++i) {
        result = update(&state, 0xFFU, true);
        assert(!result.lost_timeout);
    }
    result = update(&state, 0xFFU, true);
    assert(result.active_count == 8U && result.lost_timeout);
}

static void test_adaptive_gain_and_speed_scale(void)
{
    LineTrackState adaptive = make_track_with_adaptive(4.0f, 0.0f, 100.0f, 600U, true);
    LineTrackResult result = update(&adaptive, 0x80U, true);
    assert(result.position == 3.5f && fabsf(result.speed_scale - 0.75f) < 0.001f);
    assert(fabsf(result.diff_rpm - 19.7176f) < 0.01f);
    result = update(&adaptive, 0x01U, true);
    assert(result.position == -3.5f && fabsf(result.speed_scale - 0.75f) < 0.001f);
    assert(fabsf(result.diff_rpm + 17.3656f) < 0.02f);
    result = update(&adaptive, 0x18U, true);
    assert(fabsf(result.position) < 0.001f && fabsf(result.speed_scale - 1.0f) < 0.001f);
    result = update(&adaptive, 0x3FU, true);
    assert(result.active_count == 6U && fabsf(result.speed_scale - 0.85f) < 0.001f);
    result = update(&adaptive, 0U, true);
    assert(result.active_count == 0U && fabsf(result.speed_scale - 0.50f) < 0.001f);

    LineTrackState fixed = make_track(4.0f, 0.0f, 100.0f, 600U);
    result = update(&fixed, 0x80U, true);
    assert(fabsf(result.diff_rpm - 14.0f) < 0.001f);
    assert(fabsf(result.speed_scale - 1.0f) < 0.001f);
    result = update(&fixed, 0U, true);
    assert(fabsf(result.speed_scale - 0.50f) < 0.001f);
}

static void test_adaptive_speed_scheduling_and_gain_bounds(void)
{
    LineTrackState slow = make_track_with_adaptive(4.0f, 0.0f, 100.0f, 600U, true);
    slow.config.speed_cms = 8.0f;
    LineTrackResult result = update(&slow, 0x01U, true);
    assert(fabsf(result.speed_scale - 0.75f) < 0.001f);
    assert(fabsf(result.diff_rpm + 12.81644f) < 0.02f);

    for (unsigned i = 0U; i < 80U; ++i) {
        result = update(&slow, (i & 1U) ? 0x01U : 0x80U, true);
        assert(slow.adaptive_gain >= 0.65f && slow.adaptive_gain <= 1.35f);
    }

    LineTrackState invalid = make_track_with_adaptive(4.0f, 0.0f, 100.0f, 600U, true);
    invalid.config.speed_cms = 2.0f;
    LineTrackState rejected;
    const LineTrackConfig config = invalid.config;
    assert(!LineTrack_Init(&rejected, &config));
}

int main(void)
{
    test_active_high_low_weighted_position();
    test_lost_line_memory_timeout_and_reacquire();
    test_junction_debounce_straight_and_single_count();
    test_starting_on_stripe_and_five_sensor_exit_bridge();
    test_eight_active_channels_times_out();
    test_adaptive_gain_and_speed_scale();
    test_adaptive_speed_scheduling_and_gain_bounds();
    puts("line track host tests passed");
    return 0;
}
#endif
