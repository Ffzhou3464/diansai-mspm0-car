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
    assert(result.position == 3.5f && fabsf(result.speed_scale - 0.97778f) < 0.002f);
    assert(result.speed_scale >= 0.80f && result.speed_scale <= 1.0f);
    assert(adaptive.adaptive_gain >= 0.75f && adaptive.adaptive_gain <= 1.25f);
    assert(fabsf(result.diff_rpm - 14.1275f) < 0.05f);
    result = update(&adaptive, 0x01U, true);
    assert(result.position == -3.5f && fabsf(result.speed_scale - 0.95802f) < 0.002f);
    assert(adaptive.adaptive_gain >= 0.75f && adaptive.adaptive_gain <= 1.25f);
    assert(result.diff_rpm < 0.0f);
    result = update(&adaptive, 0x18U, true);
    assert(fabsf(result.position) < 0.001f && result.speed_scale > 0.95f && result.speed_scale <= 1.0f);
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
    assert(result.speed_scale >= 0.80f && result.speed_scale <= 1.0f);
    assert(fabsf(result.speed_scale - 0.97778f) < 0.002f);
    assert(fabsf(result.diff_rpm + 9.1829f) < 0.05f);

    for (unsigned i = 0U; i < 80U; ++i) {
        result = update(&slow, (i & 1U) ? 0x01U : 0x80U, true);
        assert(slow.adaptive_gain >= 0.75f && slow.adaptive_gain <= 1.25f);
        assert(result.speed_scale >= 0.80f && result.speed_scale <= 1.0f);
    }

    LineTrackState invalid = make_track_with_adaptive(4.0f, 0.0f, 100.0f, 600U, true);
    invalid.config.speed_cms = 2.0f;
    LineTrackState rejected;
    const LineTrackConfig config = invalid.config;
    assert(!LineTrack_Init(&rejected, &config));
}


static void test_reacquisition_is_not_an_oscillation(void)
{
    const uint8_t gaps[] = {0x00U, 0x3FU};
    for (unsigned i = 0; i < sizeof gaps / sizeof gaps[0]; ++i) {
        LineTrackState state = make_track_with_adaptive(4.0f, 1.0f, 100.0f, 600U, true);
        update(&state, 0x80U, true);
        update(&state, gaps[i], true);
        update(&state, 0x01U, true);
        assert(state.oscillation_level == 0.0f && state.filtered_d_pos == 0.0f);
        update(&state, 0x80U, true);
        assert(state.oscillation_level > 0.0f);
    }
}

static void test_gyro_damping_reduces_diff(void)
{
    LineTrackConfig cfg = {
        .kp_rpm_per_unit = 12.0f,
        .kd_rpm_s_per_unit = 1.0f,
        .max_diff_rpm = 60.0f,
        .speed_cms = 25.0f,
        .lost_timeout_ms = 500U,
        .adaptive = true,
    };
    LineTrackState st_no_gyro, st_with_gyro;
    LineTrackResult r_no, r_yes;
    assert(LineTrack_Init(&st_no_gyro, &cfg));
    assert(LineTrack_Init(&st_with_gyro, &cfg));
    assert(LineTrack_UpdateWithGyro(&st_no_gyro, 0x40U, true, 0.01f, 0.0f, false, &r_no));
    assert(LineTrack_UpdateWithGyro(&st_with_gyro, 0x40U, true, 0.01f, 80.0f, true, &r_yes));
    assert(r_yes.diff_rpm < r_no.diff_rpm);
}

static void test_junction_gyro_rate_damping(void)
{
    LineTrackConfig cfg = {
        .kp_rpm_per_unit = 12.0f, .kd_rpm_s_per_unit = 1.0f, .max_diff_rpm = 60.0f,
        .speed_cms = 25.0f, .lost_timeout_ms = 500U, .adaptive = false,
    };
    LineTrackState st;
    LineTrackResult r;
    assert(LineTrack_Init(&st, &cfg));
    /* 路口（算 6 个点亮）无线位置：没有 IMU 时差速为 0，有 IMU 时按角速度反向阻尼。 */
    assert(LineTrack_UpdateWithGyro(&st, 0x3FU, true, 0.01f, 50.0f, false, &r));
    assert(r.active_count == 6U && fabsf(r.diff_rpm) < 0.001f);
    assert(LineTrack_UpdateWithGyro(&st, 0x3FU, true, 0.01f, 50.0f, true, &r));
    assert(fabsf(r.diff_rpm + LineTrack_GetGyroKd() * 50.0f) < 0.001f);
    assert(LineTrack_UpdateWithGyro(&st, 0x3FU, true, 0.01f, -50.0f, true, &r));
    assert(fabsf(r.diff_rpm - LineTrack_GetGyroKd() * 50.0f) < 0.001f);
}

static void test_stable_curve_adaptive_gain_and_smooth_speed_scale(void)
{
    LineTrackState state = make_track_with_adaptive(4.0f, 0.0f, 100.0f, 600U, true);
    LineTrackResult prev = update(&state, 0x18U, true);
    for (unsigned i = 0U; i < 60U; ++i) {
        LineTrackResult curr = update(&state, 0x80U, true);
        if (i >= 2U) {
            /* 持续同侧偏置进入稳定弯道后，speed_scale 每次变化平滑无大阶跃。 */
            assert(fabsf(curr.speed_scale - prev.speed_scale) <= 0.02f);
        }
        prev = curr;
    }
    assert(state.curve_bias_s > 0.15f);
    assert(state.adaptive_gain > 1.20f && state.adaptive_gain <= 1.25f);
    assert(state.smooth_abs_err > 0.99f && prev.speed_scale >= 0.80f && prev.speed_scale < 0.81f);
}

static void test_adaptive_smooth_envelope_under_adjacent_jitter(void)
{
    LineTrackState adaptive = make_track_with_adaptive(4.0f, 0.0f, 100.0f, 600U, true);
    LineTrackState fixed = make_track(4.0f, 0.0f, 100.0f, 600U);
    LineTrackResult prev = update(&adaptive, 0x20U, true);
    for (unsigned i = 0U; i < 40U; ++i) {
        const uint8_t mask = (i & 1U) ? 0x40U : 0x20U;
        LineTrackResult curr = update(&adaptive, mask, true);
        assert(curr.speed_scale >= 0.80f && curr.speed_scale <= 1.0f);
        assert(fabsf(curr.speed_scale - prev.speed_scale) <= 0.015f);
        assert(adaptive.adaptive_gain >= 0.75f && adaptive.adaptive_gain <= 1.25f);
        prev = curr;

        LineTrackResult f = update(&fixed, mask, true);
        assert(fabsf(f.speed_scale - 1.0f) < 0.001f);
        assert(fabsf(f.diff_rpm - 4.0f * f.position) < 0.001f);
    }
    const float peak_err = adaptive.smooth_abs_err;
    /* 回中释放慢于入弯上升（tau_fall=250ms > tau_rise=80ms）。 */
    LineTrackResult rel = update(&adaptive, 0x18U, true);
    assert(adaptive.smooth_abs_err < peak_err && adaptive.smooth_abs_err > peak_err * 0.90f);
    assert(rel.speed_scale > prev.speed_scale && rel.speed_scale < 1.0f);
}

static void test_l_corner_detection_and_junction_isolation(void)
{
    /* 右半排 >=3 路且最左两路全灭，连续 >=15ms 输出右直角 (+1)。 */
    LineTrackState right_st = make_track(4.0f, 0.0f, 100.0f, 600U);
    LineTrackResult r = update(&right_st, 0x70U, true);
    assert(r.corner_dir == 0);
    r = update(&right_st, 0x70U, true);
    assert(r.corner_dir == 1);

    /* 左半排 >=3 路且最右两路全灭，连续 >=15ms 输出左直角 (-1)。 */
    LineTrackState left_st = make_track(4.0f, 0.0f, 100.0f, 600U);
    r = update(&left_st, 0x0EU, true);
    assert(r.corner_dir == 0);
    r = update(&left_st, 0x0EU, true);
    assert(r.corner_dir == -1);

    /* >=6 路十字路口不得误报为直角。 */
    LineTrackState cross_st = make_track(4.0f, 0.0f, 100.0f, 600U);
    for (unsigned i = 0U; i < 5U; ++i) {
        r = update(&cross_st, 0x3FU, true);
        assert(r.corner_dir == 0);
    }
}

static void test_adaptive_flicker_attenuation_and_center_crossing_oscillation(void)
{
    LineTrackState adaptive = make_track_with_adaptive(4.0f, 1.0f, 100.0f, 600U, true);
    LineTrackState fixed = make_track(4.0f, 1.0f, 100.0f, 600U);
    float adapt_min = 1e9f, adapt_max = -1e9f;
    float fixed_min = 1e9f, fixed_max = -1e9f;
    for (unsigned i = 0U; i < 20U; ++i) {
        const uint8_t mask = (i & 1U) ? 0x10U : 0x18U;
        LineTrackResult ra = update(&adaptive, mask, true);
        LineTrackResult rf = update(&fixed, mask, true);
        if (i >= 10U) {
            if (ra.diff_rpm < adapt_min) adapt_min = ra.diff_rpm;
            if (ra.diff_rpm > adapt_max) adapt_max = ra.diff_rpm;
            if (rf.diff_rpm < fixed_min) fixed_min = rf.diff_rpm;
            if (rf.diff_rpm > fixed_max) fixed_max = rf.diff_rpm;
        }
    }
    assert((adapt_max - adapt_min) < 0.5f * (fixed_max - fixed_min));

    /* Weaving across 0x18 (0.0) briefly must still trigger oscillation detection. */
    LineTrackState weave = make_track_with_adaptive(4.0f, 1.0f, 100.0f, 600U, true);
    (void)update(&weave, 0x08U, true);
    (void)update(&weave, 0x18U, true);
    (void)update(&weave, 0x18U, true);
    (void)update(&weave, 0x10U, true);
    assert(weave.oscillation_level > 0.0f && weave.adaptive_gain < 1.0f);

    /* Oscillation boosts gyro rate damping effectiveness. */
    LineTrackState calm = make_track_with_adaptive(4.0f, 1.0f, 100.0f, 600U, true);
    (void)update(&calm, 0x10U, true);
    LineTrackResult r_osc_no_g, r_osc_g, r_calm_no_g, r_calm_g;
    LineTrackState weave_no_g = weave;
    LineTrackState calm_no_g = calm;
    assert(LineTrack_UpdateWithGyro(&weave_no_g, 0x40U, true, 0.01f, 0.0f, false, &r_osc_no_g));
    assert(LineTrack_UpdateWithGyro(&weave, 0x40U, true, 0.01f, 80.0f, true, &r_osc_g));
    assert(LineTrack_UpdateWithGyro(&calm_no_g, 0x40U, true, 0.01f, 0.0f, false, &r_calm_no_g));
    assert(LineTrack_UpdateWithGyro(&calm, 0x40U, true, 0.01f, 80.0f, true, &r_calm_g));
    assert((r_osc_no_g.diff_rpm - r_osc_g.diff_rpm) >
           (r_calm_no_g.diff_rpm - r_calm_g.diff_rpm) + 0.5f);

    /* Lost line applies gyro rate damping when IMU is valid. */
    LineTrackState lost_no_g = make_track(4.0f, 0.0f, 100.0f, 600U);
    LineTrackState lost_g = make_track(4.0f, 0.0f, 100.0f, 600U);
    (void)update(&lost_no_g, 0x40U, true);
    (void)update(&lost_g, 0x40U, true);
    LineTrackResult rl0, rl1;
    assert(LineTrack_UpdateWithGyro(&lost_no_g, 0U, true, 0.01f, 50.0f, false, &rl0));
    assert(LineTrack_UpdateWithGyro(&lost_g, 0U, true, 0.01f, 50.0f, true, &rl1));
    assert(rl1.diff_rpm < rl0.diff_rpm - 2.0f);
}

static void test_cluster_outlier_rejection_curve_trim_and_gyro_washout(void)
{
    /* Nearest contiguous cluster rejects an isolated edge speck. */
    LineTrackState cluster = make_track_with_adaptive(4.0f, 0.0f, 100.0f, 600U, true);
    (void)update(&cluster, 0x18U, true);
    (void)update(&cluster, 0x18U, true);
    LineTrackResult rc = update(&cluster, 0x98U, true);
    assert(rc.active_count == 3U && fabsf(rc.position) < 0.01f);

    /* Bounded curve feedforward builds on sustained bend and dumps on sign flip. */
    LineTrackState curve = make_track_with_adaptive(4.0f, 0.0f, 100.0f, 600U, true);
    for (unsigned i = 0U; i < 40U; ++i) {
        (void)update(&curve, 0x40U, true);
    }
    assert(curve.curve_trim_rpm > 1.0f && curve.curve_trim_rpm <= 14.0f);
    for (unsigned i = 0U; i < 10U; ++i) {
        (void)update(&curve, 0x02U, true);
    }
    assert(curve.curve_trim_rpm < 0.5f);

    /* Gyro washout removes steady curve drag while preserving spike damping. */
    LineTrackState wash = make_track_with_adaptive(4.0f, 0.0f, 100.0f, 600U, true);
    LineTrackResult rw = {0};
    for (unsigned i = 0U; i < 60U; ++i) {
        assert(LineTrack_UpdateWithGyro(&wash, 0x40U, true, 0.01f, 60.0f, true, &rw));
    }
    assert(wash.smooth_gz_dps > 40.0f);
    LineTrackState wash_no_g = wash;
    LineTrackState wash_spike = wash;
    LineTrackResult r_no_g, r_steady, r_spike;
    assert(LineTrack_UpdateWithGyro(&wash_no_g, 0x40U, true, 0.01f, 0.0f, false, &r_no_g));
    assert(LineTrack_UpdateWithGyro(&wash, 0x40U, true, 0.01f, 60.0f, true, &r_steady));
    assert(LineTrack_UpdateWithGyro(&wash_spike, 0x40U, true, 0.01f, 110.0f, true, &r_spike));
    assert((r_no_g.diff_rpm - r_steady.diff_rpm) < LineTrack_GetGyroKd() * 60.0f - 1.0f);
    assert((r_steady.diff_rpm - r_spike.diff_rpm) >= 2.5f);
}

static void test_straight_curve_segment_state_machine(void)
{
    LineTrackState st = make_track_with_adaptive(4.0f, 0.0f, 100.0f, 600U, true);
    LineTrackResult r = {0};
    /* 1. Initial straight, centered flicker and high-frequency weaving stay STRAIGHT. */
    assert(LineTrack_UpdateWithGyro(&st, 0x18U, true, 0.01f, 0.0f, false, &r));
    assert(r.segment == LINE_TRACK_SEG_STRAIGHT && r.curve_count == 0U);
    for (unsigned i = 0U; i < 20U; ++i) {
        assert(LineTrack_UpdateWithGyro(&st, (i & 1U) ? 0x10U : 0x18U, true, 0.01f, 0.0f, false, &r));
        assert(r.segment == LINE_TRACK_SEG_STRAIGHT && r.curve_count == 0U);
    }
    LineTrackState weave = make_track_with_adaptive(4.0f, 0.0f, 100.0f, 600U, true);
    for (unsigned i = 0U; i < 20U; ++i) {
        assert(LineTrack_UpdateWithGyro(&weave, (i & 1U) ? 0x80U : 0x01U, true, 0.01f, 0.0f, false, &r));
        assert(r.segment == LINE_TRACK_SEG_STRAIGHT && r.curve_count == 0U);
    }

    /* 2. Grayscale-only sustained right bend: <80ms stays STRAIGHT, 80ms enters CURVE_RIGHT. */
    for (unsigned i = 0U; i < 7U; ++i) {
        assert(LineTrack_UpdateWithGyro(&st, 0x40U, true, 0.01f, 0.0f, false, &r));
        assert(r.segment == LINE_TRACK_SEG_STRAIGHT && r.curve_count == 0U);
    }
    assert(LineTrack_UpdateWithGyro(&st, 0x40U, true, 0.01f, 0.0f, false, &r));
    assert(r.segment == LINE_TRACK_SEG_CURVE_RIGHT && r.curve_count == 1U);

    /* 3. Hysteresis hold on exit to straight: filtered_pos drops <0.45 on tick 2, then 120ms exits. */
    for (unsigned i = 0U; i < 12U; ++i) {
        assert(LineTrack_UpdateWithGyro(&st, 0x18U, true, 0.01f, 0.0f, false, &r));
        assert(r.segment == LINE_TRACK_SEG_CURVE_RIGHT && r.curve_count == 1U);
    }
    assert(LineTrack_UpdateWithGyro(&st, 0x18U, true, 0.01f, 0.0f, false, &r));
    assert(r.segment == LINE_TRACK_SEG_STRAIGHT && r.curve_count == 1U);

    /* 4. IMU-fused circular arc while centered on line enters CURVE_LEFT and slows speed_scale. */
    for (unsigned i = 0U; i < 30U; ++i) {
        assert(LineTrack_UpdateWithGyro(&st, 0x18U, true, 0.01f, -45.0f, true, &r));
    }
    assert(r.segment == LINE_TRACK_SEG_CURVE_LEFT && r.curve_count == 2U);
    assert(r.speed_scale < 0.92f);

    /* 5. Direct S-bend reversal transitions CURVE_LEFT -> CURVE_RIGHT directly. */
    for (unsigned i = 0U; i < 30U; ++i) {
        assert(LineTrack_UpdateWithGyro(&st, 0x40U, true, 0.01f, 45.0f, true, &r));
    }
    assert(r.segment == LINE_TRACK_SEG_CURVE_RIGHT && r.curve_count == 3U);

    /* 6. Large dt_s is clamped to 0.10s so a single stall frame cannot skip 120ms exit debounce. */
    assert(LineTrack_UpdateWithGyro(&st, 0x18U, true, 0.50f, 0.0f, false, &r));
    assert(r.segment == LINE_TRACK_SEG_CURVE_RIGHT && r.curve_count == 3U);
    assert(LineTrack_UpdateWithGyro(&st, 0x18U, true, 0.50f, 0.0f, false, &r));
    assert(r.segment == LINE_TRACK_SEG_STRAIGHT && r.curve_count == 3U);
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
    test_gyro_damping_reduces_diff();
    test_junction_gyro_rate_damping();
    test_reacquisition_is_not_an_oscillation();
    test_stable_curve_adaptive_gain_and_smooth_speed_scale();
    test_adaptive_smooth_envelope_under_adjacent_jitter();
    test_l_corner_detection_and_junction_isolation();
    test_adaptive_flicker_attenuation_and_center_crossing_oscillation();
    test_cluster_outlier_rejection_curve_trim_and_gyro_washout();
    test_straight_curve_segment_state_machine();
    puts("line track host tests passed");
    return 0;
}
#endif
