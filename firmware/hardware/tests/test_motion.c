#ifdef MOTION_HOST_TEST
#include "../motion.h"

#include <assert.h>
#include <math.h>
#include <stdio.h>
#include <stdlib.h>

static MotorSpeedConfig config;
static MotorSpeedState motor_state;
static float target_a, target_b;
static float start_a, start_b;
static bool heading_hold_enabled = true;
static uint8_t test_gray_bits = 0x18U;
static bool test_gray_valid = true;
static bool expire_next_step;

bool Motor_SpeedReadState(uint32_t now_us, MotorSpeedState *state)
{
    (void)now_us;
    *state = motor_state;
    state->running = motor_state.running;
    state->feedback_ready = true;
    state->encoder_status = ENCODER_SPEED_READY;
    return true;
}

bool Motor_SpeedReadConfig(MotorSpeedConfig *result)
{
    *result = config;
    return true;
}

bool Motor_SpeedReadLatest(uint32_t now_us, MotorSpeedSample *sample)
{
    (void)now_us;
    (void)sample;
    return false;
}

bool Motor_SpeedSetTargets(float a, float b)
{
    target_a = a;
    target_b = b;
    motor_state.target_a_rpm = a;
    motor_state.target_b_rpm = b;
    return true;
}

bool Motor_SpeedStart(uint32_t now_us)
{
    (void)now_us;
    start_a = target_a;
    start_b = target_b;
    motor_state.running = true;
    motor_state.fault = MOTOR_SPEED_FAULT_NONE;
    return true;
}

bool Motor_SpeedStartNextStep(uint32_t now_us)
{
    if (expire_next_step) {
        motor_state.fault = MOTOR_SPEED_FAULT_HOST_TIMEOUT;
        return false;
    }
    return Motor_SpeedStart(now_us);
}

void Motor_SpeedStop(void)
{
    motor_state.running = false;
    heading_hold_enabled = true;
}

void Motor_SpeedSetHeadingHoldEnabled(bool enabled)
{
    heading_hold_enabled = enabled;
}
void Motor_SpeedSetSteerDiff(float diff_rpm) { target_a += diff_rpm; target_b -= diff_rpm; }


static void setup(void)
{
    config = (MotorSpeedConfig){
        .encoder = {.counts_per_rev_1 = 1000.0f, .counts_per_rev_2 = 1000.0f},
        .pid = {.rpm_limit = 160.0f},
        .heading_invert = false,
    };
    motor_state = (MotorSpeedState){.feedback_ready = true,
                                    .encoder_status = ENCODER_SPEED_READY};
    target_a = target_b = 0.0f;
    start_a = start_b = 0.0f;
    heading_hold_enabled = true;
    test_gray_bits = 0x18U;
    test_gray_valid = true;
    expire_next_step = false;
    Motion_Init();
}

static void sample(uint32_t time_us, int32_t delta_a, int32_t delta_b,
                   float yaw, float gz, uint32_t losses, bool imu_valid)
{
    MotorSpeedSample current = {
        .speed = {.time_us = time_us, .interval_us = 10000U,
                  .delta_1 = delta_a, .delta_2 = delta_b},
        .encoder_status = ENCODER_SPEED_READY,
        .running = motor_state.running,
        .fault = motor_state.fault,
    };
    Motion_OnSample(&current, yaw, gz, losses, imu_valid, test_gray_bits, test_gray_valid);
}

static void test_odometry_integrates_and_resets(void)
{
    setup();
    assert(Motion_ResetOdometry(0.0f, true));
    sample(10000U, 250, 250, 0.0f, 0.0f, 0U, true);
    MotionOdometry odometry;
    assert(Motion_ReadOdometry(&odometry));
    const float one_wheel_step = 250.0f * 3.14159265358979323846f * 65.0f / 1000.0f;
    assert(fabsf(odometry.dist_mm - one_wheel_step) < 0.01f);
    assert(fabsf(odometry.x_mm - one_wheel_step) < 0.01f);
    assert(fabsf(odometry.y_mm) < 0.01f);

    sample(20000U, 0, 0, 90.0f, 0.0f, 0U, true);
    sample(30000U, 250, 250, 90.0f, 0.0f, 0U, true);
    assert(Motion_ReadOdometry(&odometry));
    assert(fabsf(odometry.x_mm - one_wheel_step) < 0.02f);
    assert(fabsf(odometry.y_mm - one_wheel_step) < 0.02f);
    assert(Motion_ResetOdometry(90.0f, true));
    assert(Motion_ReadOdometry(&odometry));
    assert(odometry.x_mm == 0.0f && odometry.y_mm == 0.0f && odometry.dist_mm == 0.0f);
    assert(odometry.dist_a_mm == 0.0f && odometry.dist_b_mm == 0.0f);
    sample(40000U, 100, 100, 90.0f, 0.0f, 0U, false);
    assert(Motion_ReadOdometry(&odometry));
    assert(!odometry.heading_valid);
    assert(fabsf(odometry.dist_mm - 20.42035f) < 0.02f);
    assert(odometry.x_mm == 0.0f && odometry.y_mm == 0.0f);
    assert(Motion_ResetOdometry(NAN, true));
    assert(Motion_ReadOdometry(&odometry) && !odometry.heading_valid && isfinite(odometry.yaw_deg));
}

static void run_move(int32_t target)
{
    setup();
    assert(Motion_ResetOdometry(0.0f, true));
    assert(Motion_StartMove(target, 20U, 0U));
    assert(start_a == start_b && start_a != 0.0f);
    assert((target > 0 && start_a > 0.0f) || (target < 0 && start_a < 0.0f));
    uint32_t now = 10000U;
    const int32_t step = target > 0 ? 25 : -25;
    for (unsigned i = 0; i < 300U && Motion_IsRunning(); ++i, now += 10000U) {
        if (target_a == 0.0f) break;
        sample(now, step, step, 0.0f, 0.0f, 0U, true);
        if (target_a == 0.0f) { now += 10000U; break; }
    }
    assert(Motion_IsRunning());
    assert(target_a == 0.0f && target_b == 0.0f);
    for (unsigned i = 0; i < 18U && Motion_IsRunning(); ++i, now += 10000U) {
        sample(now, 0, 0, 0.0f, 0.0f, 0U, true);
    }
    MotionTaskInfo task;
    assert(Motion_ReadTask(&task));
    assert(task.state == MOTION_STATE_DONE);
    assert(task.error != 0 && abs(task.error) < 8);
    assert(abs(task.progress + task.error - task.target) <= 1);
    assert(!motor_state.running && target_a == 0.0f && target_b == 0.0f);
}

static void test_move_forward_reverse_auto_stop(void)
{
    run_move(1000);
    run_move(-1000);
}

static void test_move_settle_hysteresis_and_low_speed_nudge(void)
{
    setup();
    assert(Motion_ResetOdometry(0.0f, true));
    assert(Motion_StartMove(200, 20U, 0U));
    sample(10000U, 941, 941, 0.0f, 0.0f, 0U, true);
    const float expected_min_rpm = 5.0f * 60.0f /
        (3.14159265358979323846f * 6.5f);
    assert(fabsf(target_a - expected_min_rpm) < 0.05f);

    setup();
    assert(Motion_ResetOdometry(0.0f, true));
    assert(Motion_StartMove(200, 20U, 0U));
    uint32_t now = 10000U;
    for (unsigned i = 0; i < 100U && target_a != 0.0f; ++i, now += 10000U)
        sample(now, 25, 25, 0.0f, 0.0f, 0U, true);
    assert(target_a == 0.0f && Motion_IsRunning());
    for (unsigned i = 0; i < 3U; ++i, now += 10000U) {
        sample(now, 20, 20, 0.0f, 0.0f, 0U, true);
        assert(target_a == 0.0f);
    }
    sample(now, 20, 20, 0.0f, 0.0f, 0U, true);
    assert(target_a < 0.0f && target_b < 0.0f);
}

static void run_turn(bool invert, int32_t target_cdeg)
{
    setup();
    config.heading_invert = invert;
    assert(Motion_StartTurn(target_cdeg, 60U, 0U, 0.0f, 4U, true));
    assert(start_a == -start_b && start_a != 0.0f);
    const int expected_a_sign = (target_cdeg > 0 ? 1 : -1) * (invert ? 1 : -1);
    assert((start_a > 0.0f ? 1 : -1) == expected_a_sign);
    const float target_deg = (float)target_cdeg / 100.0f;
    uint32_t now = 10000U;
    for (int step = 1; step <= 9; ++step, now += 10000U) {
        sample(now, 0, 0, target_deg * (float)step / 9.0f, 1.0f, 4U, true);
    }
    const float stopped_yaw = target_deg - (target_cdeg > 0 ? 0.75f : -0.75f);
    for (unsigned i = 0; i < 16U && Motion_IsRunning(); ++i, now += 10000U) {
        sample(now, 0, 0, stopped_yaw, 0.0f, 4U, true);
    }
    MotionTaskInfo task;
    assert(Motion_ReadTask(&task));
    assert(task.state == MOTION_STATE_DONE);
    assert(abs(task.error) >= 70 && abs(task.error) <= 80);
    assert(abs(task.progress + task.error - task.target) <= 1);
    assert(!motor_state.running && target_a == 0.0f && target_b == 0.0f);
}

static void test_turn_four_sign_combinations(void)
{
    run_turn(false, 9000);
    run_turn(false, -9000);
    run_turn(true, 9000);
    run_turn(true, -9000);
}

static void test_turn_rejects_unavailable_imu_and_aborts_on_loss(void)
{
    setup();
    assert(!Motion_StartTurn(9000, 60U, 0U, 0.0f, 0U, false));
    assert(Motion_StartTurn(9000, 60U, 0U, 0.0f, 2U, true));
    sample(10000U, 0, 0, 1.0f, 0.0f, 3U, true);
    MotionTaskInfo task;
    assert(Motion_ReadTask(&task));
    assert(task.state == MOTION_STATE_FAILED && task.reason == MOTION_REASON_IMU_UNAVAILABLE);
    assert(!motor_state.running && target_a == 0.0f && target_b == 0.0f);
}

static void test_turn_damping_is_not_overridden_by_creep(void)
{
    setup();
    assert(Motion_StartTurn(9000, 60U, 0U, 0.0f, 0U, true));
    sample(10000U, 0, 0, 88.0f, 20.0f, 0U, true);
    /* The square-root envelope is damped by gyro speed and slew-limited by 240 RPM/s. */
    assert(fabsf(target_a) <= 2.41f);
    assert(fabsf(target_a + target_b) < 0.001f);
}

static void test_turn_overshoot_adaptation_friction_and_hysteresis(void)
{
    setup();
    assert(Motion_StartTurn(9000, 150U, 0U, 0.0f, 0U, true));
    sample(10000U, 0, 0, 92.0f, 0.0f, 0U, true);
    assert(fabsf(fabsf(target_a) - 2.4f) < 0.04f);

    setup();
    assert(Motion_StartTurn(1000, 60U, 0U, 0.0f, 0U, true));
    uint32_t now = 10000U;
    for (unsigned i = 0; i < 200U; ++i, now += 10000U)
        sample(now, 0, 0, 8.4f, 0.0f, 0U, true);
    assert(fabsf(fabsf(target_a) - 10.0f) < 0.02f);
    sample(now, 0, 0, 8.4f, 10.0f, 0U, true);
    assert(fabsf(fabsf(target_a) - 7.6f) < 0.04f);

    sample(now + 10000U, 0, 0, 8.6f, 0.0f, 0U, true);
    assert(target_a == 0.0f && Motion_IsRunning());
    sample(now + 20000U, 0, 0, 8.0f, 0.0f, 0U, true);
    assert(target_a == 0.0f && Motion_IsRunning());
    sample(now + 30000U, 0, 0, 7.3f, 0.0f, 0U, true);
    assert(target_a != 0.0f && Motion_IsRunning());
}

static void test_stop_and_timeout(void)
{
    setup();
    assert(Motion_StartMove(1000, 20U, 0U));
    Motion_Abort(MOTION_REASON_STOPPED);
    MotionTaskInfo task;
    assert(Motion_ReadTask(&task));
    assert(task.state == MOTION_STATE_ABORTED && task.reason == MOTION_REASON_STOPPED);
    assert(!motor_state.running && target_a == 0.0f && target_b == 0.0f);

    setup();
    assert(Motion_StartMove(1000, 20U, 0U));
    sample(20000000U, 0, 0, 0.0f, 0.0f, 0U, true);
    assert(Motion_ReadTask(&task));
    assert(task.state == MOTION_STATE_FAILED && task.reason == MOTION_REASON_TIMEOUT);
    assert(!motor_state.running && target_a == 0.0f && target_b == 0.0f);

    setup();
    assert(Motion_StartMove(1000, 20U, 0U));
    motor_state.running = false;
    motor_state.fault = MOTOR_SPEED_FAULT_ENCODER;
    Motion_Check(20000U, 0.0f, 0U, true);
    assert(Motion_ReadTask(&task));
    assert(task.state == MOTION_STATE_FAILED && task.reason == MOTION_REASON_ENCODER_FAULT);
}

static void test_move_limit_and_fault_while_settling(void)
{
    setup();
    config.pid.rpm_limit = 20.0f;
    assert(Motion_StartMove(1000, 100U, 0U));
    assert(fabsf(start_a - 20.0f) < 0.001f);
    /* 20 RPM 下走 1 m 至少需 14.69 秒，不能按未限速的 1 m/s 计算超时。 */
    Motion_Check(6100000U, 0.0f, 0U, true);
    assert(Motion_IsRunning());
    Motion_Check(48000000U, 0.0f, 0U, true);
    MotionTaskInfo task;
    assert(Motion_ReadTask(&task) && task.reason == MOTION_REASON_TIMEOUT);

    setup();
    assert(Motion_StartMove(100, 20U, 0U));
    sample(10000U, 490, 490, 0.0f, 0.0f, 0U, true);
    assert(Motion_IsRunning() && target_a == 0.0f && target_b == 0.0f);
    motor_state.running = false;
    motor_state.fault = MOTOR_SPEED_FAULT_ENCODER;
    sample(160000U, 0, 0, 0.0f, 0.0f, 0U, true);
    assert(Motion_ReadTask(&task) && task.state == MOTION_STATE_FAILED &&
           task.reason == MOTION_REASON_ENCODER_FAULT);
}

static void test_turn_reacquires_after_settle_drift(void)
{
    setup();
    assert(Motion_StartTurn(9000, 60U, 0U, 0.0f, 0U, true));
    sample(10000U, 0, 0, 89.0f, 0.0f, 0U, true);
    for (uint32_t t = 20000U; t < 170000U; t += 10000U) {
        sample(t, 0, 0, 88.0f, 0.0f, 0U, true);
        assert(Motion_IsRunning() && target_a == 0.0f && target_b == 0.0f);
    }
    sample(170000U, 0, 0, 88.0f, 0.0f, 0U, true);
    assert(target_a < 0.0f && target_b > 0.0f);
    for (uint32_t t = 180000U; t <= 330000U; t += 10000U)
        sample(t, 0, 0, 89.5f, 0.0f, 0U, true);
    MotionTaskInfo task;
    assert(Motion_ReadTask(&task) && task.state == MOTION_STATE_DONE);
}

static void run_track_polarity(bool heading_invert, bool invert_steer)
{
    setup();
    config.heading_invert = heading_invert;
    Motion_SetGrayInput(0x18U, 0U, true);
    const uint32_t flags = 1U | (invert_steer ? 2U : 0U);
    assert(Motion_StartTrack(30U, 1000U, 0U, flags, 600U, 0U, 0U));
    assert(!heading_hold_enabled);
    assert(fabsf(start_a - start_b) < 0.001f);

    test_gray_bits = 0x80U;
    sample(10000U, 0, 0, 0.0f, 0.0f, 0U, false);
    const float wheel_difference = target_a - target_b;
    const bool flip = heading_invert ^ invert_steer;
    assert((wheel_difference > 0.0f) == !flip);
    assert(fabsf(wheel_difference) > 1.0f);

    Motion_Abort(MOTION_REASON_STOPPED);
    MotionTaskInfo task;
    assert(Motion_ReadTask(&task));
    assert(task.state == MOTION_STATE_ABORTED && task.reason == MOTION_REASON_STOPPED);
    assert(heading_hold_enabled && !motor_state.running);
    assert(target_a == 0.0f && target_b == 0.0f);
}

static void test_track_steering_and_heading_hold_gate(void)
{
    run_track_polarity(false, false);
    run_track_polarity(false, true);
    run_track_polarity(true, false);
    run_track_polarity(true, true);
}

static void test_track_lost_line_memory_and_timeout(void)
{
    setup();
    Motion_SetGrayInput(0x80U, 0U, true);
    assert(Motion_StartTrack(30U, 1000U, 0U, 1U, 100U, 0U, 0U));
    test_gray_bits = 0x80U;
    sample(10000U, 0, 0, 0.0f, 0.0f, 0U, false);
    const float remembered_difference = target_a - target_b;
    assert(remembered_difference > 0.0f);

    test_gray_bits = 0U;
    for (uint32_t now = 20000U; now <= 110000U && Motion_IsRunning(); now += 10000U)
        sample(now, 0, 0, 0.0f, 0.0f, 0U, false);
    MotionTaskInfo task;
    assert(Motion_ReadTask(&task));
    assert(task.state == MOTION_STATE_FAILED && task.reason == MOTION_REASON_LINE_LOST);
    assert(heading_hold_enabled && !motor_state.running);
    assert(target_a == 0.0f && target_b == 0.0f);
}

static void test_track_prioritizes_differential_and_slows_when_lost(void)
{
    setup();
    Motion_SetGrayInput(0x80U, 0U, true);
    assert(Motion_StartTrack(100U, 5000U, 0U, 1U, 600U, 0U, 0U));
    test_gray_bits = 0x80U;
    for (uint32_t t = 10000U; t <= 1000000U; t += 10000U)
        sample(t, 0, 0, 0.0f, 0.0f, 0U, false);
    assert(fabsf((target_a - target_b) * 0.5f) > 50.0f);

    setup();
    Motion_SetGrayInput(0x10U, 0U, true);
    assert(Motion_StartTrack(100U, 400U, 0U, 1U, 600U, 0U, 0U));
    test_gray_bits = 0x10U;
    sample(10000U, 0, 0, 0.0f, 0.0f, 0U, false);
    const float online_diff = fabsf(target_a - target_b) * 0.5f;
    assert(online_diff <= 2.41f);
    test_gray_bits = 0U;
    sample(20000U, 0, 0, 0.0f, 0.0f, 0U, false);
    const float lost_diff = fabsf(target_a - target_b) * 0.5f;
    /* 丢线救回放宽至 480 RPM/s（每 10ms 最多 4.8 RPM）。 */
    assert(lost_diff - online_diff <= 4.81f && lost_diff > online_diff + 2.41f);
}

static void test_track_low_speed_flags_and_adaptive_scaling(void)
{
    setup();
    Motion_SetGrayInput(0x18U, 0U, true);
    assert(!Motion_StartTrack(2U, 400U, 0U, 4U, 600U, 0U, 0U));
    assert(!Motion_StartTrack(5U, 400U, 0U, 24U, 600U, 0U, 0U));
    assert(!Motion_StartTrack(5U, 400U, 0U, 32U, 600U, 0U, 0U));
    assert(Motion_StartTrack(5U, 400U, 0U, 8U, 600U, 0U, 0U));
    Motion_Abort(MOTION_REASON_STOPPED);
    assert(Motion_StartTrack(5U, 400U, 0U, 16U, 600U, 0U, 0U));
    Motion_Abort(MOTION_REASON_STOPPED);
    assert(Motion_StartTrack(5U, 400U, 0U, 7U, 600U, 0U, 0U));
    Motion_Abort(MOTION_REASON_STOPPED);

    setup();
    Motion_SetGrayInput(0x18U, 0U, true);
    assert(Motion_StartTrack(15U, 400U, 0U, 5U, 600U, 0U, 0U));
    test_gray_bits = 0x80U;
    for (uint32_t t = 10000U; t <= 400000U; t += 10000U)
        sample(t, 0, 0, 0.0f, 0.0f, 0U, false);
    const float base_rpm = 15.0f * 60.0f /
        (3.14159265358979323846f * 6.5f);
    const float avg_rpm = (target_a + target_b) * 0.5f;
    assert(avg_rpm >= base_rpm * 0.80f && avg_rpm <= base_rpm * 0.805f);
}

static void test_track_full_active_times_out_and_stops(void)
{
    setup();
    Motion_SetGrayInput(0x18U, 0U, true);
    assert(Motion_StartTrack(30U, 1000U, 100U, 1U, 1200U, 0U, 0U));
    test_gray_bits = 0xFFU;
    for (uint32_t now = 10000U; now <= 500000U && Motion_IsRunning(); now += 10000U)
        sample(now, 0, 0, 0.0f, 0.0f, 0U, false);
    MotionTaskInfo task;
    assert(Motion_ReadTask(&task));
    assert(task.state == MOTION_STATE_FAILED && task.reason == MOTION_REASON_LINE_LOST);
    assert(!motor_state.running && target_a == 0.0f && target_b == 0.0f);
}

static void test_track_junction_debounce_and_auto_stop(void)
{
    setup();
    Motion_SetGrayInput(0x18U, 0U, true);
    assert(Motion_StartTrack(30U, 1000U, 0U, 1U, 600U, 2U, 0U));
    uint32_t now = 10000U;
    test_gray_bits = 0x18U;
    sample(now, 0, 0, 0.0f, 0.0f, 0U, false);
    now += 10000U;
    test_gray_bits = 0x3FU;
    for (unsigned i = 0; i < 6U; ++i, now += 10000U)
        sample(now, 0, 0, 0.0f, 0.0f, 0U, false);
    MotionTrackInfo track;
    assert(Motion_ReadTrack(&track));
    assert(track.active_count == 6U && track.junction_count == 1U && track.in_junction);
    assert(fabsf(track.diff_rpm) < 0.001f);
    assert(fabsf(target_a - target_b) < 0.001f);
    assert(Motion_IsRunning());

    test_gray_bits = 0x3CU;
    for (unsigned i = 0; i < 5U; ++i, now += 10000U)
        sample(now, 0, 0, 0.0f, 0.0f, 0U, false);
    assert(Motion_ReadTrack(&track) && !track.in_junction);

    test_gray_bits = 0x3FU;
    for (unsigned i = 0; i < 3U && Motion_IsRunning(); ++i, now += 10000U)
        sample(now, 0, 0, 0.0f, 0.0f, 0U, false);
    MotionTaskInfo task;
    assert(Motion_ReadTask(&task));
    assert(task.state == MOTION_STATE_DONE && task.progress == 2 && task.error == 0);
    assert(heading_hold_enabled && !motor_state.running);
}

static void test_track_requires_fresh_gray(void)
{
    setup();
    assert(!Motion_StartTrack(30U, 1000U, 100U, 1U, 600U, 0U, 0U));
    Motion_SetGrayInput(0x18U, 0U, true);
    assert(!Motion_StartTrack(30U, 1000U, 100U, 1U, 600U, 0U, 50001U));
}

static void test_distance_braking_speed_units(void)
{
    setup();
    assert(Motion_StartMove(1000, 100U, 0U));
    sample(10000U, 4650, 4650, 0.0f, 0.0f, 0U, true);
    const float remaining_mm = 1000.0f - 4650.0f *
        (3.14159265358979323846f * 65.0f / 1000.0f);
    const float expected_cms = sqrtf(2.0f * 240.0f * remaining_mm) / 10.0f;
    const float actual_cms = target_a *
        (3.14159265358979323846f * 6.5f) / 60.0f;
    assert(fabsf(expected_cms - 15.55f) < 0.2f);
    assert(fabsf(actual_cms - expected_cms) < 0.2f);
}

static MotionSeqInfo sequence_info(void)
{
    MotionSeqInfo info;
    assert(Motion_ReadSeq(&info));
    return info;
}

static void test_sequence_queue_bounds_and_empty_start(void)
{
    setup();
    assert(!Motion_SeqStart(0U));
    MotionSeqStep wait = {.type = SEQ_STEP_WAIT, .duration_ms = 49U};
    assert(!Motion_SeqAddStep(&wait));
    wait.duration_ms = 50U;
    for (unsigned i = 0U; i < MOTION_SEQUENCE_MAX_STEPS; ++i)
        assert(Motion_SeqAddStep(&wait));
    assert(sequence_info().total_steps == MOTION_SEQUENCE_MAX_STEPS);
    assert(!Motion_SeqAddStep(&wait));
    assert(Motion_SeqClear());
    assert(sequence_info().state == MOTION_SEQ_IDLE && sequence_info().total_steps == 0U);
    assert(!Motion_SeqStart(0U));

    MotionSeqStep track = {.type = SEQ_STEP_TRACK, .track_speed_cms = 2U,
                           .track_kp_c = 100U, .track_flags = 4U,
                           .track_lost_ms = 600U};
    assert(!Motion_SeqAddStep(&track));
    track.track_speed_cms = 3U;
    track.track_flags = 24U;
    assert(!Motion_SeqAddStep(&track));
    track.track_flags = 32U;
    assert(!Motion_SeqAddStep(&track));
    track.track_flags = 8U;
    assert(Motion_SeqAddStep(&track));
    assert(Motion_SeqClear());
    track.track_flags = 7U;
    assert(Motion_SeqAddStep(&track));
    assert(Motion_SeqClear());
}

static void test_sequence_runs_move_wait_turn_and_track(void)
{
    setup();
    assert(Motion_ResetOdometry(0.0f, true));
    Motion_SetGrayInput(0x18U, 10000U, true);
    sample(10000U, 0, 0, 0.0f, 0.0f, 0U, true);

    const MotionSeqStep steps[] = {
        {.type = SEQ_STEP_MOVE, .distance_mm = 100, .speed_cms = 20U},
        {.type = SEQ_STEP_WAIT, .duration_ms = 100U},
        {.type = SEQ_STEP_TURN, .delta_cdeg = 9000, .max_rpm = 60U},
        {.type = SEQ_STEP_TRACK, .track_speed_cms = 30U, .track_kp_c = 1000U,
         .track_kd_c = 100U, .track_flags = 1U, .track_lost_ms = 600U,
         .stop_junctions = 1U},
    };
    for (unsigned i = 0U; i < sizeof steps / sizeof steps[0]; ++i)
        assert(Motion_SeqAddStep(&steps[i]));
    assert(Motion_SeqStart(10000U));
    assert(sequence_info().state == MOTION_SEQ_RUNNING &&
           sequence_info().current_step == 1U && sequence_info().step_mode == MOTION_MODE_DISTANCE);

    uint32_t now = 20000U;
    for (unsigned i = 0U; i < 300U && sequence_info().current_step == 1U; ++i, now += 10000U) {
        sample(now, target_a == 0.0f ? 0 : 25, target_b == 0.0f ? 0 : 25,
               0.0f, 0.0f, 0U, true);
    }
    for (unsigned i = 0U; i < 30U && sequence_info().current_step == 1U; ++i, now += 10000U)
        sample(now, 0, 0, 0.0f, 0.0f, 0U, true);
    assert(sequence_info().current_step == 2U && sequence_info().step_mode == MOTION_MODE_WAIT);
    MotionTaskInfo wait_task;
    assert(Motion_ReadTask(&wait_task) && wait_task.mode == MOTION_MODE_WAIT &&
           wait_task.state == MOTION_STATE_RUNNING);
    assert(motor_state.running && target_a == 0.0f && target_b == 0.0f);
    Motion_Check(now + 100000U, 0.0f, 0U, true);
    now += 100000U;
    assert(sequence_info().current_step == 3U && sequence_info().step_mode == MOTION_MODE_TURN);

    for (int step = 1; step <= 9 && sequence_info().current_step == 3U;
         ++step, now += 10000U)
        sample(now, 0, 0, 10.0f * (float)step, 1.0f, 0U, true);
    for (unsigned i = 0U; i < 20U && sequence_info().current_step == 3U;
         ++i, now += 10000U) {
        Motion_SetGrayInput(0x18U, now, true);
        sample(now, 0, 0, 89.25f, 0.0f, 0U, true);
    }
    assert(sequence_info().current_step == 4U && sequence_info().step_mode == MOTION_MODE_TRACK);

    test_gray_bits = 0x18U;
    sample(now += 10000U, 0, 0, 90.0f, 0.0f, 0U, true);
    test_gray_bits = 0x3FU;
    for (unsigned i = 0U; i < 6U && Motion_IsRunning(); ++i, now += 10000U)
        sample(now, 0, 0, 90.0f, 0.0f, 0U, true);
    const MotionSeqInfo done = sequence_info();
    assert(done.state == MOTION_SEQ_DONE && done.current_step == 4U &&
           done.total_steps == 4U && done.reason == MOTION_REASON_NONE);
    assert(!Motion_IsRunning() && !motor_state.running && heading_hold_enabled);
}

static void test_sequence_aborts_on_mid_step_imu_failure(void)
{
    setup();
    sample(10000U, 0, 0, 0.0f, 0.0f, 0U, true);
    const MotionSeqStep turn = {.type = SEQ_STEP_TURN, .delta_cdeg = 9000, .max_rpm = 60U};
    const MotionSeqStep wait = {.type = SEQ_STEP_WAIT, .duration_ms = 100U};
    assert(Motion_SeqAddStep(&turn) && Motion_SeqAddStep(&wait));
    assert(Motion_SeqStart(10000U));
    sample(20000U, 0, 0, 1.0f, 0.0f, 1U, true);
    const MotionSeqInfo failed = sequence_info();
    assert(failed.state == MOTION_SEQ_FAILED && failed.current_step == 1U &&
           failed.reason == MOTION_REASON_IMU_UNAVAILABLE);
    assert(!motor_state.running && target_a == 0.0f && target_b == 0.0f);
}

static void start_wait_then_turn(void)
{
    setup();
    sample(10000U, 0, 0, 5.0f, 0.0f, 0U, true);
    const MotionSeqStep wait = {.type = SEQ_STEP_WAIT, .duration_ms = 50U};
    const MotionSeqStep turn = {.type = SEQ_STEP_TURN, .delta_cdeg = 9000, .max_rpm = 60U};
    assert(Motion_SeqAddStep(&wait) && Motion_SeqAddStep(&turn));
    assert(Motion_SeqStart(10000U));
    Motion_Check(35000U, 5.0f, 0U, true);
    MotionTaskInfo task;
    assert(Motion_ReadTask(&task) && task.progress == 25 && task.error == 25);
}

static void test_wait_transition_faults_and_current_heading(void)
{
    start_wait_then_turn();
    motor_state.running = false;
    motor_state.fault = MOTOR_SPEED_FAULT_ENCODER;
    Motion_Check(60000U, 5.0f, 0U, true);
    MotionSeqInfo seq = sequence_info();
    assert(seq.state == MOTION_SEQ_FAILED && seq.current_step == 1U &&
           seq.reason == MOTION_REASON_ENCODER_FAULT && !motor_state.running);

    start_wait_then_turn();
    Motion_Check(60000U, 5.0f, 1U, false);
    seq = sequence_info();
    assert(seq.state == MOTION_SEQ_FAILED && seq.current_step == 2U &&
           seq.reason == MOTION_REASON_IMU_UNAVAILABLE && !motor_state.running);
    MotionTaskInfo task;
    assert(Motion_ReadTask(&task) && task.mode == MOTION_MODE_TURN && task.target == 9000 &&
           task.progress == 0 && task.error == 9000);

    start_wait_then_turn();
    expire_next_step = true;
    Motion_Check(60000U, 5.0f, 0U, true);
    seq = sequence_info();
    assert(seq.state == MOTION_SEQ_FAILED && seq.reason == MOTION_REASON_LINK_TIMEOUT);
    assert(!motor_state.running && target_a == 0.0f && target_b == 0.0f);

    start_wait_then_turn();
    Motion_Check(60000U, 12.0f, 1U, true);
    sample(70000U, 0, 0, 12.0f, 0.0f, 1U, true);
    assert(Motion_ReadTask(&task) && task.mode == MOTION_MODE_TURN &&
           task.state == MOTION_STATE_RUNNING && task.progress == 0 && task.error == 9000);
}

static void test_odometry_wrap_and_arc_chord(void)
{
    setup();
    assert(Motion_ResetOdometry(179.0f, true));
    /* 跨越 ±180°：从 +179° 转到 -179°（实际仅 +2°），不能跳变到 0°。 */
    sample(10000U, 100, 100, -179.0f, 0.0f, 0U, true);
    MotionOdometry odometry;
    assert(Motion_ReadOdometry(&odometry));
    const float ds = 100.0f * 3.14159265358979323846f * 65.0f / 1000.0f;
    assert(odometry.x_mm < -0.99f * ds);

    /* 90° 圆弧积分：弦长比 sin(pi/4)/(pi/4) ≈ 0.900316，方向 45°。 */
    setup();
    assert(Motion_ResetOdometry(0.0f, true));
    sample(10000U, 500, 500, 90.0f, 0.0f, 0U, true);
    assert(Motion_ReadOdometry(&odometry));
    const float arc = 500.0f * 3.14159265358979323846f * 65.0f / 1000.0f;
    const float expected_coord = arc * (sinf(0.25f * 3.14159265358979323846f) /
                                        (0.25f * 3.14159265358979323846f)) *
                                 cosf(0.25f * 3.14159265358979323846f);
    assert(fabsf(odometry.x_mm - expected_coord) < 0.05f);
    assert(fabsf(odometry.y_mm - expected_coord) < 0.05f);
}

static void test_move_ramp_stanley_cte_and_heading(void)
{
    setup();
    assert(Motion_ResetOdometry(0.0f, true));
    /* 7 字段等价接口：指定目标航向 0.00°。 */
    assert(Motion_StartMoveWithHeading(500, 40U, true, 0, 0U));
    assert(!heading_hold_enabled);
    const float start_avg = 0.5f * (start_a + start_b);
    const float max_rpm_40 = 40.0f * 600.0f / (3.14159265358979323846f * 65.0f);
    /* 起步斜坡应从低速平稳起步，远低于 40 cm/s 满速。 */
    assert(start_avg > 0.0f && start_avg < 0.5f * max_rpm_40);

    /* 模拟车体向右偏航+横移（+y 侧偏），Stanley 应产生 target_a > target_b 的右转回拉差速。 */
    sample(10000U, 10, 10, 5.0f, 0.0f, 0U, true);
    sample(20000U, 20, 20, 0.0f, 0.0f, 0U, true);
    MotionOdometry odometry;
    assert(Motion_ReadOdometry(&odometry) && odometry.y_mm > 0.1f);
    assert(target_a > target_b);

    /* 停止后自动恢复 Motor_SpeedSetHeadingHoldEnabled(true)。 */
    Motion_Abort(MOTION_REASON_STOPPED);
    assert(heading_hold_enabled);
}

static void test_track_runway_gap_straight_and_reacquire(void)
{
    setup();
    Motion_SetGrayInput(0x18U, 0U, true);
    assert(Motion_ResetOdometry(0.0f, true));
    /* flags = 1 (active_high) | 16 (TRACK_FLAG_RUNWAY_GAP) = 17 */
    assert(Motion_StartTrack(25U, 1000U, 0U, 17U, 600U, 0U, 0U));
    uint32_t now = 10000U;
    test_gray_bits = 0x18U;
    sample(now, 10, 10, 0.0f, 0.0f, 0U, true);
    now += 10000U;
    /* 全白丢线持续 120 ms，进入 IMU 空白直道模式而不断线报错。 */
    test_gray_bits = 0U;
    for (unsigned i = 0U; i < 15U; ++i, now += 10000U) {
        const float yaw_now = i >= 12U ? 3.0f : 0.0f;
        sample(now, 10, 10, yaw_now, 0.0f, 0U, true);
        assert(Motion_IsRunning());
    }
    /* 航向偏正 (+2°)，应产生纠偏差速。 */
    assert(fabsf(target_a - target_b) > 0.5f);
    /* 重新扫到黑线 >=15 ms 后自动回到正常循迹。 */
    test_gray_bits = 0x18U;
    sample(now, 10, 10, 0.0f, 0.0f, 0U, true);
    sample(now + 10000U, 10, 10, 0.0f, 0.0f, 0U, true);
    assert(Motion_IsRunning());
    Motion_Abort(MOTION_REASON_STOPPED);

    /* 弯道后进入空白桥接再复线：segment/滤波重置为直线，curve_count 保留。 */
    setup();
    Motion_SetGrayInput(0x18U, 0U, true);
    assert(Motion_ResetOdometry(0.0f, true));
    /* flags = 1 (active_high) | 4 (adaptive) | 16 (TRACK_FLAG_RUNWAY_GAP) = 21 */
    assert(Motion_StartTrack(25U, 1000U, 0U, 21U, 600U, 0U, 0U));
    now = 10000U;
    test_gray_bits = 0x40U;
    for (unsigned i = 0U; i < 10U; ++i, now += 10000U) {
        sample(now, 10, 10, 0.0f, 0.0f, 0U, true);
    }
    MotionTrackInfo track = {0};
    assert(Motion_ReadTrack(&track));
    assert(track.segment == LINE_TRACK_SEG_CURVE_RIGHT && track.curve_count == 1U);
    test_gray_bits = 0U;
    for (unsigned i = 0U; i < 15U; ++i, now += 10000U) {
        sample(now, 10, 10, 0.0f, 0.0f, 0U, true);
    }
    assert(Motion_ReadTrack(&track) && track.segment == LINE_TRACK_SEG_STRAIGHT);
    test_gray_bits = 0x18U;
    sample(now, 10, 10, 0.0f, 0.0f, 0U, true);
    sample(now + 10000U, 10, 10, 0.0f, 0.0f, 0U, true);
    assert(Motion_ReadTrack(&track));
    assert(track.segment == LINE_TRACK_SEG_STRAIGHT && track.curve_count == 1U);
    Motion_Abort(MOTION_REASON_STOPPED);
}

static void test_track_square_corner_90_advance_turn_and_reacquire(void)
{
    setup();
    Motion_SetGrayInput(0x18U, 0U, true);
    assert(Motion_ResetOdometry(0.0f, true));
    /* flags = 1 (active_high) | 8 (TRACK_FLAG_CORNER_90) = 9 */
    assert(Motion_StartTrack(25U, 1000U, 0U, 9U, 600U, 0U, 0U));
    uint32_t now = 10000U;
    /* 连续 2 帧右直角 (0x70, >=15 ms) 触发前移 70 mm。 */
    test_gray_bits = 0x70U;
    sample(now, 10, 10, 0.0f, 0.0f, 0U, true);
    now += 10000U;
    sample(now, 10, 10, 0.0f, 0.0f, 0U, true);
    now += 10000U;
    /* 前移 >70 mm (400 脉冲 ≈ 81.7 mm) 后进入平滑 90° 转向。 */
    test_gray_bits = 0U;
    sample(now, 400, 400, 0.0f, 0.0f, 0U, true);
    now += 10000U;
    sample(now, 0, 0, 0.0f, 0.0f, 0U, true);
    assert(Motion_IsRunning() && fabsf(target_a + target_b) < 0.01f && fabsf(target_a) > 0.5f);
    /* 转过 >=70° 且中间探头重新抓线，立即切回正常循迹。 */
    test_gray_bits = 0x18U;
    now += 10000U;
    sample(now, 10, 10, -75.0f, 0.0f, 0U, true);
    assert(Motion_IsRunning() && (target_a + target_b) > 0.0f);
    Motion_Abort(MOTION_REASON_STOPPED);
}

static void test_track_custom_corner_advance_zero_and_range(void)
{
    setup();
    Motion_SetGrayInput(0x18U, 0U, true);
    assert(!Motion_StartTrackEx(25U, 1000U, 0U, 9U, 600U, 0U, 201U, 0U));

    /* corner_advance_mm = 45：前移 245 脉冲(≈50.0mm >= 45mm)即进入 90° 转向。 */
    assert(Motion_ResetOdometry(0.0f, true));
    assert(Motion_StartTrackEx(25U, 1000U, 0U, 9U, 600U, 0U, 45U, 0U));
    test_gray_bits = 0x70U;
    sample(10000U, 10, 10, 0.0f, 0.0f, 0U, true);
    sample(20000U, 10, 10, 0.0f, 0.0f, 0U, true);
    test_gray_bits = 0U;
    sample(30000U, 245, 245, 0.0f, 0.0f, 0U, true);
    sample(40000U, 0, 0, 0.0f, 0.0f, 0U, true);
    assert(Motion_IsRunning() && fabsf(target_a + target_b) < 0.01f && fabsf(target_a) > 0.5f);
    Motion_Abort(MOTION_REASON_STOPPED);

    /* corner_advance_mm = 0：跳过前移，检测到直角立刻进入 90° 转向。 */
    setup();
    Motion_SetGrayInput(0x18U, 0U, true);
    assert(Motion_ResetOdometry(0.0f, true));
    assert(Motion_StartTrackEx(25U, 1000U, 0U, 9U, 600U, 0U, 0U, 0U));
    test_gray_bits = 0x70U;
    sample(10000U, 10, 10, 0.0f, 0.0f, 0U, true);
    sample(20000U, 10, 10, 0.0f, 0.0f, 0U, true);
    assert(Motion_IsRunning() && fabsf(target_a + target_b) < 0.01f && fabsf(target_a) > 0.5f);
    Motion_Abort(MOTION_REASON_STOPPED);
}

static void test_odometry_reset_preserves_monotonic_time_us(void)
{
    setup();
    sample(5000000U, 100, 100, 0.0f, 0.0f, 0U, true);
    MotionOdometry odom;
    assert(Motion_ReadOdometry(&odom) && odom.time_us == 5000000U && odom.dist_mm > 0.0f);
    assert(Motion_ResetOdometry(0.0f, true));
    assert(Motion_ReadOdometry(&odom));
    assert(odom.dist_mm == 0.0f && odom.x_mm == 0.0f && odom.y_mm == 0.0f);
    assert(odom.time_us == 5000000U);
}

static void test_track_runway_gap_holds_last_online_heading_without_twist(void)
{
    setup();
    Motion_SetGrayInput(0x18U, 0U, true);
    assert(Motion_ResetOdometry(10.0f, true));
    /* flags = 1 (active_high) | 16 (TRACK_FLAG_RUNWAY_GAP) = 17 */
    assert(Motion_StartTrack(25U, 1000U, 0U, 17U, 600U, 0U, 0U));
    uint32_t now = 10000U;
    /* 在右弯 (0x40, yaw=10°) 上采样，随后进入全白丢线。 */
    test_gray_bits = 0x40U;
    sample(now, 10, 10, 10.0f, 0.0f, 0U, true);
    now += 10000U;
    test_gray_bits = 0U;
    /* 0..110 ms 消抖窗内仅角速度阻尼（gz=0 时不猛打方向）。 */
    for (unsigned i = 0U; i < 11U; ++i, now += 10000U) {
        sample(now, 10, 10, 10.0f, 0.0f, 0U, true);
        MotionTrackInfo trk;
        assert(Motion_ReadTrack(&trk));
        assert(fabsf(trk.diff_rpm) < 0.01f);
        assert(Motion_IsRunning());
    }
    /* 进入空白直道前若 yaw 偏至 14°，仍按最后在线航向 10° 纠偏。 */
    sample(now, 10, 10, 14.0f, 0.0f, 0U, true);
    now += 10000U;
    sample(now, 10, 10, 14.0f, 0.0f, 0U, true);
    assert(Motion_IsRunning());
    /* heading_invert=false -> turn_sign=-1, err=10-14=-4 -> steer_raw=-3.2 -> target_a > target_b */
    assert(target_a > target_b + 0.5f);
    /* 复线后正常退出空白直道并继续运行。 */
    test_gray_bits = 0x18U;
    sample(now += 10000U, 10, 10, 10.0f, 0.0f, 0U, true);
    sample(now += 10000U, 10, 10, 10.0f, 0.0f, 0U, true);
    assert(Motion_IsRunning());
    Motion_Abort(MOTION_REASON_STOPPED);
}

static void test_track_corner_turn_minimum_torque_near_target(void)
{
    setup();
    Motion_SetGrayInput(0x18U, 0U, true);
    assert(Motion_ResetOdometry(0.0f, true));
    /* corner_advance_mm=0：检测到右直角 (0x70) 立即进入 90° 转向（target_yaw = -90°）。 */
    assert(Motion_StartTrackEx(25U, 1000U, 500U, 9U, 600U, 0U, 0U, 0U));
    uint32_t now = 10000U;
    test_gray_bits = 0x70U;
    sample(now, 10, 10, 0.0f, 0.0f, 0U, true);
    now += 10000U;
    sample(now, 10, 10, 0.0f, 0.0f, 0U, true);
    /* 逼近目标误差 5° 且角速度 0：比例输出仅 4 RPM，应抬升至最小起转地板 8 RPM。 */
    test_gray_bits = 0U;
    for (unsigned i = 0U; i < 10U; ++i, now += 10000U) {
        sample(now, 0, 0, -85.0f, 0.0f, 0U, true);
    }
    assert(Motion_IsRunning());
    assert(fabsf(target_a + target_b) < 0.01f);
    assert(fabsf(target_a) >= 7.5f);
    /* 退出直角复线首帧不得携带旧弯道微分产生大尖峰。 */
    test_gray_bits = 0x18U;
    sample(now += 10000U, 10, 10, -89.0f, 0.0f, 0U, true);
    MotionTrackInfo trk;
    assert(Motion_ReadTrack(&trk));
    assert(fabsf(trk.diff_rpm) < 1.0f);
    Motion_Abort(MOTION_REASON_STOPPED);
}

static void test_turn_small_angle_linear_envelope_no_bang_bang(void)
{
    setup();
    assert(Motion_StartTurn(9000, 60U, 0U, 0.0f, 0U, true));
    /* abs_error=0.5 deg, gz=+10 dps: linear envelope=0.8 RPM, damping=-1.6 -> output=-0.8 RPM. */
    sample(10000U, 0, 0, 89.5f, 10.0f, 0U, true);
    assert(fabsf(target_a) <= 1.0f && target_a > 0.0f);
    assert(fabsf(target_a + target_b) < 0.001f);
    Motion_Abort(MOTION_REASON_STOPPED);
}

static void test_track_glitch_does_not_crash_common_speed(void)
{
    setup();
    Motion_SetGrayInput(0x18U, 0U, true);
    assert(Motion_StartTrack(30U, 1000U, 0U, 1U, 600U, 0U, 0U));
    uint32_t now = 10000U;
    test_gray_bits = 0x18U;
    for (unsigned i = 0U; i < 60U; ++i, now += 10000U) {
        sample(now, 10, 10, 0.0f, 0.0f, 0U, true);
    }
    const float prev_common = 0.5f * (target_a + target_b);
    assert(prev_common >= 40.0f);
    /* Single 10 ms lost-line glitch must slew down gently (<= 3.1 RPM/tick at 90 cm/s^2). */
    test_gray_bits = 0U;
    sample(now, 10, 10, 0.0f, 0.0f, 0U, true);
    const float cur_common = 0.5f * (target_a + target_b);
    assert(prev_common - cur_common <= 3.1f && cur_common > 35.0f);
    Motion_Abort(MOTION_REASON_STOPPED);
}

static void test_track_corner_turn_brakes_high_spin_before_reacquire(void)
{
    setup();
    Motion_SetGrayInput(0x18U, 0U, true);
    assert(Motion_ResetOdometry(0.0f, true));
    assert(Motion_StartTrackEx(25U, 1000U, 0U, 9U, 600U, 0U, 0U, 0U));
    uint32_t now = 10000U;
    test_gray_bits = 0x70U;
    sample(now, 10, 10, 0.0f, 0.0f, 0U, true);
    now += 10000U;
    sample(now, 10, 10, 0.0f, 0.0f, 0U, true);
    /* Turned 75 deg and center line hit, but still spinning fast (-70 dps): brake first. */
    const float turning_a = target_a;
    test_gray_bits = 0x18U;
    now += 10000U;
    sample(now, 0, 0, -75.0f, -70.0f, 0U, true);
    assert(Motion_IsRunning());
    assert(fabsf(target_a + target_b) < 0.01f);
    assert(target_a < turning_a);
    for (unsigned i = 0U; i < 3U; ++i) {
        now += 10000U;
        sample(now, 0, 0, -75.0f, -70.0f, 0U, true);
        assert(Motion_IsRunning() && fabsf(target_a + target_b) < 0.01f);
    }
    assert(target_a < 0.0f);
    /* Once spin rate drops below 35 dps, exit cleanly back into normal line tracking. */
    now += 10000U;
    sample(now, 10, 10, -80.0f, -20.0f, 0U, true);
    assert(Motion_IsRunning() && (target_a + target_b) > 0.0f);
    Motion_Abort(MOTION_REASON_STOPPED);
}

static void test_sharp_curve_outer_cap_and_move_close_steer_taper(void)
{
    /* Sharp curve at low speed must cap outer wheel at 2*center_rpm (no forward speed surge). */
    setup();
    Motion_SetGrayInput(0x18U, 0U, true);
    const float base_rpm = 6.0f * 600.0f / (3.14159265358979323846f * 65.0f);
    assert(Motion_StartTrack(6U, 5000U, 0U, 1U, 600U, 0U, 0U));
    test_gray_bits = 0x80U;
    uint32_t now = 10000U;
    for (unsigned i = 0U; i < 40U; ++i, now += 10000U) {
        sample(now, 0, 0, 0.0f, 0.0f, 0U, false);
    }
    assert(target_b >= 0.0f);
    assert(0.5f * (target_a + target_b) <= base_rpm + 0.05f);
    Motion_Abort(MOTION_REASON_STOPPED);

    /* Close-range MOVE tapers steering to <= 0.60 * common rpm so neither wheel reverses. */
    setup();
    assert(Motion_ResetOdometry(0.0f, true));
    assert(Motion_StartMoveWithHeading(100, 30U, true, 0, 0U));
    sample(10000U, 416, 416, -8.0f, 0.0f, 0U, true);
    const float common = 0.5f * (target_a + target_b);
    const float diff = fabsf(0.5f * (target_a - target_b));
    assert(target_a > 0.0f && target_b > 0.0f);
    assert(diff <= 0.61f * common);
    Motion_Abort(MOTION_REASON_STOPPED);
}

static void test_arc_primitive_and_sequence_16_steps(void)
{
    /* Parameter validation & IMU gate. */
    setup();
    assert(!Motion_StartArc(149, 9000, 20, 0U, 0.0f, 0U, true));
    assert(!Motion_StartArc(5001, 9000, 20, 0U, 0.0f, 0U, true));
    assert(!Motion_StartArc(300, 99, 20, 0U, 0.0f, 0U, true));
    assert(!Motion_StartArc(300, -36001, 20, 0U, 0.0f, 0U, true));
    assert(!Motion_StartArc(300, 9000, 4, 0U, 0.0f, 0U, true));
    assert(!Motion_StartArc(300, 9000, 101, 0U, 0.0f, 0U, true));
    assert(!Motion_StartArc(300, 9000, 20, 0U, 0.0f, 0U, false));

    /* Left arc (+90 deg, R=300mm -> L ~= 471.2mm): target_a < target_b (CCW). */
    MotionTaskInfo t = {0};
    setup();
    assert(Motion_ResetOdometry(0.0f, true));
    assert(Motion_StartArc(300, 9000, 20, 0U, 0.0f, 0U, true));
    assert(Motion_ReadTask(&t) && t.mode == MOTION_MODE_ARC);
    sample(10000U, 10, 10, 0.0f, 0.0f, 0U, true);
    assert(target_a < target_b);
    /* Complete arc length and settle for 150ms. */
    sample(20000U, 2300, 2300, 90.0f, 0.0f, 0U, true);
    sample(30000U, 0, 0, 90.0f, 0.0f, 0U, true);
    sample(180000U, 0, 0, 90.0f, 0.0f, 0U, true);
    assert(!Motion_IsRunning() && Motion_ReadTask(&t) && t.state == MOTION_STATE_DONE);

    /* Right arc (-90 deg, R=300mm): target_a > target_b (CW). */
    setup();
    assert(Motion_ResetOdometry(0.0f, true));
    assert(Motion_StartArc(300, -9000, 20, 0U, 0.0f, 0U, true));
    sample(10000U, 10, 10, 0.0f, 0.0f, 0U, true);
    assert(target_a > target_b);
    /* Lose IMU mid-arc -> FAILED with MOTION_REASON_IMU_UNAVAILABLE. */
    sample(20000U, 10, 10, 0.0f, 0.0f, 0U, false);
    assert(!Motion_IsRunning() && Motion_ReadTask(&t) &&
           t.state == MOTION_STATE_FAILED && t.reason == MOTION_REASON_IMU_UNAVAILABLE);

    /* Sequence supports ARC and >8 steps (up to 16 steps). */
    setup();
    assert(Motion_ResetOdometry(0.0f, true));
    assert(Motion_SeqClear());
    MotionSeqStep arc_step = {.type = SEQ_STEP_ARC, .arc_radius_mm = 300,
                              .delta_cdeg = 9000, .arc_speed_cms = 20};
    MotionSeqStep wait_step = {.type = SEQ_STEP_WAIT, .duration_ms = 50U};
    assert(Motion_SeqAddStep(&arc_step));
    for (unsigned i = 1U; i < 12U; ++i) assert(Motion_SeqAddStep(&wait_step));
    assert(sequence_info().total_steps == 12U);
    sample(10000U, 0, 0, 0.0f, 0.0f, 0U, true);
    assert(Motion_SeqStart(10000U));
    assert(Motion_ReadTask(&t) && t.mode == MOTION_MODE_ARC);
    sample(20000U, 2300, 2300, 90.0f, 0.0f, 0U, true);
    sample(30000U, 0, 0, 90.0f, 0.0f, 0U, true);
    sample(180000U, 0, 0, 90.0f, 0.0f, 0U, true);
    assert(sequence_info().state == MOTION_SEQ_RUNNING && sequence_info().current_step == 2U);
    Motion_Abort(MOTION_REASON_STOPPED);
}

int main(void)
{
    test_odometry_integrates_and_resets();
    test_odometry_reset_preserves_monotonic_time_us();
    test_odometry_wrap_and_arc_chord();
    test_move_ramp_stanley_cte_and_heading();
    test_move_forward_reverse_auto_stop();
    test_move_settle_hysteresis_and_low_speed_nudge();
    test_turn_four_sign_combinations();
    test_turn_rejects_unavailable_imu_and_aborts_on_loss();
    test_turn_damping_is_not_overridden_by_creep();
    test_turn_overshoot_adaptation_friction_and_hysteresis();
    test_stop_and_timeout();
    test_move_limit_and_fault_while_settling();
    test_turn_reacquires_after_settle_drift();
    test_track_steering_and_heading_hold_gate();
    test_track_lost_line_memory_and_timeout();
    test_track_junction_debounce_and_auto_stop();
    test_track_requires_fresh_gray();
    test_track_prioritizes_differential_and_slows_when_lost();
    test_track_low_speed_flags_and_adaptive_scaling();
    test_track_full_active_times_out_and_stops();
    test_distance_braking_speed_units();
    test_sequence_queue_bounds_and_empty_start();
    test_sequence_runs_move_wait_turn_and_track();
    test_sequence_aborts_on_mid_step_imu_failure();
    test_wait_transition_faults_and_current_heading();
    test_track_runway_gap_straight_and_reacquire();
    test_track_square_corner_90_advance_turn_and_reacquire();
    test_track_custom_corner_advance_zero_and_range();
    test_track_runway_gap_holds_last_online_heading_without_twist();
    test_track_corner_turn_minimum_torque_near_target();
    test_turn_small_angle_linear_envelope_no_bang_bang();
    test_track_glitch_does_not_crash_common_speed();
    test_track_corner_turn_brakes_high_spin_before_reacquire();
    test_sharp_curve_outer_cap_and_move_close_steer_taper();
    test_arc_primitive_and_sequence_16_steps();
    puts("motion host tests passed");
    return 0;
}
#endif
