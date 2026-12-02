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

void Motor_SpeedStop(void)
{
    motor_state.running = false;
    heading_hold_enabled = true;
}

void Motor_SpeedSetHeadingHoldEnabled(bool enabled)
{
    heading_hold_enabled = enabled;
}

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
    for (unsigned i = 0; i < 13U && Motion_IsRunning(); ++i, now += 10000U) {
        sample(now, 0, 0, 0.0f, 0.0f, 0U, true);
    }
    MotionTaskInfo task;
    assert(Motion_ReadTask(&task));
    assert(task.state == MOTION_STATE_DONE);
    assert(task.error != 0 && abs(task.error) <= 12);
    assert(abs(task.progress + task.error - task.target) <= 1);
    assert(!motor_state.running && target_a == 0.0f && target_b == 0.0f);
}

static void test_move_forward_reverse_auto_stop(void)
{
    run_move(1000);
    run_move(-1000);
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

static void test_track_junction_debounce_and_auto_stop(void)
{
    setup();
    Motion_SetGrayInput(0x18U, 0U, true);
    assert(Motion_StartTrack(30U, 1000U, 0U, 1U, 600U, 2U, 0U));
    uint32_t now = 10000U;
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
    const float expected_cms = sqrtf(2.0f * 450.0f * remaining_mm) / 10.0f;
    const float actual_cms = target_a *
        (3.14159265358979323846f * 6.5f) / 60.0f;
    assert(fabsf(expected_cms - 21.2f) < 0.2f);
    assert(fabsf(actual_cms - expected_cms) < 0.2f);
}

int main(void)
{
    test_odometry_integrates_and_resets();
    test_move_forward_reverse_auto_stop();
    test_turn_four_sign_combinations();
    test_turn_rejects_unavailable_imu_and_aborts_on_loss();
    test_stop_and_timeout();
    test_track_steering_and_heading_hold_gate();
    test_track_lost_line_memory_and_timeout();
    test_track_junction_debounce_and_auto_stop();
    test_track_requires_fresh_gray();
    test_distance_braking_speed_units();
    puts("motion host tests passed");
    return 0;
}
#endif
