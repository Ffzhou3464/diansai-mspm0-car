#ifdef MOTION_HOST_TEST
#include "../motion.h"

#include <assert.h>
#include <math.h>
#include <stdio.h>

static MotorSpeedConfig config;
static MotorSpeedState motor_state;
static float target_a, target_b;
static float start_a, start_b;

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
    Motion_OnSample(&current, yaw, gz, losses, imu_valid);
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
    const int32_t step = target > 0 ? 24 : -24;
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
    assert(task.state == MOTION_STATE_DONE && task.error == 0);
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
    for (unsigned i = 0; i < 16U && Motion_IsRunning(); ++i, now += 10000U) {
        sample(now, 0, 0, target_deg, 0.0f, 4U, true);
    }
    MotionTaskInfo task;
    assert(Motion_ReadTask(&task));
    assert(task.state == MOTION_STATE_DONE && task.error == 0);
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

int main(void)
{
    test_odometry_integrates_and_resets();
    test_move_forward_reverse_auto_stop();
    test_turn_four_sign_combinations();
    test_turn_rejects_unavailable_imu_and_aborts_on_loss();
    test_stop_and_timeout();
    puts("motion host tests passed");
    return 0;
}
#endif
