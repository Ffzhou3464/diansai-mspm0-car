#include "motion.h"

#include <math.h>
#include <limits.h>
#include <string.h>

#define MOTION_PI 3.14159265358979323846f
#define MOVE_CLOSE_MM 15.0f
#define MOVE_STOP_MM 5.0f
#define MOVE_OVERSHOOT_MM 12.0f
#define MOVE_SETTLE_US 120000U
#define TURN_SETTLE_US 150000U

static MotionOdometry odometry;
static MotionTaskInfo task;
static float previous_yaw_deg;
static bool previous_yaw_valid;
static uint32_t started_us, timeout_us, settle_started_us;
static bool settling;
static float move_max_speed_cms, move_max_rpm, move_start_distance_mm;
static float turn_target_yaw_deg, turn_max_rpm, turn_start_yaw_deg;
static uint32_t turn_start_losses;
static bool turn_heading_invert;

static int32_t rounded_i32(float value)
{
    if (value >= (float)INT32_MAX) return INT32_MAX;
    if (value <= (float)INT32_MIN) return INT32_MIN;
    return (int32_t)(value + (value < 0.0f ? -0.5f : 0.5f));
}

static void set_targets_zero(void)
{
    (void)Motor_SpeedSetTargets(0.0f, 0.0f);
}

static void finish(MotionTaskState state, MotionFailure reason)
{
    if (task.state != MOTION_STATE_RUNNING) return;
    Motor_SpeedStop();
    set_targets_zero();
    task.state = state;
    task.reason = reason;
    settling = false;
}

static MotionFailure motor_failure(const MotorSpeedSample *sample)
{
    if (sample->fault == MOTOR_SPEED_FAULT_HOST_TIMEOUT) return MOTION_REASON_LINK_TIMEOUT;
    if (sample->fault == MOTOR_SPEED_FAULT_ENCODER ||
        sample->fault == MOTOR_SPEED_FAULT_SAMPLE_GAP) return MOTION_REASON_ENCODER_FAULT;
    return MOTION_REASON_MOTOR_FAULT;
}

void Motion_Init(void)
{
    memset(&odometry, 0, sizeof odometry);
    memset(&task, 0, sizeof task);
    previous_yaw_deg = 0.0f;
    previous_yaw_valid = false;
    started_us = timeout_us = settle_started_us = 0U;
    move_start_distance_mm = 0.0f;
    settling = false;
}

bool Motion_ResetOdometry(float current_yaw_deg, bool yaw_valid)
{
    MotorSpeedState motor_state;
    if (Motion_IsRunning() || !Motor_SpeedReadState(0U, &motor_state) || motor_state.running) {
        return false;
    }
    const uint32_t revision = odometry.revision + 1U;
    odometry = (MotionOdometry){.revision = revision, .heading_valid = yaw_valid,
                                .yaw_deg = yaw_valid ? current_yaw_deg : 0.0f};
    previous_yaw_valid = yaw_valid && isfinite(current_yaw_deg);
    previous_yaw_deg = previous_yaw_valid ? current_yaw_deg : 0.0f;
    return true;
}

bool Motion_ReadOdometry(MotionOdometry *result)
{
    if (!result) return false;
    *result = odometry;
    return true;
}

bool Motion_ReadTask(MotionTaskInfo *result)
{
    if (!result) return false;
    *result = task;
    return true;
}

bool Motion_IsRunning(void)
{
    return task.state == MOTION_STATE_RUNNING;
}

bool Motion_StartMove(int32_t distance_mm, uint32_t max_speed_cms, uint32_t now_us)
{
    MotorSpeedState state;
    MotorSpeedConfig config;
    if (distance_mm == 0 || distance_mm < -5000 || distance_mm > 5000 ||
        max_speed_cms < 5U || max_speed_cms > 120U || Motion_IsRunning() ||
        !Motor_SpeedReadState(now_us, &state) || !Motor_SpeedReadConfig(&config) ||
        state.running || !state.feedback_ready) return false;

    const float wheel_circumference_cm = MOTION_PI * ((float)ENCODER_WHEEL_DIAMETER_MM / 10.0f);
    float max_rpm = (float)max_speed_cms * 60.0f / wheel_circumference_cm;
    if (max_rpm > config.pid.rpm_limit) max_rpm = config.pid.rpm_limit;
    if (!(max_rpm > 0.0f)) return false;
    const float direction = distance_mm < 0 ? -1.0f : 1.0f;
    if (!Motor_SpeedSetTargets(direction * max_rpm, direction * max_rpm) ||
        !Motor_SpeedStart(now_us)) {
        set_targets_zero();
        return false;
    }

    const float timeout_s = fmaxf(3.0f,
        fabsf((float)distance_mm) / ((float)max_speed_cms * 10.0f) * 3.0f + 3.0f);
    started_us = now_us;
    timeout_us = (uint32_t)(timeout_s * 1000000.0f);
    move_max_speed_cms = (float)max_speed_cms;
    move_max_rpm = max_rpm;
    move_start_distance_mm = odometry.dist_mm;
    settling = false;
    task = (MotionTaskInfo){.mode = MOTION_MODE_DISTANCE, .state = MOTION_STATE_RUNNING,
                            .target = distance_mm};
    return true;
}

bool Motion_StartTurn(int32_t delta_cdeg, uint32_t max_rpm, uint32_t now_us,
                      float current_yaw_deg, uint32_t attitude_losses, bool imu_valid)
{
    MotorSpeedState state;
    MotorSpeedConfig config;
    if (delta_cdeg < -36000 || delta_cdeg > 36000 ||
        (delta_cdeg > -100 && delta_cdeg < 100) ||
        max_rpm < 10U || max_rpm > 150U || Motion_IsRunning() || !imu_valid ||
        !isfinite(current_yaw_deg) || !Motor_SpeedReadState(now_us, &state) ||
        !Motor_SpeedReadConfig(&config) || state.running || !state.feedback_ready) return false;

    float limited_rpm = (float)max_rpm;
    if (limited_rpm > config.pid.rpm_limit) limited_rpm = config.pid.rpm_limit;
    if (!(limited_rpm >= 8.0f)) return false;
    const float turn_sign = config.heading_invert ? 1.0f : -1.0f;
    const float direction = delta_cdeg < 0 ? -1.0f : 1.0f;
    if (!Motor_SpeedSetTargets(turn_sign * direction * 8.0f,
                               -turn_sign * direction * 8.0f) ||
        !Motor_SpeedStart(now_us)) {
        set_targets_zero();
        return false;
    }

    const float delta_deg = (float)delta_cdeg / 100.0f;
    const float timeout_s = fmaxf(3.0f, fabsf(delta_deg) / 30.0f + 3.0f);
    started_us = now_us;
    timeout_us = (uint32_t)(timeout_s * 1000000.0f);
    turn_target_yaw_deg = current_yaw_deg + delta_deg;
    turn_start_yaw_deg = current_yaw_deg;
    turn_start_losses = attitude_losses;
    turn_max_rpm = limited_rpm;
    turn_heading_invert = config.heading_invert;
    settling = false;
    task = (MotionTaskInfo){.mode = MOTION_MODE_TURN, .state = MOTION_STATE_RUNNING,
                            .target = delta_cdeg};
    return true;
}

static void integrate_odometry(const MotorSpeedSample *sample, float yaw_deg, bool imu_valid)
{
    if (sample->encoder_status != ENCODER_SPEED_READY) return;
    MotorSpeedConfig config;
    if (!Motor_SpeedReadConfig(&config) || config.encoder.counts_per_rev_1 <= 0.0f ||
        config.encoder.counts_per_rev_2 <= 0.0f) return;
    const float wheel_circumference_mm = MOTION_PI * (float)ENCODER_WHEEL_DIAMETER_MM;
    const float da_mm = (float)sample->speed.delta_1 * wheel_circumference_mm /
                        config.encoder.counts_per_rev_1;
    const float db_mm = (float)sample->speed.delta_2 * wheel_circumference_mm /
                        config.encoder.counts_per_rev_2;
    const float ds_mm = 0.5f * (da_mm + db_mm);
    odometry.dist_a_mm += da_mm;
    odometry.dist_b_mm += db_mm;
    odometry.dist_mm += ds_mm;
    odometry.time_us = sample->speed.time_us;
    odometry.heading_valid = imu_valid && isfinite(yaw_deg);
    if (odometry.heading_valid) {
        if (previous_yaw_valid) {
            const float yaw_mid = previous_yaw_deg + 0.5f * (yaw_deg - previous_yaw_deg);
            const float yaw_rad = yaw_mid * (MOTION_PI / 180.0f);
            odometry.x_mm += ds_mm * cosf(yaw_rad);
            odometry.y_mm += ds_mm * sinf(yaw_rad);
        }
        previous_yaw_deg = yaw_deg;
        previous_yaw_valid = true;
        odometry.yaw_deg = yaw_deg;
    } else {
        previous_yaw_valid = false;
    }
}

static void update_distance(const MotorSpeedSample *sample, uint32_t now_us)
{
    const float progress = odometry.dist_mm - move_start_distance_mm;
    const float target = (float)task.target;
    const float remaining = target - progress;
    task.progress = rounded_i32(progress);
    task.error = rounded_i32(remaining);
    if (settling) {
        (void)Motor_SpeedSetTargets(0.0f, 0.0f);
        if (now_us - settle_started_us >= MOVE_SETTLE_US) {
            finish(MOTION_STATE_DONE, MOTION_REASON_NONE);
            task.progress = task.target;
            task.error = 0;
        }
        return;
    }
    if (!sample->running) {
        finish(MOTION_STATE_FAILED, sample->heading_mode == MOTOR_HEADING_LOST
               ? MOTION_REASON_IMU_UNAVAILABLE : motor_failure(sample));
        return;
    }
    if (now_us - started_us >= timeout_us) {
        finish(MOTION_STATE_FAILED, MOTION_REASON_TIMEOUT);
        return;
    }
    const float abs_remaining = fabsf(remaining);
    const bool reached = abs_remaining <= MOVE_STOP_MM ||
                         (remaining * target < 0.0f && abs_remaining <= MOVE_OVERSHOOT_MM);
    if (reached) {
        if (!settling) {
            settling = true;
            settle_started_us = now_us;
            (void)Motor_SpeedSetTargets(0.0f, 0.0f);
        }
        return;
    }
    float speed_cms = sqrtf(2.0f * 450.0f * abs_remaining);
    if (speed_cms > move_max_speed_cms) speed_cms = move_max_speed_cms;
    if (abs_remaining <= MOVE_CLOSE_MM) {
        speed_cms = 4.0f + (speed_cms - 4.0f) * abs_remaining / MOVE_CLOSE_MM;
    } else if (speed_cms < 8.0f) {
        speed_cms = 8.0f;
    }
    float rpm = speed_cms * 60.0f /
                (MOTION_PI * ((float)ENCODER_WHEEL_DIAMETER_MM / 10.0f));
    if (rpm > move_max_rpm) rpm = move_max_rpm;
    const float direction = remaining < 0.0f ? -1.0f : 1.0f;
    (void)Motor_SpeedSetTargets(direction * rpm, direction * rpm);
}

static void update_turn(const MotorSpeedSample *sample, float yaw_deg, float gz_dps,
                        uint32_t attitude_losses, bool imu_valid, uint32_t now_us)
{
    if (!imu_valid || !isfinite(yaw_deg) || !isfinite(gz_dps) ||
        attitude_losses != turn_start_losses) {
        finish(MOTION_STATE_FAILED, MOTION_REASON_IMU_UNAVAILABLE);
        return;
    }
    if (!sample->running) {
        finish(MOTION_STATE_FAILED, motor_failure(sample));
        return;
    }
    if (now_us - started_us >= timeout_us) {
        finish(MOTION_STATE_FAILED, MOTION_REASON_TIMEOUT);
        return;
    }
    const float progress_deg = yaw_deg - turn_start_yaw_deg;
    const float error_deg = turn_target_yaw_deg - yaw_deg;
    task.progress = rounded_i32(progress_deg * 100.0f);
    task.error = rounded_i32(error_deg * 100.0f);
    if (fabsf(error_deg) <= 1.2f && fabsf(gz_dps) <= 8.0f) {
        if (!settling) {
            settling = true;
            settle_started_us = now_us;
            (void)Motor_SpeedSetTargets(0.0f, 0.0f);
        } else if (now_us - settle_started_us >= TURN_SETTLE_US) {
            finish(MOTION_STATE_DONE, MOTION_REASON_NONE);
            task.progress = task.target;
            task.error = 0;
        }
        return;
    }
    settling = false;
    float output = 1.6f * error_deg - 0.08f * gz_dps;
    if (output > turn_max_rpm) output = turn_max_rpm;
    if (output < -turn_max_rpm) output = -turn_max_rpm;
    if (fabsf(error_deg) > 1.2f && fabsf(output) < 8.0f) {
        output = error_deg < 0.0f ? -8.0f : 8.0f;
    }
    const float turn_sign = turn_heading_invert ? 1.0f : -1.0f;
    (void)Motor_SpeedSetTargets(turn_sign * output, -turn_sign * output);
}

void Motion_OnSample(const MotorSpeedSample *sample, float current_yaw_deg, float gz_dps,
                     uint32_t attitude_losses, bool imu_valid)
{
    if (!sample) return;
    const uint32_t now_us = sample->speed.time_us;
    integrate_odometry(sample, current_yaw_deg, imu_valid);
    if (task.state != MOTION_STATE_RUNNING) return;
    if (task.mode == MOTION_MODE_DISTANCE) {
        update_distance(sample, now_us);
    } else if (task.mode == MOTION_MODE_TURN) {
        update_turn(sample, current_yaw_deg, gz_dps, attitude_losses, imu_valid, now_us);
    }
}

void Motion_Check(uint32_t now_us, float current_yaw_deg, uint32_t attitude_losses,
                  bool imu_valid)
{
    if (!Motion_IsRunning()) return;
    if (now_us - started_us >= timeout_us) {
        finish(MOTION_STATE_FAILED, MOTION_REASON_TIMEOUT);
        return;
    }
    if (task.mode == MOTION_MODE_TURN &&
        (!imu_valid || !isfinite(current_yaw_deg) || attitude_losses != turn_start_losses)) {
        finish(MOTION_STATE_FAILED, MOTION_REASON_IMU_UNAVAILABLE);
        return;
    }
    MotorSpeedState motor_state;
    if (!Motor_SpeedReadState(now_us, &motor_state)) {
        finish(MOTION_STATE_FAILED, MOTION_REASON_MOTOR_FAULT);
        return;
    }
    if (!motor_state.running) {
        MotorSpeedSample latest = {0};
        const bool have_latest = Motor_SpeedReadLatest(now_us, &latest);
        const MotionFailure reason = task.mode == MOTION_MODE_DISTANCE && have_latest &&
                                     latest.heading_mode == MOTOR_HEADING_LOST
            ? MOTION_REASON_IMU_UNAVAILABLE : motor_failure(&(MotorSpeedSample){.fault = motor_state.fault});
        finish(MOTION_STATE_FAILED, reason);
    }
}

void Motion_Abort(MotionFailure reason)
{
    if (task.state != MOTION_STATE_RUNNING) return;
    finish(MOTION_STATE_ABORTED, reason);
}
