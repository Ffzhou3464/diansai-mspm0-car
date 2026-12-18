#include "motion.h"
#include "line_track.h"

#include <math.h>
#include <limits.h>
#include <string.h>

#define MOTION_PI 3.14159265358979323846f
#define MOVE_CLOSE_MM 30.0f
#define MOVE_STOP_MM 4.0f
#define MOVE_OVERSHOOT_MM 12.0f
#define MOVE_START_SPEED_CMS 8.0f
#define MOVE_ACCEL_CMS2 50.0f
#define MOVE_STANLEY_K 1.5f
#define MOVE_STANLEY_V0_MMS 150.0f
#define MOVE_STANLEY_MAX_DEG 15.0f
#define MOVE_HEADING_KP 0.8f
#define MOVE_HEADING_KD 0.12f
#define MOVE_SETTLE_US 150000U
#define TURN_SETTLE_US 150000U
#define GRAY_MAX_AGE_US 50000U
#define IMU_MAX_AGE_US 100000U
#define WHEEL_CIRCUMFERENCE_MM (MOTION_PI * (float)ENCODER_WHEEL_DIAMETER_MM)

static MotionOdometry odometry;
static MotionTaskInfo task;
static MotionTrackInfo track_info;
static LineTrackState line_track;
static MotionSeqStep sequence_steps[MOTION_SEQUENCE_MAX_STEPS];
static MotionSeqInfo sequence_info;
static uint8_t sequence_count;
static float previous_yaw_deg;
static bool previous_yaw_valid;
static uint32_t started_us, timeout_us, settle_started_us;
static bool settling;
static float latest_motion_yaw_deg;
static uint32_t latest_motion_losses, latest_motion_sample_us;
static bool latest_motion_imu_valid;
static float move_max_speed_cms, move_max_rpm, move_start_distance_mm;
static float move_start_x_mm, move_start_y_mm, move_target_yaw_deg;
static bool move_has_heading, move_heading_invert;
static float turn_target_yaw_deg, turn_max_rpm, turn_start_yaw_deg;
static float turn_adaptive_scale, turn_min_rpm;
static int8_t turn_prev_error_sign;
static uint32_t turn_start_losses;
static bool turn_heading_invert, turn_settle_in_band;
static uint32_t track_stop_junctions;
static uint8_t latest_gray_bits;
static uint32_t latest_gray_us;
static bool latest_gray_available;
static float track_base_rpm, track_rpm_limit, track_steer_sign;
static bool track_active_high;
static bool track_heading_invert;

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

static void stop_drive(void)
{
    Motor_SpeedStop();
    set_targets_zero();
    Motor_SpeedSetHeadingHoldEnabled(true);
}

static bool start_drive(uint32_t now_us)
{
    /* 序列内部换步并未收到新的主机命令，不能延长保活时限。 */
    if (sequence_info.state == MOTION_SEQ_RUNNING && sequence_info.current_step > 1U)
        return Motor_SpeedStartNextStep(now_us);
    return Motor_SpeedStart(now_us);
}

static void begin_task(MotionMode mode, int32_t target, uint32_t now_us, uint32_t duration_us)
{
    task = (MotionTaskInfo){.mode = mode, .state = MOTION_STATE_RUNNING,
                            .target = target, .error = target};
    started_us = now_us;
    timeout_us = duration_us;
    settling = false;
}

static void finish(MotionTaskState state, MotionFailure reason)
{
    /* 所有终止路径统一停机、归零目标并恢复直线航向保持许可。 */
    if (task.state != MOTION_STATE_RUNNING) return;
    stop_drive();
    task.state = state;
    task.reason = reason;
    settling = false;
}

static MotionFailure motor_failure(MotorSpeedFault fault)
{
    if (fault == MOTOR_SPEED_FAULT_HOST_TIMEOUT) return MOTION_REASON_LINK_TIMEOUT;
    if (fault == MOTOR_SPEED_FAULT_ENCODER ||
        fault == MOTOR_SPEED_FAULT_SAMPLE_GAP) return MOTION_REASON_ENCODER_FAULT;
    return MOTION_REASON_MOTOR_FAULT;
}

void Motion_Init(void)
{
    memset(&odometry, 0, sizeof odometry);
    memset(&task, 0, sizeof task);
    memset(&track_info, 0, sizeof track_info);
    memset(&line_track, 0, sizeof line_track);
    memset(sequence_steps, 0, sizeof sequence_steps);
    memset(&sequence_info, 0, sizeof sequence_info);
    sequence_count = 0U;
    previous_yaw_deg = 0.0f;
    previous_yaw_valid = false;
    started_us = timeout_us = settle_started_us = 0U;
    latest_motion_yaw_deg = 0.0f;
    latest_motion_losses = latest_motion_sample_us = 0U;
    latest_motion_imu_valid = false;
    move_start_distance_mm = 0.0f;
    move_start_x_mm = move_start_y_mm = move_target_yaw_deg = 0.0f;
    move_has_heading = move_heading_invert = false;
    track_stop_junctions = 0U;
    latest_gray_bits = 0U;
    latest_gray_us = 0U;
    latest_gray_available = false;
    track_base_rpm = track_rpm_limit = track_steer_sign = 0.0f;
    track_active_high = true;
    settling = false;
}

bool Motion_ResetOdometry(float current_yaw_deg, bool yaw_valid)
{
    MotorSpeedState motor_state;
    if (Motion_IsRunning() || !Motor_SpeedReadState(0U, &motor_state) || motor_state.running) {
        return false;
    }
    const uint32_t revision = odometry.revision + 1U;
    previous_yaw_valid = yaw_valid && isfinite(current_yaw_deg);
    previous_yaw_deg = previous_yaw_valid ? current_yaw_deg : 0.0f;
    odometry = (MotionOdometry){.revision = revision, .heading_valid = previous_yaw_valid,
                                .yaw_deg = previous_yaw_deg};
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

bool Motion_ReadTrack(MotionTrackInfo *result)
{
    if (!result) return false;
    *result = track_info;
    return true;
}

bool Motion_ReadSeq(MotionSeqInfo *result)
{
    if (!result) return false;
    *result = sequence_info;
    return true;
}

static bool valid_sequence_step(const MotionSeqStep *step)
{
    /* 入队时完整校验范围，执行时按 type 调用对应运动原语。 */
    if (!step) return false;
    switch (step->type) {
    case SEQ_STEP_MOVE:
        return step->distance_mm != 0 && step->distance_mm >= -5000 &&
               step->distance_mm <= 5000 && step->speed_cms >= 5U && step->speed_cms <= 120U;
    case SEQ_STEP_TURN:
        return step->delta_cdeg >= -36000 && step->delta_cdeg <= 36000 &&
               (step->delta_cdeg <= -100 || step->delta_cdeg >= 100) &&
               step->max_rpm >= 10U && step->max_rpm <= 150U;
    case SEQ_STEP_TRACK:
        return step->track_speed_cms >= 3U && step->track_speed_cms <= 100U &&
               step->track_kp_c <= 5000U && step->track_kd_c <= 2000U &&
               step->track_flags <= 7U && step->track_lost_ms >= 100U &&
               step->track_lost_ms <= 3000U && step->stop_junctions <= 20U;
    case SEQ_STEP_WAIT:
        return step->duration_ms >= 50U && step->duration_ms <= 3000U;
    default:
        return false;
    }
}

bool Motion_SeqClear(void)
{
    MotorSpeedState state;
    if (sequence_info.state == MOTION_SEQ_RUNNING || Motion_IsRunning() ||
        !Motor_SpeedReadState(0U, &state) || state.running) return false;
    memset(sequence_steps, 0, sizeof sequence_steps);
    sequence_count = 0U;
    sequence_info = (MotionSeqInfo){0};
    return true;
}

bool Motion_SeqAddStep(const MotionSeqStep *step)
{
    MotorSpeedState state;
    if (sequence_info.state == MOTION_SEQ_RUNNING || Motion_IsRunning() ||
        !Motor_SpeedReadState(0U, &state) || state.running ||
        sequence_count >= MOTION_SEQUENCE_MAX_STEPS || !valid_sequence_step(step)) {
        return false;
    }
    sequence_steps[sequence_count++] = *step;
    sequence_info.state = MOTION_SEQ_IDLE;
    sequence_info.reason = MOTION_REASON_NONE;
    sequence_info.current_step = 0U;
    sequence_info.total_steps = sequence_count;
    sequence_info.step_mode = MOTION_MODE_IDLE;
    return true;
}

bool Motion_IsRunning(void)
{
    return task.state == MOTION_STATE_RUNNING;
}

static float cms_to_rpm(float speed_cms)
{
    return speed_cms * (600.0f / WHEEL_CIRCUMFERENCE_MM);
}

static bool gray_is_fresh(uint32_t now_us)
{
    return latest_gray_available && now_us - latest_gray_us <= GRAY_MAX_AGE_US;
}

static bool imu_is_fresh(uint32_t now_us)
{
    return latest_motion_imu_valid && now_us - latest_motion_sample_us <= IMU_MAX_AGE_US;
}

bool Motion_StartMove(int32_t distance_mm, uint32_t max_speed_cms, uint32_t now_us)
{
    return Motion_StartMoveWithHeading(distance_mm, max_speed_cms, false, 0, now_us);
}

bool Motion_StartMoveWithHeading(int32_t distance_mm, uint32_t max_speed_cms,
                                 bool has_target_yaw, int32_t target_yaw_cdeg,
                                 uint32_t now_us)
{
    MotorSpeedState state;
    MotorSpeedConfig config;
    if (distance_mm == 0 || distance_mm < -5000 || distance_mm > 5000 ||
        max_speed_cms < 5U || max_speed_cms > 120U ||
        (has_target_yaw && (target_yaw_cdeg < -36000 || target_yaw_cdeg > 36000)) ||
        Motion_IsRunning() ||
        !Motor_SpeedReadState(now_us, &state) || !Motor_SpeedReadConfig(&config) ||
        state.running || !state.feedback_ready) return false;

    const float max_rpm = fminf(cms_to_rpm((float)max_speed_cms), config.pid.rpm_limit);
    if (!(max_rpm > 0.0f)) return false;
    /* 限速后的轮速决定可达线速度；时间必须能用 32 位微秒差表达。 */
    const float speed_mm_s = max_rpm * (WHEEL_CIRCUMFERENCE_MM / 60.0f);
    const float duration_us = (fabsf((float)distance_mm) * 3.0f / speed_mm_s + 3.0f) * 1e6f;
    if (duration_us >= (float)UINT32_MAX) return false;
    const float direction = distance_mm < 0 ? -1.0f : 1.0f;
    const float start_rpm = fminf(cms_to_rpm(fminf(MOVE_START_SPEED_CMS, (float)max_speed_cms)), max_rpm);
    Motor_SpeedSetHeadingHoldEnabled(false);
    if (!Motor_SpeedSetTargets(direction * start_rpm, direction * start_rpm) ||
        !start_drive(now_us)) {
        stop_drive();
        return false;
    }

    move_max_speed_cms = (float)max_speed_cms;
    move_max_rpm = max_rpm;
    move_start_distance_mm = odometry.dist_mm;
    move_start_x_mm = odometry.x_mm;
    move_start_y_mm = odometry.y_mm;
    move_heading_invert = config.heading_invert;
    if (has_target_yaw) {
        move_target_yaw_deg = (float)target_yaw_cdeg / 100.0f;
        move_has_heading = odometry.heading_valid || latest_motion_imu_valid;
    } else if (odometry.heading_valid) {
        move_target_yaw_deg = odometry.yaw_deg;
        move_has_heading = true;
    } else if (latest_motion_imu_valid) {
        move_target_yaw_deg = latest_motion_yaw_deg;
        move_has_heading = true;
    } else {
        move_target_yaw_deg = 0.0f;
        move_has_heading = false;
    }
    begin_task(MOTION_MODE_DISTANCE, distance_mm, now_us, (uint32_t)duration_us);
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
        !start_drive(now_us)) {
        set_targets_zero();
        return false;
    }

    const float delta_deg = (float)delta_cdeg / 100.0f;
    const float timeout_s = fmaxf(3.0f, fabsf(delta_deg) / 30.0f + 3.0f);
    turn_target_yaw_deg = current_yaw_deg + delta_deg;
    turn_start_yaw_deg = current_yaw_deg;
    turn_start_losses = attitude_losses;
    turn_max_rpm = limited_rpm;
    turn_adaptive_scale = 1.0f;
    turn_min_rpm = 6.0f;
    turn_prev_error_sign = delta_cdeg > 0 ? 1 : -1;
    turn_heading_invert = config.heading_invert;
    begin_task(MOTION_MODE_TURN, delta_cdeg, now_us, (uint32_t)(timeout_s * 1e6f));
    return true;
}

bool Motion_StartTrack(uint32_t speed_cms, uint32_t kp_c, uint32_t kd_c, uint32_t flags,
                       uint32_t lost_ms, uint32_t stop_junctions, uint32_t now_us)
{
    MotorSpeedState state;
    MotorSpeedConfig config;
    if (speed_cms < 3U || speed_cms > 100U || kp_c > 5000U || kd_c > 2000U ||
        (flags & ~7U) != 0U || lost_ms < 100U || lost_ms > 3000U ||
        stop_junctions > 20U || Motion_IsRunning() ||
        !gray_is_fresh(now_us) ||
        !Motor_SpeedReadState(now_us, &state) || !Motor_SpeedReadConfig(&config) ||
        state.running || !state.feedback_ready ||
        state.encoder_status != ENCODER_SPEED_READY) {
        return false;
    }

    const float base_rpm = fminf(cms_to_rpm((float)speed_cms), config.pid.rpm_limit);
    const LineTrackConfig track_config = {
        .kp_rpm_per_unit = (float)kp_c / 100.0f,
        .kd_rpm_s_per_unit = (float)kd_c / 100.0f,
        .max_diff_rpm = fmaxf(25.0f, base_rpm * 0.85f),
        .speed_cms = (float)speed_cms,
        .lost_timeout_ms = lost_ms,
        .adaptive = (flags & 4U) != 0U,
    };
    if (!(base_rpm > 0.0f) || !LineTrack_Init(&line_track, &track_config)) return false;

    Motor_SpeedSetHeadingHoldEnabled(false);
    if (!Motor_SpeedSetTargets(base_rpm, base_rpm) || !start_drive(now_us)) {
        stop_drive();
        return false;
    }

    track_info = (MotionTrackInfo){0};
    track_base_rpm = base_rpm;
    track_rpm_limit = config.pid.rpm_limit;
    track_steer_sign = ((config.heading_invert ^ ((flags & 2U) != 0U)) ? -1.0f : 1.0f);
    track_active_high = (flags & 1U) != 0U;
    track_heading_invert = config.heading_invert;
    track_stop_junctions = stop_junctions;
    begin_task(MOTION_MODE_TRACK, (int32_t)stop_junctions, now_us, 0U);
    return true;
}

void Motion_SetGrayInput(uint8_t gray_bits, uint32_t sample_us, bool available)
{
    latest_gray_bits = gray_bits;
    latest_gray_us = sample_us;
    latest_gray_available = available;
}

static bool start_sequence_step(uint8_t index, uint32_t now_us)
{
    const MotionSeqStep *step = &sequence_steps[index];
    sequence_info.current_step = (uint8_t)(index + 1U);
    sequence_info.step_mode = (MotionMode)step->type;
    switch (step->type) {
    case SEQ_STEP_MOVE:
        return Motion_StartMove(step->distance_mm, step->speed_cms, now_us);
    case SEQ_STEP_TURN:
        return Motion_StartTurn(step->delta_cdeg, step->max_rpm, now_us,
                                 latest_motion_yaw_deg, latest_motion_losses,
                                 imu_is_fresh(now_us));
    case SEQ_STEP_TRACK:
        return Motion_StartTrack(step->track_speed_cms, step->track_kp_c,
                                 step->track_kd_c, step->track_flags,
                                 step->track_lost_ms, step->stop_junctions, now_us);
    case SEQ_STEP_WAIT:
        if (!Motor_SpeedSetTargets(0.0f, 0.0f) || !start_drive(now_us)) {
            stop_drive();
            return false;
        }
        begin_task(MOTION_MODE_WAIT, (int32_t)step->duration_ms, now_us,
                   step->duration_ms * 1000U);
        return true;
    default:
        return false;
    }
}

static MotionFailure sequence_step_start_failure(const MotionSeqStep *step, uint32_t now_us)
{
    if (step->type == SEQ_STEP_TRACK && !gray_is_fresh(now_us)) {
        return MOTION_REASON_GRAY_UNAVAILABLE;
    }
    if (step->type == SEQ_STEP_TURN && !imu_is_fresh(now_us)) {
        return MOTION_REASON_IMU_UNAVAILABLE;
    }
    MotorSpeedState state;
    if (!Motor_SpeedReadState(now_us, &state) || !state.feedback_ready ||
        state.encoder_status != ENCODER_SPEED_READY) return MOTION_REASON_ENCODER_FAULT;
    return motor_failure(state.fault);
}

bool Motion_SeqStart(uint32_t now_us)
{
    MotorSpeedState state;
    if (sequence_count == 0U || sequence_info.state == MOTION_SEQ_RUNNING ||
        Motion_IsRunning() || !Motor_SpeedReadState(now_us, &state) || state.running ||
        !state.feedback_ready || state.encoder_status != ENCODER_SPEED_READY) {
        return false;
    }
    const MotionSeqStep *first = &sequence_steps[0];
    if ((first->type == SEQ_STEP_TRACK && !gray_is_fresh(now_us)) ||
        (first->type == SEQ_STEP_TURN && !imu_is_fresh(now_us))) {
        return false;
    }

    sequence_info = (MotionSeqInfo){
        .state = MOTION_SEQ_RUNNING,
        .reason = MOTION_REASON_NONE,
        .total_steps = sequence_count,
    };
    if (!start_sequence_step(0U, now_us)) {
        sequence_info = (MotionSeqInfo){.total_steps = sequence_count};
        return false;
    }
    return true;
}

static void sequence_service(uint32_t now_us)
{
    if (sequence_info.state != MOTION_SEQ_RUNNING) return;
    if (task.state == MOTION_STATE_FAILED || task.state == MOTION_STATE_ABORTED) {
        sequence_info.state = task.state == MOTION_STATE_ABORTED
            ? MOTION_SEQ_ABORTED : MOTION_SEQ_FAILED;
        sequence_info.reason = task.reason;
        return;
    }
    if (task.state == MOTION_STATE_RUNNING && task.mode == MOTION_MODE_WAIT) {
        const uint32_t elapsed_us = now_us - started_us;
        task.progress = elapsed_us >= timeout_us ? task.target : (int32_t)(elapsed_us / 1000U);
        task.error = task.target - task.progress;
        if (elapsed_us >= timeout_us) finish(MOTION_STATE_DONE, MOTION_REASON_NONE);
    }
    if (task.state != MOTION_STATE_DONE) return;
    if (sequence_info.current_step >= sequence_count) {
        sequence_info.state = MOTION_SEQ_DONE;
        sequence_info.reason = MOTION_REASON_NONE;
        return;
    }

    const uint8_t next_index = sequence_info.current_step;
    if (!start_sequence_step(next_index, now_us)) {
        const MotionSeqStep *step = &sequence_steps[next_index];
        const MotionFailure reason = sequence_step_start_failure(step, now_us);
        stop_drive();
        /* 下一步未启动，遥测不能沿用前一步的目标、进度和误差。 */
        int32_t target = 0;
        switch (step->type) {
        case SEQ_STEP_MOVE: target = step->distance_mm; break;
        case SEQ_STEP_TURN: target = step->delta_cdeg; break;
        case SEQ_STEP_TRACK:
            target = (int32_t)step->stop_junctions;
            track_info = (MotionTrackInfo){0};
            break;
        case SEQ_STEP_WAIT: target = (int32_t)step->duration_ms; break;
        }
        task = (MotionTaskInfo){.mode = (MotionMode)step->type, .state = MOTION_STATE_FAILED,
                                .reason = reason, .target = target, .error = target};
        sequence_info.state = MOTION_SEQ_FAILED;
        sequence_info.reason = reason;
    }
}

static float wrap_deg_180(float delta_deg)
{
    float wrapped = fmodf(delta_deg + 180.0f, 360.0f);
    if (wrapped < 0.0f) wrapped += 360.0f;
    return wrapped - 180.0f;
}

static void integrate_odometry(const MotorSpeedSample *sample, float yaw_deg, bool imu_valid)
{
    if (sample->encoder_status != ENCODER_SPEED_READY) {
        previous_yaw_valid = false;
        odometry.heading_valid = false;
        return;
    }
    MotorSpeedConfig config;
    if (!Motor_SpeedReadConfig(&config) || config.encoder.counts_per_rev_1 <= 0.0f ||
        config.encoder.counts_per_rev_2 <= 0.0f) return;
    const float da_mm = (float)sample->speed.delta_1 * WHEEL_CIRCUMFERENCE_MM /
                        config.encoder.counts_per_rev_1;
    const float db_mm = (float)sample->speed.delta_2 * WHEEL_CIRCUMFERENCE_MM /
                        config.encoder.counts_per_rev_2;
    const float ds_mm = 0.5f * (da_mm + db_mm);
    odometry.dist_a_mm += da_mm;
    odometry.dist_b_mm += db_mm;
    odometry.dist_mm += ds_mm;
    odometry.time_us = sample->speed.time_us;
    odometry.heading_valid = imu_valid && isfinite(yaw_deg);
    if (odometry.heading_valid) {
        if (previous_yaw_valid && ds_mm != 0.0f) {
            const float dyaw_deg = wrap_deg_180(yaw_deg - previous_yaw_deg);
            const float dyaw_rad = dyaw_deg * (MOTION_PI / 180.0f);
            const float yaw_mid_rad = (previous_yaw_deg + 0.5f * dyaw_deg) * (MOTION_PI / 180.0f);
            const float chord_scale = fabsf(dyaw_rad) > 1e-3f
                ? sinf(0.5f * dyaw_rad) / (0.5f * dyaw_rad) : 1.0f;
            const float chord_mm = ds_mm * chord_scale;
            odometry.x_mm += chord_mm * cosf(yaw_mid_rad);
            odometry.y_mm += chord_mm * sinf(yaw_mid_rad);
        }
        previous_yaw_deg = yaw_deg;
        previous_yaw_valid = true;
        odometry.yaw_deg = yaw_deg;
    } else {
        previous_yaw_valid = false;
    }
}

static void update_distance(const MotorSpeedSample *sample, float gz_dps, uint32_t now_us)
{
    const bool use_imu = move_has_heading && odometry.heading_valid && isfinite(gz_dps);
    float progress = odometry.dist_mm - move_start_distance_mm;
    float cte_mm = 0.0f;
    if (use_imu) {
        const float yaw0_rad = move_target_yaw_deg * (MOTION_PI / 180.0f);
        const float dx = odometry.x_mm - move_start_x_mm;
        const float dy = odometry.y_mm - move_start_y_mm;
        progress = dx * cosf(yaw0_rad) + dy * sinf(yaw0_rad);
        cte_mm = -dx * sinf(yaw0_rad) + dy * cosf(yaw0_rad);
    }
    const float target = (float)task.target;
    const float remaining = target - progress;
    task.progress = rounded_i32(progress);
    task.error = rounded_i32(remaining);
    const float abs_remaining = fabsf(remaining);
    if (settling) {
        if (abs_remaining > MOVE_OVERSHOOT_MM) {
            settling = false;
        } else {
            set_targets_zero();
            if (now_us - settle_started_us >= MOVE_SETTLE_US) {
                finish(MOTION_STATE_DONE, MOTION_REASON_NONE);
            }
            return;
        }
    }
    const bool reached = abs_remaining <= MOVE_STOP_MM ||
                         (remaining * target < 0.0f && abs_remaining <= MOVE_OVERSHOOT_MM);
    if (reached) {
        settling = true;
        settle_started_us = now_us;
        set_targets_zero();
        return;
    }
    float speed_cms = sqrtf(2.0f * 320.0f * abs_remaining) / 10.0f;
    const float start_cms = fminf(MOVE_START_SPEED_CMS, move_max_speed_cms);
    const float elapsed_s = (float)(now_us - started_us) * 1e-6f;
    const float time_ramp_cms = start_cms + MOVE_ACCEL_CMS2 * elapsed_s;
    const float start_mms = start_cms * 10.0f;
    const float dist_ramp_cms = sqrtf(start_mms * start_mms +
                                      2.0f * (MOVE_ACCEL_CMS2 * 10.0f) * fabsf(progress)) / 10.0f;
    const float ramp_cms = fmaxf(time_ramp_cms, dist_ramp_cms);
    if (speed_cms > move_max_speed_cms) speed_cms = move_max_speed_cms;
    if (speed_cms > ramp_cms) speed_cms = ramp_cms;
    if (abs_remaining <= MOVE_CLOSE_MM) {
        speed_cms = 2.5f + (speed_cms - 2.5f) * abs_remaining / MOVE_CLOSE_MM;
    } else if (speed_cms < 5.0f) {
        speed_cms = 5.0f;
    }
    const float average_rpm = 0.5f * (sample->speed.filtered_rpm_1 +
                                      sample->speed.filtered_rpm_2);
    if (fabsf(average_rpm) < 4.0f && speed_cms < 5.0f) {
        speed_cms = 5.0f;
    }
    const float rpm = fminf(cms_to_rpm(speed_cms), move_max_rpm);
    const float direction = remaining < 0.0f ? -1.0f : 1.0f;
    float diff_rpm = 0.0f;
    if (use_imu) {
        const float v_mm_s = fabsf(speed_cms) * 10.0f;
        float cte_corr_deg = atan2f(MOVE_STANLEY_K * cte_mm, v_mm_s + MOVE_STANLEY_V0_MMS) *
                             (180.0f / MOTION_PI);
        if (cte_corr_deg > MOVE_STANLEY_MAX_DEG) cte_corr_deg = MOVE_STANLEY_MAX_DEG;
        if (cte_corr_deg < -MOVE_STANLEY_MAX_DEG) cte_corr_deg = -MOVE_STANLEY_MAX_DEG;
        const float yaw_cmd_deg = move_target_yaw_deg - direction * cte_corr_deg;
        const float heading_err_deg = wrap_deg_180(yaw_cmd_deg - odometry.yaw_deg);
        float steer_raw = MOVE_HEADING_KP * heading_err_deg - MOVE_HEADING_KD * gz_dps;
        const float steer_lim = fminf(15.0f, 0.35f * move_max_rpm);
        if (steer_raw > steer_lim) steer_raw = steer_lim;
        if (steer_raw < -steer_lim) steer_raw = -steer_lim;
        const float turn_sign = move_heading_invert ? 1.0f : -1.0f;
        diff_rpm = turn_sign * steer_raw;
    }
    (void)Motor_SpeedSetTargets(direction * rpm + diff_rpm, direction * rpm - diff_rpm);
}

static void update_turn(const MotorSpeedSample *sample, float yaw_deg, float gz_dps,
                        uint32_t attitude_losses, bool imu_valid, uint32_t now_us)
{
    if (!imu_valid || !isfinite(yaw_deg) || !isfinite(gz_dps) ||
        attitude_losses != turn_start_losses) {
        finish(MOTION_STATE_FAILED, MOTION_REASON_IMU_UNAVAILABLE);
        return;
    }
    const float progress_deg = yaw_deg - turn_start_yaw_deg;
    const float error_deg = turn_target_yaw_deg - yaw_deg;
    task.progress = rounded_i32(progress_deg * 100.0f);
    task.error = rounded_i32(error_deg * 100.0f);
    const float abs_error = fabsf(error_deg);
    const int8_t error_sign = error_deg > 0.0f ? 1 : error_deg < 0.0f ? -1 : 0;
    if (error_sign != 0 && turn_prev_error_sign != 0 &&
        error_sign != turn_prev_error_sign && abs_error > 1.5f) {
        turn_adaptive_scale = fmaxf(0.70f, turn_adaptive_scale - 0.15f);
    }
    if (error_sign != 0) turn_prev_error_sign = error_sign;

    const bool in_band = abs_error <= 1.5f && fabsf(gz_dps) <= 8.0f;
    if (!settling && in_band) {
        settling = true;
        turn_settle_in_band = true;
        settle_started_us = now_us;
        set_targets_zero();
        return;
    }
    if (settling) {
        /* 持续停在 1.5° 至 2.5° 迟滞区时重新纠偏，避免一直给零直到超时。 */
        if (turn_settle_in_band != in_band) {
            turn_settle_in_band = in_band;
            settle_started_us = now_us;
        }
        if (abs_error <= 2.5f && now_us - settle_started_us < TURN_SETTLE_US) return;
        if (in_band) {
            finish(MOTION_STATE_DONE, MOTION_REASON_NONE);
            return;
        }
        settling = false;
        turn_min_rpm = 6.0f;
    }
    const float dt_s = (float)sample->speed.interval_us * 0.000001f;
    if (fabsf(gz_dps) >= 10.0f) {
        turn_min_rpm = fmaxf(6.0f, turn_min_rpm - 2.0f * dt_s);
    }
    const float envelope = fminf(turn_max_rpm,
        (0.28f * turn_adaptive_scale) * sqrtf(2.0f * 260.0f * abs_error));
    const float kd_turn = 0.14f + 0.10f * (1.0f - turn_adaptive_scale) / 0.30f;
    float output = copysignf(envelope, error_deg) - kd_turn * gz_dps;
    if (output > turn_max_rpm) output = turn_max_rpm;
    if (output < -turn_max_rpm) output = -turn_max_rpm;
    if (abs_error > 1.5f && fabsf(gz_dps) < 5.0f) {
        if (fabsf(gz_dps) < 3.0f) {
            const float max_min_rpm = fminf(10.0f, turn_max_rpm);
            turn_min_rpm = fminf(max_min_rpm, turn_min_rpm + 6.0f * dt_s);
        }
        if (fabsf(output) < turn_min_rpm) {
            output = copysignf(turn_min_rpm, error_deg);
        }
    }
    const float turn_sign = turn_heading_invert ? 1.0f : -1.0f;
    (void)Motor_SpeedSetTargets(turn_sign * output, -turn_sign * output);
}

static void update_track(const MotorSpeedSample *sample, float gz_dps, bool imu_valid,
                         uint8_t gray_bits, bool gray_valid)
{
    if (!gray_valid) {
        finish(MOTION_STATE_FAILED, MOTION_REASON_GRAY_UNAVAILABLE);
        return;
    }
    /* 将陀螺仪角速度对齐到正 diff_rpm 产生的转向方向，保证负反馈阻尼极性正确。 */
    const float aligned_gz = -track_steer_sign * (track_heading_invert ? -1.0f : 1.0f) * gz_dps;
    LineTrackResult result;
    if (!LineTrack_UpdateWithGyro(&line_track, gray_bits, track_active_high,
                                  (float)sample->speed.interval_us * 0.000001f,
                                  aligned_gz, imu_valid, &result)) {
        finish(MOTION_STATE_FAILED, MOTION_REASON_ENCODER_FAULT);
        return;
    }
    track_info = (MotionTrackInfo){
        .active_mask = result.active_mask,
        .active_count = result.active_count,
        .position = result.position,
        .diff_rpm = result.diff_rpm,
        .lost_ms = result.lost_ms,
        .junction_count = result.junction_count,
        .position_valid = result.position_valid,
        .in_junction = result.in_junction,
    };
    task.progress = result.junction_count > (uint32_t)INT32_MAX
        ? INT32_MAX : (int32_t)result.junction_count;
    task.error = track_stop_junctions == 0U ? 0 :
        (int32_t)track_stop_junctions - task.progress;

    if (result.lost_timeout) {
        finish(MOTION_STATE_FAILED, MOTION_REASON_LINE_LOST);
        return;
    }
    if (track_stop_junctions != 0U && result.junction_count >= track_stop_junctions) {
        finish(MOTION_STATE_DONE, MOTION_REASON_NONE);
        return;
    }

    const float center_rpm = track_base_rpm * result.speed_scale;
    const float effective_base = fminf(center_rpm,
        fmaxf(0.0f, track_rpm_limit - fabsf(result.diff_rpm)));
    float target_a = effective_base + track_steer_sign * result.diff_rpm;
    float target_b = effective_base - track_steer_sign * result.diff_rpm;
    target_a = fminf(track_rpm_limit, fmaxf(-track_rpm_limit, target_a));
    target_b = fminf(track_rpm_limit, fmaxf(-track_rpm_limit, target_b));
    if (result.active_count > 0U) {
        target_a = fmaxf(0.0f, target_a);
        target_b = fmaxf(0.0f, target_b);
    }
    /* 拆分为共模基础速度与差模转向差速：基础速度走平滑斜坡，差速旁路斜坡直达参考端。 */
    const float common_base = 0.5f * (target_a + target_b);
    const float steer_diff = 0.5f * (target_a - target_b);
    (void)Motor_SpeedSetTargets(common_base, common_base);
    Motor_SpeedSetSteerDiff(steer_diff);
}

static void update_attitude(uint32_t now_us, float yaw_deg, uint32_t losses, bool valid)
{
    latest_motion_yaw_deg = yaw_deg;
    latest_motion_losses = losses;
    latest_motion_sample_us = now_us;
    latest_motion_imu_valid = valid && isfinite(yaw_deg);
}

static bool task_timed_out(uint32_t now_us)
{
    return (task.mode == MOTION_MODE_DISTANCE || task.mode == MOTION_MODE_TURN) &&
           now_us - started_us >= timeout_us;
}

void Motion_OnSample(const MotorSpeedSample *sample, float current_yaw_deg, float gz_dps,
                     uint32_t attitude_losses, bool imu_valid,
                     uint8_t gray_bits, bool gray_valid)
{
    if (!sample) return;
    const uint32_t now_us = sample->speed.time_us;
    update_attitude(now_us, current_yaw_deg, attitude_losses, imu_valid && isfinite(gz_dps));
    integrate_odometry(sample, current_yaw_deg, imu_valid);
    if (task.state == MOTION_STATE_RUNNING) {
        /* 先判停机与超时，终点稳定期和 WAIT 到时也不能掩盖故障。 */
        if (!sample->running) {
            const MotionFailure reason = task.mode == MOTION_MODE_DISTANCE &&
                                         sample->heading_mode == MOTOR_HEADING_LOST
                ? MOTION_REASON_IMU_UNAVAILABLE : motor_failure(sample->fault);
            finish(MOTION_STATE_FAILED, reason);
        } else if (sample->encoder_status != ENCODER_SPEED_READY) {
            finish(MOTION_STATE_FAILED, MOTION_REASON_ENCODER_FAULT);
        } else if (task_timed_out(now_us)) {
            finish(MOTION_STATE_FAILED, MOTION_REASON_TIMEOUT);
        } else if (task.mode == MOTION_MODE_DISTANCE) {
            update_distance(sample, gz_dps, now_us);
        } else if (task.mode == MOTION_MODE_TURN) {
            update_turn(sample, current_yaw_deg, gz_dps, attitude_losses, imu_valid, now_us);
        } else if (task.mode == MOTION_MODE_TRACK) {
            update_track(sample, gz_dps, imu_valid, gray_bits, gray_valid);
        }
    }
    sequence_service(now_us);
}

void Motion_Check(uint32_t now_us, float current_yaw_deg, uint32_t attitude_losses,
                  bool imu_valid)
{
    /* 在两个速度采样点之间也可能发生 WAIT → TURN，使用本次姿态判定。 */
    update_attitude(now_us, current_yaw_deg, attitude_losses, imu_valid);
    if (!Motion_IsRunning()) return;
    if (task_timed_out(now_us)) {
        finish(MOTION_STATE_FAILED, MOTION_REASON_TIMEOUT);
    } else if (task.mode == MOTION_MODE_TRACK && !gray_is_fresh(now_us)) {
        finish(MOTION_STATE_FAILED, MOTION_REASON_GRAY_UNAVAILABLE);
    } else if (task.mode == MOTION_MODE_TURN &&
               (!latest_motion_imu_valid || attitude_losses != turn_start_losses)) {
        finish(MOTION_STATE_FAILED, MOTION_REASON_IMU_UNAVAILABLE);
    } else {
        MotorSpeedState motor_state;
        if (!Motor_SpeedReadState(now_us, &motor_state)) {
            finish(MOTION_STATE_FAILED, MOTION_REASON_MOTOR_FAULT);
        } else if (!motor_state.running) {
            MotorSpeedSample latest = {0};
            const bool have_latest = Motor_SpeedReadLatest(now_us, &latest);
            const MotionFailure reason = task.mode == MOTION_MODE_DISTANCE && have_latest &&
                                         latest.heading_mode == MOTOR_HEADING_LOST
                ? MOTION_REASON_IMU_UNAVAILABLE
                : motor_failure(motor_state.fault);
            finish(MOTION_STATE_FAILED, reason);
        } else if (!motor_state.feedback_ready) {
            finish(MOTION_STATE_FAILED, MOTION_REASON_ENCODER_FAULT);
        }
    }
    sequence_service(now_us);
}

void Motion_Abort(MotionFailure reason)
{
    if (task.state == MOTION_STATE_RUNNING) finish(MOTION_STATE_ABORTED, reason);
    else if (sequence_info.state == MOTION_SEQ_RUNNING) {
        stop_drive();
        task.state = MOTION_STATE_ABORTED;
        task.reason = reason;
    } else return;
    if (sequence_info.state == MOTION_SEQ_RUNNING) {
        sequence_info.state = MOTION_SEQ_ABORTED;
        sequence_info.reason = reason;
    }
}
