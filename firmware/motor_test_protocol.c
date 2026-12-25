#include "motor_test_protocol.h"
#include "hardware/motor.h"
#include "hardware/motion.h"
#include "hardware/line_track.h"

#include <stdio.h>
#include <string.h>

typedef enum {
    MCTL_BAD_FORMAT = 1, MCTL_BAD_VERSION = 2, MCTL_OLD_ID = 3, MCTL_BAD_ACTION = 4,
    MCTL_NOT_READY = 5, MCTL_RANGE = 6, MCTL_RUNNING = 7, MCTL_IMU_BUSY = 8,
    MCTL_FEEDBACK = 9, MCTL_ZERO_TARGET = 10,
    MCTL_FLASH_ERASE = MOTOR_STORE_ERASE_ERROR, MCTL_FLASH_PROGRAM = MOTOR_STORE_PROGRAM_ERROR,
    MCTL_FLASH_READ = MOTOR_STORE_READ_ERROR, MCTL_FLASH_VERIFY = MOTOR_STORE_VERIFY_ERROR,
    MCTL_FLASH_VERSION = MOTOR_STORE_VERSION_ERROR,
} MotorTestError;

typedef enum {
    UNKNOWN, STATUS, GETPID, SETPID, TARGET, START, STOP, PING, GETENC, SETENC, GETDZ, SETDZ, SAVE, GETSTORE,
    GETSPEED, PROBEDZ, STEPID, PROBETURN, ODOMRESET, MOVE, TURN, TRACK,
    SEQCLEAR, SEQADD, SEQSTART, GETFF, SETFF, GETTRKGYRO, SETTRKGYRO, ARC,
} MotorTestAction;

static const char *const actions[] = {
    "UNKNOWN", "STATUS", "GETPID", "SETPID", "TARGET", "START", "STOP", "PING", "GETENC", "SETENC",
    "GETDZ", "SETDZ", "SAVE", "GETSTORE", "GETSPEED", "PROBEDZ", "STEPID", "PROBETURN",
    "ODOMRESET", "MOVE", "TURN", "TRACK", "SEQCLEAR", "SEQADD", "SEQSTART", "GETFF", "SETFF",
    "GETTRKGYRO", "SETTRKGYRO", "ARC",
};

static bool number(const char *text, uint32_t *value)
{
    if (!*text) return false;
    uint32_t n = 0;
    while (*text) {
        unsigned digit = (unsigned)(*text++ - '0');
        if (digit > 9U || n > (UINT32_MAX - digit) / 10U) return false;
        n = n * 10U + digit;
    }
    *value = n;
    return true;
}

static bool centirpm(const char *text, float *rpm)
{
    bool negative = *text == '-';
    uint32_t n;
    if (!number(text + negative, &n) || n > MOTOR_MAX_TARGET_CRPM) return false;
    *rpm = (float)n / (negative ? -100.0f : 100.0f);
    return true;
}

static bool signed_integer(const char *text, int32_t *value)
{
    bool negative = *text == '-';
    if (negative) ++text;
    uint32_t magnitude;
    if (!number(text, &magnitude) || magnitude > (negative ? 2147483648U : INT32_MAX)) return false;
    *value = negative ? (magnitude == 2147483648U ? INT32_MIN : -(int32_t)magnitude)
                      : (int32_t)magnitude;
    return true;
}

static long scaled(float value, float scale)
{
    return (long)(value * scale + (value < 0.0f ? -0.5f : 0.5f));
}

static MotorTestAction parse_action(const char *text)
{
    for (unsigned i = 1; i < sizeof actions / sizeof actions[0]; ++i) {
        if (strcmp(actions[i], text) == 0) return (MotorTestAction)i;
    }
    return UNKNOWN;
}

static bool parse_sequence_step_type(const char *text, MotionSeqStepType *type)
{
    if (strcmp(text, "MOVE") == 0) *type = SEQ_STEP_MOVE;
    else if (strcmp(text, "TURN") == 0) *type = SEQ_STEP_TURN;
    else if (strcmp(text, "TRACK") == 0) *type = SEQ_STEP_TRACK;
    else if (strcmp(text, "WAIT") == 0) *type = SEQ_STEP_WAIT;
    else if (strcmp(text, "ARC") == 0) *type = SEQ_STEP_ARC;
    else return false;
    return true;
}

static void emit(MotorTestProtocol *p, const char *reply)
{
    if (p->send && *reply) (void)p->send(p->context, reply, strlen(reply));
}

static void format_error(char *out, size_t size, uint32_t id, MotorTestAction action, MotorTestError error)
{
    (void)snprintf(out, size, "MCTL,1,%lu,%s,ERR,%u\n",
                   (unsigned long)id, actions[action], (unsigned)error);
}

static void reject(MotorTestProtocol *p, uint32_t id, MotorTestAction action, MotorTestError error)
{
    char out[48];
    format_error(out, sizeof out, id, action, error);
    emit(p, out);
}

static void state_reply(char *out, size_t size, uint32_t id, MotorTestAction action, uint32_t now_us)
{
    MotorSpeedState state = {0};
    MotorSpeedConfig config = {0};
    bool ready = Motor_SpeedReadState(now_us, &state) && Motor_SpeedReadConfig(&config);
    (void)snprintf(out, size,
        "MCTL,1,%lu,%s,OK,%u,%u,%u,%u,%ld,%ld,%ld,%ld,%lu\n",
        (unsigned long)id, actions[action], ready ? 1U : 0U, state.running ? 1U : 0U,
        (unsigned)state.encoder_status, (unsigned)state.fault,
        scaled(state.target_a_rpm, 100.0f), scaled(state.target_b_rpm, 100.0f),
        (long)state.duty_a, (long)state.duty_b, (unsigned long)(config.host_timeout_us / 1000U));
}

static void pid_reply(MotorTestProtocol *p, uint32_t id, MotorTestAction action, MotorSpeedPidConfig pid)
{
    long kp = scaled(pid.kp, 1000.0f), ki = scaled(pid.ki, 1000.0f), kd = scaled(pid.kd, 1000.0f);
    long rpm_limit = scaled(pid.rpm_limit, 100.0f);
    (void)snprintf(p->last_reply, sizeof p->last_reply,
        "MCTL,1,%lu,%s,OK,A,%ld,%ld,%ld,%u,%ld,B,%ld,%ld,%ld,%u,%ld\n",
        (unsigned long)id, actions[action],
        kp, ki, kd, (unsigned)pid.duty_limit, rpm_limit,
        kp, ki, kd, (unsigned)pid.duty_limit, rpm_limit);
}

static bool sync_encoder_polarity(MotorTestProtocol *p)
{
    return Encoder_GetPolarity(&p->invert_a, &p->invert_b);
}

static bool encoder_reply(MotorTestProtocol *p, uint32_t id, MotorTestAction action,
                          const MotorSpeedConfig *c)
{
    EncoderSnapshot count;
    if (!sync_encoder_polarity(p) || !Encoder_Read(&count)) return false;
    (void)snprintf(p->last_reply, sizeof p->last_reply,
        "MCTL,1,%lu,%s,OK,%ld,%ld,%u,%u,%ld,%ld,%lu,%lu\n",
        (unsigned long)id, actions[action], scaled(c->encoder.counts_per_rev_1, 1.0f),
        scaled(c->encoder.counts_per_rev_2, 1.0f), p->invert_a ? 1U : 0U, p->invert_b ? 1U : 0U,
        (long)count.count_1, (long)count.count_2, (unsigned long)count.invalid_1, (unsigned long)count.invalid_2);
    return true;
}

static MotorTestError write_pid(const char *const *f)
{
    uint32_t kp, ki, kd, duty, rpm;
    if (strcmp(f[4], "AB") || !number(f[5], &kp) ||
        !number(f[6], &ki) || !number(f[7], &kd) || !number(f[8], &duty) || !number(f[9], &rpm)) {
        return MCTL_BAD_FORMAT;
    }
    if (kp > 20000U || ki > 50000U || kd > 1000U || (kp == 0U && ki == 0U) ||
        duty < 1U || duty > MOTOR_MAX_DUTY || rpm < 100U || rpm > MOTOR_MAX_TARGET_CRPM) {
        return MCTL_RANGE;
    }
    const MotorSpeedPidConfig pid = {
        .kp = (float)kp / 1000.0f, .ki = (float)ki / 1000.0f, .kd = (float)kd / 1000.0f,
        .duty_limit = (uint16_t)duty, .rpm_limit = (float)rpm / 100.0f,
    };
    return Motor_SpeedSetPid(&pid) ? 0 : MCTL_RANGE;
}

static MotorTestError write_deadzone(const char *const *f, MotorSpeedConfig *c)
{
    uint32_t values[4];
    for (unsigned i = 0; i < sizeof values / sizeof values[0]; ++i) {
        if (!number(f[4 + i], &values[i])) return MCTL_BAD_FORMAT;
        if (values[i] >= c->pid.duty_limit) return MCTL_RANGE;
    }
    const MotorDeadzone deadzone = {
        .a_forward = (uint16_t)values[0], .a_reverse = (uint16_t)values[1],
        .b_forward = (uint16_t)values[2], .b_reverse = (uint16_t)values[3],
    };
    if (!Motor_SpeedSetDeadzone(&deadzone)) return MCTL_RANGE;
    c->deadzone = deadzone;
    return 0;
}

static MotorTestError write_encoder(MotorTestProtocol *p, const char *const *f,
                                     MotorSpeedConfig *c, uint32_t now_us)
{
    uint32_t a, b, ia, ib;
    if (!number(f[4], &a) || !number(f[5], &b) || !number(f[6], &ia) || !number(f[7], &ib)) {
        return MCTL_BAD_FORMAT;
    }
    if (a < 100U || a > 10000U || b < 100U || b > 10000U || ia > 1U || ib > 1U) {
        return MCTL_RANGE;
    }
    c->encoder.counts_per_rev_1 = (float)a;
    c->encoder.counts_per_rev_2 = (float)b;
    if (!Motor_SpeedSetEncoder(&c->encoder, ia != 0U, ib != 0U, now_us)) return MCTL_NOT_READY;
    p->invert_a = ia != 0U;
    p->invert_b = ib != 0U;
    return 0;
}

static bool store_scaled(float value, float scale, uint16_t *stored)
{
    float units = value * scale;
    if (!(units >= 0.0f && units <= (float)UINT16_MAX)) return false;
    *stored = (uint16_t)(units + 0.5f);
    return true;
}

static bool store_values(MotorTestProtocol *p, const MotorSpeedConfig *c, MotorStoreValues *v)
{
    uint16_t kv_a_m, kv_b_m;
    if (!sync_encoder_polarity(p) || !Motor_SpeedGetFeedforward(&kv_a_m, &kv_b_m)) return false;
    *v = (MotorStoreValues){
        .kv_a_m = kv_a_m, .kv_b_m = kv_b_m,
        .duty_limit = c->pid.duty_limit,
        .a_forward = c->deadzone.a_forward, .a_reverse = c->deadzone.a_reverse,
        .b_forward = c->deadzone.b_forward, .b_reverse = c->deadzone.b_reverse,
        .invert_mask = (uint16_t)((p->invert_a ? 1U : 0U) |
                                  (p->invert_b ? 2U : 0U) |
                                  (c->heading_invert ? 4U : 0U)),
    };
    return store_scaled(c->pid.kp, 1000.0f, &v->kp_m) &&
           store_scaled(c->pid.ki, 1000.0f, &v->ki_m) &&
           store_scaled(c->pid.kd, 1000.0f, &v->kd_m) &&
           store_scaled(c->pid.rpm_limit, 100.0f, &v->rpm_limit_crpm) &&
           store_scaled(c->encoder.counts_per_rev_1, 1.0f, &v->cpr_a) &&
           store_scaled(c->encoder.counts_per_rev_2, 1.0f, &v->cpr_b) &&
           MotorStore_Validate(v);
}

static MotorTestError storage_command(MotorTestProtocol *p, uint32_t id, MotorTestAction action,
                                      uint32_t now_us, bool imu_busy)
{
    MotorStore *store = p->store;
    MotorSpeedConfig config;
    MotorSpeedState state;
    bool ready = Motor_SpeedReadConfig(&config) && Motor_SpeedReadState(now_us, &state);
    MotorStoreValues values;
    bool valid = ready && store && store_values(p, &config, &values);
    if (action == GETSTORE) {
        if (!store) return MCTL_NOT_READY;
        bool matches = valid && MotorStore_Matches(store, &values);
        (void)snprintf(p->last_reply, sizeof p->last_reply,
            "MCTL,1,%lu,GETSTORE,OK,%u,%u,%lu,%u,%u,%lu\n", (unsigned long)id,
            (unsigned)store->source, matches ? 1U : 0U, (unsigned long)store->sequence,
            (unsigned)store->last_save_state, store->last_error, (unsigned long)store->last_save_id);
        return 0;
    }

    MotorTestError error = 0;
    if (!ready) error = MCTL_NOT_READY;
    else if (state.running) error = MCTL_RUNNING;
    else if (imu_busy) error = MCTL_IMU_BUSY;
    else if (!store) error = MCTL_NOT_READY;
    else if (!valid) error = MCTL_RANGE;
    if (error) return error;
    store->last_save_id = id;
    store->last_save_state = MOTOR_STORE_FAILED;
    error = (MotorTestError)MotorStore_Save(store, &values, &store->last_save_state);
    store->last_error = (unsigned)error;
    if (error) return error;
    (void)snprintf(p->last_reply, sizeof p->last_reply, "MCTL,1,%lu,SAVE,OK,%lu,%u\n",
        (unsigned long)id, (unsigned long)store->sequence, (unsigned)store->last_save_state);
    return 0;
}

static MotorTestError feedforward_command(MotorTestProtocol *p, uint32_t id, uint32_t now_us,
                                           MotorTestAction action, const char *const *fields)
{
    if (action == SETFF) {
        uint32_t a, b;
        if (!number(fields[4], &a) || !number(fields[5], &b)) return MCTL_BAD_FORMAT;
        if (a < MOTOR_STORE_KV_MIN_M || a > MOTOR_STORE_KV_MAX_M ||
            b < MOTOR_STORE_KV_MIN_M || b > MOTOR_STORE_KV_MAX_M) {
            return MCTL_RANGE;
        }
        MotorSpeedState state;
        if (!Motor_SpeedReadState(now_us, &state)) return MCTL_NOT_READY;
        if (state.running || Motion_IsRunning()) return MCTL_RUNNING;
        if (!Motor_SpeedSetFeedforward((uint16_t)a, (uint16_t)b)) return MCTL_RANGE;
    }
    uint16_t kv_a_m, kv_b_m;
    if (!Motor_SpeedGetFeedforward(&kv_a_m, &kv_b_m)) return MCTL_NOT_READY;
    (void)snprintf(p->last_reply, sizeof p->last_reply,
                   "MCTL,1,%lu,%s,OK,%u,%u\n", (unsigned long)id, actions[action],
                   (unsigned)kv_a_m, (unsigned)kv_b_m);
    return 0;
}

static MotorTestError speed_reply(MotorTestProtocol *p, uint32_t id, uint32_t now_us)
{
    MotorSpeedSample sample;
    if (!Motor_SpeedReadLatest(now_us, &sample)) return MCTL_NOT_READY;
    bool valid = sample.encoder_status == ENCODER_SPEED_READY;
    const float rpm[] = {
        sample.target_a_rpm, valid ? sample.speed.rpm_1 : 0.0f, valid ? sample.speed.filtered_rpm_1 : 0.0f,
        sample.target_b_rpm, valid ? sample.speed.rpm_2 : 0.0f, valid ? sample.speed.filtered_rpm_2 : 0.0f,
    };
    long speed_um_s[6];
    for (unsigned i = 0; i < sizeof rpm / sizeof rpm[0]; ++i) {
        /* Match the MPID RPM range to keep the converted values in signed 32 bits. */
        if (!(rpm[i] >= -100000.0f && rpm[i] <= 100000.0f)) return MCTL_RANGE;
        speed_um_s[i] = scaled(Encoder_RpmToMps(rpm[i]), 1000000.0f);
    }
    (void)snprintf(p->last_reply, sizeof p->last_reply,
        "MCTL,1,%lu,GETSPEED,OK,%lu,%lu,%u,%u,%ld,%ld,%ld,%ld,%ld,%ld\n",
        (unsigned long)id, (unsigned long)sample.speed.time_us, (unsigned long)sample.speed.interval_us,
        (unsigned)sample.encoder_status, ENCODER_WHEEL_DIAMETER_MM,
        speed_um_s[0], speed_um_s[1], speed_um_s[2], speed_um_s[3], speed_um_s[4], speed_um_s[5]);
    return 0;
}

static MotorTestError execute(MotorTestProtocol *p, uint32_t id, MotorTestAction action,
                              const char *const *fields, unsigned count, uint32_t now_us, bool imu_busy)
{
    /* 命令先做互斥/范围检查，再进入模块接口；错误码供上位机直接展示。 */
    if (action == STOP || action == STATUS) {
        state_reply(p->last_reply, sizeof p->last_reply, id, action, now_us);
        return 0;
    }
    if (action == SEQCLEAR || action == SEQADD || action == SEQSTART) {
        MotorSpeedState sequence_state;
        if (!Motor_SpeedReadState(now_us, &sequence_state)) return MCTL_NOT_READY;
        if (sequence_state.running || Motion_IsRunning()) return MCTL_RUNNING;
        if (action == SEQCLEAR) {
            if (!Motion_SeqClear()) return MCTL_RUNNING;
        } else if (action == SEQADD) {
            MotionSeqStep step = {0};
            if (!parse_sequence_step_type(fields[4], &step.type)) return MCTL_BAD_FORMAT;
            if (step.type == SEQ_STEP_MOVE) {
                if (!signed_integer(fields[5], &step.distance_mm) ||
                    !number(fields[6], &step.speed_cms)) return MCTL_BAD_FORMAT;
            } else if (step.type == SEQ_STEP_TURN) {
                if (!signed_integer(fields[5], &step.delta_cdeg) ||
                    !number(fields[6], &step.max_rpm)) return MCTL_BAD_FORMAT;
            } else if (step.type == SEQ_STEP_ARC) {
                if (!signed_integer(fields[5], &step.arc_radius_mm) ||
                    !signed_integer(fields[6], &step.delta_cdeg) ||
                    !signed_integer(fields[7], &step.arc_speed_cms)) return MCTL_BAD_FORMAT;
            } else if (step.type == SEQ_STEP_TRACK) {
                step.corner_advance_mm = 70U;
                if (!number(fields[5], &step.track_speed_cms) ||
                    !number(fields[6], &step.track_kp_c) ||
                    !number(fields[7], &step.track_kd_c) ||
                    !number(fields[8], &step.track_flags) ||
                    !number(fields[9], &step.track_lost_ms) ||
                    !number(fields[10], &step.stop_junctions)) return MCTL_BAD_FORMAT;
                if (count == 12U && !number(fields[11], &step.corner_advance_mm))
                    return MCTL_BAD_FORMAT;
            } else if (!number(fields[5], &step.duration_ms)) {
                return MCTL_BAD_FORMAT;
            }
            if (!Motion_SeqAddStep(&step)) return MCTL_RANGE;
        } else {
            if (imu_busy) return MCTL_IMU_BUSY;
            if (!sequence_state.feedback_ready ||
                sequence_state.encoder_status != ENCODER_SPEED_READY) return MCTL_FEEDBACK;
            if (!Motion_SeqStart(now_us)) return MCTL_NOT_READY;
        }
        state_reply(p->last_reply, sizeof p->last_reply, id, action, now_us);
        return 0;
    }
    if (action == SAVE && Motion_IsRunning()) return MCTL_RUNNING;
    if (action == SAVE || action == GETSTORE) {
        return storage_command(p, id, action, now_us, imu_busy);
    }
    if (action == GETSPEED) {
        return speed_reply(p, id, now_us);
    }
    if (action == GETFF || action == SETFF) {
        return feedforward_command(p, id, now_us, action, fields);
    }
    if (action == GETTRKGYRO || action == SETTRKGYRO) {
        if (action == SETTRKGYRO) {
            uint32_t kd_m = 0U;
            if (!number(fields[4], &kd_m)) return MCTL_BAD_FORMAT;
            if (kd_m > 1000U) return MCTL_RANGE;
            MotorSpeedState trk_state;
            if (!Motor_SpeedReadState(now_us, &trk_state)) return MCTL_NOT_READY;
            if (trk_state.running || Motion_IsRunning()) return MCTL_RUNNING;
            LineTrack_SetGyroKd((float)kd_m / 1000.0f);
        }
        long cur_kd_m = scaled(LineTrack_GetGyroKd(), 1000.0f);
        (void)snprintf(p->last_reply, sizeof p->last_reply,
                       "MCTL,1,%lu,%s,OK,%ld\n", (unsigned long)id, actions[action], cur_kd_m);
        return 0;
    }
    MotorSpeedState state;
    MotorSpeedConfig c;
    if (!Motor_SpeedReadState(now_us, &state) || !Motor_SpeedReadConfig(&c)) return MCTL_NOT_READY;
    if (action == TARGET) {
        if (Motion_IsRunning()) return MCTL_RUNNING;
        MotorDeadzoneProbeInfo probe;
        if (Motor_DeadzoneProbeRead(&probe) && probe.state == MOTOR_DZ_PROBE_RUNNING)
            return MCTL_RUNNING;
        MotorStepIdInfo step_id;
        if (Motor_StepIdRead(&step_id) && step_id.state == MOTOR_STEP_ID_RUNNING)
            return MCTL_RUNNING;
        MotorTurnProbeInfo turn_probe;
        if (Motor_HeadingDirProbeRead(&turn_probe) &&
            turn_probe.state == MOTOR_TURN_PROBE_RUNNING) return MCTL_RUNNING;
        float a, b;
        if (!centirpm(fields[4], &a) || !centirpm(fields[5], &b) ||
            !Motor_SpeedSetTargets(a, b)) return MCTL_RANGE;
    } else if (action == START) {
        if (imu_busy) return MCTL_IMU_BUSY;
        if (state.running || Motion_IsRunning()) return MCTL_RUNNING;
        if (!state.feedback_ready) return MCTL_FEEDBACK;
        if (state.target_a_rpm == 0.0f && state.target_b_rpm == 0.0f) return MCTL_ZERO_TARGET;
        if (!Motor_SpeedStart(now_us)) return MCTL_FEEDBACK;
    } else if (action == PROBEDZ) {
        if (imu_busy) return MCTL_IMU_BUSY;
        if (state.running || Motion_IsRunning()) return MCTL_RUNNING;
        if (!state.feedback_ready) return MCTL_FEEDBACK;
        if (!Motor_DeadzoneProbeStart(now_us)) return MCTL_RANGE;
    } else if (action == STEPID) {
        if (imu_busy) return MCTL_IMU_BUSY;
        if (state.running || Motion_IsRunning()) return MCTL_RUNNING;
        if (!state.feedback_ready) return MCTL_FEEDBACK;
        uint32_t base_delta, step_delta;
        if (!number(fields[4], &base_delta) || !number(fields[5], &step_delta))
            return MCTL_BAD_FORMAT;
        if (base_delta > UINT16_MAX || step_delta > UINT16_MAX) return MCTL_RANGE;
        if (!Motor_StepIdStart(now_us, (uint16_t)base_delta, (uint16_t)step_delta))
            return MCTL_RANGE;
    } else if (action == PROBETURN) {
        if (imu_busy) return MCTL_IMU_BUSY;
        if (state.running || Motion_IsRunning()) return MCTL_RUNNING;
        if (!state.feedback_ready) return MCTL_FEEDBACK;
        if (!Motor_HeadingDirProbeStart(now_us)) return MCTL_FEEDBACK;
    } else if (action == ODOMRESET) {
        if (Motion_IsRunning() || state.running) return MCTL_RUNNING;
        if (!Motion_ResetOdometry(p->yaw_deg, p->imu_valid)) return MCTL_RUNNING;
    } else if (action == MOVE) {
        int32_t distance_mm;
        uint32_t speed_cms;
        int32_t target_yaw_cdeg = 0;
        const bool has_target_yaw = (count == 7U);
        if (imu_busy) return MCTL_IMU_BUSY;
        if (Motion_IsRunning() || state.running) return MCTL_RUNNING;
        if (!state.feedback_ready) return MCTL_FEEDBACK;
        if (!signed_integer(fields[4], &distance_mm) || !number(fields[5], &speed_cms))
            return MCTL_BAD_FORMAT;
        if (has_target_yaw) {
            if (!signed_integer(fields[6], &target_yaw_cdeg)) return MCTL_BAD_FORMAT;
            if (!p->imu_valid) return MCTL_FEEDBACK;
        }
        if (!Motion_StartMoveWithHeading(distance_mm, speed_cms, has_target_yaw,
                                         target_yaw_cdeg, now_us)) return MCTL_RANGE;
    } else if (action == TURN) {
        int32_t delta_cdeg;
        uint32_t max_rpm;
        if (imu_busy) return MCTL_IMU_BUSY;
        if (Motion_IsRunning() || state.running) return MCTL_RUNNING;
        if (!state.feedback_ready) return MCTL_FEEDBACK;
        if (!signed_integer(fields[4], &delta_cdeg) || !number(fields[5], &max_rpm))
            return MCTL_BAD_FORMAT;
        if (!p->imu_valid) return MCTL_FEEDBACK;
        if (!Motion_StartTurn(delta_cdeg, max_rpm, now_us, p->yaw_deg,
                              p->attitude_losses, p->imu_valid)) return MCTL_RANGE;
    } else if (action == ARC) {
        int32_t radius_mm, delta_cdeg, speed_cms;
        if (imu_busy) return MCTL_IMU_BUSY;
        if (Motion_IsRunning() || state.running) return MCTL_RUNNING;
        if (!state.feedback_ready) return MCTL_FEEDBACK;
        if (!signed_integer(fields[4], &radius_mm) ||
            !signed_integer(fields[5], &delta_cdeg) ||
            !signed_integer(fields[6], &speed_cms))
            return MCTL_BAD_FORMAT;
        if (!p->imu_valid) return MCTL_FEEDBACK;
        if (!Motion_StartArc(radius_mm, delta_cdeg, speed_cms, now_us, p->yaw_deg,
                             p->attitude_losses, p->imu_valid)) return MCTL_RANGE;
    } else if (action == TRACK) {
        uint32_t speed_cms, kp_c, kd_c, flags, lost_ms, stop_junctions;
        uint32_t corner_advance_mm = 70U;
        if (imu_busy) return MCTL_IMU_BUSY;
        if (state.running || Motion_IsRunning()) return MCTL_RUNNING;
        if (!state.feedback_ready || state.encoder_status != ENCODER_SPEED_READY)
            return MCTL_FEEDBACK;
        if (!number(fields[4], &speed_cms) || !number(fields[5], &kp_c) ||
            !number(fields[6], &kd_c) || !number(fields[7], &flags) ||
            !number(fields[8], &lost_ms) || !number(fields[9], &stop_junctions))
            return MCTL_BAD_FORMAT;
        if (count == 11U && !number(fields[10], &corner_advance_mm))
            return MCTL_BAD_FORMAT;
        if (speed_cms < 3U || speed_cms > 100U || kp_c > 5000U || kd_c > 2000U ||
            flags > 31U || (flags & 24U) == 24U ||
            lost_ms < 100U || lost_ms > 3000U || stop_junctions > 20U ||
            corner_advance_mm > 200U)
            return MCTL_RANGE;
        if (!Motion_StartTrackEx(speed_cms, kp_c, kd_c, flags, lost_ms,
                                 stop_junctions, corner_advance_mm, now_us))
            return MCTL_NOT_READY;
    } else if (action == GETPID || action == SETPID) {
        if (action == SETPID) {
            if (state.running || Motion_IsRunning()) return MCTL_RUNNING;
            MotorTestError error = write_pid(fields);
            if (error) return error;
            (void)Motor_SpeedReadConfig(&c);
        }
        pid_reply(p, id, action, c.pid);
        return 0;
    } else if (action == GETDZ || action == SETDZ) {
        if (action == SETDZ) {
            if (state.running || Motion_IsRunning()) return MCTL_RUNNING;
            MotorTestError error = write_deadzone(fields, &c);
            if (error) return error;
        }
        (void)snprintf(p->last_reply, sizeof p->last_reply, "MCTL,1,%lu,%s,OK,%u,%u,%u,%u\n",
            (unsigned long)id, actions[action], (unsigned)c.deadzone.a_forward, (unsigned)c.deadzone.a_reverse,
            (unsigned)c.deadzone.b_forward, (unsigned)c.deadzone.b_reverse);
        return 0;
    } else if (action == GETENC || action == SETENC) {
        if (action == SETENC) {
            if (state.running || Motion_IsRunning()) return MCTL_RUNNING;
            MotorTestError error = write_encoder(p, fields, &c, now_us);
            if (error) return error;
        }
        if (!encoder_reply(p, id, action, &c)) return MCTL_NOT_READY;
        return 0;
    } else {
        return MCTL_BAD_ACTION;
    }
    state_reply(p->last_reply, sizeof p->last_reply, id, action, now_us);
    return 0;
}

static void command(MotorTestProtocol *p, uint32_t now_us, bool imu_busy, bool reply_slot)
{
    char line[sizeof p->input];
    memcpy(line, p->input, p->length + 1U);
    const char *fields[12] = {line};
    unsigned count = 1;
    bool extra = false;
    for (char *q = line; *q; ++q) {
        if (*q == ',') {
            *q = '\0';
            if (count == sizeof fields / sizeof fields[0]) {
                extra = true;
                break;
            }
            fields[count++] = q + 1;
        }
    }
    uint32_t id, version;
    if (count < 4U || strcmp(fields[0], "MCTL") || !number(fields[2], &id)) {
        if (reply_slot) reject(p, 0, UNKNOWN, MCTL_BAD_FORMAT);
        return;
    }
    MotorTestAction action = parse_action(fields[3]);
    if (!number(fields[1], &version) || version != 1U) {
        if (reply_slot) reject(p, id, action, MCTL_BAD_VERSION);
        return;
    }
    if (action == PING) {
        if (id == 0U && count == 4U && !extra) (void)Motor_SpeedKeepAlive(now_us);
        else if (reply_slot) reject(p, id, action, MCTL_BAD_FORMAT);
        return;
    }
    if (id == 0U) {
        if (reply_slot) reject(p, id, action, MCTL_BAD_FORMAT);
        return;
    }
    unsigned expected = 4U;
    if (action == TARGET || action == STEPID || action == MOVE || action == TURN) expected = 6U;
    if (action == ARC) expected = 7U;
    if (action == SETPID) expected = 10U;
    if (action == SETFF) expected = 6U;
    if (action == SETENC || action == SETDZ) expected = 8U;
    if (action == TRACK) expected = 10U;
    if (action == SETTRKGYRO) expected = 5U;
    if (action == SEQADD) {
        if (count > 4U && strcmp(fields[4], "TRACK") == 0) expected = 11U;
        else if (count > 4U && (strcmp(fields[4], "MOVE") == 0 ||
                                strcmp(fields[4], "TURN") == 0)) expected = 7U;
        else if (count > 4U && strcmp(fields[4], "WAIT") == 0) expected = 6U;
        else if (count > 4U && strcmp(fields[4], "ARC") == 0) expected = 8U;
        else expected = 0U;
    }
    bool valid_shape = !extra && (count == expected ||
                                 (action == MOVE && count == 7U) ||
                                 (action == TRACK && count == 11U) ||
                                 (action == SEQADD && expected == 11U && count == 12U));
    /* STOP remains effective even if its ID is stale or the reply queue is full. */
    if (action == STOP && valid_shape) {
        Motion_Abort(MOTION_REASON_STOPPED);
        Motor_SpeedStop();
        (void)Motor_SpeedSetTargets(0.0f, 0.0f);
    }
    if (!reply_slot) return;
    if (id == p->last_id && strcmp(p->input, p->last_command) == 0) {
        emit(p, p->last_reply);
        return;
    }
    uint32_t advance = id - p->last_id;
    if (p->last_id != 0U && (advance == 0U || advance >= 0x80000000U)) {
        if (action == STOP && valid_shape) {
            char reply[128];
            state_reply(reply, sizeof reply, id, STOP, now_us);
            emit(p, reply);
        } else reject(p, id, action, MCTL_OLD_ID);
        return;
    }
    p->last_id = id;
    memcpy(p->last_command, p->input, p->length + 1U);
    MotorTestError error = valid_shape ? execute(p, id, action, fields, count, now_us, imu_busy) : MCTL_BAD_FORMAT;
    if (error) format_error(p->last_reply, sizeof p->last_reply, id, action, error);
    emit(p, p->last_reply);
}

void MotorTest_Init(MotorTestProtocol *p, MotorTestSend send, void *context,
                    bool invert_a, bool invert_b, MotorStore *store)
{
    *p = (MotorTestProtocol){
        .send = send, .context = context, .invert_a = invert_a, .invert_b = invert_b, .store = store,
    };
}

void MotorTest_ResetInput(MotorTestProtocol *p)
{
    p->length = 0;
    p->overflow = false;
}

void MotorTest_SetImuState(MotorTestProtocol *p, float yaw_deg, float gz_dps,
                           uint32_t attitude_losses, bool valid)
{
    p->yaw_deg = yaw_deg;
    p->gz_dps = gz_dps;
    p->attitude_losses = attitude_losses;
    p->imu_valid = valid;
}

void MotorTest_Receive(MotorTestProtocol *p, uint8_t byte, uint32_t now_us,
                       bool imu_busy, bool reply_slot)
{
    if (byte == '\n') {
        if (p->overflow) {
            if (reply_slot) reject(p, 0, UNKNOWN, MCTL_BAD_FORMAT);
        } else if (p->length != 0U) {
            if (p->input[p->length - 1U] == '\r') --p->length;
            if (p->length != 0U) {
                p->input[p->length] = '\0';
                command(p, now_us, imu_busy, reply_slot);
            }
        }
        MotorTest_ResetInput(p);
    } else if (!p->overflow) {
        if (p->length >= sizeof p->input - 1U || (byte < ' ' && byte != '\r') || byte > '~') {
            p->overflow = true;
        } else {
            p->input[p->length++] = (char)byte;
        }
    }
}
