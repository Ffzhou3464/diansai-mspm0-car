#include "motor.h"
#include "motion.h"

#include <math.h>
#include <stdio.h>

#if defined(MOTOR_HEADING_HOST_TEST) || defined(MOTOR_DZ_PROBE_HOST_TEST) || \
    defined(MOTOR_STEP_ID_HOST_TEST) || defined(MOTOR_TURN_PROBE_HOST_TEST)
static bool initialized;
static bool enabled;
unsigned motor_test_stop_calls;

const MotorConfig Motor_BoardConfig = {0};

bool Motor_Init(const MotorConfig *config)
{
    (void)config;
    initialized = true;
    return true;
}

void Motor_Enable(bool enable)
{
    enabled = enable;
}

void Motor_SetSpeed(int32_t duty_a, int32_t duty_b)
{
    (void)duty_a;
    (void)duty_b;
}

void Motor_Stop(void)
{
    ++motor_test_stop_calls;
}
#else
/* 地猛星核心板丝印对应拓展板 J1/J2 排母，也可从等网的 J3/J4 引出。
 * J_CTRL-1..7 依次接 B19/A02/A23/A27/B20/B24/A22。
 * 走 IO 扩展排针时依次接 J3-12/J3-15/J4-6/J4-2/J3-13/J3-14/J4-7。 */
const MotorConfig Motor_BoardConfig = {
    .pwma = {TIMG6, DL_TIMER_CC_1_INDEX, IOMUX_PINCM47, IOMUX_PINCM47_PF_TIMG6_CCP1, CPUCLK_FREQ},
    .ain1 = {GPIOB, DL_GPIO_PIN_20, IOMUX_PINCM48},
    .ain2 = {GPIOB, DL_GPIO_PIN_24, IOMUX_PINCM52},
    .pwmb = {TIMG7, DL_TIMER_CC_1_INDEX, IOMUX_PINCM45, IOMUX_PINCM45_PF_TIMG7_CCP1, CPUCLK_FREQ},
    .bin1 = {GPIOA, DL_GPIO_PIN_23, IOMUX_PINCM53},
    .bin2 = {GPIOA, DL_GPIO_PIN_2, IOMUX_PINCM7},
    .stby = {GPIOA, DL_GPIO_PIN_27, IOMUX_PINCM60},
    .invert_a = true,
    .invert_b = true,
};

typedef enum {
    MOTOR_REVERSE = -1,
    MOTOR_COAST = 0,
    MOTOR_FORWARD = 1,
    MOTOR_BRAKE = 2,
} MotorMode;

typedef struct {
    MotorPwm pwm;
    MotorGpio in1;
    MotorGpio in2;
    bool invert;
    MotorMode mode;
} MotorChannel;

static MotorChannel motor_a;
static MotorChannel motor_b;
static MotorGpio standby;
static bool initialized;
static bool enabled;

static bool valid_gpio(MotorGpio gpio)
{
    return (gpio.port == GPIOA || gpio.port == GPIOB) && gpio.pin != 0U &&
           (gpio.pin & (gpio.pin - 1U)) == 0U && gpio.iomux <= IOMUX_PINCM60;
}

static bool valid_pwm(MotorPwm pwm)
{
    if (pwm.timer != TIMA0 && pwm.timer != TIMA1 && pwm.timer != TIMG0 &&
        pwm.timer != TIMG6 && pwm.timer != TIMG7 && pwm.timer != TIMG8) {
        return false;
    }
    DL_TIMER_CC_INDEX last = pwm.timer == TIMA0 ? DL_TIMER_CC_3_INDEX : DL_TIMER_CC_1_INDEX;
    return (unsigned)pwm.cc <= (unsigned)last && pwm.iomux <= IOMUX_PINCM60 &&
           pwm.function > 1U && pwm.function <= 15U &&
           pwm.bus_hz >= MOTOR_PWM_HZ * MOTOR_MAX_DUTY &&
           pwm.bus_hz <= CPUCLK_FREQ && (pwm.bus_hz % MOTOR_PWM_HZ) == 0U;
}

static bool valid_config(const MotorConfig *config)
{
    if (!config || !valid_pwm(config->pwma) || !valid_pwm(config->pwmb)) {
        return false;
    }
    if (config->pwma.timer == config->pwmb.timer &&
        (config->pwma.cc == config->pwmb.cc || config->pwma.bus_hz != config->pwmb.bus_hz)) {
        return false;
    }

    const MotorGpio gpios[] = {config->ain1, config->ain2, config->bin1, config->bin2, config->stby};
    const uint32_t muxes[] = {config->pwma.iomux, config->pwmb.iomux, config->ain1.iomux,
                             config->ain2.iomux, config->bin1.iomux, config->bin2.iomux,
                             config->stby.iomux};
    for (unsigned i = 0; i < sizeof gpios / sizeof gpios[0]; ++i) {
        if (!valid_gpio(gpios[i])) {
            return false;
        }
        for (unsigned j = 0; j < i; ++j) {
            if (gpios[i].port == gpios[j].port && gpios[i].pin == gpios[j].pin) {
                return false;
            }
        }
    }
    for (unsigned i = 0; i < sizeof muxes / sizeof muxes[0]; ++i) {
        for (unsigned j = 0; j < i; ++j) {
            if (muxes[i] == muxes[j]) {
                return false;
            }
        }
    }
    return true;
}

static void init_low(MotorGpio gpio)
{
    DL_GPIO_clearPins(gpio.port, gpio.pin);
    DL_GPIO_initDigitalOutput(gpio.iomux);
    DL_GPIO_enableOutput(gpio.port, gpio.pin);
}

static void force_pwm(MotorPwm pwm, DL_TIMER_FORCE_OUT force)
{
    DL_Timer_overrideCCPOut(pwm.timer, force, DL_TIMER_FORCE_CMPL_OUT_DISABLED, pwm.cc);
}

static void init_timer(MotorPwm pwm, uint32_t outputs)
{
    const DL_Timer_ClockConfig clock = {
        .clockSel = DL_TIMER_CLOCK_BUSCLK,
        .divideRatio = DL_TIMER_CLOCK_DIVIDE_1,
        .prescale = 0,
    };
    const DL_Timer_PWMConfig config = {
        .pwmMode = DL_TIMER_PWM_MODE_EDGE_ALIGN,
        .period = pwm.bus_hz / MOTOR_PWM_HZ,
        .isTimerWithFourCC = (pwm.timer == TIMA0),
        .startTimer = DL_TIMER_STOP,
    };
    DL_Timer_reset(pwm.timer);
    DL_Timer_enablePower(pwm.timer);
    delay_cycles(POWER_STARTUP_DELAY);
    DL_Timer_setClockConfig(pwm.timer, &clock);
    DL_Timer_initPWMMode(pwm.timer, &config);
    DL_Timer_enableClock(pwm.timer);
    DL_Timer_setCCPDirection(pwm.timer, outputs);
}

static void init_channel(MotorChannel *channel)
{
    MotorPwm pwm = channel->pwm;
    DL_Timer_setCaptCompUpdateMethod(pwm.timer, DL_TIMER_CC_UPDATE_METHOD_ZERO_EVT, pwm.cc);
    force_pwm(pwm, DL_TIMER_FORCE_OUT_HIGH); /* IN1=IN2=0，滑行。 */
    DL_GPIO_initPeripheralOutputFunction(pwm.iomux, pwm.function);
}

bool Motor_Init(const MotorConfig *config)
{
    if (initialized || !valid_config(config)) {
        return false;
    }

    standby = config->stby;
    motor_a = (MotorChannel){config->pwma, config->ain1, config->ain2, config->invert_a, MOTOR_COAST};
    motor_b = (MotorChannel){config->pwmb, config->bin1, config->bin2, config->invert_b, MOTOR_COAST};
    init_low(standby);
    init_low(motor_a.in1);
    init_low(motor_a.in2);
    init_low(motor_b.in1);
    init_low(motor_b.in2);

    uint32_t output_a = DL_TIMER_CC0_OUTPUT << (unsigned)motor_a.pwm.cc;
    uint32_t output_b = DL_TIMER_CC0_OUTPUT << (unsigned)motor_b.pwm.cc;
    bool shared_timer = motor_a.pwm.timer == motor_b.pwm.timer;
    init_timer(motor_a.pwm, shared_timer ? output_a | output_b : output_a);
    if (!shared_timer) {
        init_timer(motor_b.pwm, output_b);
    }
    init_channel(&motor_a);
    init_channel(&motor_b);
    DL_Timer_startCounter(motor_a.pwm.timer);
    if (!shared_timer) {
        DL_Timer_startCounter(motor_b.pwm.timer);
    }
    initialized = true;
    return true;
}

static void apply_output(MotorChannel *channel, MotorMode mode, uint32_t duty)
{
    MotorPwm pwm = channel->pwm;
    bool changed = mode != channel->mode;
    if (changed) {
        /* 先压低 PWM，再更新两个方向位，避免沿用上一方向的占空比。 */
        DL_Timer_setCaptCompActUpdateMethod(pwm.timer, DL_TIMER_CCACT_UPDATE_METHOD_IMMEDIATE, pwm.cc);
        force_pwm(pwm, DL_TIMER_FORCE_OUT_LOW);
        DL_GPIO_clearPins(channel->in1.port, channel->in1.pin);
        DL_GPIO_clearPins(channel->in2.port, channel->in2.pin);
        if (mode == MOTOR_FORWARD || mode == MOTOR_BRAKE) {
            DL_GPIO_setPins(channel->in1.port, channel->in1.pin);
        }
        if (mode == MOTOR_REVERSE || mode == MOTOR_BRAKE) {
            DL_GPIO_setPins(channel->in2.port, channel->in2.pin);
        }
        channel->mode = mode;
    }
    if (mode == MOTOR_COAST) {
        if (changed) {
            force_pwm(pwm, DL_TIMER_FORCE_OUT_HIGH);
        }
        return;
    }
    if (mode == MOTOR_BRAKE) {
        return;
    }

    uint32_t period = pwm.bus_hz / MOTOR_PWM_HZ;
    uint32_t high_ticks = (period * duty) / MOTOR_MAX_DUTY;
    /* 递减计数，LOAD 时置高，向下匹配时拉低。100% 时比较值在计数范围外。 */
    uint32_t compare = high_ticks == period ? period : period - 1U - high_ticks;
    DL_Timer_setCaptureCompareValue(pwm.timer, compare, pwm.cc);
    if (changed) {
        /* 先提交新比较值。PWM 解除强制低电平与比较值都在周期边界生效。 */
        DL_Timer_setCaptCompActUpdateMethod(pwm.timer, DL_TIMER_CCACT_UPDATE_METHOD_ZERO_EVT, pwm.cc);
        force_pwm(pwm, DL_TIMER_FORCE_OUT_DISABLED);
    }
}

static void set_duty(MotorChannel *channel, int32_t duty)
{
    if (duty > MOTOR_MAX_DUTY) {
        duty = MOTOR_MAX_DUTY;
    } else if (duty < -MOTOR_MAX_DUTY) {
        duty = -MOTOR_MAX_DUTY;
    }
    if (channel->invert) {
        duty = -duty;
    }
    if (duty > 0) {
        apply_output(channel, MOTOR_FORWARD, (uint32_t)duty);
    } else if (duty < 0) {
        apply_output(channel, MOTOR_REVERSE, (uint32_t)-duty);
    } else {
        apply_output(channel, MOTOR_COAST, 0U);
    }
}

void Motor_Enable(bool enable)
{
    if (!initialized || enabled == enable) {
        return;
    }
    if (enable) {
        DL_GPIO_setPins(standby.port, standby.pin);
    } else {
        DL_GPIO_clearPins(standby.port, standby.pin);
        apply_output(&motor_a, MOTOR_COAST, 0U);
        apply_output(&motor_b, MOTOR_COAST, 0U);
    }
    enabled = enable;
}

void Motor_SetSpeed(int32_t duty_a, int32_t duty_b)
{
    if (enabled) {
        set_duty(&motor_a, duty_a);
        set_duty(&motor_b, duty_b);
    }
}

void Motor_Stop(void)
{
    if (enabled) {
        apply_output(&motor_a, MOTOR_BRAKE, 0U);
        apply_output(&motor_b, MOTOR_BRAKE, 0U);
    }
}
#endif

#define FEEDBACK_TIMEOUT_US 500000U
#define SPEED_ACCEL_RPM_PER_S 120.0f
#define SPEED_DECEL_RPM_PER_S 180.0f
#define SPEED_REVERSE_MAX_RPM 5.0f
#define PWM_RISE_PERMILLE_PER_S 2000.0f /* 10 ms 步进 20‰，从 0 起步到 200‰ 约需 100 ms */
#define PWM_FALL_PERMILLE_PER_S 1800.0f /* 与上升斜率基本对称，消除弯道内轮降速与刹停滞后 */
#define HEADING_KP_RPM_PER_DEG 0.35f
#define HEADING_KI_RPM_PER_DEG_S 0.08f
#define HEADING_KD_RPM_PER_DPS 0.12f
#define HEADING_MAX_TRIM_RPM 8.0f
#define HEADING_MAX_TRIM_RATIO 0.35f
#define HEADING_INTEGRAL_LIMIT_RPM 2.5f

#define SPEED_FF_DEFAULT_COULOMB_RATIO 0.55f
#define SPEED_FF_DEFAULT_KV_PERMILLE_PER_RPM 2.80f
#define SPEED_FF_STATIC_ASSIST_MAX_US 40000U
#define SPEED_PID_PROP_WEIGHT_B 0.70f
#define SPEED_CONTINUOUS_ZERO_MAX_RPM 30.0f
#define ENC_SYNC_KP_RPM_PER_REV 60.0f
#define ENC_SYNC_MAX_TRIM_RPM 8.0f
#define ENC_SYNC_MAX_REV_ERR 0.50f

typedef struct {
    float coulomb_ratio;
    float kv_permille_per_rpm;
} MotorFeedforward;

typedef struct {
    float reference_rpm;
    float integral;
    float last_measurement;
    float filtered_d_rpm;
    float pwm;
    uint32_t feedback_wait_us;
    uint32_t stall_assist_us;
    int32_t feedback_progress;
    int32_t duty;
    int feedback_direction;
    int8_t control_direction;
} SpeedPid;

static MotorSpeedConfig speed_config;
static SpeedPid pid_a, pid_b;
static float target_a, target_b;
static uint32_t last_host_us;
static MotorSpeedFault speed_fault;
static MotorSpeedSample latest_speed;
static bool speed_initialized, speed_running;
static bool heading_hold_enabled = true;

static struct {
    float yaw_deg, gz_dps;
    uint32_t sample_us, attitude_losses;
    bool valid;
} heading;
static MotorHeadingMode heading_mode;
static float heading_start_deg;
static uint32_t heading_start_losses;
static float heading_integral;
static float heading_adaptive_gain = 1.0f;
static float heading_osc_level;
static int8_t heading_prev_sign;
static MotorFeedforward ff_a = {SPEED_FF_DEFAULT_COULOMB_RATIO, SPEED_FF_DEFAULT_KV_PERMILLE_PER_RPM};
static MotorFeedforward ff_b = {SPEED_FF_DEFAULT_COULOMB_RATIO, SPEED_FF_DEFAULT_KV_PERMILLE_PER_RPM};
static float enc_sync_rev_error;
static float steer_diff_rpm;
static float step_id_p1_sum_a, step_id_p1_sum_b, step_id_p2_sum_a, step_id_p2_sum_b;
static uint32_t step_id_p1_cnt, step_id_p2_cnt;
static MotorDeadzoneProbeInfo deadzone_probe;
static int32_t deadzone_progress;
static uint32_t deadzone_last_step_us, deadzone_wait_started_us, deadzone_last_encoder_us;
static uint16_t deadzone_max_duty;
static uint8_t deadzone_zero_frames, deadzone_limit_periods, deadzone_nonzero_streak;
static bool deadzone_waiting, deadzone_retry_stage, deadzone_telemetry_pending;
static MotorStepIdInfo step_id;
static int64_t step_id_progress_a, step_id_progress_b;
static uint32_t step_id_started_us, step_id_last_encoder_us;
static bool step_id_telemetry_pending;
static MotorTurnProbeInfo turn_probe;
static uint32_t turn_probe_started_us, turn_probe_last_step_us, turn_probe_last_encoder_us;
static uint32_t turn_probe_start_losses;
static float turn_probe_start_yaw;
static int32_t turn_probe_delta_a, turn_probe_delta_b;
static uint8_t turn_probe_gz_streak;
static uint16_t turn_probe_safe_duty, turn_probe_offset;
static bool turn_probe_telemetry_pending;

static bool deadzone_probe_running(void)
{
    return deadzone_probe.state == MOTOR_DZ_PROBE_RUNNING;
}

static bool step_id_running(void)
{
    return step_id.state == MOTOR_STEP_ID_RUNNING;
}

static bool turn_probe_running(void)
{
    return turn_probe.state == MOTOR_TURN_PROBE_RUNNING;
}

static bool motion_running(void)
{
    return speed_running || deadzone_probe_running() || step_id_running() || turn_probe_running();
}

static bool heading_is_fresh(uint32_t now_us);

static void deadzone_probe_duties(int32_t *duty_a, int32_t *duty_b)
{
    *duty_a = *duty_b = 0;
    if (!deadzone_probe_running() || deadzone_waiting || deadzone_probe.stage >= 4U) return;
    int32_t duty = (int32_t)deadzone_probe.current_duty;
    if ((deadzone_probe.stage & 1U) != 0U) duty = -duty;
    if (deadzone_probe.stage < 2U) *duty_a = duty;
    else *duty_b = duty;
}

static void step_id_duties(int32_t *duty_a, int32_t *duty_b)
{
    *duty_a = *duty_b = 0;
    if (!step_id_running()) return;
    *duty_a = step_id.phase == 2U ? (int32_t)step_id.high_a : (int32_t)step_id.low_a;
    *duty_b = step_id.phase == 2U ? (int32_t)step_id.high_b : (int32_t)step_id.low_b;
}

static int32_t turn_probe_wheel_duty(uint16_t deadzone)
{
    uint32_t duty = (uint32_t)deadzone + turn_probe_offset;
    if (duty > turn_probe_safe_duty) duty = turn_probe_safe_duty;
    return (int32_t)duty;
}

static void turn_probe_duties(int32_t *duty_a, int32_t *duty_b)
{
    *duty_a = *duty_b = 0;
    if (!turn_probe_running()) return;
    *duty_a = turn_probe_wheel_duty(speed_config.deadzone.a_forward);
    *duty_b = -turn_probe_wheel_duty(speed_config.deadzone.b_reverse);
}

static float limit_float(float value, float low, float high)
{
    if (value < low) {
        return low;
    }
    if (value > high) {
        return high;
    }
    return value;
}

static void heading_adaptive_reset(void)
{
    heading_adaptive_gain = 1.0f;
    heading_osc_level = 0.0f;
    heading_prev_sign = 0;
}

static bool valid_pid(MotorSpeedPidConfig pid)
{
    return isfinite(pid.kp) && pid.kp >= 0.0f &&
           isfinite(pid.ki) && pid.ki >= 0.0f &&
           isfinite(pid.kd) && pid.kd >= 0.0f &&
           (pid.kp > 0.0f || pid.ki > 0.0f) &&
           pid.duty_limit > 0U && pid.duty_limit <= MOTOR_MAX_DUTY &&
           isfinite(pid.rpm_limit) && pid.rpm_limit > 0.0f &&
           pid.rpm_limit <= MOTOR_MAX_TARGET_CRPM / 100.0f;
}

static bool valid_deadzone(MotorDeadzone deadzone, uint16_t duty_limit)
{
    return deadzone.a_forward < duty_limit && deadzone.a_reverse < duty_limit &&
           deadzone.b_forward < duty_limit && deadzone.b_reverse < duty_limit;
}

bool Motor_SpeedInit(const MotorSpeedConfig *config, uint32_t now_us)
{
    if (!initialized || enabled || !config || !valid_pid(config->pid) ||
        !valid_deadzone(config->deadzone, config->pid.duty_limit) ||
        config->host_timeout_us < ENCODER_SPEED_MAX_GAP_US ||
        config->host_timeout_us > INT32_MAX || !Encoder_SpeedInit(&config->encoder, now_us)) {
        return false;
    }
    speed_config = *config;
    pid_a = (SpeedPid){0};
    pid_b = (SpeedPid){0};
    target_a = 0.0f;
    target_b = 0.0f;
    speed_fault = MOTOR_SPEED_FAULT_NONE;
    heading_mode = MOTOR_HEADING_OFF;
    heading_integral = 0.0f;
    heading_adaptive_reset();
    heading_hold_enabled = true;
    enc_sync_rev_error = 0.0f;
    steer_diff_rpm = 0.0f;
    deadzone_probe = (MotorDeadzoneProbeInfo){.state = MOTOR_DZ_PROBE_IDLE};
    deadzone_progress = 0;
    deadzone_zero_frames = deadzone_limit_periods = 0U;
    deadzone_waiting = deadzone_retry_stage = deadzone_telemetry_pending = false;
    step_id = (MotorStepIdInfo){.state = MOTOR_STEP_ID_IDLE};
    step_id_progress_a = step_id_progress_b = 0;
    step_id_telemetry_pending = false;
    turn_probe = (MotorTurnProbeInfo){
        .state = MOTOR_TURN_PROBE_IDLE, .heading_invert = config->heading_invert,
    };
    turn_probe_telemetry_pending = false;
    latest_speed = (MotorSpeedSample){0};
    speed_initialized = true;
    return true;
}

static EncoderSpeedStatus current_encoder_status(uint32_t now_us)
{
    if (latest_speed.encoder_status == ENCODER_SPEED_READY &&
        now_us - latest_speed.speed.time_us > ENCODER_SPEED_MAX_GAP_US) {
        return ENCODER_SPEED_GAP;
    }
    return latest_speed.encoder_status;
}

static void deadzone_probe_finish(MotorDeadzoneProbeState state, MotorDeadzoneProbeFailure reason)
{
    if (!deadzone_probe_running()) return;
    Motor_SetSpeed(0, 0);
    Motor_Enable(false);
    deadzone_probe.current_duty = 0U;
    deadzone_waiting = false;
    deadzone_probe.state = state;
    deadzone_probe.fail_reason = reason;
    deadzone_telemetry_pending = true;
}

bool Motor_DeadzoneProbeStart(uint32_t now_us)
{
    if (!speed_initialized || motion_running() || enabled ||
        current_encoder_status(now_us) != ENCODER_SPEED_READY) {
        return false;
    }
    uint16_t safe_limit = speed_config.pid.duty_limit - 1U;
    if (safe_limit > 300U) safe_limit = 300U;
    if (safe_limit < 20U) return false;

    deadzone_probe = (MotorDeadzoneProbeInfo){
        .state = MOTOR_DZ_PROBE_RUNNING,
        .stage = 0U,
        .fail_reason = MOTOR_DZ_PROBE_REASON_NONE,
        .current_duty = 20U,
    };
    deadzone_probe.deadzone[0] = speed_config.deadzone.a_forward;
    deadzone_probe.deadzone[1] = speed_config.deadzone.a_reverse;
    deadzone_probe.deadzone[2] = speed_config.deadzone.b_forward;
    deadzone_probe.deadzone[3] = speed_config.deadzone.b_reverse;
    deadzone_progress = 0;
    deadzone_last_step_us = now_us;
    deadzone_wait_started_us = 0U;
    deadzone_last_encoder_us = latest_speed.speed.time_us;
    deadzone_zero_frames = deadzone_limit_periods = 0U;
    deadzone_nonzero_streak = 0U;
    deadzone_max_duty = safe_limit;
    deadzone_waiting = deadzone_retry_stage = false;
    deadzone_telemetry_pending = true;
    last_host_us = now_us;
    Motor_Enable(true);
    Motor_SetSpeed(20, 0);
    return true;
}

bool Motor_DeadzoneProbeRead(MotorDeadzoneProbeInfo *probe)
{
    if (!speed_initialized || !probe) return false;
    *probe = deadzone_probe;
    return true;
}

static void step_id_finish(MotorStepIdState state, MotorStepIdFailure reason)
{
    if (!step_id_running()) return;
    Motor_SetSpeed(0, 0);
    Motor_Enable(false);
    step_id.state = state;
    step_id.fail_reason = reason;
    step_id_telemetry_pending = true;
}

bool Motor_StepIdStart(uint32_t now_us, uint16_t base_delta, uint16_t step_delta)
{
    if (!speed_initialized || motion_running() || enabled ||
        current_encoder_status(now_us) != ENCODER_SPEED_READY || base_delta < 10U || step_delta < 40U) {
        return false;
    }

    uint32_t max_safe = speed_config.pid.duty_limit > 0U
        ? (uint32_t)speed_config.pid.duty_limit - 1U : 0U;
    if (max_safe > 600U) max_safe = 600U;
    const uint32_t low_a = (uint32_t)speed_config.deadzone.a_forward + base_delta;
    const uint32_t low_b = (uint32_t)speed_config.deadzone.b_forward + base_delta;
    const uint32_t high_a = low_a + step_delta;
    const uint32_t high_b = low_b + step_delta;
    if (high_a > max_safe || high_b > max_safe) return false;

    step_id = (MotorStepIdInfo){
        .state = MOTOR_STEP_ID_RUNNING,
        .phase = 1U,
        .fail_reason = MOTOR_STEP_ID_REASON_NONE,
        .low_a = (uint16_t)low_a,
        .high_a = (uint16_t)high_a,
        .low_b = (uint16_t)low_b,
        .high_b = (uint16_t)high_b,
        .step_t_us = 0U,
    };
    step_id_progress_a = step_id_progress_b = 0;
    step_id_p1_sum_a = step_id_p1_sum_b = step_id_p2_sum_a = step_id_p2_sum_b = 0.0f;
    step_id_p1_cnt = step_id_p2_cnt = 0U;
    step_id_started_us = now_us;
    step_id_last_encoder_us = latest_speed.speed.time_us;
    step_id_telemetry_pending = true;
    last_host_us = now_us;
    Motor_Enable(true);
    Motor_SetSpeed((int32_t)step_id.low_a, (int32_t)step_id.low_b);
    return true;
}

bool Motor_StepIdRead(MotorStepIdInfo *info)
{
    if (!speed_initialized || !info) return false;
    *info = step_id;
    return true;
}

static void turn_probe_finish(MotorTurnProbeState state, MotorTurnProbeFailure reason)
{
    if (!turn_probe_running()) return;
    Motor_SetSpeed(0, 0);
    Motor_Enable(false);
    turn_probe.current_duty = 0U;
    turn_probe.state = state;
    turn_probe.fail_reason = reason;
    turn_probe_telemetry_pending = true;
}

bool Motor_HeadingDirProbeStart(uint32_t now_us)
{
    if (!speed_initialized || motion_running() || enabled ||
        current_encoder_status(now_us) != ENCODER_SPEED_READY || !heading_is_fresh(now_us)) {
        return false;
    }
    uint16_t safe_limit = speed_config.pid.duty_limit - 1U;
    if (safe_limit > 260U) safe_limit = 260U;
    if (safe_limit < 20U) return false;

    turn_probe = (MotorTurnProbeInfo){
        .state = MOTOR_TURN_PROBE_RUNNING,
        .fail_reason = MOTOR_TURN_PROBE_REASON_NONE,
        .heading_invert = speed_config.heading_invert,
        .current_duty = 35U,
    };
    turn_probe_safe_duty = safe_limit;
    turn_probe_offset = 35U;
    turn_probe_started_us = turn_probe_last_step_us = now_us;
    turn_probe_last_encoder_us = latest_speed.speed.time_us;
    turn_probe_start_losses = heading.attitude_losses;
    turn_probe_start_yaw = heading.yaw_deg;
    turn_probe_delta_a = 0;
    turn_probe_delta_b = 0;
    turn_probe_gz_streak = 0U;
    last_host_us = now_us;
    turn_probe_telemetry_pending = true;
    Motor_Enable(true);
    int32_t duty_a, duty_b;
    turn_probe_duties(&duty_a, &duty_b);
    Motor_SetSpeed(duty_a, duty_b);
    return true;
}

bool Motor_HeadingDirProbeRead(MotorTurnProbeInfo *probe)
{
    if (!speed_initialized || !probe) return false;
    *probe = turn_probe;
    return true;
}

bool Motor_SpeedReadState(uint32_t now_us, MotorSpeedState *state)
{
    if (!speed_initialized || !state) {
        return false;
    }
    EncoderSpeedStatus status = current_encoder_status(now_us);
    int32_t duty_a = pid_a.duty, duty_b = pid_b.duty;
    if (deadzone_probe_running()) deadzone_probe_duties(&duty_a, &duty_b);
    else if (step_id_running()) step_id_duties(&duty_a, &duty_b);
    else if (turn_probe_running()) turn_probe_duties(&duty_a, &duty_b);
    *state = (MotorSpeedState){
        .running = motion_running(),
        .feedback_ready = status == ENCODER_SPEED_READY,
        .encoder_status = status,
        .fault = speed_fault, .target_a_rpm = target_a, .target_b_rpm = target_b,
        .duty_a = duty_a, .duty_b = duty_b,
    };
    return true;
}

bool Motor_SpeedReadLatest(uint32_t now_us, MotorSpeedSample *sample)
{
    if (!speed_initialized || !sample) {
        return false;
    }
    *sample = latest_speed;
    sample->encoder_status = current_encoder_status(now_us);
    sample->running = motion_running();
    if (deadzone_probe_running()) deadzone_probe_duties(&sample->duty_a, &sample->duty_b);
    else if (step_id_running()) step_id_duties(&sample->duty_a, &sample->duty_b);
    else if (turn_probe_running()) turn_probe_duties(&sample->duty_a, &sample->duty_b);
    return true;
}

bool Motor_SpeedReadConfig(MotorSpeedConfig *config)
{
    if (!speed_initialized || !config) {
        return false;
    }
    *config = speed_config;
    return true;
}

bool Motor_SpeedSetPid(const MotorSpeedPidConfig *pid)
{
    if (!speed_initialized || enabled || !pid || !valid_pid(*pid) ||
        !valid_deadzone(speed_config.deadzone, pid->duty_limit) ||
        fabsf(target_a) > pid->rpm_limit || fabsf(target_b) > pid->rpm_limit) {
        return false;
    }
    speed_config.pid = *pid;
    pid_a = (SpeedPid){0};
    pid_b = (SpeedPid){0};
    return true;
}

bool Motor_SpeedGetFeedforward(uint16_t *kv_a_m, uint16_t *kv_b_m)
{
    if (!kv_a_m || !kv_b_m) return false;
    *kv_a_m = (uint16_t)limit_float(ff_a.kv_permille_per_rpm * 1000.0f + 0.5f,
                                    MOTOR_STORE_KV_MIN_M, MOTOR_STORE_KV_MAX_M);
    *kv_b_m = (uint16_t)limit_float(ff_b.kv_permille_per_rpm * 1000.0f + 0.5f,
                                    MOTOR_STORE_KV_MIN_M, MOTOR_STORE_KV_MAX_M);
    return true;
}

bool Motor_SpeedSetFeedforward(uint16_t kv_a_m, uint16_t kv_b_m)
{
    if (enabled || motion_running() ||
        kv_a_m < MOTOR_STORE_KV_MIN_M || kv_a_m > MOTOR_STORE_KV_MAX_M ||
        kv_b_m < MOTOR_STORE_KV_MIN_M || kv_b_m > MOTOR_STORE_KV_MAX_M) {
        return false;
    }
    ff_a.kv_permille_per_rpm = (float)kv_a_m / 1000.0f;
    ff_b.kv_permille_per_rpm = (float)kv_b_m / 1000.0f;
    return true;
}

bool Motor_SpeedSetDeadzone(const MotorDeadzone *deadzone)
{
    if (!speed_initialized || enabled || !deadzone ||
        !valid_deadzone(*deadzone, speed_config.pid.duty_limit)) {
        return false;
    }
    speed_config.deadzone = *deadzone;
    return true;
}

bool Motor_SpeedSetEncoder(const EncoderSpeedConfig *config, bool invert_a, bool invert_b, uint32_t now_us)
{
    if (!speed_initialized || enabled || !config ||
        !isfinite(config->counts_per_rev_1) || config->counts_per_rev_1 < 1.0f ||
        !isfinite(config->counts_per_rev_2) || config->counts_per_rev_2 < 1.0f) {
        return false;
    }
    if (!Encoder_SpeedInit(config, now_us)) {
        return false;
    }
    Encoder_SetPolarity(invert_a, invert_b);
    /* Polarity changes can negate counts, so capture the baseline again. The
     * successful initialization above establishes that the encoder is ready. */
    (void)Encoder_SpeedInit(config, now_us);
    speed_config.encoder = *config;
    latest_speed = (MotorSpeedSample){0};
    return true;
}

static int target_direction(float target)
{
    return (target > 0.0f) - (target < 0.0f);
}

static bool heading_can_hold(float a, float b)
{
    return heading_hold_enabled && steer_diff_rpm == 0.0f && a != 0.0f && a == b;
}

static void release_heading_if_needed(void)
{
    if (speed_running && !heading_can_hold(target_a, target_b)) {
        heading_mode = MOTOR_HEADING_OFF;
        heading_integral = 0.0f;
    }
}

void Motor_SpeedSetHeading(float yaw_deg, float gz_dps, uint32_t sample_us,
                           uint32_t attitude_losses, bool valid)
{
    heading.yaw_deg = yaw_deg;
    heading.gz_dps = gz_dps;
    heading.sample_us = sample_us;
    heading.attitude_losses = attitude_losses;
    heading.valid = valid;
}

void Motor_SpeedSetHeadingHoldEnabled(bool allow_heading_hold)
{
    heading_hold_enabled = allow_heading_hold;
    release_heading_if_needed();
}

static bool heading_is_fresh(uint32_t now_us)
{
    return heading.valid && now_us - heading.sample_us <= MOTOR_HEADING_MAX_AGE_US &&
           isfinite(heading.yaw_deg) && isfinite(heading.gz_dps);
}

static long turn_probe_cdeg(float degrees)
{
    const float scaled = degrees * 100.0f;
    return (long)(scaled + (scaled < 0.0f ? -0.5f : 0.5f));
}

static int32_t turn_probe_min_encoder_counts(void)
{
    uint16_t cpr_1 = speed_config.encoder.counts_per_rev_1;
    uint16_t cpr_2 = speed_config.encoder.counts_per_rev_2;
    uint16_t cpr = (cpr_1 > 0U && cpr_2 > 0U) ? (cpr_1 < cpr_2 ? cpr_1 : cpr_2)
                 : (cpr_1 > 0U ? cpr_1 : (cpr_2 > 0U ? cpr_2 : 1768U));
    int32_t min_counts = (int32_t)(cpr / 120U);
    return min_counts > 12 ? min_counts : 12;
}

static void turn_probe_update(uint32_t now_us, const EncoderSpeedSample *speed)
{
    if (!turn_probe_running()) return;
    if (!heading_is_fresh(now_us) || heading.attitude_losses != turn_probe_start_losses) {
        turn_probe_finish(MOTOR_TURN_PROBE_FAILED, MOTOR_TURN_PROBE_REASON_IMU_UNAVAILABLE);
        return;
    }
    if (speed) {
        turn_probe_delta_a += speed->delta_1;
        turn_probe_delta_b += speed->delta_2;
    }
    const float delta_yaw = remainderf(heading.yaw_deg - turn_probe_start_yaw, 360.0f);
    if (!isfinite(delta_yaw)) {
        turn_probe_finish(MOTOR_TURN_PROBE_FAILED, MOTOR_TURN_PROBE_REASON_IMU_UNAVAILABLE);
        return;
    }
    if (fabsf(heading.gz_dps) > 1.0f && delta_yaw * heading.gz_dps > 0.0f) {
        if (turn_probe_gz_streak < 2U) ++turn_probe_gz_streak;
    } else {
        turn_probe_gz_streak = 0U;
    }
    turn_probe.delta_yaw_cdeg = (int32_t)turn_probe_cdeg(delta_yaw);
    if (fabsf(delta_yaw) >= 8.0f) {
        const int32_t min_counts = turn_probe_min_encoder_counts();
        const bool wheels_opposite =
            (turn_probe_delta_a >= min_counts && turn_probe_delta_b <= -min_counts) ||
            (turn_probe_delta_a <= -min_counts && turn_probe_delta_b >= min_counts);
        if (turn_probe_gz_streak >= 2U && wheels_opposite) {
            speed_config.heading_invert = delta_yaw > 0.0f;
            turn_probe.heading_invert = speed_config.heading_invert;
            turn_probe_finish(MOTOR_TURN_PROBE_DONE, MOTOR_TURN_PROBE_REASON_NONE);
            return;
        }
    }
    if (now_us - turn_probe_started_us >= 1500000U) {
        turn_probe_finish(MOTOR_TURN_PROBE_FAILED, MOTOR_TURN_PROBE_REASON_INSUFFICIENT_TURN);
        return;
    }
    if (now_us - turn_probe_last_step_us >= 120000U) {
        turn_probe_last_step_us = now_us;
        uint16_t next = (uint16_t)(turn_probe_offset + 10U);
        if (next > 260U) next = 260U;
        turn_probe_offset = next;
        turn_probe.current_duty = next;
        int32_t duty_a, duty_b;
        turn_probe_duties(&duty_a, &duty_b);
        Motor_SetSpeed(duty_a, duty_b);
        turn_probe_telemetry_pending = true;
    }
}

bool Motor_SpeedSetTargets(float target_a_rpm, float target_b_rpm)
{
    if (!speed_initialized || deadzone_probe_running() || step_id_running() ||
        turn_probe_running() || !isfinite(target_a_rpm) || !isfinite(target_b_rpm) ||
        fabsf(target_a_rpm) > speed_config.pid.rpm_limit ||
        fabsf(target_b_rpm) > speed_config.pid.rpm_limit) {
        return false;
    }
    if (target_a != target_a_rpm || target_b != target_b_rpm) {
        enc_sync_rev_error = 0.0f;
    }
    target_a = target_a_rpm;
    target_b = target_b_rpm;
    steer_diff_rpm = 0.0f;
    release_heading_if_needed();
    return true;
}

void Motor_SpeedSetSteerDiff(float diff_rpm)
{
    if (!isfinite(diff_rpm)) {
        steer_diff_rpm = 0.0f;
        return;
    }
    const float lim = speed_initialized ? speed_config.pid.rpm_limit : 0.0f;
    steer_diff_rpm = limit_float(diff_rpm, -lim, lim);
    release_heading_if_needed();
}

bool Motor_SpeedSetTargetsMps(float target_a_mps, float target_b_mps)
{
    return Motor_SpeedSetTargets(Encoder_MpsToRpm(target_a_mps), Encoder_MpsToRpm(target_b_mps));
}

static bool start_speed(uint32_t now_us, bool next_step)
{
    if (!speed_initialized || enabled || motion_running() ||
        current_encoder_status(now_us) != ENCODER_SPEED_READY) {
        return false;
    }
    if (next_step) {
        if (now_us - last_host_us >= speed_config.host_timeout_us) {
            speed_fault = MOTOR_SPEED_FAULT_HOST_TIMEOUT;
            return false;
        }
    } else {
        last_host_us = now_us;
    }
    speed_fault = MOTOR_SPEED_FAULT_NONE;
    heading_mode = MOTOR_HEADING_OFF;
    heading_integral = 0.0f;
    heading_adaptive_reset();
    if (heading_can_hold(target_a, target_b)) {
        if (heading_is_fresh(now_us)) {
            heading_start_deg = heading.yaw_deg;
            heading_start_losses = heading.attitude_losses;
            heading_mode = MOTOR_HEADING_HOLD;
        } else {
            heading_mode = MOTOR_HEADING_UNAVAILABLE;
        }
    }
    speed_running = true;
    Motor_Enable(true);
    return true;
}

bool Motor_SpeedStart(uint32_t now_us)
{
    return start_speed(now_us, false);
}

bool Motor_SpeedStartNextStep(uint32_t now_us)
{
    return start_speed(now_us, true);
}

void Motor_SpeedStop(void)
{
    if (deadzone_probe_running()) {
        deadzone_probe_finish(MOTOR_DZ_PROBE_ABORTED, MOTOR_DZ_PROBE_REASON_STOPPED);
    }
    if (step_id_running()) {
        step_id_finish(MOTOR_STEP_ID_ABORTED, MOTOR_STEP_ID_REASON_STOPPED);
    }
    if (turn_probe_running()) {
        turn_probe_finish(MOTOR_TURN_PROBE_ABORTED, MOTOR_TURN_PROBE_REASON_STOPPED);
    }
    if (speed_running) {
        Motor_Enable(false);
        speed_running = false;
    }
    pid_a = (SpeedPid){0};
    pid_b = (SpeedPid){0};
    heading_integral = 0.0f;
    heading_mode = MOTOR_HEADING_OFF;
    heading_adaptive_reset();
    heading_hold_enabled = true;
    enc_sync_rev_error = 0.0f;
    steer_diff_rpm = 0.0f;
}

static void speed_stop_with_fault(MotorSpeedFault fault)
{
    Motor_SpeedStop();
    speed_fault = fault;
}

void Motor_SpeedLinkLost(void)
{
    if (Motion_IsRunning()) Motion_Abort(MOTION_REASON_LINK_TIMEOUT);
    if (deadzone_probe_running()) {
        deadzone_probe_finish(MOTOR_DZ_PROBE_FAILED, MOTOR_DZ_PROBE_REASON_LINK_TIMEOUT);
    } else if (step_id_running()) {
        step_id_finish(MOTOR_STEP_ID_FAILED, MOTOR_STEP_ID_REASON_LINK_TIMEOUT);
    } else if (turn_probe_running()) {
        turn_probe_finish(MOTOR_TURN_PROBE_FAILED, MOTOR_TURN_PROBE_REASON_LINK_TIMEOUT);
    } else if (speed_running) {
        speed_stop_with_fault(MOTOR_SPEED_FAULT_HOST_TIMEOUT);
    }
}

bool Motor_SpeedKeepAlive(uint32_t now_us)
{
    if (!motion_running()) {
        return false;
    }
    if (now_us - last_host_us >= speed_config.host_timeout_us) {
        if (deadzone_probe_running()) {
            deadzone_probe_finish(MOTOR_DZ_PROBE_FAILED, MOTOR_DZ_PROBE_REASON_LINK_TIMEOUT);
        } else if (step_id_running()) {
            step_id_finish(MOTOR_STEP_ID_FAILED, MOTOR_STEP_ID_REASON_LINK_TIMEOUT);
        } else if (turn_probe_running()) {
            turn_probe_finish(MOTOR_TURN_PROBE_FAILED, MOTOR_TURN_PROBE_REASON_LINK_TIMEOUT);
        } else {
            speed_stop_with_fault(MOTOR_SPEED_FAULT_HOST_TIMEOUT);
        }
        return false;
    }
    last_host_us = now_us;
    return true;
}

static bool feedback_timed_out(SpeedPid *pid, int32_t delta, uint32_t elapsed)
{
    /* 以刚结束的采样周期实际驱动方向为准，含共模为零的原地转向。 */
    int direction = pid->duty == 0 ? 0 : pid->control_direction;
    if (direction != pid->feedback_direction || direction == 0) {
        pid->feedback_direction = direction;
        pid->feedback_progress = 0;
        pid->feedback_wait_us = 0U;
    }
    if (direction == 0) {
        return false;
    }
    /* A forward edge that only cancels a backward edge is not progress. */
    int64_t progress = (int64_t)pid->feedback_progress + (int64_t)delta * direction;
    if (progress > 0) {
        pid->feedback_progress = 0;
        pid->feedback_wait_us = 0U;
        return false;
    }
    pid->feedback_progress = progress < INT32_MIN ? INT32_MIN : (int32_t)progress;
    pid->feedback_wait_us += elapsed;
    return pid->feedback_wait_us >= FEEDBACK_TIMEOUT_US;
}

static float ramp_reference(float current, float requested, float raw, float filtered, float seconds)
{
    const int direction = target_direction(requested);
    const bool low_speed_reverse_ok =
        fabsf(filtered) < SPEED_CONTINUOUS_ZERO_MAX_RPM &&
        fabsf(raw) < (SPEED_CONTINUOUS_ZERO_MAX_RPM + 5.0f);
    if (!low_speed_reverse_ok) {
        if (current != 0.0f && direction != target_direction(current)) {
            requested = 0.0f;
        } else if (current == 0.0f &&
                   (raw * (float)direction < -SPEED_REVERSE_MAX_RPM ||
                    filtered * (float)direction < -SPEED_REVERSE_MAX_RPM)) {
            /* 高速滑行反向时等待车轮降速再切换方向。 */
            return 0.0f;
        }
    }

    float rate = fabsf(requested) > fabsf(current) ? SPEED_ACCEL_RPM_PER_S : SPEED_DECEL_RPM_PER_S;
    float step = rate * seconds;
    float difference = requested - current;
    return fabsf(difference) <= step ? requested : current + limit_float(difference, -step, step);
}

static void advance_speed_reference(SpeedPid *pid, float requested, float raw, float filtered,
                                    float seconds)
{
    const bool low_speed_ok = fabsf(filtered) < SPEED_CONTINUOUS_ZERO_MAX_RPM;
    if (pid->reference_rpm != 0.0f || pid->pwm == 0.0f || (low_speed_ok && requested != 0.0f)) {
        pid->reference_rpm = ramp_reference(pid->reference_rpm, requested, raw, filtered, seconds);
    }
}

static float wheel_reference(float base, float target, float steer, float trim)
{
    /* 差速旁路斜坡。共模尚未升到目标时，不能让本应前进的内轮倒转；
     * 目标降零或显式要求异向时允许平滑减速过渡到原地转向，避免内轮瞬时归零冲击。 */
    const float rpm = base + steer + trim;
    if (steer != 0.0f && target * (target + steer) > 0.0f &&
        rpm * (target + steer) <= 0.0f) return 0.0f;
    const float max_rpm = speed_config.pid.rpm_limit;
    return limit_float(rpm, -max_rpm, max_rpm);
}

static bool speed_pid_step(SpeedPid *pid, const MotorFeedforward *ff, float effective_reference,
                           float measured, float seconds, uint16_t forward_min, uint16_t reverse_min)
{
    const int direction = target_direction(effective_reference);
    const float limit = (float)speed_config.pid.duty_limit;
    const float pwm_floor = limit_float(pid->pwm - PWM_FALL_PERMILLE_PER_S * seconds, 0.0f, limit);
    const float pwm_ceiling = limit_float(pid->pwm + PWM_RISE_PERMILLE_PER_S * seconds, 0.0f, limit);
    if (direction == 0 || direction * pid->duty < 0) {
        /* PWM 先按原方向衰减到零。只保留共模斜坡，不带入旧方向的积分和测量历史。 */
        const int32_t duty = (int32_t)(pwm_floor + 0.5f);
        *pid = (SpeedPid){
            .reference_rpm = pid->reference_rpm,
            .pwm = duty == 0 ? 0.0f : pwm_floor,
            .duty = pid->duty < 0 ? -duty : duty,
        };
        return true;
    }
    const MotorSpeedPidConfig config = speed_config.pid;
    const float ref_mag = fabsf(effective_reference);
    measured *= (float)direction;
    const float error = ref_mag - measured;
    /* 2-DOF PI-D：比例项对设定值加权 0.70 抑制起步超调，微分仅对测量值求导。 */
    float pd = config.kp * (SPEED_PID_PROP_WEIGHT_B * ref_mag - measured);
    if (pid->control_direction == direction) {
        const float raw_d = (measured - pid->last_measurement) / seconds;
        const float alpha_d = seconds / (0.020f + seconds);
        pid->filtered_d_rpm += alpha_d * (raw_d - pid->filtered_d_rpm);
        pd -= config.kd * pid->filtered_d_rpm;
    } else {
        pid->integral = 0.0f;
        pid->filtered_d_rpm = 0.0f;
        pid->stall_assist_us = 0U;
    }
    float increment = config.ki * error * seconds;
    if (!isfinite(pd) || !isfinite(increment)) {
        return false;
    }

    const float minimum = direction > 0 ? (float)forward_min : (float)reverse_min;
    const float run_bias = ff->coulomb_ratio * minimum;
    const float ff_term = run_bias + ff->kv_permille_per_rpm * ref_mag;
    float static_assist = 0.0f;
    const uint32_t dt_us = (uint32_t)(seconds * 1000000.0f + 0.5f);
    if (fabsf(measured) < 1.5f && ref_mag >= 3.0f &&
        pid->stall_assist_us < SPEED_FF_STATIC_ASSIST_MAX_US) {
        static_assist = (1.0f - ff->coulomb_ratio) * minimum;
        if (pid->pwm >= 0.90f * minimum) {
            pid->stall_assist_us += dt_us;
        }
    } else if (fabsf(measured) >= 1.5f) {
        pid->stall_assist_us = 0U;
    }

    const float output_floor = fminf(pwm_ceiling, fmaxf(pwm_floor, 0.45f * minimum));
    float output = ff_term + static_assist + pd + pid->integral;
    if (increment > 0.0f) {
        increment = limit_float(increment, 0.0f, limit_float(pwm_ceiling - output, 0.0f, limit));
    } else {
        increment = limit_float(increment, -limit_float(output - output_floor, 0.0f, limit), 0.0f);
    }
    pid->integral = limit_float(pid->integral + increment, -limit, limit);
    pid->last_measurement = measured;
    pid->control_direction = (int8_t)direction;
    pid->pwm = limit_float(ff_term + static_assist + pd + pid->integral, output_floor, pwm_ceiling);
    pid->duty = direction * (int32_t)(pid->pwm + 0.5f);
    return true;
}

static void deadzone_probe_set_output(void)
{
    int32_t duty_a, duty_b;
    deadzone_probe_duties(&duty_a, &duty_b);
    Motor_SetSpeed(duty_a, duty_b);
}

static void deadzone_probe_update(uint32_t now_us, const EncoderSpeedSample *speed)
{
    if (!deadzone_probe_running()) return;
    if (deadzone_waiting) {
        if (speed->delta_1 == 0 && speed->delta_2 == 0) {
            if (deadzone_zero_frames < 2U) ++deadzone_zero_frames;
        } else {
            deadzone_zero_frames = 0U;
        }
        if (now_us - deadzone_wait_started_us < 250000U || deadzone_zero_frames < 2U) return;
        if (deadzone_retry_stage) {
            deadzone_retry_stage = false;
        } else {
            ++deadzone_probe.stage;
            if (deadzone_probe.stage >= 4U) {
                deadzone_probe_finish(MOTOR_DZ_PROBE_DONE, MOTOR_DZ_PROBE_REASON_NONE);
                return;
            }
        }
        deadzone_waiting = false;
        deadzone_progress = 0;
        deadzone_zero_frames = deadzone_limit_periods = 0U;
        deadzone_nonzero_streak = 0U;
        deadzone_probe.current_duty = 20U;
        deadzone_last_step_us = now_us;
        deadzone_telemetry_pending = true;
        deadzone_probe_set_output();
        return;
    }

    const uint16_t stage_cpr = deadzone_probe.stage < 2U
        ? speed_config.encoder.counts_per_rev_1
        : speed_config.encoder.counts_per_rev_2;
    const uint16_t effective_cpr = stage_cpr > 0U ? stage_cpr : 1768U;
    int32_t breakaway_counts = (int32_t)((float)effective_cpr * 0.03f + 0.5f);
    if (breakaway_counts < 16) breakaway_counts = 16;

    const int32_t encoder_delta = deadzone_probe.stage < 2U ? speed->delta_1 : speed->delta_2;
    const int64_t directed_delta = (deadzone_probe.stage & 1U) != 0U
        ? -(int64_t)encoder_delta : (int64_t)encoder_delta;
    if (directed_delta > 0) {
        if (deadzone_nonzero_streak < 2U) ++deadzone_nonzero_streak;
    } else {
        deadzone_nonzero_streak = 0U;
    }
    int64_t progress = (int64_t)deadzone_progress + directed_delta;
    if (progress > breakaway_counts) progress = breakaway_counts;
    if (progress < -breakaway_counts) progress = -breakaway_counts;
    deadzone_progress = (int32_t)progress;
    if (deadzone_progress >= breakaway_counts && deadzone_nonzero_streak >= 2U) {
        const unsigned stage = deadzone_probe.stage;
        const uint16_t breakaway = deadzone_probe.current_duty;
        deadzone_probe.breakaway[stage] = breakaway;
        const uint16_t prop = (uint16_t)((float)breakaway * 0.85f + 0.5f);
        const uint16_t sub = breakaway > 8U ? (uint16_t)(breakaway - 8U) : 0U;
        deadzone_probe.recommended[stage] = prop > sub ? prop : sub;
        Motor_SetSpeed(0, 0);
        deadzone_probe.current_duty = 0U;
        deadzone_waiting = true;
        deadzone_wait_started_us = now_us;
        deadzone_zero_frames = 0U;
        deadzone_telemetry_pending = true;
        return;
    }
    if (deadzone_progress <= -breakaway_counts) {
        const uint8_t flip_bit = deadzone_probe.stage == 0U ? 1U :
                                 deadzone_probe.stage == 2U ? 2U : 0U;
        if (flip_bit != 0U && (deadzone_probe.flipped_mask & flip_bit) == 0U) {
            bool invert_a, invert_b;
            if (!Encoder_GetPolarity(&invert_a, &invert_b)) {
                deadzone_probe_finish(MOTOR_DZ_PROBE_FAILED,
                                      MOTOR_DZ_PROBE_REASON_ENCODER_FAULT);
                return;
            }
            if (flip_bit == 1U) invert_a = !invert_a;
            else invert_b = !invert_b;
            Motor_SetSpeed(0, 0);
            Encoder_SetPolarity(invert_a, invert_b);
            if (!Encoder_SpeedInit(&speed_config.encoder, now_us)) {
                deadzone_probe_finish(MOTOR_DZ_PROBE_FAILED,
                                      MOTOR_DZ_PROBE_REASON_ENCODER_FAULT);
                return;
            }
            deadzone_probe.flipped_mask |= flip_bit;
            deadzone_probe.current_duty = 0U;
            deadzone_waiting = deadzone_retry_stage = true;
            deadzone_progress = 0;
            deadzone_wait_started_us = now_us;
            deadzone_last_encoder_us = now_us;
            deadzone_zero_frames = 0U;
            deadzone_telemetry_pending = true;
            return;
        }
        deadzone_probe_finish(MOTOR_DZ_PROBE_FAILED, MOTOR_DZ_PROBE_REASON_ENCODER_REVERSE);
        return;
    }

    if (now_us - deadzone_last_step_us < 80000U) return;
    deadzone_last_step_us = now_us;
    if (deadzone_probe.current_duty >= deadzone_max_duty) {
        if (++deadzone_limit_periods >= 2U) {
            deadzone_probe_finish(MOTOR_DZ_PROBE_FAILED, MOTOR_DZ_PROBE_REASON_NO_BREAKAWAY);
        }
        return;
    }
    uint16_t next_duty = (uint16_t)(deadzone_probe.current_duty + 5U);
    if (next_duty > deadzone_max_duty) next_duty = deadzone_max_duty;
    deadzone_probe.current_duty = next_duty;
    deadzone_probe_set_output();
}

static bool publish_probe_if_pending(MotorSpeedSample *sample, EncoderSpeedStatus status)
{
    if (!deadzone_telemetry_pending && !step_id_telemetry_pending &&
        !turn_probe_telemetry_pending) return false;
    latest_speed.encoder_status = status;
    latest_speed.running = motion_running();
    latest_speed.fault = speed_fault;
    if (deadzone_probe_running()) deadzone_probe_duties(&latest_speed.duty_a, &latest_speed.duty_b);
    else if (step_id_running()) step_id_duties(&latest_speed.duty_a, &latest_speed.duty_b);
    else if (turn_probe_running()) turn_probe_duties(&latest_speed.duty_a, &latest_speed.duty_b);
    deadzone_telemetry_pending = false;
    step_id_telemetry_pending = false;
    turn_probe_telemetry_pending = false;
    if (sample) *sample = latest_speed;
    return true;
}

static void step_id_update(uint32_t now_us, const EncoderSpeedSample *speed)
{
    if (!step_id_running()) return;
    step_id_progress_a += speed->delta_1;
    step_id_progress_b += speed->delta_2;
    if (step_id_progress_a <= -32 || step_id_progress_b <= -32) {
        step_id_finish(MOTOR_STEP_ID_FAILED, MOTOR_STEP_ID_REASON_ENCODER_REVERSE);
        return;
    }

    const float limit_a = 4.0f * speed_config.encoder.counts_per_rev_1;
    const float limit_b = 4.0f * speed_config.encoder.counts_per_rev_2;
    if ((float)step_id_progress_a > limit_a || (float)step_id_progress_b > limit_b) {
        if (step_id.phase == 2U && now_us - step_id.step_t_us >= 500000U) {
            step_id_finish(MOTOR_STEP_ID_DONE, MOTOR_STEP_ID_REASON_NONE);
        } else {
            step_id_finish(MOTOR_STEP_ID_FAILED, MOTOR_STEP_ID_REASON_TRAVEL_LIMIT);
        }
        return;
    }

    if (step_id.phase == 1U && now_us - step_id_started_us >= 250000U) {
        step_id_p1_sum_a += speed->filtered_rpm_1;
        step_id_p1_sum_b += speed->filtered_rpm_2;
        ++step_id_p1_cnt;
    } else if (step_id.phase == 2U && now_us - step_id.step_t_us >= 550000U) {
        step_id_p2_sum_a += speed->filtered_rpm_1;
        step_id_p2_sum_b += speed->filtered_rpm_2;
        ++step_id_p2_cnt;
    }
    if (step_id.phase == 1U && now_us - step_id_started_us >= 400000U) {
        step_id.phase = 2U;
        step_id.step_t_us = now_us;
        step_id_last_encoder_us = speed->time_us;
        step_id_telemetry_pending = true;
        Motor_SetSpeed((int32_t)step_id.high_a, (int32_t)step_id.high_b);
        return;
    }
    if (step_id.phase == 2U && now_us - step_id.step_t_us >= 800000U) {
        if (step_id_p1_cnt > 0U && step_id_p2_cnt > 0U) {
            const float drpm_a = (step_id_p2_sum_a / (float)step_id_p2_cnt) -
                                 (step_id_p1_sum_a / (float)step_id_p1_cnt);
            const float drpm_b = (step_id_p2_sum_b / (float)step_id_p2_cnt) -
                                 (step_id_p1_sum_b / (float)step_id_p1_cnt);
            if (drpm_a >= 5.0f) {
                ff_a.kv_permille_per_rpm = limit_float(
                    (float)(step_id.high_a - step_id.low_a) / drpm_a, 0.30f, 8.0f);
            }
            if (drpm_b >= 5.0f) {
                ff_b.kv_permille_per_rpm = limit_float(
                    (float)(step_id.high_b - step_id.low_b) / drpm_b, 0.30f, 8.0f);
            }
        }
        step_id_finish(MOTOR_STEP_ID_DONE, MOTOR_STEP_ID_REASON_NONE);
    }
}

bool Motor_SpeedUpdate(uint32_t now_us, MotorSpeedSample *sample)
{
    if (!speed_initialized) {
        return false;
    }
    if ((deadzone_probe_running() || step_id_running() || turn_probe_running()) &&
        now_us - last_host_us >= speed_config.host_timeout_us) {
        if (step_id_running()) {
            step_id_finish(MOTOR_STEP_ID_FAILED, MOTOR_STEP_ID_REASON_LINK_TIMEOUT);
        } else if (deadzone_probe_running()) {
            deadzone_probe_finish(MOTOR_DZ_PROBE_FAILED, MOTOR_DZ_PROBE_REASON_LINK_TIMEOUT);
        } else {
            turn_probe_finish(MOTOR_TURN_PROBE_FAILED, MOTOR_TURN_PROBE_REASON_LINK_TIMEOUT);
        }
    } else if (speed_running && now_us - last_host_us >= speed_config.host_timeout_us) {
        if (Motion_IsRunning()) Motion_Abort(MOTION_REASON_LINK_TIMEOUT);
        speed_stop_with_fault(MOTOR_SPEED_FAULT_HOST_TIMEOUT);
    }
    EncoderSpeedSample speed;
    EncoderSpeedStatus status = Encoder_SpeedUpdate(now_us, &speed);
    if (turn_probe_running()) {
        if ((status == ENCODER_SPEED_WAIT &&
             now_us - turn_probe_last_encoder_us > ENCODER_SPEED_MAX_GAP_US) ||
            (status != ENCODER_SPEED_WAIT && status != ENCODER_SPEED_READY)) {
            turn_probe_finish(MOTOR_TURN_PROBE_FAILED, MOTOR_TURN_PROBE_REASON_ENCODER_FAULT);
        } else {
            turn_probe_update(now_us, status == ENCODER_SPEED_READY ? &speed : NULL);
        }
    }
    if (status == ENCODER_SPEED_WAIT) {
        if (deadzone_probe_running() &&
            now_us - deadzone_last_encoder_us > ENCODER_SPEED_MAX_GAP_US) {
            deadzone_probe_finish(MOTOR_DZ_PROBE_FAILED, MOTOR_DZ_PROBE_REASON_ENCODER_FAULT);
        }
        if (step_id_running() &&
            now_us - step_id_last_encoder_us > ENCODER_SPEED_MAX_GAP_US) {
            step_id_finish(MOTOR_STEP_ID_FAILED, MOTOR_STEP_ID_REASON_ENCODER_FAULT);
        }
        if (turn_probe_running() &&
            now_us - turn_probe_last_encoder_us > ENCODER_SPEED_MAX_GAP_US) {
            turn_probe_finish(MOTOR_TURN_PROBE_FAILED, MOTOR_TURN_PROBE_REASON_ENCODER_FAULT);
        }
        return publish_probe_if_pending(sample, status);
    }
    if (deadzone_probe_running()) {
        if (status != ENCODER_SPEED_READY) {
            deadzone_probe_finish(MOTOR_DZ_PROBE_FAILED, MOTOR_DZ_PROBE_REASON_ENCODER_FAULT);
        } else {
            deadzone_last_encoder_us = speed.time_us;
            deadzone_probe_update(now_us, &speed);
        }
    }
    if (step_id_running()) {
        if (status != ENCODER_SPEED_READY) {
            step_id_finish(MOTOR_STEP_ID_FAILED, MOTOR_STEP_ID_REASON_ENCODER_FAULT);
        } else {
            step_id_last_encoder_us = speed.time_us;
            step_id_update(now_us, &speed);
        }
    }
    if (turn_probe_running()) {
        if (status != ENCODER_SPEED_READY) {
            turn_probe_finish(MOTOR_TURN_PROBE_FAILED, MOTOR_TURN_PROBE_REASON_ENCODER_FAULT);
        } else {
            turn_probe_last_encoder_us = speed.time_us;
        }
    }
    float heading_error = 0.0f, heading_trim = 0.0f;
    if (speed_running) {
        float seconds = (float)speed.interval_us * 0.000001f;
        if (status != ENCODER_SPEED_READY) {
            speed_stop_with_fault(status == ENCODER_SPEED_GAP ?
                MOTOR_SPEED_FAULT_SAMPLE_GAP : MOTOR_SPEED_FAULT_ENCODER);
        } else if (feedback_timed_out(&pid_a, speed.delta_1, speed.interval_us)) {
            speed_stop_with_fault(MOTOR_SPEED_FAULT_FEEDBACK_A);
        } else if (feedback_timed_out(&pid_b, speed.delta_2, speed.interval_us)) {
            speed_stop_with_fault(MOTOR_SPEED_FAULT_FEEDBACK_B);
        } else if (heading_mode == MOTOR_HEADING_HOLD &&
                   (!heading_is_fresh(now_us) || heading.attitude_losses != heading_start_losses)) {
            Motor_SpeedStop();
            heading_mode = MOTOR_HEADING_LOST;
        } else {
            /* Ramp only the base targets first; heading correction is applied to these references. */
            advance_speed_reference(&pid_a, target_a, speed.rpm_1, speed.filtered_rpm_1, seconds);
            advance_speed_reference(&pid_b, target_b, speed.rpm_2, speed.filtered_rpm_2, seconds);
            if (heading_mode == MOTOR_HEADING_OFF && heading_can_hold(target_a, target_b)) {
                heading_integral = 0.0f;
                if (heading_is_fresh(now_us)) {
                    heading_start_deg = heading.yaw_deg;
                    heading_start_losses = heading.attitude_losses;
                    heading_mode = MOTOR_HEADING_HOLD;
                    heading_adaptive_reset();
                } else {
                    heading_mode = MOTOR_HEADING_UNAVAILABLE;
                }
            }
            if (heading_mode == MOTOR_HEADING_HOLD) {
                heading_error = remainderf(heading.yaw_deg - heading_start_deg, 360.0f);
                const int8_t error_sign = heading_error > 0.0f ? 1 :
                                          heading_error < 0.0f ? -1 : 0;
                const bool crossed = fabsf(heading_error) >= 0.8f &&
                    error_sign != 0 && heading_prev_sign != 0 && error_sign != heading_prev_sign;
                if (crossed) {
                    heading_osc_level = limit_float(heading_osc_level + 0.35f, 0.0f, 1.0f);
                    heading_adaptive_gain = fmaxf(0.60f, heading_adaptive_gain - 0.12f);
                } else {
                    heading_osc_level = fmaxf(0.0f, heading_osc_level - seconds / 0.40f);
                }
                if (!crossed && heading_osc_level < 0.20f && fabsf(heading_error) >= 1.5f) {
                    heading_adaptive_gain = fminf(1.35f,
                        heading_adaptive_gain + 0.60f * seconds);
                } else if (fabsf(heading_error) < 0.5f && !crossed) {
                    if (heading_adaptive_gain > 1.0f) {
                        heading_adaptive_gain = fmaxf(1.0f,
                            heading_adaptive_gain - 0.40f * seconds);
                    } else {
                        heading_adaptive_gain = fminf(1.0f,
                            heading_adaptive_gain + 0.40f * seconds);
                    }
                }
                if (fabsf(heading_error) >= 0.8f) heading_prev_sign = error_sign;
                const float base_abs = fminf(fabsf(pid_a.reference_rpm), fabsf(pid_b.reference_rpm));
                const float speed_ratio = limit_float(base_abs / 60.0f, 0.50f, 1.80f);
                const float kp_eff = HEADING_KP_RPM_PER_DEG * speed_ratio * heading_adaptive_gain;
                const float kd_eff = HEADING_KD_RPM_PER_DPS * sqrtf(speed_ratio) *
                                     (1.0f + 0.50f * heading_osc_level);
                const float limit = fmaxf(0.0f, fminf(HEADING_MAX_TRIM_RPM,
                    fminf(HEADING_MAX_TRIM_RATIO * base_abs,
                          speed_config.pid.rpm_limit - base_abs)));
                /* This chassis shows positive yaw when B advances faster than A. */
                float unsaturated = kp_eff * heading_error + heading_integral +
                                    kd_eff * heading.gz_dps;
                const bool saturated_with_error =
                    (unsaturated >= limit && heading_error > 0.0f) ||
                    (unsaturated <= -limit && heading_error < 0.0f);
                const float integral_limit = fminf(limit, HEADING_INTEGRAL_LIMIT_RPM);
                if (base_abs >= 5.0f && !saturated_with_error) {
                    heading_integral = limit_float(heading_integral +
                        HEADING_KI_RPM_PER_DEG_S * heading_error * seconds,
                        -integral_limit, integral_limit);
                } else {
                    heading_integral = limit_float(heading_integral, -integral_limit, integral_limit);
                }
                unsaturated = kp_eff * heading_error + heading_integral +
                              kd_eff * heading.gz_dps;
                const float heading_sign = speed_config.heading_invert ? -1.0f : 1.0f;
                heading_trim = heading_sign * limit_float(unsaturated, -limit, limit);
            }
            float sync_trim = 0.0f;
            if (target_a == target_b && target_a != 0.0f &&
                heading_mode != MOTOR_HEADING_HOLD && steer_diff_rpm == 0.0f) {
                const float drev_a = (float)speed.delta_1 / speed_config.encoder.counts_per_rev_1;
                const float drev_b = (float)speed.delta_2 / speed_config.encoder.counts_per_rev_2;
                enc_sync_rev_error = limit_float(enc_sync_rev_error + (drev_a - drev_b),
                                                 -ENC_SYNC_MAX_REV_ERR, ENC_SYNC_MAX_REV_ERR);
                const float base_abs = fminf(fabsf(pid_a.reference_rpm), fabsf(pid_b.reference_rpm));
                const float sync_lim = fminf(ENC_SYNC_MAX_TRIM_RPM, 0.30f * base_abs);
                sync_trim = limit_float(-ENC_SYNC_KP_RPM_PER_REV * enc_sync_rev_error,
                                        -sync_lim, sync_lim);
            } else {
                enc_sync_rev_error = 0.0f;
            }
            const float trim = heading_trim + sync_trim;
            const float ref_a = wheel_reference(pid_a.reference_rpm, target_a, steer_diff_rpm, trim);
            const float ref_b = wheel_reference(pid_b.reference_rpm, target_b, -steer_diff_rpm, -trim);
            if (!speed_pid_step(&pid_a, &ff_a, ref_a, speed.filtered_rpm_1,
                                seconds, speed_config.deadzone.a_forward,
                                speed_config.deadzone.a_reverse) ||
                !speed_pid_step(&pid_b, &ff_b, ref_b, speed.filtered_rpm_2,
                                seconds, speed_config.deadzone.b_forward,
                                speed_config.deadzone.b_reverse)) {
                speed_stop_with_fault(MOTOR_SPEED_FAULT_PID);
                heading_error = heading_trim = 0.0f;
            } else {
                if (target_a == 0.0f && target_b == 0.0f && steer_diff_rpm == 0.0f &&
                    pid_a.duty == 0 && pid_b.duty == 0) {
                    Motor_Stop();
                } else {
                    Motor_SetSpeed(pid_a.duty, pid_b.duty);
                }
            }
        }
    }
    latest_speed = (MotorSpeedSample){
        .speed = speed, .encoder_status = status,
        .target_a_rpm = target_a, .target_b_rpm = target_b,
        .reference_a_rpm = pid_a.reference_rpm, .reference_b_rpm = pid_b.reference_rpm,
        .duty_a = pid_a.duty, .duty_b = pid_b.duty,
        .running = motion_running(), .fault = speed_fault,
        .heading_mode = heading_mode, .heading_sample_us = heading.sample_us,
        .heading_error_deg = heading_error, .heading_trim_rpm = heading_trim,
    };
    if (deadzone_probe_running()) deadzone_probe_duties(&latest_speed.duty_a, &latest_speed.duty_b);
    else if (step_id_running()) step_id_duties(&latest_speed.duty_a, &latest_speed.duty_b);
    else if (turn_probe_running()) turn_probe_duties(&latest_speed.duty_a, &latest_speed.duty_b);
    deadzone_telemetry_pending = false;
    step_id_telemetry_pending = false;
    turn_probe_telemetry_pending = false;
    if (sample) *sample = latest_speed;
    return true;
}

static bool format_rpm(float rpm, char field[11])
{
    if (!isfinite(rpm) || fabsf(rpm) > 100000.0f) {
        return false;
    }
    unsigned long cents = (unsigned long)(fabsf(rpm) * 100.0f + 0.5f);
    int length = snprintf(field, 11, "%s%lu.%02lu", rpm < 0.0f && cents != 0 ? "-" : "",
                          cents / 100UL, cents % 100UL);
    return length > 0 && length < 11;
}

uint16_t Motor_SpeedFormatTelemetry(const MotorSpeedSample *sample, uint32_t sequence,
                                   char *output, uint16_t capacity)
{
    if (!output || capacity == 0U) {
        return 0;
    }
    output[0] = '\0';
    if (!sample || (unsigned)sample->encoder_status > ENCODER_SPEED_INVALID_TRANSITION ||
        (unsigned)sample->fault > MOTOR_SPEED_FAULT_PID ||
        sample->duty_a < -MOTOR_MAX_DUTY || sample->duty_a > MOTOR_MAX_DUTY ||
        sample->duty_b < -MOTOR_MAX_DUTY || sample->duty_b > MOTOR_MAX_DUTY) {
        return 0;
    }
    char rpm[6][11];
    const float values[] = {
        sample->target_a_rpm, sample->speed.rpm_1, sample->speed.filtered_rpm_1,
        sample->target_b_rpm, sample->speed.rpm_2, sample->speed.filtered_rpm_2,
    };
    for (unsigned i = 0; i < sizeof values / sizeof values[0]; ++i) {
        if (!format_rpm(values[i], rpm[i])) {
            return 0;
        }
    }

    int length = snprintf(output, capacity, "MPID,1,%lu,%lu,%lu,%u,%u,%u,%s,%s,%s,%ld,%s,%s,%s,%ld\n",
        (unsigned long)sequence, (unsigned long)sample->speed.time_us, (unsigned long)sample->speed.interval_us,
        sample->running ? 1U : 0U, (unsigned)sample->encoder_status, (unsigned)sample->fault,
        rpm[0], rpm[1], rpm[2], (long)sample->duty_a, rpm[3], rpm[4], rpm[5], (long)sample->duty_b);
    if (length <= 0 || length >= capacity || length > (int)MOTOR_SPEED_LINE_MAX) {
        output[0] = '\0';
        return 0;
    }
    return (uint16_t)length;
}
