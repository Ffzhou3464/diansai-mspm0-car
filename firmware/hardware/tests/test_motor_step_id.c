#ifdef MOTOR_STEP_ID_HOST_TEST
#include "../motor.h"

#include <assert.h>
#include <stdio.h>

static uint32_t encoder_time_us;
static int32_t delta_a, delta_b;
static EncoderSpeedStatus encoder_status = ENCODER_SPEED_READY;
static uint32_t now_us;
static uint32_t last_keepalive_us;
static float filtered_rpm_a, filtered_rpm_b;

bool Encoder_SpeedInit(const EncoderSpeedConfig *config, uint32_t time_us)
{
    (void)config;
    encoder_time_us = time_us;
    return true;
}

EncoderSpeedStatus Encoder_SpeedUpdate(uint32_t time_us, EncoderSpeedSample *sample)
{
    if (encoder_status == ENCODER_SPEED_READY && sample) {
        *sample = (EncoderSpeedSample){
            .time_us = time_us,
            .interval_us = time_us - encoder_time_us,
            .delta_1 = delta_a,
            .delta_2 = delta_b,
            .filtered_rpm_1 = filtered_rpm_a,
            .filtered_rpm_2 = filtered_rpm_b,
        };
        encoder_time_us = time_us;
    }
    return encoder_status;
}

void Encoder_SetPolarity(bool invert_a, bool invert_b)
{
    (void)invert_a;
    (void)invert_b;
}

bool Encoder_GetPolarity(bool *invert_a, bool *invert_b)
{
    if (!invert_a || !invert_b) return false;
    *invert_a = *invert_b = false;
    return true;
}

float Encoder_MpsToRpm(float mps)
{
    return mps;
}

static MotorSpeedConfig config = {
    .encoder = {100.0f, 100.0f, 0U},
    .pid = {.kp = 1.0f, .ki = 0.0f, .kd = 0.0f, .duty_limit = 600U, .rpm_limit = 100.0f},
    .deadzone = {30U, 35U, 60U, 65U},
    .host_timeout_us = MOTOR_SPEED_DEFAULT_TIMEOUT_US,
};

static MotorStepIdInfo read_step(void)
{
    MotorStepIdInfo info;
    assert(Motor_StepIdRead(&info));
    return info;
}

static MotorSpeedState read_state(void)
{
    MotorSpeedState state;
    assert(Motor_SpeedReadState(now_us, &state));
    return state;
}

static void setup(void)
{
    Motor_SpeedStop();
    encoder_status = ENCODER_SPEED_READY;
    delta_a = delta_b = 0;
    filtered_rpm_a = filtered_rpm_b = 0.0f;
    assert(Motor_SpeedInit(&config, now_us));
    MotorSpeedSample sample;
    now_us += ENCODER_SPEED_PERIOD_US;
    assert(Motor_SpeedUpdate(now_us, &sample));
    assert(sample.encoder_status == ENCODER_SPEED_READY && !sample.running);
}

static void start_step(uint16_t base_delta, uint16_t step_delta)
{
    assert(Motor_StepIdStart(now_us, base_delta, step_delta));
    last_keepalive_us = now_us;
    MotorStepIdInfo info = read_step();
    assert(info.state == MOTOR_STEP_ID_RUNNING && info.phase == 1U);
    assert(info.low_a == 30U + base_delta && info.low_b == 60U + base_delta);
    assert(info.high_a == info.low_a + step_delta && info.high_b == info.low_b + step_delta);
    MotorSpeedState state = read_state();
    assert(state.running && state.duty_a == info.low_a && state.duty_b == info.low_b);
}

static MotorSpeedSample tick(int32_t next_delta_a, int32_t next_delta_b)
{
    delta_a = next_delta_a;
    delta_b = next_delta_b;
    now_us += ENCODER_SPEED_PERIOD_US;
    if (now_us - last_keepalive_us >= 100000U) {
        assert(Motor_SpeedKeepAlive(now_us));
        last_keepalive_us = now_us;
    }
    MotorSpeedSample sample = {0};
    assert(Motor_SpeedUpdate(now_us, &sample));
    return sample;
}

static void test_two_step_timing_and_deadzone_offsets(void)
{
    setup();
    start_step(40U, 160U);
    assert(read_step().low_a == 70U && read_step().low_b == 100U);
    assert(read_step().high_a == 230U && read_step().high_b == 260U);

    for (unsigned i = 0; i < 39U; ++i) (void)tick(0, 0);
    MotorStepIdInfo info = read_step();
    assert(info.phase == 1U && info.step_t_us == 0U);
    (void)tick(0, 0);
    info = read_step();
    assert(info.phase == 2U && info.step_t_us == now_us);
    MotorSpeedState state = read_state();
    assert(state.running && state.duty_a == 230 && state.duty_b == 260);

    for (unsigned i = 0; i < 79U; ++i) (void)tick(0, 0);
    assert(read_step().state == MOTOR_STEP_ID_RUNNING);
    MotorSpeedSample final = tick(0, 0);
    info = read_step();
    assert(info.state == MOTOR_STEP_ID_DONE && info.fail_reason == MOTOR_STEP_ID_REASON_NONE);
    assert(final.running == false && final.duty_a == 0 && final.duty_b == 0);
    assert(!read_state().running);
}

static void test_pwm_limits_and_rejection(void)
{
    setup();
    assert(!Motor_StepIdStart(now_us, 9U, 160U));
    assert(!Motor_StepIdStart(now_us, 40U, 39U));
    assert(!Motor_StepIdStart(now_us, 40U, 500U)); /* B high duty 600‰ > duty_limit - 1 (599). */

    config.pid.duty_limit = 1000U;
    setup();
    assert(Motor_StepIdStart(now_us, 40U, 500U)); /* 600‰ is the new absolute safe ceiling. */
    assert(read_step().high_b == 600U);
    Motor_SpeedStop();

    config.pid.duty_limit = 300U;
    setup();
    assert(!Motor_StepIdStart(now_us, 40U, 200U)); /* 300‰ is above duty_limit - 1. */
    config.pid.duty_limit = 600U;
}

static void test_travel_reverse_keepalive_encoder_and_stop(void)
{
    setup();
    start_step(40U, 160U);
    MotorSpeedSample sample = tick(401, 0);
    MotorStepIdInfo info = read_step();
    assert(info.state == MOTOR_STEP_ID_FAILED);
    assert(info.fail_reason == MOTOR_STEP_ID_REASON_TRAVEL_LIMIT);
    assert(!sample.running && sample.duty_a == 0 && sample.duty_b == 0);

    setup();
    start_step(40U, 160U);
    sample = tick(-32, 0);
    info = read_step();
    assert(info.state == MOTOR_STEP_ID_FAILED);
    assert(info.fail_reason == MOTOR_STEP_ID_REASON_ENCODER_REVERSE);
    assert(!sample.running);

    setup();
    start_step(40U, 160U);
    for (unsigned i = 0; i < 40U; ++i) (void)tick(0, 0);
    for (unsigned i = 0; i < 49U; ++i) (void)tick(0, 0);
    assert(read_step().state == MOTOR_STEP_ID_RUNNING);
    sample = tick(401, 0); /* At least 500 ms after the step: safe normal completion. */
    info = read_step();
    assert(info.state == MOTOR_STEP_ID_DONE && info.fail_reason == MOTOR_STEP_ID_REASON_NONE);
    assert(!sample.running);

    setup();
    start_step(40U, 160U);
    assert(!Motor_SpeedKeepAlive(now_us + MOTOR_SPEED_DEFAULT_TIMEOUT_US));
    info = read_step();
    assert(info.state == MOTOR_STEP_ID_FAILED);
    assert(info.fail_reason == MOTOR_STEP_ID_REASON_LINK_TIMEOUT);
    assert(!read_state().running);

    setup();
    start_step(40U, 160U);
    encoder_status = ENCODER_SPEED_GAP;
    now_us += ENCODER_SPEED_PERIOD_US;
    assert(Motor_SpeedUpdate(now_us, &sample));
    info = read_step();
    assert(info.state == MOTOR_STEP_ID_FAILED);
    assert(info.fail_reason == MOTOR_STEP_ID_REASON_ENCODER_FAULT);

    setup();
    start_step(40U, 160U);
    Motor_SpeedStop();
    info = read_step();
    assert(info.state == MOTOR_STEP_ID_ABORTED);
    assert(info.fail_reason == MOTOR_STEP_ID_REASON_STOPPED);
    assert(!read_state().running && read_state().duty_a == 0 && read_state().duty_b == 0);
}

static void test_feedforward_update_threshold(void)
{
    uint16_t kv_a, kv_b;

    /* ΔRPM 小于 5 时保持上一次前馈值。 */
    setup();
    assert(Motor_SpeedGetFeedforward(&kv_a, &kv_b));
    assert(kv_a == 2800U && kv_b == 2800U);
    start_step(40U, 160U);
    filtered_rpm_a = filtered_rpm_b = 10.0f;
    for (unsigned i = 0; i < 40U; ++i) (void)tick(0, 0);
    assert(read_step().phase == 2U);
    filtered_rpm_a = filtered_rpm_b = 14.5f;
    for (unsigned i = 0; i < 80U; ++i) (void)tick(0, 0);
    assert(read_step().state == MOTOR_STEP_ID_DONE);
    assert(Motor_SpeedGetFeedforward(&kv_a, &kv_b));
    assert(kv_a == 2800U && kv_b == 2800U);

    /* ΔRPM 达到 5 时更新（160‰ / 6 RPM 超出上限，应限幅到 8.0）。 */
    setup();
    start_step(40U, 160U);
    filtered_rpm_a = filtered_rpm_b = 10.0f;
    for (unsigned i = 0; i < 40U; ++i) (void)tick(0, 0);
    filtered_rpm_a = filtered_rpm_b = 16.0f;
    for (unsigned i = 0; i < 80U; ++i) (void)tick(0, 0);
    assert(read_step().state == MOTOR_STEP_ID_DONE);
    assert(Motor_SpeedGetFeedforward(&kv_a, &kv_b));
    assert(kv_a == 8000U && kv_b == 8000U);
    assert(!Motor_SpeedSetFeedforward(299U, 2800U));
    assert(!Motor_SpeedSetFeedforward(2800U, 8001U));
    assert(Motor_SpeedSetFeedforward(300U, 8000U));
    assert(Motor_SpeedGetFeedforward(&kv_a, &kv_b) && kv_a == 300U && kv_b == 8000U);
}

int main(void)
{
    assert(Motor_Init(NULL));
    now_us = 1000U;
    test_two_step_timing_and_deadzone_offsets();
    test_pwm_limits_and_rejection();
    test_feedforward_update_threshold();
    test_travel_reverse_keepalive_encoder_and_stop();
    puts("motor step identification tests passed: timing, 600 permille ceiling, feedforward threshold and safety faults");
    return 0;
}
#endif
