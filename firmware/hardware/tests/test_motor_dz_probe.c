#ifdef MOTOR_DZ_PROBE_HOST_TEST
#include "../motor.h"

#include <assert.h>
#include <stdio.h>

static uint32_t encoder_time_us;
static int32_t delta_a, delta_b;
static EncoderSpeedStatus encoder_status = ENCODER_SPEED_READY;
static uint32_t now_us;
static uint32_t last_keepalive_us;
static bool polarity_a, polarity_b, reverse_sensor_a, reverse_sensor_b;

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
            .delta_1 = delta_a * (polarity_a ? -1 : 1) * (reverse_sensor_a ? -1 : 1),
            .delta_2 = delta_b * (polarity_b ? -1 : 1) * (reverse_sensor_b ? -1 : 1),
        };
        encoder_time_us = time_us;
    }
    return encoder_status;
}

void Encoder_SetPolarity(bool invert_1, bool invert_2)
{
    polarity_a = invert_1;
    polarity_b = invert_2;
}

bool Encoder_GetPolarity(bool *invert_1, bool *invert_2)
{
    if (!invert_1 || !invert_2) return false;
    *invert_1 = polarity_a;
    *invert_2 = polarity_b;
    return true;
}

float Encoder_MpsToRpm(float mps)
{
    return mps;
}

static MotorSpeedConfig config = {
    .encoder = {1000.0f, 1000.0f, 0U},
    .pid = {.kp = 1.0f, .ki = 0.0f, .kd = 0.0f, .duty_limit = 600U, .rpm_limit = 100.0f},
    .deadzone = {40U, 45U, 50U, 55U},
    .host_timeout_us = MOTOR_SPEED_DEFAULT_TIMEOUT_US,
};

static MotorDeadzoneProbeInfo probe_info(void)
{
    MotorDeadzoneProbeInfo info;
    assert(Motor_DeadzoneProbeRead(&info));
    return info;
}

static MotorSpeedState speed_state(void)
{
    MotorSpeedState state;
    assert(Motor_SpeedReadState(now_us, &state));
    return state;
}

static void start_probe(void)
{
    Motor_SpeedStop();
    polarity_a = polarity_b = reverse_sensor_a = reverse_sensor_b = false;
    encoder_status = ENCODER_SPEED_READY;
    delta_a = delta_b = 0;
    assert(Motor_SpeedInit(&config, now_us));
    MotorSpeedSample sample;
    now_us += ENCODER_SPEED_PERIOD_US;
    assert(Motor_SpeedUpdate(now_us, &sample));
    assert(sample.encoder_status == ENCODER_SPEED_READY && !sample.running);
    assert(Motor_DeadzoneProbeStart(now_us));
    last_keepalive_us = now_us;
    MotorDeadzoneProbeInfo info = probe_info();
    assert(info.state == MOTOR_DZ_PROBE_RUNNING && info.stage == 0U);
    assert(info.current_duty == 20U);
    MotorSpeedState state = speed_state();
    assert(state.running && state.feedback_ready && state.duty_a == 20 && state.duty_b == 0);
}

static MotorSpeedSample probe_tick(int32_t next_delta_a, int32_t next_delta_b)
{
    delta_a = next_delta_a;
    delta_b = next_delta_b;
    now_us += ENCODER_SPEED_PERIOD_US;
    if (now_us - last_keepalive_us >= 100000U) {
        assert(Motor_SpeedKeepAlive(now_us));
        last_keepalive_us = now_us;
    }
    MotorSpeedSample sample;
    assert(Motor_SpeedUpdate(now_us, &sample));
    return sample;
}

static void test_four_directions_and_settle_gate(void)
{
    static const uint16_t thresholds[4] = {30U, 40U, 25U, 35U};
    start_probe();
    uint32_t settle_started = 0U;
    bool injected_motion = false;
    uint32_t iterations = 0U;
    while (probe_info().state == MOTOR_DZ_PROBE_RUNNING && iterations++ < 1200U) {
        MotorDeadzoneProbeInfo info = probe_info();
        MotorSpeedState state = speed_state();
        assert(state.running);
        assert(info.current_duty <= 300U);
        if (info.current_duty == 0U && info.stage == 0U && settle_started == 0U)
            settle_started = now_us;

        int32_t da = 0, db = 0;
        if (info.current_duty != 0U && info.current_duty >= thresholds[info.stage]) {
            if (info.stage == 0U) da = 16;
            else if (info.stage == 1U) da = -16;
            else if (info.stage == 2U) db = 16;
            else db = -16;
        } else if (info.current_duty != 0U) {
            if (info.stage < 2U) {
                assert(state.duty_b == 0);
                assert((info.stage == 0U && state.duty_a > 0) ||
                       (info.stage == 1U && state.duty_a < 0));
            } else {
                assert(state.duty_a == 0);
                assert((info.stage == 2U && state.duty_b > 0) ||
                       (info.stage == 3U && state.duty_b < 0));
            }
        }
        if (info.current_duty == 0U && info.stage == 0U && !injected_motion &&
            now_us - settle_started >= 240000U) {
            da = 1;
            injected_motion = true;
        }
        (void)probe_tick(da, db);
        MotorDeadzoneProbeInfo after = probe_info();
        if (info.current_duty == 0U && info.stage == 0U && injected_motion &&
            now_us - settle_started < 270000U) {
            assert(after.stage == 0U);
        }
    }

    assert(iterations < 1200U);
    MotorDeadzoneProbeInfo result = probe_info();
    assert(result.state == MOTOR_DZ_PROBE_DONE);
    assert(result.fail_reason == MOTOR_DZ_PROBE_REASON_NONE);
    assert(result.stage == 4U && result.current_duty == 0U);
    for (unsigned i = 0; i < 4U; ++i) {
        const uint16_t b = thresholds[i];
        const uint16_t prop = (uint16_t)((float)b * 0.85f + 0.5f);
        const uint16_t sub = b > 8U ? (uint16_t)(b - 8U) : 0U;
        const uint16_t expected_rec = prop > sub ? prop : sub;
        assert(result.breakaway[i] == b);
        assert(result.recommended[i] == expected_rec);
    }
    MotorSpeedState state = speed_state();
    assert(!state.running && state.duty_a == 0 && state.duty_b == 0);
}

static void test_reverse_and_upper_limit_failures(void)
{
    start_probe();
    /* 单次小脉冲（< 53）不应误触发起转 */
    (void)probe_tick(16, 0);
    assert(probe_info().state == MOTOR_DZ_PROBE_RUNNING && probe_info().stage == 0U);
    /* 累计达标且连续 2 帧同向非零增量才触发 */
    (void)probe_tick(30, 0);
    (void)probe_tick(10, 0);
    unsigned settle_ticks = 0U;
    while (probe_info().stage == 0U && settle_ticks++ < 40U)
        (void)probe_tick(0, 0);
    assert(settle_ticks < 40U && probe_info().stage == 1U);
    MotorSpeedSample sample = probe_tick(30, 0);
    sample = probe_tick(30, 0);
    MotorDeadzoneProbeInfo result = probe_info();
    assert(result.state == MOTOR_DZ_PROBE_FAILED);
    assert(result.fail_reason == MOTOR_DZ_PROBE_REASON_ENCODER_REVERSE);
    assert(!sample.running && sample.duty_a == 0 && sample.duty_b == 0);

    start_probe();
    uint16_t maximum_duty = 0U;
    unsigned iterations = 0U;
    while (probe_info().state == MOTOR_DZ_PROBE_RUNNING && iterations++ < 800U) {
        MotorDeadzoneProbeInfo info = probe_info();
        if (info.current_duty > maximum_duty) maximum_duty = info.current_duty;
        assert(info.current_duty <= 300U);
        (void)probe_tick(0, 0);
    }
    result = probe_info();
    assert(iterations < 800U && maximum_duty == 300U);
    assert(result.state == MOTOR_DZ_PROBE_FAILED);
    assert(result.fail_reason == MOTOR_DZ_PROBE_REASON_NO_BREAKAWAY);
    assert(result.current_duty == 0U && !speed_state().running);

    config.pid.duty_limit = 123U;
    start_probe();
    maximum_duty = 0U;
    iterations = 0U;
    while (probe_info().state == MOTOR_DZ_PROBE_RUNNING && iterations++ < 800U) {
        MotorDeadzoneProbeInfo info = probe_info();
        if (info.current_duty > maximum_duty) maximum_duty = info.current_duty;
        assert(info.current_duty <= 122U);
        (void)probe_tick(0, 0);
    }
    result = probe_info();
    assert(iterations < 800U && maximum_duty == 122U);
    assert(result.state == MOTOR_DZ_PROBE_FAILED);
    assert(result.fail_reason == MOTOR_DZ_PROBE_REASON_NO_BREAKAWAY);
    config.pid.duty_limit = 600U;
}

static void verify_forward_encoder_auto_flip(bool reverse_a, bool reverse_b,
                                             uint8_t expected_mask, uint8_t forward_stage)
{
    static const uint16_t thresholds[4] = {30U, 40U, 25U, 35U};
    start_probe();
    reverse_sensor_a = reverse_a;
    reverse_sensor_b = reverse_b;
    bool saw_flip = false;
    bool saw_retry_at_start_duty = false;
    unsigned iterations = 0U;
    while (probe_info().state == MOTOR_DZ_PROBE_RUNNING && iterations++ < 1400U) {
        MotorDeadzoneProbeInfo info = probe_info();
        int32_t da = 0, db = 0;
        if (info.current_duty != 0U && info.current_duty >= thresholds[info.stage]) {
            if (info.stage < 2U) da = info.stage == 0U ? 16 : -16;
            else db = info.stage == 2U ? 16 : -16;
        }
        (void)probe_tick(da, db);
        MotorDeadzoneProbeInfo after = probe_info();
        if ((after.flipped_mask & 1U) && !saw_flip) {
            saw_flip = true;
            assert(after.stage == forward_stage);
        }
        if ((after.flipped_mask & 2U) && !saw_flip) {
            saw_flip = true;
            assert(after.stage == forward_stage);
        }
        if (saw_flip && after.stage == forward_stage && after.current_duty == 20U)
            saw_retry_at_start_duty = true;
    }
    MotorDeadzoneProbeInfo result = probe_info();
    assert(iterations < 1400U && result.state == MOTOR_DZ_PROBE_DONE);
    assert(saw_flip && saw_retry_at_start_duty && result.flipped_mask == expected_mask);
    assert(result.breakaway[forward_stage] == thresholds[forward_stage]);
    const uint16_t b = thresholds[forward_stage];
    const uint16_t prop = (uint16_t)((float)b * 0.85f + 0.5f);
    const uint16_t sub = b > 8U ? (uint16_t)(b - 8U) : 0U;
    assert(result.recommended[forward_stage] == (prop > sub ? prop : sub));
    assert(polarity_a == reverse_a && polarity_b == reverse_b);
}

static void test_forward_encoder_auto_flip_and_retry(void)
{
    verify_forward_encoder_auto_flip(true, false, 1U, 0U);
    verify_forward_encoder_auto_flip(false, true, 2U, 2U);
}

static void test_keepalive_link_loss_and_stop(void)
{
    start_probe();
    encoder_status = ENCODER_SPEED_WAIT;
    for (unsigned i = 0; i < 6U && probe_info().state == MOTOR_DZ_PROBE_RUNNING; ++i) {
        now_us += ENCODER_SPEED_PERIOD_US;
        MotorSpeedSample sample;
        (void)Motor_SpeedUpdate(now_us, &sample);
    }
    MotorDeadzoneProbeInfo result = probe_info();
    assert(result.state == MOTOR_DZ_PROBE_FAILED);
    assert(result.fail_reason == MOTOR_DZ_PROBE_REASON_ENCODER_FAULT);
    assert(!speed_state().running);

    start_probe();
    assert(!Motor_SpeedKeepAlive(now_us + MOTOR_SPEED_DEFAULT_TIMEOUT_US));
    result = probe_info();
    assert(result.state == MOTOR_DZ_PROBE_FAILED);
    assert(result.fail_reason == MOTOR_DZ_PROBE_REASON_LINK_TIMEOUT);
    assert(!speed_state().running && speed_state().duty_a == 0);

    start_probe();
    Motor_SpeedLinkLost();
    result = probe_info();
    assert(result.state == MOTOR_DZ_PROBE_FAILED);
    assert(result.fail_reason == MOTOR_DZ_PROBE_REASON_LINK_TIMEOUT);
    assert(!speed_state().running);

    start_probe();
    Motor_SpeedStop();
    result = probe_info();
    assert(result.state == MOTOR_DZ_PROBE_ABORTED);
    assert(result.fail_reason == MOTOR_DZ_PROBE_REASON_STOPPED);
    assert(!speed_state().running && speed_state().duty_a == 0 && speed_state().duty_b == 0);
    assert(Motor_DeadzoneProbeStart(now_us));
    Motor_SpeedStop();
}

int main(void)
{
    assert(Motor_Init(NULL));
    now_us = 1000U;
    test_four_directions_and_settle_gate();
    test_reverse_and_upper_limit_failures();
    test_forward_encoder_auto_flip_and_retry();
    test_keepalive_link_loss_and_stop();
    puts("motor deadzone probe tests passed");
    return 0;
}
#endif
