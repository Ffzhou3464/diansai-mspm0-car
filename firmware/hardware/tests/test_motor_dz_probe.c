#ifdef MOTOR_DZ_PROBE_HOST_TEST
#include "../motor.h"

#include <assert.h>
#include <stdio.h>

static uint32_t encoder_time_us;
static int32_t delta_a, delta_b;
static EncoderSpeedStatus encoder_status = ENCODER_SPEED_READY;
static uint32_t now_us;
static uint32_t last_keepalive_us;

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
        assert(result.breakaway[i] == thresholds[i]);
        assert(result.recommended[i] == thresholds[i] - 10U);
    }
    MotorSpeedState state = speed_state();
    assert(!state.running && state.duty_a == 0 && state.duty_b == 0);
}

static void test_reverse_and_upper_limit_failures(void)
{
    start_probe();
    MotorSpeedSample sample = probe_tick(-16, 0);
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
    test_keepalive_link_loss_and_stop();
    puts("motor deadzone probe tests passed");
    return 0;
}
#endif
