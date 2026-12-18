#ifdef MOTOR_TURN_PROBE_HOST_TEST
#include "../motor.h"

#include <assert.h>
#include <stdio.h>

static uint32_t encoder_time_us;
static int32_t mock_delta_a, mock_delta_b;
static float mock_gz_dps;
static uint32_t now_us;
static uint32_t last_keepalive_us;
static EncoderSpeedStatus encoder_status = ENCODER_SPEED_READY;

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
            .delta_1 = mock_delta_a,
            .delta_2 = mock_delta_b,
        };
        encoder_time_us = time_us;
    }
    return encoder_status;
}

void Encoder_SetPolarity(bool invert_1, bool invert_2)
{
    (void)invert_1;
    (void)invert_2;
}

bool Encoder_GetPolarity(bool *invert_1, bool *invert_2)
{
    if (!invert_1 || !invert_2) return false;
    *invert_1 = *invert_2 = false;
    return true;
}

float Encoder_MpsToRpm(float mps)
{
    return mps;
}

static const MotorSpeedConfig config = {
    .encoder = {1768.0f, 1768.0f, 0U},
    .pid = {.kp = 2.0f, .ki = 1.0f, .kd = 0.0f, .duty_limit = 600U, .rpm_limit = 100.0f},
    .deadzone = {40U, 45U, 50U, 55U},
    .host_timeout_us = MOTOR_SPEED_DEFAULT_TIMEOUT_US,
};

static MotorTurnProbeInfo info(void)
{
    MotorTurnProbeInfo result;
    assert(Motor_HeadingDirProbeRead(&result));
    return result;
}

static MotorSpeedState state(void)
{
    MotorSpeedState result;
    assert(Motor_SpeedReadState(now_us, &result));
    return result;
}

static void prepare(void)
{
    Motor_SpeedStop();
    encoder_status = ENCODER_SPEED_READY;
    now_us += 100000U;
    assert(Motor_SpeedInit(&config, now_us));
    Motor_SpeedSetHeading(0.0f, 0.0f, now_us, 1U, true);
    MotorSpeedSample sample;
    now_us += ENCODER_SPEED_PERIOD_US;
    last_keepalive_us = now_us;
    Motor_SpeedSetHeading(0.0f, 0.0f, now_us, 1U, true);
    assert(Motor_SpeedUpdate(now_us, &sample));
    assert(sample.encoder_status == ENCODER_SPEED_READY && !sample.running);
}

static void tick(float yaw, uint32_t losses, bool valid, bool keepalive)
{
    now_us += ENCODER_SPEED_PERIOD_US;
    Motor_SpeedSetHeading(yaw, mock_gz_dps, now_us, losses, valid);
    if (keepalive && now_us - last_keepalive_us >= 100000U) {
        assert(Motor_SpeedKeepAlive(now_us));
        last_keepalive_us = now_us;
    }
    MotorSpeedSample sample;
    (void)Motor_SpeedUpdate(now_us, &sample);
}

static void test_turn_sign_and_safe_duty(void)
{
    prepare();
    assert(Motor_HeadingDirProbeStart(now_us));
    assert(!Motor_SpeedSetTargets(10.0f, 10.0f));
    MotorTurnProbeInfo probe = info();
    assert(probe.state == MOTOR_TURN_PROBE_RUNNING && probe.current_duty == 35U);
    MotorSpeedState current = state();
    assert(current.running && current.duty_a == 75 && current.duty_b == -90);

    for (unsigned i = 1U; i <= 12U && info().state == MOTOR_TURN_PROBE_RUNNING; ++i) {
        float yaw = i < 3U ? 3.0f : 8.246f;
        mock_delta_a = 10;
        mock_delta_b = -10;
        mock_gz_dps = 25.0f;
        tick(yaw, 1U, true, false);
        if (i == 12U) break;
    }
    probe = info();
    assert(probe.state == MOTOR_TURN_PROBE_DONE);
    assert(probe.fail_reason == MOTOR_TURN_PROBE_REASON_NONE);
    assert(probe.heading_invert && probe.delta_yaw_cdeg == 825);
    current = state();
    assert(!current.running && current.duty_a == 0 && current.duty_b == 0);
    MotorSpeedConfig applied;
    assert(Motor_SpeedReadConfig(&applied) && applied.heading_invert);

    prepare();
    assert(Motor_HeadingDirProbeStart(now_us));
    mock_delta_a = 10;
    mock_delta_b = -10;
    mock_gz_dps = -25.0f;
    tick(-4.0f, 1U, true, false);
    tick(-8.246f, 1U, true, false);
    probe = info();
    assert(probe.state == MOTOR_TURN_PROBE_DONE);
    assert(!probe.heading_invert && probe.delta_yaw_cdeg == -825);

    /* gz_dps 与 delta_yaw 反号不应误判完成 */
    prepare();
    assert(Motor_HeadingDirProbeStart(now_us));
    mock_delta_a = 10;
    mock_delta_b = -10;
    mock_gz_dps = -25.0f;
    tick(8.5f, 1U, true, false);
    tick(8.5f, 1U, true, false);
    assert(info().state == MOTOR_TURN_PROBE_RUNNING);

    /* 单轮未动不应误判完成 */
    prepare();
    assert(Motor_HeadingDirProbeStart(now_us));
    mock_delta_a = 20;
    mock_delta_b = 0;
    mock_gz_dps = 25.0f;
    tick(8.5f, 1U, true, false);
    tick(8.5f, 1U, true, false);
    assert(info().state == MOTOR_TURN_PROBE_RUNNING);
}

static void test_turn_ramp_and_timeout_paths(void)
{
    prepare();
    assert(Motor_HeadingDirProbeStart(now_us));
    const uint32_t start = now_us;
    while (now_us - start < 130000U && info().state == MOTOR_TURN_PROBE_RUNNING) {
        tick(0.0f, 1U, true, false);
    }
    MotorSpeedState current = state();
    assert(info().state == MOTOR_TURN_PROBE_RUNNING);
    assert(current.duty_a == 85 && current.duty_b == -100);
    assert(Motor_SpeedKeepAlive(now_us));
    Motor_SpeedStop();
    assert(info().state == MOTOR_TURN_PROBE_ABORTED);
    assert(info().fail_reason == MOTOR_TURN_PROBE_REASON_STOPPED);
    assert(!state().running);

    prepare();
    assert(Motor_HeadingDirProbeStart(now_us));
    now_us += MOTOR_SPEED_DEFAULT_TIMEOUT_US;
    Motor_SpeedSetHeading(0.0f, 0.0f, now_us, 1U, true);
    MotorSpeedSample sample;
    assert(Motor_SpeedUpdate(now_us, &sample));
    assert(info().state == MOTOR_TURN_PROBE_FAILED);
    assert(info().fail_reason == MOTOR_TURN_PROBE_REASON_LINK_TIMEOUT);
    assert(!sample.running && sample.duty_a == 0 && sample.duty_b == 0);

    prepare();
    assert(Motor_HeadingDirProbeStart(now_us));
    assert(!Motor_SpeedKeepAlive(now_us + MOTOR_SPEED_DEFAULT_TIMEOUT_US));
    assert(info().state == MOTOR_TURN_PROBE_FAILED);
    assert(info().fail_reason == MOTOR_TURN_PROBE_REASON_LINK_TIMEOUT);
    assert(!state().running);
}

static void test_imu_encoder_and_insufficient_turn_failures(void)
{
    prepare();
    assert(Motor_HeadingDirProbeStart(now_us));
    tick(1.0f, 2U, true, false);
    assert(info().state == MOTOR_TURN_PROBE_FAILED);
    assert(info().fail_reason == MOTOR_TURN_PROBE_REASON_IMU_UNAVAILABLE);

    prepare();
    assert(Motor_HeadingDirProbeStart(now_us));
    tick(0.0f, 1U, false, false);
    assert(info().state == MOTOR_TURN_PROBE_FAILED);
    assert(info().fail_reason == MOTOR_TURN_PROBE_REASON_IMU_UNAVAILABLE);

    prepare();
    assert(Motor_HeadingDirProbeStart(now_us));
    encoder_status = ENCODER_SPEED_INVALID_TRANSITION;
    tick(0.0f, 1U, true, false);
    assert(info().state == MOTOR_TURN_PROBE_FAILED);
    assert(info().fail_reason == MOTOR_TURN_PROBE_REASON_ENCODER_FAULT);

    prepare();
    assert(Motor_HeadingDirProbeStart(now_us));
    const uint32_t start = now_us;
    while (now_us - start < 1510000U && info().state == MOTOR_TURN_PROBE_RUNNING) {
        tick(0.0f, 1U, true, true);
    }
    assert(info().state == MOTOR_TURN_PROBE_FAILED);
    assert(info().fail_reason == MOTOR_TURN_PROBE_REASON_INSUFFICIENT_TURN);
    assert(!state().running);
}

int main(void)
{
    assert(Motor_Init(NULL));
    now_us = 1000U;
    test_turn_sign_and_safe_duty();
    test_turn_ramp_and_timeout_paths();
    test_imu_encoder_and_insufficient_turn_failures();
    puts("motor heading direction probe tests passed");
    return 0;
}
#endif
