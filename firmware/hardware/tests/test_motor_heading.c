#ifdef MOTOR_HEADING_HOST_TEST
#include "../motor.h"

#include <assert.h>
#include <math.h>
#include <stdio.h>

extern unsigned motor_test_stop_calls;

static uint32_t encoder_time_us;
static int32_t encoder_delta;
static EncoderSpeedStatus encoder_status = ENCODER_SPEED_READY;

bool Encoder_SpeedInit(const EncoderSpeedConfig *config, uint32_t now_us)
{
    (void)config;
    encoder_time_us = now_us;
    return true;
}

EncoderSpeedStatus Encoder_SpeedUpdate(uint32_t now_us, EncoderSpeedSample *sample)
{
    if (encoder_status == ENCODER_SPEED_READY && sample) {
        *sample = (EncoderSpeedSample){
            .time_us = now_us,
            .interval_us = now_us - encoder_time_us,
            .delta_1 = encoder_delta,
            .delta_2 = encoder_delta,
            .rpm_1 = (float)encoder_delta * 6.0f,
            .rpm_2 = (float)encoder_delta * 6.0f,
            .filtered_rpm_1 = (float)encoder_delta * 6.0f,
            .filtered_rpm_2 = (float)encoder_delta * 6.0f,
        };
        encoder_time_us = now_us;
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
    .encoder = {1000.0f, 1000.0f, 0U},
    .pid = {.kp = 5.0f, .ki = 0.0f, .kd = 0.0f, .duty_limit = 1000U, .rpm_limit = 100.0f},
    .deadzone = {0U, 0U, 0U, 0U},
    .host_timeout_us = MOTOR_SPEED_DEFAULT_TIMEOUT_US,
};

static uint32_t now_us;
static uint32_t last_keepalive_us;

static void start_run(float target_a, float target_b, float initial_yaw, int32_t direction)
{
    Motor_SpeedStop();
    encoder_status = ENCODER_SPEED_READY;
    encoder_delta = 0;
    assert(Motor_SpeedInit(&config, now_us));

    MotorSpeedSample sample;
    now_us += ENCODER_SPEED_PERIOD_US;
    assert(Motor_SpeedUpdate(now_us, &sample));
    assert(sample.encoder_status == ENCODER_SPEED_READY);

    Motor_SpeedSetHeading(initial_yaw, 0.0f, now_us, 7U, true);
    assert(Motor_SpeedSetTargets(target_a, target_b));
    assert(Motor_SpeedStart(now_us));
    last_keepalive_us = now_us;
    encoder_delta = direction;
}

static MotorSpeedSample update(float yaw, bool valid, int32_t direction)
{
    now_us += ENCODER_SPEED_PERIOD_US;
    if (now_us - last_keepalive_us >= 100000U) {
        assert(Motor_SpeedKeepAlive(now_us));
        last_keepalive_us = now_us;
    }
    encoder_delta = direction;
    Motor_SpeedSetHeading(yaw, 0.0f, now_us, 7U, valid);
    MotorSpeedSample sample;
    assert(Motor_SpeedUpdate(now_us, &sample));
    return sample;
}

static void test_startup_trim_and_reference_limits(void)
{
    start_run(80.0f, 80.0f, 0.0f, 1);
    MotorSpeedSample sample = update(5.0f, true, 1);
    assert(sample.heading_mode == MOTOR_HEADING_HOLD);
    assert(sample.reference_a_rpm > 0.0f && sample.reference_b_rpm > 0.0f);
    assert(sample.heading_trim_rpm > 0.0f);
    assert(sample.duty_a >= sample.duty_b && sample.duty_b >= 0);
    assert(sample.reference_a_rpm + sample.heading_trim_rpm >
           sample.reference_b_rpm - sample.heading_trim_rpm);

    for (unsigned i = 0; i < 199U; ++i) {
        sample = update(5.0f, true, 1);
        const float base_abs = fminf(fabsf(sample.reference_a_rpm),
                                     fabsf(sample.reference_b_rpm));
        assert(base_abs + fabsf(sample.heading_trim_rpm) <= 100.001f);
        assert(sample.reference_a_rpm + sample.heading_trim_rpm >= 0.0f);
        assert(sample.reference_b_rpm - sample.heading_trim_rpm >= 0.0f);
    }
    assert(sample.duty_a > sample.duty_b && sample.duty_b > 0);
}

static void test_integral_and_conditional_anti_windup(void)
{
    start_run(20.0f, 20.0f, 0.0f, 1);
    MotorSpeedSample sample = update(0.5f, true, 1);
    const float initial_trim = sample.heading_trim_rpm;
    for (unsigned i = 0; i < 500U; ++i) sample = update(0.5f, true, 1);
    assert(sample.heading_trim_rpm > initial_trim + 0.1f);
    assert(sample.heading_trim_rpm <= 3.0f);

    start_run(10.0f, 10.0f, 0.0f, 1);
    for (unsigned i = 0; i < 300U; ++i) sample = update(30.0f, true, 1);
    assert(fabsf(sample.heading_trim_rpm - 3.5f) < 0.02f);
    sample = update(0.0f, true, 1);
    assert(fabsf(sample.heading_trim_rpm) < 0.001f);
}

static void test_heading_adaptation_reduces_crossing_and_recenters(void)
{
    start_run(60.0f, 60.0f, 0.0f, 1);
    MotorSpeedSample sample = {0};
    for (unsigned i = 0; i < 160U; ++i) sample = update(2.0f, true, 1);
    const float sustained_trim = sample.heading_trim_rpm;
    assert(sustained_trim > 0.5f);

    sample = update(-2.0f, true, 1);
    assert(sample.heading_trim_rpm < 0.0f);
    assert(fabsf(sample.heading_trim_rpm) < sustained_trim);

    for (unsigned i = 0; i < 80U; ++i) sample = update(0.0f, true, 1);
    assert(fabsf(sample.heading_trim_rpm) < 0.85f);
}

static void test_startup_static_assist_run_bias_and_zero_target_braking(void)
{
    Motor_SpeedStop();
    MotorSpeedConfig startup_config = config;
    startup_config.pid.kp = 0.001f;
    startup_config.pid.ki = 0.0f;
    startup_config.deadzone = (MotorDeadzone){100U, 100U, 120U, 120U};
    now_us += ENCODER_SPEED_PERIOD_US;
    encoder_status = ENCODER_SPEED_READY;
    encoder_delta = 0;
    assert(Motor_SpeedInit(&startup_config, now_us));
    MotorSpeedSample sample;
    now_us += ENCODER_SPEED_PERIOD_US;
    assert(Motor_SpeedUpdate(now_us, &sample));
    Motor_SpeedSetHeading(0.0f, 0.0f, now_us, 7U, true);
    assert(Motor_SpeedSetTargets(5.0f, 5.0f));
    assert(Motor_SpeedStart(now_us));
    last_keepalive_us = now_us;
    /* First 40 ms stalled gets transient static-friction assist, then cleanly withdraws. */
    int32_t peak_a = 0, peak_b = 0;
    for (unsigned i = 0; i < 25U; ++i) {
        sample = update(0.0f, true, 0);
        if (sample.duty_a > peak_a) peak_a = sample.duty_a;
        if (sample.duty_b > peak_b) peak_b = sample.duty_b;
    }
    assert(sample.running && peak_a >= 100 && peak_b >= 120);
    assert(sample.duty_a >= 55 && sample.duty_a < peak_a);
    assert(sample.duty_b >= 66 && sample.duty_b < peak_b);

    /* Once encoder motion is present, running bias + linear feedforward stays smooth. */
    for (unsigned i = 0; i < 20U; ++i) sample = update(0.0f, true, 1);
    assert(sample.duty_a >= 55 && sample.duty_a < 100);
    assert(sample.duty_b >= 66 && sample.duty_b < 120);

    /* A negative PID correction cannot pull either running wheel below 45% of breakaway duty. */
    Motor_SpeedStop();
    MotorSpeedConfig overspeed_config = startup_config;
    overspeed_config.pid.kp = 20.0f;
    now_us += ENCODER_SPEED_PERIOD_US;
    encoder_delta = 0;
    assert(Motor_SpeedInit(&overspeed_config, now_us));
    now_us += ENCODER_SPEED_PERIOD_US;
    assert(Motor_SpeedUpdate(now_us, &sample));
    Motor_SpeedSetHeading(0.0f, 0.0f, now_us, 7U, true);
    assert(Motor_SpeedSetTargets(20.0f, 20.0f));
    assert(Motor_SpeedStart(now_us));
    last_keepalive_us = now_us;
    for (unsigned i = 0; i < 12U; ++i) sample = update(0.0f, true, 17);
    assert(sample.running && sample.duty_a >= 45 && sample.duty_b >= 54);

    motor_test_stop_calls = 0U;
    assert(Motor_SpeedSetTargets(0.0f, 0.0f));
    for (unsigned i = 0; i < 80U; ++i) sample = update(0.0f, true, 0);
    assert(sample.running && sample.duty_a == 0 && sample.duty_b == 0);
    assert(motor_test_stop_calls > 0U);
    Motor_SpeedStop();
}

static void test_reverse_hold_and_running_relock(void)
{
    start_run(-20.0f, -20.0f, 0.0f, -1);
    MotorSpeedSample sample = update(5.0f, true, 0);
    assert(sample.heading_mode == MOTOR_HEADING_HOLD);
    assert(sample.reference_a_rpm < 0.0f && sample.reference_b_rpm < 0.0f);
    assert(sample.reference_a_rpm + sample.heading_trim_rpm < 0.0f);
    assert(sample.reference_b_rpm - sample.heading_trim_rpm < 0.0f);
    assert(sample.duty_a < 0 && sample.duty_b < 0);

    start_run(20.0f, 30.0f, 12.0f, 1);
    sample = update(12.0f, true, 1);
    assert(sample.heading_mode == MOTOR_HEADING_OFF);
    assert(Motor_SpeedSetTargets(20.0f, 20.0f));
    sample = update(12.0f, true, 1);
    assert(sample.heading_mode == MOTOR_HEADING_HOLD);
    sample = update(14.0f, true, 1);
    assert(fabsf(sample.heading_error_deg - 2.0f) < 0.001f);

    sample = update(14.0f, false, 1);
    assert(!sample.running && sample.heading_mode == MOTOR_HEADING_LOST);
    Motor_SpeedSetHeading(14.0f, 0.0f, now_us, 7U, true);
    assert(Motor_SpeedUpdate(now_us + ENCODER_SPEED_PERIOD_US, &sample));
    assert(sample.heading_mode == MOTOR_HEADING_LOST);
}

static void test_heading_hold_can_be_disabled_and_stop_restores_it(void)
{
    start_run(20.0f, 30.0f, 0.0f, 1);
    Motor_SpeedSetHeadingHoldEnabled(false);
    assert(Motor_SpeedSetTargets(20.0f, 20.0f));
    MotorSpeedSample sample = update(5.0f, true, 1);
    assert(sample.heading_mode == MOTOR_HEADING_OFF);
    assert(sample.heading_trim_rpm == 0.0f);

    Motor_SpeedStop();
    now_us += ENCODER_SPEED_PERIOD_US;
    Motor_SpeedSetHeading(5.0f, 0.0f, now_us, 7U, true);
    assert(Motor_SpeedSetTargets(20.0f, 20.0f));
    MotorSpeedSample idle_sample;
    assert(Motor_SpeedUpdate(now_us, &idle_sample));
    assert(Motor_SpeedStart(now_us));
    last_keepalive_us = now_us;
    sample = update(6.0f, true, 1);
    assert(sample.heading_mode == MOTOR_HEADING_HOLD);
}


static void test_steer_diff_bypass_and_low_speed_reverse(void)
{
    start_run(30.0f, 30.0f, 0.0f, 1);
    Motor_SpeedSetHeadingHoldEnabled(false);
    MotorSpeedSample base_sample = update(0.0f, true, 2);
    for (unsigned i = 0; i < 10U; ++i) base_sample = update(0.0f, true, 2);
    Motor_SpeedSetSteerDiff(15.0f);
    MotorSpeedSample diff_sample = update(0.0f, true, 2);
    assert(diff_sample.running);
    assert(diff_sample.duty_a > base_sample.duty_a);
    assert(diff_sample.duty_b < base_sample.duty_b);

    /* Low-speed reverse crosses zero continuously without freezing at zero. */
    start_run(10.0f, 10.0f, 0.0f, 1);
    Motor_SpeedSetHeadingHoldEnabled(false);
    for (unsigned i = 0; i < 15U; ++i) (void)update(0.0f, true, 1);
    assert(Motor_SpeedSetTargets(-10.0f, -10.0f));
    MotorSpeedSample rev = {0};
    for (unsigned i = 0; i < 25U; ++i) rev = update(0.0f, true, 0);
    assert(rev.running && rev.reference_a_rpm < -5.0f && rev.duty_a < 0);
    Motor_SpeedStop();
}

static void test_steering_respects_requested_direction_and_speed_limit(void)
{
    start_run(30.0f, 30.0f, 0.0f, 0);
    Motor_SpeedSetHeadingHoldEnabled(false);
    Motor_SpeedSetSteerDiff(15.0f);
    MotorSpeedSample sample = update(0.0f, true, 0);
    assert(sample.heading_mode == MOTOR_HEADING_OFF);
    assert(sample.duty_a > 0 && sample.duty_b == 0);
    for (unsigned i = 0; i < 20U; ++i) {
        sample = update(0.0f, true, 0);
        assert(sample.duty_b >= 0);
    }
    assert(sample.duty_b > 0);

    /* A sudden turn while the base slows must not drive the outer wheel
     * harder than the previous steady-state 100 RPM command. */
    start_run(100.0f, 100.0f, 0.0f, 1);
    for (unsigned i = 0; i < 100U; ++i) sample = update(0.0f, true, 1);
    const int32_t duty_at_limit = sample.duty_a;
    assert(duty_at_limit > 0);
    assert(Motor_SpeedSetTargets(50.0f, 50.0f));
    Motor_SpeedSetSteerDiff(50.0f);
    sample = update(0.0f, true, 1);
    assert(sample.duty_a == duty_at_limit);
    assert(sample.duty_b < duty_at_limit);
    Motor_SpeedStop();
}

static void test_steering_reversal_slews_through_zero(void)
{
    start_run(0.0f, 0.0f, 0.0f, 0);
    Motor_SpeedSetSteerDiff(15.0f);
    MotorSpeedSample sample = {0};
    for (unsigned i = 0; i < 10U; ++i) sample = update(0.0f, true, 0);
    assert(sample.duty_a > 0 && sample.duty_b < 0);
    Motor_SpeedSetSteerDiff(-15.0f);
    bool stopped = false;
    for (unsigned i = 0; i < 20U; ++i) {
        const MotorSpeedSample previous = sample;
        sample = update(0.0f, true, 0);
        assert(sample.running);
        if (!stopped) {
            assert(sample.duty_a >= 0 && sample.duty_b <= 0);
            assert(previous.duty_a - sample.duty_a <= 18);
            assert(sample.duty_b - previous.duty_b <= 18);
            stopped = sample.duty_a == 0 && sample.duty_b == 0;
        } else {
            assert(previous.duty_a - sample.duty_a <= 20);
            assert(sample.duty_b - previous.duty_b <= 20);
        }
    }
    assert(stopped && sample.duty_a < 0 && sample.duty_b > 0);
    /* Zero common-mode speed still requires feedback during a pivot. */
    for (unsigned i = 0; i < 52U && sample.running; ++i) sample = update(0.0f, true, 0);
    assert(!sample.running && sample.fault == MOTOR_SPEED_FAULT_FEEDBACK_A);
    assert(sample.duty_a == 0 && sample.duty_b == 0);
}

static void test_inner_wheel_pwm_fall_rate(void)
{
    start_run(80.0f, 80.0f, 0.0f, 8);
    MotorSpeedSample sample = {0};
    for (unsigned i = 0; i < 80U; ++i) sample = update(0.0f, true, 8);
    const int32_t before_duty = sample.duty_a;
    assert(sample.running && before_duty >= 220);

    Motor_SpeedSetSteerDiff(-70.0f);
    for (unsigned i = 0; i < 10U; ++i) sample = update(0.0f, true, 8);
    assert(sample.running && before_duty - sample.duty_a >= 150);
    Motor_SpeedStop();
}

static void test_internal_steps_do_not_refresh_host_timeout(void)
{
    now_us = UINT32_MAX - 100000U;
    start_run(0.0f, 0.0f, 0.0f, 0);
    const uint32_t start = now_us;
    MotorSpeedSample sample;
    while (now_us - start < MOTOR_SPEED_DEFAULT_TIMEOUT_US) {
        now_us += ENCODER_SPEED_PERIOD_US;
        assert(Motor_SpeedUpdate(now_us, &sample));
        if (now_us - start == MOTOR_SPEED_DEFAULT_TIMEOUT_US) break;
        assert(sample.running);
        Motor_SpeedStop();
        assert(Motor_SpeedStartNextStep(now_us));
    }
    assert(!sample.running && sample.fault == MOTOR_SPEED_FAULT_HOST_TIMEOUT);
    assert(!Motor_SpeedStartNextStep(now_us));
    assert(Motor_SpeedStart(now_us));
    Motor_SpeedStop();
}

static void test_deceleration_to_pivot_does_not_snap_inner_wheel(void)
{
    start_run(60.0f, 60.0f, 0.0f, 3);
    Motor_SpeedSetHeadingHoldEnabled(false);
    MotorSpeedSample sample = {0};
    for (unsigned i = 0U; i < 50U; ++i) sample = update(0.0f, true, 3);
    assert(sample.running && sample.reference_b_rpm >= 59.0f && sample.duty_b > 0);
    assert(Motor_SpeedSetTargets(0.0f, 0.0f));
    Motor_SpeedSetSteerDiff(15.0f);
    for (unsigned i = 0U; i < 12U; ++i) {
        sample = update(0.0f, true, 3);
        assert(sample.running && sample.duty_b > 0);
    }
    Motor_SpeedStop();
}

static void test_speed_pid_filtered_derivative_attenuates_ripple(void)
{
    Motor_SpeedStop();
    MotorSpeedConfig d_cfg = config;
    d_cfg.pid.kp = 0.0f;
    d_cfg.pid.ki = 0.001f;
    d_cfg.pid.kd = 0.04f;
    now_us += ENCODER_SPEED_PERIOD_US;
    encoder_status = ENCODER_SPEED_READY;
    encoder_delta = 0;
    assert(Motor_SpeedInit(&d_cfg, now_us));
    MotorSpeedSample sample = {0};
    now_us += ENCODER_SPEED_PERIOD_US;
    assert(Motor_SpeedUpdate(now_us, &sample));
    Motor_SpeedSetHeading(0.0f, 0.0f, now_us, 7U, true);
    assert(Motor_SpeedSetTargets(40.0f, 40.0f));
    assert(Motor_SpeedStart(now_us));
    Motor_SpeedSetHeadingHoldEnabled(false);
    last_keepalive_us = now_us;

    int32_t min_duty = 10000, max_duty = -10000;
    for (unsigned i = 0U; i < 60U; ++i) {
        sample = update(0.0f, true, (i & 1U) ? 7 : 6);
        if (i >= 40U) {
            if (sample.duty_a < min_duty) min_duty = sample.duty_a;
            if (sample.duty_a > max_duty) max_duty = sample.duty_a;
        }
    }
    assert(sample.running && (max_duty - min_duty) <= 13);
    Motor_SpeedStop();
}

int main(void)
{
    assert(Motor_Init(NULL));
    now_us = 1000U;
    test_startup_trim_and_reference_limits();
    test_integral_and_conditional_anti_windup();
    test_heading_adaptation_reduces_crossing_and_recenters();
    test_reverse_hold_and_running_relock();
    test_heading_hold_can_be_disabled_and_stop_restores_it();
    test_startup_static_assist_run_bias_and_zero_target_braking();
    test_steer_diff_bypass_and_low_speed_reverse();
    test_steering_respects_requested_direction_and_speed_limit();
    test_steering_reversal_slews_through_zero();
    test_inner_wheel_pwm_fall_rate();
    test_deceleration_to_pivot_does_not_snap_inner_wheel();
    test_speed_pid_filtered_derivative_attenuates_ripple();
    test_internal_steps_do_not_refresh_host_timeout();
    puts("motor heading tests passed");
    return 0;
}
#endif
