#ifdef MOTOR_PROTOCOL_HOST_TEST
#include "../../motor_test_protocol.h"
#include "hardware/motor.h"

#include <assert.h>
#include <stdio.h>

static unsigned sent_lines;

bool Encoder_Read(EncoderSnapshot *snapshot)
{
    (void)snapshot;
    return false;
}

float Encoder_RpmToMps(float rpm)
{
    (void)rpm;
    return 0.0f;
}

static int capture_line(void *context, const char *line, size_t length)
{
    (void)context;
    (void)line;
    (void)length;
    ++sent_lines;
    return 0;
}

bool Motor_SpeedSetPid(const MotorSpeedPidConfig *config)
{
    (void)config;
    return false;
}

bool Motor_SpeedSetDeadzone(const MotorDeadzone *deadzone)
{
    (void)deadzone;
    return false;
}

bool Motor_SpeedSetEncoder(const EncoderSpeedConfig *config, bool invert_a, bool invert_b,
                           uint32_t now_us)
{
    (void)config;
    (void)invert_a;
    (void)invert_b;
    (void)now_us;
    return false;
}

bool Motor_SpeedReadConfig(MotorSpeedConfig *config)
{
    (void)config;
    return false;
}

bool Motor_SpeedReadState(uint32_t now_us, MotorSpeedState *state)
{
    (void)now_us;
    (void)state;
    return false;
}

bool Motor_SpeedReadLatest(uint32_t now_us, MotorSpeedSample *sample)
{
    (void)now_us;
    (void)sample;
    return false;
}

bool Motor_SpeedSetTargets(float target_a_rpm, float target_b_rpm)
{
    (void)target_a_rpm;
    (void)target_b_rpm;
    return false;
}

bool Motor_SpeedStart(uint32_t now_us)
{
    (void)now_us;
    return false;
}

bool Motor_SpeedKeepAlive(uint32_t now_us)
{
    (void)now_us;
    return false;
}

void Motor_SpeedStop(void)
{
}

int main(void)
{
    MotorTestProtocol protocol;
    MotorTest_Init(&protocol, capture_line, NULL, false, false, NULL);
    MotorTest_Receive(&protocol, '\r', 0U, false, true);
    MotorTest_Receive(&protocol, '\n', 0U, false, true);
    assert(protocol.length == 0U && !protocol.overflow);
    assert(protocol.last_id == 0U && sent_lines == 0U);

    MotorTest_Receive(&protocol, '\n', 0U, false, true);
    assert(protocol.length == 0U && sent_lines == 0U);
    puts("motor protocol tests passed: empty LF and CRLF ignored");
    return 0;
}
#endif
