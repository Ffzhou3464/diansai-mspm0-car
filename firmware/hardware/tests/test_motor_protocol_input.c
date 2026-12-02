#ifdef MOTOR_PROTOCOL_HOST_TEST
#include "../../motor_test_protocol.h"
#include "hardware/motor.h"

#include <assert.h>
#include <stdio.h>
#include <string.h>

static unsigned sent_lines;
static unsigned probe_start_count;
static uint16_t step_base_delta, step_delta;
static MotorSpeedState test_state;
static MotorSpeedConfig test_config;
static char last_reply[192];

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
    if (length < sizeof last_reply) {
        memcpy(last_reply, line, length);
        last_reply[length] = '\0';
    }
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
    if (!config) return false;
    *config = test_config;
    return true;
}

bool Motor_SpeedReadState(uint32_t now_us, MotorSpeedState *state)
{
    (void)now_us;
    if (!state) return false;
    *state = test_state;
    return true;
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
    return test_state.running;
}

bool Motor_DeadzoneProbeStart(uint32_t now_us)
{
    (void)now_us;
    if (!test_state.feedback_ready || test_state.running) return false;
    ++probe_start_count;
    test_state.running = true;
    test_state.duty_a = 20;
    return true;
}

bool Motor_DeadzoneProbeRead(MotorDeadzoneProbeInfo *probe)
{
    if (!probe) return false;
    *probe = (MotorDeadzoneProbeInfo){
        .state = test_state.running ? MOTOR_DZ_PROBE_RUNNING : MOTOR_DZ_PROBE_IDLE,
    };
    return true;
}

bool Motor_StepIdStart(uint32_t now_us, uint16_t base, uint16_t step)
{
    (void)now_us;
    if (!test_state.feedback_ready || test_state.running || base < 10U || step < 40U) return false;
    step_base_delta = base;
    step_delta = step;
    test_state.running = true;
    test_state.duty_a = 90;
    test_state.duty_b = 110;
    return true;
}

bool Motor_StepIdRead(MotorStepIdInfo *info)
{
    if (!info) return false;
    *info = (MotorStepIdInfo){
        .state = test_state.running ? MOTOR_STEP_ID_RUNNING : MOTOR_STEP_ID_IDLE,
    };
    return true;
}

void Motor_SpeedStop(void)
{
    test_state.running = false;
    test_state.duty_a = 0;
    test_state.duty_b = 0;
}

static void receive_line(MotorTestProtocol *protocol, const char *line, uint32_t now_us, bool imu_busy)
{
    while (*line) MotorTest_Receive(protocol, (uint8_t)*line++, now_us, imu_busy, true);
}

int main(void)
{
    MotorTestProtocol protocol;
    test_config = (MotorSpeedConfig){
        .pid = {.duty_limit = 1000U, .rpm_limit = 100.0f},
        .host_timeout_us = 500000U,
    };
    test_state = (MotorSpeedState){.feedback_ready = true, .encoder_status = ENCODER_SPEED_READY};
    MotorTest_Init(&protocol, capture_line, NULL, false, false, NULL);
    MotorTest_Receive(&protocol, '\r', 0U, false, true);
    MotorTest_Receive(&protocol, '\n', 0U, false, true);
    assert(protocol.length == 0U && !protocol.overflow);
    assert(protocol.last_id == 0U && sent_lines == 0U);

    MotorTest_Receive(&protocol, '\n', 0U, false, true);
    assert(protocol.length == 0U && sent_lines == 0U);

    receive_line(&protocol, "MCTL,1,1,PROBEDZ\n", 10000U, false);
    assert(probe_start_count == 1U && test_state.running);
    assert(strstr(last_reply, "MCTL,1,1,PROBEDZ,OK,1,1,1,") == last_reply);
    receive_line(&protocol, "MCTL,1,2,PROBEDZ\n", 11000U, false);
    assert(strstr(last_reply, "MCTL,1,2,PROBEDZ,ERR,7") == last_reply);
    receive_line(&protocol, "MCTL,1,3,SETDZ,1,1,1,1\n", 12000U, false);
    assert(strstr(last_reply, "MCTL,1,3,SETDZ,ERR,7") == last_reply);
    receive_line(&protocol, "MCTL,1,4,SETPID,AB,1000,0,0,300,10000\n", 13000U, false);
    assert(strstr(last_reply, "MCTL,1,4,SETPID,ERR,7") == last_reply);
    receive_line(&protocol, "MCTL,1,5,SETENC,1000,1000,0,0\n", 14000U, false);
    assert(strstr(last_reply, "MCTL,1,5,SETENC,ERR,7") == last_reply);
    receive_line(&protocol, "MCTL,1,6,SAVE\n", 15000U, false);
    assert(strstr(last_reply, "MCTL,1,6,SAVE,ERR,7") == last_reply);
    receive_line(&protocol, "MCTL,1,7,START\n", 16000U, false);
    assert(strstr(last_reply, "MCTL,1,7,START,ERR,7") == last_reply);
    receive_line(&protocol, "MCTL,1,8,STOP\n", 17000U, false);
    assert(!test_state.running && strstr(last_reply, "MCTL,1,8,STOP,OK,") == last_reply);
    receive_line(&protocol, "MCTL,1,9,PROBEDZ\n", 18000U, true);
    assert(strstr(last_reply, "MCTL,1,9,PROBEDZ,ERR,8") == last_reply);
    test_state.feedback_ready = false;
    receive_line(&protocol, "MCTL,1,10,PROBEDZ\n", 19000U, false);
    assert(strstr(last_reply, "MCTL,1,10,PROBEDZ,ERR,9") == last_reply);

    test_state.feedback_ready = true;
    receive_line(&protocol, "MCTL,1,11,STEPID,40,160\n", 20000U, false);
    assert(step_base_delta == 40U && step_delta == 160U && test_state.running);
    assert(strstr(last_reply, "MCTL,1,11,STEPID,OK,1,1,1,") == last_reply);
    receive_line(&protocol, "MCTL,1,12,PROBEDZ\n", 21000U, false);
    assert(strstr(last_reply, "MCTL,1,12,PROBEDZ,ERR,7") == last_reply);
    receive_line(&protocol, "MCTL,1,13,SETDZ,1,1,1,1\n", 22000U, false);
    assert(strstr(last_reply, "MCTL,1,13,SETDZ,ERR,7") == last_reply);
    receive_line(&protocol, "MCTL,1,14,SETPID,AB,1000,0,0,300,10000\n", 23000U, false);
    assert(strstr(last_reply, "MCTL,1,14,SETPID,ERR,7") == last_reply);
    receive_line(&protocol, "MCTL,1,15,SETENC,1000,1000,0,0\n", 24000U, false);
    assert(strstr(last_reply, "MCTL,1,15,SETENC,ERR,7") == last_reply);
    receive_line(&protocol, "MCTL,1,16,SAVE\n", 25000U, false);
    assert(strstr(last_reply, "MCTL,1,16,SAVE,ERR,7") == last_reply);
    receive_line(&protocol, "MCTL,1,17,START\n", 26000U, false);
    assert(strstr(last_reply, "MCTL,1,17,START,ERR,7") == last_reply);
    receive_line(&protocol, "MCTL,1,18,TARGET,100,100\n", 27000U, false);
    assert(strstr(last_reply, "MCTL,1,18,TARGET,ERR,7") == last_reply);
    receive_line(&protocol, "MCTL,1,19,STOP\n", 28000U, false);
    assert(!test_state.running && strstr(last_reply, "MCTL,1,19,STOP,OK,") == last_reply);
    receive_line(&protocol, "MCTL,1,20,STEPID,9,160\n", 29000U, false);
    assert(strstr(last_reply, "MCTL,1,20,STEPID,ERR,6") == last_reply);

    puts("motor protocol tests passed: empty lines, PROBEDZ, STEPID, running guards and STOP");
    return 0;
}
#endif
