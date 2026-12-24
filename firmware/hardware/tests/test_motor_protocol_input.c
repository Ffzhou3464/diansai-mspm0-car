#ifdef MOTOR_PROTOCOL_HOST_TEST
#include "../../motor_test_protocol.h"
#include "hardware/motor.h"
#include "hardware/motion.h"

#include <assert.h>
#include <stdio.h>
#include <string.h>

static unsigned sent_lines;
static unsigned probe_start_count;
static unsigned turn_probe_start_count;
static uint16_t step_base_delta, step_delta;
static MotorSpeedState test_state;
static MotorSpeedConfig test_config;
static char last_reply[192];
static bool encoder_invert_a, encoder_invert_b;
static bool encoder_readable = true;
static bool allow_speed_start;
static bool heading_hold_enabled = true;
static uint16_t test_kv_a_m = 2800U, test_kv_b_m = 2800U;

typedef struct {
    uint32_t words[2][MOTOR_STORE_WORDS];
} ProtocolFlash;

static bool flash_read(void *context, unsigned slot, uint32_t *out, unsigned count)
{
    ProtocolFlash *flash = context;
    memcpy(out, flash->words[slot], count * sizeof(uint32_t));
    return true;
}

static bool flash_verify(void *context, unsigned slot, const uint32_t *words, unsigned count)
{
    ProtocolFlash *flash = context;
    return memcmp(flash->words[slot], words, count * sizeof(uint32_t)) == 0;
}

static bool flash_erase(void *context, unsigned slot)
{
    ProtocolFlash *flash = context;
    memset(flash->words[slot], 0xFF, sizeof flash->words[slot]);
    return true;
}

static bool flash_program(void *context, unsigned slot, unsigned offset, const uint32_t words[2])
{
    ProtocolFlash *flash = context;
    flash->words[slot][offset] = words[0];
    flash->words[slot][offset + 1U] = words[1];
    return true;
}

bool Encoder_Read(EncoderSnapshot *snapshot)
{
    if (!encoder_readable) return false;
    *snapshot = (EncoderSnapshot){1768, -1768, 0U, 2U};
    return true;
}

bool Encoder_GetPolarity(bool *invert_a, bool *invert_b)
{
    if (!invert_a || !invert_b) return false;
    *invert_a = encoder_invert_a;
    *invert_b = encoder_invert_b;
    return true;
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

bool Motor_SpeedGetFeedforward(uint16_t *kv_a_m, uint16_t *kv_b_m)
{
    if (!kv_a_m || !kv_b_m) return false;
    *kv_a_m = test_kv_a_m;
    *kv_b_m = test_kv_b_m;
    return true;
}

bool Motor_SpeedSetFeedforward(uint16_t kv_a_m, uint16_t kv_b_m)
{
    if (test_state.running || kv_a_m < 300U || kv_a_m > 8000U ||
        kv_b_m < 300U || kv_b_m > 8000U) return false;
    test_kv_a_m = kv_a_m;
    test_kv_b_m = kv_b_m;
    return true;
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
    if (!allow_speed_start) return false;
    test_state.target_a_rpm = target_a_rpm;
    test_state.target_b_rpm = target_b_rpm;
    return true;
}

bool Motor_SpeedStart(uint32_t now_us)
{
    (void)now_us;
    if (!allow_speed_start) return false;
    test_state.running = true;
    return true;
}

bool Motor_SpeedStartNextStep(uint32_t now_us)
{
    return Motor_SpeedStart(now_us);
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

bool Motor_HeadingDirProbeStart(uint32_t now_us)
{
    (void)now_us;
    if (!test_state.feedback_ready || test_state.running) return false;
    ++turn_probe_start_count;
    test_state.running = true;
    test_state.duty_a = 55;
    test_state.duty_b = -55;
    return true;
}

bool Motor_HeadingDirProbeRead(MotorTurnProbeInfo *probe)
{
    if (!probe) return false;
    *probe = (MotorTurnProbeInfo){
        .state = test_state.running ? MOTOR_TURN_PROBE_RUNNING : MOTOR_TURN_PROBE_IDLE,
    };
    return true;
}

void Motor_SpeedStop(void)
{
    test_state.running = false;
    test_state.duty_a = 0;
    test_state.duty_b = 0;
    heading_hold_enabled = true;
}

void Motor_SpeedSetHeadingHoldEnabled(bool enabled)
{
    heading_hold_enabled = enabled;
}
void Motor_SpeedSetSteerDiff(float diff_rpm) { (void)diff_rpm; }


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

    receive_line(&protocol, "MCTL,1,21,PROBETURN\n", 30000U, true);
    assert(strstr(last_reply, "MCTL,1,21,PROBETURN,ERR,8") == last_reply);
    test_state.feedback_ready = false;
    receive_line(&protocol, "MCTL,1,22,PROBETURN\n", 31000U, false);
    assert(strstr(last_reply, "MCTL,1,22,PROBETURN,ERR,9") == last_reply);
    test_state.feedback_ready = true;
    receive_line(&protocol, "MCTL,1,23,PROBETURN\n", 32000U, false);
    assert(turn_probe_start_count == 1U && test_state.running);
    assert(strstr(last_reply, "MCTL,1,23,PROBETURN,OK,1,1,1,") == last_reply);
    receive_line(&protocol, "MCTL,1,24,PROBETURN\n", 33000U, false);
    assert(strstr(last_reply, "MCTL,1,24,PROBETURN,ERR,7") == last_reply);
    receive_line(&protocol, "MCTL,1,25,TARGET,100,100\n", 34000U, false);
    assert(strstr(last_reply, "MCTL,1,25,TARGET,ERR,7") == last_reply);
    receive_line(&protocol, "MCTL,1,26,STOP\n", 35000U, false);
    assert(!test_state.running && strstr(last_reply, "MCTL,1,26,STOP,OK,") == last_reply);

    ProtocolFlash flash;
    memset(&flash, 0xFF, sizeof flash);
    MotorStore store;
    MotorStore_Init(&store, (MotorStorePort){
        .context = &flash, .read = flash_read, .verify = flash_verify,
        .erase = flash_erase, .program_word = flash_program,
    });
    test_config = (MotorSpeedConfig){
        .encoder = {1768.0f, 1768.0f, 50000U},
        .pid = {.kp = 2.0f, .ki = 6.0f, .duty_limit = 200U, .rpm_limit = 100.0f},
        .deadzone = {50U, 50U, 50U, 50U},
        .host_timeout_us = MOTOR_SPEED_DEFAULT_TIMEOUT_US,
        .heading_invert = true,
    };
    encoder_invert_a = encoder_invert_b = true;
    MotorTest_Init(&protocol, capture_line, NULL, false, false, &store);
    receive_line(&protocol, "MCTL,1,1,GETENC\n", 36000U, false);
    assert(strcmp(last_reply, "MCTL,1,1,GETENC,OK,1768,1768,1,1,1768,-1768,0,2\n") == 0);
    receive_line(&protocol, "MCTL,1,2,SAVE\n", 37000U, false);
    assert(strstr(last_reply, "MCTL,1,2,SAVE,OK,") == last_reply);
    assert(store.saved.invert_mask == 7U);
    encoder_readable = false;
    receive_line(&protocol, "MCTL,1,3,GETENC\n", 38000U, false);
    assert(strcmp(last_reply, "MCTL,1,3,GETENC,ERR,5\n") == 0);
    encoder_readable = true;

    /* 前馈读写独立命令；GETSTORE 仍严格为 6 字段且随 Kv 变化反映未保存状态。 */
    receive_line(&protocol, "MCTL,1,4,GETFF\n", 38500U, false);
    assert(strcmp(last_reply, "MCTL,1,4,GETFF,OK,2800,2800\n") == 0);
    receive_line(&protocol, "MCTL,1,5,SETFF,4000,6000\n", 38600U, false);
    assert(strcmp(last_reply, "MCTL,1,5,SETFF,OK,4000,6000\n") == 0);
    receive_line(&protocol, "MCTL,1,6,GETFF\n", 38700U, false);
    assert(strcmp(last_reply, "MCTL,1,6,GETFF,OK,4000,6000\n") == 0);
    receive_line(&protocol, "MCTL,1,7,SETFF,200,6000\n", 38800U, false);
    assert(strcmp(last_reply, "MCTL,1,7,SETFF,ERR,6\n") == 0);
    receive_line(&protocol, "MCTL,1,8,SETFF,x,6000\n", 38900U, false);
    assert(strcmp(last_reply, "MCTL,1,8,SETFF,ERR,1\n") == 0);
    receive_line(&protocol, "MCTL,1,9,GETSTORE\n", 39000U, false);
    assert(strstr(last_reply, "MCTL,1,9,GETSTORE,OK,2,0,") == last_reply);
    receive_line(&protocol, "MCTL,1,10,SAVE\n", 39100U, false);
    assert(strstr(last_reply, "MCTL,1,10,SAVE,OK,") == last_reply);
    assert(store.saved.kv_a_m == 4000U && store.saved.kv_b_m == 6000U);
    receive_line(&protocol, "MCTL,1,11,GETSTORE\n", 39200U, false);
    assert(strstr(last_reply, "MCTL,1,11,GETSTORE,OK,2,1,") == last_reply);
    receive_line(&protocol, "MCTL,1,12,GETSTORE,OK,1,1,1,1,1\n", 39300U, false);
    assert(strstr(last_reply, "MCTL,1,12,GETSTORE,ERR,1") == last_reply);

    Motion_Init();
    test_state = (MotorSpeedState){.feedback_ready = true,
                                   .encoder_status = ENCODER_SPEED_READY};
    allow_speed_start = true;
    MotorTest_Init(&protocol, capture_line, NULL, false, false, &store);
    MotorTest_SetImuState(&protocol, 0.0f, 0.0f, 0U, true);
    receive_line(&protocol, "MCTL,1,1,ODOMRESET\n", 40000U, false);
    assert(strstr(last_reply, "MCTL,1,1,ODOMRESET,OK,1,0,1,") == last_reply);
    receive_line(&protocol, "MCTL,1,2,MOVE,1000,20\n", 41000U, false);
    assert(Motion_IsRunning());
    assert(strstr(last_reply, "MCTL,1,2,MOVE,OK,1,1,1,") == last_reply);
    receive_line(&protocol, "MCTL,1,3,TARGET,100,100\n", 42000U, false);
    assert(strstr(last_reply, "MCTL,1,3,TARGET,ERR,7") == last_reply);
    receive_line(&protocol, "MCTL,1,4,START\n", 43000U, false);
    assert(strstr(last_reply, "MCTL,1,4,START,ERR,7") == last_reply);
    receive_line(&protocol, "MCTL,1,5,PROBEDZ\n", 44000U, false);
    assert(strstr(last_reply, "MCTL,1,5,PROBEDZ,ERR,7") == last_reply);
    receive_line(&protocol, "MCTL,1,6,SAVE\n", 45000U, false);
    assert(strstr(last_reply, "MCTL,1,6,SAVE,ERR,7") == last_reply);
    receive_line(&protocol, "MCTL,1,7,STOP\n", 46000U, false);
    assert(!Motion_IsRunning() && !test_state.running);
    assert(test_state.target_a_rpm == 0.0f && test_state.target_b_rpm == 0.0f);
    assert(strstr(last_reply, "MCTL,1,7,STOP,OK,") == last_reply);

    Motion_Init();
    test_state = (MotorSpeedState){.feedback_ready = true,
                                   .encoder_status = ENCODER_SPEED_READY};
    Motion_SetGrayInput(0x18U, 50000U, true);
    MotorTest_Init(&protocol, capture_line, NULL, false, false, &store);
    receive_line(&protocol, "MCTL,1,1,TRACK,101,1800,120,1,600,2\n", 51000U, false);
    assert(strstr(last_reply, "MCTL,1,1,TRACK,ERR,6") == last_reply);
    receive_line(&protocol, "MCTL,1,2,TRACK,30,1800,120,1,600,2\n", 52000U, false);
    assert(Motion_IsRunning() && test_state.running && !heading_hold_enabled);
    assert(strstr(last_reply, "MCTL,1,2,TRACK,OK,1,1,1,0,") == last_reply);
    receive_line(&protocol, "MCTL,1,3,TARGET,100,100\n", 53000U, false);
    assert(strstr(last_reply, "MCTL,1,3,TARGET,ERR,7") == last_reply);
    receive_line(&protocol, "MCTL,1,4,STOP\n", 54000U, false);
    assert(!Motion_IsRunning() && !test_state.running && heading_hold_enabled);
    assert(test_state.target_a_rpm == 0.0f && test_state.target_b_rpm == 0.0f);
    assert(strstr(last_reply, "MCTL,1,4,STOP,OK,") == last_reply);
    receive_line(&protocol, "MCTL,1,5,TRACK,2,1800,120,1,600,2\n", 55000U, false);
    assert(strstr(last_reply, "MCTL,1,5,TRACK,ERR,6") == last_reply);
    receive_line(&protocol, "MCTL,1,6,TRACK,5,1800,120,24,600,2\n", 56000U, false);
    assert(strstr(last_reply, "MCTL,1,6,TRACK,ERR,6") == last_reply);
    receive_line(&protocol, "MCTL,1,7,TRACK,5,1800,120,32,600,2\n", 56500U, false);
    assert(strstr(last_reply, "MCTL,1,7,TRACK,ERR,6") == last_reply);
    receive_line(&protocol, "MCTL,1,8,TRACK,5,1800,120,8,600,2\n", 56700U, false);
    assert(strstr(last_reply, ",TRACK,OK,1,1,1,") != NULL);
    receive_line(&protocol, "MCTL,1,9,STOP\n", 56800U, false);
    receive_line(&protocol, "MCTL,1,10,TRACK,5,1800,120,16,600,2\n", 56900U, false);
    assert(strstr(last_reply, ",TRACK,OK,1,1,1,") != NULL);
    receive_line(&protocol, "MCTL,1,11,STOP\n", 56950U, false);
    receive_line(&protocol, "MCTL,1,12,TRACK,5,1800,120,9,600,2,45\n", 56960U, false);
    assert(strstr(last_reply, ",TRACK,OK,1,1,1,") != NULL);
    receive_line(&protocol, "MCTL,1,13,STOP\n", 56970U, false);
    receive_line(&protocol, "MCTL,1,14,TRACK,5,1800,120,9,600,2,201\n", 56980U, false);
    assert(strstr(last_reply, "MCTL,1,14,TRACK,ERR,6") == last_reply);
    for (uint32_t flags = 4U; flags <= 7U; ++flags) {
        const uint32_t id = 16U + flags * 2U;
        char command[96];
        (void)snprintf(command, sizeof command,
                       "MCTL,1,%lu,TRACK,5,1800,120,%lu,600,2\n",
                       (unsigned long)id, (unsigned long)flags);
        receive_line(&protocol, command, 57000U + flags * 2000U, false);
        assert(Motion_IsRunning() && test_state.running);
        assert(strstr(last_reply, ",TRACK,OK,1,1,1,") != NULL);
        (void)snprintf(command, sizeof command, "MCTL,1,%lu,STOP\n", (unsigned long)(id + 1U));
        receive_line(&protocol, command, 58000U + flags * 2000U, false);
        assert(!Motion_IsRunning() && !test_state.running);
    }
    receive_line(&protocol, "MCTL,1,40,TRACK,30,1800,120,1,600,2\n", 110000U, false);
    assert(strstr(last_reply, "MCTL,1,40,TRACK,ERR,5") == last_reply);

    Motion_Init();
    test_state = (MotorSpeedState){.feedback_ready = true,
                                   .encoder_status = ENCODER_SPEED_READY};
    MotorTest_Init(&protocol, capture_line, NULL, false, false, &store);
    receive_line(&protocol, "MCTL,1,1,SEQSTART\n", 60000U, false);
    assert(strstr(last_reply, "MCTL,1,1,SEQSTART,ERR,5") == last_reply);
    receive_line(&protocol, "MCTL,1,2,SEQCLEAR\n", 61000U, false);
    assert(strstr(last_reply, "MCTL,1,2,SEQCLEAR,OK,1,0,1,") == last_reply);
    receive_line(&protocol, "MCTL,1,3,SEQADD,WAIT,49\n", 62000U, false);
    assert(strstr(last_reply, "MCTL,1,3,SEQADD,ERR,6") == last_reply);
    receive_line(&protocol, "MCTL,1,4,SEQADD,WAIT,100\n", 63000U, false);
    assert(strstr(last_reply, "MCTL,1,4,SEQADD,OK,1,0,1,") == last_reply);
    receive_line(&protocol, "MCTL,1,5,SEQSTART\n", 64000U, false);
    MotionSeqInfo sequence;
    assert(Motion_ReadSeq(&sequence) && sequence.state == MOTION_SEQ_RUNNING &&
           sequence.current_step == 1U && sequence.total_steps == 1U &&
           sequence.step_mode == MOTION_MODE_WAIT);
    assert(test_state.running && strstr(last_reply, "MCTL,1,5,SEQSTART,OK,1,1,1,") == last_reply);
    receive_line(&protocol, "MCTL,1,6,SEQADD,WAIT,100\n", 65000U, false);
    assert(strstr(last_reply, "MCTL,1,6,SEQADD,ERR,7") == last_reply);
    receive_line(&protocol, "MCTL,1,7,STOP\n", 66000U, false);
    assert(Motion_ReadSeq(&sequence) && sequence.state == MOTION_SEQ_ABORTED &&
           sequence.reason == MOTION_REASON_STOPPED);
    assert(!test_state.running && strstr(last_reply, "MCTL,1,7,STOP,OK,") == last_reply);

    /* 7 字段 MOVE 协议兼容：带目标绝对航向 target_yaw_cdeg。 */
    Motion_Init();
    test_state = (MotorSpeedState){.feedback_ready = true,
                                   .encoder_status = ENCODER_SPEED_READY};
    MotorTest_Init(&protocol, capture_line, NULL, false, false, &store);
    MotorTest_SetImuState(&protocol, 0.0f, 0.0f, 0U, true);
    receive_line(&protocol, "MCTL,1,1,MOVE,400,25,9000\n", 70000U, false);
    assert(Motion_IsRunning() && strstr(last_reply, "MCTL,1,1,MOVE,OK,") == last_reply);
    receive_line(&protocol, "MCTL,1,2,STOP\n", 71000U, false);
    assert(!Motion_IsRunning());
    receive_line(&protocol, "MCTL,1,3,MOVE,400,25,40000\n", 72000U, false);
    assert(strstr(last_reply, "MCTL,1,3,MOVE,ERR,6") == last_reply);
    MotorTest_SetImuState(&protocol, 0.0f, 0.0f, 0U, false);
    receive_line(&protocol, "MCTL,1,4,MOVE,400,25,0\n", 73000U, false);
    assert(strstr(last_reply, "MCTL,1,4,MOVE,ERR,9") == last_reply);

    /* Track gyro damping online read/write (GETTRKGYRO / SETTRKGYRO). */
    receive_line(&protocol, "MCTL,1,5,GETTRKGYRO\n", 74000U, false);
    assert(strcmp(last_reply, "MCTL,1,5,GETTRKGYRO,OK,60\n") == 0);
    receive_line(&protocol, "MCTL,1,6,SETTRKGYRO,125\n", 74500U, false);
    assert(strcmp(last_reply, "MCTL,1,6,SETTRKGYRO,OK,125\n") == 0);
    receive_line(&protocol, "MCTL,1,7,SETTRKGYRO,1001\n", 75000U, false);
    assert(strcmp(last_reply, "MCTL,1,7,SETTRKGYRO,ERR,6\n") == 0);
    test_state.running = true;
    receive_line(&protocol, "MCTL,1,8,SETTRKGYRO,80\n", 75500U, false);
    assert(strcmp(last_reply, "MCTL,1,8,SETTRKGYRO,ERR,7\n") == 0);
    test_state.running = false;
    receive_line(&protocol, "MCTL,1,9,SETTRKGYRO,60\n", 76000U, false);
    assert(strcmp(last_reply, "MCTL,1,9,SETTRKGYRO,OK,60\n") == 0);

    puts("motor protocol tests passed: empty lines, TRACK range/readiness, motion and sequence commands, probe actions, GETFF/SETFF, polarity persistence, running guards and STOP");
    return 0;
}
#endif
