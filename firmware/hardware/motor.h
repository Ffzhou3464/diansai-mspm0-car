#ifndef MOTOR_H
#define MOTOR_H

#include "ti_msp_dl_config.h"
#include "encoder.h"
#include "motor_store.h"

#define MOTOR_PWM_HZ 20000U

typedef struct {
    GPIO_Regs *port;
    uint32_t pin;     /* 单个 DL_GPIO_PIN_n */
    uint32_t iomux;   /* IOMUX_PINCMn */
} MotorGpio;

typedef struct {
    GPTIMER_Regs *timer;
    DL_TIMER_CC_INDEX cc;
    uint32_t iomux;
    uint32_t function;  /* IOMUX_PINCMn_PF_TIMx_CCPy，使用非反相输出 */
    uint32_t bus_hz;    /* 所选定时器的 BUSCLK，按其时钟域填写 */
} MotorPwm;

typedef struct {
    MotorPwm pwma;  /* J_CTRL-7 */
    MotorGpio ain1; /* J_CTRL-5 */
    MotorGpio ain2; /* J_CTRL-6 */
    MotorPwm pwmb;  /* J_CTRL-1 */
    MotorGpio bin1; /* J_CTRL-3 */
    MotorGpio bin2; /* J_CTRL-2 */
    MotorGpio stby; /* J_CTRL-4 */
    bool invert_a;
    bool invert_b;
} MotorConfig;

/* 采用拓展板排针引出的空闲 MCU 引脚。接线顺序见 motor.c。 */
extern const MotorConfig Motor_BoardConfig;

/* 按拓展板 J_CTRL 引脚定义配置。MCU 端取实际接线及对应的复用功能。
 * 在 SYSCFG_DL_init() 后从主循环调用。PWM 定时器由本模块独占，勿选时基 TIMG12。
 * 两路可共用同一计时器的不同 CCP。初始化成功后 STBY 仍为低电平。 */
bool Motor_Init(const MotorConfig *config);

/* 主循环接口。使能时从滑行状态开始。关闭后清除两路驱动状态。 */
void Motor_Enable(bool enable);

/* 两路有符号占空比，单位千分比，超限自动限幅，0 为滑行。 */
void Motor_SetSpeed(int32_t duty_a, int32_t duty_b);

/* 使能状态下短接制动两路电机。 */
void Motor_Stop(void);

#define MOTOR_SPEED_DEFAULT_TIMEOUT_US 500000U
#define MOTOR_HEADING_MAX_AGE_US 30000U

typedef struct {
    float kp;   /* 千分比 / RPM */
    float ki;   /* 千分比 / (RPM * s) */
    float kd;   /* 千分比 * s / RPM，作用于滤波后的测量值 */
    uint16_t duty_limit; /* 1..1000 */
    float rpm_limit;     /* 允许的目标转速绝对值 */
} MotorSpeedPidConfig;

typedef struct {
    uint16_t a_forward, a_reverse, b_forward, b_reverse; /* 最小有效 PWM，千分比 */
} MotorDeadzone;

typedef struct {
    /* 两路驱动、编码器与限幅配置；死区按 A正/A反/B正/B反排列。 */
    EncoderSpeedConfig encoder;
    MotorSpeedPidConfig pid;
    MotorDeadzone deadzone;
    uint32_t host_timeout_us;
    bool heading_invert;
} MotorSpeedConfig;

typedef enum {
    MOTOR_SPEED_FAULT_NONE = 0,
    MOTOR_SPEED_FAULT_HOST_TIMEOUT = 1,
    MOTOR_SPEED_FAULT_SAMPLE_GAP = 2,
    MOTOR_SPEED_FAULT_ENCODER = 3,
    MOTOR_SPEED_FAULT_FEEDBACK_A = 4,
    MOTOR_SPEED_FAULT_FEEDBACK_B = 5,
    MOTOR_SPEED_FAULT_PID = 6,
} MotorSpeedFault;

typedef enum {
    /* MHD 模式：失锁态代表控制器已停机，不应仅看 MPID fault。 */
    MOTOR_HEADING_OFF = 0,
    MOTOR_HEADING_HOLD = 1,
    MOTOR_HEADING_UNAVAILABLE = 2,
    MOTOR_HEADING_LOST = 3,
} MotorHeadingMode;

typedef struct {
    /* 同一控制周期的设备端快照；heading_trim_rpm 加到 A 轮目标。 */
    EncoderSpeedSample speed;
    EncoderSpeedStatus encoder_status;
    float target_a_rpm, target_b_rpm;
    float reference_a_rpm, reference_b_rpm; /* 速度环斜坡输出的实际参考值 */
    int32_t duty_a, duty_b;
    bool running;
    MotorSpeedFault fault;
    MotorHeadingMode heading_mode;
    uint32_t heading_sample_us;
    float heading_error_deg, heading_trim_rpm; /* Measured minus locked yaw; trim adds to A. */
} MotorSpeedSample;

typedef struct {
    bool running, feedback_ready;
    EncoderSpeedStatus encoder_status;
    MotorSpeedFault fault;
    float target_a_rpm, target_b_rpm;
    int32_t duty_a, duty_b;
} MotorSpeedState;

typedef enum {
    MOTOR_DZ_PROBE_IDLE = 0,
    MOTOR_DZ_PROBE_RUNNING = 1,
    MOTOR_DZ_PROBE_DONE = 2,
    MOTOR_DZ_PROBE_FAILED = 3,
    MOTOR_DZ_PROBE_ABORTED = 4,
} MotorDeadzoneProbeState;

typedef enum {
    MOTOR_DZ_PROBE_REASON_NONE = 0,
    MOTOR_DZ_PROBE_REASON_NO_BREAKAWAY = 1,
    MOTOR_DZ_PROBE_REASON_ENCODER_REVERSE = 2,
    MOTOR_DZ_PROBE_REASON_LINK_TIMEOUT = 3,
    MOTOR_DZ_PROBE_REASON_ENCODER_FAULT = 4,
    MOTOR_DZ_PROBE_REASON_STOPPED = 5,
} MotorDeadzoneProbeFailure;

typedef struct {
    MotorDeadzoneProbeState state;
    uint8_t stage; /* A forward, A reverse, B forward, B reverse; 4 means complete. */
    MotorDeadzoneProbeFailure fail_reason;
    uint8_t flipped_mask; /* bit0: A encoder, bit1: B encoder auto-flipped */
    uint16_t deadzone[4];
    uint16_t breakaway[4];
    uint16_t recommended[4];
    uint16_t current_duty;
} MotorDeadzoneProbeInfo;

typedef enum {
    MOTOR_STEP_ID_IDLE = 0,
    MOTOR_STEP_ID_RUNNING = 1,
    MOTOR_STEP_ID_DONE = 2,
    MOTOR_STEP_ID_FAILED = 3,
    MOTOR_STEP_ID_ABORTED = 4,
} MotorStepIdState;

typedef enum {
    MOTOR_STEP_ID_REASON_NONE = 0,
    MOTOR_STEP_ID_REASON_ENCODER_REVERSE = 1,
    MOTOR_STEP_ID_REASON_LINK_TIMEOUT = 2,
    MOTOR_STEP_ID_REASON_ENCODER_FAULT = 3,
    MOTOR_STEP_ID_REASON_STOPPED = 4,
    MOTOR_STEP_ID_REASON_TRAVEL_LIMIT = 5,
    MOTOR_STEP_ID_REASON_RANGE = 6,
} MotorStepIdFailure;

typedef struct {
    MotorStepIdState state;
    uint8_t phase; /* 1: low-duty baseline, 2: high-duty response. */
    MotorStepIdFailure fail_reason;
    uint16_t low_a, high_a, low_b, high_b;
    uint32_t step_t_us;
} MotorStepIdInfo;

typedef enum {
    MOTOR_TURN_PROBE_IDLE = 0,
    MOTOR_TURN_PROBE_RUNNING = 1,
    MOTOR_TURN_PROBE_DONE = 2,
    MOTOR_TURN_PROBE_FAILED = 3,
    MOTOR_TURN_PROBE_ABORTED = 4,
} MotorTurnProbeState;

typedef enum {
    MOTOR_TURN_PROBE_REASON_NONE = 0,
    MOTOR_TURN_PROBE_REASON_IMU_UNAVAILABLE = 1,
    MOTOR_TURN_PROBE_REASON_INSUFFICIENT_TURN = 2,
    MOTOR_TURN_PROBE_REASON_LINK_TIMEOUT = 3,
    MOTOR_TURN_PROBE_REASON_ENCODER_FAULT = 4,
    MOTOR_TURN_PROBE_REASON_STOPPED = 5,
} MotorTurnProbeFailure;

typedef struct {
    MotorTurnProbeState state;
    MotorTurnProbeFailure fail_reason;
    bool heading_invert;
    int32_t delta_yaw_cdeg;
    uint16_t current_duty;
} MotorTurnProbeInfo;

/* 从主循环调用以下速度环接口，时戳统一取现有 micros()。
 * 初始化要求底层 Motor/Encoder 已初始化且驱动处于待机。 */
bool Motor_SpeedInit(const MotorSpeedConfig *config, uint32_t now_us);
bool Motor_SpeedReadState(uint32_t now_us, MotorSpeedState *state);
/* 读取同一控制周期的快照。超时标 GAP，开始或重新标定后首帧前标 WAIT。 */
bool Motor_SpeedReadLatest(uint32_t now_us, MotorSpeedSample *sample);
bool Motor_SpeedReadConfig(MotorSpeedConfig *config);
bool Motor_DeadzoneProbeStart(uint32_t now_us);
bool Motor_DeadzoneProbeRead(MotorDeadzoneProbeInfo *probe);
bool Motor_StepIdStart(uint32_t now_us, uint16_t base_delta, uint16_t step_delta);
bool Motor_StepIdRead(MotorStepIdInfo *step_id);
bool Motor_HeadingDirProbeStart(uint32_t now_us);
bool Motor_HeadingDirProbeRead(MotorTurnProbeInfo *probe);
/* 两路共用参数，各自维护 PID 状态。写入参数和死区只允许在待机时进行。 */
bool Motor_SpeedSetPid(const MotorSpeedPidConfig *pid);
bool Motor_SpeedSetDeadzone(const MotorDeadzone *deadzone);
bool Motor_SpeedSetEncoder(const EncoderSpeedConfig *config, bool invert_a, bool invert_b, uint32_t now_us);

/* 速度环转速前馈系数，单位为 0.001 ‰/RPM（300..8000 对应 0.30..8.0）。
 * 写入仅允许在待机时进行；读取在任何状态均返回当前 RAM 值。 */
bool Motor_SpeedGetFeedforward(uint16_t *kv_a_m, uint16_t *kv_b_m);
bool Motor_SpeedSetFeedforward(uint16_t kv_a_m, uint16_t kv_b_m);

/* 更新目标值，不使能电机。运行中按斜坡调整速度环参考值，含正常零速目标。 */
bool Motor_SpeedSetTargets(float target_a_rpm, float target_b_rpm);
/* 巡线差速直接作用于斜坡后的参考值。最终轮速受限，只有目标轮速要求反向时才反转。 */
void Motor_SpeedSetSteerDiff(float diff_rpm);
/* 同一目标接口的轮缘线速度入口，单位 m/s，沿用板端 RPM 限速。 */
bool Motor_SpeedSetTargetsMps(float target_a_mps, float target_b_mps);

/* Supply the latest IMU data before serving commands and the speed loop. */
void Motor_SpeedSetHeading(float yaw_deg, float gz_dps, uint32_t sample_us,
                           uint32_t attitude_losses, bool valid);
/* Temporarily disable automatic straight-line heading lock for line tracking. */
void Motor_SpeedSetHeadingHoldEnabled(bool allow_heading_hold);

/* 由明确的上位机启动命令触发。要求有近期有效的编码器样本。 */
bool Motor_SpeedStart(uint32_t now_us);
/* 序列内部自动续步，沿用上一次主机保活时刻，超时后拒绝续步。 */
bool Motor_SpeedStartNextStep(uint32_t now_us);
void Motor_SpeedStop(void);
void Motor_SpeedLinkLost(void);

/* 仅由有效的上位机保活或控制命令调用。超时停机需重新显式启动。 */
bool Motor_SpeedKeepAlive(uint32_t now_us);

/* 主循环每轮服务。返回 true 时有新波形样本，sample 可为 NULL。
 * 运行期间由本模块独占输出，勿混用开环接口。 */
bool Motor_SpeedUpdate(uint32_t now_us, MotorSpeedSample *sample);

/* MPID v1。最大 124 字节（含 LF），缓冲区再留一个 NUL。返回 0 表示未生成帧。 */
#define MOTOR_SPEED_LINE_MAX 124U
uint16_t Motor_SpeedFormatTelemetry(const MotorSpeedSample *sample, uint32_t sequence,
                                   char *output, uint16_t capacity);

#endif
