#ifndef ENCODER_H
#define ENCODER_H

#include "ti_msp_dl_config.h"

typedef struct {
    GPIO_Regs *port;
    uint32_t pin;    /* 单个 DL_GPIO_PIN_n */
    uint32_t iomux;  /* IOMUX_PINCMn */
} EncoderGpio;

typedef struct {
    EncoderGpio e1a;  /* 拓展板 J_ENC-3 */
    EncoderGpio e1b;  /* 拓展板 J_ENC-4 */
    EncoderGpio e2a;  /* 拓展板 J_ENC-1 */
    EncoderGpio e2b;  /* 拓展板 J_ENC-2 */
    bool invert_1;
    bool invert_2;
} EncoderConfig;

typedef struct {
    int32_t count_1;
    int32_t count_2;
    uint32_t invalid_1; /* 两相同时变化，方向不可判定。 */
    uint32_t invalid_2;
} EncoderSnapshot;

/* 采用拓展板排针引出的空闲 MCU 引脚。接线顺序见 encoder.c。 */
extern const EncoderConfig Encoder_BoardConfig;

/* 在 SYSCFG_DL_init() 后初始化。模块使用 GPIO GROUP1_IRQHandler。
 * 输入按 MCU 允许的电平接线。A 相领先 B 相时默认正计数。 */
bool Encoder_Init(const EncoderConfig *config);

/* 一次读取双路计数与异常次数。计数为四倍频累计值，按 32 位回绕。 */
bool Encoder_Read(EncoderSnapshot *snapshot);
/* 停机时设置反馈方向。调用者随后重新建立采样基线。 */
void Encoder_SetPolarity(bool invert_1, bool invert_2);
bool Encoder_GetPolarity(bool *invert_1, bool *invert_2);

/* 支持 32 位回绕，要求两次采样间的实际变化量处于 int32_t 范围。 */
int32_t Encoder_CountDelta(int32_t current, int32_t previous);

/* counts_per_rev 为输出轴每圈的四倍频计数值，按减速比或实测值填写。
 * elapsed_us 使用实际采样间隔。任一换算参数为 0 时返回 false。 */
bool Encoder_GetRpm(int32_t delta, uint32_t elapsed_us, float counts_per_rev, float *rpm);

/* MG370 霍尔：13 个 A 相周期/电机轴圈，AB 双边沿解码，输出轴直驱车轮。
 * 只用于没有有效 Flash 标定的启动配置。运行时始终使用两路各自的 CPR。 */
#define ENCODER_MOTOR_PPR 13U
#define ENCODER_GEAR_RATIO 34U
#define ENCODER_DEFAULT_CPR (ENCODER_MOTOR_PPR * 4U * ENCODER_GEAR_RATIO)
#define ENCODER_WHEEL_DIAMETER_MM 65U

/* 输出轴直接带动车轮。RPM 与轮缘线速度（m/s）双向换算，保留正负方向。 */
float Encoder_RpmToMps(float rpm);
float Encoder_MpsToRpm(float mps);

/* 基于 TIMG12 微秒时基，每 10 ms 取样，超过 50 ms 的采样间隙不作速度反馈。 */
#define ENCODER_SPEED_PERIOD_US 10000U
#define ENCODER_SPEED_MAX_GAP_US 50000U
#define ENCODER_SPEED_FILTER_DEFAULT_US 10000U

typedef struct {
    float counts_per_rev_1;
    float counts_per_rev_2;
    uint32_t filter_time_us; /* 一阶低通时间常数。0 直通原始 RPM。 */
} EncoderSpeedConfig;

typedef enum {
    ENCODER_SPEED_WAIT = 0,
    ENCODER_SPEED_READY = 1,
    ENCODER_SPEED_GAP = 2,
    ENCODER_SPEED_INVALID_TRANSITION = 3,
} EncoderSpeedStatus;

typedef struct {
    uint32_t time_us;
    uint32_t interval_us;
    EncoderSnapshot encoder;
    int32_t delta_1, delta_2;
    float rpm_1, rpm_2;
    float filtered_rpm_1, filtered_rpm_2;
} EncoderSpeedSample;

/* 速度采样器只有一个调用方。由速度环使用时，从其样本读取波形数据。 */
bool Encoder_SpeedInit(const EncoderSpeedConfig *config, uint32_t now_us);
EncoderSpeedStatus Encoder_SpeedUpdate(uint32_t now_us, EncoderSpeedSample *sample);

#endif
