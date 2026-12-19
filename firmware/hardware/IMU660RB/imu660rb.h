/**
 * @file imu660rb.h
 * @brief IMU660RB / LSM6DSR：主动校准、掉电保存、SPI 读取与六轴姿态解算。
 *
 * 正常流程：SYSCFG_DL_init → 构造平台接口 → init → 持续 poll。
 * init 自动加载已保存参数，不触发校准；没有有效参数时仅输出测量值。
 * 校准流程：车体静止 → start_calibration → 持续 poll → 查询 calibration_state。
 * 主动校准成功后自动保存，失败保留旧参数；正常运行不自动学习零偏。
 * 所有接口由同一前台任务调用，不在中断中执行采样、校准或 Flash 操作。
 */
#ifndef IMU660RB_H
#define IMU660RB_H
#include <stdbool.h>
#include <stdint.h>

/* =============================== 固定硬件参数 =============================== */
#define IMU660RB_SAMPLE_HZ 416U
#define IMU660RB_SPI_HZ 4000000U
#define IMU660RB_FLASH_BASE 0x0001F800U
#define IMU660RB_FLASH_SLOT_SIZE 1024U
#define IMU660RB_CAL_DEFAULT_MS 60000U

/* =============================== 返回值与状态 =============================== */
typedef enum
{
    IMU_OK = 0,
    IMU_NEW_SAMPLE = 1,
    IMU_ERR_IO = -1,
    IMU_ERR_ARGUMENT = -2,
    IMU_ERR_ID = -3,
    IMU_ERR_RESET = -4,
    IMU_ERR_STORAGE = -5,
    IMU_ERR_NO_CALIBRATION = -6,
    IMU_ERR_BUSY = -7,
    IMU_ERR_SAMPLE_GAP = -8,
    IMU_ERR_RANGE = -9,
    IMU_ERR_STORAGE_UNKNOWN = -10, /* 未尝试加载/保存，不能当作成功 */
    IMU_ERR_ATTITUDE = -11
} ImuResult;

typedef enum
{
    IMU_CAL_IDLE,        /**< 尚未主动请求校准。 */
    IMU_CAL_SAMPLING,    /**< 正在收集静止样本。 */
    IMU_CAL_SAVED,       /**< 校准及掉电保存均成功。 */
    IMU_CAL_MOTION,      /**< 外部撤销静止确认、检测到转动或振动。 */
    IMU_CAL_TIMEOUT,     /**< 长时间没有收集到足够有效新样本。 */
    IMU_CAL_SAVE_FAILED, /**< 写入或回读校验失败，旧参数继续有效。 */
    IMU_CAL_CANCELLED    /**< 调用者主动取消。 */
} ImuCalibrationState;

/* Stable detail values sent through IERR code 3001. */
typedef enum
{
    IMU_CAL_MOTION_NONE = 0,
    IMU_CAL_MOTION_CONFIRMATION = 1,
    IMU_CAL_MOTION_RATE_X = 11,
    IMU_CAL_MOTION_RATE_Y = 12,
    IMU_CAL_MOTION_RATE_Z = 13,
    IMU_CAL_MOTION_GRAVITY = 20,
    IMU_CAL_MOTION_GYRO_VARIANCE_X = 31,
    IMU_CAL_MOTION_GYRO_VARIANCE_Y = 32,
    IMU_CAL_MOTION_GYRO_VARIANCE_Z = 33,
    IMU_CAL_MOTION_ACCEL_VARIANCE_X = 41,
    IMU_CAL_MOTION_ACCEL_VARIANCE_Y = 42,
    IMU_CAL_MOTION_ACCEL_VARIANCE_Z = 43,
    IMU_CAL_MOTION_TEMPERATURE = 50,
    IMU_CAL_MOTION_SATURATION = 60
} ImuCalibrationMotionDetail;

/* =============================== 平台与校准参数 =============================== */
typedef struct
{
    int32_t (*write_reg)(void *handle, uint8_t reg, const uint8_t *data, uint16_t length);
    int32_t (*read_reg)(void *handle, uint8_t reg, uint8_t *data, uint16_t length);
    void *handle;
} ImuBus;

typedef struct
{
    ImuBus bus;
    void (*delay_ms)(uint32_t milliseconds);
    /* 两个独立存储槽：读取/写入成功返回 0。
     * 写入必须只擦除目标槽，先写主体、最后写末尾 8 字节提交标志。
     * 自定义平台可使用 Flash、EEPROM 或外置存储，单槽至少 96 字节。
     */
    int32_t (*storage_read)(void *handle, uint32_t slot, void *data, uint32_t length);
    int32_t (*storage_write)(void *handle, uint32_t slot, const void *data, uint32_t length);
    void *storage_handle;
} ImuPort;

typedef struct
{
    float gyro_bias[3];       /**< 原始零偏，单位 °/s。 */
    float gyro_temp_slope[3]; /**< 温漂斜率，单位 (°/s)/℃；默认 0，须实测拟合。 */
    float gyro_scale[3];      /**< 陀螺仪比例修正，默认 1，须已知转角/转速标定。 */
    float temp_ref;           /**< 零偏对应参考温度，单位 ℃。 */
    float accel_offset[3];    /**< 加速度偏置，单位 g。 */
    float accel_scale[3];     /**< 加速度比例修正，默认 1。 */
} ImuCalibration;

/* =============================== 运行状态与输出 =============================== */
typedef struct
{
    ImuPort port;
    ImuCalibration cal;    /**< 有效参数；正常采样不会修改。 */
    float gyro_raw_dps[3]; /**< 换算后、未扣零偏的原始角速度，用于标定。 */
    float accel_raw_g[3];  /**< 未做校准修正的原始加速度，用于六面标定。 */
    float gyro_dps[3];     /**< 校准并低通后的角速度，单位 °/s。 */
    float accel_g[3];      /**< 校准并低通后的加速度，单位 g，包含重力。 */
    float temperature_c;
    float q[4]; /**< 内部重力对齐姿态，顺序 w/x/y/z，模块原始右手坐标。 */
    float roll_deg, pitch_deg, yaw_deg; /**< 相对本次启动参考的欧拉角，单位度。 */
    float yaw_continuous_deg; /**< 解绕后的连续相对航向；不属于掉电校准参数。 */
    float cutoff_hz;          /**< 软件低通默认 30 Hz，0 表示关闭。 */
    float gain;               /**< 重力反馈增益，默认 2。 */
    uint32_t euler_period_us; /**< 欧拉角默认每 10000 us 更新，0 表示每帧更新。
                              * 四元数/角速度仍为每帧更新；按需调用 update_euler。 */
    uint32_t samples, io_errors, timing_gaps, saturation_count;
    uint32_t attitude_losses;
    ImuResult attitude_loss_reason; /**< 最近一次由有效转为无效时的首个原因。 */
    uint32_t sample_us; /**< 最近一次成功读取帧的调用时间戳，不是硬件采样时间。 */
    bool ready, calibrated, attitude_valid, calibration_loaded;
    ImuCalibrationState calibration_state;
    ImuCalibrationMotionDetail calibration_motion_detail;
    int storage_status; /**< 最近一次加载/保存结果；-6 表示没有有效记录。 */

    /* 内部状态，不由应用直接修改。 */
    float runtime_gyro_trim_dps[3];
    bool startup_zero_active;
    bool startup_zero_done;
    uint32_t startup_zero_start_us;
    uint32_t startup_zero_count;
    float startup_zero_mean[3];
    float startup_zero_m2[3];
    float attitude_integral[3];
    float trim_quiet_s, telemetry_quiet_s, gravity_quiet_s;
    float gyro_telemetry_dps[3];
    float telemetry_motion_s[3];
    bool gyro_telemetry_smoothed;
    float attitude_telemetry_deg[3];
    uint32_t attitude_telemetry_us;
    bool attitude_telemetry_started;
    uint32_t stationary_hint_us;
    bool stationary_hint;
    float reference_q[4]; /**< 首个满足重力条件的启动姿态，仅在 RAM 保存。 */
    float euler_q_cache[4], euler_reference_cache[4];
    uint32_t euler_cache_us;
    bool euler_cache_valid;
    uint8_t telemetry_spike_frames, gravity_bad_frames;
    bool reference_started;
    float mean[3], m2[3], accel_mean[3], accel_m2[3];
    float temp_mean, temp_min, temp_max, previous_gyro[3];
    uint32_t calibration_samples, calibration_started_us, calibration_duration_us;
    uint8_t calibration_gravity_drops, calibration_gravity_run;
    uint32_t last_us, last_probe_us, last_euler_us;
    uint32_t last_hw_ts, startup_zero_wait_us;
    bool clock_started, probe_started, filter_started, tilt_started, gap_reported;
    bool hw_ts_started, startup_zero_wait_started;
} Imu660rb;

/* =============================== 对外接口 =============================== */
/** 初始化、等待传感器稳定、丢弃锁存的启动样本并尝试加载参数。
 * 返回 0 表示芯片可用；参数有效性看 calibrated。
 * 量程固定 ±4 g、±500 °/s，输出 416 Hz。
 * 无保存参数不会自动校准；应通过菜单、按键或命令主动调用 start_calibration。
 */
int imu660rb_init(Imu660rb *imu, const ImuPort *port);

/** 主循环高频调用：1=新测量帧，0=未就绪，负数见 ImuResult。
 * now_us 为连续微秒计时，允许 uint32_t 回绕；推荐至少每 250 us 调用一次。
 * stationary_confirmed 仅在主动校准期间使用；不能只凭 IMU 平稳认定静止。
 * 返回 1 不等于姿态有效，姿态控制前检查 calibrated && attitude_valid。
 * 失效后等待可信的静止反馈及连续有效采样，恢复倾角并沿用最后有效航向。
 */
int imu660rb_poll(Imu660rb *imu, uint32_t now_us, bool stationary_confirmed);

/** 可选的底盘静止信号。仅在反馈有效、电机待机且编码器无位移时持续传 true。
 * 连续确认静止后额外平滑角速度遥测。失效或超过 30 ms 未更新时恢复原带宽，停止学习并保留 RAM 修正。
 */
void imu660rb_set_stationary_hint(Imu660rb *imu, uint32_t now_us, bool stationary);

/** 主动请求静止校准并在成功后保存；duration_ms=0 或60000，固定60秒。
 * 按传感器真实新样本计数，检测到运动立即失败，保留旧校准参数。
 * 保存会暂停采样，只在车体停止、控制任务允许暂停时请求校准。
 * 没有存储回调时返回 -5，不假装具备掉电保存功能。
 */
int imu660rb_start_calibration(Imu660rb *imu, uint32_t now_us, uint32_t duration_ms);
void imu660rb_cancel_calibration(Imu660rb *imu);
/** 兼容旧接口：显式开始默认时长校准，调用后检查 calibration_state。 */
void imu660rb_recalibrate(Imu660rb *imu);

/** 主动加载/保存全部校准参数，禁止在校准采样中调用；保存仅允许在停止状态调用。
 * gyro_scale、温补和六面参数修改后可调用 save；失败不改变已有存储副本。
 */
int imu660rb_load_calibration(Imu660rb *imu);
int imu660rb_save_calibration(Imu660rb *imu);
/** 修改 RAM 参数前可先用此接口校验范围；不执行存储操作。 */
bool imu660rb_calibration_valid(const ImuCalibration *cal);

/** 按需从最新四元数计算欧拉角，避免每帧执行三角函数。 */
void imu660rb_update_euler(Imu660rb *imu);
/** 清除相对姿态参考，下一次满足重力条件的样本建立新参考。 */
void imu660rb_reset_attitude(Imu660rb *imu);
/** 六个面的原始静止均值，单位 g，顺序 +X/-X/+Y/-Y/+Z/-Z；失败不改参数。 */
bool imu660rb_accel_six_face(ImuCalibration *cal, const float faces[6][3]);

/** MSPM0G3507 平台：在 SYSCFG_DL_init 后构造接口，内部只初始化 IMU 的引脚和 SPI1。
 * PB9→SPC，PB8→SDI，PB7←SDO，PA12→CS；SPI1 独占，Mode 3、4 MHz。
 * 本函数会重新配置 SPI1，其他器件不能同时占用这组外设/引脚。
 * BUSCLK 默认等于 CPUCLK_FREQ；不同时由编译宏 IMU660RB_BUSCLK_HZ 指定。
 * 保留 Flash 最后两个 1KB 扇区 [0x1F800,0x20000)，TI noinit/location 防止与程序重叠。
 * 校准区不会在普通复位时初始化；下载器若全片擦除，仍会清除保存参数。
 * IMU660RB_HOST_TEST 仅用于主机测试；无 TI 平台函数实现。
 */
ImuPort imu660rb_mspm0_port(void (*delay_ms)(uint32_t));
/**
 * @brief 生成一行 UI 遥测文本，以 LF 结束；仅格式化，不操作 UART。
 * @param sequence 独立的上报帧序号，每发送一帧递增；不要使用 416Hz 采样计数。
 * @param output 调用者提供的缓冲区，推荐至少 160 字节。
 * @return 有效字节数（不包含末尾字符串结束符）；0 表示参数/容量/数值无效。
 * @note 建议由应用每 10ms 调用一次，用最新四元数即时计算姿态。
 *       角速度仅在底盘和 IMU 持续静止时加强平滑。全部物理量保留三位小数，不调用浮点 printf。不会触发校准或发送控制命令。
 * 格式：IMU,seq,t_us,roll,pitch,yaw,gx,gy,gz,temp,cal,valid\n
 */
uint16_t imu660rb_format_telemetry(Imu660rb *imu, uint32_t sequence, char *output,
                                   uint16_t capacity);

#endif
