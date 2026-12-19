/* 寄存器配置参考 STMicroelectronics lsm6dsr-pid（BSD-3-Clause）。
 * 以下保留原始版权与许可证文本。
BSD 3-Clause License

Copyright (c) 2019, STMicroelectronics
All rights reserved.

Redistribution and use in source and binary forms, with or without
modification, are permitted provided that the following conditions are met:

* Redistributions of source code must retain the above copyright notice, this
  list of conditions and the following disclaimer.

* Redistributions in binary form must reproduce the above copyright notice,
  this list of conditions and the following disclaimer in the documentation
  and/or other materials provided with the distribution.

* Neither the name of the copyright holder nor the names of its
  contributors may be used to endorse or promote products derived from
  this software without specific prior written permission.

THIS SOFTWARE IS PROVIDED BY THE COPYRIGHT HOLDERS AND CONTRIBUTORS "AS IS"
AND ANY EXPRESS OR IMPLIED WARRANTIES, INCLUDING, BUT NOT LIMITED TO, THE
IMPLIED WARRANTIES OF MERCHANTABILITY AND FITNESS FOR A PARTICULAR PURPOSE ARE
DISCLAIMED. IN NO EVENT SHALL THE COPYRIGHT HOLDER OR CONTRIBUTORS BE LIABLE
FOR ANY DIRECT, INDIRECT, INCIDENTAL, SPECIAL, EXEMPLARY, OR CONSEQUENTIAL
DAMAGES (INCLUDING, BUT NOT LIMITED TO, PROCUREMENT OF SUBSTITUTE GOODS OR
SERVICES; LOSS OF USE, DATA, OR PROFITS; OR BUSINESS INTERRUPTION) HOWEVER
CAUSED AND ON ANY THEORY OF LIABILITY, WHETHER IN CONTRACT, STRICT LIABILITY,
OR TORT (INCLUDING NEGLIGENCE OR OTHERWISE) ARISING IN ANY WAY OUT OF THE USE
OF THIS SOFTWARE, EVEN IF ADVISED OF THE POSSIBILITY OF SUCH DAMAGE.

*/

/**
 * @file imu660rb.c
 * @brief 主动校准、双槽掉电保存、SPI FIFO 读取和六轴姿态解算。
 * 不在启动或运行中自动学习零偏；校准成功后才提交新记录。
 * 姿态使用重力方向反馈的四元数互补滤波，不是 EKF。
 */
#include "imu660rb.h"
#include <math.h>
#include <stddef.h>
#include <string.h>
#ifndef IMU660RB_HOST_TEST
#include "ti_msp_dl_config.h"
#endif

/* ============================= 寄存器与固定配置 ============================= */
#define REG_ID 0x0fU
#define REG_ACCEL 0x10U
#define REG_GYRO 0x11U
#define REG_CTRL3 0x12U
#define REG_CTRL4 0x13U
#define REG_CTRL6 0x15U
#define REG_CTRL8_XL 0x17U
#define REG_CTRL9 0x18U
#define REG_CTRL10_C 0x19U
#define REG_STATUS 0x1eU
#define REG_FRAME 0x20U
#define REG_TIMESTAMP0 0x40U
#define FRAME_BYTES 14U
#define SENSOR_SETTLE_MS 150U
#define RAD 0.0174532925199433f
#define DEG 57.2957795130823f
#define PROBE_US 250U
#define MAX_GAP_US 20000U
#define MAX_HARD_GAP_US 50000U
#define STATIONARY_HINT_MAX_AGE_US 30000U
#define TRIM_QUIET_SECONDS 0.75f
#define STATIONARY_TELEMETRY_QUALIFY_S 0.20f
#define STATIONARY_TELEMETRY_TIME_CONSTANT_S 0.55f
#define TELEMETRY_QUIET_INSTANT_RATE_DPS 1.5f
#define TELEMETRY_IMMEDIATE_RATE_DPS 3.0f
#define TELEMETRY_MOTION_CONFIRM_S 0.10f
#define TELEMETRY_MAX_FAST_RATE_DPS 0.65f
#define ATTITUDE_TELEMETRY_TAU_US 450000.0f
#define ATTITUDE_TELEMETRY_MAX_GAP_US 200000U
#define ATTITUDE_TELEMETRY_MAX_LAG_DEG 0.10f
#define ATTITUDE_TELEMETRY_MAX_PITCH_DEG 85.0f
#define TRIM_TIME_CONSTANT_S 2.0f
#define TRIM_LIMIT_DPS 0.80f
#define TRIM_QUIET_RATE_DPS 0.5f
#define CAL_GRAVITY_DROP_LIMIT 8U
#define CAL_GRAVITY_RUN_LIMIT 2U
#define GYRO_LSB_DPS 0.0175f
#define ACCEL_LSB_G 0.000122f
#define ATTITUDE_INTEGRAL_KI 0.05f
#define ATTITUDE_INTEGRAL_LIMIT 0.02f
#define RECORD_MAGIC 0x494D5543U
#define RECORD_VERSION 2U
#define RECORD_SENSOR 0x6B0468U
#define RECORD_COMMIT 0x43414C32U
#define TRY_IO(expr)           \
    do                         \
    {                          \
        if ((expr) != 0)       \
            return IMU_ERR_IO; \
    } while (0)

/* 校验头、参数、CRC 和提交标志共同保证记录有效；最后 8 字节单独提交。 */
typedef struct
{
    uint32_t magic, version, sequence, sensor;
    ImuCalibration cal;
    uint32_t crc, reserved;
    uint32_t commit, commit_inverse;
} CalibrationRecord;
_Static_assert(sizeof(float) == 4, "需要 32 位浮点格式");
_Static_assert(sizeof(CalibrationRecord) == 96, "存储结构大小必须为 96 字节");

static float clamp(float x, float lo, float hi)
{
    return x < lo ? lo : (x > hi ? hi : x);
}
static int16_t word(const uint8_t *b)
{
    uint16_t u = (uint16_t)b[0] | ((uint16_t)b[1] << 8);
    return (int16_t)(u < 32768U ? (int32_t)u : (int32_t)u - 65536);
}
static int update_register(Imu660rb *s, uint8_t reg, uint8_t mask, uint8_t value)
{
    uint8_t previous;
    TRY_IO(s->port.bus.read_reg(s->port.bus.handle, reg, &previous, 1));
    previous = (uint8_t)((previous & (uint8_t)~mask) | (value & mask));
    TRY_IO(s->port.bus.write_reg(s->port.bus.handle, reg, &previous, 1));
    uint8_t actual;
    TRY_IO(s->port.bus.read_reg(s->port.bus.handle, reg, &actual, 1));
    return (actual & mask) == (value & mask) ? IMU_OK : IMU_ERR_IO;
}
static int read_sensor_frame(Imu660rb *s, uint8_t frame[FRAME_BYTES])
{
    TRY_IO(s->port.bus.read_reg(s->port.bus.handle, REG_FRAME, frame, FRAME_BYTES));
    /* Uniform bus levels are not a valid complete six-axis frame. */
    bool all_zero = true, all_ff = true;
    for (unsigned i = 0; i < FRAME_BYTES; ++i)
    {
        all_zero = all_zero && frame[i] == 0U;
        all_ff = all_ff && frame[i] == 0xffU;
    }
    return (all_zero || all_ff) ? IMU_ERR_IO : IMU_OK;
}
static uint32_t crc32(const void *data, uint32_t length)
{
    const uint8_t *b = data;
    uint32_t crc = 0xffffffffU;
    for (uint32_t i = 0; i < length; ++i)
    {
        crc ^= b[i];
        for (unsigned bit = 0; bit < 8; ++bit)
        {
            crc = (crc >> 1) ^ ((0U - (crc & 1U)) & 0xedb88320U);
        }
    }
    return ~crc;
}

/* ================================ 参数持久化 ================================ */
bool imu660rb_calibration_valid(const ImuCalibration *c)
{
    if (!c || !isfinite(c->temp_ref) || c->temp_ref < -40 || c->temp_ref > 85)
    {
        return false;
    }
    for (unsigned i = 0; i < 3; ++i)
    {
        if (!isfinite(c->gyro_bias[i]) || fabsf(c->gyro_bias[i]) > 20 ||
            !isfinite(c->gyro_temp_slope[i]) || fabsf(c->gyro_temp_slope[i]) > 2 ||
            !isfinite(c->gyro_scale[i]) || c->gyro_scale[i] < 0.5f || c->gyro_scale[i] > 2 ||
            !isfinite(c->accel_offset[i]) || fabsf(c->accel_offset[i]) > 1 ||
            !isfinite(c->accel_scale[i]) || c->accel_scale[i] < 0.5f || c->accel_scale[i] > 2)
        {
            return false;
        }
    }
    return true;
}
static bool record_valid(const CalibrationRecord *r)
{
    return r->magic == RECORD_MAGIC && r->version == RECORD_VERSION && r->sensor == RECORD_SENSOR &&
           r->commit == RECORD_COMMIT && r->commit_inverse == ~RECORD_COMMIT &&
           r->crc == crc32(r, (uint32_t)offsetof(CalibrationRecord, crc)) &&
           imu660rb_calibration_valid(&r->cal);
}
static bool newer(uint32_t a, uint32_t b)
{
    return a != b && (uint32_t)(a - b) < 0x80000000U;
}
static int read_latest(Imu660rb *s, CalibrationRecord *latest, unsigned *slot)
{
    static CalibrationRecord r;
    bool found = false;
    if (!s->port.storage_read)
    {
        return IMU_ERR_STORAGE;
    }
    for (unsigned i = 0; i < 2; ++i)
    {
        if (s->port.storage_read(s->port.storage_handle, i, &r, sizeof r) != 0)
        {
            return IMU_ERR_STORAGE; /* 通信异常不视为空白槽，避免覆盖旧记录。 */
        }
        if (record_valid(&r) && (!found || newer(r.sequence, latest->sequence)))
        {
            *latest = r;
            *slot = i;
            found = true;
        }
    }
    if (!found)
    {
        return IMU_ERR_NO_CALIBRATION;
    }
    return IMU_OK;
}
static int persist(Imu660rb *s, const ImuCalibration *cal)
{
    static CalibrationRecord previous, candidate;
    unsigned active = 1;
    if (!s->port.storage_write || !s->port.storage_read)
    {
        return IMU_ERR_STORAGE;
    }
    if (!imu660rb_calibration_valid(cal))
    {
        return IMU_ERR_ARGUMENT;
    }
    int result = read_latest(s, &previous, &active);
    if (result != IMU_OK && result != IMU_ERR_NO_CALIBRATION)
    {
        return result;
    }
    if (result == IMU_OK && memcmp(&previous.cal, cal, sizeof *cal) == 0)
    {
        return IMU_OK;
    }
    memset(&candidate, 0, sizeof candidate);
    candidate.magic = RECORD_MAGIC;
    candidate.version = RECORD_VERSION;
    candidate.sequence = result == IMU_OK ? previous.sequence + 1U : 1U;
    candidate.sensor = RECORD_SENSOR;
    candidate.cal = *cal;
    candidate.crc = crc32(&candidate, (uint32_t)offsetof(CalibrationRecord, crc));
    candidate.commit = RECORD_COMMIT;
    candidate.commit_inverse = ~RECORD_COMMIT;
    unsigned target = active ^ 1U;
    if (s->port.storage_write(s->port.storage_handle, target, &candidate, sizeof candidate) != 0 ||
        s->port.storage_read(s->port.storage_handle, target, &previous, sizeof previous) != 0 ||
        !record_valid(&previous) || memcmp(&previous, &candidate, sizeof previous) != 0)
    {
        return IMU_ERR_STORAGE;
    }
    return IMU_OK;
}
static void reset_telemetry_smoothing(Imu660rb *s)
{
    s->telemetry_quiet_s = 0;
    s->telemetry_spike_frames = 0;
    s->gyro_telemetry_smoothed = s->attitude_telemetry_started = false;
}

static void reset_gravity_window(Imu660rb *s)
{
    s->gravity_quiet_s = s->trim_quiet_s = 0;
    s->gravity_bad_frames = 0;
    s->attitude_telemetry_started = false;
}

static void reset_stationary_window(Imu660rb *s)
{
    reset_telemetry_smoothing(s);
    reset_gravity_window(s);
}

static void invalidate_attitude(Imu660rb *s, ImuResult reason)
{
    if (s->attitude_valid)
    {
        s->attitude_loss_reason = reason;
        ++s->attitude_losses;
        s->attitude_valid = false;
    }
    reset_stationary_window(s);
}

int imu660rb_load_calibration(Imu660rb *s)
{
    CalibrationRecord r;
    unsigned slot;
    if (!s || !s->ready)
    {
        return IMU_ERR_ARGUMENT;
    }
    if (s->calibration_state == IMU_CAL_SAMPLING)
    {
        return IMU_ERR_BUSY;
    }
    int result = read_latest(s, &r, &slot);
    s->storage_status = result;
    if (result != IMU_OK)
    {
        return result; /* 失败不清除当前 RAM 中的有效参数。 */
    }
    s->cal = r.cal;
    memset(s->runtime_gyro_trim_dps, 0, sizeof s->runtime_gyro_trim_dps);
    reset_stationary_window(s);
    s->calibrated = true;
    s->calibration_loaded = true;
    s->clock_started = s->filter_started = false;
    return IMU_OK;
}
int imu660rb_save_calibration(Imu660rb *s)
{
    if (!s || !s->ready || !s->calibrated)
    {
        return IMU_ERR_ARGUMENT;
    }
    if (s->calibration_state == IMU_CAL_SAMPLING)
    {
        return IMU_ERR_BUSY;
    }
    reset_stationary_window(s);
    s->storage_status = persist(s, &s->cal);
    /* Flash 操作会暂停采样，返回后重新建立计时，防止把停顿补算成运动。 */
    s->clock_started = s->filter_started = false;
    return s->storage_status;
}

/* ================================ 初始化 ================================ */
void imu660rb_reset_attitude(Imu660rb *s)
{
    if (!s)
    {
        return;
    }
    s->q[0] = 1;
    s->q[1] = s->q[2] = s->q[3] = 0;
    memset(s->attitude_integral, 0, sizeof s->attitude_integral);
    s->roll_deg = s->pitch_deg = s->yaw_deg = s->yaw_continuous_deg = 0;
    s->euler_cache_valid = false;
    s->attitude_valid = s->tilt_started = s->reference_started = false;
    reset_stationary_window(s);
    s->clock_started = s->filter_started = s->gap_reported = false;
}
int imu660rb_init(Imu660rb *s, const ImuPort *p)
{
    uint8_t id = 0, reset = 1;
    if (!s || !p || !p->bus.read_reg || !p->bus.write_reg || !p->delay_ms)
    {
        return IMU_ERR_ARGUMENT;
    }
    ImuPort port = *p;
    memset(s, 0, sizeof *s);
    s->port = port;
    s->storage_status = IMU_ERR_STORAGE_UNKNOWN;
    s->cutoff_hz = 30;
    s->gain = 2;
    s->euler_period_us = 10000U;
    s->startup_zero_active = true;
    s->cal.temp_ref = 25;
    for (unsigned i = 0; i < 3; ++i)
    {
        s->cal.accel_scale[i] = s->cal.gyro_scale[i] = 1;
    }
    imu660rb_reset_attitude(s);
    port.delay_ms(50);
    TRY_IO(port.bus.read_reg(port.bus.handle, REG_ID, &id, 1));
    if (id != 0x6b)
    {
        return IMU_ERR_ID;
    }
    /* SW_RESET self-clears; the poll below verifies it instead of a readback match. */
    const uint8_t reset_request = 0x01U;
    TRY_IO(port.bus.write_reg(port.bus.handle, REG_CTRL3, &reset_request, 1));
    for (unsigned n = 0; n < 100; ++n)
    {
        TRY_IO(port.bus.read_reg(port.bus.handle, REG_CTRL3, &reset, 1));
        if ((reset & 1U) == 0)
        {
            break;
        }
        port.delay_ms(1);
    }
    if (reset & 1U)
    {
        return IMU_ERR_RESET;
    }
    TRY_IO(update_register(s, REG_CTRL9, 0x02, 0x02)); /* 关闭 I3C。 */
    TRY_IO(update_register(s, 0x62, 0x18, 0));
    TRY_IO(update_register(s, REG_CTRL3, 0x4c, 0x44)); /* BDU、自增、传感器四线 SPI。 */
    TRY_IO(update_register(s, REG_ACCEL, 0xfe, 0x6a));    /* ±4 g、416 Hz、LPF2_XL_EN=1。 */
    TRY_IO(update_register(s, REG_GYRO, 0xff, 0x64));     /* ±500 °/s、416 Hz。 */
    TRY_IO(update_register(s, REG_CTRL4, 0x02, 0x02));    /* 硬件一级低通。 */
    TRY_IO(update_register(s, REG_CTRL6, 0x07, 0x03));
    TRY_IO(update_register(s, REG_CTRL8_XL, 0xe4, 0x20)); /* 硬件 LPF2 ODR/10 (~41.6 Hz)。 */
    TRY_IO(update_register(s, REG_CTRL10_C, 0x20, 0x20)); /* 24-bit 硬件 TIMESTAMP (25 us/LSB)。 */

    /* The initial power delay precedes SW_RESET and ODR configuration.
     * Wait again after enabling measurement. On this board the initial gyro
     * transient was still visible about 90 ms after enabling ODR.
     * BDU may hold an early sample until it is read; discard it here, so
     * the subsequent ready sample alone sets the attitude reference. */
    port.delay_ms(SENSOR_SETTLE_MS);
    uint8_t discarded_frame[FRAME_BYTES];
    TRY_IO(read_sensor_frame(s, discarded_frame));
    s->ready = true;
    (void)imu660rb_load_calibration(s);
    return IMU_OK;
}

/* ================================ 主动校准 ================================ */
int imu660rb_start_calibration(Imu660rb *s, uint32_t now, uint32_t duration_ms)
{
    if (!s || !s->ready)
    {
        return IMU_ERR_ARGUMENT;
    }
    if (s->calibration_state == IMU_CAL_SAMPLING)
    {
        return IMU_ERR_BUSY;
    }
    if (!s->port.storage_read || !s->port.storage_write)
    {
        return IMU_ERR_STORAGE;
    }
    if (duration_ms == 0)
    {
        duration_ms = IMU660RB_CAL_DEFAULT_MS;
    }
    if (duration_ms != IMU660RB_CAL_DEFAULT_MS)
    {
        return IMU_ERR_ARGUMENT;
    }
    s->calibration_samples = 0;
    s->calibration_gravity_drops = s->calibration_gravity_run = 0;
    s->calibration_motion_detail = IMU_CAL_MOTION_NONE;
    memset(s->mean, 0, sizeof s->mean);
    memset(s->m2, 0, sizeof s->m2);
    memset(s->accel_mean, 0, sizeof s->accel_mean);
    memset(s->accel_m2, 0, sizeof s->accel_m2);
    s->temp_mean = 0;
    s->temp_min = 100;
    s->temp_max = -100;
    s->calibration_started_us = now;
    s->calibration_duration_us = duration_ms * 1000U;
    reset_stationary_window(s);
    s->calibration_state = IMU_CAL_SAMPLING;
    return IMU_OK;
}
void imu660rb_cancel_calibration(Imu660rb *s)
{
    if (s && s->calibration_state == IMU_CAL_SAMPLING)
    {
        s->calibration_state = IMU_CAL_CANCELLED;
    }
}
void imu660rb_recalibrate(Imu660rb *s)
{
    if (s)
    {
        (void)imu660rb_start_calibration(s, s->sample_us, 0);
    }
}
static void calibration_motion(Imu660rb *s, ImuCalibrationMotionDetail detail)
{
    s->calibration_motion_detail = detail;
    s->calibration_state = IMU_CAL_MOTION;
}

static void calibration_sample(Imu660rb *s, uint32_t now, bool confirmed)
{
    float an = 0;
    if (s->calibration_state != IMU_CAL_SAMPLING)
    {
        return;
    }
    if (!confirmed)
    {
        calibration_motion(s, IMU_CAL_MOTION_CONFIRMATION);
        return;
    }
    for (unsigned i = 0; i < 3; ++i)
    {
        an += s->accel_raw_g[i] * s->accel_raw_g[i];
        float offset = s->calibrated
                           ? s->cal.gyro_bias[i] +
                                 s->cal.gyro_temp_slope[i] * (s->temperature_c - s->cal.temp_ref)
                           : 0;
        if (fabsf(s->gyro_raw_dps[i] - offset) > (s->calibrated ? 3.0f : 10.0f))
        {
            calibration_motion(s, (ImuCalibrationMotionDetail)(IMU_CAL_MOTION_RATE_X + i));
            return;
        }
    }
    if (an < 0.90f || an > 1.10f)
    {
        /* Discard a small number of mild excursions, including their gyro
         * data. Large, clustered or recurring excursions still fail. */
        ++s->calibration_gravity_drops;
        ++s->calibration_gravity_run;
        if (an < 0.81f || an > 1.21f ||
            s->calibration_gravity_drops > CAL_GRAVITY_DROP_LIMIT ||
            s->calibration_gravity_run > CAL_GRAVITY_RUN_LIMIT)
        {
            calibration_motion(s, IMU_CAL_MOTION_GRAVITY);
        }
        return;
    }
    s->calibration_gravity_run = 0;
    ++s->calibration_samples;
    float reciprocal = 1.0f / (float)s->calibration_samples;
    for (unsigned i = 0; i < 3; ++i)
    {
        float d = s->gyro_raw_dps[i] - s->mean[i];
        s->mean[i] += d * reciprocal;
        s->m2[i] += d * (s->gyro_raw_dps[i] - s->mean[i]);
        d = s->accel_raw_g[i] - s->accel_mean[i];
        s->accel_mean[i] += d * reciprocal;
        s->accel_m2[i] += d * (s->accel_raw_g[i] - s->accel_mean[i]);
    }
    s->temp_mean += (s->temperature_c - s->temp_mean) * reciprocal;
    if (s->temperature_c < s->temp_min)
    {
        s->temp_min = s->temperature_c;
    }
    if (s->temperature_c > s->temp_max)
    {
        s->temp_max = s->temperature_c;
    }
    uint32_t target = (s->calibration_duration_us / 1000U * IMU660RB_SAMPLE_HZ + 999U) / 1000U;
    if (s->calibration_samples < target ||
        (uint32_t)(now - s->calibration_started_us) < s->calibration_duration_us)
    {
        return;
    }
    float inv_variance = 1.0f / (float)(s->calibration_samples - 1U);
    for (unsigned i = 0; i < 3; ++i)
    {
        if (s->m2[i] * inv_variance > 0.04f)
        {
            calibration_motion(s, (ImuCalibrationMotionDetail)(IMU_CAL_MOTION_GYRO_VARIANCE_X + i));
            return;
        }
        if (s->accel_m2[i] * inv_variance > 0.0004f)
        {
            calibration_motion(s, (ImuCalibrationMotionDetail)(IMU_CAL_MOTION_ACCEL_VARIANCE_X + i));
            return;
        }
    }
    if (s->temp_max - s->temp_min > 2)
    {
        calibration_motion(s, IMU_CAL_MOTION_TEMPERATURE);
        return;
    }
    /* 校准和存储均由一个前台任务串行执行，用静态暂存降低 M0+ 栈峰值。 */
    static ImuCalibration candidate;
    candidate = s->cal;
    for (unsigned i = 0; i < 3; ++i)
    {
        candidate.gyro_bias[i] = s->mean[i];
    }
    candidate.temp_ref = s->temp_mean;
    /* 先保存并回读，成功后切换 RAM 参数；失败仍沿用旧参数。 */
    s->storage_status = persist(s, &candidate);
    s->clock_started = s->filter_started = false;
    s->probe_started = false;
    if (s->storage_status != IMU_OK)
    {
        s->calibration_state = IMU_CAL_SAVE_FAILED;
        return;
    }
    s->cal = candidate;
    memset(s->runtime_gyro_trim_dps, 0, sizeof s->runtime_gyro_trim_dps);
    reset_stationary_window(s);
    s->calibrated = true;
    s->calibration_loaded = false;
    s->calibration_state = IMU_CAL_SAVED;
}

/* ================================ 姿态解算 ================================ */
static void relative_quaternion(const Imu660rb *s, const float q[4], float relative[4])
{
    /* q_relative = q_current * conjugate(q_reference). */
    const float *r = s->reference_q;
    relative[0] = q[0] * r[0] + q[1] * r[1] + q[2] * r[2] + q[3] * r[3];
    relative[1] = q[1] * r[0] - q[0] * r[1] - q[2] * r[3] + q[3] * r[2];
    relative[2] = q[2] * r[0] - q[0] * r[2] - q[3] * r[1] + q[1] * r[3];
    relative[3] = q[3] * r[0] - q[0] * r[3] - q[1] * r[2] + q[2] * r[1];
}

static float quaternion_yaw(const float q[4])
{
    return atan2f(2 * (q[0] * q[3] + q[1] * q[2]), 1 - 2 * (q[2] * q[2] + q[3] * q[3]));
}

static float wrap_degrees(float angle)
{
    if (angle > 180)
    {
        return angle - 360;
    }
    if (angle < -180)
    {
        return angle + 360;
    }
    return angle;
}

void imu660rb_update_euler(Imu660rb *s)
{
    if (!s || !s->attitude_valid)
    {
        return;
    }
    if (s->euler_cache_valid && s->euler_cache_us == s->sample_us &&
        memcmp(s->euler_q_cache, s->q, sizeof s->q) == 0 &&
        memcmp(s->euler_reference_cache, s->reference_q, sizeof s->reference_q) == 0)
        return;
    float q[4];
    relative_quaternion(s, s->q, q);
    float yaw = quaternion_yaw(q) * DEG;
    s->yaw_continuous_deg += wrap_degrees(yaw - s->yaw_deg);
    s->yaw_deg = yaw;
    s->roll_deg = atan2f(2 * (q[0] * q[1] + q[2] * q[3]), 1 - 2 * (q[1] * q[1] + q[2] * q[2])) * DEG;
    s->pitch_deg = asinf(clamp(2 * (q[0] * q[2] - q[3] * q[1]), -1, 1)) * DEG;
    s->last_euler_us = s->sample_us;
    memcpy(s->euler_q_cache, s->q, sizeof s->q);
    memcpy(s->euler_reference_cache, s->reference_q, sizeof s->reference_q);
    s->euler_cache_us = s->sample_us;
    s->euler_cache_valid = true;
}
static bool gravity_tilt(const Imu660rb *s, float q[4])
{
    float ax = s->accel_g[0], ay = s->accel_g[1], az = s->accel_g[2];
    float norm = ax * ax + ay * ay + az * az;
    if (norm < 0.81f || norm > 1.21f)
    {
        return false;
    }
    float roll = atan2f(ay, az), pitch = atan2f(-ax, sqrtf(ay * ay + az * az));
    float cr = cosf(roll * 0.5f), sr = sinf(roll * 0.5f), cp = cosf(pitch * 0.5f),
          sp = sinf(pitch * 0.5f);
    q[0] = cr * cp;
    q[1] = sr * cp;
    q[2] = cr * sp;
    q[3] = -sr * sp;
    return true;
}
static bool recover_attitude(Imu660rb *s)
{
    float tilt[4], relative[4];
    if (!gravity_tilt(s, tilt))
    {
        return false;
    }
    /* Gravity recovers tilt. Keep the last valid relative yaw by applying
     * the heading correction about the gravity-aligned world Z axis. */
    relative_quaternion(s, tilt, relative);
    const float half = 0.5f * (s->yaw_deg * RAD - quaternion_yaw(relative));
    const float c = cosf(half), d = sinf(half);
    s->q[0] = c * tilt[0] - d * tilt[3];
    s->q[1] = c * tilt[1] - d * tilt[2];
    s->q[2] = c * tilt[2] + d * tilt[1];
    s->q[3] = c * tilt[3] + d * tilt[0];
    s->attitude_valid = true;
    s->euler_cache_valid = false;
    imu660rb_update_euler(s);
    return true;
}

void imu660rb_set_stationary_hint(Imu660rb *s, uint32_t now, bool stationary)
{
    if (s)
    {
        s->stationary_hint = stationary;
        s->stationary_hint_us = now;
        if (!stationary)
        {
            reset_stationary_window(s);
        }
    }
}

static bool chassis_stationary(const Imu660rb *s)
{
    return s->stationary_hint && s->calibrated &&
           (uint32_t)(s->sample_us - s->stationary_hint_us) <= STATIONARY_HINT_MAX_AGE_US &&
           s->calibration_state != IMU_CAL_SAMPLING;
}

static bool gravity_magnitude_stable(const Imu660rb *s)
{
    const float *a = s->accel_raw_g;
    const float norm_squared = a[0] * a[0] + a[1] * a[1] + a[2] * a[2];
    return norm_squared >= 0.90f && norm_squared <= 1.10f;
}

static bool attitude_stationary(const Imu660rb *s)
{
    return s->gyro_telemetry_smoothed && s->gravity_quiet_s >= STATIONARY_TELEMETRY_QUALIFY_S;
}

static bool telemetry_motion_detected(Imu660rb *s, const float corrected[3], float dt)
{
    const bool smoothing = s->gyro_telemetry_smoothed;
    const float instant_limit = smoothing ? TELEMETRY_IMMEDIATE_RATE_DPS : TELEMETRY_QUIET_INSTANT_RATE_DPS;
    bool over_limit = false;
    for (unsigned i = 0; i < 3; ++i)
        over_limit = over_limit || fabsf(corrected[i]) > instant_limit;
    if (over_limit)
    {
        if (!smoothing || ++s->telemetry_spike_frames >= 3U) return true;
    }
    else s->telemetry_spike_frames = 0;
    for (unsigned i = 0; i < 3; ++i)
    {
        const float rate = s->gyro_dps[i];
        if (fabsf(rate) <= TELEMETRY_MAX_FAST_RATE_DPS)
        {
            s->telemetry_motion_s[i] = 0;
            continue;
        }
        if (!smoothing)
        {
            return true;
        }
        /* During smoothing, short alternating vibrations must not reopen
         * the bandwidth. Confirm moderate rotation along the same axis and direction. */
        const float previous = s->telemetry_motion_s[i];
        const float elapsed = (previous * rate > 0 ? previous : 0.0f) + copysignf(dt, rate);
        s->telemetry_motion_s[i] = elapsed;
        if (fabsf(elapsed) >= TELEMETRY_MOTION_CONFIRM_S)
        {
            return true;
        }
    }
    return false;
}

static void update_gyro_telemetry(Imu660rb *s, const float corrected[3], float dt)
{
    if (telemetry_motion_detected(s, corrected, dt))
    {
        reset_telemetry_smoothing(s);
        return;
    }
    float alpha;
    if (!s->gyro_telemetry_smoothed)
    {
        /* Seed from the whole quiet window so re-entry does not copy a
         * single noisy sample into the long-time-constant filter. */
        s->telemetry_quiet_s += dt;
        alpha = dt / s->telemetry_quiet_s;
        if (s->telemetry_quiet_s >= STATIONARY_TELEMETRY_QUALIFY_S)
        {
            memset(s->telemetry_motion_s, 0, sizeof s->telemetry_motion_s);
            s->gyro_telemetry_smoothed = true;
        }
    }
    else
    {
        alpha = dt / (STATIONARY_TELEMETRY_TIME_CONSTANT_S + dt);
    }
    for (unsigned i = 0; i < 3; ++i)
    {
        s->gyro_telemetry_dps[i] += alpha * (s->gyro_dps[i] - s->gyro_telemetry_dps[i]);
    }
}

static void update_runtime_trim(Imu660rb *s, const float corrected[3], float dt)
{
    for (unsigned i = 0; i < 3; ++i)
    {
        if (fabsf(corrected[i] - s->runtime_gyro_trim_dps[i]) > TRIM_QUIET_RATE_DPS)
        {
            s->trim_quiet_s = 0;
            return;
        }
    }
    s->trim_quiet_s += dt;
    if (s->trim_quiet_s > 10.0f)
    {
        s->trim_quiet_s = 10.0f;
    }
    if (s->trim_quiet_s < TRIM_QUIET_SECONDS)
    {
        return;
    }

    /* Learn only a small residual rate in RAM. A moving chassis keeps the
     * last trim fixed, so even a sustained slow rotation is integrated. */
    const float time_constant = s->trim_quiet_s < 2.5f ? 0.6f : TRIM_TIME_CONSTANT_S;
    const float alpha = dt / (time_constant + dt);
    for (unsigned i = 0; i < 3; ++i)
    {
        float trim = s->runtime_gyro_trim_dps[i];
        s->runtime_gyro_trim_dps[i] = clamp(trim + alpha * (corrected[i] - trim),
                                          -TRIM_LIMIT_DPS, TRIM_LIMIT_DPS);
    }
}

static bool attitude(Imu660rb *s, const float corrected[3], float dt)
{
    /* 静止新鲜提示可锁零角速率；动态时降低重力反馈并暂停积分项。 */
    float w[3], a[3], error[3] = {0}, norm = 0;
    bool zero_velocity_lock = s->stationary_hint &&
        s->sample_us - s->stationary_hint_us <= STATIONARY_HINT_MAX_AGE_US &&
        s->trim_quiet_s >= TRIM_QUIET_SECONDS;
    /* 相邻帧角速度取均值积分；不叠加输出软件低通的相位延迟。
     * 输出 gyro_dps 仍保留软件低通，芯片的硬件低通始终有效。
     */
    for (unsigned i = 0; i < 3; ++i)
    {
        w[i] = ((s->previous_gyro[i] + corrected[i]) * 0.5f -
                s->runtime_gyro_trim_dps[i]) * RAD;
        if (fabsf(w[i] / RAD) >= 0.08f) zero_velocity_lock = false;
        s->previous_gyro[i] = corrected[i];
        a[i] = s->accel_g[i];
        norm += a[i] * a[i];
    }
    if (zero_velocity_lock)
        w[0] = w[1] = w[2] = 0.0f;
    float q0 = s->q[0], q1 = s->q[1], q2 = s->q[2], q3 = s->q[3];
    if (norm > 0.81f && norm < 1.21f)
    {
        float inv = 1 / sqrtf(norm);
        for (unsigned i = 0; i < 3; ++i)
        {
            a[i] *= inv;
        }
        float v[3] = {2 * (q1 * q3 - q0 * q2), 2 * (q0 * q1 + q2 * q3),
                      q0 * q0 - q1 * q1 - q2 * q2 + q3 * q3};
        /* 再检查重力方向差，拒绝明显线加速度导致的错误修正。
         * 20° 为工程默认阈值，并不能识别所有持续线加速度。
         */
        if (a[0] * v[0] + a[1] * v[1] + a[2] * v[2] > 0.93969262f)
        {
            for (unsigned i = 0; i < 3; ++i)
                error[i] = i == 0U ? a[1] * v[2] - a[2] * v[1] :
                           i == 1U ? a[2] * v[0] - a[0] * v[2] :
                                     a[0] * v[1] - a[1] * v[0];
            const bool quiet_gravity = fabsf(norm - 1.0f) <= 0.025f &&
                fabsf(corrected[0]) <= 3.0f && fabsf(corrected[1]) <= 3.0f &&
                fabsf(corrected[2]) <= 3.0f;
            const float feedback_gain = quiet_gravity ? s->gain : s->gain * 0.15f;
            for (unsigned i = 0; i < 3; ++i)
            {
                if (quiet_gravity)
                    s->attitude_integral[i] = clamp(s->attitude_integral[i] +
                        ATTITUDE_INTEGRAL_KI * error[i] * dt,
                        -ATTITUDE_INTEGRAL_LIMIT, ATTITUDE_INTEGRAL_LIMIT);
                w[i] += feedback_gain * error[i] +
                        (quiet_gravity ? s->attitude_integral[i] : 0.0f);
            }
        }
    }
    const float dx = w[0] * dt, dy = w[1] * dt, dz = w[2] * dt;
    const float theta2 = dx * dx + dy * dy + dz * dz;
    float dq0, k;
    if (theta2 < 1e-4f)
    {
        dq0 = 1.0f - theta2 * 0.125f;
        k = 0.5f - theta2 * (1.0f / 48.0f);
    }
    else
    {
        const float theta = sqrtf(theta2);
        const float half = 0.5f * theta;
        dq0 = cosf(half);
        k = sinf(half) / theta;
    }
    const float dq1 = dx * k, dq2 = dy * k, dq3 = dz * k;
    s->q[0] = q0 * dq0 - q1 * dq1 - q2 * dq2 - q3 * dq3;
    s->q[1] = q0 * dq1 + q1 * dq0 + q2 * dq3 - q3 * dq2;
    s->q[2] = q0 * dq2 - q1 * dq3 + q2 * dq0 + q3 * dq1;
    s->q[3] = q0 * dq3 + q1 * dq2 - q2 * dq1 + q3 * dq0;
    norm = 0;
    for (unsigned i = 0; i < 4; ++i)
    {
        norm += s->q[i] * s->q[i];
    }
    if (!isfinite(norm) || norm < 0.1f)
    {
        return false;
    }
    norm = 1 / sqrtf(norm);
    for (unsigned i = 0; i < 4; ++i)
    {
        s->q[i] *= norm;
    }
    return true;
}

/* ================================ 采样主流程 ================================ */
int imu660rb_poll(Imu660rb *s, uint32_t now, bool confirmed)
{
    uint8_t status, bytes[FRAME_BYTES];
    if (!s || !s->ready)
    {
        return IMU_ERR_ARGUMENT;
    }
    if (s->calibration_state == IMU_CAL_SAMPLING)
    {
        uint32_t timeout = s->calibration_duration_us * 4U + 2000000U;
        if (!confirmed)
        {
            calibration_motion(s, IMU_CAL_MOTION_CONFIRMATION);
        }
        else if ((uint32_t)(now - s->calibration_started_us) > timeout)
        {
            s->calibration_state = IMU_CAL_TIMEOUT;
        }
    }
    /* 限制无效就绪查询；只有状态位确认就绪后才读取有效载荷。 */
    if (s->probe_started && (uint32_t)(now - s->last_probe_us) < PROBE_US)
    {
        return IMU_OK;
    }
    s->probe_started = true;
    s->last_probe_us = now;
    /* STATUS_REG[7:3] are reserved as zero. A floating/stuck-high SDO
     * can return 0xff, which must not be mistaken for data ready. */
    if (s->port.bus.read_reg(s->port.bus.handle, REG_STATUS, &status, 1) != 0 ||
        (status & 0xf8U) != 0U)
    {
        ++s->io_errors;
        invalidate_attitude(s, IMU_ERR_IO);
        return IMU_ERR_IO;
    }
    if ((status & 3U) != 3U)
    {
        /* 传感器停止更新也会使姿态过期，不能一直沿用最后一次“有效”标志。 */
        if (s->clock_started && (uint32_t)(now - s->last_us) > MAX_HARD_GAP_US)
        {
            if (!s->gap_reported)
            {
                ++s->timing_gaps;
            }
            s->gap_reported = true;
            invalidate_attitude(s, IMU_ERR_SAMPLE_GAP);
            return IMU_ERR_SAMPLE_GAP;
        }
        return IMU_OK;
    }
    if (read_sensor_frame(s, bytes) != IMU_OK)
    {
        ++s->io_errors;
        invalidate_attitude(s, IMU_ERR_IO);
        return IMU_ERR_IO;
    }
    uint8_t ts_bytes[3];
    if (s->port.bus.read_reg(s->port.bus.handle, REG_TIMESTAMP0, ts_bytes, 3) != 0)
    {
        ++s->io_errors;
        invalidate_attitude(s, IMU_ERR_IO);
        return IMU_ERR_IO;
    }
    const uint32_t hw_ts = (uint32_t)ts_bytes[0] | ((uint32_t)ts_bytes[1] << 8) |
                           ((uint32_t)ts_bytes[2] << 16);
    const uint32_t hw_dt_us = ((hw_ts - s->last_hw_ts) & 0xFFFFFFU) * 25U;
    s->last_hw_ts = hw_ts;
    const bool first_hw = !s->hw_ts_started;
    s->hw_ts_started = true;
    s->sample_us = now;
    ++s->samples;
    s->temperature_c = 25.0f + (float)word(bytes) * (1.0f / 256.0f);
    bool saturated = false;
    float corrected[3], accel[3];
    for (unsigned i = 0; i < 3; ++i)
    {
        s->gyro_raw_dps[i] = (float)word(bytes + 2 + 2 * i) * GYRO_LSB_DPS;
        s->accel_raw_g[i] = (float)word(bytes + 8 + 2 * i) * ACCEL_LSB_G;
        if (fabsf(s->gyro_raw_dps[i]) >= 490.0f || fabsf(s->accel_raw_g[i]) >= 3.92f)
        {
            saturated = true;
        }
        corrected[i] = (s->gyro_raw_dps[i] - s->cal.gyro_bias[i] -
                        s->cal.gyro_temp_slope[i] * (s->temperature_c - s->cal.temp_ref)) *
                       s->cal.gyro_scale[i];
        accel[i] = (s->accel_raw_g[i] - s->cal.accel_offset[i]) * s->cal.accel_scale[i];
    }
    if (saturated)
    {
        ++s->saturation_count;
        invalidate_attitude(s, IMU_ERR_RANGE);
        s->clock_started = s->filter_started = false;
        if (s->calibration_state == IMU_CAL_SAMPLING)
        {
            calibration_motion(s, IMU_CAL_MOTION_SATURATION);
        }
        return IMU_ERR_RANGE;
    }
    bool was_calibrating = s->calibration_state == IMU_CAL_SAMPLING;
    calibration_sample(s, now, confirmed);
    if (was_calibrating && s->calibration_state == IMU_CAL_SAVED)
    {
        /* 当前帧按旧参数解码，下一帧才提供使用新参数的完整输出。 */
        return IMU_OK;
    }
    uint32_t elapsed = s->clock_started ? (uint32_t)(now - s->last_us) : 0;
    s->last_us = now;
    bool first = !s->clock_started;
    s->clock_started = true;
    if (!first && elapsed > MAX_HARD_GAP_US)
    {
        if (!s->gap_reported)
        {
            ++s->timing_gaps;
        }
        s->gap_reported = true;
        invalidate_attitude(s, IMU_ERR_SAMPLE_GAP);
        s->filter_started = false;
        return IMU_ERR_SAMPLE_GAP;
    }
    s->gap_reported = false;
    uint32_t clamped_elapsed = elapsed > MAX_GAP_US ? MAX_GAP_US : elapsed;
    float dt = first ? 1.0f / (float)IMU660RB_SAMPLE_HZ : (float)clamped_elapsed * 0.000001f;
    if (!first && !first_hw && hw_dt_us >= 500U && hw_dt_us <= MAX_HARD_GAP_US)
    {
        uint32_t used_us = hw_dt_us > MAX_GAP_US ? MAX_GAP_US : hw_dt_us;
        dt = (float)used_us * 0.000001f;
    }
    float gyro_cutoff = s->cutoff_hz > 0.0f ? (s->cutoff_hz < 60.0f ? 60.0f : s->cutoff_hz) : 0.0f;
    float accel_cutoff = s->cutoff_hz > 0.0f ? (s->cutoff_hz > 30.0f ? 30.0f : s->cutoff_hz) : 0.0f;
    float gyro_coeff = 6.283185307f * gyro_cutoff * dt;
    gyro_coeff = gyro_cutoff > 0.0f ? gyro_coeff / (1.0f + gyro_coeff) : 1.0f;
    float accel_coeff = 6.283185307f * accel_cutoff * dt;
    accel_coeff = accel_cutoff > 0.0f ? accel_coeff / (1.0f + accel_coeff) : 1.0f;
    for (unsigned i = 0; i < 3; ++i)
    {
        float gyro_out = corrected[i] - s->runtime_gyro_trim_dps[i];
        if (!s->filter_started)
        {
            s->gyro_dps[i] = gyro_out;
            s->accel_g[i] = accel[i];
        }
        else
        {
            s->gyro_dps[i] += gyro_coeff * (gyro_out - s->gyro_dps[i]);
            s->accel_g[i] += accel_coeff * (accel[i] - s->accel_g[i]);
        }
        if (first)
        {
            s->previous_gyro[i] = corrected[i];
        }
    }
    s->filter_started = true;
    const bool stationary = chassis_stationary(s);
    if (s->startup_zero_active)
    {
        float accel_norm_sq = accel[0] * accel[0] + accel[1] * accel[1] + accel[2] * accel[2];
        bool real_motion = accel_norm_sq < 0.81f || accel_norm_sq > 1.21f ||
                           fabsf(corrected[0]) > 2.0f || fabsf(corrected[1]) > 2.0f ||
                           fabsf(corrected[2]) > 2.0f;
        if (real_motion || (s->startup_zero_count > 0U && !stationary))
        {
            s->startup_zero_active = false;
            s->startup_zero_done = false;
            s->runtime_gyro_trim_dps[0] = 0.0f;
            s->runtime_gyro_trim_dps[1] = 0.0f;
            s->runtime_gyro_trim_dps[2] = 0.0f;
        }
        else if (s->startup_zero_count == 0U && !stationary)
        {
            if (!s->startup_zero_wait_started)
            {
                s->startup_zero_wait_us = now;
                s->startup_zero_wait_started = true;
            }
            else if ((uint32_t)(now - s->startup_zero_wait_us) > 1500000U)
            {
                s->startup_zero_active = false;
                s->startup_zero_done = false;
                s->runtime_gyro_trim_dps[0] = 0.0f;
                s->runtime_gyro_trim_dps[1] = 0.0f;
                s->runtime_gyro_trim_dps[2] = 0.0f;
            }
        }
        else
        {
            if (s->startup_zero_count == 0U)
            {
                s->startup_zero_start_us = now;
            }
            ++s->startup_zero_count;
            float inv_n = 1.0f / (float)s->startup_zero_count;
            for (unsigned i = 0; i < 3; ++i)
            {
                float d1 = corrected[i] - s->startup_zero_mean[i];
                s->startup_zero_mean[i] += d1 * inv_n;
                float d2 = corrected[i] - s->startup_zero_mean[i];
                s->startup_zero_m2[i] += d1 * d2;
            }
            if ((uint32_t)(now - s->startup_zero_start_us) >= 2500000U && s->startup_zero_count >= 50U)
            {
                float max_var = 0.0f;
                for (unsigned i = 0; i < 3; ++i)
                {
                    float var = s->startup_zero_m2[i] / (float)(s->startup_zero_count - 1U);
                    if (var > max_var) max_var = var;
                }
                if (max_var <= 0.25f)
                {
                    for (unsigned i = 0; i < 3; ++i)
                    {
                        s->runtime_gyro_trim_dps[i] = clamp(s->startup_zero_mean[i],
                                                            -TRIM_LIMIT_DPS, TRIM_LIMIT_DPS);
                    }
                    s->startup_zero_done = true;
                }
                s->startup_zero_active = false;
            }
        }
    }
    if (stationary)
    {
        update_gyro_telemetry(s, corrected, dt);
    }
    else
    {
        reset_stationary_window(s);
    }
    const bool gravity_stable = stationary && gravity_magnitude_stable(s);
    if (!stationary)
    {
        reset_gravity_window(s);
    }
    else if (!gravity_stable)
    {
        s->trim_quiet_s = 0;
        if (++s->gravity_bad_frames >= 3U) reset_gravity_window(s);
    }
    else if (s->gravity_quiet_s < STATIONARY_TELEMETRY_QUALIFY_S)
    {
        s->gravity_bad_frames = 0;
        s->gravity_quiet_s += dt;
    }
    else s->gravity_bad_frames = 0;
    if (!s->tilt_started)
    {
        /* Capture startup tilt even on the first boot with no gyro bias.
         * Until bias is available, do not integrate or publish attitude. */
        if ((!s->reference_started || s->calibrated) && gravity_tilt(s, s->q))
        {
            if (!s->reference_started)
            {
                memcpy(s->reference_q, s->q, sizeof s->reference_q);
                s->reference_started = true;
            }
            if (s->calibrated)
            {
                s->tilt_started = s->attitude_valid = true;
                s->euler_cache_valid = false;
                imu660rb_update_euler(s);
            }
        }
        return IMU_NEW_SAMPLE;
    }
    if (!s->attitude_valid)
    {
        if (attitude_stationary(s) && recover_attitude(s))
        {
            memcpy(s->previous_gyro, corrected, sizeof s->previous_gyro);
        }
        return IMU_NEW_SAMPLE;
    }
    if (!first)
    {
        if (gravity_stable)
        {
            update_runtime_trim(s, corrected, dt);
        }
        if (!attitude(s, corrected, dt))
        {
            invalidate_attitude(s, IMU_ERR_ATTITUDE);
            return IMU_ERR_ATTITUDE;
        }
    }
    uint32_t euler_elapsed = now - s->last_euler_us;
    if (euler_elapsed >= s->euler_period_us)
    {
        uint32_t previous_euler = s->last_euler_us;
        imu660rb_update_euler(s);
        if (s->euler_period_us != 0)
        {
            /* 保持计算节拍，避免向上取整到采样间隔后一直降到约 83 Hz。 */
            s->last_euler_us =
                previous_euler + (euler_elapsed / s->euler_period_us) * s->euler_period_us;
        }
    }
    return IMU_NEW_SAMPLE;
}

/* ================================ 加速度六面校准 ================================ */
bool imu660rb_accel_six_face(ImuCalibration *c, const float f[6][3])
{
    if (!c || !f)
    {
        return false;
    }
    ImuCalibration candidate = *c;
    for (unsigned i = 0; i < 3; ++i)
    {
        float positive = f[2 * i][i], negative = f[2 * i + 1][i];
        if (!isfinite(positive) || !isfinite(negative) || positive - negative < 1.5f ||
            positive - negative > 2.5f)
        {
            return false;
        }
        candidate.accel_offset[i] = (positive + negative) * 0.5f;
        candidate.accel_scale[i] = 2 / (positive - negative);
    }
    if (!imu660rb_calibration_valid(&candidate))
    {
        return false;
    }
    *c = candidate;
    return true;
}

/* ============================= 串口 UI 遥测编码 ============================= */
/* 有界整数编码避免引入浮点 printf；缓冲区不足时不返回截断的半帧。 */
static bool telemetry_char(char *out, uint16_t capacity, uint16_t *length, char value)
{
    if ((uint32_t)*length + 1U >= capacity)
    {
        return false;
    }
    out[(*length)++] = value;
    out[*length] = '\0';
    return true;
}
static bool telemetry_unsigned(char *out, uint16_t capacity, uint16_t *length, uint32_t value)
{
    char digits[10];
    unsigned count = 0;
    do
    {
        digits[count++] = (char)('0' + value % 10U);
        value /= 10U;
    } while (value != 0);
    while (count != 0)
    {
        if (!telemetry_char(out, capacity, length, digits[--count]))
        {
            return false;
        }
    }
    return true;
}
static bool telemetry_fixed(char *out, uint16_t capacity, uint16_t *length, float value)
{
    if (!isfinite(value) || fabsf(value) > 1000000.0f)
    {
        return false;
    }
    uint32_t scaled = (uint32_t)(fabsf(value) * 1000.0f + 0.5f);
    if (value < 0 && scaled != 0 && !telemetry_char(out, capacity, length, '-'))
    {
        return false;
    }
    if (!telemetry_unsigned(out, capacity, length, scaled / 1000U) ||
        !telemetry_char(out, capacity, length, '.'))
    {
        return false;
    }
    return telemetry_char(out, capacity, length, (char)('0' + scaled / 100U % 10U)) &&
           telemetry_char(out, capacity, length, (char)('0' + scaled / 10U % 10U)) &&
           telemetry_char(out, capacity, length, (char)('0' + scaled % 10U));
}
static void smooth_attitude_telemetry(Imu660rb *s, float angles[3])
{
    if (!s->attitude_valid || !attitude_stationary(s) ||
        fabsf(angles[1]) >= ATTITUDE_TELEMETRY_MAX_PITCH_DEG)
    {
        s->attitude_telemetry_started = false;
        return;
    }
    const uint32_t elapsed = s->sample_us - s->attitude_telemetry_us;
    s->attitude_telemetry_us = s->sample_us;
    if (!s->attitude_telemetry_started || elapsed > ATTITUDE_TELEMETRY_MAX_GAP_US)
    {
        memcpy(s->attitude_telemetry_deg, angles, sizeof s->attitude_telemetry_deg);
        s->attitude_telemetry_started = true;
        return;
    }

    const float remainder = ATTITUDE_TELEMETRY_TAU_US / (ATTITUDE_TELEMETRY_TAU_US + (float)elapsed);
    for (unsigned i = 0; i < 3; ++i)
    {
        /* Use the shorter arc at the +/-180 degree boundary. Bound lag
         * so a slow external movement remains visible during smoothing. */
        const float delta = wrap_degrees(angles[i] - s->attitude_telemetry_deg[i]);
        const float lag = clamp(remainder * delta, -ATTITUDE_TELEMETRY_MAX_LAG_DEG,
                                 ATTITUDE_TELEMETRY_MAX_LAG_DEG);
        angles[i] = wrap_degrees(angles[i] - lag);
        s->attitude_telemetry_deg[i] = angles[i];
    }
}

uint16_t imu660rb_format_telemetry(Imu660rb *s, uint32_t sequence, char *output, uint16_t capacity)
{
    if (!output || capacity == 0)
    {
        return 0;
    }
    output[0] = '\0';
    if (!s || !s->ready || s->samples == 0)
    {
        return 0;
    }
    /* 以最新四元数生成角度，与 sample_us 对应同一次测量。 */
    imu660rb_update_euler(s);
    uint16_t length = 0;
    const char prefix[] = "IMU,";
    for (unsigned i = 0; i < sizeof prefix - 1U; ++i)
    {
        if (!telemetry_char(output, capacity, &length, prefix[i]))
        {
            goto failed;
        }
    }
    if (!telemetry_unsigned(output, capacity, &length, sequence) ||
        !telemetry_char(output, capacity, &length, ',') ||
        !telemetry_unsigned(output, capacity, &length, s->sample_us))
    {
        goto failed;
    }
    const float *gyro = s->gyro_telemetry_smoothed ? s->gyro_telemetry_dps : s->gyro_dps;
    float values[7] = {s->roll_deg, s->pitch_deg, s->yaw_deg, gyro[0],
                       gyro[1], gyro[2], s->temperature_c};
    smooth_attitude_telemetry(s, values);
    for (unsigned i = 0; i < 7; ++i)
    {
        if (!telemetry_char(output, capacity, &length, ',') ||
            !telemetry_fixed(output, capacity, &length, values[i]))
        {
            goto failed;
        }
    }
    if (!telemetry_char(output, capacity, &length, ',') ||
        !telemetry_char(output, capacity, &length, s->calibrated ? '1' : '0') ||
        !telemetry_char(output, capacity, &length, ',') ||
        !telemetry_char(output, capacity, &length,
                        (s->calibrated && s->attitude_valid) ? '1' : '0') ||
        !telemetry_char(output, capacity, &length, '\n'))
    {
        goto failed;
    }
    return length;
failed:
    output[0] = '\0';
    return 0;
}

#ifndef IMU660RB_HOST_TEST
/* =========================== MSPM0G3507 硬件适配 =========================== */
// SPI1 软件片选（PA12，低有效）。
#define IMU660RB_CS_PORT GPIOA
#define IMU660RB_CS_PIN DL_GPIO_PIN_12
#define IMU660RB_CS_IOMUX IOMUX_PINCM34
#define MAIN_FLASH_RAW_ALIAS 0x00400000U

#ifndef IMU660RB_BUSCLK_HZ
#define IMU660RB_BUSCLK_HZ CPUCLK_FREQ
#endif
#if !defined(__ti__)
#error "MSPM0 Flash 保留区使用 TI 编译器属性；其他编译器须自行提供等价链接约束。"
#endif
/* TI 将此对象先行固定到末尾两个扇区，其他程序段不能与之重叠。
 * noinit 避免启动代码清零，retain 避免链接时删除；下载器全片擦除不受此属性约束。
 */
__attribute__((noinit, location(IMU660RB_FLASH_BASE), retain)) static volatile uint32_t
    calibration_flash[2U * IMU660RB_FLASH_SLOT_SIZE / sizeof(uint32_t)];

/* 四级 FIFO 流水传输：最多四个未回收字节，防止中断延迟导致接收 FIFO 溢出。
 * 先排空接收再填发送，事务期间持续保持片选为低；全流程有轮询次数上限。
 */
static int spi_transfer(uint8_t reg, uint8_t *data, uint16_t length, bool read)
{
    uint32_t limit = CPUCLK_FREQ / 1000U;
    while (DL_SPI_isBusy(SPI1))
    {
        if (--limit == 0)
        {
            return IMU_ERR_IO;
        }
    }
    for (unsigned n = 0; n < 4 && !DL_SPI_isRXFIFOEmpty(SPI1); ++n)
    {
        (void)DL_SPI_receiveData8(SPI1);
    }
    uint32_t sent = 0, received = 0, total = (uint32_t)length + 1U;
    int result = IMU_OK;
    DL_GPIO_clearPins(IMU660RB_CS_PORT, IMU660RB_CS_PIN);
    delay_cycles(8);
    limit = CPUCLK_FREQ / 1000U;
    while (received < total)
    {
        while (!DL_SPI_isRXFIFOEmpty(SPI1) && received < sent)
        {
            uint8_t value = DL_SPI_receiveData8(SPI1);
            if (read && received != 0)
            {
                data[received - 1U] = value;
            }
            ++received;
        }
        while (sent < total && sent - received < 4U && !DL_SPI_isTXFIFOFull(SPI1))
        {
            uint8_t value =
                sent == 0 ? (read ? (reg | 0x80U) : (reg & 0x7fU)) : (read ? 0 : data[sent - 1U]);
            DL_SPI_transmitData8(SPI1, value);
            ++sent;
        }
        if (--limit == 0)
        {
            result = IMU_ERR_IO;
            break;
        }
    }
    limit = CPUCLK_FREQ / 1000U;
    while (DL_SPI_isBusy(SPI1))
    {
        if (--limit == 0)
        {
            result = IMU_ERR_IO;
            break;
        }
    }
    delay_cycles(8);
    DL_GPIO_setPins(IMU660RB_CS_PORT, IMU660RB_CS_PIN);
    return result;
}
static int32_t spi_read(void *handle, uint8_t reg, uint8_t *data, uint16_t length)
{
    (void)handle;
    return spi_transfer(reg, data, length, true);
}
static int32_t spi_write(void *handle, uint8_t reg, const uint8_t *data, uint16_t length)
{
    (void)handle;
    return spi_transfer(reg, (uint8_t *)data, length, false);
}
static int32_t flash_read(void *handle, uint32_t slot, void *data, uint32_t length)
{
    (void)handle;
    if (slot > 1 || length != sizeof(CalibrationRecord))
    {
        return IMU_ERR_ARGUMENT;
    }
    uint32_t address = (uint32_t)(uintptr_t)calibration_flash + slot * IMU660RB_FLASH_SLOT_SIZE;
    const volatile uint8_t *source = (const volatile uint8_t *)(uintptr_t)(MAIN_FLASH_RAW_ALIAS + address);
    uint8_t *destination = data;
    for (uint32_t i = 0; i < length; ++i)
    {
        destination[i] = source[i];
    }
    CalibrationRecord *record = data;
    if (record_valid(record))
    {
        const uint32_t *words = data;
        for (uint32_t offset = 0; offset < length; offset += 8U)
        {
            uint32_t primask = __get_PRIMASK();
            __disable_irq();
            DL_FlashCTL_executeClearStatus(FLASHCTL);
            DL_FLASHCTL_COMMAND_STATUS status = DL_FlashCTL_readVerifyFromRAM64WithECCGenerated(
                FLASHCTL, address + offset, words + offset / 4U);
            __set_PRIMASK(primask);
            if (status != DL_FLASHCTL_COMMAND_STATUS_PASSED)
            {
                record->commit = 0;
                break;
            }
        }
    }
    return IMU_OK;
}
static int32_t flash_write(void *handle, uint32_t slot, const void *data, uint32_t length)
{
    (void)handle;
    if (slot > 1 || length != sizeof(CalibrationRecord))
    {
        return IMU_ERR_ARGUMENT;
    }
    uint32_t address = IMU660RB_FLASH_BASE + slot * IMU660RB_FLASH_SLOT_SIZE;
    const uint32_t *words = data;
    /* 只在校准或显式保存期间操作，禁止在运行控制过程中保存。
     * Flash 指令在 RAM 中执行，操作期间保留并恢复调用前的中断屏蔽状态。
     * 暂停可能丢失 SysTick 次数，应用需将保存安排在允许暂停的停止状态。
     */
    uint32_t primask = __get_PRIMASK();
    __disable_irq();
    DL_FlashCTL_executeClearStatus(FLASHCTL);
    DL_FlashCTL_unprotectSector(FLASHCTL, address, DL_FLASHCTL_REGION_SELECT_MAIN);
    DL_FLASHCTL_COMMAND_STATUS status =
        DL_FlashCTL_eraseMemoryFromRAM(FLASHCTL, address, DL_FLASHCTL_COMMAND_SIZE_SECTOR);
    __set_PRIMASK(primask);
    if (status != DL_FLASHCTL_COMMAND_STATUS_PASSED)
    {
        return IMU_ERR_STORAGE;
    }
    /* 以 64 位完整 Flash 字编程并生成 ECC；提交标志位于最后一个字。 */
    for (uint32_t offset = 0; offset < length; offset += 8U)
    {
        primask = __get_PRIMASK();
        __disable_irq();
        DL_FlashCTL_executeClearStatus(FLASHCTL);
        DL_FlashCTL_unprotectSector(FLASHCTL, address + offset, DL_FLASHCTL_REGION_SELECT_MAIN);
        status = DL_FlashCTL_programMemoryFromRAM64WithECCGenerated(FLASHCTL, address + offset,
                                                                    words + offset / 4U);
        __set_PRIMASK(primask);
        if (status != DL_FLASHCTL_COMMAND_STATUS_PASSED)
        {
            return IMU_ERR_STORAGE;
        }
    }
    return IMU_OK;
}
ImuPort imu660rb_mspm0_port(void (*delay_ms)(uint32_t))
{
    /* LSM6DSR section 6.3: SPC idle high, drive falling, sample rising.
     * TI MOTO3 omits the hardware CS output; the GPIO supplies sensor CS. */
    DL_SPI_Config spi = {.mode = DL_SPI_MODE_CONTROLLER,
                         .frameFormat = DL_SPI_FRAME_FORMAT_MOTO3_POL1_PHA1,
                         .parity = DL_SPI_PARITY_NONE,
                         .dataSize = DL_SPI_DATA_SIZE_8,
                         .bitOrder = DL_SPI_BIT_ORDER_MSB_FIRST};
    DL_SPI_ClockConfig clock = {.clockSel = DL_SPI_CLOCK_BUSCLK,
                                .divideRatio = DL_SPI_CLOCK_DIVIDE_RATIO_1};
    DL_GPIO_enablePower(GPIOA);
    DL_GPIO_enablePower(GPIOB);
    DL_SPI_reset(SPI1);
    DL_SPI_enablePower(SPI1);
    delay_cycles(16);
    DL_GPIO_initPeripheralOutputFunction(IOMUX_PINCM26, IOMUX_PINCM26_PF_SPI1_SCLK);
    DL_GPIO_initPeripheralOutputFunction(IOMUX_PINCM25, IOMUX_PINCM25_PF_SPI1_PICO);
    DL_GPIO_initPeripheralInputFunction(IOMUX_PINCM24, IOMUX_PINCM24_PF_SPI1_POCI);
    DL_GPIO_initDigitalOutput(IMU660RB_CS_IOMUX);
    DL_GPIO_setPins(IMU660RB_CS_PORT, IMU660RB_CS_PIN);
    DL_GPIO_enableOutput(IMU660RB_CS_PORT, IMU660RB_CS_PIN);
    DL_SPI_setClockConfig(SPI1, &clock);
    DL_SPI_init(SPI1, &spi);
    DL_SPI_setBitRateSerialClockDivider(SPI1, IMU660RB_BUSCLK_HZ / (2U * IMU660RB_SPI_HZ) - 1U);
    DL_SPI_enable(SPI1);
    ImuPort port = {0};
    port.bus.read_reg = spi_read;
    port.bus.write_reg = spi_write;
    port.delay_ms = delay_ms;
    port.storage_read = flash_read;
    port.storage_write = flash_write;
    return port;
}
#endif /* 主机测试不编译 MCU 外设操作。 */
