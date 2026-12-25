#ifndef LINE_TRACK_H
#define LINE_TRACK_H

#include <stdbool.h>
#include <stdint.h>

typedef enum {
    LINE_TRACK_SEG_STRAIGHT = 0,
    LINE_TRACK_SEG_CURVE_LEFT = 1,
    LINE_TRACK_SEG_CURVE_RIGHT = 2,
} LineTrackSegment;

typedef struct {
    /* 循迹参数；adaptive 控制弯道增益、微分抑噪与速度缩放。 */
    float kp_rpm_per_unit;
    float kd_rpm_s_per_unit;
    float max_diff_rpm;
    float speed_cms;
    uint32_t lost_timeout_ms;
    bool adaptive;
} LineTrackConfig;

typedef struct {
    /* position 以探头阵列中心为零，左负右正；speed_scale 乘基准速度。 */
    uint8_t active_mask;
    uint8_t active_count;
    float position;
    float diff_rpm;
    float speed_scale;
    uint32_t lost_ms;
    uint32_t junction_count;
    uint32_t curve_count;
    LineTrackSegment segment;
    int8_t corner_dir;
    bool position_valid;
    bool in_junction;
    bool lost_timeout;
} LineTrackResult;

typedef struct {
    /* 跨采样保存丢线、路口和自适应趋势状态，不在更新中分配内存。 */
    LineTrackConfig config;
    LineTrackResult result;
    float previous_position;
    float filtered_d_pos;
    float filtered_position;
    float center_dwell_s;
    float smooth_gz_dps;
    float curve_trim_rpm;
    float last_valid_position;
    float lost_elapsed_ms;
    float junction_enter_ms;
    float junction_exit_ms;
    float all_active_elapsed_ms;
    float corner_enter_ms;
    float adaptive_gain;
    float oscillation_level;
    float curve_bias_s;
    float smooth_abs_err;
    float seg_gz_dps;
    float seg_hold_ms;
    LineTrackSegment segment;
    LineTrackSegment seg_candidate;
    int8_t last_valid_sign;
    int8_t corner_candidate_dir;
    bool derivative_valid;
    bool in_junction;
    bool initialized;
} LineTrackState;

bool LineTrack_Init(LineTrackState *state, const LineTrackConfig *config);
bool LineTrack_Update(LineTrackState *state, uint8_t gray_bits, bool active_high, float dt_s,
                      LineTrackResult *result);
bool LineTrack_UpdateWithGyro(LineTrackState *state, uint8_t gray_bits, bool active_high,
                              float dt_s, float aligned_gz_dps, bool imu_valid,
                              LineTrackResult *result);
void LineTrack_SetGyroKd(float kd);
float LineTrack_GetGyroKd(void);

#endif
