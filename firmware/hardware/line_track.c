#include "line_track.h"

#include <math.h>

#define LINE_TRACK_JUNCTION_ENTER_MS 30.0f
#define LINE_TRACK_JUNCTION_EXIT_MS 50.0f
#define LINE_TRACK_MAX_DPOS 12.0f
#define LINE_TRACK_D_FILTER_S 0.015f
#define LINE_TRACK_GYRO_KD_RPM_PER_DPS 0.06f
static float line_track_gyro_kd = LINE_TRACK_GYRO_KD_RPM_PER_DPS;

void LineTrack_SetGyroKd(float kd)
{
    if (isfinite(kd) && kd >= 0.0f && kd <= 1.0f) {
        line_track_gyro_kd = kd;
    }
}

float LineTrack_GetGyroKd(void)
{
    return line_track_gyro_kd;
}

static float clamp(float value, float low, float high)
{
    if (value < low) return low;
    if (value > high) return high;
    return value;
}

static uint32_t rounded_ms(float value)
{
    if (!(value > 0.0f)) return 0U;
    return (uint32_t)(value + 0.5f);
}

bool LineTrack_Init(LineTrackState *state, const LineTrackConfig *config)
{
    if (!state || !config || !isfinite(config->kp_rpm_per_unit) ||
        !isfinite(config->kd_rpm_s_per_unit) || !isfinite(config->max_diff_rpm) ||
        config->kp_rpm_per_unit < 0.0f || config->kd_rpm_s_per_unit < 0.0f ||
        config->max_diff_rpm <= 0.0f || config->lost_timeout_ms < 100U ||
        config->lost_timeout_ms > 3000U ||
        (config->adaptive && (!isfinite(config->speed_cms) ||
                              config->speed_cms < 3.0f || config->speed_cms > 100.0f))) {
        return false;
    }
    *state = (LineTrackState){.config = *config,
                              .result = {.speed_scale = 1.0f},
                              .adaptive_gain = 1.0f};
    return true;
}

bool LineTrack_Update(LineTrackState *state, uint8_t gray_bits, bool active_high, float dt_s,
                      LineTrackResult *result)
{
    return LineTrack_UpdateWithGyro(state, gray_bits, active_high, dt_s, 0.0f, false, result);
}

bool LineTrack_UpdateWithGyro(LineTrackState *state, uint8_t gray_bits, bool active_high,
                              float dt_s, float aligned_gz_dps, bool imu_valid,
                              LineTrackResult *result)
{
    /* 单帧同时产生线位、路口/丢线状态与差速；调用方负责新鲜度检查。 */
    if (!state || !result || !isfinite(dt_s) || dt_s <= 0.0f) return false;

    const uint8_t active_mask = active_high ? gray_bits : (uint8_t)~gray_bits;
    const bool first_frame = !state->initialized;
    state->initialized = true;
    uint8_t active_count = 0U;
    float weighted_sum = 0.0f;
    for (unsigned i = 0U; i < 8U; ++i) {
        if ((active_mask & (uint8_t)(1U << i)) != 0U) {
            ++active_count;
            weighted_sum += (float)i - 3.5f;
        }
    }

    const bool position_valid = active_count != 0U;
    const float position = position_valid ? weighted_sum / (float)active_count
                                          : state->last_valid_position;
    const float dt_ms = dt_s * 1000.0f;
    if (active_count == 8U) state->all_active_elapsed_ms += dt_ms;
    else state->all_active_elapsed_ms = 0.0f;

    if (first_frame && active_count >= 6U) {
        /* The vehicle may begin with its nose already on the start stripe. */
        state->in_junction = true;
        state->junction_enter_ms = 0.0f;
        state->junction_exit_ms = 0.0f;
    }

    if (active_count == 0U) {
        state->lost_elapsed_ms += dt_ms;
        state->derivative_valid = false;
    } else {
        state->lost_elapsed_ms = 0.0f;
        if (active_count <= 5U) {
            state->last_valid_position = position;
            if (fabsf(position) >= 0.25f) {
                state->last_valid_sign = position > 0.0f ? 1 : -1;
            }
        }
    }

    if (active_count >= 6U) {
        state->junction_exit_ms = 0.0f;
        if (!state->in_junction) {
            state->junction_enter_ms += dt_ms;
            if (state->junction_enter_ms >= LINE_TRACK_JUNCTION_ENTER_MS) {
                state->in_junction = true;
                ++state->result.junction_count;
                state->junction_enter_ms = 0.0f;
            }
        }
    } else if (active_count <= 4U) {
        state->junction_enter_ms = 0.0f;
        if (state->in_junction) {
            state->junction_exit_ms += dt_ms;
            if (state->junction_exit_ms >= LINE_TRACK_JUNCTION_EXIT_MS) {
                state->in_junction = false;
                state->junction_exit_ms = 0.0f;
            }
        } else {
            state->junction_exit_ms = 0.0f;
        }
    } else {
        state->junction_enter_ms = 0.0f;
        /* Five active sensors bridge brief gaps while leaving a junction. */
    }

    int8_t corner_candidate = 0;
    if (active_count >= 3U && active_count <= 5U && !state->in_junction) {
        uint8_t left_count = 0U;
        uint8_t right_count = 0U;
        for (unsigned i = 0U; i < 4U; ++i) {
            if ((active_mask & (uint8_t)(1U << i)) != 0U) ++left_count;
            if ((active_mask & (uint8_t)(1U << (i + 4U))) != 0U) ++right_count;
        }
        if (right_count >= 3U && (active_mask & 0x03U) == 0U) corner_candidate = 1;
        else if (left_count >= 3U && (active_mask & 0xC0U) == 0U) corner_candidate = -1;
    }
    if (corner_candidate != 0 && corner_candidate == state->corner_candidate_dir) {
        state->corner_enter_ms += dt_ms;
    } else {
        state->corner_candidate_dir = corner_candidate;
        state->corner_enter_ms = corner_candidate != 0 ? dt_ms : 0.0f;
    }
    const int8_t corner_dir = (state->corner_candidate_dir != 0 &&
                               state->corner_enter_ms >= 15.0f)
        ? state->corner_candidate_dir : 0;

    float diff_rpm = 0.0f;
    float speed_scale = 1.0f;
    if (active_count == 0U) {
        diff_rpm = state->config.kp_rpm_per_unit * 2.5f * (float)state->last_valid_sign;
        speed_scale = 0.5f;
    } else if (active_count >= 6U) {
        state->derivative_valid = false;
        if (state->config.adaptive) speed_scale = 0.85f;
        /* 路口内灰度无线位信息，仅用陀螺阻尼抓住偏航角速度，延续路口前的航向。 */
        if (imu_valid && isfinite(aligned_gz_dps)) {
            diff_rpm = -line_track_gyro_kd * aligned_gz_dps;
        }
    } else {
        float raw_d_pos = 0.0f;
        if (state->derivative_valid) {
            raw_d_pos = clamp((position - state->previous_position) / dt_s,
                              -LINE_TRACK_MAX_DPOS, LINE_TRACK_MAX_DPOS);
            const float alpha_d = dt_s / (LINE_TRACK_D_FILTER_S + dt_s);
            state->filtered_d_pos += alpha_d * (raw_d_pos - state->filtered_d_pos);
        } else {
            state->filtered_d_pos = 0.0f;
        }
        float d_pos = state->filtered_d_pos;
        float kp_eff = state->config.kp_rpm_per_unit;
        float kd_eff = state->config.kd_rpm_s_per_unit;
        if (state->config.adaptive) {
            const float speed_ratio = clamp(state->config.speed_cms / 30.0f, 0.65f, 1.50f);
            const float norm_err = clamp(fabsf(position) / 3.5f, 0.0f, 1.0f);
            /* 非对称一阶低通：入弯上升约 80 ms，回中下降约 250 ms，抑制离散通道跳变抖动。 */
            const float tau_err = norm_err > state->smooth_abs_err ? 0.080f : 0.250f;
            const float alpha_err = dt_s / (tau_err + dt_s);
            state->smooth_abs_err = clamp(
                state->smooth_abs_err + alpha_err * (norm_err - state->smooth_abs_err),
                0.0f, 1.0f);
            /* 比较连续有效线位，丢线或穿越路口后的首帧不计作左右振荡。 */
            const bool crossed = state->derivative_valid &&
                position * state->previous_position < 0.0f && fabsf(position) >= 0.5f &&
                fabsf(state->previous_position) >= 0.5f;
            if (crossed) {
                state->oscillation_level = clamp(state->oscillation_level + 0.35f, 0.0f, 1.0f);
                state->adaptive_gain = fmaxf(0.75f, state->adaptive_gain - 0.12f);
                state->curve_bias_s = 0.0f;
            } else {
                state->oscillation_level = fmaxf(0.0f,
                    state->oscillation_level - dt_s / 0.40f);
                if (state->derivative_valid && state->oscillation_level < 0.20f &&
                    fabsf(position) >= 0.8f && position * state->previous_position > 0.0f) {
                    state->curve_bias_s = fminf(1.0f, state->curve_bias_s + dt_s);
                } else {
                    state->curve_bias_s = fmaxf(0.0f, state->curve_bias_s - 2.0f * dt_s);
                }
            }
            const bool stable_curve = !crossed && state->oscillation_level < 0.20f &&
                                      state->curve_bias_s >= 0.15f && fabsf(position) >= 0.8f;
            if (stable_curve) {
                state->adaptive_gain = fminf(1.25f, state->adaptive_gain + 0.70f * dt_s);
            } else if (!crossed && state->oscillation_level < 0.20f && fabsf(position) >= 1.2f) {
                state->adaptive_gain = fminf(1.25f,
                    state->adaptive_gain + 0.60f * dt_s);
            } else if (fabsf(position) < 0.5f) {
                if (state->adaptive_gain > 1.0f) {
                    state->adaptive_gain = fmaxf(1.0f,
                        state->adaptive_gain - 0.40f * dt_s);
                } else {
                    state->adaptive_gain = fminf(1.0f,
                        state->adaptive_gain + 0.40f * dt_s);
                }
            }
            kp_eff *= speed_ratio * state->adaptive_gain *
                      (1.0f + 0.25f * state->smooth_abs_err * state->smooth_abs_err);
            kd_eff *= sqrtf(speed_ratio) * (1.0f + 0.50f * state->oscillation_level);
            if (fabsf(position) < 0.25f) d_pos *= 0.5f;
            speed_scale = clamp(1.0f - 0.20f * state->smooth_abs_err, 0.80f, 1.0f);
        }
        diff_rpm = kp_eff * position + kd_eff * d_pos;
        if (imu_valid && isfinite(aligned_gz_dps)) {
            diff_rpm -= line_track_gyro_kd * aligned_gz_dps;
        }
        state->previous_position = position;
        state->derivative_valid = true;
    }

    diff_rpm = clamp(diff_rpm, -state->config.max_diff_rpm, state->config.max_diff_rpm);
    state->result = (LineTrackResult){
        .active_mask = active_mask,
        .active_count = active_count,
        .position = position,
        .diff_rpm = diff_rpm,
        .speed_scale = speed_scale,
        .lost_ms = rounded_ms(state->lost_elapsed_ms),
        .junction_count = state->result.junction_count,
        .corner_dir = corner_dir,
        .position_valid = position_valid,
        .in_junction = state->in_junction,
        .lost_timeout = state->lost_elapsed_ms >= (float)state->config.lost_timeout_ms ||
            state->all_active_elapsed_ms >=
                fminf((float)state->config.lost_timeout_ms, 500.0f),
    };
    *result = state->result;
    return true;
}
