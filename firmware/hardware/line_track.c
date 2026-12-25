#include "line_track.h"

#include <math.h>

#define LINE_TRACK_JUNCTION_ENTER_MS 30.0f
#define LINE_TRACK_JUNCTION_EXIT_MS 50.0f
#define LINE_TRACK_MAX_DPOS 12.0f
#define LINE_TRACK_D_FILTER_S 0.030f
#define LINE_TRACK_POS_FILTER_SMALL_S 0.035f
#define LINE_TRACK_POS_FILTER_LARGE_S 0.003f
#define LINE_TRACK_OSC_CENTER_DWELL_MAX_S 0.15f
#define LINE_TRACK_GZ_WASHOUT_S 0.25f
#define LINE_TRACK_CURVE_TRIM_MAX_RPM 14.0f
#define LINE_TRACK_GYRO_KD_RPM_PER_DPS 0.06f
#define LINE_TRACK_SEG_GZ_TAU_S 0.080f
#define LINE_TRACK_SEG_GZ_ENTER_DPS 18.0f
#define LINE_TRACK_SEG_GZ_EXIT_DPS 10.0f
#define LINE_TRACK_SEG_POS_ENTER 0.85f
#define LINE_TRACK_SEG_POS_EXIT 0.45f
#define LINE_TRACK_SEG_ENTER_MS 80.0f
#define LINE_TRACK_SEG_EXIT_MS 120.0f
#define LINE_TRACK_MAX_DT_S 0.10f
#define LINE_TRACK_OSC_STABLE_MAX 0.20f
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

static void update_segment_state(LineTrackState *state, uint8_t active_count,
                                 float control_pos, bool have_imu, float dt_ms)
{
    const bool online = (active_count >= 1U && active_count <= 5U);
    int8_t imu_enter = 0;
    if (have_imu && fabsf(state->seg_gz_dps) >= LINE_TRACK_SEG_GZ_ENTER_DPS) {
        const int8_t gz_dir = (state->seg_gz_dps > 0.0f) ? 1 : -1;
        if (!online || control_pos * (float)gz_dir >= -0.35f) {
            imu_enter = gz_dir;
        }
    }
    int8_t gray_enter = 0;
    if (online && state->oscillation_level < LINE_TRACK_OSC_STABLE_MAX &&
        fabsf(control_pos) >= LINE_TRACK_SEG_POS_ENTER) {
        gray_enter = (control_pos > 0.0f) ? 1 : -1;
    }
    const int8_t enter_dir = (imu_enter != 0) ? imu_enter : gray_enter;
    LineTrackSegment desired = LINE_TRACK_SEG_STRAIGHT;
    if (state->segment == LINE_TRACK_SEG_STRAIGHT) {
        if (enter_dir < 0) desired = LINE_TRACK_SEG_CURVE_LEFT;
        else if (enter_dir > 0) desired = LINE_TRACK_SEG_CURVE_RIGHT;
    } else {
        const int8_t cur_dir = (state->segment == LINE_TRACK_SEG_CURVE_RIGHT) ? 1 : -1;
        if (enter_dir == -cur_dir) {
            desired = (enter_dir < 0) ? LINE_TRACK_SEG_CURVE_LEFT : LINE_TRACK_SEG_CURVE_RIGHT;
        } else {
            const bool imu_hold = have_imu &&
                (state->seg_gz_dps * (float)cur_dir >= LINE_TRACK_SEG_GZ_EXIT_DPS);
            const bool gray_hold = online &&
                (control_pos * (float)cur_dir >= LINE_TRACK_SEG_POS_EXIT);
            const bool hold_gap_or_junc = !online &&
                (!have_imu || fabsf(state->seg_gz_dps) >= LINE_TRACK_SEG_GZ_EXIT_DPS);
            desired = (imu_hold || gray_hold || hold_gap_or_junc)
                ? state->segment : LINE_TRACK_SEG_STRAIGHT;
        }
    }
    if (desired == state->segment) {
        state->seg_candidate = state->segment;
        state->seg_hold_ms = 0.0f;
        return;
    }
    if (desired == state->seg_candidate) {
        state->seg_hold_ms += dt_ms;
    } else {
        state->seg_candidate = desired;
        state->seg_hold_ms = dt_ms;
    }
    const float need_ms = (desired == LINE_TRACK_SEG_STRAIGHT)
        ? LINE_TRACK_SEG_EXIT_MS : LINE_TRACK_SEG_ENTER_MS;
    if (state->seg_hold_ms >= need_ms) {
        state->segment = desired;
        state->seg_hold_ms = 0.0f;
        if (desired != LINE_TRACK_SEG_STRAIGHT) {
            ++state->result.curve_count;
        }
    }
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
    dt_s = fminf(dt_s, LINE_TRACK_MAX_DT_S);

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
    float position = state->last_valid_position;
    if (position_valid) {
        position = weighted_sum / (float)active_count;
        if (state->config.adaptive && state->derivative_valid &&
            active_count >= 2U && active_count <= 5U) {
            float best_pos = position;
            float best_dist = 100.0f;
            uint8_t best_len = 0U;
            unsigned cluster_count = 0U;
            unsigned idx = 0U;
            while (idx < 8U) {
                if ((active_mask & (uint8_t)(1U << idx)) == 0U) {
                    ++idx;
                    continue;
                }
                unsigned start = idx;
                float c_sum = 0.0f;
                while (idx < 8U && (active_mask & (uint8_t)(1U << idx)) != 0U) {
                    c_sum += (float)idx - 3.5f;
                    ++idx;
                }
                const uint8_t c_len = (uint8_t)(idx - start);
                const float c_pos = c_sum / (float)c_len;
                const float c_dist = fabsf(c_pos - state->filtered_position);
                ++cluster_count;
                if (c_dist < best_dist - 0.01f ||
                    (fabsf(c_dist - best_dist) <= 0.01f && c_len > best_len)) {
                    best_dist = c_dist;
                    best_len = c_len;
                    best_pos = c_pos;
                }
            }
            if (cluster_count >= 2U) {
                position = best_pos;
            }
        }
    }
    const float dt_ms = dt_s * 1000.0f;
    const bool have_imu = imu_valid && isfinite(aligned_gz_dps);
    if (have_imu) {
        const float alpha_seg_gz = dt_s / (LINE_TRACK_SEG_GZ_TAU_S + dt_s);
        state->seg_gz_dps += alpha_seg_gz * (aligned_gz_dps - state->seg_gz_dps);
    } else {
        state->seg_gz_dps = 0.0f;
    }
    if (active_count == 8U) state->all_active_elapsed_ms += dt_ms;
    else state->all_active_elapsed_ms = 0.0f;

    if (first_frame && active_count >= 6U) {
        /* The vehicle may begin with its nose already on the start stripe. */
        state->in_junction = true;
        state->junction_enter_ms = 0.0f;
        state->junction_exit_ms = 0.0f;
    }

    const int8_t prev_valid_sign = state->last_valid_sign;
    if (active_count == 0U) {
        state->lost_elapsed_ms += dt_ms;
        state->derivative_valid = false;
        state->center_dwell_s = 0.0f;
        state->smooth_gz_dps = 0.0f;
        state->curve_trim_rpm = 0.0f;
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
        update_segment_state(state, active_count, state->last_valid_position, have_imu, dt_ms);
        diff_rpm = state->config.kp_rpm_per_unit * 2.5f * (float)state->last_valid_sign;
        if (have_imu) {
            diff_rpm -= line_track_gyro_kd * aligned_gz_dps;
        }
        speed_scale = 0.5f;
    } else if (active_count >= 6U) {
        update_segment_state(state, active_count, state->last_valid_position, have_imu, dt_ms);
        state->derivative_valid = false;
        state->center_dwell_s = 0.0f;
        state->smooth_gz_dps = 0.0f;
        state->curve_trim_rpm = 0.0f;
        if (state->config.adaptive) speed_scale = 0.85f;
        /* 路口内灰度无线位信息，仅用陀螺阻尼抓住偏航角速度，延续路口前的航向。 */
        if (have_imu) {
            diff_rpm = -line_track_gyro_kd * aligned_gz_dps;
        }
    } else {
        const float prev_filtered_pos = state->filtered_position;
        float control_pos = position;
        if (state->config.adaptive) {
            if (!state->derivative_valid) {
                state->filtered_position = position;
            } else {
                const float pos_delta = fabsf(position - state->filtered_position);
                /* 相邻量化跳变 (<=0.6) 用 35ms 低通抑抖；大幅入弯 (>=1.5) 切至 3ms 保持响应。 */
                const float blend = clamp((pos_delta - 0.6f) / 0.9f, 0.0f, 1.0f);
                const float tau_pos = LINE_TRACK_POS_FILTER_SMALL_S -
                    (LINE_TRACK_POS_FILTER_SMALL_S - LINE_TRACK_POS_FILTER_LARGE_S) * blend;
                const float alpha_pos = dt_s / (tau_pos + dt_s);
                state->filtered_position += alpha_pos * (position - state->filtered_position);
            }
            control_pos = state->filtered_position;
        } else {
            state->filtered_position = position;
        }
        float raw_d_pos = 0.0f;
        if (state->derivative_valid) {
            const float d_curr = state->config.adaptive ? state->filtered_position : position;
            const float d_prev = state->config.adaptive ? prev_filtered_pos : state->previous_position;
            raw_d_pos = clamp((d_curr - d_prev) / dt_s,
                              -LINE_TRACK_MAX_DPOS, LINE_TRACK_MAX_DPOS);
            const float alpha_d = dt_s / (LINE_TRACK_D_FILTER_S + dt_s);
            state->filtered_d_pos += alpha_d * (raw_d_pos - state->filtered_d_pos);
        } else {
            state->filtered_d_pos = 0.0f;
        }
        float d_pos = state->filtered_d_pos;
        float kp_eff = state->config.kp_rpm_per_unit;
        float kd_eff = state->config.kd_rpm_s_per_unit;
        float gyro_kd_eff = line_track_gyro_kd;
        float gz_for_damping = aligned_gz_dps;
        if (state->config.adaptive) {
            const float speed_ratio = clamp(state->config.speed_cms / 30.0f, 0.65f, 1.50f);
            const float norm_err = clamp(fabsf(position) / 3.5f, 0.0f, 1.0f);
            /* 比较连续有效线位，丢线或穿越路口后的首帧不计作左右振荡。 */
            const int8_t cur_sign = position > 0.0f ? 1 : (position < 0.0f ? -1 : 0);
            const bool crossed = state->derivative_valid && fabsf(position) >= 0.5f &&
                prev_valid_sign != 0 && cur_sign != 0 && cur_sign != prev_valid_sign &&
                state->center_dwell_s <= LINE_TRACK_OSC_CENTER_DWELL_MAX_S;
            if (fabsf(position) >= 0.5f) {
                state->center_dwell_s = 0.0f;
            } else {
                state->center_dwell_s = fminf(1.0f, state->center_dwell_s + dt_s);
            }
            if (crossed) {
                state->oscillation_level = clamp(state->oscillation_level + 0.35f, 0.0f, 1.0f);
                state->adaptive_gain = fmaxf(0.75f, state->adaptive_gain - 0.12f);
                state->curve_bias_s = 0.0f;
            } else {
                state->oscillation_level = fmaxf(0.0f,
                    state->oscillation_level - dt_s / 0.40f);
                if (state->derivative_valid && state->oscillation_level < LINE_TRACK_OSC_STABLE_MAX &&
                    fabsf(position) >= 0.8f && position * state->previous_position > 0.0f) {
                    state->curve_bias_s = fminf(1.0f, state->curve_bias_s + dt_s);
                } else {
                    state->curve_bias_s = fmaxf(0.0f, state->curve_bias_s - 2.0f * dt_s);
                }
            }
            update_segment_state(state, active_count, control_pos, have_imu, dt_ms);
            const bool imu_in_curve = have_imu && state->segment != LINE_TRACK_SEG_STRAIGHT;
            float eff_err = norm_err;
            if (imu_in_curve) {
                const float gz_err = clamp((fabsf(state->seg_gz_dps) - 12.0f) / 48.0f, 0.0f, 1.0f);
                if (gz_err > eff_err) eff_err = gz_err;
            }
            /* 非对称一阶低通：入弯上升约 80 ms，回中下降约 250 ms，抑制离散通道跳变抖动。 */
            const float tau_err = eff_err > state->smooth_abs_err ? 0.080f : 0.250f;
            const float alpha_err = dt_s / (tau_err + dt_s);
            state->smooth_abs_err = clamp(
                state->smooth_abs_err + alpha_err * (eff_err - state->smooth_abs_err),
                0.0f, 1.0f);
            const bool stable_curve = !crossed && state->oscillation_level < LINE_TRACK_OSC_STABLE_MAX &&
                ((state->curve_bias_s >= 0.15f && fabsf(position) >= 0.8f) || imu_in_curve);
            if (stable_curve) {
                state->adaptive_gain = fminf(1.25f, state->adaptive_gain + 0.70f * dt_s);
            } else if (!crossed && state->oscillation_level < LINE_TRACK_OSC_STABLE_MAX && fabsf(position) >= 1.2f) {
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
            gyro_kd_eff = line_track_gyro_kd * (1.0f + 0.80f * state->oscillation_level);
            if (fabsf(position) < 0.25f) d_pos *= 0.5f;
            speed_scale = clamp(1.0f - 0.20f * state->smooth_abs_err, 0.80f, 1.0f);
            const float trim_limit = fminf(state->config.max_diff_rpm * 0.28f,
                                           LINE_TRACK_CURVE_TRIM_MAX_RPM);
            if (!state->derivative_valid || state->oscillation_level >= LINE_TRACK_OSC_STABLE_MAX) {
                state->curve_trim_rpm *= fmaxf(0.0f, 1.0f - dt_s / 0.12f);
            } else if (fabsf(control_pos) >= 0.35f) {
                if (control_pos * state->curve_trim_rpm < 0.0f) {
                    state->curve_trim_rpm *= fmaxf(0.0f, 1.0f - dt_s / 0.08f);
                }
                const float ki_curve = 0.45f * state->config.kp_rpm_per_unit * speed_ratio;
                state->curve_trim_rpm = clamp(
                    state->curve_trim_rpm + ki_curve * control_pos * dt_s,
                    -trim_limit, trim_limit);
            } else {
                state->curve_trim_rpm *= fmaxf(0.0f, 1.0f - dt_s / 0.35f);
            }
            if (imu_valid && isfinite(aligned_gz_dps)) {
                if (!state->derivative_valid || state->oscillation_level >= LINE_TRACK_OSC_STABLE_MAX) {
                    state->smooth_gz_dps = 0.0f;
                } else {
                    const float alpha_gz = dt_s / (LINE_TRACK_GZ_WASHOUT_S + dt_s);
                    state->smooth_gz_dps += alpha_gz * (aligned_gz_dps - state->smooth_gz_dps);
                }
                if (stable_curve) {
                    gz_for_damping = aligned_gz_dps - 0.65f * state->smooth_gz_dps;
                }
            } else {
                state->smooth_gz_dps = 0.0f;
            }
        } else {
            update_segment_state(state, active_count, control_pos, have_imu, dt_ms);
        }
        diff_rpm = kp_eff * control_pos + kd_eff * d_pos +
                   (state->config.adaptive ? state->curve_trim_rpm : 0.0f);
        if (imu_valid && isfinite(aligned_gz_dps)) {
            diff_rpm -= gyro_kd_eff * gz_for_damping;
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
        .curve_count = state->result.curve_count,
        .segment = state->segment,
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
