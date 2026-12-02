#include "line_track.h"

#include <math.h>

#define LINE_TRACK_JUNCTION_ENTER_MS 30.0f
#define LINE_TRACK_JUNCTION_EXIT_MS 50.0f
#define LINE_TRACK_MAX_DPOS 12.0f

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
        config->lost_timeout_ms > 3000U) {
        return false;
    }
    *state = (LineTrackState){.config = *config,
                              .result = {.speed_scale = 1.0f}};
    return true;
}

bool LineTrack_Update(LineTrackState *state, uint8_t gray_bits, bool active_high, float dt_s,
                      LineTrackResult *result)
{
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

    const bool had_line = state->result.active_count != 0U;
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

    float diff_rpm = 0.0f;
    float speed_scale = 1.0f;
    if (active_count == 0U) {
        diff_rpm = state->config.kp_rpm_per_unit * 2.5f * (float)state->last_valid_sign;
        speed_scale = 0.5f;
    } else if (active_count >= 6U) {
        state->derivative_valid = false;
        if (state->config.adaptive) speed_scale = 0.85f;
    } else {
        float d_pos = 0.0f;
        if (state->derivative_valid && had_line) {
            d_pos = clamp((position - state->previous_position) / dt_s,
                          -LINE_TRACK_MAX_DPOS, LINE_TRACK_MAX_DPOS);
        }
        float kp_eff = state->config.kp_rpm_per_unit;
        if (state->config.adaptive) {
            const float norm_err = clamp(fabsf(position) / 3.5f, 0.0f, 1.0f);
            kp_eff *= 1.0f + 0.8f * norm_err * norm_err;
            if (fabsf(position) < 0.25f) d_pos *= 0.5f;
            speed_scale = 1.0f - 0.40f * norm_err;
        }
        diff_rpm = kp_eff * position + state->config.kd_rpm_s_per_unit * d_pos;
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
        .position_valid = position_valid,
        .in_junction = state->in_junction,
        .lost_timeout = state->lost_elapsed_ms >= (float)state->config.lost_timeout_ms ||
            state->all_active_elapsed_ms >=
                fminf((float)state->config.lost_timeout_ms, 500.0f),
    };
    *result = state->result;
    return true;
}
