#ifndef LINE_TRACK_H
#define LINE_TRACK_H

#include <stdbool.h>
#include <stdint.h>

typedef struct {
    float kp_rpm_per_unit;
    float kd_rpm_s_per_unit;
    float max_diff_rpm;
    float speed_cms;
    uint32_t lost_timeout_ms;
    bool adaptive;
} LineTrackConfig;

typedef struct {
    uint8_t active_mask;
    uint8_t active_count;
    float position;
    float diff_rpm;
    float speed_scale;
    uint32_t lost_ms;
    uint32_t junction_count;
    bool position_valid;
    bool in_junction;
    bool lost_timeout;
} LineTrackResult;

typedef struct {
    LineTrackConfig config;
    LineTrackResult result;
    float previous_position;
    float last_valid_position;
    float lost_elapsed_ms;
    float junction_enter_ms;
    float junction_exit_ms;
    float all_active_elapsed_ms;
    float adaptive_gain;
    float oscillation_level;
    int8_t last_valid_sign;
    int8_t adaptive_prev_sign;
    bool derivative_valid;
    bool in_junction;
    bool initialized;
} LineTrackState;

bool LineTrack_Init(LineTrackState *state, const LineTrackConfig *config);
bool LineTrack_Update(LineTrackState *state, uint8_t gray_bits, bool active_high, float dt_s,
                      LineTrackResult *result);

#endif
