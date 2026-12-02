#ifndef MOTION_H
#define MOTION_H

#include "motor.h"

typedef enum {
    MOTION_MODE_IDLE = 0,
    MOTION_MODE_DISTANCE = 1,
    MOTION_MODE_TURN = 2,
} MotionMode;

typedef enum {
    MOTION_STATE_IDLE = 0,
    MOTION_STATE_RUNNING = 1,
    MOTION_STATE_DONE = 2,
    MOTION_STATE_FAILED = 3,
    MOTION_STATE_ABORTED = 4,
} MotionTaskState;

typedef enum {
    MOTION_REASON_NONE = 0,
    MOTION_REASON_IMU_UNAVAILABLE = 1,
    MOTION_REASON_TIMEOUT = 2,
    MOTION_REASON_LINK_TIMEOUT = 3,
    MOTION_REASON_ENCODER_FAULT = 4,
    MOTION_REASON_STOPPED = 5,
    MOTION_REASON_MOTOR_FAULT = 6,
} MotionFailure;

typedef struct {
    float x_mm, y_mm;
    float dist_mm, dist_a_mm, dist_b_mm;
    float yaw_deg;
    uint32_t time_us;
    uint32_t revision;
    bool heading_valid;
} MotionOdometry;

typedef struct {
    MotionMode mode;
    MotionTaskState state;
    MotionFailure reason;
    int32_t target;
    int32_t progress;
    int32_t error;
} MotionTaskInfo;

void Motion_Init(void);
bool Motion_ResetOdometry(float current_yaw_deg, bool yaw_valid);
bool Motion_ReadOdometry(MotionOdometry *odometry);
bool Motion_ReadTask(MotionTaskInfo *task);

bool Motion_StartMove(int32_t distance_mm, uint32_t max_speed_cms, uint32_t now_us);
bool Motion_StartTurn(int32_t delta_cdeg, uint32_t max_rpm, uint32_t now_us,
                      float current_yaw_deg, uint32_t attitude_losses, bool imu_valid);
void Motion_OnSample(const MotorSpeedSample *sample, float current_yaw_deg, float gz_dps,
                     uint32_t attitude_losses, bool imu_valid);
void Motion_Check(uint32_t now_us, float current_yaw_deg, uint32_t attitude_losses,
                  bool imu_valid);
bool Motion_IsRunning(void);
void Motion_Abort(MotionFailure reason);

#endif
