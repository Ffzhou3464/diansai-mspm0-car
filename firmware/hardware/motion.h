#ifndef MOTION_H
#define MOTION_H

#include "motor.h"
#include "line_track.h"

typedef enum {
    MOTION_MODE_IDLE = 0,
    MOTION_MODE_DISTANCE = 1,
    MOTION_MODE_TURN = 2,
    MOTION_MODE_TRACK = 3,
    MOTION_MODE_WAIT = 4,
    MOTION_MODE_ARC = 5,
} MotionMode;

#define MOTION_SEQUENCE_MAX_STEPS 16U

/* 队列只存静态步骤参数；步骤类型与 MMOT/MSEQ 遥测 mode 数值一致。 */
typedef enum {
    SEQ_STEP_MOVE = MOTION_MODE_DISTANCE,
    SEQ_STEP_TURN = MOTION_MODE_TURN,
    SEQ_STEP_TRACK = MOTION_MODE_TRACK,
    SEQ_STEP_WAIT = MOTION_MODE_WAIT,
    SEQ_STEP_ARC = MOTION_MODE_ARC,
} MotionSeqStepType;

typedef struct {
    /* 各原语共用一个定长记录，仅对应当前 type 的参数参与校验。 */
    MotionSeqStepType type;
    int32_t distance_mm;
    uint32_t speed_cms;
    int32_t delta_cdeg;
    uint32_t max_rpm;
    uint32_t track_speed_cms;
    uint32_t track_kp_c;
    uint32_t track_kd_c;
    uint32_t track_flags;
    uint32_t track_lost_ms;
    uint32_t stop_junctions;
    uint32_t corner_advance_mm;
    uint32_t duration_ms;
    int32_t arc_radius_mm;
    int32_t arc_speed_cms;
} MotionSeqStep;

typedef enum {
    MOTION_SEQ_IDLE = 0,
    MOTION_SEQ_RUNNING = 1,
    MOTION_SEQ_DONE = 2,
    MOTION_SEQ_FAILED = 3,
    MOTION_SEQ_ABORTED = 4,
} MotionSeqState;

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
    MOTION_REASON_LINE_LOST = 7,
    MOTION_REASON_GRAY_UNAVAILABLE = 8,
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

typedef struct {
    /* current_step 空闲为 0，运行和终态从 1 计数，与 MSEQ 一致。 */
    MotionSeqState state;
    MotionFailure reason;
    uint8_t current_step;
    uint8_t total_steps;
    MotionMode step_mode;
} MotionSeqInfo;

typedef struct {
    uint8_t active_mask;
    uint8_t active_count;
    float position;
    float diff_rpm;
    uint32_t lost_ms;
    uint32_t junction_count;
    uint32_t curve_count;
    LineTrackSegment segment;
    bool position_valid;
    bool in_junction;
} MotionTrackInfo;

void Motion_Init(void);
bool Motion_ResetOdometry(float current_yaw_deg, bool yaw_valid);
bool Motion_ReadOdometry(MotionOdometry *odometry);
bool Motion_ReadTask(MotionTaskInfo *task);
bool Motion_ReadTrack(MotionTrackInfo *track);
bool Motion_ReadSeq(MotionSeqInfo *seq_info);

bool Motion_StartMove(int32_t distance_mm, uint32_t max_speed_cms, uint32_t now_us);
bool Motion_StartMoveWithHeading(int32_t distance_mm, uint32_t max_speed_cms,
                                 bool has_target_yaw, int32_t target_yaw_cdeg,
                                 uint32_t now_us);
bool Motion_StartTurn(int32_t delta_cdeg, uint32_t max_rpm, uint32_t now_us,
                      float current_yaw_deg, uint32_t attitude_losses, bool imu_valid);
bool Motion_StartArc(int32_t radius_mm, int32_t delta_cdeg, int32_t speed_cms,
                     uint32_t now_us, float current_yaw_deg,
                     uint32_t attitude_losses, bool imu_valid);
bool Motion_StartTrack(uint32_t speed_cms, uint32_t kp_c, uint32_t kd_c, uint32_t flags,
                       uint32_t lost_ms, uint32_t stop_junctions, uint32_t now_us);
bool Motion_StartTrackEx(uint32_t speed_cms, uint32_t kp_c, uint32_t kd_c, uint32_t flags,
                         uint32_t lost_ms, uint32_t stop_junctions,
                         uint32_t corner_advance_mm, uint32_t now_us);
bool Motion_SeqClear(void);
bool Motion_SeqAddStep(const MotionSeqStep *step);
bool Motion_SeqStart(uint32_t now_us);
void Motion_SetGrayInput(uint8_t gray_bits, uint32_t sample_us, bool available);
void Motion_OnSample(const MotorSpeedSample *sample, float current_yaw_deg, float gz_dps,
                     uint32_t attitude_losses, bool imu_valid,
                     uint8_t gray_bits, bool gray_valid);
void Motion_Check(uint32_t now_us, float current_yaw_deg, uint32_t attitude_losses,
                  bool imu_valid);
bool Motion_IsRunning(void);
void Motion_Abort(MotionFailure reason);

#endif
