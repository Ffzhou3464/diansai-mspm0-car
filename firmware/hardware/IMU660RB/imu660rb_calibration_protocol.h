#ifndef IMU660RB_CALIBRATION_PROTOCOL_H
#define IMU660RB_CALIBRATION_PROTOCOL_H
#include "imu660rb.h"
#include "imu660rb_error_codes.h"
#include <stddef.h>

/* Single foreground task only. send must copy the entire line before returning;
 * return 0 on acceptance, nonzero on failure. Never transmit from an ISR here. */
typedef int (*ImuCalSend)(void *context, const char *line, size_t length);
typedef struct {
    Imu660rb *imu;
    ImuCalSend send;
    void *context;
    uint32_t last_id, active_id, last_progress_us;
    uint32_t reported_attitude_losses, last_loss_attempt_us;
    bool have_id, active, motor_running;
    char rx[96];
    size_t rx_length;
    bool rx_overflow;
    char last_command[96], last_reply[256];
    int init_result, sample_result;
} ImuCalProtocol;
ImuErrorCode imu_cal_error_from_result(int result);
void imu_cal_protocol_set_init_result(ImuCalProtocol *p, int result);
void imu_cal_protocol_note_sample(ImuCalProtocol *p, int result);
void imu_cal_protocol_init(ImuCalProtocol *p, Imu660rb *imu, ImuCalSend send, void *context);
/* line excludes LF; optional trailing CR accepted. */
int imu_cal_protocol_command(ImuCalProtocol *p, const char *line, size_t length,
                             uint32_t now_us);
/* Call after every imu660rb_poll. Keep the existing driver sampling contract.
 * Retransmission uses STATUS after lost asynchronous progress/result lines. */
/* Feed bytes in the foreground; LF completes a command. Oversized lines are
 * discarded through LF. No allocation, no UART dependency. */
void imu_cal_protocol_receive(ImuCalProtocol *p, const uint8_t *data, size_t length, uint32_t now_us);
void imu_cal_protocol_update(ImuCalProtocol *p, uint32_t now_us);
#endif
