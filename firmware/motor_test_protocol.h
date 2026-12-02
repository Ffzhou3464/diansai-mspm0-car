#ifndef MOTOR_TEST_PROTOCOL_H
#define MOTOR_TEST_PROTOCOL_H

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>
#include "hardware/motor_store.h"

typedef int (*MotorTestSend)(void *context, const char *line, size_t length);

typedef struct {
    MotorTestSend send;
    void *context;
    MotorStore *store;
    char input[96], last_command[96], last_reply[192];
    size_t length;
    uint32_t last_id;
    bool overflow, invert_a, invert_b;
    float yaw_deg, gz_dps;
    uint32_t attitude_losses;
    bool imu_valid;
} MotorTestProtocol;

/* Foreground only. send copies the whole LF-terminated reply. */
void MotorTest_Init(MotorTestProtocol *p, MotorTestSend send, void *context,
                    bool invert_a, bool invert_b, MotorStore *store);
void MotorTest_ResetInput(MotorTestProtocol *p);
void MotorTest_SetImuState(MotorTestProtocol *p, float yaw_deg, float gz_dps,
                           uint32_t attitude_losses, bool valid);
void MotorTest_Receive(MotorTestProtocol *p, uint8_t byte, uint32_t now_us,
                       bool imu_busy, bool reply_slot);

#endif
