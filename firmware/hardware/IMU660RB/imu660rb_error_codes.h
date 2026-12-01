#ifndef IMU660RB_ERROR_CODES_H
#define IMU660RB_ERROR_CODES_H
/* Public wire codes. Never reuse a published value; append new codes within
 * its subsystem range. Driver ImuResult values remain independently stable. */
typedef enum {
    IMU_E_OK = 0,
    IMU_E_IO = 1001,
    IMU_E_ID = 1002,
    IMU_E_RESET = 1003,
    IMU_E_NOT_READY = 1004,
    IMU_E_SAMPLE_GAP = 1005,
    IMU_E_RANGE = 1006,
    IMU_E_ATTITUDE = 1007,
    IMU_E_STORAGE = 1101,
    IMU_E_NO_CALIBRATION = 1102,
    IMU_E_STORAGE_UNKNOWN = 1103,
    IMU_E_BUSY = 2001,
    IMU_E_ARGUMENT = 2002,
    IMU_E_OLD_ID = 2003,
    IMU_E_BAD_COMMAND = 2004,
    IMU_E_MALFORMED = 2005,
    IMU_E_LINE_TOO_LONG = 2006,
    IMU_E_NOT_ACTIVE = 2007,
    IMU_E_DURATION = 2008,
    IMU_E_MOTOR_RUNNING = 2009,
    IMU_E_MOTION = 3001,
    IMU_E_TIMEOUT = 3002,
    IMU_E_CANCELLED = 3003,
    IMU_E_SAVE_FAILED = 3004,
    IMU_E_TX_HIGH_FULL = 4001,
    IMU_E_TX_LOW_DROPPED = 4002,
    IMU_E_UART_RX_ERROR = 4003,
    IMU_E_UART_RX_FULL = 4004
} ImuErrorCode;
#endif
