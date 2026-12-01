#ifndef MOTOR_STORE_H
#define MOTOR_STORE_H

#include <stdbool.h>
#include <stdint.h>

#define MOTOR_STORE_FLASH_BASE 0x0001F000U
#define MOTOR_STORE_SECTOR_SIZE 1024U
#define MOTOR_STORE_WORDS 12U
#define MOTOR_MAX_DUTY 1000
#define MOTOR_MAX_TARGET_CRPM UINT16_MAX

/* MCTL v1 的定点单位。提交记录与运行中的浮点 PID 状态独立。 */
typedef struct {
    uint16_t kp_m, ki_m, kd_m;
    uint16_t duty_limit, rpm_limit_crpm;
    uint16_t a_forward, a_reverse, b_forward, b_reverse;
    uint16_t cpr_a, cpr_b, invert_mask;
} MotorStoreValues;

typedef enum {
    MOTOR_STORE_SOURCE_FLASH = 1,
    MOTOR_STORE_SOURCE_EMPTY = 2,
    MOTOR_STORE_SOURCE_CORRUPT = 3,
    MOTOR_STORE_SOURCE_VERSION = 4,
    MOTOR_STORE_SOURCE_READ_ERROR = 5,
} MotorStoreSource;

typedef enum {
    MOTOR_STORE_NO_SAVE = 0,
    MOTOR_STORE_WRITTEN = 1,
    MOTOR_STORE_REUSED = 2,
    MOTOR_STORE_FAILED = 3,
} MotorStoreSaveState;

typedef enum {
    MOTOR_STORE_OK = 0,
    MOTOR_STORE_RANGE = 6,
    MOTOR_STORE_ERASE_ERROR = 11,
    MOTOR_STORE_PROGRAM_ERROR = 12,
    MOTOR_STORE_READ_ERROR = 13,
    MOTOR_STORE_VERIFY_ERROR = 14,
    MOTOR_STORE_VERSION_ERROR = 15,
} MotorStoreError;

typedef struct {
    void *context;
    bool (*read)(void *context, unsigned slot, uint32_t *words, unsigned count);
    bool (*verify)(void *context, unsigned slot, const uint32_t *words, unsigned count);
    bool (*erase)(void *context, unsigned slot);
    bool (*program_word)(void *context, unsigned slot, unsigned offset, const uint32_t words[2]);
} MotorStorePort;

typedef struct {
    MotorStorePort port;
    MotorStoreValues saved;
    uint32_t sequence, last_save_id;
    int slot;  /* -1 表示尚无可读取的有效记录。 */
    MotorStoreSource source;
    MotorStoreSaveState last_save_state;
    unsigned last_error;
} MotorStore;

MotorStorePort MotorStore_Mspm0Port(void);
bool MotorStore_Validate(const MotorStoreValues *values);
void MotorStore_Init(MotorStore *store, MotorStorePort port);
bool MotorStore_Matches(const MotorStore *store, const MotorStoreValues *values);
MotorStoreError MotorStore_Save(MotorStore *store, const MotorStoreValues *values,
                                MotorStoreSaveState *result);

#endif
