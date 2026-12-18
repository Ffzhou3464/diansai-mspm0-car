#include "motor_store.h"

#include <string.h>

#define RECORD_MAGIC 0x4D53544FU
#define RECORD_COMMIT 0x4D434D54U
#define RECORD_FORMAT RECORD_FORMAT_V2
#define RECORD_V1_WORDS 12U
#define RECORD_V1_CRC_WORD 9U
#define RECORD_V1_COMMIT_WORD 10U
#define RECORD_CRC_WORD 11U
#define RECORD_COMMIT_WORD 12U

typedef enum {
    SLOT_EMPTY, SLOT_CORRUPT, SLOT_VERSION, SLOT_READ_ERROR, SLOT_VALID,
} SlotState;

typedef struct {
    SlotState state;
    uint32_t sequence;
    MotorStoreValues values;
} SlotInfo;

static uint32_t pair(uint16_t low, uint16_t high)
{
    return low | ((uint32_t)high << 16);
}

static uint16_t upper(uint32_t word)
{
    return (uint16_t)(word >> 16);
}

static uint32_t record_crc_n(const uint32_t *words, unsigned count)
{
    uint32_t crc = UINT32_MAX;
    for (unsigned i = 0; i < count; ++i) {
        uint32_t value = words[i];
        for (unsigned bit = 0; bit < 32U; ++bit) {
            crc = (crc >> 1) ^ (((crc ^ value) & 1U) ? 0xEDB88320U : 0U);
            value >>= 1;
        }
    }
    return ~crc;
}

bool MotorStore_Validate(const MotorStoreValues *v)
{
    return v && (v->kp_m != 0U || v->ki_m != 0U) &&
           v->kp_m <= 20000U && v->ki_m <= 50000U && v->kd_m <= 1000U &&
           v->duty_limit >= 1U && v->duty_limit <= MOTOR_MAX_DUTY &&
           v->rpm_limit_crpm >= 100U &&
           v->a_forward < v->duty_limit && v->a_reverse < v->duty_limit &&
           v->b_forward < v->duty_limit && v->b_reverse < v->duty_limit &&
           v->cpr_a >= 100U && v->cpr_a <= 10000U &&
           v->cpr_b >= 100U && v->cpr_b <= 10000U &&
           v->invert_mask <= 7U &&
           v->kv_a_m >= MOTOR_STORE_KV_MIN_M && v->kv_a_m <= MOTOR_STORE_KV_MAX_M &&
           v->kv_b_m >= MOTOR_STORE_KV_MIN_M && v->kv_b_m <= MOTOR_STORE_KV_MAX_M;
}

static void encode_values(const MotorStoreValues *v, uint32_t words[7])
{
    words[0] = pair(v->kp_m, v->ki_m);
    words[1] = pair(v->kd_m, v->duty_limit);
    words[2] = pair(v->rpm_limit_crpm, v->a_forward);
    words[3] = pair(v->a_reverse, v->b_forward);
    words[4] = pair(v->b_reverse, v->cpr_a);
    words[5] = pair(v->cpr_b, v->invert_mask);
    words[6] = pair(v->kv_a_m, v->kv_b_m);
}

static MotorStoreValues decode_values(const uint32_t words[7])
{
    return (MotorStoreValues){
        .kp_m = (uint16_t)words[0], .ki_m = upper(words[0]),
        .kd_m = (uint16_t)words[1], .duty_limit = upper(words[1]),
        .rpm_limit_crpm = (uint16_t)words[2], .a_forward = upper(words[2]),
        .a_reverse = (uint16_t)words[3], .b_forward = upper(words[3]),
        .b_reverse = (uint16_t)words[4], .cpr_a = upper(words[4]),
        .cpr_b = (uint16_t)words[5], .invert_mask = upper(words[5]),
        .kv_a_m = (uint16_t)words[6], .kv_b_m = upper(words[6]),
    };
}

static SlotInfo scan_slot(const MotorStorePort *port, unsigned slot)
{
    SlotInfo info = {.state = SLOT_READ_ERROR};
    uint32_t words[MOTOR_STORE_WORDS];
    if (!port->read(port->context, slot, words, MOTOR_STORE_WORDS)) {
        return info;
    }
    bool blank = true;
    for (unsigned i = 0; i < MOTOR_STORE_WORDS; ++i) {
        blank = blank && words[i] == UINT32_MAX;
    }
    if (blank) {
        info.state = SLOT_EMPTY;
        return info;
    }
    const uint32_t format = words[1];
    if (format != RECORD_FORMAT_V1 && format != RECORD_FORMAT_V2) {
        info.state = SLOT_VERSION;
        return info;
    }
    const unsigned count = format == RECORD_FORMAT_V1 ? RECORD_V1_WORDS : MOTOR_STORE_WORDS;
    const unsigned crc_word = format == RECORD_FORMAT_V1 ? RECORD_V1_CRC_WORD : RECORD_CRC_WORD;
    const unsigned commit_word = format == RECORD_FORMAT_V1
        ? RECORD_V1_COMMIT_WORD : RECORD_COMMIT_WORD;
    if (words[0] != RECORD_MAGIC || words[2] == 0U ||
        words[commit_word] != RECORD_COMMIT ||
        words[commit_word + 1U] != ~words[2] ||
        words[crc_word] != record_crc_n(words, crc_word)) {
        info.state = SLOT_CORRUPT;
    } else if (!port->verify(port->context, slot, words, count)) {
        info.state = SLOT_READ_ERROR;
    } else {
        uint32_t body[7] = {0};
        for (unsigned i = 0; i < 6U; ++i) body[i] = words[3U + i];
        body[6] = format == RECORD_FORMAT_V1
            ? pair(MOTOR_STORE_KV_DEFAULT_M, MOTOR_STORE_KV_DEFAULT_M) : words[9];
        info.values = decode_values(body);
        info.sequence = words[2];
        info.state = MotorStore_Validate(&info.values) ? SLOT_VALID : SLOT_CORRUPT;
    }
    return info;
}

static int newest(const SlotInfo slots[2])
{
    if (slots[0].state != SLOT_VALID) {
        return slots[1].state == SLOT_VALID ? 1 : -1;
    }
    uint32_t advance = slots[1].sequence - slots[0].sequence;
    return slots[1].state == SLOT_VALID && advance != 0U && advance < 0x80000000U ? 1 : 0;
}

static void select_record(MotorStore *store, const SlotInfo slots[2])
{
    store->slot = newest(slots);
    store->sequence = 0U;
    if (store->slot >= 0) {
        store->sequence = slots[store->slot].sequence;
        store->saved = slots[store->slot].values;
    }
}

void MotorStore_Init(MotorStore *store, MotorStorePort port)
{
    *store = (MotorStore){.port = port, .slot = -1, .source = MOTOR_STORE_SOURCE_READ_ERROR};
    if (!port.read || !port.verify) {
        return;
    }
    const SlotInfo slots[] = {scan_slot(&port, 0), scan_slot(&port, 1)};
    select_record(store, slots);
    if (store->slot >= 0) {
        store->source = MOTOR_STORE_SOURCE_FLASH;
    } else if (slots[0].state == SLOT_READ_ERROR || slots[1].state == SLOT_READ_ERROR) {
        store->source = MOTOR_STORE_SOURCE_READ_ERROR;
    } else if (slots[0].state == SLOT_VERSION || slots[1].state == SLOT_VERSION) {
        store->source = MOTOR_STORE_SOURCE_VERSION;
    } else if (slots[0].state == SLOT_EMPTY && slots[1].state == SLOT_EMPTY) {
        store->source = MOTOR_STORE_SOURCE_EMPTY;
    } else {
        store->source = MOTOR_STORE_SOURCE_CORRUPT;
    }
}

bool MotorStore_Matches(const MotorStore *store, const MotorStoreValues *values)
{
    if (store->slot < 0 || !MotorStore_Validate(values)) {
        return false;
    }
    uint32_t desired[7], saved[7];
    encode_values(values, desired);
    encode_values(&store->saved, saved);
    return memcmp(desired, saved, sizeof desired) == 0;
}

MotorStoreError MotorStore_Save(MotorStore *store, const MotorStoreValues *values,
                                MotorStoreSaveState *result)
{
    *result = MOTOR_STORE_FAILED;
    if (!MotorStore_Validate(values)) {
        return MOTOR_STORE_RANGE;
    }
    const MotorStorePort *port = &store->port;
    if (!port->read || !port->verify || !port->erase || !port->program_word) {
        return MOTOR_STORE_READ_ERROR;
    }
    const SlotInfo slots[] = {scan_slot(port, 0), scan_slot(port, 1)};
    if (slots[0].state == SLOT_READ_ERROR || slots[1].state == SLOT_READ_ERROR) {
        return MOTOR_STORE_READ_ERROR;
    }
    if (slots[0].state == SLOT_VERSION || slots[1].state == SLOT_VERSION) {
        return MOTOR_STORE_VERSION_ERROR;
    }
    select_record(store, slots);
    if (MotorStore_Matches(store, values)) {
        *result = MOTOR_STORE_REUSED;
        return MOTOR_STORE_OK;
    }

    unsigned target = store->slot == 0 ? 1U : 0U;
    uint32_t sequence = store->sequence + 1U;
    if (sequence == 0U) sequence = 1U;
    uint32_t record[MOTOR_STORE_WORDS] = {RECORD_MAGIC, RECORD_FORMAT, sequence};
    encode_values(values, &record[3]);
    record[10] = 0U; /* 保留字，供后续格式扩展。 */
    record[RECORD_CRC_WORD] = record_crc_n(record, RECORD_CRC_WORD);
    record[RECORD_COMMIT_WORD] = RECORD_COMMIT;
    record[RECORD_COMMIT_WORD + 1U] = ~sequence;

    if (!port->erase(port->context, target)) {
        return MOTOR_STORE_ERASE_ERROR;
    }
    for (unsigned i = 0; i < RECORD_COMMIT_WORD; i += 2U) {
        if (!port->program_word(port->context, target, i, &record[i])) {
            return MOTOR_STORE_PROGRAM_ERROR;
        }
    }
    if (!port->verify(port->context, target, record, RECORD_COMMIT_WORD)) {
        return MOTOR_STORE_VERIFY_ERROR;
    }
    if (!port->program_word(port->context, target, RECORD_COMMIT_WORD, &record[RECORD_COMMIT_WORD])) {
        return MOTOR_STORE_PROGRAM_ERROR;
    }
    uint32_t readback[MOTOR_STORE_WORDS];
    if (!port->read(port->context, target, readback, MOTOR_STORE_WORDS)) {
        return MOTOR_STORE_READ_ERROR;
    }
    if (memcmp(record, readback, sizeof record) != 0 ||
        !port->verify(port->context, target, record, MOTOR_STORE_WORDS)) {
        return MOTOR_STORE_VERIFY_ERROR;
    }
    store->slot = (int)target;
    store->sequence = sequence;
    store->saved = *values;
    *result = MOTOR_STORE_WRITTEN;
    return MOTOR_STORE_OK;
}

#ifndef MOTOR_STORE_HOST_TEST
#include "ti_msp_dl_config.h"
#include "IMU660RB/imu660rb.h"

/* Main Flash 在 CPU Code 区的未纠错读别名（MSPM0G3507 数据手册表 8-5）。
 * 先检查提交标志和 CRC，再用 FlashCTL
 * 回读比较数据和 ECC，避免 CPU 直接读取半写入字时发生不可纠错异常。 */
#define MAIN_FLASH_RAW_ALIAS 0x00400000U

_Static_assert(MOTOR_STORE_SECTOR_SIZE == DL_FLASHCTL_SECTOR_SIZE, "motor flash sector");
_Static_assert(MOTOR_STORE_FLASH_BASE % MOTOR_STORE_SECTOR_SIZE == 0U, "motor flash alignment");
_Static_assert(MOTOR_STORE_FLASH_BASE + 2U * MOTOR_STORE_SECTOR_SIZE == IMU660RB_FLASH_BASE,
               "motor slots must end at IMU storage");
_Static_assert(MOTOR_STORE_WORDS * sizeof(uint32_t) <= MOTOR_STORE_SECTOR_SIZE, "record size");

__attribute__((noinit, location(MOTOR_STORE_FLASH_BASE), retain)) static const uint32_t
    motor_config_flash[2U * MOTOR_STORE_SECTOR_SIZE / sizeof(uint32_t)];

static uint32_t slot_address(unsigned slot)
{
    return (uint32_t)(uintptr_t)motor_config_flash + slot * MOTOR_STORE_SECTOR_SIZE;
}

static bool flash_read(void *context, unsigned slot, uint32_t *words, unsigned count)
{
    (void)context;
    if (slot >= 2U || count > MOTOR_STORE_WORDS) return false;
    const volatile uint32_t *raw = (const volatile uint32_t *)(uintptr_t)(MAIN_FLASH_RAW_ALIAS + slot_address(slot));
    for (unsigned i = 0; i < count; ++i) words[i] = raw[i];
    return true;
}

static bool flash_verify(void *context, unsigned slot, const uint32_t *words, unsigned count)
{
    (void)context;
    if (slot >= 2U || count > MOTOR_STORE_WORDS || (count & 1U) != 0U) return false;
    uint32_t address = slot_address(slot);
    for (unsigned i = 0; i < count; i += 2U) {
        uint32_t primask = __get_PRIMASK();
        __disable_irq();
        DL_FlashCTL_executeClearStatus(FLASHCTL);
        DL_FLASHCTL_COMMAND_STATUS status =
            DL_FlashCTL_readVerifyFromRAM64WithECCGenerated(FLASHCTL, address + 4U * i, &words[i]);
        __set_PRIMASK(primask);
        if (status != DL_FLASHCTL_COMMAND_STATUS_PASSED) return false;
    }
    return true;
}

static bool flash_erase(void *context, unsigned slot)
{
    (void)context;
    if (slot >= 2U) return false;
    uint32_t address = slot_address(slot);
    uint32_t primask = __get_PRIMASK();
    __disable_irq();
    DL_FlashCTL_executeClearStatus(FLASHCTL);
    DL_FlashCTL_unprotectSector(FLASHCTL, address, DL_FLASHCTL_REGION_SELECT_MAIN);
    DL_FLASHCTL_COMMAND_STATUS status =
        DL_FlashCTL_eraseMemoryFromRAM(FLASHCTL, address, DL_FLASHCTL_COMMAND_SIZE_SECTOR);
    __set_PRIMASK(primask);
    return status == DL_FLASHCTL_COMMAND_STATUS_PASSED;
}

static bool flash_program_word(void *context, unsigned slot, unsigned offset, const uint32_t words[2])
{
    (void)context;
    if (slot >= 2U || offset >= MOTOR_STORE_WORDS || (offset & 1U) != 0U) return false;
    uint32_t address = slot_address(slot) + 4U * offset;
    uint32_t primask = __get_PRIMASK();
    __disable_irq();
    DL_FlashCTL_executeClearStatus(FLASHCTL);
    DL_FlashCTL_unprotectSector(FLASHCTL, address, DL_FLASHCTL_REGION_SELECT_MAIN);
    DL_FLASHCTL_COMMAND_STATUS status =
        DL_FlashCTL_programMemoryFromRAM64WithECCGenerated(FLASHCTL, address, words);
    __set_PRIMASK(primask);
    return status == DL_FLASHCTL_COMMAND_STATUS_PASSED;
}

MotorStorePort MotorStore_Mspm0Port(void)
{
    return (MotorStorePort){
        .read = flash_read, .verify = flash_verify, .erase = flash_erase, .program_word = flash_program_word,
    };
}
#endif
