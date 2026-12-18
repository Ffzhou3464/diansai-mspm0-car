#ifdef MOTOR_STORE_HOST_TEST
#include "../motor_store.h"

#include <assert.h>
#include <stdio.h>
#include <string.h>

typedef struct {
    uint32_t words[2][MOTOR_STORE_WORDS];
    unsigned erases, programs;
    unsigned cut_at_program;
    bool fail_erase, fail_body_verify, fail_post_commit_read, fail_ecc;
} TestFlash;

static bool read_words(void *context, unsigned slot, uint32_t *out, unsigned count)
{
    TestFlash *flash = context;
    if (flash->fail_post_commit_read && flash->programs == 7U) return false;
    memcpy(out, flash->words[slot], count * sizeof(uint32_t));
    return true;
}

static bool verify_words(void *context, unsigned slot, const uint32_t *words, unsigned count)
{
    TestFlash *flash = context;
    if (flash->fail_ecc || (flash->fail_body_verify && count == 12U)) return false;
    return memcmp(flash->words[slot], words, count * sizeof(uint32_t)) == 0;
}

static bool erase_slot(void *context, unsigned slot)
{
    TestFlash *flash = context;
    ++flash->erases;
    if (flash->fail_erase) return false;
    memset(flash->words[slot], 0xFF, sizeof flash->words[slot]);
    return true;
}

static bool program_word(void *context, unsigned slot, unsigned offset, const uint32_t words[2])
{
    TestFlash *flash = context;
    assert(slot < 2 && offset % 2U == 0U && offset + 1U < MOTOR_STORE_WORDS);
    assert(flash->words[slot][offset] == UINT32_MAX && flash->words[slot][offset + 1U] == UINT32_MAX);
    flash->words[slot][offset] = words[0];
    if (++flash->programs == flash->cut_at_program) return false;
    flash->words[slot][offset + 1U] = words[1];
    return true;
}

static MotorStorePort port(TestFlash *flash)
{
    return (MotorStorePort){
        .context = flash, .read = read_words, .verify = verify_words,
        .erase = erase_slot, .program_word = program_word,
    };
}

static const MotorStoreValues initial = {
    .kp_m = 2000, .ki_m = 6000, .kd_m = 0, .duty_limit = 200, .rpm_limit_crpm = 20000,
    .a_forward = 45, .a_reverse = 48, .b_forward = 52, .b_reverse = 55,
    .cpr_a = 1768, .cpr_b = 1771, .invert_mask = 2,
    .kv_a_m = 2800, .kv_b_m = 2800,
};

static void refresh_crc(uint32_t words[MOTOR_STORE_WORDS])
{
    uint32_t crc = UINT32_MAX;
    for (unsigned byte = 0; byte < 44U; ++byte) {
        crc ^= (uint8_t)(words[byte / 4] >> (8U * (byte % 4U)));
        for (unsigned bit = 0; bit < 8U; ++bit) {
            crc = (crc & 1U) ? (crc >> 1) ^ 0xEDB88320U : crc >> 1;
        }
    }
    words[11] = ~crc;
}

static uint32_t v1_crc(const uint32_t words[MOTOR_STORE_WORDS])
{
    uint32_t crc = UINT32_MAX;
    for (unsigned byte = 0; byte < 36U; ++byte) {
        crc ^= (uint8_t)(words[byte / 4] >> (8U * (byte % 4U)));
        for (unsigned bit = 0; bit < 8U; ++bit) {
            crc = (crc & 1U) ? (crc >> 1) ^ 0xEDB88320U : crc >> 1;
        }
    }
    return ~crc;
}

static void write_v1_record(uint32_t words[MOTOR_STORE_WORDS], uint32_t sequence)
{
    memset(words, 0xFF, MOTOR_STORE_WORDS * sizeof(uint32_t));
    words[0] = 0x4D53544FU;
    words[1] = RECORD_FORMAT_V1;
    words[2] = sequence;
    words[3] = 0x177007D0U; /* kp 2000 / ki 6000 */
    words[4] = 0x00C80000U; /* kd 0 / duty 200 */
    words[5] = 0x002D4E20U; /* rpm 20000 / a_forward 45 */
    words[6] = 0x00340030U; /* a_reverse 48 / b_forward 52 */
    words[7] = 0x06E80037U; /* b_reverse 55 / cpr_a 1768 */
    words[8] = 0x000206EBU; /* cpr_b 1771 / invert 2 */
    words[9] = v1_crc(words);
    words[10] = 0x4D434D54U;
    words[11] = ~sequence;
}

int main(void)
{
    TestFlash flash = {0};
    memset(flash.words, 0xFF, sizeof flash.words);
    MotorStore store;
    MotorStoreSaveState state;
    MotorStore_Init(&store, port(&flash));
    assert(store.source == MOTOR_STORE_SOURCE_EMPTY && !MotorStore_Matches(&store, &initial));

    MotorStoreValues invalid = initial;
    invalid.a_reverse = initial.duty_limit;
    assert(MotorStore_Save(&store, &invalid, &state) == MOTOR_STORE_RANGE && flash.erases == 0U);
    MotorStoreValues all_inversions = initial;
    all_inversions.invert_mask = 7U;
    assert(MotorStore_Validate(&all_inversions));
    invalid = all_inversions;
    invalid.invert_mask = 8U;
    assert(!MotorStore_Validate(&invalid));
    assert(MotorStore_Save(&store, &invalid, &state) == MOTOR_STORE_RANGE && flash.erases == 0U);
    invalid = initial;
    invalid.kv_a_m = MOTOR_STORE_KV_MIN_M - 1U;
    assert(!MotorStore_Validate(&invalid));
    invalid = initial;
    invalid.kv_b_m = MOTOR_STORE_KV_MAX_M + 1U;
    assert(!MotorStore_Validate(&invalid));
    assert(MotorStore_Save(&store, &invalid, &state) == MOTOR_STORE_RANGE && flash.erases == 0U);
    assert(MotorStore_Save(&store, &initial, &state) == MOTOR_STORE_OK && state == MOTOR_STORE_WRITTEN);
    assert(store.source == MOTOR_STORE_SOURCE_EMPTY && store.sequence == 1U && store.slot == 0);
    assert(flash.erases == 1U && flash.programs == 7U);
    assert(MotorStore_Save(&store, &initial, &state) == MOTOR_STORE_OK && state == MOTOR_STORE_REUSED);
    assert(flash.erases == 1U && flash.programs == 7U);
    MotorStore_Init(&store, port(&flash));
    assert(store.source == MOTOR_STORE_SOURCE_FLASH && MotorStore_Matches(&store, &initial));

    TestFlash baseline = flash;
    MotorStoreValues updated = initial;
    updated.kd_m = 12;
    updated.cpr_b = 1768;
    updated.invert_mask = 1;
    for (unsigned cut = 1; cut <= 7; ++cut) {
        flash = baseline;
        flash.programs = 0;
        flash.cut_at_program = cut;
        MotorStore_Init(&store, port(&flash));
        assert(MotorStore_Save(&store, &updated, &state) == MOTOR_STORE_PROGRAM_ERROR);
        assert(state == MOTOR_STORE_FAILED);
        MotorStore_Init(&store, port(&flash));
        assert(store.slot == 0 && store.sequence == 1U && MotorStore_Matches(&store, &initial));
    }

    flash = baseline;
    flash.fail_erase = true;
    MotorStore_Init(&store, port(&flash));
    assert(MotorStore_Save(&store, &updated, &state) == MOTOR_STORE_ERASE_ERROR && store.sequence == 1);
    flash.fail_erase = false;
    flash.fail_body_verify = true;
    assert(MotorStore_Save(&store, &updated, &state) == MOTOR_STORE_VERIFY_ERROR);
    MotorStore_Init(&store, port(&flash));
    assert(MotorStore_Matches(&store, &initial));

    flash = baseline;
    flash.programs = 0;
    flash.fail_post_commit_read = true;
    MotorStore_Init(&store, port(&flash));
    assert(MotorStore_Save(&store, &updated, &state) == MOTOR_STORE_READ_ERROR && store.sequence == 1U);
    flash.fail_post_commit_read = false;
    MotorStore_Init(&store, port(&flash));
    assert(store.slot == 1 && store.sequence == 2U && MotorStore_Matches(&store, &updated));
    assert(MotorStore_Save(&store, &updated, &state) == MOTOR_STORE_OK && state == MOTOR_STORE_REUSED);
    flash.words[1][4] ^= 1U;
    MotorStore_Init(&store, port(&flash));
    assert(store.sequence == 1U && MotorStore_Matches(&store, &initial));
    flash.words[0][4] ^= 1U;
    MotorStore_Init(&store, port(&flash));
    assert(store.source == MOTOR_STORE_SOURCE_CORRUPT && store.slot == -1);

    flash = baseline;
    flash.fail_ecc = true;
    MotorStore_Init(&store, port(&flash));
    assert(store.source == MOTOR_STORE_SOURCE_READ_ERROR && store.slot == -1);
    assert(MotorStore_Save(&store, &initial, &state) == MOTOR_STORE_READ_ERROR && flash.erases == 1U);
    flash.fail_ecc = false;
    flash.words[0][1] ^= 3U;
    refresh_crc(flash.words[0]);
    MotorStore_Init(&store, port(&flash));
    assert(store.source == MOTOR_STORE_SOURCE_VERSION && store.slot == -1);
    assert(MotorStore_Save(&store, &initial, &state) == MOTOR_STORE_VERSION_ERROR && flash.erases == 1U);

    /* v1 记录平滑迁移：旧 12-word 记录读为有效并回填默认 Kv，下一次保存到另一槽位升级 v2。 */
    flash = (TestFlash){0};
    memset(flash.words, 0xFF, sizeof flash.words);
    write_v1_record(flash.words[0], 5U);
    MotorStore_Init(&store, port(&flash));
    assert(store.source == MOTOR_STORE_SOURCE_FLASH && store.slot == 0 && store.sequence == 5U);
    assert(store.saved.kv_a_m == MOTOR_STORE_KV_DEFAULT_M &&
           store.saved.kv_b_m == MOTOR_STORE_KV_DEFAULT_M);
    assert(MotorStore_Matches(&store, &initial));
    MotorStoreValues migrated = initial;
    migrated.kv_a_m = 4000U;
    migrated.kv_b_m = 5200U;
    assert(MotorStore_Save(&store, &migrated, &state) == MOTOR_STORE_OK && state == MOTOR_STORE_WRITTEN);
    assert(store.slot == 1 && flash.words[1][1] == RECORD_FORMAT_V2 && flash.words[1][10] == 0U);
    MotorStore_Init(&store, port(&flash));
    assert(store.slot == 1 && MotorStore_Matches(&store, &migrated));

    /* 未知版本继续拒绝覆盖。 */
    flash = (TestFlash){0};
    memset(flash.words, 0xFF, sizeof flash.words);
    write_v1_record(flash.words[0], 5U);
    flash.words[0][1] = (14U * 4U << 16) | 3U;
    MotorStore_Init(&store, port(&flash));
    assert(store.source == MOTOR_STORE_SOURCE_VERSION && store.slot == -1);
    assert(MotorStore_Save(&store, &initial, &state) == MOTOR_STORE_VERSION_ERROR && flash.erases == 0U);

    flash = baseline;
    flash.words[0][2] = UINT32_MAX;
    flash.words[0][13] = 0U;
    refresh_crc(flash.words[0]);
    MotorStore_Init(&store, port(&flash));
    assert(store.sequence == UINT32_MAX);
    assert(MotorStore_Save(&store, &updated, &state) == MOTOR_STORE_OK && store.sequence == 1U);
    MotorStore_Init(&store, port(&flash));
    assert(store.slot == 1 && MotorStore_Matches(&store, &updated));
    puts("Motor storage tests passed: defaults, validation, wear avoidance, seven torn 64-bit writes, v1 migration, erase/read/verify faults, rollback, version and wrap");
    return 0;
}
#endif
