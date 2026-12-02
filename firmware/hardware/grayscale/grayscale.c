#include "grayscale.h"
#include "ti_msp_dl_config.h"

static uint8_t scan_channel, scan_bits;
static uint32_t settled_from;
static enum { SCAN_IDLE, SCAN_MARK_TIME, SCAN_WAIT } scan_state;

static void select_channel(uint32_t channel)
{
    const uint32_t all_pins = GRAY_GPIO_AD0_PIN | GRAY_GPIO_AD1_PIN | GRAY_GPIO_AD2_PIN;
    uint32_t pins = 0;
    if ((channel & 1U) != 0U) pins |= GRAY_GPIO_AD0_PIN;
    if ((channel & 2U) != 0U) pins |= GRAY_GPIO_AD1_PIN;
    if ((channel & 4U) != 0U) pins |= GRAY_GPIO_AD2_PIN;
    DL_GPIO_clearPins(GRAY_GPIO_PORT, all_pins ^ pins);
    DL_GPIO_setPins(GRAY_GPIO_PORT, pins);
}

bool grayscale_start(void)
{
    if (scan_state != SCAN_IDLE) return false;
    scan_channel = 0;
    scan_bits = 0;
    select_channel(scan_channel);
    scan_state = SCAN_MARK_TIME;
    return true;
}

bool grayscale_poll(uint32_t now_us, uint8_t *out_bits)
{
    if (scan_state == SCAN_IDLE) return false;
    /* Mark on the next call so the time is sampled after the GPIO writes. */
    if (scan_state == SCAN_MARK_TIME) {
        settled_from = now_us;
        scan_state = SCAN_WAIT;
        return false;
    }
    if ((uint32_t)(now_us - settled_from) < 50U) return false;
    if (DL_GPIO_readPins(GRAY_GPIO_PORT, GRAY_GPIO_OUT_PIN) != 0U)
        scan_bits |= (uint8_t)(1U << scan_channel);
    if (++scan_channel == 8U) {
        if (out_bits) *out_bits = scan_bits;
        scan_state = SCAN_IDLE;
        return true;
    }
    select_channel(scan_channel);
    scan_state = SCAN_MARK_TIME;
    return false;
}

uint8_t grayscale_read_all(void)
{
    uint8_t result = 0;
    for (uint32_t channel = 0; channel < 8U; ++channel) {
        select_channel(channel);
        delay_cycles(CPUCLK_FREQ / 20000U);
        if (DL_GPIO_readPins(GRAY_GPIO_PORT, GRAY_GPIO_OUT_PIN) != 0U)
            result |= (uint8_t)(1U << channel);
    }
    return result;
}
