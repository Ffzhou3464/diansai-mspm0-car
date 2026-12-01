#ifndef GRAYSCALE_H
#define GRAYSCALE_H

#include <stdbool.h>
#include <stdint.h>

/* Call after SYSCFG_DL_init(); poll regularly with a fresh microsecond time.
 * Returns true once per complete scan, storing X1..X8 in bits 0..7.
 * Do not call the legacy blocking function while a scan is active. */
bool grayscale_start(void);
bool grayscale_poll(uint32_t now_us, uint8_t *out_bits);

/* Bit 0..7 correspond to X1..X8. Call after SYSCFG_DL_init().
 * Blocking: at least 50 us settling time per channel. */
uint8_t grayscale_read_all(void);

#endif
