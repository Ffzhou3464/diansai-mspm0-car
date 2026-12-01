#ifndef IMU660RB_UART_TX_QUEUE_H
#define IMU660RB_UART_TX_QUEUE_H
#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>
#define IMU_TX_HIGH_SLOTS 8U
/* Allow simultaneous periodic low-priority reports. */
#define IMU_TX_LOW_SLOTS 8U
#define IMU_TX_LINE_SIZE 256U
/* One foreground owner. A packet may contain multiple complete lines; it cannot
 * be interleaved. High priority takes effect at the next packet boundary. */
typedef struct {
    char high[IMU_TX_HIGH_SLOTS][IMU_TX_LINE_SIZE];
    char low[IMU_TX_LOW_SLOTS][IMU_TX_LINE_SIZE];
    uint16_t high_len[IMU_TX_HIGH_SLOTS], low_len[IMU_TX_LOW_SLOTS];
    unsigned high_head, high_tail, high_count, low_head, low_tail, low_count;
    unsigned offset, active; /* 0=none, 1=high, 2=low */
    uint32_t high_dropped, low_dropped;
} ImuTxQueue;
int imu_tx_enqueue(ImuTxQueue *q, bool high, const char *line, size_t length);
bool imu_tx_pop(ImuTxQueue *q, uint8_t *byte);
#endif
