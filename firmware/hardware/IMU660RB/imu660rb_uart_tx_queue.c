#include "imu660rb_uart_tx_queue.h"
#include <string.h>
int imu_tx_enqueue(ImuTxQueue *q, bool high, const char *line, size_t n) {
    if (!q || !line || n == 0) return 1;
    /* Low traffic can delay the next response by at most one 160-byte packet
     * plus the hardware FIFO; queued low traffic never precedes queued high. */
    if (n > (high ? IMU_TX_LINE_SIZE : 160U) || line[n-1] != '\n' ||
        (high ? q->high_count == IMU_TX_HIGH_SLOTS : q->low_count == IMU_TX_LOW_SLOTS)) {
        if (high) ++q->high_dropped; else ++q->low_dropped;
        return 1;
    }
    if (high) {
        memcpy(q->high[q->high_head], line, n); q->high_len[q->high_head]=(uint16_t)n;
        q->high_head=(q->high_head+1U)%IMU_TX_HIGH_SLOTS; ++q->high_count;
    } else {
        memcpy(q->low[q->low_head], line, n); q->low_len[q->low_head]=(uint16_t)n;
        q->low_head=(q->low_head+1U)%IMU_TX_LOW_SLOTS; ++q->low_count;
    }
    return 0;
}
bool imu_tx_pop(ImuTxQueue *q, uint8_t *byte) {
    if (!q || !byte) return false;
    if (!q->active) { q->active=q->high_count ? 1U : (q->low_count ? 2U : 0U); q->offset=0; }
    if (q->active==1) {
        *byte=(uint8_t)q->high[q->high_tail][q->offset++];
        if(q->offset==q->high_len[q->high_tail]) { q->high_tail=(q->high_tail+1U)%IMU_TX_HIGH_SLOTS; --q->high_count; q->active=0; }
    } else if(q->active==2) {
        *byte=(uint8_t)q->low[q->low_tail][q->offset++];
        if(q->offset==q->low_len[q->low_tail]) { q->low_tail=(q->low_tail+1U)%IMU_TX_LOW_SLOTS; --q->low_count; q->active=0; }
    } else return false;
    return true;
}
