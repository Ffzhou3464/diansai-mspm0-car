#ifdef IMU_CAL_PROTOCOL_TEST
#include "imu660rb_uart_tx_queue.h"
#include <assert.h>
#include <stdio.h>
#include <string.h>
static ImuTxQueue q;
static void drain(char *out) { uint8_t c;unsigned n=0;while(imu_tx_pop(&q,&c)) out[n++]=(char)c;out[n]=0; }
int main(void) {
    char result[512]; uint8_t c;
    assert(imu_tx_enqueue(&q,false,"LOW1\n",5)==0);
    assert(imu_tx_enqueue(&q,false,"LOW2\n",5)==0);
    assert(imu_tx_pop(&q,&c) && c=='L');
    assert(imu_tx_enqueue(&q,true,"ACK\n",4)==0);
    drain(result);assert(!strcmp(result,"OW1\nACK\nLOW2\n"));
    for(unsigned run=0;run<1000;++run) {
        assert(imu_tx_enqueue(&q,false,"telemetry\n",10)==0);
        assert(imu_tx_enqueue(&q,false,"motor\n",6)==0);
        assert(imu_tx_enqueue(&q,false,"log\n",4)==0);
        for (unsigned n = 3; n < IMU_TX_LOW_SLOTS; ++n)
            assert(imu_tx_enqueue(&q,false,"extra\n",6)==0);
        assert(imu_tx_enqueue(&q,false,"drop\n",5)==1);
        assert(imu_tx_enqueue(&q,true,"ACK\n",4)==0);
        drain(result);assert(!strcmp(result,"ACK\ntelemetry\nmotor\nlog\nextra\nextra\nextra\nextra\nextra\n"));
    }
    assert(q.low_dropped==1000);
    for(unsigned n=0;n<IMU_TX_HIGH_SLOTS;++n) assert(imu_tx_enqueue(&q,true,"ACK\n",4)==0);
    assert(imu_tx_enqueue(&q,true,"drop\n",5)==1 && q.high_dropped==1);
    drain(result);
    char big[161];memset(big,'x',sizeof big);big[160]='\n';
    assert(imu_tx_enqueue(&q,false,big,sizeof big)==1);
    assert(!imu_tx_pop(&q,&c));
    puts("TX tests passed: 1000 priority cases, line boundaries, full queues, drop counts, low packet cap");
    return 0;
}
#endif
