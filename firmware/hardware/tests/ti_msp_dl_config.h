#if defined(MOTOR_PROTOCOL_HOST_TEST) || defined(MOTOR_HEADING_HOST_TEST) || \
    defined(MOTOR_DZ_PROBE_HOST_TEST) || defined(MOTOR_STEP_ID_HOST_TEST) || \
    defined(MOTOR_TURN_PROBE_HOST_TEST) || defined(MOTION_HOST_TEST) || \
    defined(ENCODER_HOST_TEST)
#ifndef TEST_TI_MSP_DL_CONFIG_H
#define TEST_TI_MSP_DL_CONFIG_H

#include <stdbool.h>
#include <stdint.h>

#define CPUCLK_FREQ 80000000U

typedef struct GPIO_Regs GPIO_Regs;
typedef struct GPTIMER_Regs GPTIMER_Regs;
typedef enum { DL_TIMER_CC_0 = 0 } DL_TIMER_CC_INDEX;

#endif
#endif
