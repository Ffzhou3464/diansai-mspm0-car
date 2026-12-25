#include "encoder.h"

#include <math.h>

static int32_t signed_count(uint32_t raw)
{
    if (raw <= INT32_MAX) return (int32_t)raw;
    return -1 - (int32_t)(UINT32_MAX - raw);
}

#ifndef ENCODER_HOST_TEST
/* J_ENC-1..4 的 E2A/E2B/E1A/E1B 依次接地猛星丝印 B02/B03/B18/B06。
 * 走 IO 扩展排针时依次接 J3-9/J3-8/J3-11/J3-5。轮趣模块端按信号名接。 */
const EncoderConfig Encoder_BoardConfig = {
    .e1a = {GPIOB, DL_GPIO_PIN_18, IOMUX_PINCM44},
    .e1b = {GPIOB, DL_GPIO_PIN_6, IOMUX_PINCM23},
    .e2a = {GPIOB, DL_GPIO_PIN_2, IOMUX_PINCM15},
    .e2b = {GPIOB, DL_GPIO_PIN_3, IOMUX_PINCM16},
};

typedef struct {
    uint32_t mask_a;
    uint32_t mask_b;
} PortMasks;

typedef struct {
    PortMasks phase_a;
    PortMasks phase_b;
    bool invert;
    uint8_t previous;
    volatile uint32_t count;
    volatile uint32_t invalid;
    volatile uint32_t last_edge_tick;
    volatile bool has_edge;
} EncoderChannel;

static inline uint32_t read_timer_ticks(void)
{
    return DL_TimerG_getTimerCount(TIMG12);
}

static EncoderChannel motor_1;
static EncoderChannel motor_2;
static PortMasks interrupt_pins;
static bool initialized;

/* 行为旧状态，列为新状态，AB 编码为 (A << 1) | B。 */
static const int8_t transition[4][4] = {
    { 0, -1,  1,  0 },
    { 1,  0,  0, -1 },
    {-1,  0,  0,  1 },
    { 0,  1, -1,  0 },
};

static bool valid_pins(const EncoderGpio *pins, unsigned count)
{
    for (unsigned i = 0; i < count; ++i) {
        EncoderGpio pin = pins[i];
        if ((pin.port != GPIOA && pin.port != GPIOB) || pin.pin == 0U ||
            (pin.pin & (pin.pin - 1U)) != 0U || pin.iomux > IOMUX_PINCM60) {
            return false;
        }
        for (unsigned j = 0; j < i; ++j) {
            if (pin.iomux == pins[j].iomux ||
                (pin.port == pins[j].port && pin.pin == pins[j].pin)) {
                return false;
            }
        }
    }
    return true;
}

static PortMasks masks_for(EncoderGpio pin)
{
    if (pin.port == GPIOA) {
        return (PortMasks){.mask_a = pin.pin};
    }
    return (PortMasks){.mask_b = pin.pin};
}

static void init_input(EncoderGpio pin)
{
    DL_GPIO_disableOutput(pin.port, pin.pin);
    DL_GPIO_initDigitalInputFeatures(pin.iomux, DL_GPIO_INVERSION_DISABLE,
        DL_GPIO_RESISTOR_PULL_UP, DL_GPIO_HYSTERESIS_ENABLE, DL_GPIO_WAKEUP_DISABLE);
    unsigned index = (unsigned)__builtin_ctz(pin.pin);
    /* GPIO 低/高各 16 针，每针用两个极性位，11 表示双边沿。 */
    uint32_t edges = 3U << (2U * (index % 16U));
    if (index < 16U) {
        DL_GPIO_setLowerPinsPolarity(pin.port, edges);
    } else {
        DL_GPIO_setUpperPinsPolarity(pin.port, edges);
    }
}

static bool any_match(PortMasks levels, PortMasks masks)
{
    return ((levels.mask_a & masks.mask_a) | (levels.mask_b & masks.mask_b)) != 0U;
}

static uint8_t read_phase(const EncoderChannel *channel, PortMasks levels)
{
    return (uint8_t)((any_match(levels, channel->phase_a) ? 2U : 0U) |
                     (any_match(levels, channel->phase_b) ? 1U : 0U));
}

static PortMasks read_levels(void)
{
    return (PortMasks){
        .mask_a = DL_GPIO_readPins(GPIOA, interrupt_pins.mask_a),
        .mask_b = DL_GPIO_readPins(GPIOB, interrupt_pins.mask_b),
    };
}

bool Encoder_Init(const EncoderConfig *config)
{
    if (initialized || !config) {
        return false;
    }
    const EncoderGpio pins[] = {config->e1a, config->e1b, config->e2a, config->e2b};
    if (!valid_pins(pins, sizeof pins / sizeof pins[0])) {
        return false;
    }

    uint32_t primask = __get_PRIMASK();
    __disable_irq();
    motor_1.phase_a = masks_for(config->e1a);
    motor_1.phase_b = masks_for(config->e1b);
    motor_1.invert = config->invert_1;
    motor_2.phase_a = masks_for(config->e2a);
    motor_2.phase_b = masks_for(config->e2b);
    motor_2.invert = config->invert_2;
    for (unsigned i = 0; i < sizeof pins / sizeof pins[0]; ++i) {
        PortMasks masks = masks_for(pins[i]);
        interrupt_pins.mask_a |= masks.mask_a;
        interrupt_pins.mask_b |= masks.mask_b;
        init_input(pins[i]);
    }

    DL_GPIO_clearInterruptStatus(GPIOA, interrupt_pins.mask_a);
    DL_GPIO_clearInterruptStatus(GPIOB, interrupt_pins.mask_b);
    DL_GPIO_enableInterrupt(GPIOA, interrupt_pins.mask_a);
    DL_GPIO_enableInterrupt(GPIOB, interrupt_pins.mask_b);
    PortMasks levels = read_levels();
    motor_1.previous = read_phase(&motor_1, levels);
    motor_2.previous = read_phase(&motor_2, levels);
    initialized = true;
    NVIC_EnableIRQ(GPIOA_INT_IRQn); /* GPIOA 与 GPIOB 共用 GROUP1。 */
    __set_PRIMASK(primask);
    return true;
}

static void update_channel(EncoderChannel *channel, PortMasks levels, PortMasks pending)
{
    if (!any_match(pending, channel->phase_a) && !any_match(pending, channel->phase_b)) {
        return;
    }
    uint8_t old = channel->previous;
    uint8_t next = read_phase(channel, levels);
    channel->previous = next;
    if ((old ^ next) == 3U) {
        ++channel->invalid;
        return;
    }
    int32_t step = transition[old][next];
    if (step != 0) {
        channel->count += (uint32_t)(channel->invert ? -step : step);
        channel->last_edge_tick = read_timer_ticks();
        channel->has_edge = true;
    }
}

void GROUP1_IRQHandler(void)
{
    PortMasks pending = {
        .mask_a = DL_GPIO_getEnabledInterruptStatus(GPIOA, interrupt_pins.mask_a),
        .mask_b = DL_GPIO_getEnabledInterruptStatus(GPIOB, interrupt_pins.mask_b),
    };
    /* 只清本次捕获的编码器标志。之后到达的边沿可再次触发中断。 */
    DL_GPIO_clearInterruptStatus(GPIOA, pending.mask_a);
    DL_GPIO_clearInterruptStatus(GPIOB, pending.mask_b);
    PortMasks levels = read_levels();
    update_channel(&motor_1, levels, pending);
    update_channel(&motor_2, levels, pending);
}

void Encoder_SetPolarity(bool invert_1, bool invert_2)
{
    uint32_t primask = __get_PRIMASK();
    __disable_irq();
    if (motor_1.invert != invert_1) {
        motor_1.count = 0U - motor_1.count;
        motor_1.invert = invert_1;
    }
    if (motor_2.invert != invert_2) {
        motor_2.count = 0U - motor_2.count;
        motor_2.invert = invert_2;
    }
    __set_PRIMASK(primask);
}

bool Encoder_GetPolarity(bool *invert_1, bool *invert_2)
{
    if (!invert_1 || !invert_2) return false;
    uint32_t primask = __get_PRIMASK();
    __disable_irq();
    *invert_1 = motor_1.invert;
    *invert_2 = motor_2.invert;
    __set_PRIMASK(primask);
    return true;
}
#endif

int32_t Encoder_CountDelta(int32_t current, int32_t previous)
{
    return signed_count((uint32_t)current - (uint32_t)previous);
}

bool Encoder_GetRpm(int32_t delta, uint32_t elapsed_us, float counts_per_rev, float *rpm)
{
    if (!rpm || elapsed_us == 0U || !isfinite(counts_per_rev) || !(counts_per_rev > 0.0f)) {
        return false;
    }
    *rpm = ((float)delta / counts_per_rev) * (60000000.0f / (float)elapsed_us);
    return true;
}

static const float wheel_mps_per_rpm =
    (float)ENCODER_WHEEL_DIAMETER_MM * (3.14159265358979323846f / 60000.0f);

float Encoder_RpmToMps(float rpm)
{
    return rpm * wheel_mps_per_rpm;
}

float Encoder_MpsToRpm(float mps)
{
    return mps / wheel_mps_per_rpm;
}

static EncoderSnapshot previous_snapshot;
static uint32_t previous_us, filter_time_us;
static float rpm_us_per_count_1, rpm_us_per_count_2;
static bool speed_initialized;

#define MT_MIN_SPAN_US 500.0f
#define MT_MAX_SPAN_US 200000.0f
#define MT_STOP_TIMEOUT_US 100000.0f

typedef struct {
    uint32_t prev_edge_tick;
    bool has_prev_edge;
    float last_rpm;
    float filtered_rpm;
} MtChannelState;

static MtChannelState mt_1, mt_2;

typedef struct {
    EncoderSnapshot snapshot;
    uint32_t edge_tick_1, edge_tick_2;
    bool has_edge_1, has_edge_2;
    uint32_t now_tick;
} EncoderEdgeSnapshot;

#ifdef ENCODER_HOST_TEST
/* 主机用例只替换 GPIO 与计时器快照，计数、测速、低通均走固件实现。 */
static EncoderEdgeSnapshot test_edges;

void Encoder_TestSetEdges(EncoderSnapshot counts, uint32_t edge_1, uint32_t edge_2, uint32_t now)
{
    test_edges = (EncoderEdgeSnapshot){counts, edge_1, edge_2, true, true, now};
}

static bool read_edge_snapshot(EncoderEdgeSnapshot *out)
{
    *out = test_edges;
    return true;
}
#else
static bool read_edge_snapshot(EncoderEdgeSnapshot *out)
{
    if (!initialized || !out) {
        return false;
    }
    uint32_t primask = __get_PRIMASK();
    __disable_irq();
    uint32_t count_1 = motor_1.count;
    uint32_t count_2 = motor_2.count;
    uint32_t invalid_1 = motor_1.invalid;
    uint32_t invalid_2 = motor_2.invalid;
    uint32_t edge_tick_1 = motor_1.last_edge_tick;
    uint32_t edge_tick_2 = motor_2.last_edge_tick;
    bool has_edge_1 = motor_1.has_edge;
    bool has_edge_2 = motor_2.has_edge;
    uint32_t now_tick = read_timer_ticks();
    __set_PRIMASK(primask);
    *out = (EncoderEdgeSnapshot){
        .snapshot = {signed_count(count_1), signed_count(count_2), invalid_1, invalid_2},
        .edge_tick_1 = edge_tick_1,
        .edge_tick_2 = edge_tick_2,
        .has_edge_1 = has_edge_1,
        .has_edge_2 = has_edge_2,
        .now_tick = now_tick,
    };
    return true;
}
#endif

bool Encoder_Read(EncoderSnapshot *snapshot)
{
    EncoderEdgeSnapshot edge;
    if (!snapshot || !read_edge_snapshot(&edge)) return false;
    *snapshot = edge.snapshot;
    return true;
}

static void reset_speed_state(void)
{
    mt_1 = (MtChannelState){0};
    mt_2 = (MtChannelState){0};
}

static float filtered_speed(MtChannelState *mt, float raw_rpm, float rpm_us_per_count,
                            uint32_t elapsed_us, uint32_t cur_edge_tick, bool has_edge,
                            uint32_t now_tick, float alpha)
{
    const float us_per_tick = 1000000.0f / (float)CPUCLK_FREQ;
    if (raw_rpm != 0.0f) {
        float rpm = raw_rpm;
        if (mt->last_rpm * raw_rpm < 0.0f) {
            /* 换向首帧用本窗口的有符号计数，不能跨越反转点测周期。 */
            mt->filtered_rpm = 0.0f;
        } else if (has_edge && mt->has_prev_edge) {
            /* TIMG12 为 32 位降计数器，无符号减法自动处理回绕。 */
            const uint32_t dt_ticks = mt->prev_edge_tick - cur_edge_tick;
            const float dt_us = (float)dt_ticks * us_per_tick;
            if (dt_us >= MT_MIN_SPAN_US && dt_us <= MT_MAX_SPAN_US) {
                rpm = raw_rpm * (float)elapsed_us / dt_us;
            }
        }
        if (has_edge) {
            const float age_us = (float)(cur_edge_tick - now_tick) * us_per_tick;
            if (age_us > 1000.0f && age_us <= MT_MAX_SPAN_US) {
                const float max_rpm = rpm_us_per_count / age_us;
                if (rpm > max_rpm) rpm = max_rpm;
                else if (rpm < -max_rpm) rpm = -max_rpm;
            }
        }
        mt->prev_edge_tick = cur_edge_tick;
        mt->has_prev_edge = has_edge;
        mt->last_rpm = rpm;
    } else {
        const float age_us = (float)(mt->prev_edge_tick - now_tick) * us_per_tick;
        /* 有新边沿但净位移为零，说明正反计数相抵，不能沿用上次速度。 */
        if (!mt->has_prev_edge || !has_edge || cur_edge_tick != mt->prev_edge_tick ||
            age_us >= MT_STOP_TIMEOUT_US) {
            *mt = (MtChannelState){0};
            return 0.0f;
        }
        if (age_us > 1000.0f) {
            const float max_rpm = rpm_us_per_count / age_us;
            if (mt->last_rpm > max_rpm) mt->last_rpm = max_rpm;
            else if (mt->last_rpm < -max_rpm) mt->last_rpm = -max_rpm;
        }
    }
    mt->filtered_rpm += alpha * (mt->last_rpm - mt->filtered_rpm);
    return mt->filtered_rpm;
}

bool Encoder_SpeedInit(const EncoderSpeedConfig *config, uint32_t now_us)
{
    if (!config || !isfinite(config->counts_per_rev_1) || config->counts_per_rev_1 < 1.0f ||
        !isfinite(config->counts_per_rev_2) || config->counts_per_rev_2 < 1.0f ||
        !Encoder_Read(&previous_snapshot)) {
        return false;
    }
    rpm_us_per_count_1 = 60000000.0f / config->counts_per_rev_1;
    rpm_us_per_count_2 = 60000000.0f / config->counts_per_rev_2;
    filter_time_us = config->filter_time_us;
    previous_us = now_us;
    reset_speed_state();
    speed_initialized = true;
    return true;
}

EncoderSpeedStatus Encoder_SpeedUpdate(uint32_t now_us, EncoderSpeedSample *sample)
{
    uint32_t elapsed = now_us - previous_us;
    if (!speed_initialized || !sample || elapsed < ENCODER_SPEED_PERIOD_US) {
        return ENCODER_SPEED_WAIT;
    }

    EncoderEdgeSnapshot edge;
    if (!read_edge_snapshot(&edge)) {
        return ENCODER_SPEED_WAIT;
    }
    const EncoderSnapshot current = edge.snapshot;
    *sample = (EncoderSpeedSample){
        .time_us = now_us,
        .interval_us = elapsed,
        .encoder = current,
        .delta_1 = Encoder_CountDelta(current.count_1, previous_snapshot.count_1),
        .delta_2 = Encoder_CountDelta(current.count_2, previous_snapshot.count_2),
    };
    bool invalid = current.invalid_1 != previous_snapshot.invalid_1 ||
                   current.invalid_2 != previous_snapshot.invalid_2;
    previous_snapshot = current;
    previous_us = now_us;
    if (elapsed > ENCODER_SPEED_MAX_GAP_US || invalid) {
        reset_speed_state();
        return invalid ? ENCODER_SPEED_INVALID_TRANSITION : ENCODER_SPEED_GAP;
    }

    const float inv_elapsed = 1.0f / (float)elapsed;
    sample->rpm_1 = (float)sample->delta_1 * rpm_us_per_count_1 * inv_elapsed;
    sample->rpm_2 = (float)sample->delta_2 * rpm_us_per_count_2 * inv_elapsed;
    if (filter_time_us == 0U) {
        sample->filtered_rpm_1 = sample->rpm_1;
        sample->filtered_rpm_2 = sample->rpm_2;
        return ENCODER_SPEED_READY;
    }

    const float alpha = (float)elapsed / ((float)filter_time_us + (float)elapsed);
    sample->filtered_rpm_1 = filtered_speed(&mt_1, sample->rpm_1, rpm_us_per_count_1,
        elapsed, edge.edge_tick_1, edge.has_edge_1, edge.now_tick, alpha);
    sample->filtered_rpm_2 = filtered_speed(&mt_2, sample->rpm_2, rpm_us_per_count_2,
        elapsed, edge.edge_tick_2, edge.has_edge_2, edge.now_tick, alpha);
    return ENCODER_SPEED_READY;
}
