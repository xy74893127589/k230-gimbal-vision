#include "gimbal_board.h"

#include "board_config.h"
#include "gimbal_config.h"
#include "ti_msp_dl_config.h"

typedef struct {
    volatile uint32_t phase;
    volatile uint32_t phase_increment;
    volatile int32_t position_steps;
    volatile int8_t direction;
    volatile uint8_t direction_setup_ticks;
    volatile bool pulse_high;
} AxisPulseState;

static AxisPulseState s_axes[GIMBAL_AXIS_COUNT];
static GimbalBoardRxCallback s_k230_rx_callback;
static GimbalBoardRxCallback s_car_rx_callback;
static volatile uint32_t s_output_lease_ticks;

static uint32_t abs_rate(int32_t rate_hz)
{
    return (rate_hz < 0) ? (uint32_t)(-rate_hz) : (uint32_t)rate_hz;
}

static void write_step_pin(GimbalAxis axis, bool high)
{
#if GIMBAL_BOARD_PINS_CONFIGURED
    if (axis == GIMBAL_AXIS_X) {
        if (high) {
            DL_GPIO_setPins(GIMBAL_X_STEP_PORT, GIMBAL_X_STEP_PIN);
        } else {
            DL_GPIO_clearPins(GIMBAL_X_STEP_PORT, GIMBAL_X_STEP_PIN);
        }
    } else {
        if (high) {
            DL_GPIO_setPins(GIMBAL_Y_STEP_PORT, GIMBAL_Y_STEP_PIN);
        } else {
            DL_GPIO_clearPins(GIMBAL_Y_STEP_PORT, GIMBAL_Y_STEP_PIN);
        }
    }
#else
    (void)axis;
    (void)high;
#endif
}

static void write_direction_pin(GimbalAxis axis, int8_t direction)
{
#if GIMBAL_BOARD_PINS_CONFIGURED
    if (axis == GIMBAL_AXIS_X) {
        if (direction > 0) {
            DL_GPIO_setPins(GIMBAL_X_DIR_PORT, GIMBAL_X_DIR_PIN);
        } else {
            DL_GPIO_clearPins(GIMBAL_X_DIR_PORT, GIMBAL_X_DIR_PIN);
        }
    } else {
        if (direction > 0) {
            DL_GPIO_setPins(GIMBAL_Y_DIR_PORT, GIMBAL_Y_DIR_PIN);
        } else {
            DL_GPIO_clearPins(GIMBAL_Y_DIR_PORT, GIMBAL_Y_DIR_PIN);
        }
    }
#else
    (void)axis;
    (void)direction;
#endif
}

static bool at_outward_limit(GimbalAxis axis, int8_t direction)
{
    int32_t position = s_axes[axis].position_steps;

    if (axis == GIMBAL_AXIS_X) {
        return ((direction > 0) && (position >= GIMBAL_X_MAX_POSITION_STEPS)) ||
               ((direction < 0) && (position <= GIMBAL_X_MIN_POSITION_STEPS));
    }
    return ((direction > 0) && (position >= GIMBAL_Y_MAX_POSITION_STEPS)) ||
           ((direction < 0) && (position <= GIMBAL_Y_MIN_POSITION_STEPS));
}

static void set_axis_rate(GimbalAxis axis, int32_t rate_hz)
{
    AxisPulseState *state = &s_axes[axis];
    uint32_t frequency_hz = abs_rate(rate_hz);
    int8_t direction = (rate_hz < 0) ? -1 : 1;

    if (frequency_hz == 0u) {
        state->phase = 0u;
        state->phase_increment = 0u;
        if (state->pulse_high) {
            write_step_pin(axis, false);
            state->pulse_high = false;
        }
        return;
    }

    if (direction != state->direction) {
        state->phase = 0u;
        state->direction = direction;
        state->direction_setup_ticks = GIMBAL_DIRECTION_SETUP_TICKS;
        write_direction_pin(axis, direction);
    }

    state->phase_increment = (uint32_t)(
        ((uint64_t)frequency_hz << 32) / GIMBAL_STEP_SCHEDULER_HZ);
}

void GimbalBoard_Init(void)
{
    uint32_t axis;

    for (axis = 0u; axis < GIMBAL_AXIS_COUNT; ++axis) {
        s_axes[axis].phase = 0u;
        s_axes[axis].phase_increment = 0u;
        s_axes[axis].position_steps = 0;
        s_axes[axis].direction = 1;
        s_axes[axis].direction_setup_ticks = 0u;
        s_axes[axis].pulse_high = false;
    }
    s_output_lease_ticks = 0u;

    DL_UART_Main_enableInterrupt(K230_UART_INST, DL_UART_MAIN_INTERRUPT_RX);
    NVIC_ClearPendingIRQ(K230_UART_INST_INT_IRQN);
    NVIC_EnableIRQ(K230_UART_INST_INT_IRQN);
    DL_UART_Main_enableInterrupt(CAR_UART_INST, DL_UART_MAIN_INTERRUPT_RX);
    NVIC_ClearPendingIRQ(CAR_UART_INST_INT_IRQN);
    NVIC_EnableIRQ(CAR_UART_INST_INT_IRQN);

#if GIMBAL_BOARD_PINS_CONFIGURED
    write_direction_pin(GIMBAL_AXIS_X, 1);
    write_direction_pin(GIMBAL_AXIS_Y, 1);
    write_step_pin(GIMBAL_AXIS_X, false);
    write_step_pin(GIMBAL_AXIS_Y, false);
    NVIC_ClearPendingIRQ(GIMBAL_STEP_TIMER_INST_INT_IRQN);
    NVIC_EnableIRQ(GIMBAL_STEP_TIMER_INST_INT_IRQN);
    DL_TimerG_startCounter(GIMBAL_STEP_TIMER_INST);
#endif
}

bool GimbalBoard_PinsConfigured(void)
{
    return GIMBAL_BOARD_PINS_CONFIGURED != 0;
}

void GimbalBoard_SetRxCallback(GimbalBoardRxCallback callback)
{
    s_k230_rx_callback = callback;
}

void GimbalBoard_SetCarRxCallback(GimbalBoardRxCallback callback)
{
    s_car_rx_callback = callback;
}

void GimbalBoard_SetAxisRates(int32_t x_rate_hz, int32_t y_rate_hz)
{
    uint32_t interrupt_state = __get_PRIMASK();

    __disable_irq();
    set_axis_rate(GIMBAL_AXIS_X, x_rate_hz);
    set_axis_rate(GIMBAL_AXIS_Y, y_rate_hz);
    if ((x_rate_hz != 0) || (y_rate_hz != 0)) {
        s_output_lease_ticks =
            (GIMBAL_OUTPUT_LEASE_MS * GIMBAL_STEP_SCHEDULER_HZ) / 1000u;
    } else {
        s_output_lease_ticks = 0u;
    }
    if (interrupt_state == 0u) {
        __enable_irq();
    }
}

void GimbalBoard_EmergencyStop(void)
{
    GimbalBoard_SetAxisRates(0, 0);
}

int32_t GimbalBoard_GetPosition(GimbalAxis axis)
{
    int32_t position;
    uint32_t interrupt_state;

    if (axis >= GIMBAL_AXIS_COUNT) {
        return 0;
    }
    interrupt_state = __get_PRIMASK();
    __disable_irq();
    position = s_axes[axis].position_steps;
    if (interrupt_state == 0u) {
        __enable_irq();
    }
    return position;
}

void K230_UART_INST_IRQHandler(void)
{
    (void)DL_UART_Main_getPendingInterrupt(K230_UART_INST);
    while (!DL_UART_Main_isRXFIFOEmpty(K230_UART_INST)) {
        uint8_t byte = DL_UART_Main_receiveData(K230_UART_INST);
        if (s_k230_rx_callback != NULL) {
            s_k230_rx_callback(byte);
        }
    }
}

void CAR_UART_INST_IRQHandler(void)
{
    (void)DL_UART_Main_getPendingInterrupt(CAR_UART_INST);
    while (!DL_UART_Main_isRXFIFOEmpty(CAR_UART_INST)) {
        uint8_t byte = DL_UART_Main_receiveData(CAR_UART_INST);
        if (s_car_rx_callback != NULL) {
            s_car_rx_callback(byte);
        }
    }
}

void GIMBAL_STEP_TIMER_INST_IRQHandler(void)
{
    uint32_t axis;

    if (DL_TimerG_getPendingInterrupt(GIMBAL_STEP_TIMER_INST) !=
        DL_TIMERG_IIDX_ZERO) {
        return;
    }

    if (s_output_lease_ticks > 0u) {
        s_output_lease_ticks--;
        if (s_output_lease_ticks == 0u) {
            s_axes[GIMBAL_AXIS_X].phase_increment = 0u;
            s_axes[GIMBAL_AXIS_Y].phase_increment = 0u;
        }
    }

    for (axis = 0u; axis < GIMBAL_AXIS_COUNT; ++axis) {
        AxisPulseState *state = &s_axes[axis];
        uint32_t previous_phase;

        if (state->pulse_high) {
            write_step_pin((GimbalAxis)axis, false);
            state->pulse_high = false;
        }
        if ((state->phase_increment == 0u) ||
            at_outward_limit((GimbalAxis)axis, state->direction)) {
            continue;
        }
        if (state->direction_setup_ticks > 0u) {
            state->direction_setup_ticks--;
            continue;
        }

        previous_phase = state->phase;
        state->phase += state->phase_increment;
        if (state->phase < previous_phase) {
            write_step_pin((GimbalAxis)axis, true);
            state->pulse_high = true;
            state->position_steps += state->direction;
        }
    }
}
