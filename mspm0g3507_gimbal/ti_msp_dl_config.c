#include "ti_msp_dl_config.h"

#include "board_config.h"

void SYSCFG_DL_init(void)
{
    SYSCFG_DL_initPower();
    SYSCFG_DL_GPIO_init();
    SYSCFG_DL_SYSCTL_init();
    SYSCFG_DL_GIMBAL_STEP_TIMER_init();
    SYSCFG_DL_K230_UART_init();
    SYSCFG_DL_SYSCTL_CLK_init();
}

void SYSCFG_DL_initPower(void)
{
    DL_GPIO_reset(GPIOA);
    DL_GPIO_reset(GPIOB);
    DL_TimerG_reset(GIMBAL_STEP_TIMER_INST);
    DL_UART_Main_reset(K230_UART_INST);

    DL_GPIO_enablePower(GPIOA);
    DL_GPIO_enablePower(GPIOB);
    DL_TimerG_enablePower(GIMBAL_STEP_TIMER_INST);
    DL_UART_Main_enablePower(K230_UART_INST);
    delay_cycles(POWER_STARTUP_DELAY);
}

void SYSCFG_DL_GPIO_init(void)
{
#if GIMBAL_BOARD_PINS_CONFIGURED
    DL_GPIO_initPeripheralInputFunction(
        GIMBAL_K230_UART_RX_IOMUX, GIMBAL_K230_UART_RX_IOMUX_FUNC);

    DL_GPIO_initDigitalOutput(GIMBAL_X_STEP_IOMUX);
    DL_GPIO_initDigitalOutput(GIMBAL_X_DIR_IOMUX);
    DL_GPIO_initDigitalOutput(GIMBAL_Y_STEP_IOMUX);
    DL_GPIO_initDigitalOutput(GIMBAL_Y_DIR_IOMUX);

    DL_GPIO_clearPins(GIMBAL_X_STEP_PORT, GIMBAL_X_STEP_PIN);
    DL_GPIO_clearPins(GIMBAL_X_DIR_PORT, GIMBAL_X_DIR_PIN);
    DL_GPIO_clearPins(GIMBAL_Y_STEP_PORT, GIMBAL_Y_STEP_PIN);
    DL_GPIO_clearPins(GIMBAL_Y_DIR_PORT, GIMBAL_Y_DIR_PIN);
    DL_GPIO_enableOutput(GIMBAL_X_STEP_PORT, GIMBAL_X_STEP_PIN);
    DL_GPIO_enableOutput(GIMBAL_X_DIR_PORT, GIMBAL_X_DIR_PIN);
    DL_GPIO_enableOutput(GIMBAL_Y_STEP_PORT, GIMBAL_Y_STEP_PIN);
    DL_GPIO_enableOutput(GIMBAL_Y_DIR_PORT, GIMBAL_Y_DIR_PIN);
#endif
}

void SYSCFG_DL_SYSCTL_init(void)
{
    DL_SYSCTL_setBORThreshold(DL_SYSCTL_BOR_THRESHOLD_LEVEL_0);
    DL_SYSCTL_setSYSOSCFreq(DL_SYSCTL_SYSOSC_FREQ_BASE);
    DL_SYSCTL_disableHFXT();
    DL_SYSCTL_disableSYSPLL();
}

void SYSCFG_DL_SYSCTL_CLK_init(void)
{
    while ((DL_SYSCTL_getClockStatus() & DL_SYSCTL_CLK_STATUS_LFOSC_GOOD) !=
           DL_SYSCTL_CLK_STATUS_LFOSC_GOOD) {
    }
}

void SYSCFG_DL_GIMBAL_STEP_TIMER_init(void)
{
    static const DL_TimerG_ClockConfig clock_config = {
        .clockSel = DL_TIMER_CLOCK_BUSCLK,
        .divideRatio = DL_TIMER_CLOCK_DIVIDE_1,
        .prescale = 31u,
    };
    static const DL_TimerG_TimerConfig timer_config = {
        .timerMode = DL_TIMER_TIMER_MODE_PERIODIC,
        .period = GIMBAL_STEP_TIMER_LOAD_VALUE,
        .startTimer = DL_TIMER_STOP,
        .genIntermInt = DL_TIMER_INTERM_INT_DISABLED,
        .counterVal = 0u,
    };

    DL_TimerG_setClockConfig(
        GIMBAL_STEP_TIMER_INST, (DL_TimerG_ClockConfig *)&clock_config);
    DL_TimerG_initTimerMode(
        GIMBAL_STEP_TIMER_INST, (DL_TimerG_TimerConfig *)&timer_config);
    DL_TimerG_setCoreHaltBehavior(
        GIMBAL_STEP_TIMER_INST, DL_TIMER_CORE_HALT_IMMEDIATE);
    DL_TimerG_enableInterrupt(
        GIMBAL_STEP_TIMER_INST, DL_TIMERG_INTERRUPT_ZERO_EVENT);
    DL_TimerG_enableClock(GIMBAL_STEP_TIMER_INST);
}

void SYSCFG_DL_K230_UART_init(void)
{
    static const DL_UART_Main_ClockConfig clock_config = {
        .clockSel = DL_UART_MAIN_CLOCK_BUSCLK,
        .divideRatio = DL_UART_MAIN_CLOCK_DIVIDE_RATIO_1,
    };
    static const DL_UART_Main_Config uart_config = {
        .mode = DL_UART_MAIN_MODE_NORMAL,
        .direction = DL_UART_MAIN_DIRECTION_RX,
        .flowControl = DL_UART_MAIN_FLOW_CONTROL_NONE,
        .parity = DL_UART_MAIN_PARITY_NONE,
        .wordLength = DL_UART_MAIN_WORD_LENGTH_8_BITS,
        .stopBits = DL_UART_MAIN_STOP_BITS_ONE,
    };

    DL_UART_Main_setClockConfig(
        K230_UART_INST, (DL_UART_Main_ClockConfig *)&clock_config);
    DL_UART_Main_init(K230_UART_INST, (DL_UART_Main_Config *)&uart_config);
    DL_UART_Main_setOversampling(
        K230_UART_INST, DL_UART_OVERSAMPLING_RATE_16X);
    DL_UART_Main_setBaudRateDivisor(
        K230_UART_INST,
        K230_UART_IBRD_32_MHZ_460800_BAUD,
        K230_UART_FBRD_32_MHZ_460800_BAUD);
    DL_UART_Main_enableFIFOs(K230_UART_INST);
    DL_UART_Main_setRXFIFOThreshold(
        K230_UART_INST, DL_UART_RX_FIFO_LEVEL_ONE_ENTRY);
    DL_UART_Main_enableInterrupt(K230_UART_INST, DL_UART_MAIN_INTERRUPT_RX);
    DL_UART_Main_enable(K230_UART_INST);
}
