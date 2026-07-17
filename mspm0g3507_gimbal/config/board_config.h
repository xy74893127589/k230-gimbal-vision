#ifndef BOARD_CONFIG_H
#define BOARD_CONFIG_H

/*
 * Pin assignment is intentionally deferred. Replace the placeholders below
 * after the final PCB wiring is known, then set GIMBAL_BOARD_PINS_CONFIGURED
 * to 1 and fill in the DriverLib port/pin/IOMUX macros.
 *
 *   K230 UART TX -> MSPM0 PAxx (UART1 RX)
 *   MSPM0 PBxx   -> X42S X-axis STEP
 *   MSPM0 PBxx   -> X42S X-axis DIR
 *   MSPM0 PAxx   -> X42S Y-axis STEP
 *   MSPM0 PAxx   -> X42S Y-axis DIR
 *   K230 GND, MSPM0 GND and both X42S signal grounds must be common.
 */
#define GIMBAL_K230_UART_RX_PIN_LABEL    "PAxx"
#define GIMBAL_X_STEP_PIN_LABEL          "PBxx"
#define GIMBAL_X_DIR_PIN_LABEL           "PBxx"
#define GIMBAL_Y_STEP_PIN_LABEL          "PAxx"
#define GIMBAL_Y_DIR_PIN_LABEL           "PAxx"

#define GIMBAL_BOARD_PINS_CONFIGURED     0

#if GIMBAL_BOARD_PINS_CONFIGURED
/* Example shape only. Replace every placeholder token with real values. */
#define GIMBAL_K230_UART_RX_IOMUX         IOMUX_PINCM_PAxx
#define GIMBAL_K230_UART_RX_IOMUX_FUNC    IOMUX_PINCM_PAxx_PF_UART1_RX

#define GIMBAL_X_STEP_PORT                GPIOB
#define GIMBAL_X_STEP_PIN                 DL_GPIO_PIN_xx
#define GIMBAL_X_STEP_IOMUX               IOMUX_PINCM_PBxx
#define GIMBAL_X_DIR_PORT                 GPIOB
#define GIMBAL_X_DIR_PIN                  DL_GPIO_PIN_xx
#define GIMBAL_X_DIR_IOMUX                IOMUX_PINCM_PBxx

#define GIMBAL_Y_STEP_PORT                GPIOA
#define GIMBAL_Y_STEP_PIN                 DL_GPIO_PIN_xx
#define GIMBAL_Y_STEP_IOMUX               IOMUX_PINCM_PAxx
#define GIMBAL_Y_DIR_PORT                 GPIOA
#define GIMBAL_Y_DIR_PIN                  DL_GPIO_PIN_xx
#define GIMBAL_Y_DIR_IOMUX                IOMUX_PINCM_PAxx
#endif

#endif /* BOARD_CONFIG_H */
