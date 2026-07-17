#ifndef TI_MSP_DL_CONFIG_H
#define TI_MSP_DL_CONFIG_H

#define CONFIG_MSPM0G350X
#define CONFIG_MSPM0G3507

#include <stdbool.h>
#include <ti/devices/msp/msp.h>
#include <ti/driverlib/driverlib.h>
#include <ti/driverlib/m0p/dl_core.h>

#define POWER_STARTUP_DELAY                    16u
#define CPUCLK_FREQ                            32000000u

#define K230_UART_INST                         UART1
#define K230_UART_INST_IRQHandler              UART1_IRQHandler
#define K230_UART_INST_INT_IRQN                UART1_INT_IRQn
#define K230_UART_BAUD_RATE                    460800u
#define K230_UART_IBRD_32_MHZ_460800_BAUD      4u
#define K230_UART_FBRD_32_MHZ_460800_BAUD      22u

#define CAR_UART_INST                          UART0
#define CAR_UART_INST_IRQHandler               UART0_IRQHandler
#define CAR_UART_INST_INT_IRQN                 UART0_INT_IRQn
#define CAR_UART_BAUD_RATE                     115200u
#define CAR_UART_IBRD_32_MHZ_115200_BAUD       17u
#define CAR_UART_FBRD_32_MHZ_115200_BAUD       23u

#define MPU6050_I2C_INST                       I2C0
#define MPU6050_I2C_BUS_SPEED_HZ               400000u

#define GIMBAL_STEP_TIMER_INST                 TIMG0
#define GIMBAL_STEP_TIMER_INST_IRQHandler      TIMG0_IRQHandler
#define GIMBAL_STEP_TIMER_INST_INT_IRQN        TIMG0_INT_IRQn
#define GIMBAL_STEP_TIMER_LOAD_VALUE           49u

void SYSCFG_DL_init(void);
void SYSCFG_DL_initPower(void);
void SYSCFG_DL_GPIO_init(void);
void SYSCFG_DL_SYSCTL_init(void);
void SYSCFG_DL_SYSCTL_CLK_init(void);
void SYSCFG_DL_K230_UART_init(void);
void SYSCFG_DL_CAR_UART_init(void);
void SYSCFG_DL_MPU6050_I2C_init(void);
void SYSCFG_DL_GIMBAL_STEP_TIMER_init(void);

#endif /* TI_MSP_DL_CONFIG_H */
