#include "mpu6050_bus.h"

#include "board_config.h"
#include "drv_i2c.h"
#include "ti_msp_dl_config.h"

#define MPU6050_I2C_ADDRESS 0x68u

#if GIMBAL_BOARD_PINS_CONFIGURED
static const DrvI2cBus s_mpu_bus = {
    .inst = MPU6050_I2C_INST,
    .wait_limit = DRV_I2C_DEFAULT_WAIT_LIMIT,
    .tx_fifo_bytes = DRV_I2C_DEFAULT_TX_FIFO_BYTES,
};
#endif

bool Mpu6050Bus_WriteRegister(uint8_t reg, uint8_t value)
{
#if GIMBAL_BOARD_PINS_CONFIGURED
    return Drv_I2c_WriteReg8(
        &s_mpu_bus, MPU6050_I2C_ADDRESS, reg, &value, 1u) == 0;
#else
    (void)reg;
    (void)value;
    return false;
#endif
}

bool Mpu6050Bus_ReadRegisters(uint8_t reg, uint8_t *data, uint16_t length)
{
#if GIMBAL_BOARD_PINS_CONFIGURED
    return Drv_I2c_ReadReg8(
        &s_mpu_bus, MPU6050_I2C_ADDRESS, reg, data, length) == 0;
#else
    (void)reg;
    (void)data;
    (void)length;
    return false;
#endif
}
