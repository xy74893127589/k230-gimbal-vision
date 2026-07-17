#ifndef MPU6050_BUS_H
#define MPU6050_BUS_H

#include <stdbool.h>
#include <stdint.h>

bool Mpu6050Bus_WriteRegister(uint8_t reg, uint8_t value);
bool Mpu6050Bus_ReadRegisters(uint8_t reg, uint8_t *data, uint16_t length);

#endif /* MPU6050_BUS_H */
