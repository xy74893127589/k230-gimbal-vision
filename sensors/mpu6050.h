#ifndef MPU6050_H
#define MPU6050_H

#include <stdbool.h>
#include <stdint.h>

typedef bool (*Mpu6050WriteRegister)(uint8_t reg, uint8_t value);
typedef bool (*Mpu6050ReadRegisters)(uint8_t reg, uint8_t *data,
                                     uint16_t length);

typedef struct {
    Mpu6050WriteRegister write_register;
    Mpu6050ReadRegisters read_registers;
    float gyro_z_bias_dps;
    float gyro_z_filtered_dps;
    bool ready;
} Mpu6050;

void Mpu6050_Create(Mpu6050 *device, Mpu6050WriteRegister write_register,
                    Mpu6050ReadRegisters read_registers);
bool Mpu6050_Init(Mpu6050 *device);
bool Mpu6050_CalibrateGyroZ(Mpu6050 *device, uint16_t samples,
                            void (*sample_delay)(void));
bool Mpu6050_ReadGyroZ(Mpu6050 *device, float *gyro_z_dps);

#endif /* MPU6050_H */
