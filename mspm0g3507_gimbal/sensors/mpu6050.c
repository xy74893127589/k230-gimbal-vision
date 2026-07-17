#include "mpu6050.h"

#include "gimbal_config.h"
#include <stddef.h>

#define MPU6050_REG_SMPLRT_DIV       0x19u
#define MPU6050_REG_CONFIG           0x1Au
#define MPU6050_REG_GYRO_CONFIG      0x1Bu
#define MPU6050_REG_GYRO_ZOUT_H      0x47u
#define MPU6050_REG_PWR_MGMT_1       0x6Bu
#define MPU6050_REG_PWR_MGMT_2       0x6Cu
#define MPU6050_REG_WHO_AM_I         0x75u

#define MPU6050_WHO_AM_I_VALUE       0x68u
#define MPU6050_GYRO_LSB_PER_DPS     65.5f

void Mpu6050_Create(Mpu6050 *device, Mpu6050WriteRegister write_register,
                    Mpu6050ReadRegisters read_registers)
{
    if (device == NULL) {
        return;
    }
    device->write_register = write_register;
    device->read_registers = read_registers;
    device->gyro_z_bias_dps = 0.0f;
    device->gyro_z_filtered_dps = 0.0f;
    device->ready = false;
}

bool Mpu6050_Init(Mpu6050 *device)
{
    uint8_t identity;

    if ((device == NULL) || (device->write_register == NULL) ||
        (device->read_registers == NULL)) {
        return false;
    }
    if (!device->read_registers(MPU6050_REG_WHO_AM_I, &identity, 1u) ||
        (identity != MPU6050_WHO_AM_I_VALUE)) {
        return false;
    }

    /* PLL clock, all axes enabled, 200 Hz output, 44 Hz DLPF, +/-500 dps. */
    if (!device->write_register(MPU6050_REG_PWR_MGMT_1, 0x01u) ||
        !device->write_register(MPU6050_REG_PWR_MGMT_2, 0x00u) ||
        !device->write_register(MPU6050_REG_SMPLRT_DIV, 0x04u) ||
        !device->write_register(MPU6050_REG_CONFIG, 0x03u) ||
        !device->write_register(MPU6050_REG_GYRO_CONFIG, 0x08u)) {
        return false;
    }

    device->ready = true;
    return true;
}

static bool read_raw_gyro_z(Mpu6050 *device, int16_t *raw)
{
    uint8_t data[2];

    if (!device->read_registers(MPU6050_REG_GYRO_ZOUT_H, data, 2u)) {
        return false;
    }
    *raw = (int16_t)(((uint16_t)data[0] << 8) | data[1]);
    return true;
}

bool Mpu6050_CalibrateGyroZ(Mpu6050 *device, uint16_t samples,
                            void (*sample_delay)(void))
{
    int64_t sum = 0;
    uint16_t sample;

    if ((device == NULL) || !device->ready || (samples == 0u)) {
        return false;
    }

    for (sample = 0u; sample < samples; ++sample) {
        int16_t raw;
        if (!read_raw_gyro_z(device, &raw)) {
            device->ready = false;
            return false;
        }
        sum += raw;
        if (sample_delay != NULL) {
            sample_delay();
        }
    }

    device->gyro_z_bias_dps =
        ((float)sum / (float)samples) / MPU6050_GYRO_LSB_PER_DPS;
    device->gyro_z_filtered_dps = 0.0f;
    return true;
}

bool Mpu6050_ReadGyroZ(Mpu6050 *device, float *gyro_z_dps)
{
    int16_t raw;
    float corrected;

    if ((device == NULL) || (gyro_z_dps == NULL) || !device->ready ||
        !read_raw_gyro_z(device, &raw)) {
        return false;
    }

    corrected = ((float)raw / MPU6050_GYRO_LSB_PER_DPS) -
                device->gyro_z_bias_dps;
    device->gyro_z_filtered_dps =
        GIMBAL_MPU_GYRO_FILTER_ALPHA * corrected +
        (1.0f - GIMBAL_MPU_GYRO_FILTER_ALPHA) *
            device->gyro_z_filtered_dps;
    *gyro_z_dps = device->gyro_z_filtered_dps;
    return true;
}
