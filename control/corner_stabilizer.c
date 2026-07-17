#include "corner_stabilizer.h"

#include "gimbal_config.h"
#include <stddef.h>

static float pulses_per_degree(void)
{
    return (float)GIMBAL_X_PULSES_PER_REV / 360.0f;
}

static float car_rate_dps(const CarTurnCommand *command)
{
    float rate = (float)command->yaw_rate_dps10 * 0.1f;

    if ((rate > -0.1f) && (rate < 0.1f)) {
        if (command->turn_direction > 0) {
            rate = GIMBAL_DEFAULT_CAR_TURN_RATE_DPS;
        } else if (command->turn_direction < 0) {
            rate = -GIMBAL_DEFAULT_CAR_TURN_RATE_DPS;
        }
    }
    return rate * GIMBAL_CAR_YAW_SIGN;
}

void CornerStabilizer_Init(CornerStabilizer *stabilizer)
{
    if (stabilizer != NULL) {
        stabilizer->active = false;
        stabilizer->platform_angle_deg = 0.0f;
        stabilizer->platform_rate_dps = 0.0f;
        stabilizer->yaw_assist_hz = 0;
    }
}

int32_t CornerStabilizer_Update(CornerStabilizer *stabilizer,
                                const CarTurnCommand *car_command,
                                bool gyro_valid,
                                float platform_gyro_z_dps,
                                uint32_t elapsed_ms)
{
    float assist_hz;

    if ((stabilizer == NULL) || (car_command == NULL) ||
        !car_command->corner_active) {
        CornerStabilizer_Init(stabilizer);
        return 0;
    }

    if (!stabilizer->active) {
        stabilizer->active = true;
        stabilizer->platform_angle_deg = 0.0f;
    }

    stabilizer->platform_rate_dps = gyro_valid ? platform_gyro_z_dps : 0.0f;
    if (gyro_valid) {
        stabilizer->platform_angle_deg +=
            platform_gyro_z_dps * ((float)elapsed_ms / 1000.0f);
    }

    assist_hz = -GIMBAL_CAR_FEEDFORWARD_GAIN *
                    car_rate_dps(car_command) * pulses_per_degree();
    if (gyro_valid) {
        assist_hz -= GIMBAL_GYRO_RATE_KP *
                     platform_gyro_z_dps * pulses_per_degree();
        assist_hz -= GIMBAL_GYRO_ANGLE_KP_HZ_PER_DEG *
                     stabilizer->platform_angle_deg;
    }

    if (assist_hz > (float)GIMBAL_X_MAX_STEP_RATE_HZ) {
        assist_hz = (float)GIMBAL_X_MAX_STEP_RATE_HZ;
    } else if (assist_hz < -(float)GIMBAL_X_MAX_STEP_RATE_HZ) {
        assist_hz = -(float)GIMBAL_X_MAX_STEP_RATE_HZ;
    }
    stabilizer->yaw_assist_hz =
        (int32_t)assist_hz * GIMBAL_YAW_ASSIST_OUTPUT_SIGN;
    return stabilizer->yaw_assist_hz;
}
