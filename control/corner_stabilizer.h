#ifndef CORNER_STABILIZER_H
#define CORNER_STABILIZER_H

#include "car_turn_protocol.h"
#include <stdbool.h>
#include <stdint.h>

typedef struct {
    bool active;
    float platform_angle_deg;
    float platform_rate_dps;
    int32_t yaw_assist_hz;
} CornerStabilizer;

void CornerStabilizer_Init(CornerStabilizer *stabilizer);
int32_t CornerStabilizer_Update(CornerStabilizer *stabilizer,
                                const CarTurnCommand *car_command,
                                bool gyro_valid,
                                float platform_gyro_z_dps,
                                uint32_t elapsed_ms);

#endif /* CORNER_STABILIZER_H */
