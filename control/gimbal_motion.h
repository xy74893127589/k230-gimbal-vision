#ifndef GIMBAL_MOTION_H
#define GIMBAL_MOTION_H

#include <stdbool.h>
#include <stdint.h>

typedef struct {
    int32_t visual_x_hz;
    int32_t visual_y_hz;
    int32_t yaw_assist_hz;
    int32_t target_x_hz;
    int32_t target_y_hz;
    int32_t current_x_hz;
    int32_t current_y_hz;
    bool command_valid;
} GimbalMotion;

void GimbalMotion_Init(GimbalMotion *motion);
void GimbalMotion_SetNormalizedCommand(GimbalMotion *motion,
                                       int16_t yaw_rate,
                                       int16_t pitch_rate,
                                       bool valid);
void GimbalMotion_Tick(GimbalMotion *motion, uint32_t elapsed_ms);
void GimbalMotion_SetYawAssist(GimbalMotion *motion, int32_t assist_hz);
void GimbalMotion_EmergencyStop(GimbalMotion *motion);

#endif /* GIMBAL_MOTION_H */
