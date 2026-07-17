#include "gimbal_motion.h"

#include "gimbal_config.h"
#include <stddef.h>

static int32_t clamp_i32(int32_t value, int32_t low, int32_t high)
{
    if (value < low) {
        return low;
    }
    if (value > high) {
        return high;
    }
    return value;
}

static int32_t normalized_to_hz(int16_t command, uint32_t max_rate_hz,
                                int32_t direction_sign)
{
    int32_t normalized = clamp_i32(command, -GIMBAL_NORMALIZED_RATE_MAX,
                                   GIMBAL_NORMALIZED_RATE_MAX);
    int32_t frequency = (normalized * (int32_t)max_rate_hz) /
                        GIMBAL_NORMALIZED_RATE_MAX;
    return frequency * direction_sign;
}

static int32_t ramp_toward(int32_t current, int32_t target, int32_t max_delta)
{
    if (target > current + max_delta) {
        return current + max_delta;
    }
    if (target < current - max_delta) {
        return current - max_delta;
    }
    return target;
}

static void update_targets(GimbalMotion *motion)
{
    motion->target_x_hz = clamp_i32(
        motion->visual_x_hz + motion->yaw_assist_hz,
        -(int32_t)GIMBAL_X_MAX_STEP_RATE_HZ,
        (int32_t)GIMBAL_X_MAX_STEP_RATE_HZ);
    motion->target_y_hz = clamp_i32(
        motion->visual_y_hz,
        -(int32_t)GIMBAL_Y_MAX_STEP_RATE_HZ,
        (int32_t)GIMBAL_Y_MAX_STEP_RATE_HZ);
}

void GimbalMotion_Init(GimbalMotion *motion)
{
    if (motion != NULL) {
        motion->visual_x_hz = 0;
        motion->visual_y_hz = 0;
        motion->yaw_assist_hz = 0;
        motion->target_x_hz = 0;
        motion->target_y_hz = 0;
        motion->current_x_hz = 0;
        motion->current_y_hz = 0;
        motion->command_valid = false;
    }
}

void GimbalMotion_SetNormalizedCommand(GimbalMotion *motion,
                                       int16_t yaw_rate,
                                       int16_t pitch_rate,
                                       bool valid)
{
    if (motion == NULL) {
        return;
    }

    motion->command_valid = valid;
    if (!valid) {
        motion->visual_x_hz = 0;
        motion->visual_y_hz = 0;
        update_targets(motion);
        return;
    }

    motion->visual_x_hz = normalized_to_hz(
        yaw_rate, GIMBAL_X_MAX_STEP_RATE_HZ, GIMBAL_X_DIRECTION_SIGN);
    motion->visual_y_hz = normalized_to_hz(
        pitch_rate, GIMBAL_Y_MAX_STEP_RATE_HZ, GIMBAL_Y_DIRECTION_SIGN);
    update_targets(motion);
}

void GimbalMotion_SetYawAssist(GimbalMotion *motion, int32_t assist_hz)
{
    if (motion == NULL) {
        return;
    }
    motion->yaw_assist_hz = clamp_i32(
        assist_hz,
        -(int32_t)GIMBAL_X_MAX_STEP_RATE_HZ,
        (int32_t)GIMBAL_X_MAX_STEP_RATE_HZ);
    update_targets(motion);
}

void GimbalMotion_Tick(GimbalMotion *motion, uint32_t elapsed_ms)
{
    int32_t max_delta;

    if (motion == NULL) {
        return;
    }

    max_delta = (int32_t)((GIMBAL_ACCELERATION_HZ_PER_SECOND * elapsed_ms) /
                          1000u);
    if (max_delta < 1) {
        max_delta = 1;
    }

    motion->current_x_hz = ramp_toward(
        motion->current_x_hz, motion->target_x_hz, max_delta);
    motion->current_y_hz = ramp_toward(
        motion->current_y_hz, motion->target_y_hz, max_delta);
}

void GimbalMotion_EmergencyStop(GimbalMotion *motion)
{
    if (motion != NULL) {
        motion->visual_x_hz = 0;
        motion->visual_y_hz = 0;
        motion->yaw_assist_hz = 0;
        motion->target_x_hz = 0;
        motion->target_y_hz = 0;
        motion->current_x_hz = 0;
        motion->current_y_hz = 0;
        motion->command_valid = false;
    }
}
