#ifndef GIMBAL_CONFIG_H
#define GIMBAL_CONFIG_H

#include <stdint.h>

#define GIMBAL_CONTROL_PERIOD_MS              5u
#define GIMBAL_COMMAND_TIMEOUT_MS             150u
#define GIMBAL_STEP_SCHEDULER_HZ              20000u
#define GIMBAL_DIRECTION_SETUP_TICKS          1u
#define GIMBAL_OUTPUT_LEASE_MS                25u

/* Both calibrated X42S axes use 3200 pulses/revolution (800 pulses/90 deg). */
#define GIMBAL_X_PULSES_PER_REV               3200L
#define GIMBAL_Y_PULSES_PER_REV               3200L
#define GIMBAL_X_MIN_POSITION_STEPS           (-400L)
#define GIMBAL_X_MAX_POSITION_STEPS           400L
#define GIMBAL_Y_MIN_POSITION_STEPS           (-400L)
#define GIMBAL_Y_MAX_POSITION_STEPS           400L
#define GIMBAL_REVERSAL_COMPENSATION_STEPS    0L

/* K230 sends normalized rates in [-1000, 1000]. */
#define GIMBAL_NORMALIZED_RATE_MAX            1000
#define GIMBAL_X_MAX_STEP_RATE_HZ             4000u
#define GIMBAL_Y_MAX_STEP_RATE_HZ             4000u
#define GIMBAL_ACCELERATION_HZ_PER_SECOND      12000u

/* Change these two signs only if an axis moves opposite to the image error. */
#define GIMBAL_X_DIRECTION_SIGN               1
#define GIMBAL_Y_DIRECTION_SIGN               1

#endif /* GIMBAL_CONFIG_H */
