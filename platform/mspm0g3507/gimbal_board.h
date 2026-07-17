#ifndef GIMBAL_BOARD_H
#define GIMBAL_BOARD_H

#include <stdbool.h>
#include <stdint.h>

typedef enum {
    GIMBAL_AXIS_X = 0,
    GIMBAL_AXIS_Y = 1,
    GIMBAL_AXIS_COUNT = 2,
} GimbalAxis;

typedef void (*GimbalBoardRxCallback)(uint8_t byte);

void GimbalBoard_Init(void);
bool GimbalBoard_PinsConfigured(void);
void GimbalBoard_SetRxCallback(GimbalBoardRxCallback callback);
void GimbalBoard_SetCarRxCallback(GimbalBoardRxCallback callback);
void GimbalBoard_SetAxisRates(int32_t x_rate_hz, int32_t y_rate_hz);
void GimbalBoard_EmergencyStop(void);
int32_t GimbalBoard_GetPosition(GimbalAxis axis);

#endif /* GIMBAL_BOARD_H */
