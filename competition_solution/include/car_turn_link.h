#ifndef CAR_TURN_LINK_H
#define CAR_TURN_LINK_H

#include <stdint.h>

void CarTurnLink_Init(void);
void CarTurnLink_Update(uint8_t corner_active, int8_t turn_direction,
                        float yaw_rate_dps, uint32_t now_ms);
void CarTurnLink_Send(uint32_t now_ms);

#endif
