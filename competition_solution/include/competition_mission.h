#ifndef COMPETITION_MISSION_H
#define COMPETITION_MISSION_H

#include "competition_controller.h"
#include <stdint.h>

void Competition_Mission_Init(void);
uint8_t Competition_Mission_Start(uint8_t laps, uint32_t now_ms, float yaw_deg);
void Competition_Mission_Stop(CompetitionStopReason reason);
CompetitionStopReason Competition_Mission_GetStopReason(void);

#endif
