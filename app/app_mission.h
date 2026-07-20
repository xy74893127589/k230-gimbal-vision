#ifndef APP_MISSION_H
#define APP_MISSION_H

#include <stdint.h>
#include "car_tuning.h"

void App_Mission_Tick(uint32_t now_ms);
void App_Mission_GetTuningSnapshot(CarTuningSnapshot *snapshot);

#endif /* APP_MISSION_H */
