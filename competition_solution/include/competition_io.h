#ifndef COMPETITION_IO_H
#define COMPETITION_IO_H

#include <stdint.h>

#define COMP_IO_EVENT_MODE   (1u << 0)
#define COMP_IO_EVENT_START  (1u << 1)

typedef enum {
    COMP_DISPLAY_IDLE = 0,
    COMP_DISPLAY_RUN,
    COMP_DISPLAY_DONE,
    COMP_DISPLAY_FAULT
} CompetitionDisplay;

void Competition_IO_Init(uint32_t now_ms);
uint8_t Competition_IO_Tick(uint32_t now_ms, uint8_t selected_laps);
void Competition_IO_SetDisplay(CompetitionDisplay display, uint32_t now_ms);
void Competition_IO_SelectionChanged(uint32_t now_ms);
void Competition_IO_NotifyBlocked(uint32_t now_ms);

#endif
