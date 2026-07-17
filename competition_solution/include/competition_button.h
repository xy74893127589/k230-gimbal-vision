#ifndef COMPETITION_BUTTON_H
#define COMPETITION_BUTTON_H

#include <stdint.h>

typedef struct {
    uint32_t changed_ms;
    uint8_t raw_pressed;
    uint8_t stable_pressed;
    uint8_t initialized;
} CompetitionButton;

void Competition_Button_Init(CompetitionButton *button);
uint8_t Competition_Button_Update(CompetitionButton *button,
                                  uint8_t raw_pressed, uint32_t now_ms);
uint8_t Competition_SelectNextLap(uint8_t selected_laps);

#endif
