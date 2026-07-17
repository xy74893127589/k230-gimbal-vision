#include "competition_button.h"
#include "competition_config.h"
#include <string.h>

void Competition_Button_Init(CompetitionButton *button)
{
    if (button != 0) {
        memset(button, 0, sizeof(*button));
    }
}

uint8_t Competition_Button_Update(CompetitionButton *button,
                                  uint8_t raw_pressed, uint32_t now_ms)
{
    if (button == 0) {
        return 0u;
    }

    raw_pressed = raw_pressed ? 1u : 0u;
    if (!button->initialized) {
        button->initialized = 1u;
        button->raw_pressed = raw_pressed;
        button->stable_pressed = raw_pressed;
        button->changed_ms = now_ms;
        return 0u;
    }

    if (raw_pressed != button->raw_pressed) {
        button->raw_pressed = raw_pressed;
        button->changed_ms = now_ms;
    }
    if (button->stable_pressed != button->raw_pressed &&
        (uint32_t)(now_ms - button->changed_ms) >= COMP_BUTTON_DEBOUNCE_MS) {
        button->stable_pressed = button->raw_pressed;
        return button->stable_pressed;
    }
    return 0u;
}

uint8_t Competition_SelectNextLap(uint8_t selected_laps)
{
    return (selected_laps >= 5u || selected_laps == 0u) ? 1u :
           (uint8_t)(selected_laps + 1u);
}
