#include "competition_io.h"
#include "competition_button.h"
#include "drv_gpio.h"
#include "pin_map.h"

static const DrvGpioPin k_mode_button = {
    MODE_BUTTON_PORT, MODE_BUTTON_PIN, 1u
};
static const DrvGpioPin k_start_button = {
    START_STOP_BUTTON_PORT, START_STOP_BUTTON_PIN, 1u
};
static const DrvGpioPin k_status_led = {
    STATUS_LED_PORT, STATUS_LED_PIN, 0u
};

static CompetitionButton s_mode;
static CompetitionButton s_start;
static CompetitionDisplay s_display;
static uint32_t s_display_started_ms;
static uint32_t s_blocked_until_ms;

static uint8_t time_before(uint32_t now_ms, uint32_t deadline_ms)
{
    return ((int32_t)(now_ms - deadline_ms) < 0) ? 1u : 0u;
}

void Competition_IO_Init(uint32_t now_ms)
{
    Competition_Button_Init(&s_mode);
    Competition_Button_Init(&s_start);
    s_display = COMP_DISPLAY_IDLE;
    s_display_started_ms = now_ms;
    s_blocked_until_ms = now_ms;
    Drv_Gpio_WriteActive(&k_status_led, 0u);
}

void Competition_IO_SetDisplay(CompetitionDisplay display, uint32_t now_ms)
{
    if (s_display != display) {
        s_display = display;
        s_display_started_ms = now_ms;
    }
}

void Competition_IO_SelectionChanged(uint32_t now_ms)
{
    s_display = COMP_DISPLAY_IDLE;
    s_display_started_ms = now_ms;
}

void Competition_IO_NotifyBlocked(uint32_t now_ms)
{
    s_blocked_until_ms = now_ms + 1000u;
}

static uint8_t idle_led(uint32_t now_ms, uint8_t selected_laps)
{
    uint32_t burst_ms = (uint32_t)selected_laps * 300u;
    uint32_t phase = (uint32_t)(now_ms - s_display_started_ms) %
                     (burst_ms + 900u);
    return (phase < burst_ms && (phase % 300u) < 100u) ? 1u : 0u;
}

uint8_t Competition_IO_Tick(uint32_t now_ms, uint8_t selected_laps)
{
    uint8_t events = 0u;
    uint8_t led_on;
    uint32_t phase = (uint32_t)(now_ms - s_display_started_ms);

    if (Competition_Button_Update(&s_mode,
                                  Drv_Gpio_ReadActive(&k_mode_button), now_ms)) {
        events |= COMP_IO_EVENT_MODE;
    }
    if (Competition_Button_Update(&s_start,
                                  Drv_Gpio_ReadActive(&k_start_button), now_ms)) {
        events |= COMP_IO_EVENT_START;
    }

    if (time_before(now_ms, s_blocked_until_ms)) {
        led_on = ((now_ms / 80u) & 1u) ? 1u : 0u;
    } else if (s_display == COMP_DISPLAY_RUN) {
        led_on = 1u;
    } else if (s_display == COMP_DISPLAY_DONE) {
        phase %= 1800u;
        led_on = (phase < 1000u && (phase % 400u) < 220u) ? 1u : 0u;
    } else if (s_display == COMP_DISPLAY_FAULT) {
        phase %= 1000u;
        led_on = (phase < 500u && (phase % 160u) < 80u) ? 1u : 0u;
    } else {
        led_on = idle_led(now_ms, selected_laps);
    }
    Drv_Gpio_WriteActive(&k_status_led, led_on);
    return events;
}
