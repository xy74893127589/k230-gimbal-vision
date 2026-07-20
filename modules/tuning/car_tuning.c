#include "car_tuning.h"

#include "drv_uart.h"
#include "ti_msp_dl_config.h"
#include <stdlib.h>
#include <string.h>
#include <stdio.h>
#include <stdarg.h>

#define RX_LINE_CAPACITY 128u
#define TUNING_TELEMETRY_PERIOD_MS 50u

typedef struct {
    const char *name;
    float value;
    float minimum;
    float maximum;
} ConfigLine;

static const DrvUartPort k_tune_uart = {
    UART_TUNE_INST, UART_TUNE_INST_INT_IRQN
};
static volatile char s_rx_line[RX_LINE_CAPACITY];
static volatile uint16_t s_rx_index;
static volatile uint8_t s_line_ready;
static volatile uint8_t s_set_pending;
static volatile uint8_t s_start_pending;
static volatile uint8_t s_stop_pending;
static CarTuningSetRequest s_set_request;
static uint8_t s_get_pending;
static uint32_t s_get_sequence;
static uint8_t s_ack_pending;
static uint8_t s_ack_accepted;
static uint32_t s_ack_sequence;
static char s_ack_name[CAR_TUNING_NAME_MAX];
static float s_ack_value;
static uint32_t s_last_telemetry_ms;
static uint8_t s_telemetry_primed;

static void send_text(const char *text)
{
    Drv_Uart_WriteBlocking(
        &k_tune_uart, (const uint8_t *)text, (uint16_t)strlen(text));
}

static void send_format(const char *format, ...)
{
    char buffer[256];
    va_list args;
    int length;

    va_start(args, format);
    length = vsnprintf(buffer, sizeof(buffer), format, args);
    va_end(args);
    if (length > 0) {
        uint16_t bounded = (length < (int)sizeof(buffer)) ?
                           (uint16_t)length : (uint16_t)(sizeof(buffer) - 1u);
        Drv_Uart_WriteBlocking(&k_tune_uart, (const uint8_t *)buffer, bounded);
    }
}

static uint8_t parse_u32(const char *text, uint32_t *value)
{
    char *end = 0;
    unsigned long parsed;
    if (text == 0 || value == 0) return 0u;
    parsed = strtoul(text, &end, 10);
    if (end == text || *end != 0) return 0u;
    *value = (uint32_t)parsed;
    return 1u;
}

static uint8_t parse_float(const char *text, float *value)
{
    char *end = 0;
    float parsed;
    if (text == 0 || value == 0) return 0u;
    parsed = strtof(text, &end);
    if (end == text || *end != 0 || parsed != parsed) return 0u;
    *value = parsed;
    return 1u;
}

static void parse_line(char *line)
{
    if (strcmp(line, "$GET") == 0) {
        s_get_pending = 1u;
        s_get_sequence++;
        return;
    }
    if (strcmp(line, "$START") == 0) {
        s_start_pending = 1u;
        send_text("$ACKCMD,start\r\n");
        return;
    }
    if (strcmp(line, "$STOP") == 0) {
        s_stop_pending = 1u;
        send_text("$ACKCMD,stop\r\n");
        return;
    }
    if (strncmp(line, "$SET,", 5u) == 0) {
        char *sequence_text = line + 5;
        char *name = strchr(sequence_text, ',');
        char *value_text;
        CarTuningSetRequest request;

        if (name == 0) {
            send_text("$ERR,0,parse\r\n");
            return;
        }
        *name++ = 0;
        value_text = strchr(name, ',');
        if (value_text == 0) {
            send_text("$ERR,0,parse\r\n");
            return;
        }
        *value_text++ = 0;
        if (!parse_u32(sequence_text, &request.sequence) ||
            !parse_float(value_text, &request.value) ||
            strlen(name) == 0u || strlen(name) >= sizeof(request.name)) {
            send_text("$ERR,0,parse\r\n");
            return;
        }
        strncpy(request.name, name, sizeof(request.name));
        request.name[sizeof(request.name) - 1u] = 0;
        if (s_set_pending) {
            send_format("$ERR,%lu,busy\r\n",
                        (unsigned long)request.sequence);
            return;
        }
        s_set_request = request;
        s_set_pending = 1u;
        return;
    }
    send_text("$ERR,0,unknown\r\n");
}

static void process_received_line(void)
{
    char line[RX_LINE_CAPACITY];

    if (!s_line_ready) return;
    __disable_irq();
    memcpy(line, (const void *)s_rx_line, sizeof(line));
    s_line_ready = 0u;
    __enable_irq();
    line[sizeof(line) - 1u] = 0;
    parse_line(line);
}

static void emit_config_line(const ConfigLine *line)
{
    send_format("$C,%s,%.4f,%.4f,%.4f\r\n", line->name, line->value,
                line->minimum, line->maximum);
}

static void emit_config(const CarTuningSnapshot *snapshot)
{
    const CompetitionRuntimeConfig *c = &snapshot->competition;
    ConfigLine lines[] = {
        {"speed_kp", snapshot->speed_kp, 0.0f, 30.0f},
        {"speed_ki", snapshot->speed_ki, 0.0f, 5.0f},
        {"speed_kd", snapshot->speed_kd, 0.0f, 10.0f},
        {"line_kp", c->line_kp, 0.0f, 40.0f},
        {"line_kd", c->line_kd, 0.0f, 30.0f},
        {"straight_speed", c->straight_speed_cm_s, 5.0f, 60.0f},
        {"corner_speed_min", c->corner_speed_min_cm_s, 5.0f, 40.0f},
        {"turn_limit", c->turn_limit_pulses, 1.0f, 25.0f},
        {"bias_reduction", c->bias_speed_reduction_cm_s, 0.0f, 25.0f},
        {"hit_reduction", c->hit_speed_reduction_cm_s, 0.0f, 10.0f},
        {"search_speed", c->search_speed_cm_s, 5.0f, 35.0f},
        {"search_turn", c->search_turn_pulses, 1.0f, 20.0f},
        {"corner_speed", c->corner_speed_cm_s, 5.0f, 35.0f},
        {"corner_turn", c->corner_turn_pulses, 1.0f, 20.0f},
        {"corner_exit_bias", c->corner_exit_bias_abs, 0.05f, 1.0f},
        {"corner_min_hold_ms", (float)c->corner_min_hold_ms, 50.0f, 1000.0f},
        {"corner_exit_stable_ms", (float)c->corner_exit_stable_ms, 20.0f, 500.0f},
        {"corner_max_hold_ms", (float)c->corner_max_hold_ms, 50.0f, 3000.0f},
        {"line_lost_stop_ms", (float)c->line_lost_stop_ms, 100.0f, 3000.0f},
        {"max_target_pulses", c->max_target_pulses, 5.0f, 40.0f},
    };
    uint32_t i;

    send_format("$CFGSTART,%lu,%u\r\n", (unsigned long)s_get_sequence,
                (unsigned)(sizeof(lines) / sizeof(lines[0])));
    for (i = 0u; i < sizeof(lines) / sizeof(lines[0]); ++i) {
        emit_config_line(&lines[i]);
    }
    send_format("$CFGEND,%lu\r\n", (unsigned long)s_get_sequence);
}

static void emit_telemetry(uint32_t now_ms,
                           const CarTuningSnapshot *snapshot)
{
    send_format(
        "$T,%lu,%u,%.3f,%.3f,%.3f,%.3f,%.3f,%.3f,%.4f,%.4f,%.3f,%.2f,%.2f,%u,%u,%u,%u,%u\r\n",
        (unsigned long)now_ms, (unsigned)snapshot->state,
        snapshot->target_left, snapshot->measured_left, snapshot->output_left,
        snapshot->target_right, snapshot->measured_right,
        snapshot->output_right, snapshot->line_bias, snapshot->line_turn,
        snapshot->yaw_deg, snapshot->yaw_progress_deg, snapshot->distance_cm,
        (unsigned)snapshot->on_line, (unsigned)snapshot->corner_active,
        (unsigned)snapshot->completed_laps, (unsigned)snapshot->target_laps,
        (unsigned)snapshot->stop_reason);
}

void CarTuning_Init(void)
{
    s_rx_index = 0u;
    s_line_ready = 0u;
    s_set_pending = 0u;
    s_start_pending = 0u;
    s_stop_pending = 0u;
    s_get_pending = 1u;
    s_get_sequence = 0u;
    s_ack_pending = 0u;
    s_last_telemetry_ms = 0u;
    s_telemetry_primed = 0u;
    Drv_Uart_EnableRxInterrupt(&k_tune_uart);
    send_text("$HELLO,2025e-car,1\r\n");
}

void CarTuning_Service(uint32_t now_ms, const CarTuningSnapshot *snapshot)
{
    process_received_line();
    if (s_ack_pending) {
        send_format(s_ack_accepted ? "$ACK,%lu,%s,%.4f\r\n" :
                                     "$REJECT,%lu,%s,%.4f\r\n",
                    (unsigned long)s_ack_sequence, s_ack_name, s_ack_value);
        s_ack_pending = 0u;
    }
    if (snapshot == 0) return;
    if (s_get_pending) {
        emit_config(snapshot);
        s_get_pending = 0u;
    }
    if (!s_telemetry_primed ||
        (uint32_t)(now_ms - s_last_telemetry_ms) >=
            TUNING_TELEMETRY_PERIOD_MS) {
        s_telemetry_primed = 1u;
        s_last_telemetry_ms = now_ms;
        emit_telemetry(now_ms, snapshot);
    }
}

uint8_t CarTuning_ConsumeSetRequest(CarTuningSetRequest *request)
{
    if (!s_set_pending) return 0u;
    if (request != 0) *request = s_set_request;
    s_set_pending = 0u;
    return 1u;
}

uint8_t CarTuning_ConsumeStartRequest(void)
{
    uint8_t pending = s_start_pending;
    s_start_pending = 0u;
    return pending;
}

uint8_t CarTuning_ConsumeStopRequest(void)
{
    uint8_t pending = s_stop_pending;
    s_stop_pending = 0u;
    return pending;
}

void CarTuning_ReportSet(uint32_t sequence, const char *name,
                         float value, uint8_t accepted)
{
    s_ack_sequence = sequence;
    s_ack_value = value;
    s_ack_accepted = accepted ? 1u : 0u;
    strncpy(s_ack_name, name ? name : "unknown", sizeof(s_ack_name));
    s_ack_name[sizeof(s_ack_name) - 1u] = 0;
    s_ack_pending = 1u;
    if (accepted) s_get_pending = 1u;
}

void UART_TUNE_INST_IRQHandler(void)
{
    uint8_t byte;

    if (!Drv_Uart_ReadIrqByte(&k_tune_uart, &byte)) return;
    if (s_line_ready) return;
    if (byte == '\n') {
        s_rx_line[s_rx_index] = 0;
        s_rx_index = 0u;
        s_line_ready = 1u;
    } else if (byte != '\r') {
        if (s_rx_index < RX_LINE_CAPACITY - 1u) {
            s_rx_line[s_rx_index++] = (char)byte;
        } else {
            s_rx_index = 0u;
        }
    }
}
