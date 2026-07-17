#include "gimbal_app.h"

#include "FreeRTOS.h"
#include "gimbal_board.h"
#include "gimbal_config.h"
#include "gimbal_motion.h"
#include "k230_protocol.h"
#include "task.h"

#define GIMBAL_TASK_STACK_WORDS 384u

volatile uint32_t g_tick_ms;

static K230ProtocolParser s_parser;
static GimbalMotion s_motion;
static volatile K230TrackingCommand s_latest_command;
static volatile uint32_t s_last_command_ms;
static volatile bool s_command_pending;
static volatile bool s_received_any_command;

static StaticTask_t s_gimbal_task_tcb;
static StackType_t s_gimbal_task_stack[GIMBAL_TASK_STACK_WORDS];

static void on_k230_rx_byte(uint8_t byte)
{
    K230TrackingCommand command;

    if (K230Protocol_PushByte(&s_parser, byte, &command)) {
        s_latest_command = command;
        s_last_command_ms = g_tick_ms;
        s_received_any_command = true;
        s_command_pending = true;
    }
}

static bool take_latest_command(K230TrackingCommand *command)
{
    bool available;

    taskENTER_CRITICAL();
    available = s_command_pending;
    if (available) {
        *command = s_latest_command;
        s_command_pending = false;
    }
    taskEXIT_CRITICAL();
    return available;
}

static void gimbal_task(void *argument)
{
    TickType_t last_wake = xTaskGetTickCount();
    (void)argument;

    for (;;) {
        K230TrackingCommand command;
        uint32_t now = (uint32_t)xTaskGetTickCount();
        bool timed_out;

        g_tick_ms = now;
        if (take_latest_command(&command)) {
            if (command.target_valid) {
                GimbalMotion_SetNormalizedCommand(
                    &s_motion, command.yaw_rate, command.pitch_rate, true);
            } else {
                GimbalMotion_EmergencyStop(&s_motion);
                GimbalBoard_EmergencyStop();
            }
        }

        timed_out = !s_received_any_command ||
            ((uint32_t)(now - s_last_command_ms) >
             GIMBAL_COMMAND_TIMEOUT_MS);
        if (timed_out || !GimbalBoard_PinsConfigured()) {
            GimbalMotion_EmergencyStop(&s_motion);
            GimbalBoard_EmergencyStop();
        } else {
            GimbalMotion_Tick(&s_motion, GIMBAL_CONTROL_PERIOD_MS);
            GimbalBoard_SetAxisRates(s_motion.current_x_hz,
                                     s_motion.current_y_hz);
        }

        vTaskDelayUntil(&last_wake,
                        pdMS_TO_TICKS(GIMBAL_CONTROL_PERIOD_MS));
    }
}

void GimbalApp_Init(void)
{
    g_tick_ms = 0u;
    s_last_command_ms = 0u;
    s_command_pending = false;
    s_received_any_command = false;
    K230Protocol_Init(&s_parser);
    GimbalMotion_Init(&s_motion);
    GimbalBoard_SetRxCallback(on_k230_rx_byte);
    GimbalBoard_Init();
}

void GimbalApp_StartTasks(void)
{
    TaskHandle_t task = xTaskCreateStatic(
        gimbal_task,
        "gimbal",
        GIMBAL_TASK_STACK_WORDS,
        NULL,
        3u,
        s_gimbal_task_stack,
        &s_gimbal_task_tcb);

    configASSERT(task != NULL);
}
