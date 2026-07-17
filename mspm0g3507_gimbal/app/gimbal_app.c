#include "gimbal_app.h"

#include "FreeRTOS.h"
#include "car_turn_protocol.h"
#include "corner_stabilizer.h"
#include "gimbal_board.h"
#include "gimbal_config.h"
#include "gimbal_motion.h"
#include "k230_protocol.h"
#include "mpu6050.h"
#include "mpu6050_bus.h"
#include "task.h"

#define GIMBAL_TASK_STACK_WORDS 384u

volatile uint32_t g_tick_ms;

static K230ProtocolParser s_parser;
static CarTurnParser s_car_parser;
static GimbalMotion s_motion;
static CornerStabilizer s_corner_stabilizer;
static Mpu6050 s_mpu6050;
static volatile K230TrackingCommand s_latest_command;
static volatile CarTurnCommand s_latest_car_command;
static volatile uint32_t s_last_command_ms;
static volatile uint32_t s_last_car_command_ms;
static volatile bool s_command_pending;
static volatile bool s_car_command_pending;
static volatile bool s_received_any_command;
static volatile bool s_received_any_car_command;
static bool s_visual_target_valid;
static bool s_received_valid_visual;
static uint32_t s_last_valid_visual_ms;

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

static void on_car_rx_byte(uint8_t byte)
{
    CarTurnCommand command;

    if (CarTurnProtocol_PushByte(&s_car_parser, byte, &command)) {
        s_latest_car_command = command;
        s_last_car_command_ms = g_tick_ms;
        s_received_any_car_command = true;
        s_car_command_pending = true;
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

static bool take_latest_car_command(CarTurnCommand *command)
{
    bool available;

    taskENTER_CRITICAL();
    available = s_car_command_pending;
    if (available) {
        *command = s_latest_car_command;
        s_car_command_pending = false;
    }
    taskEXIT_CRITICAL();
    return available;
}

static void mpu_calibration_delay(void)
{
    g_tick_ms = (uint32_t)xTaskGetTickCount();
    vTaskDelay(pdMS_TO_TICKS(GIMBAL_MPU_SAMPLE_PERIOD_MS));
}

static bool initialize_mpu6050(void)
{
    if (!GimbalBoard_PinsConfigured()) {
        return false;
    }

    vTaskDelay(pdMS_TO_TICKS(100u));
    if (!Mpu6050_Init(&s_mpu6050)) {
        return false;
    }
    vTaskDelay(pdMS_TO_TICKS(50u));
    return Mpu6050_CalibrateGyroZ(
        &s_mpu6050, GIMBAL_MPU_CALIBRATION_SAMPLES,
        mpu_calibration_delay);
}

static void gimbal_task(void *argument)
{
    TickType_t last_wake;
    CarTurnCommand car_command = {0};
    bool mpu_ready;
    (void)argument;

    mpu_ready = initialize_mpu6050();
    last_wake = xTaskGetTickCount();

    for (;;) {
        K230TrackingCommand command;
        uint32_t now = (uint32_t)xTaskGetTickCount();
        bool vision_link_fresh;
        bool car_link_fresh;
        bool corner_active;
        bool corner_visual_hold;
        bool gyro_valid = false;
        float gyro_z_dps = 0.0f;
        int32_t yaw_assist_hz;

        g_tick_ms = now;
        if (take_latest_command(&command)) {
            if (command.target_valid) {
                GimbalMotion_SetNormalizedCommand(
                    &s_motion, command.yaw_rate, command.pitch_rate, true);
                s_visual_target_valid = true;
                s_received_valid_visual = true;
                s_last_valid_visual_ms = now;
            } else {
                s_visual_target_valid = false;
                GimbalMotion_SetNormalizedCommand(&s_motion, 0, 0, false);
            }
        }
        (void)take_latest_car_command(&car_command);

        vision_link_fresh = s_received_any_command &&
            ((uint32_t)(now - s_last_command_ms) <=
             GIMBAL_COMMAND_TIMEOUT_MS);
        car_link_fresh = s_received_any_car_command &&
            ((uint32_t)(now - s_last_car_command_ms) <=
             GIMBAL_CAR_COMMAND_TIMEOUT_MS);
        corner_active = car_link_fresh && car_command.corner_active;

        if (mpu_ready) {
            gyro_valid = Mpu6050_ReadGyroZ(&s_mpu6050, &gyro_z_dps);
            gyro_z_dps *= GIMBAL_MPU_Z_SIGN;
        }
        if (!corner_active) {
            car_command.corner_active = false;
        }
        yaw_assist_hz = CornerStabilizer_Update(
            &s_corner_stabilizer, &car_command,
            gyro_valid, gyro_z_dps, GIMBAL_CONTROL_PERIOD_MS);
        GimbalMotion_SetYawAssist(&s_motion, yaw_assist_hz);

        corner_visual_hold = corner_active && s_received_valid_visual &&
            ((uint32_t)(now - s_last_valid_visual_ms) <=
             GIMBAL_CORNER_VISION_HOLD_MS);

        if (!GimbalBoard_PinsConfigured() ||
            ((!vision_link_fresh || !s_visual_target_valid) &&
             !corner_visual_hold)) {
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
    s_last_car_command_ms = 0u;
    s_command_pending = false;
    s_car_command_pending = false;
    s_received_any_command = false;
    s_received_any_car_command = false;
    s_visual_target_valid = false;
    s_received_valid_visual = false;
    s_last_valid_visual_ms = 0u;
    K230Protocol_Init(&s_parser);
    CarTurnProtocol_Init(&s_car_parser);
    GimbalMotion_Init(&s_motion);
    CornerStabilizer_Init(&s_corner_stabilizer);
    Mpu6050_Create(
        &s_mpu6050, Mpu6050Bus_WriteRegister, Mpu6050Bus_ReadRegisters);
    GimbalBoard_SetRxCallback(on_k230_rx_byte);
    GimbalBoard_SetCarRxCallback(on_car_rx_byte);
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
