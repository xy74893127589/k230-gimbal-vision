#include "app_state.h"
#include "app_shared.h"
#include "bsp_motor.h"
#include "chassis.h"
#include "competition_button.h"
#include "competition_io.h"
#include "competition_mission.h"
#include "telemetry.h"
#include "car_tuning.h"

static uint8_t s_selected_laps = 1u;

AppState_t App_GetState(void)
{
    return App_Shared_Get()->state;
}

void App_State_Set(AppState_t state)
{
    AppContext_t *ctx = App_Shared_Get();

    App_Shared_SetState(state);
    if (state != APP_STATE_RUN) {
        Control_Chassis_ClearDebugDuty(&ctx->chassis);
        Control_Chassis_SetTargetSpeeds(&ctx->chassis, 0.0f, 0.0f);
        BSP_Motor_SetDuty(0, 0);
        BSP_Motor_SetDuty(1, 0);
    }
}

void App_State_Init(void)
{
    Competition_Mission_Init();
    Competition_IO_Init(0u);
    App_State_Set(APP_STATE_IDLE);
}

static void stop_run(CompetitionStopReason reason, uint32_t now_ms)
{
    Competition_Mission_Stop(reason);
    App_State_Set(APP_STATE_IDLE);
    Competition_IO_SetDisplay(COMP_DISPLAY_IDLE, now_ms);
}

static void start_run(AppContext_t *ctx, uint32_t now_ms)
{
    ControlPose2D_t zero_pose = { 0.0f, 0.0f, 0.0f };

    Control_Chassis_ClearDebugDuty(&ctx->chassis);
    if (!ctx->imu_ready) {
        Competition_IO_NotifyBlocked(now_ms);
        return;
    }
    Control_Chassis_ResetOdometry(&ctx->chassis, zero_pose);
    if (!Competition_Mission_Start(s_selected_laps, now_ms, ctx->yaw_deg)) {
        Competition_IO_NotifyBlocked(now_ms);
        return;
    }
    App_State_Set(APP_STATE_RUN);
    Competition_IO_SetDisplay(COMP_DISPLAY_RUN, now_ms);
}

void App_State_Tick(uint32_t now_ms)
{
    AppContext_t *ctx = App_Shared_Get();
    TelemetryDutyRequest_t duty;
    uint8_t io_events = Competition_IO_Tick(now_ms, s_selected_laps);
    uint8_t stop_request = Telemetry_ConsumeStopRequest();
    uint8_t start_request = Telemetry_ConsumeStartRequest();

    if (CarTuning_ConsumeStopRequest()) stop_request = 1u;
    if (CarTuning_ConsumeStartRequest()) start_request = 1u;

    if ((io_events & COMP_IO_EVENT_START) != 0u) {
        if (ctx->state == APP_STATE_RUN) {
            stop_request = 1u;
        } else {
            start_request = 1u;
        }
    }

    if (stop_request && ctx->state == APP_STATE_RUN) {
        stop_run(COMP_STOP_MANUAL, now_ms);
    }

    if (Telemetry_ConsumeDutyRequest(&duty)) {
        if (ctx->state == APP_STATE_RUN) {
            stop_run(COMP_STOP_MANUAL, now_ms);
        }
        App_State_Set(APP_STATE_IDLE);
        Control_Chassis_SetDebugDuty(&ctx->chassis, duty.left_pwm,
                                     duty.right_pwm, now_ms, duty.hold_ms);
    }

    if (ctx->state == APP_STATE_IDLE &&
        (io_events & COMP_IO_EVENT_MODE) != 0u) {
        s_selected_laps = Competition_SelectNextLap(s_selected_laps);
        Competition_IO_SelectionChanged(now_ms);
    }

    if (start_request && ctx->state == APP_STATE_IDLE) {
        start_run(ctx, now_ms);
    }
}
