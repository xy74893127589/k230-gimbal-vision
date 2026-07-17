#include "app_mission.h"
#include "app_main.h"
#include "app_shared.h"
#include "app_state.h"
#include "car_turn_link.h"
#include "chassis.h"
#include "competition_config.h"
#include "competition_controller.h"
#include "competition_io.h"
#include "competition_mission.h"
#include "line_tracker.h"

static CompetitionController s_controller;

void Competition_Mission_Init(void)
{
    Competition_Controller_Init(&s_controller);
}

uint8_t Competition_Mission_Start(uint8_t laps, uint32_t now_ms, float yaw_deg)
{
    return Competition_Controller_Start(&s_controller, laps, now_ms, yaw_deg);
}

void Competition_Mission_Stop(CompetitionStopReason reason)
{
    Competition_Controller_Stop(&s_controller, reason);
}

CompetitionStopReason Competition_Mission_GetStopReason(void)
{
    return s_controller.stop_reason;
}

void App_Mission_Tick(uint32_t now_ms)
{
    AppContext_t *ctx = App_Shared_Get();

    if (ctx->state == APP_STATE_RUN) {
        CompetitionControllerInput input;
        CompetitionControllerOutput output;
        const ControlLineTrackInfo_t *line_info;

        (void)Control_LineTracker_Update();
        line_info = Control_LineTracker_GetInfo();
        input.now_ms = now_ms;
        input.yaw_deg = ctx->yaw_deg;
        input.distance_cm = ctx->chassis.segment_dist_cm;
        input.bias = line_info->bias;
        input.last_bias = line_info->last_bias;
        input.bits = line_info->bits;
        input.on_line = line_info->on_line;
        input.imu_ready = ctx->imu_ready;

        Competition_Controller_Update(&s_controller, &input, &output);
        {
            int8_t direction = output.yaw_direction;
            if (direction == 0) {
                direction = (ctx->gz_dps < 0.0f) ? -1 :
                            COMP_CAR_TURN_DIRECTION_FALLBACK;
            }
            CarTurnLink_Update(
                (output.stop_reason == COMP_STOP_NONE) ?
                    output.corner_active : 0u,
                direction, ctx->gz_dps, now_ms);
        }
        ctx->line_turn = output.turn;
        if (output.stop_reason != COMP_STOP_NONE) {
            Control_Chassis_SetTargetSpeeds(&ctx->chassis, 0.0f, 0.0f);
            App_State_Set(APP_STATE_IDLE);
            Competition_IO_SetDisplay(
                (output.stop_reason == COMP_STOP_COMPLETE) ?
                    COMP_DISPLAY_DONE : COMP_DISPLAY_FAULT,
                now_ms);
        } else {
            Control_Chassis_SetTargetSpeeds(&ctx->chassis,
                                            output.left_target,
                                            output.right_target);
        }
    } else {
        CarTurnLink_Update(0u, 0, 0.0f, now_ms);
        ctx->line_turn = 0.0f;
        Control_Chassis_SetTargetSpeeds(&ctx->chassis, 0.0f, 0.0f);
    }
}
