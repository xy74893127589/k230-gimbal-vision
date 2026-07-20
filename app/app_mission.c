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
#include "car_tuning.h"
#include "pid.h"
#include <string.h>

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

static uint8_t in_range(float value, float minimum, float maximum)
{
    return (value == value && value >= minimum && value <= maximum) ? 1u : 0u;
}

static uint8_t apply_tuning_value(AppContext_t *ctx, const char *name,
                                  float value)
{
    CompetitionRuntimeConfig config;

    if (strcmp(name, "speed_kp") == 0 || strcmp(name, "speed_ki") == 0 ||
        strcmp(name, "speed_kd") == 0) {
        float kp = ctx->chassis.pid_left.kp;
        float ki = ctx->chassis.pid_left.ki;
        float kd = ctx->chassis.pid_left.kd;
        if (strcmp(name, "speed_kp") == 0) {
            if (!in_range(value, 0.0f, 30.0f)) return 0u;
            kp = value;
        } else if (strcmp(name, "speed_ki") == 0) {
            if (!in_range(value, 0.0f, 5.0f)) return 0u;
            ki = value;
        } else {
            if (!in_range(value, 0.0f, 10.0f)) return 0u;
            kd = value;
        }
        PID_SetGains(&ctx->chassis.pid_left, kp, ki, kd);
        PID_SetGains(&ctx->chassis.pid_right, kp, ki, kd);
        PID_Reset(&ctx->chassis.pid_left);
        PID_Reset(&ctx->chassis.pid_right);
        return 1u;
    }

    Competition_Controller_GetConfig(&s_controller, &config);
    if (strcmp(name, "line_kp") == 0) config.line_kp = value;
    else if (strcmp(name, "line_kd") == 0) config.line_kd = value;
    else if (strcmp(name, "straight_speed") == 0) config.straight_speed_cm_s = value;
    else if (strcmp(name, "corner_speed_min") == 0) config.corner_speed_min_cm_s = value;
    else if (strcmp(name, "turn_limit") == 0) config.turn_limit_pulses = value;
    else if (strcmp(name, "bias_reduction") == 0) config.bias_speed_reduction_cm_s = value;
    else if (strcmp(name, "hit_reduction") == 0) config.hit_speed_reduction_cm_s = value;
    else if (strcmp(name, "search_speed") == 0) config.search_speed_cm_s = value;
    else if (strcmp(name, "search_turn") == 0) config.search_turn_pulses = value;
    else if (strcmp(name, "corner_speed") == 0) config.corner_speed_cm_s = value;
    else if (strcmp(name, "corner_turn") == 0) config.corner_turn_pulses = value;
    else if (strcmp(name, "corner_exit_bias") == 0) config.corner_exit_bias_abs = value;
    else if (strcmp(name, "corner_min_hold_ms") == 0) config.corner_min_hold_ms = (uint32_t)(value + 0.5f);
    else if (strcmp(name, "corner_exit_stable_ms") == 0) config.corner_exit_stable_ms = (uint32_t)(value + 0.5f);
    else if (strcmp(name, "corner_max_hold_ms") == 0) config.corner_max_hold_ms = (uint32_t)(value + 0.5f);
    else if (strcmp(name, "line_lost_stop_ms") == 0) config.line_lost_stop_ms = (uint32_t)(value + 0.5f);
    else if (strcmp(name, "max_target_pulses") == 0) config.max_target_pulses = value;
    else return 0u;
    return Competition_Controller_SetConfig(&s_controller, &config);
}

static void apply_pending_tuning(AppContext_t *ctx)
{
    CarTuningSetRequest request;

    if (CarTuning_ConsumeSetRequest(&request)) {
        uint8_t accepted = apply_tuning_value(
            ctx, request.name, request.value);
        CarTuning_ReportSet(request.sequence, request.name,
                            request.value, accepted);
    }
}

void App_Mission_GetTuningSnapshot(CarTuningSnapshot *snapshot)
{
    AppContext_t *ctx = App_Shared_Get();
    const ControlLineTrackInfo_t *line_info = Control_LineTracker_GetInfo();

    if (snapshot == 0) return;
    memset(snapshot, 0, sizeof(*snapshot));
    snapshot->state = ctx->state_id;
    snapshot->on_line = line_info->on_line;
    snapshot->corner_active = s_controller.corner_active;
    snapshot->completed_laps = s_controller.completed_laps;
    snapshot->target_laps = s_controller.target_laps;
    snapshot->stop_reason = (uint8_t)s_controller.stop_reason;
    snapshot->target_left = ctx->chassis.target_speed_left;
    snapshot->measured_left = ctx->chassis.measured_speed_left;
    snapshot->output_left = ctx->chassis.pid_left.last_output;
    snapshot->target_right = ctx->chassis.target_speed_right;
    snapshot->measured_right = ctx->chassis.measured_speed_right;
    snapshot->output_right = ctx->chassis.pid_right.last_output;
    snapshot->line_bias = line_info->bias;
    snapshot->line_turn = ctx->line_turn;
    snapshot->yaw_deg = ctx->yaw_deg;
    snapshot->yaw_progress_deg = s_controller.yaw_progress_deg;
    snapshot->distance_cm = ctx->chassis.segment_dist_cm;
    snapshot->speed_kp = ctx->chassis.pid_left.kp;
    snapshot->speed_ki = ctx->chassis.pid_left.ki;
    snapshot->speed_kd = ctx->chassis.pid_left.kd;
    Competition_Controller_GetConfig(&s_controller, &snapshot->competition);
}

void App_Mission_Tick(uint32_t now_ms)
{
    AppContext_t *ctx = App_Shared_Get();

    apply_pending_tuning(ctx);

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
