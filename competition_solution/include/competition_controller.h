#ifndef COMPETITION_CONTROLLER_H
#define COMPETITION_CONTROLLER_H

#include <stdint.h>

typedef enum {
    COMP_STOP_NONE = 0,
    COMP_STOP_COMPLETE,
    COMP_STOP_TIMEOUT,
    COMP_STOP_LINE_LOST,
    COMP_STOP_CORNER,
    COMP_STOP_IMU,
    COMP_STOP_MANUAL
} CompetitionStopReason;

typedef struct {
    uint32_t now_ms;
    float yaw_deg;
    float distance_cm;
    float bias;
    float last_bias;
    uint8_t bits;
    uint8_t on_line;
    uint8_t imu_ready;
} CompetitionControllerInput;

typedef struct {
    float left_target;
    float right_target;
    float turn;
    float base_cm_s;
    float yaw_progress_deg;
    uint8_t completed_laps;
    uint8_t corner_active;
    int8_t yaw_direction;
    CompetitionStopReason stop_reason;
} CompetitionControllerOutput;

typedef struct {
    float straight_speed_cm_s;
    float corner_speed_min_cm_s;
    float search_speed_cm_s;
    float max_target_pulses;
    float line_kp;
    float line_kd;
    float turn_limit_pulses;
    float search_turn_pulses;
    float bias_speed_reduction_cm_s;
    float hit_speed_reduction_cm_s;
    float corner_exit_bias_abs;
    float corner_speed_cm_s;
    float corner_turn_pulses;
    uint32_t corner_min_hold_ms;
    uint32_t corner_exit_stable_ms;
    uint32_t corner_max_hold_ms;
    uint32_t line_lost_stop_ms;
} CompetitionRuntimeConfig;

typedef struct {
    uint32_t start_ms;
    uint32_t lost_since_ms;
    uint32_t corner_start_ms;
    uint32_t corner_centered_since_ms;
    float last_yaw_deg;
    float yaw_learning_deg;
    float yaw_progress_deg;
    float previous_bias;
    uint8_t target_laps;
    uint8_t completed_laps;
    uint8_t quarter_count;
    uint8_t running;
    uint8_t lost_active;
    uint8_t bias_valid;
    uint8_t corner_active;
    uint8_t corner_centered_active;
    int8_t yaw_direction;
    CompetitionStopReason stop_reason;
    CompetitionRuntimeConfig config;
} CompetitionController;

void Competition_Controller_DefaultConfig(CompetitionRuntimeConfig *config);
uint8_t Competition_Controller_ValidateConfig(
    const CompetitionRuntimeConfig *config);
uint8_t Competition_Controller_SetConfig(
    CompetitionController *controller,
    const CompetitionRuntimeConfig *config);
void Competition_Controller_GetConfig(
    const CompetitionController *controller,
    CompetitionRuntimeConfig *config);
void Competition_Controller_Init(CompetitionController *controller);
uint8_t Competition_Controller_Start(CompetitionController *controller,
                                     uint8_t target_laps, uint32_t now_ms,
                                     float yaw_deg);
void Competition_Controller_Stop(CompetitionController *controller,
                                 CompetitionStopReason reason);
void Competition_Controller_Update(CompetitionController *controller,
                                   const CompetitionControllerInput *input,
                                   CompetitionControllerOutput *output);
float Competition_YawDelta(float current_deg, float previous_deg);

#endif
