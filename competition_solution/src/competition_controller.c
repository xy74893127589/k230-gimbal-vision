#include "competition_controller.h"
#include "competition_config.h"
#include <math.h>
#include <string.h>

static float clampf_local(float value, float low, float high)
{
    if (value < low) return low;
    if (value > high) return high;
    return value;
}

static uint8_t count_bits(uint8_t bits)
{
    uint8_t count = 0u;
    bits &= 0x7fu;
    while (bits != 0u) {
        count = (uint8_t)(count + (bits & 1u));
        bits >>= 1;
    }
    return count;
}

static uint8_t yaw_is_valid(float yaw_deg)
{
    return (yaw_deg == yaw_deg && fabsf(yaw_deg) <= COMP_YAW_ABS_MAX_DEG) ?
           1u : 0u;
}

void Competition_Controller_DefaultConfig(CompetitionRuntimeConfig *config)
{
    if (config == 0) return;
    config->straight_speed_cm_s = COMP_STRAIGHT_SPEED_CM_S;
    config->corner_speed_min_cm_s = COMP_CORNER_SPEED_MIN_CM_S;
    config->search_speed_cm_s = COMP_SEARCH_SPEED_CM_S;
    config->max_target_pulses = COMP_MAX_TARGET_PULSES;
    config->line_kp = COMP_LINE_KP;
    config->line_kd = COMP_LINE_KD;
    config->turn_limit_pulses = COMP_TURN_LIMIT_PULSES;
    config->search_turn_pulses = COMP_SEARCH_TURN_PULSES;
    config->bias_speed_reduction_cm_s = COMP_BIAS_SPEED_REDUCTION_CM_S;
    config->hit_speed_reduction_cm_s = COMP_HIT_SPEED_REDUCTION_CM_S;
    config->corner_exit_bias_abs = COMP_CORNER_EXIT_BIAS_ABS;
    config->corner_speed_cm_s = COMP_CORNER_SPEED_CM_S;
    config->corner_turn_pulses = COMP_CORNER_TURN_PULSES;
    config->corner_min_hold_ms = COMP_CORNER_MIN_HOLD_MS;
    config->corner_exit_stable_ms = COMP_CORNER_EXIT_STABLE_MS;
    config->corner_max_hold_ms = COMP_CORNER_MAX_HOLD_MS;
    config->line_lost_stop_ms = COMP_LINE_LOST_STOP_MS;
}

uint8_t Competition_Controller_ValidateConfig(
    const CompetitionRuntimeConfig *config)
{
    if (config == 0) return 0u;
    return (config->straight_speed_cm_s >= 5.0f &&
            config->straight_speed_cm_s <= 60.0f &&
            config->corner_speed_min_cm_s >= 5.0f &&
            config->corner_speed_min_cm_s <= 40.0f &&
            config->corner_speed_min_cm_s <= config->straight_speed_cm_s &&
            config->search_speed_cm_s >= 5.0f &&
            config->search_speed_cm_s <= 35.0f &&
            config->max_target_pulses >= 5.0f &&
            config->max_target_pulses <= 40.0f &&
            config->line_kp >= 0.0f && config->line_kp <= 40.0f &&
            config->line_kd >= 0.0f && config->line_kd <= 30.0f &&
            config->turn_limit_pulses >= 1.0f &&
            config->turn_limit_pulses <= 25.0f &&
            config->search_turn_pulses >= 1.0f &&
            config->search_turn_pulses <= 20.0f &&
            config->bias_speed_reduction_cm_s >= 0.0f &&
            config->bias_speed_reduction_cm_s <= 25.0f &&
            config->hit_speed_reduction_cm_s >= 0.0f &&
            config->hit_speed_reduction_cm_s <= 10.0f &&
            config->corner_exit_bias_abs >= 0.05f &&
            config->corner_exit_bias_abs <= 1.0f &&
            config->corner_speed_cm_s >= 5.0f &&
            config->corner_speed_cm_s <= 35.0f &&
            config->corner_turn_pulses >= 1.0f &&
            config->corner_turn_pulses <= 20.0f &&
            config->corner_min_hold_ms >= 50u &&
            config->corner_min_hold_ms <= 1000u &&
            config->corner_exit_stable_ms >= 20u &&
            config->corner_exit_stable_ms <= 500u &&
            config->corner_max_hold_ms >= config->corner_min_hold_ms &&
            config->corner_max_hold_ms <= 3000u &&
            config->line_lost_stop_ms >= 100u &&
            config->line_lost_stop_ms <= 3000u) ? 1u : 0u;
}

uint8_t Competition_Controller_SetConfig(
    CompetitionController *controller,
    const CompetitionRuntimeConfig *config)
{
    if (controller == 0 || !Competition_Controller_ValidateConfig(config)) {
        return 0u;
    }
    controller->config = *config;
    return 1u;
}

void Competition_Controller_GetConfig(
    const CompetitionController *controller,
    CompetitionRuntimeConfig *config)
{
    if (controller != 0 && config != 0) *config = controller->config;
}

float Competition_YawDelta(float current_deg, float previous_deg)
{
    float delta = current_deg - previous_deg;
    while (delta > 180.0f) delta -= 360.0f;
    while (delta < -180.0f) delta += 360.0f;
    return delta;
}

void Competition_Controller_Init(CompetitionController *controller)
{
    if (controller != 0) {
        memset(controller, 0, sizeof(*controller));
        Competition_Controller_DefaultConfig(&controller->config);
    }
}

uint8_t Competition_Controller_Start(CompetitionController *controller,
                                     uint8_t target_laps, uint32_t now_ms,
                                     float yaw_deg)
{
    CompetitionRuntimeConfig config;

    if (controller == 0) {
        return 0u;
    }
    config = controller->config;
    if (!Competition_Controller_ValidateConfig(&config)) {
        Competition_Controller_DefaultConfig(&config);
    }
    memset(controller, 0, sizeof(*controller));
    controller->config = config;
    if (!yaw_is_valid(yaw_deg)) {
        controller->stop_reason = COMP_STOP_IMU;
        return 0u;
    }
    controller->target_laps = (target_laps < 1u) ? 1u :
                              ((target_laps > 5u) ? 5u : target_laps);
    controller->start_ms = now_ms;
    controller->last_yaw_deg = yaw_deg;
    controller->running = 1u;
#if COMP_YAW_DIRECTION > 0
    controller->yaw_direction = 1;
#elif COMP_YAW_DIRECTION < 0
    controller->yaw_direction = -1;
#endif
    return 1u;
}

void Competition_Controller_Stop(CompetitionController *controller,
                                 CompetitionStopReason reason)
{
    if (controller != 0) {
        controller->running = 0u;
        controller->stop_reason = reason;
    }
}

static void update_yaw(CompetitionController *controller, float yaw_deg)
{
    float delta = Competition_YawDelta(yaw_deg, controller->last_yaw_deg);
    uint8_t learned_now = 0u;
    controller->last_yaw_deg = yaw_deg;

    if (fabsf(delta) > COMP_YAW_MAX_STEP_DEG) {
        Competition_Controller_Stop(controller, COMP_STOP_IMU);
        return;
    }

    if (controller->yaw_direction == 0) {
        controller->yaw_learning_deg += delta;
        if (fabsf(controller->yaw_learning_deg) >= COMP_YAW_LEARN_DEG) {
            controller->yaw_direction =
                (controller->yaw_learning_deg > 0.0f) ? 1 : -1;
            controller->yaw_progress_deg = fabsf(controller->yaw_learning_deg);
            learned_now = 1u;
        }
    }

    if (controller->yaw_direction != 0 && !learned_now) {
        float directed = delta * (float)controller->yaw_direction;
        if (directed >= 0.0f) {
            controller->yaw_progress_deg += directed;
        } else if (directed < -COMP_YAW_REVERSE_NOISE_DEG) {
            float reverse = clampf_local(-directed, 0.0f,
                                         COMP_YAW_REVERSE_MAX_DEG);
            controller->yaw_progress_deg =
                clampf_local(controller->yaw_progress_deg - reverse,
                             0.0f, controller->yaw_progress_deg);
        }
    }
}

static void update_laps(CompetitionController *controller,
                        uint32_t elapsed_ms, float distance_cm)
{
    const float quarter_deg = COMP_LAP_YAW_DEG * 0.25f;

    while (controller->quarter_count < 20u &&
           controller->yaw_progress_deg >=
               quarter_deg * (float)(controller->quarter_count + 1u)) {
        ++controller->quarter_count;
    }

    while (controller->completed_laps < controller->target_laps) {
        uint8_t next_lap = (uint8_t)(controller->completed_laps + 1u);
        if (controller->quarter_count < (uint8_t)(next_lap * 4u) ||
            controller->yaw_progress_deg < COMP_LAP_YAW_DEG * (float)next_lap ||
            elapsed_ms < COMP_MIN_LAP_TIME_MS * (uint32_t)next_lap ||
            distance_cm < COMP_MIN_LAP_DISTANCE_CM * (float)next_lap) {
            break;
        }
        controller->completed_laps = next_lap;
    }

    if (controller->completed_laps >= controller->target_laps) {
        Competition_Controller_Stop(controller, COMP_STOP_COMPLETE);
    }
}

static void set_wheel_targets(const CompetitionRuntimeConfig *config,
                              float base_cm_s, float turn,
                              CompetitionControllerOutput *output)
{
    float left_base = base_cm_s * COMP_LEFT_PULSES_PER_CM / 100.0f;
    float right_base = base_cm_s * COMP_RIGHT_PULSES_PER_CM / 100.0f;

    output->left_target = clampf_local(left_base - turn, 0.0f,
                                       config->max_target_pulses);
    output->right_target = clampf_local(right_base + turn, 0.0f,
                                        config->max_target_pulses);
    output->turn = turn;
    output->base_cm_s = base_cm_s;
}

static void update_corner(CompetitionController *controller,
                          const CompetitionControllerInput *input,
                          uint8_t hits)
{
    uint32_t active_ms;
    uint8_t centered;

    if (!controller->corner_active) {
        if (input->on_line && hits >= COMP_CORNER_ENTER_HITS) {
            controller->corner_active = 1u;
            controller->corner_start_ms = input->now_ms;
            controller->corner_centered_active = 0u;
        }
        return;
    }

    active_ms = (uint32_t)(input->now_ms - controller->corner_start_ms);
    if (active_ms >= controller->config.corner_max_hold_ms) {
        Competition_Controller_Stop(controller, COMP_STOP_CORNER);
        return;
    }

    centered = (input->on_line && hits <= COMP_CORNER_EXIT_MAX_HITS &&
                fabsf(input->bias) <= controller->config.corner_exit_bias_abs) ?
               1u : 0u;
    if (!centered) {
        controller->corner_centered_active = 0u;
        return;
    }

    if (!controller->corner_centered_active) {
        controller->corner_centered_active = 1u;
        controller->corner_centered_since_ms = input->now_ms;
    }
    if (active_ms >= controller->config.corner_min_hold_ms &&
        (uint32_t)(input->now_ms - controller->corner_centered_since_ms) >=
            controller->config.corner_exit_stable_ms) {
        controller->corner_active = 0u;
        controller->corner_centered_active = 0u;
    }
}

void Competition_Controller_Update(CompetitionController *controller,
                                   const CompetitionControllerInput *input,
                                   CompetitionControllerOutput *output)
{
    uint32_t elapsed_ms;
    uint32_t deadline_ms;
    float base_cm_s;
    float turn;
    uint8_t hits;

    if (output == 0) {
        return;
    }
    memset(output, 0, sizeof(*output));
    if (controller == 0 || input == 0 || !controller->running) {
        output->stop_reason = (controller != 0) ? controller->stop_reason :
                              COMP_STOP_IMU;
        return;
    }

    elapsed_ms = (uint32_t)(input->now_ms - controller->start_ms);
    deadline_ms = (uint32_t)controller->target_laps * 20000u -
                  COMP_DEADLINE_MARGIN_MS;
    if (elapsed_ms >= deadline_ms) {
        Competition_Controller_Stop(controller, COMP_STOP_TIMEOUT);
    } else if (!input->imu_ready || !yaw_is_valid(input->yaw_deg)) {
        Competition_Controller_Stop(controller, COMP_STOP_IMU);
    } else {
        update_yaw(controller, input->yaw_deg);
    }

    if (controller->running) {
        update_laps(controller, elapsed_ms, input->distance_cm);
    }

    if (controller->running && !input->on_line) {
        if (!controller->lost_active) {
            controller->lost_active = 1u;
            controller->lost_since_ms = input->now_ms;
        } else if ((uint32_t)(input->now_ms - controller->lost_since_ms) >=
                   controller->config.line_lost_stop_ms) {
            Competition_Controller_Stop(controller, COMP_STOP_LINE_LOST);
        }
    } else if (input->on_line) {
        controller->lost_active = 0u;
    }


    hits = count_bits(input->bits);
    if (controller->running) {
        update_corner(controller, input, hits);
    }

    if (!controller->running) {
        output->completed_laps = controller->completed_laps;
        output->corner_active = controller->corner_active;
        output->yaw_direction = controller->yaw_direction;
        output->yaw_progress_deg = controller->yaw_progress_deg;
        output->stop_reason = controller->stop_reason;
        return;
    }

    if (controller->corner_active) {
        base_cm_s = controller->config.corner_speed_cm_s;
        turn = controller->config.corner_turn_pulses;
    } else if (!input->on_line) {
        float seek_bias = input->last_bias;
        if (fabsf(seek_bias) < 0.05f && controller->bias_valid) {
            seek_bias = controller->previous_bias;
        }
        if (seek_bias > 0.05f) {
            turn = -controller->config.search_turn_pulses;
        } else {
            turn = controller->config.search_turn_pulses;
        }
        base_cm_s = controller->config.search_speed_cm_s;
    } else {
        float abs_bias = fabsf(input->bias);
        float derivative = controller->bias_valid ?
                           (input->bias - controller->previous_bias) : 0.0f;
        float hit_reduction = (hits > 2u) ?
                              (float)(hits - 2u) *
                                  controller->config.hit_speed_reduction_cm_s :
                              0.0f;

        turn = -(controller->config.line_kp * input->bias +
                 controller->config.line_kd * derivative);
        turn = clampf_local(turn, -controller->config.turn_limit_pulses,
                            controller->config.turn_limit_pulses);
        base_cm_s = controller->config.straight_speed_cm_s -
                    controller->config.bias_speed_reduction_cm_s * abs_bias -
                    hit_reduction;
        base_cm_s = clampf_local(
            base_cm_s, controller->config.corner_speed_min_cm_s,
            controller->config.straight_speed_cm_s);
        controller->previous_bias = input->bias;
        controller->bias_valid = 1u;
    }

    set_wheel_targets(&controller->config, base_cm_s, turn, output);
    output->completed_laps = controller->completed_laps;
    output->corner_active = controller->corner_active;
    output->yaw_direction = controller->yaw_direction;
    output->yaw_progress_deg = controller->yaw_progress_deg;
    output->stop_reason = COMP_STOP_NONE;
}
