#include "competition_button.h"
#include "car_turn_protocol.h"
#include "competition_config.h"
#include "competition_controller.h"
#include <assert.h>
#include <math.h>
#include <stdio.h>

static CompetitionControllerInput normal_input(uint32_t now_ms)
{
    CompetitionControllerInput input = {0};
    input.now_ms = now_ms;
    input.imu_ready = 1u;
    input.on_line = 1u;
    input.bits = 0x08u;
    return input;
}

static void test_yaw_wrap(void)
{
    assert(fabsf(Competition_YawDelta(-179.0f, 179.0f) - 2.0f) < 0.001f);
    assert(fabsf(Competition_YawDelta(179.0f, -179.0f) + 2.0f) < 0.001f);
}

static void test_direction_learning(void)
{
    CompetitionController controller = {0};
    CompetitionControllerOutput output;
    CompetitionControllerInput input;

    Competition_Controller_Start(&controller, 1u, 0u, 170.0f);
    input = normal_input(10u);
    input.yaw_deg = -175.0f;
    Competition_Controller_Update(&controller, &input, &output);
    input.now_ms = 20u;
    input.yaw_deg = -165.0f;
    Competition_Controller_Update(&controller, &input, &output);
    assert(output.yaw_direction == 1);
    assert(output.yaw_progress_deg >= 25.0f);
}

static void simulate_laps(uint8_t laps)
{
    CompetitionController controller = {0};
    CompetitionControllerOutput output;
    CompetitionControllerInput input;
    float unwrapped_yaw = 0.0f;
    uint32_t now_ms = 0u;

    Competition_Controller_Start(&controller, laps, now_ms, 0.0f);
    for (unsigned step = 1u; step <= (unsigned)laps * 72u; ++step) {
        unwrapped_yaw += 5.0f;
        now_ms += 200u;
        input = normal_input(now_ms);
        input.yaw_deg = fmodf(unwrapped_yaw + 180.0f, 360.0f) - 180.0f;
        input.distance_cm = unwrapped_yaw * (320.0f / COMP_LAP_YAW_DEG);
        Competition_Controller_Update(&controller, &input, &output);
        if (output.stop_reason != COMP_STOP_NONE) break;
    }
    assert(output.stop_reason == COMP_STOP_COMPLETE);
    assert(output.completed_laps == laps);
}

static void test_no_duplicate_lap(void)
{
    CompetitionController controller = {0};
    CompetitionControllerOutput output;
    CompetitionControllerInput input = normal_input(7000u);

    Competition_Controller_Start(&controller, 2u, 0u, 0.0f);
    controller.yaw_direction = 1;
    controller.yaw_progress_deg = COMP_LAP_YAW_DEG;
    controller.quarter_count = 4u;
    input.distance_cm = 320.0f;
    Competition_Controller_Update(&controller, &input, &output);
    assert(output.completed_laps == 1u);
    input.now_ms = 8000u;
    Competition_Controller_Update(&controller, &input, &output);
    assert(output.completed_laps == 1u);
}

static void test_deadlines(void)
{
    for (uint8_t laps = 1u; laps <= 5u; ++laps) {
        CompetitionController controller = {0};
        CompetitionControllerOutput output;
        uint32_t deadline = (uint32_t)laps * 20000u -
                            COMP_DEADLINE_MARGIN_MS;
        CompetitionControllerInput input = normal_input(deadline - 1u);

        Competition_Controller_Start(&controller, laps, 0u, 0.0f);
        Competition_Controller_Update(&controller, &input, &output);
        assert(output.stop_reason == COMP_STOP_NONE);
        input.now_ms = deadline;
        Competition_Controller_Update(&controller, &input, &output);
        assert(output.stop_reason == COMP_STOP_TIMEOUT);
        assert(output.left_target == 0.0f && output.right_target == 0.0f);
    }
}

static void test_line_loss(void)
{
    CompetitionController controller = {0};
    CompetitionControllerOutput output;
    CompetitionControllerInput input = normal_input(0u);

    Competition_Controller_Start(&controller, 1u, 0u, 0.0f);
    input.on_line = 0u;
    input.last_bias = 0.5f;
    Competition_Controller_Update(&controller, &input, &output);
    assert(output.stop_reason == COMP_STOP_NONE);
    assert(output.left_target > 0.0f && output.right_target >= 0.0f);
    input.now_ms = 400u;
    input.on_line = 1u;
    Competition_Controller_Update(&controller, &input, &output);
    assert(output.stop_reason == COMP_STOP_NONE);
    input.now_ms = 500u;
    input.on_line = 0u;
    Competition_Controller_Update(&controller, &input, &output);
    input.now_ms = 500u + COMP_LINE_LOST_STOP_MS;
    Competition_Controller_Update(&controller, &input, &output);
    assert(output.stop_reason == COMP_STOP_LINE_LOST);
}

static void test_line_loss_without_history_turns_left(void)
{
    CompetitionController controller = {0};
    CompetitionControllerOutput output;
    CompetitionControllerInput input = normal_input(10u);

    Competition_Controller_Start(&controller, 1u, 0u, 0.0f);
    input.on_line = 0u;
    input.last_bias = 0.0f;
    Competition_Controller_Update(&controller, &input, &output);
    assert(output.turn > 0.0f);
    assert(output.left_target < output.right_target);
}

static void test_corner_forces_left_turn(void)
{
    CompetitionController controller = {0};
    CompetitionControllerOutput output;
    CompetitionControllerInput input = normal_input(10u);

    Competition_Controller_Start(&controller, 1u, 0u, 0.0f);
    input.bits = 0x7fu;
    input.bias = 0.0f;
    Competition_Controller_Update(&controller, &input, &output);
    assert(output.corner_active == 1u);
    assert(output.turn == COMP_CORNER_TURN_PULSES);
    assert(output.left_target < output.right_target);
    assert(output.left_target >= 0.0f && output.right_target >= 0.0f);
    assert(output.left_target <= COMP_MAX_TARGET_PULSES);
    assert(output.right_target <= COMP_MAX_TARGET_PULSES);

    input.now_ms = 20u;
    input.on_line = 0u;
    input.bits = 0u;
    Competition_Controller_Update(&controller, &input, &output);
    assert(output.corner_active == 1u);
    assert(output.turn == COMP_CORNER_TURN_PULSES);
    assert(output.left_target < output.right_target);
}

static void test_narrow_line_does_not_enter_corner(void)
{
    CompetitionController controller = {0};
    CompetitionControllerOutput output;
    CompetitionControllerInput input = normal_input(10u);

    Competition_Controller_Start(&controller, 1u, 0u, 0.0f);
    input.bits = 0x08u;
    Competition_Controller_Update(&controller, &input, &output);
    assert(output.corner_active == 0u);
    input.now_ms = 20u;
    input.bits = 0x18u;
    Competition_Controller_Update(&controller, &input, &output);
    assert(output.corner_active == 0u);
}

static void test_corner_minimum_hold_and_exit(void)
{
    CompetitionController controller = {0};
    CompetitionControllerOutput output;
    CompetitionControllerInput input = normal_input(10u);
    uint32_t centered_ms;

    Competition_Controller_Start(&controller, 1u, 0u, 0.0f);
    input.bits = 0x7fu;
    Competition_Controller_Update(&controller, &input, &output);
    assert(output.corner_active == 1u);

    centered_ms = 10u + COMP_CORNER_MIN_HOLD_MS -
                  COMP_CORNER_EXIT_STABLE_MS;
    input.now_ms = centered_ms;
    input.bits = 0x08u;
    input.bias = 0.0f;
    Competition_Controller_Update(&controller, &input, &output);
    assert(output.corner_active == 1u);
    assert(output.left_target < output.right_target);

    input.now_ms = 10u + COMP_CORNER_MIN_HOLD_MS - 1u;
    Competition_Controller_Update(&controller, &input, &output);
    assert(output.corner_active == 1u);

    input.now_ms = 10u + COMP_CORNER_MIN_HOLD_MS;
    Competition_Controller_Update(&controller, &input, &output);
    assert(output.corner_active == 0u);
    assert(fabsf(output.turn) < 0.001f);
}

static void test_corner_timeout_stops(void)
{
    CompetitionController controller = {0};
    CompetitionControllerOutput output;
    CompetitionControllerInput input = normal_input(10u);

    Competition_Controller_Start(&controller, 1u, 0u, 0.0f);
    input.bits = 0x7fu;
    Competition_Controller_Update(&controller, &input, &output);
    input.now_ms = 10u + COMP_CORNER_MAX_HOLD_MS;
    Competition_Controller_Update(&controller, &input, &output);
    assert(output.stop_reason == COMP_STOP_CORNER);
    assert(output.left_target == 0.0f && output.right_target == 0.0f);
}

static void test_invalid_yaw_stops(void)
{
    CompetitionController controller = {0};
    CompetitionControllerOutput output;
    CompetitionControllerInput input;

    assert(Competition_Controller_Start(&controller, 1u, 0u, NAN) == 0u);
    assert(controller.running == 0u);
    assert(controller.stop_reason == COMP_STOP_IMU);
    assert(Competition_Controller_Start(&controller, 1u, 0u, INFINITY) == 0u);
    assert(Competition_Controller_Start(&controller, 1u, 0u,
                                       COMP_YAW_ABS_MAX_DEG + 1.0f) == 0u);

    assert(Competition_Controller_Start(&controller, 1u, 0u, 0.0f) == 1u);
    input = normal_input(10u);
    input.yaw_deg = NAN;
    Competition_Controller_Update(&controller, &input, &output);
    assert(output.stop_reason == COMP_STOP_IMU);
    assert(output.left_target == 0.0f && output.right_target == 0.0f);
}

static void test_runtime_config_validation(void)
{
    CompetitionRuntimeConfig config;

    Competition_Controller_DefaultConfig(&config);
    assert(Competition_Controller_ValidateConfig(&config) == 1u);

    config.line_kp = 40.1f;
    assert(Competition_Controller_ValidateConfig(&config) == 0u);
    Competition_Controller_DefaultConfig(&config);
    config.corner_speed_min_cm_s = config.straight_speed_cm_s + 1.0f;
    assert(Competition_Controller_ValidateConfig(&config) == 0u);
    Competition_Controller_DefaultConfig(&config);
    config.corner_max_hold_ms = config.corner_min_hold_ms - 1u;
    assert(Competition_Controller_ValidateConfig(&config) == 0u);
    assert(Competition_Controller_ValidateConfig(0) == 0u);
}

static void test_runtime_config_persists_and_changes_output(void)
{
    CompetitionController controller = {0};
    CompetitionControllerInput input = normal_input(10u);
    CompetitionControllerOutput output;
    CompetitionRuntimeConfig config;

    Competition_Controller_Init(&controller);
    Competition_Controller_GetConfig(&controller, &config);
    config.line_kp = 20.0f;
    config.line_kd = 0.0f;
    config.turn_limit_pulses = 20.0f;
    assert(Competition_Controller_SetConfig(&controller, &config) == 1u);
    assert(Competition_Controller_Start(&controller, 1u, 0u, 0.0f) == 1u);

    input.bias = 0.5f;
    Competition_Controller_Update(&controller, &input, &output);
    assert(fabsf(output.turn + 10.0f) < 0.001f);

    Competition_Controller_Stop(&controller, COMP_STOP_MANUAL);
    assert(Competition_Controller_Start(&controller, 1u, 20u, 0.0f) == 1u);
    Competition_Controller_GetConfig(&controller, &config);
    assert(fabsf(config.line_kp - 20.0f) < 0.001f);
    assert(fabsf(config.line_kd) < 0.001f);
}

static void test_buttons(void)
{
    CompetitionButton button;
    Competition_Button_Init(&button);
    assert(Competition_Button_Update(&button, 0u, 0u) == 0u);
    assert(Competition_Button_Update(&button, 1u, 10u) == 0u);
    assert(Competition_Button_Update(&button, 1u, 20u) == 0u);
    assert(Competition_Button_Update(&button, 1u,
                                    10u + COMP_BUTTON_DEBOUNCE_MS) == 1u);
    assert(Competition_Button_Update(&button, 1u, 100u) == 0u);
    assert(Competition_SelectNextLap(1u) == 2u);
    assert(Competition_SelectNextLap(5u) == 1u);
}

static void test_car_turn_packet(void)
{
    CarTurnPacketState state = {
        .sequence = 9u,
        .corner_active = 1u,
        .turn_direction = -1,
        .yaw_rate_dps10 = -900,
        .target_angle_deg10 = 900u,
        .elapsed_ms = 100u,
    };
    uint8_t packet[CAR_TURN_PACKET_SIZE];
    uint16_t crc;

    assert(CarTurnProtocol_BuildPacket(&state, packet, sizeof(packet)) == 1u);
    assert(packet[0] == 0xaau && packet[1] == 0x5au);
    assert(packet[2] == 1u && packet[3] == 1u && packet[4] == 9u);
    assert(packet[5] == 1u && packet[6] == 0xffu);
    assert(packet[7] == 0x7cu && packet[8] == 0xfcu);
    assert(packet[9] == 0x84u && packet[10] == 0x03u);
    assert(packet[11] == 100u && packet[12] == 0u);
    crc = CarTurnProtocol_Crc16Ccitt(packet, 13u);
    assert(packet[13] == (uint8_t)crc);
    assert(packet[14] == (uint8_t)(crc >> 8));
}

int main(void)
{
    test_yaw_wrap();
    test_direction_learning();
    for (uint8_t laps = 1u; laps <= 5u; ++laps) simulate_laps(laps);
    test_no_duplicate_lap();
    test_deadlines();
    test_line_loss();
    test_line_loss_without_history_turns_left();
    test_corner_forces_left_turn();
    test_narrow_line_does_not_enter_corner();
    test_corner_minimum_hold_and_exit();
    test_corner_timeout_stops();
    test_invalid_yaw_stops();
    test_runtime_config_validation();
    test_runtime_config_persists_and_changes_output();
    test_buttons();
    test_car_turn_packet();
    puts("competition host tests: PASS");
    return 0;
}
