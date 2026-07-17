#include "gimbal_config.h"
#include "gimbal_motion.h"
#include "k230_protocol.h"

#include <assert.h>
#include <stdio.h>

static const uint8_t k_known_packet[K230_PACKET_SIZE] = {
    0xAA, 0x55, 0x01, 0x01, 0x07, 0x01,
    0x0A, 0x00, 0xFB, 0xFF, 0x32, 0x00,
    0x19, 0x00, 0xD2, 0x00, 0x73, 0x00,
    0xD2, 0x04, 0x00, 0x00, 0xC7, 0xA6,
};

static void test_protocol(void)
{
    K230ProtocolParser parser;
    K230TrackingCommand command;
    bool complete = false;
    uint32_t i;

    K230Protocol_Init(&parser);
    assert(!K230Protocol_PushByte(&parser, 0x12u, &command));
    for (i = 0u; i < K230_PACKET_SIZE; ++i) {
        complete = K230Protocol_PushByte(&parser, k_known_packet[i], &command);
    }

    assert(complete);
    assert(command.sequence == 7u);
    assert(command.target_valid);
    assert(command.error_x == 10);
    assert(command.error_y == -5);
    assert(command.yaw_rate == 50);
    assert(command.pitch_rate == 25);
    assert(command.target_x == 210);
    assert(command.target_y == 115);
    assert(command.timestamp_ms == 1234u);
    assert(parser.valid_frames == 1u);

    K230Protocol_Init(&parser);
    for (i = 0u; i < K230_PACKET_SIZE; ++i) {
        uint8_t byte = k_known_packet[i];
        if (i == 10u) {
            byte ^= 0x01u;
        }
        complete = K230Protocol_PushByte(&parser, byte, &command);
    }
    assert(!complete);
    assert(parser.crc_errors == 1u);
}

static void test_motion(void)
{
    GimbalMotion motion;

    GimbalMotion_Init(&motion);
    GimbalMotion_SetNormalizedCommand(&motion, 1000, -1000, true);
    assert(motion.target_x_hz == (int32_t)GIMBAL_X_MAX_STEP_RATE_HZ);
    assert(motion.target_y_hz == -(int32_t)GIMBAL_Y_MAX_STEP_RATE_HZ);

    GimbalMotion_Tick(&motion, GIMBAL_CONTROL_PERIOD_MS);
    assert(motion.current_x_hz == 60);
    assert(motion.current_y_hz == -60);

    GimbalMotion_SetNormalizedCommand(&motion, 2000, -2000, true);
    assert(motion.target_x_hz == (int32_t)GIMBAL_X_MAX_STEP_RATE_HZ);
    assert(motion.target_y_hz == -(int32_t)GIMBAL_Y_MAX_STEP_RATE_HZ);

    GimbalMotion_EmergencyStop(&motion);
    assert(motion.current_x_hz == 0);
    assert(motion.current_y_hz == 0);
    assert(!motion.command_valid);
}

int main(void)
{
    test_protocol();
    test_motion();
    puts("protocol and motion tests passed");
    return 0;
}
