#include "car_turn_protocol.h"
#include "corner_stabilizer.h"
#include "gimbal_config.h"
#include "gimbal_motion.h"
#include "k230_protocol.h"
#include "mpu6050.h"

#include <assert.h>
#include <stdio.h>

static const uint8_t k_known_packet[K230_PACKET_SIZE] = {
    0xAA, 0x55, 0x01, 0x01, 0x07, 0x01,
    0x0A, 0x00, 0xFB, 0xFF, 0x32, 0x00,
    0x19, 0x00, 0xD2, 0x00, 0x73, 0x00,
    0xD2, 0x04, 0x00, 0x00, 0xC7, 0xA6,
};

static int16_t s_fake_gyro_raw;
static uint8_t s_fake_write_count;

static bool fake_mpu_write(uint8_t reg, uint8_t value)
{
    (void)reg;
    (void)value;
    s_fake_write_count++;
    return true;
}

static bool fake_mpu_read(uint8_t reg, uint8_t *data, uint16_t length)
{
    if ((reg == 0x75u) && (length == 1u)) {
        data[0] = 0x68u;
        return true;
    }
    if ((reg == 0x47u) && (length == 2u)) {
        data[0] = (uint8_t)((uint16_t)s_fake_gyro_raw >> 8);
        data[1] = (uint8_t)s_fake_gyro_raw;
        return true;
    }
    return false;
}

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

static void test_car_protocol(void)
{
    uint8_t packet[CAR_TURN_PACKET_SIZE];
    CarTurnParser parser;
    CarTurnCommand source = {
        .sequence = 9u,
        .corner_active = true,
        .turn_direction = -1,
        .yaw_rate_dps10 = -900,
        .target_angle_deg10 = 900u,
        .elapsed_ms = 100u,
    };
    CarTurnCommand command;
    bool complete = false;
    uint32_t i;

    assert(CarTurnProtocol_BuildPacket(
        &source, packet, sizeof(packet)));
    CarTurnProtocol_Init(&parser);
    for (i = 0u; i < CAR_TURN_PACKET_SIZE; ++i) {
        complete = CarTurnProtocol_PushByte(&parser, packet[i], &command);
    }
    assert(complete);
    assert(command.sequence == 9u);
    assert(command.corner_active);
    assert(command.turn_direction == -1);
    assert(command.yaw_rate_dps10 == -900);
    assert(command.target_angle_deg10 == 900u);
    assert(command.elapsed_ms == 100u);

    packet[8] ^= 0x01u;
    CarTurnProtocol_Init(&parser);
    for (i = 0u; i < CAR_TURN_PACKET_SIZE; ++i) {
        complete = CarTurnProtocol_PushByte(&parser, packet[i], &command);
    }
    assert(!complete);
    assert(parser.crc_errors == 1u);
}

static void test_corner_stabilizer(void)
{
    CornerStabilizer stabilizer;
    CarTurnCommand command = {0};
    int32_t assist;

    CornerStabilizer_Init(&stabilizer);
    command.corner_active = true;
    command.turn_direction = 1;
    command.yaw_rate_dps10 = 900;
    assist = CornerStabilizer_Update(
        &stabilizer, &command, true, 0.0f, 5u);
    assert(assist == -800);

    assist = CornerStabilizer_Update(
        &stabilizer, &command, true, 10.0f, 100u);
    assert(assist <= -905 && assist >= -907);
    assert(stabilizer.platform_angle_deg > 0.99f);

    command.corner_active = false;
    assist = CornerStabilizer_Update(
        &stabilizer, &command, true, 10.0f, 5u);
    assert(assist == 0);
    assert(!stabilizer.active);
}

static void test_mpu6050(void)
{
    Mpu6050 device;
    float rate;

    s_fake_write_count = 0u;
    s_fake_gyro_raw = 655;
    Mpu6050_Create(&device, fake_mpu_write, fake_mpu_read);
    assert(Mpu6050_Init(&device));
    assert(s_fake_write_count == 5u);
    assert(Mpu6050_CalibrateGyroZ(&device, 2u, NULL));

    s_fake_gyro_raw = 1310;
    assert(Mpu6050_ReadGyroZ(&device, &rate));
    assert(rate > 2.49f && rate < 2.51f);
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

    GimbalMotion_SetYawAssist(&motion, -1000);
    assert(motion.target_x_hz == 3000);

    GimbalMotion_SetNormalizedCommand(&motion, 2000, -2000, true);
    assert(motion.target_x_hz == 3000);
    assert(motion.target_y_hz == -(int32_t)GIMBAL_Y_MAX_STEP_RATE_HZ);

    GimbalMotion_EmergencyStop(&motion);
    assert(motion.current_x_hz == 0);
    assert(motion.current_y_hz == 0);
    assert(!motion.command_valid);
}

int main(void)
{
    test_protocol();
    test_car_protocol();
    test_corner_stabilizer();
    test_mpu6050();
    test_motion();
    puts("protocol, MPU6050, corner and motion tests passed");
    return 0;
}
