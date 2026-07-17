#ifndef CAR_TURN_PROTOCOL_H
#define CAR_TURN_PROTOCOL_H

#include <stdbool.h>
#include <stdint.h>

#define CAR_TURN_PACKET_SIZE          15u
#define CAR_TURN_PACKET_VERSION       1u
#define CAR_TURN_PACKET_TYPE_STATE    1u
#define CAR_TURN_FLAG_ACTIVE          0x01u

typedef struct {
    uint8_t sequence;
    bool corner_active;
    int8_t turn_direction;
    int16_t yaw_rate_dps10;
    uint16_t target_angle_deg10;
    uint16_t elapsed_ms;
} CarTurnCommand;

typedef struct {
    uint8_t buffer[CAR_TURN_PACKET_SIZE];
    uint8_t index;
    uint32_t valid_frames;
    uint32_t crc_errors;
    uint32_t format_errors;
} CarTurnParser;

void CarTurnProtocol_Init(CarTurnParser *parser);
bool CarTurnProtocol_PushByte(CarTurnParser *parser, uint8_t byte,
                              CarTurnCommand *command);
bool CarTurnProtocol_BuildPacket(const CarTurnCommand *command,
                                 uint8_t *packet, uint16_t capacity);

#endif /* CAR_TURN_PROTOCOL_H */
