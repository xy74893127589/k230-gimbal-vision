#ifndef CAR_TURN_PROTOCOL_H
#define CAR_TURN_PROTOCOL_H

#include <stdint.h>

#define CAR_TURN_PACKET_SIZE       15u
#define CAR_TURN_PACKET_VERSION    1u
#define CAR_TURN_PACKET_TYPE_STATE 1u
#define CAR_TURN_FLAG_ACTIVE       0x01u

typedef struct {
    uint8_t sequence;
    uint8_t corner_active;
    int8_t turn_direction;
    int16_t yaw_rate_dps10;
    uint16_t target_angle_deg10;
    uint16_t elapsed_ms;
} CarTurnPacketState;

uint16_t CarTurnProtocol_Crc16Ccitt(const uint8_t *data, uint16_t length);
uint8_t CarTurnProtocol_BuildPacket(const CarTurnPacketState *state,
                                    uint8_t *packet, uint16_t capacity);

#endif
