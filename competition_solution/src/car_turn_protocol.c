#include "car_turn_protocol.h"

static void write_u16_le(uint8_t *data, uint16_t value)
{
    data[0] = (uint8_t)value;
    data[1] = (uint8_t)(value >> 8);
}

uint16_t CarTurnProtocol_Crc16Ccitt(const uint8_t *data, uint16_t length)
{
    uint16_t crc = 0xffffu;

    if (data == 0) return crc;
    for (uint16_t i = 0u; i < length; ++i) {
        crc ^= (uint16_t)data[i] << 8;
        for (uint8_t bit = 0u; bit < 8u; ++bit) {
            crc = (crc & 0x8000u) != 0u ?
                      (uint16_t)((crc << 1) ^ 0x1021u) :
                      (uint16_t)(crc << 1);
        }
    }
    return crc;
}

uint8_t CarTurnProtocol_BuildPacket(const CarTurnPacketState *state,
                                    uint8_t *packet, uint16_t capacity)
{
    uint16_t crc;

    if (state == 0 || packet == 0 || capacity < CAR_TURN_PACKET_SIZE) {
        return 0u;
    }
    packet[0] = 0xaau;
    packet[1] = 0x5au;
    packet[2] = CAR_TURN_PACKET_VERSION;
    packet[3] = CAR_TURN_PACKET_TYPE_STATE;
    packet[4] = state->sequence;
    packet[5] = state->corner_active ? CAR_TURN_FLAG_ACTIVE : 0u;
    packet[6] = (uint8_t)state->turn_direction;
    write_u16_le(&packet[7], (uint16_t)state->yaw_rate_dps10);
    write_u16_le(&packet[9], state->target_angle_deg10);
    write_u16_le(&packet[11], state->elapsed_ms);
    crc = CarTurnProtocol_Crc16Ccitt(packet, CAR_TURN_PACKET_SIZE - 2u);
    write_u16_le(&packet[13], crc);
    return 1u;
}
