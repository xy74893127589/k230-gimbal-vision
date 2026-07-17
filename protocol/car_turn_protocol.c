#include "car_turn_protocol.h"

#include "k230_protocol.h"
#include <string.h>

static int16_t read_i16_le(const uint8_t *data)
{
    return (int16_t)((uint16_t)data[0] | ((uint16_t)data[1] << 8));
}

static uint16_t read_u16_le(const uint8_t *data)
{
    return (uint16_t)data[0] | ((uint16_t)data[1] << 8);
}

static void write_u16_le(uint8_t *data, uint16_t value)
{
    data[0] = (uint8_t)value;
    data[1] = (uint8_t)(value >> 8);
}

bool CarTurnProtocol_BuildPacket(const CarTurnCommand *command,
                                 uint8_t *packet, uint16_t capacity)
{
    uint16_t crc;

    if ((command == NULL) || (packet == NULL) ||
        (capacity < CAR_TURN_PACKET_SIZE)) {
        return false;
    }

    packet[0] = 0xAAu;
    packet[1] = 0x5Au;
    packet[2] = CAR_TURN_PACKET_VERSION;
    packet[3] = CAR_TURN_PACKET_TYPE_STATE;
    packet[4] = command->sequence;
    packet[5] = command->corner_active ? CAR_TURN_FLAG_ACTIVE : 0u;
    packet[6] = (uint8_t)command->turn_direction;
    write_u16_le(&packet[7], (uint16_t)command->yaw_rate_dps10);
    write_u16_le(&packet[9], command->target_angle_deg10);
    write_u16_le(&packet[11], command->elapsed_ms);
    crc = K230Protocol_Crc16Ccitt(packet, CAR_TURN_PACKET_SIZE - 2u);
    write_u16_le(&packet[13], crc);
    return true;
}

void CarTurnProtocol_Init(CarTurnParser *parser)
{
    if (parser != NULL) {
        memset(parser, 0, sizeof(*parser));
    }
}

static bool decode_packet(CarTurnParser *parser, CarTurnCommand *command)
{
    const uint8_t *packet = parser->buffer;
    uint16_t expected_crc;
    uint16_t received_crc;

    if ((packet[0] != 0xAAu) || (packet[1] != 0x5Au) ||
        (packet[2] != CAR_TURN_PACKET_VERSION) ||
        (packet[3] != CAR_TURN_PACKET_TYPE_STATE)) {
        parser->format_errors++;
        return false;
    }

    expected_crc = K230Protocol_Crc16Ccitt(packet, CAR_TURN_PACKET_SIZE - 2u);
    received_crc = read_u16_le(&packet[13]);
    if (expected_crc != received_crc) {
        parser->crc_errors++;
        return false;
    }

    command->sequence = packet[4];
    command->corner_active = (packet[5] & CAR_TURN_FLAG_ACTIVE) != 0u;
    command->turn_direction = (int8_t)packet[6];
    command->yaw_rate_dps10 = read_i16_le(&packet[7]);
    command->target_angle_deg10 = read_u16_le(&packet[9]);
    command->elapsed_ms = read_u16_le(&packet[11]);
    parser->valid_frames++;
    return true;
}

bool CarTurnProtocol_PushByte(CarTurnParser *parser, uint8_t byte,
                              CarTurnCommand *command)
{
    bool decoded;

    if ((parser == NULL) || (command == NULL)) {
        return false;
    }

    if (parser->index == 0u) {
        if (byte == 0xAAu) {
            parser->buffer[parser->index++] = byte;
        }
        return false;
    }
    if (parser->index == 1u) {
        if (byte == 0x5Au) {
            parser->buffer[parser->index++] = byte;
        } else if (byte != 0xAAu) {
            parser->index = 0u;
        }
        return false;
    }

    parser->buffer[parser->index++] = byte;
    if (parser->index < CAR_TURN_PACKET_SIZE) {
        return false;
    }

    decoded = decode_packet(parser, command);
    parser->index = 0u;
    return decoded;
}
