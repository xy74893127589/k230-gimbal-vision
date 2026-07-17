#include "k230_protocol.h"

#include <string.h>

static int16_t read_i16_le(const uint8_t *data)
{
    return (int16_t)((uint16_t)data[0] | ((uint16_t)data[1] << 8));
}

static uint32_t read_u32_le(const uint8_t *data)
{
    return (uint32_t)data[0] |
           ((uint32_t)data[1] << 8) |
           ((uint32_t)data[2] << 16) |
           ((uint32_t)data[3] << 24);
}

uint16_t K230Protocol_Crc16Ccitt(const uint8_t *data, uint16_t length)
{
    uint16_t crc = 0xFFFFu;
    uint16_t i;

    for (i = 0u; i < length; ++i) {
        uint8_t bit;
        crc ^= (uint16_t)data[i] << 8;
        for (bit = 0u; bit < 8u; ++bit) {
            if ((crc & 0x8000u) != 0u) {
                crc = (uint16_t)((crc << 1) ^ 0x1021u);
            } else {
                crc <<= 1;
            }
        }
    }
    return crc;
}

void K230Protocol_Init(K230ProtocolParser *parser)
{
    if (parser != NULL) {
        memset(parser, 0, sizeof(*parser));
    }
}

static bool decode_packet(K230ProtocolParser *parser,
                          K230TrackingCommand *command)
{
    const uint8_t *packet = parser->buffer;
    uint16_t expected_crc;
    uint16_t received_crc;

    if ((packet[0] != 0xAAu) || (packet[1] != 0x55u) ||
        (packet[2] != K230_PACKET_VERSION) ||
        (packet[3] != K230_PACKET_TYPE_TRACKING)) {
        parser->format_errors++;
        return false;
    }

    expected_crc = K230Protocol_Crc16Ccitt(packet, K230_PACKET_SIZE - 2u);
    received_crc = (uint16_t)packet[22] | ((uint16_t)packet[23] << 8);
    if (expected_crc != received_crc) {
        parser->crc_errors++;
        return false;
    }

    command->sequence = packet[4];
    command->target_valid = (packet[5] & K230_FLAG_TARGET_VALID) != 0u;
    command->error_x = read_i16_le(&packet[6]);
    command->error_y = read_i16_le(&packet[8]);
    command->yaw_rate = read_i16_le(&packet[10]);
    command->pitch_rate = read_i16_le(&packet[12]);
    command->target_x = read_i16_le(&packet[14]);
    command->target_y = read_i16_le(&packet[16]);
    command->timestamp_ms = read_u32_le(&packet[18]);
    parser->valid_frames++;
    return true;
}

bool K230Protocol_PushByte(K230ProtocolParser *parser, uint8_t byte,
                           K230TrackingCommand *command)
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
        if (byte == 0x55u) {
            parser->buffer[parser->index++] = byte;
        } else if (byte != 0xAAu) {
            parser->index = 0u;
        }
        return false;
    }

    parser->buffer[parser->index++] = byte;
    if (parser->index < K230_PACKET_SIZE) {
        return false;
    }

    decoded = decode_packet(parser, command);
    parser->index = (byte == 0xAAu) ? 1u : 0u;
    if (parser->index == 1u) {
        parser->buffer[0] = 0xAAu;
    }
    return decoded;
}
