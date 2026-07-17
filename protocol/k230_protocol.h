#ifndef K230_PROTOCOL_H
#define K230_PROTOCOL_H

#include <stdbool.h>
#include <stdint.h>

#define K230_PACKET_SIZE            24u
#define K230_PACKET_VERSION         1u
#define K230_PACKET_TYPE_TRACKING   1u
#define K230_FLAG_TARGET_VALID      0x01u

typedef struct {
    uint8_t sequence;
    bool target_valid;
    int16_t error_x;
    int16_t error_y;
    int16_t yaw_rate;
    int16_t pitch_rate;
    int16_t target_x;
    int16_t target_y;
    uint32_t timestamp_ms;
} K230TrackingCommand;

typedef struct {
    uint8_t buffer[K230_PACKET_SIZE];
    uint8_t index;
    uint32_t valid_frames;
    uint32_t crc_errors;
    uint32_t format_errors;
} K230ProtocolParser;

void K230Protocol_Init(K230ProtocolParser *parser);
bool K230Protocol_PushByte(K230ProtocolParser *parser, uint8_t byte,
                           K230TrackingCommand *command);
uint16_t K230Protocol_Crc16Ccitt(const uint8_t *data, uint16_t length);

#endif /* K230_PROTOCOL_H */
