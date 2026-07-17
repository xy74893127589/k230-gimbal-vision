#include "car_turn_link.h"

#include "car_turn_protocol.h"
#include "competition_config.h"
#include "drv_uart.h"
#include "ti_msp_dl_config.h"
#include "FreeRTOS.h"
#include "task.h"

typedef struct {
    uint32_t corner_started_ms;
    float yaw_rate_dps;
    uint8_t corner_active;
    int8_t turn_direction;
} CarTurnLinkState;

static CarTurnLinkState s_state;
static uint8_t s_sequence;
static uint8_t s_has_sent;
static uint32_t s_last_sent_ms;
static const DrvUartPort k_gimbal_uart = {
    UART_GIMBAL_INST, UART_GIMBAL_INST_INT_IRQN
};

static int16_t to_dps10(float yaw_rate_dps)
{
    float scaled = yaw_rate_dps * 10.0f;

    if (scaled > 32767.0f) return 32767;
    if (scaled < -32768.0f) return -32768;
    return (int16_t)scaled;
}

void CarTurnLink_Init(void)
{
    s_state.corner_started_ms = 0u;
    s_state.yaw_rate_dps = 0.0f;
    s_state.corner_active = 0u;
    s_state.turn_direction = 0;
    s_sequence = 0u;
    s_has_sent = 0u;
    s_last_sent_ms = 0u;
}

void CarTurnLink_Update(uint8_t corner_active, int8_t turn_direction,
                        float yaw_rate_dps, uint32_t now_ms)
{
    taskENTER_CRITICAL();
    if (corner_active != 0u && s_state.corner_active == 0u) {
        s_state.corner_started_ms = now_ms;
    }
    s_state.corner_active = corner_active ? 1u : 0u;
    s_state.turn_direction = corner_active ? turn_direction : 0;
    s_state.yaw_rate_dps = corner_active ? yaw_rate_dps : 0.0f;
    taskEXIT_CRITICAL();
}

void CarTurnLink_Send(uint32_t now_ms)
{
    CarTurnLinkState snapshot;
    CarTurnPacketState packet_state;
    uint8_t packet[CAR_TURN_PACKET_SIZE];
    uint32_t elapsed_ms;

    if (s_has_sent != 0u &&
        (uint32_t)(now_ms - s_last_sent_ms) < 20u) {
        return;
    }
    s_has_sent = 1u;
    s_last_sent_ms = now_ms;

    taskENTER_CRITICAL();
    snapshot = s_state;
    taskEXIT_CRITICAL();
    elapsed_ms = snapshot.corner_active ?
                     (uint32_t)(now_ms - snapshot.corner_started_ms) : 0u;
    packet_state.sequence = s_sequence++;
    packet_state.corner_active = snapshot.corner_active;
    packet_state.turn_direction = snapshot.turn_direction;
    packet_state.yaw_rate_dps10 = to_dps10(snapshot.yaw_rate_dps);
    packet_state.target_angle_deg10 = COMP_CAR_TURN_TARGET_DEG10;
    packet_state.elapsed_ms = (elapsed_ms > 65535u) ?
                                  65535u : (uint16_t)elapsed_ms;
    if (CarTurnProtocol_BuildPacket(&packet_state, packet,
                                    sizeof(packet)) != 0u) {
        Drv_Uart_WriteBlocking(&k_gimbal_uart, packet, sizeof(packet));
    }
}
