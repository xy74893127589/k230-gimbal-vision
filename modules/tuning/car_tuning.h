#ifndef CAR_TUNING_H
#define CAR_TUNING_H

#include "competition_controller.h"
#include <stdint.h>

#define CAR_TUNING_NAME_MAX 28u

typedef struct {
    uint32_t sequence;
    char name[CAR_TUNING_NAME_MAX];
    float value;
} CarTuningSetRequest;

typedef struct {
    uint8_t state;
    uint8_t on_line;
    uint8_t corner_active;
    uint8_t completed_laps;
    uint8_t target_laps;
    uint8_t stop_reason;
    float target_left;
    float measured_left;
    float output_left;
    float target_right;
    float measured_right;
    float output_right;
    float line_bias;
    float line_turn;
    float yaw_deg;
    float yaw_progress_deg;
    float distance_cm;
    float speed_kp;
    float speed_ki;
    float speed_kd;
    CompetitionRuntimeConfig competition;
} CarTuningSnapshot;

void CarTuning_Init(void);
void CarTuning_Service(uint32_t now_ms, const CarTuningSnapshot *snapshot);
uint8_t CarTuning_ConsumeSetRequest(CarTuningSetRequest *request);
uint8_t CarTuning_ConsumeStartRequest(void);
uint8_t CarTuning_ConsumeStopRequest(void);
void CarTuning_ReportSet(uint32_t sequence, const char *name,
                         float value, uint8_t accepted);

#endif /* CAR_TUNING_H */
