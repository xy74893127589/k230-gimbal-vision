#ifndef COMPETITION_CONFIG_H
#define COMPETITION_CONFIG_H

/*
 * 实车调参集中区。速度单位为 cm/s，轮速目标单位为每 10 ms 编码器脉冲。
 * 首次上车应按 README 的顺序先校验转向符号，再逐步提高速度和 PD 增益。
 */
#define COMP_CONTROL_PERIOD_MS             10u
#define COMP_DEADLINE_MARGIN_MS            100u

#define COMP_LEFT_PULSES_PER_CM            73.44f
#define COMP_RIGHT_PULSES_PER_CM           73.14f
#define COMP_STRAIGHT_SPEED_CM_S           30.0f
#define COMP_CORNER_SPEED_MIN_CM_S         18.0f
#define COMP_SEARCH_SPEED_CM_S             16.0f
#define COMP_MAX_TARGET_PULSES             25.0f

/* bias 为正时沿用模板的转向关系：turn 为负，右轮减速、左轮加速。 */
#define COMP_LINE_KP                       11.0f
#define COMP_LINE_KD                        6.0f
#define COMP_TURN_LIMIT_PULSES             14.0f
#define COMP_SEARCH_TURN_PULSES             7.0f
#define COMP_BIAS_SPEED_REDUCTION_CM_S      8.0f
#define COMP_HIT_SPEED_REDUCTION_CM_S       2.0f

/* 方形赛道角点辅助：宽图案进入，窄线居中稳定后退出。 */
#define COMP_CORNER_ENTER_HITS                4u
#define COMP_CORNER_EXIT_MAX_HITS             2u
#define COMP_CORNER_EXIT_BIAS_ABS           0.30f
#define COMP_CORNER_SPEED_CM_S              16.0f
#define COMP_CORNER_TURN_PULSES              8.0f
#define COMP_CORNER_MIN_HOLD_MS              250u
#define COMP_CORNER_EXIT_STABLE_MS            60u
#define COMP_CORNER_MAX_HOLD_MS             1200u

#define COMP_LINE_LOST_STOP_MS             900u

/* 0=自动学习首个明显左转的 yaw 符号，+1/-1=固定主转向符号。 */
#define COMP_YAW_DIRECTION                   0
#define COMP_YAW_LEARN_DEG                  20.0f
#define COMP_YAW_REVERSE_NOISE_DEG           0.8f
#define COMP_YAW_REVERSE_MAX_DEG             2.0f
#define COMP_YAW_MAX_STEP_DEG               30.0f
#define COMP_YAW_ABS_MAX_DEG              10000.0f
#define COMP_LAP_YAW_DEG                   345.0f
#define COMP_MIN_LAP_TIME_MS              6000u
#define COMP_MIN_LAP_DISTANCE_CM           300.0f

/* Car G3507 -> gimbal G3507 turn-state UART. */
#define COMP_CAR_TURN_TARGET_DEG10           900u
#define COMP_CAR_TURN_DIRECTION_FALLBACK       1

#define COMP_BUTTON_DEBOUNCE_MS             30u

#endif
