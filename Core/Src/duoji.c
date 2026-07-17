#include "main.h"
#include "usart.h"
#include "duoji.h"
#include "tim.h"
#include "stm32f4xx_hal.h"
#include <stdio.h>
#include <string.h>

extern UART_HandleTypeDef huart1;
#define FEETECH_HEADER            0xFF
#define CMD_POS_WRITE             0x03
#define CMD_RESET_STATE           0x0A
#define SERVO_POSITION_STEPS      4096
#define SERVO_GOAL_POSITION_MAX   30719L
#define SERVO_START_POSITION_BASE 10000L
#define SERVO_OPENING_OFFSET_STEPS 275L
#define SERVO_START_POSITION      (SERVO_START_POSITION_BASE + SERVO_OPENING_OFFSET_STEPS)
#define LIFT_SERVO_BALANCE_POSITION 1261L
#define TASK3_ZERO_POSITION       3078L

#define PWM_SERVO_CENTER_PULSE_US  1500.0f
#define PWM_SERVO_MIN_PULSE_US      500.0f
#define PWM_SERVO_MAX_PULSE_US     2500.0f
#define PWM_SERVO_MIN_ANGLE_DEG     -90.0f
#define PWM_SERVO_MAX_ANGLE_DEG      90.0f
#define PWM_SERVO_PULSE_US_PER_DEG (1000.0f / 90.0f)

/* Change to -1.0f if increasing the pulse makes the arm move downward. */
#define PWM_SERVO_LIFT_DIRECTION      1.0f

#define NUM_OPENINGS      5
#define FULL_ROTATION     360
#define ANGLE_PER_OPENING (FULL_ROTATION / NUM_OPENINGS)

typedef enum {
    COUNTER_CLOCKWISE = 0,
    CLOCKWISE = 1
} RotationDirection;

static int32_t current_position[256] = {0};
static uint8_t position_initialized[256] = {0};
static int g_ball_sequence_start_opening = 0;
static int g_current_opening_ball = 1;
static RotationDirection g_next_output_direction = CLOCKWISE;
static uint8_t g_first_output_requires_finish_reverse = 0U;
static int g_second_current_opening_ball = 1;
static RotationDirection g_second_next_output_direction = CLOCKWISE;
static uint8_t g_second_output_start_ccw_compensation_pending = 0U;

uint8_t success_msg[] = {0xFF, 0xFF, 0x02, 0x05};

HAL_StatusTypeDef TIM4_CH1_Servo_Init(void)
{
    return HAL_TIM_PWM_Start(&htim4, TIM_CHANNEL_1);
}

void TIM4_CH1_Servo_SetAngle(float angle_deg)
{
    float pulse_us;

    if (angle_deg > PWM_SERVO_MAX_ANGLE_DEG) {
        angle_deg = PWM_SERVO_MAX_ANGLE_DEG;
    } else if (angle_deg < PWM_SERVO_MIN_ANGLE_DEG) {
        angle_deg = PWM_SERVO_MIN_ANGLE_DEG;
    }

    pulse_us = PWM_SERVO_CENTER_PULSE_US
             + (PWM_SERVO_LIFT_DIRECTION * angle_deg * PWM_SERVO_PULSE_US_PER_DEG);

    if (pulse_us > PWM_SERVO_MAX_PULSE_US) {
        pulse_us = PWM_SERVO_MAX_PULSE_US;
    } else if (pulse_us < PWM_SERVO_MIN_PULSE_US) {
        pulse_us = PWM_SERVO_MIN_PULSE_US;
    }

    __HAL_TIM_SET_COMPARE(&htim4, TIM_CHANNEL_1, (uint32_t)(pulse_us + 0.5f));
}

/* Speed range accepted by TIM4_CH1_Servo_SetSpeed():
 * 0 = stop, +100 = full speed one way, -100 = full speed the other way.
 * The larger the magnitude, the faster it spins. */
#define PWM_SERVO_SPEED_MAX          100

void TIM4_CH1_Servo_SetPulse(uint16_t pulse_us)
{
    if (pulse_us > (uint16_t)PWM_SERVO_MAX_PULSE_US) {
        pulse_us = (uint16_t)PWM_SERVO_MAX_PULSE_US;   /* 2500 */
    } else if (pulse_us < (uint16_t)PWM_SERVO_MIN_PULSE_US) {
        pulse_us = (uint16_t)PWM_SERVO_MIN_PULSE_US;   /* 500 */
    }

    __HAL_TIM_SET_COMPARE(&htim4, TIM_CHANNEL_1, pulse_us);
}

void TIM4_CH1_Servo_SetSpeed(int16_t speed)
{
    float pulse_us;

    if (speed > PWM_SERVO_SPEED_MAX) {
        speed = PWM_SERVO_SPEED_MAX;
    } else if (speed < -PWM_SERVO_SPEED_MAX) {
        speed = -PWM_SERVO_SPEED_MAX;
    }

    /* speed 0 -> 1500 (stop); |speed| grows -> pulse moves toward 500/2500 -> faster */
    pulse_us = PWM_SERVO_CENTER_PULSE_US
             + ((float)speed * (PWM_SERVO_MAX_PULSE_US - PWM_SERVO_CENTER_PULSE_US)
                / (float)PWM_SERVO_SPEED_MAX);

    __HAL_TIM_SET_COMPARE(&htim4, TIM_CHANNEL_1, (uint32_t)(pulse_us + 0.5f));
}

float normalize_angle(float angle)
{
    while (angle < 0.0f) {
        angle += 360.0f;
    }

    while (angle >= 360.0f) {
        angle -= 360.0f;
    }

    return angle;
}

static int32_t clamp_goal_position(int32_t position)
{
    if (position > SERVO_GOAL_POSITION_MAX) {
        return SERVO_GOAL_POSITION_MAX;
    }

    if (position < -SERVO_GOAL_POSITION_MAX) {
        return -SERVO_GOAL_POSITION_MAX;
    }

    return position;
}

static int32_t angle_to_position_steps(float angle)
{
    float position = angle * (float)SERVO_POSITION_STEPS / 360.0f;

    if (position >= 0.0f) {
        return (int32_t)(position + 0.5f);
    }

    return (int32_t)(position - 0.5f);
}

static uint16_t encode_goal_position(int32_t position)
{
    uint32_t magnitude = 0;

    if (position < 0) {
        magnitude = (uint32_t)(-position);
    } else {
        magnitude = (uint32_t)position;
    }

    if (magnitude > (uint32_t)SERVO_GOAL_POSITION_MAX) {
        magnitude = (uint32_t)SERVO_GOAL_POSITION_MAX;
    }

    if (position < 0) {
        return (uint16_t)(magnitude | 0x8000U);
    }

    return (uint16_t)magnitude;
}

static void ensure_servo_position_initialized(uint8_t id)
{
    if (position_initialized[id] == 0U) {
        current_position[id] = SERVO_START_POSITION;
        position_initialized[id] = 1U;
    }
}

static void send_servo_reset_state_frame(uint8_t id)
{
    uint8_t frame[6];
    uint8_t idx = 0;
    uint8_t checksum = 0;

    frame[idx++] = FEETECH_HEADER;
    frame[idx++] = FEETECH_HEADER;

    frame[idx++] = id;
    checksum += id;

    frame[idx++] = 0x02;
    checksum += 0x02;

    frame[idx++] = CMD_RESET_STATE;
    checksum += CMD_RESET_STATE;

    frame[idx++] = (uint8_t)(~checksum);

    HAL_UART_Transmit(&huart1, frame, idx, 100);
}

static void send_servo_position_frame(uint8_t id, int32_t position)
{
   uint16_t encoded_position = encode_goal_position(position);
    uint16_t move_speed = ((id == 1U) || (id == 3U)) ? 640U : 1700U;
    uint8_t frame[13];
    uint8_t idx = 0;
    uint8_t checksum = 0;
    uint8_t len = 7;

    frame[idx++] = FEETECH_HEADER;
    frame[idx++] = FEETECH_HEADER;

    frame[idx++] = id;
    checksum += id;

    frame[idx++] = len + 2;
    checksum += len + 2;

    frame[idx++] = CMD_POS_WRITE;
    checksum += CMD_POS_WRITE;

    frame[idx++] = 0x2A;
    frame[idx++] = encoded_position & 0xFF;
    frame[idx++] = (encoded_position >> 8) & 0xFF;
    frame[idx++] = 0x00;
    frame[idx++] = 0x00;
    frame[idx++] = (uint8_t)(move_speed & 0xFF);
    frame[idx++] = (uint8_t)((move_speed >> 8) & 0xFF);
    checksum += 0x2A + (encoded_position & 0xFF) + ((encoded_position >> 8) & 0xFF) + 0x00 + 0x00
        + (move_speed & 0xFF) + ((move_speed >> 8) & 0xFF);

    frame[idx++] = (uint8_t)(~checksum);

    HAL_UART_Transmit(&huart1, frame, idx, 100);
}

static void set_servo_raw_position(uint8_t id, int32_t position)
{
    int32_t target_position = clamp_goal_position(position);

    send_servo_position_frame(id, target_position);
    current_position[id] = target_position;
    position_initialized[id] = 1U;
}

static RotationDirection get_alternating_direction(int index)
{
    if ((index % 2) == 0) {
        return CLOCKWISE;
    }

    return COUNTER_CLOCKWISE;
}

static void reset_ball_output_state(void)
{
    g_current_opening_ball = 1;
    g_next_output_direction = CLOCKWISE;
    g_first_output_requires_finish_reverse = 0U;
}

static void reset_second_ball_output_state(void)
{
    g_second_current_opening_ball = 1;
    g_second_next_output_direction = CLOCKWISE;
    g_second_output_start_ccw_compensation_pending = 0U;
}

static int map_second_stage_ball_to_opening(int ball_number)
{
    static const int opening_map[3] = {1, 5, 4};

    if ((ball_number < 1) || (ball_number > 3)) {
        return 1;
    }

    return opening_map[ball_number - 1];
}

static int calculate_rotation_angle(int current_opening, int target_ball, RotationDirection direction)
{
    int step_count = 0;

    if (direction == COUNTER_CLOCKWISE) {
        step_count = (target_ball - current_opening + NUM_OPENINGS) % NUM_OPENINGS;
    } else {
        step_count = (current_opening - target_ball + NUM_OPENINGS) % NUM_OPENINGS;
    }

    return step_count * ANGLE_PER_OPENING;
}

static RotationDirection select_shortest_rotation_direction(int current_opening,
                                                            int target_opening,
                                                            RotationDirection preferred_direction,
                                                            int *rotation_angle)
{
    int clockwise_angle = calculate_rotation_angle(current_opening, target_opening, CLOCKWISE);
    int counter_clockwise_angle = calculate_rotation_angle(current_opening, target_opening, COUNTER_CLOCKWISE);

    if (clockwise_angle < counter_clockwise_angle) {
        *rotation_angle = clockwise_angle;
        return CLOCKWISE;
    }

    if (counter_clockwise_angle < clockwise_angle) {
        *rotation_angle = counter_clockwise_angle;
        return COUNTER_CLOCKWISE;
    }

    *rotation_angle = clockwise_angle;
    return preferred_direction;
}

static void log_ball_rotation(int ball_number, int rotation_angle, RotationDirection direction)
{
    (void)ball_number;
    (void)rotation_angle;
    (void)direction;
}

static void run_ball_angles_alternating(int *angles, int num)
{
    for (int i = 0; i < num; i++) {
        RotationDirection direction = get_alternating_direction(i);
        set_servo_angle_direction(2, angles[i], (uint8_t)direction);
        HAL_Delay(5000);
    }
}

void servo_set_current_angle(uint8_t id, float angle)
{
    current_position[id] = clamp_goal_position(SERVO_START_POSITION + angle_to_position_steps(angle));
    position_initialized[id] = 1U;
}

void servo_reset_turn_count(uint8_t id)
{
    send_servo_reset_state_frame(id);
    current_position[id] = 0;
    position_initialized[id] = 1U;

    if (id == 2U) {
        reset_ball_output_state();
        reset_second_ball_output_state();
    }
}

void servo_zero_current_position(uint8_t id)
{
    servo_reset_turn_count(id);
}

void servo_zero_all_positions(void)
{
    memset(current_position, 0, sizeof(current_position));
    memset(position_initialized, 1, sizeof(position_initialized));
    reset_ball_output_state();
    reset_second_ball_output_state();
}

void servo_set_start_position(uint8_t id)
{
    send_servo_reset_state_frame(id);
    send_servo_position_frame(id, SERVO_START_POSITION);
    current_position[id] = SERVO_START_POSITION;
    position_initialized[id] = 1U;

    if (id == 2U) {
        reset_ball_output_state();
        reset_second_ball_output_state();
    }
}

void servo_sync_start_position(uint8_t id)
{
    current_position[id] = SERVO_START_POSITION;
    position_initialized[id] = 1U;

    if (id == 2U) {
        reset_ball_output_state();
        reset_second_ball_output_state();
    }
}

void set_servo_absolute_angle(uint8_t id, float absolute_angle)
{
    int32_t target_position = clamp_goal_position(SERVO_START_POSITION + angle_to_position_steps(absolute_angle));

    send_servo_position_frame(id, target_position);
    current_position[id] = target_position;
    position_initialized[id] = 1U;
}

void set_servo_angle_direction(uint8_t id, float relative_angle, uint8_t direction)
{
    int32_t delta = angle_to_position_steps(relative_angle);
    int32_t target_position = 0;

    if (delta < 0) {
        delta = -delta;
    }

    ensure_servo_position_initialized(id);

    if (direction == CLOCKWISE) {
        target_position = current_position[id] - delta;
    } else {
        target_position = current_position[id] + delta;
    }

    current_position[id] = clamp_goal_position(target_position);

    send_servo_position_frame(id, current_position[id]);
}

void send_content(void)
{
    HAL_UART_Transmit(&huart1, (uint8_t *)success_msg, sizeof(success_msg), 1000);
}

void BallSequence_Reset(int first_opening)
{
    if ((first_opening < 1) || (first_opening > NUM_OPENINGS)) {
        first_opening = 1;
    }

    g_ball_sequence_start_opening = first_opening - 1;
}

void output_ball_alternating(int ball_number)
{
    int current_opening = 0;
    int target_ball = 0;
    int rotation_angle = 0;
    RotationDirection direction = CLOCKWISE;

    if ((ball_number < 1) || (ball_number > NUM_OPENINGS)) {
        return;
    }

    if (g_first_output_requires_finish_reverse != 0U) {
        task1_1_finish_reverse();
    }

    current_opening = g_current_opening_ball - 1;
    target_ball = ball_number - 1;
    direction = select_shortest_rotation_direction(current_opening,
                                                   target_ball,
                                                   g_next_output_direction,
                                                   &rotation_angle);

    log_ball_rotation(ball_number, rotation_angle, direction);
    set_servo_angle_direction(2, (float)rotation_angle, (uint8_t)direction);

    g_current_opening_ball = ball_number;
    g_next_output_direction = direction;
}

void output_ball_sequence_alternating(int *sequence, int num)
{
    for (int i = 0; i < num; i++) {
        output_ball_alternating(sequence[i]);
        HAL_Delay(5000);
    }
}

void output_ball_alternating_second(int ball_number)
{
    int current_opening = 0;
    int target_ball = 0;
    int target_opening = 0;
    int rotation_angle = 0;
    RotationDirection direction = CLOCKWISE;

    if ((ball_number < 1) || (ball_number > 3)) {
        return;
    }

    if (g_second_output_start_ccw_compensation_pending != 0U) {
        set_servo_angle_direction(2, 36.0f, COUNTER_CLOCKWISE);
        g_second_output_start_ccw_compensation_pending = 0U;
    }

    target_opening = map_second_stage_ball_to_opening(ball_number);
    current_opening = g_second_current_opening_ball - 1;
    target_ball = target_opening - 1;
    direction = select_shortest_rotation_direction(current_opening,
                                                   target_ball,
                                                   g_second_next_output_direction,
                                                   &rotation_angle);

    log_ball_rotation(ball_number, rotation_angle, direction);
    set_servo_angle_direction(2, (float)rotation_angle, (uint8_t)direction);

    g_second_current_opening_ball = target_opening;
    g_second_next_output_direction = direction;
}

void processBallSequence(int *sequence, int *angle, int NUM)
{
    int current_opening = g_ball_sequence_start_opening;
    RotationDirection preferred_direction = CLOCKWISE;

    for (int i = 0; i < NUM; i++) {
        int target_ball = sequence[i] - 1;
        int rotation_angle = 0;
        RotationDirection direction = select_shortest_rotation_direction(current_opening,
                                                                         target_ball,
                                                                         preferred_direction,
                                                                         &rotation_angle);

        angle[i] = rotation_angle;
        log_ball_rotation(sequence[i], rotation_angle, direction);

        current_opening = target_ball;
        preferred_direction = direction;
    }
}

void processBallSequenceClockwise(int *sequence, int *angle, int NUM)
{
    int current_opening = g_ball_sequence_start_opening;

    for (int i = 0; i < NUM; i++) {
        int target_ball = sequence[i] - 1;
        int rotation_angle = calculate_rotation_angle(current_opening, target_ball, CLOCKWISE);

        angle[i] = rotation_angle;
        log_ball_rotation(sequence[i], rotation_angle, CLOCKWISE);

        current_opening = target_ball;
    }
}

void runBallSequenceClockwise(int *angles, int NUM)
{
    for (int i = 0; i < NUM; i++) {
        set_servo_angle_direction(2, angles[i], CLOCKWISE);
        HAL_Delay(5000);
    }
}

uint16_t angleToPWM(uint16_t angle)
{
    if (angle > 360U) {
        angle = 360U;
    }

    return 500U + (angle * (2500U - 500U) / 360U);
}

void sendServoCommand(uint8_t servoId, uint16_t angle)
{
    char command[20];
    uint16_t pwm = angleToPWM(angle);

    snprintf(command, sizeof(command), "#%03dP%04dT1000!", servoId, pwm);
    HAL_UART_Transmit(&huart1, (uint8_t *)command, strlen(command), HAL_MAX_DELAY);
}

void task1_1_step1(void)
{
    set_servo_angle_direction(2, 72, CLOCKWISE);
}

void task1_1_step2(void)
{
    set_servo_angle_direction(2, 72, CLOCKWISE);
}

void task1_1_step3(void)
{
    set_servo_angle_direction(2, 72, CLOCKWISE);
}

void task1_1_step4(void)
{
    set_servo_angle_direction(2, 72, CLOCKWISE);
}

void task1_1_step5(void)
{
    set_servo_angle_direction(2, 72, CLOCKWISE);
}

void task1_1_finish(void)
{
    set_servo_angle_direction(2, 36, CLOCKWISE);

    reset_ball_output_state();
    g_first_output_requires_finish_reverse = 1U;
}

void task1_1_finish_reverse(void)
{
    set_servo_angle_direction(2, 36, COUNTER_CLOCKWISE);
    reset_ball_output_state();
}

void task1_1(void)
{
    task1_1_step1();
    HAL_Delay(5000);
    task1_1_step2();
    HAL_Delay(5000);
    task1_1_step3();
    HAL_Delay(5000);
    task1_1_step4();
    HAL_Delay(5000);
    task1_1_step5();
    HAL_Delay(5000);
    task1_1_finish();
    HAL_Delay(5000);
}

void task1_2_step1(void)
{
    set_servo_angle_direction(2, 72, COUNTER_CLOCKWISE);
}

void task1_2_step2(void)
{
    set_servo_angle_direction(2, 72, COUNTER_CLOCKWISE);
}

void task1_2_step3(void)
{
    set_servo_angle_direction(2, 72, COUNTER_CLOCKWISE);
}

void task1_2_finish(void)
{
    set_servo_angle_direction(2, 36, CLOCKWISE);
    reset_second_ball_output_state();
    g_second_output_start_ccw_compensation_pending = 1U;
}

void task1_2(void)
{
    task1_2_step1();
    HAL_Delay(5000);
    task1_2_step2();
    HAL_Delay(5000);
    task1_2_finish();
    HAL_Delay(5000);
}

void task2(int angles)
{
    int32_t target_position = LIFT_SERVO_BALANCE_POSITION + angle_to_position_steps((float)angles);

    set_servo_raw_position(1, target_position);
}

void task3(int angle)
{
    int32_t target_position = TASK3_ZERO_POSITION - angle_to_position_steps((float)angle);

    set_servo_raw_position(3, target_position);
}
void task_guanjun_up()
{
    task2(0);
    task3(0);
}
void task_guanjun_1()
{
    __HAL_TIM_SET_COMPARE(&htim4, TIM_CHANNEL_1, 1560); 
    HAL_Delay(20);
    __HAL_TIM_SET_COMPARE(&htim4, TIM_CHANNEL_1, 1585);
    HAL_Delay(20); 
    __HAL_TIM_SET_COMPARE(&htim4, TIM_CHANNEL_1, 1600); 
    HAL_Delay(20);
    __HAL_TIM_SET_COMPARE(&htim4, TIM_CHANNEL_1, 1625);
    HAL_Delay(20); 
    __HAL_TIM_SET_COMPARE(&htim4, TIM_CHANNEL_1, 1650); 
    HAL_Delay(100);
    task2(-15); //舵机向上为负，向下为正5
}
void task_guanjun_2()
{
  __HAL_TIM_SET_COMPARE(&htim4, TIM_CHANNEL_1, 1553); 
    HAL_Delay(100);
    task2(-22); //舵机向上为负，向下为正5
}
void task_yajun_1()
{
    //task3(3); //舵机向上为负，向下为正5
    __HAL_TIM_SET_COMPARE(&htim4, TIM_CHANNEL_1, 1470); 
    HAL_Delay(20);
    __HAL_TIM_SET_COMPARE(&htim4, TIM_CHANNEL_1, 1500);
    HAL_Delay(20);
    __HAL_TIM_SET_COMPARE(&htim4, TIM_CHANNEL_1, 1520); 
    HAL_Delay(20);
    __HAL_TIM_SET_COMPARE(&htim4, TIM_CHANNEL_1, 1540);
    HAL_Delay(20);  
    __HAL_TIM_SET_COMPARE(&htim4, TIM_CHANNEL_1, 1570); 
     HAL_Delay(100);
     task2(-25);//舵机向上为正，向下为负
}
void task_yajun_2()
{
    __HAL_TIM_SET_COMPARE(&htim4, TIM_CHANNEL_1, 1480); 
    HAL_Delay(100);
    task2(-31); //舵机向上为正，向下为负

}
void task_balance()
{
  __HAL_TIM_SET_COMPARE(&htim4, TIM_CHANNEL_1, 1380); 
  HAL_Delay(100);
	task2(-46); //舵机向上为正，向下为负
}
void duoji_ts_2()
{
  __HAL_TIM_SET_COMPARE(&htim4, TIM_CHANNEL_1, 1385); 
  HAL_Delay(100);
	task2(-47); //舵机向上为正，向下为负
}
void duoji_ts_1()
{
   task2(-44); //舵机向上为负，向下为正
task3(-23); //舵机向上为正，向下为负
}
//	//��ʼ֮ǰ
//	task3(95);
//	task2(0); 
//	HAL_Delay(3000);
//	//��ʼ֮��
//  task2(35);
//	task3(-30);
//  if (boot_requires_servo_rehome()) {
//    servo_set_start_position(2);
//  } else {
//    servo_sync_start_position(2);
//  }
// task1_1_step1();
// HAL_Delay(5000);
// task1_1_step2();
// HAL_Delay(5000);
// task1_1_step3();
// HAL_Delay(5000);
// task1_1_step4();
// HAL_Delay(5000);
// task1_1_step5();
// HAL_Delay(5000);
// task1_1_finish();
// HAL_Delay(5000);
//  output_ball_alternating(3);
// HAL_Delay(5000);
// output_ball_alternating(2);
// HAL_Delay(5000);
// output_ball_alternating(5);
// HAL_Delay(5000);
// output_ball_alternating(1);
// HAL_Delay(5000);
// output_ball_alternating(4);
// HAL_Delay(5000);
//////   /* Second-stage loading: the first ball is already in place, so only two extra CCW rotations are needed for ball 2 and ball 3. */
//  task1_2_step1();
//  HAL_Delay(5000);
//  task1_2_step2();
//  HAL_Delay(5000);
//  task1_2_finish();
//  HAL_Delay(5000);
//  /* Before second-stage output, task1_2_finish() resets the logical opening to 1. */
//  output_ball_alternating_second(3);
//  HAL_Delay(5000);
//  output_ball_alternating_second(1);
//  HAL_Delay(5000);
//  output_ball_alternating_second(2);
//  HAL_Delay(5000);
