#ifndef __DOUJI_H__
#define __DOUJI_H__

#include "main.h"

HAL_StatusTypeDef TIM4_CH1_Servo_Init(void);
void TIM4_CH1_Servo_SetAngle(float angle_deg);
void TIM4_CH1_Servo_SetPulse(uint16_t pulse_us);
void TIM4_CH1_Servo_SetSpeed(int16_t speed);
void set_servo_angle_direction(uint8_t id, float relative_angle, uint8_t direction);
void set_servo_absolute_angle(uint8_t id, float absolute_angle);
void servo_set_current_angle(uint8_t id, float angle);
void servo_reset_turn_count(uint8_t id);
void servo_zero_current_position(uint8_t id);
void servo_zero_all_positions(void);
void servo_set_start_position(uint8_t id);
void servo_sync_start_position(uint8_t id);
float normalize_angle(float angle);
void send_content(void);
void BallSequence_Reset(int first_opening);
void processBallSequence(int *sequence, int *angle, int NUM);
void processBallSequenceClockwise(int *sequence, int *angle, int NUM);
void runBallSequenceClockwise(int *angles, int NUM);
void output_ball_alternating(int ball_number);
void output_ball_sequence_alternating(int *sequence, int num);
void output_ball_alternating_second(int ball_number);
void task1_1_step1(void);
void task1_1_step2(void);
void task1_1_step3(void);
void task1_1_step4(void);
void task1_1_step5(void);
void task1_1_finish(void);
void task1_1_finish_reverse(void);
void task1_1(void);
void task1_2_step1(void);
void task1_2_step2(void);
void task1_2_step3(void);
void task1_2_finish(void);
void task1_2(void);
void task2(int angles);
void task3(int angle);
void task_guanjun_up();
void task_guanjun_1();
void task_guanjun_2();
void task_yajun_1();
void task_yajun_2();
void task_balance();
void duoji_ts_2();
void duoji_ts_1();
#endif
