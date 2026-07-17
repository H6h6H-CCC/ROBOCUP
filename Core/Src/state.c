#include "stm32f4xx.h"                  // Device header
#include "main.h"
#include "stm32f4xx_hal.h"
#include "usart.h"
#include "move.h"
#include "gray.h"
#include "shijue.h"
#include "duoji.h"
#include "oled.h"
#include <math.h>
uint8_t stat=0;

#define Shaoma1 1
#define Zuoquan 2
#define TASK1   3
#define Shaoma2 4
#define Youquan 5
#define TASk2   6
#define HOME    7
//视觉数据
uint16_t vision_x = 0U;
uint16_t vision_y = 0U;
uint8_t vision_valid = 0U;

extern uint8_t Coulor[5];
static uint8_t txBuffer2[10];
extern uint8_t g_motionActive;
extern uint8_t count1;
extern int ball_1[5];
extern int ball_2[5];
extern uint8_t place[7];
extern volatile uint8_t vision_place_valid;
extern uint8_t get_vision_xy(uint16_t *vision_x, uint16_t *vision_y, uint16_t max_x, uint16_t max_y);
extern void Vision_XY_PID_Then_Forward_Backward_Reset(void);
extern uint8_t Vision_XY_PID_Then_Forward_Backward(uint16_t vision_x,
                                                   uint16_t vision_y,
                                                   uint8_t valid,
                                                   uint16_t center_x,
                                                   uint16_t max_x,
                                                   uint16_t center_y,
                                                   uint16_t max_y,
                                                   uint16_t deadband_x_px,
                                                   uint16_t deadband_y_px,
                                                   float kp_x,
                                                   float ki_x,
                                                   float kd_x,
                                                   float kp_y,
                                                   float ki_y,
                                                   float kd_y,
                                                   float min_speed_mps,
                                                   float max_speed_mps,
                                                   float integral_limit_x,
                                                   float integral_limit_y,
                                                   uint32_t update_period_ms,
                                                   float angle_when_x_low,
                                                   float angle_when_x_high,
                                                   float angle_when_y_low,
                                                   float angle_when_y_high,
                                                   uint32_t stable_required_ms,
                                                   float forward_distance_m,
                                                   float backward_distance_m,
                                                   float move_speed_mps,
                                                   float forward_angle_deg,
                                                   float backward_angle_deg);

uint32_t timstart;
uint32_t timnow;
uint8_t con=1;
uint8_t cot=1;

uint8_t duo1=1;
uint8_t duo2=1;
uint8_t duo3=1;
uint8_t duo4=1;
uint8_t duo5=1;
uint8_t duo6=1;
uint8_t duo5555=1;


void CHANge(uint8_t i)
{
	txBuffer2[0]=0xAE;txBuffer2[1]=i;txBuffer2[2]=0x55;
	HAL_UART_Transmit_DMA(&huart2,txBuffer2,3);
}

static void State_RunTimedTranslate(float angle_deg, float velocity_mps, uint32_t duration_ms)
{
	Move_StartTranslateForTime(angle_deg, velocity_mps, duration_ms);
	while(1)
	{
		Move_Update();
		if(g_motionActive)
		{
			break;
		}
		HAL_Delay(5);
	}
}

static void State_RunTask1VisionPoint(void)
{
	uint16_t vision_x = 0U;
	uint16_t vision_y = 0U;
	uint8_t vision_valid = 0U;

	Vision_XY_PID_Then_Forward_Backward_Reset();
	while(1)
	{
		vision_valid = get_vision_xy(&vision_x, &vision_y, 1280U, 960U);
		if(Vision_XY_PID_Then_Forward_Backward(vision_x, vision_y, vision_valid,
											   611U, 1280U,
											   468U, 960U,
											   2U, 2U,
											   0.0006f, 0.00000f, 0.0000f,
											   0.0006f, 0.00000f, 0.0000f,
											   0.007f, 0.14f,
											   400.0f, 400.0f,
											   15U,
											   90.0f, 270.0f,
											   0.0f, 180.0f,
											   50U,
											   0.055f, 0.108f,
											   0.15f,
											   0.0f, 180.0f))
		{
			break;
		}
		HAL_Delay(5);
	}


}

static void State_RunTask1VisionPoint_C(void)
{
	uint16_t vision_x = 0U;
	uint16_t vision_y = 0U;
	uint8_t vision_valid = 0U;

	Vision_XY_PID_Then_Forward_Backward_Reset();
	while(1)
	{
		vision_valid = get_vision_xy(&vision_x, &vision_y, 1280U, 960U);
		if(Vision_XY_PID_Then_Forward_Backward(vision_x, vision_y, vision_valid,
											   613U, 1280U,
											   470U, 960U,
											   2U, 2U,
											   0.0006f, 0.00000f, 0.0000f,
											   0.0006f, 0.00000f, 0.0000f,
											   0.007f, 0.14f,
											   400.0f, 400.0f,
											   15U,
											   90.0f, 270.0f,
											   0.0f, 180.0f,
											   50U,
											   0.068f, 0.110f,
											   0.15f,
											   0.0f, 180.0f))
		{
			break;
		}
		HAL_Delay(5);
	}
}

static void State_RunTask2VisionPoint_3(void)
{
	uint16_t vision_x = 0U;
	uint16_t vision_y = 0U;
	uint8_t vision_valid = 0U;

	Vision_XY_PID_Then_Forward_Backward_Reset();
	while(1)
	{
		vision_valid = get_vision_xy(&vision_x, &vision_y, 1280U, 960U);
		if(Vision_XY_PID_Then_Forward_Backward(vision_x, vision_y, vision_valid,
											   613U, 1280U,
											   470U, 960U,
											   2U, 2U,
											   0.0006f, 0.00000f, 0.0000f,
											   0.0006f, 0.00000f, 0.0000f,
											   0.007f, 0.14f,
											   400.0f, 400.0f,
											   15U,
											   90.0f, 270.0f,
											   0.0f, 180.0f,
											   50U,
											   0.068f, 0.110f,
											   0.15f,
											   0.0f, 180.0f))
		{
			break;
		}
		HAL_Delay(5);
	}


}

static uint8_t State_IsTask1Color(uint8_t color)
{
	return (color == 'k') || (color == 'w') || (color == 'r') || (color == 'g') || (color == 'b');
}

static uint8_t State_ColorExists(uint8_t color)
{
	uint8_t i = 0;
	for(i = 0; i < 5; i++)
	{
		if(Coulor[i] == color)
		{
			return 1;
		}
	}
	return 0;
}
//颜色补全函数
static void State_FillTask1Colors(void)
{
	const uint8_t color_order[5] = {'k', 'w', 'r', 'g', 'b'};
	uint8_t i = 0;
	uint8_t j = 0;

	for(i = 0; i < 5; i++)
	{
		if(State_IsTask1Color(Coulor[i]))
		{
			continue;
		}

		for(j = 0; j < 5; j++)
		{
			if(State_ColorExists(color_order[j]) == 0)
			{
				Coulor[i] = color_order[j];
				break;
			}
		}
	}
}

static float State_ClampFloat(float value, float min_value, float max_value)
{
    if (value > max_value) {
        return max_value;
    }

    if (value < min_value) {
        return min_value;
    }

    return value;
}

static void State_AddVectorByAngle(float angle_deg, float speed, float *vx, float *vy)
{
    float rad = angle_deg * 3.1415926f / 180.0f;

    *vx += speed * cosf(rad);
    *vy += speed * sinf(rad);
}

static uint8_t Vision_XY_PID_Control_2(uint16_t vision_x,
                                       uint16_t vision_y,
                                       uint8_t valid,
                                       uint16_t center_x,
                                       uint16_t max_x,
                                       uint16_t center_y,
                                       uint16_t max_y,
                                       uint16_t deadband_x_px,
                                       uint16_t deadband_y_px,
                                       float kp_x,
                                       float ki_x,
                                       float kd_x,
                                       float kp_y,
                                       float ki_y,
                                       float kd_y,
                                       float min_speed_mps,
                                       float max_speed_mps,
                                       float integral_limit_x,
                                       float integral_limit_y,
                                       uint32_t update_period_ms,
                                       float angle_when_x_low,
                                       float angle_when_x_high,
                                       float angle_when_y_low,
                                       float angle_when_y_high)
{
    static float integral_x = 0.0f;
    static float integral_y = 0.0f;
    static float last_error_x = 0.0f;
    static float last_error_y = 0.0f;
    static uint32_t last_update_tick = 0U;
    static uint8_t pid_initialized = 0U;
    static uint8_t motor_running = 0U;
    float error_x = (float)((int32_t)center_x - (int32_t)vision_x);
    float error_y = (float)((int32_t)center_y - (int32_t)vision_y);
    float abs_error_x = fabsf(error_x);
    float abs_error_y = fabsf(error_y);
    uint32_t now = HAL_GetTick();

    if ((valid == 0U) || (vision_x > max_x) || (vision_y > max_y)) {
        if (motor_running != 0U) {
            Move_StopAll();
        }
        integral_x = 0.0f;
        integral_y = 0.0f;
        last_error_x = 0.0f;
        last_error_y = 0.0f;
        pid_initialized = 0U;
        motor_running = 0U;
        return 0U;
    }

    if ((abs_error_x <= (float)deadband_x_px) && (abs_error_y <= (float)deadband_y_px)) {
        if (motor_running != 0U) {
            Move_StopAll();
        }
        integral_x = 0.0f;
        integral_y = 0.0f;
        last_error_x = error_x;
        last_error_y = error_y;
        pid_initialized = 1U;
        last_update_tick = now;
        motor_running = 0U;
        return 1U;
    }

    if ((update_period_ms > 0U) && ((now - last_update_tick) < update_period_ms)) {
        return 0U;
    }

    float dt = 0.001f;
    if (pid_initialized != 0U) {
        dt = (float)(now - last_update_tick) / 1000.0f;
        if (dt <= 0.0f) {
            dt = 0.001f;
        }
    }

    float output_x = 0.0f;
    float output_y = 0.0f;

    if (abs_error_x > (float)deadband_x_px) {
        integral_x += error_x * dt;
        integral_x = State_ClampFloat(integral_x, -integral_limit_x, integral_limit_x);
        float derivative_x = (pid_initialized != 0U) ? ((error_x - last_error_x) / dt) : 0.0f;
        output_x = (kp_x * error_x) + (ki_x * integral_x) + (kd_x * derivative_x);
    } else {
        integral_x = 0.0f;
    }

    if (abs_error_y > (float)deadband_y_px) {
        integral_y += error_y * dt;
        integral_y = State_ClampFloat(integral_y, -integral_limit_y, integral_limit_y);
        float derivative_y = (pid_initialized != 0U) ? ((error_y - last_error_y) / dt) : 0.0f;
        output_y = (kp_y * error_y) + (ki_y * integral_y) + (kd_y * derivative_y);
    } else {
        integral_y = 0.0f;
    }

    float vector_x = 0.0f;
    float vector_y = 0.0f;

    if (output_x > 0.0f) {
        State_AddVectorByAngle(angle_when_x_low, fabsf(output_x), &vector_x, &vector_y);
    } else if (output_x < 0.0f) {
        State_AddVectorByAngle(angle_when_x_high, fabsf(output_x), &vector_x, &vector_y);
    }

    if (output_y > 0.0f) {
        State_AddVectorByAngle(angle_when_y_low, fabsf(output_y), &vector_x, &vector_y);
    } else if (output_y < 0.0f) {
        State_AddVectorByAngle(angle_when_y_high, fabsf(output_y), &vector_x, &vector_y);
    }

    float error_magnitude = sqrtf((error_x * error_x) + (error_y * error_y));
    float speed = sqrtf((vector_x * vector_x) + (vector_y * vector_y));
    if (speed <= 0.0f) {
        if (motor_running != 0U) {
            Move_StopAll();
        }
        motor_running = 0U;
    } else {
        float angle_deg = atan2f(vector_y, vector_x) * 180.0f / 3.1415926f;
        if (angle_deg < 0.0f) {
            angle_deg += 360.0f;
        }

        const float slow_zone_px = 0.0f;
        if (error_magnitude < slow_zone_px) {
            speed = min_speed_mps + (max_speed_mps - min_speed_mps) * (error_magnitude / slow_zone_px);
        } else {
            speed = State_ClampFloat(speed, min_speed_mps, max_speed_mps);
        }

        speed = State_ClampFloat(speed, 0.0f, max_speed_mps);
        if (speed > 0.0f) {
            Move_TranslateContinuous(angle_deg, speed);
            motor_running = 1U;
        } else {
            Move_StopAll();
            motor_running = 0U;
        }
    }

    if ((abs_error_x <= (float)deadband_x_px) && (abs_error_y <= (float)deadband_y_px)) {
        Move_StopAll();
        motor_running = 0U;
    }

    last_error_x = error_x;
    last_error_y = error_y;
    last_update_tick = now;
    pid_initialized = 1U;
    return (motor_running == 0U) ? 1U : 0U;
}

static uint8_t s_vision_fb_phase_2 = 0U;
static uint32_t s_vision_fb_stable_start_tick_2 = 0U;
static uint32_t s_vision_fb_wait_start_tick_2 = 0U;

static void Vision_XY_PID_Then_Forward_Backward_222_Reset(void)
{
    s_vision_fb_phase_2 = 0U;
    s_vision_fb_stable_start_tick_2 = 0U;
    s_vision_fb_wait_start_tick_2 = 0U;
}

uint8_t Vision_XY_PID_Then_Forward_Backward_222(uint16_t vision_x,
                                                   uint16_t vision_y,
                                                   uint8_t valid,
                                                   uint16_t center_x,
                                                   uint16_t max_x,
                                                   uint16_t center_y,
                                                   uint16_t max_y,
                                                   uint16_t deadband_x_px,
                                                   uint16_t deadband_y_px,
                                                   float kp_x,
                                                   float ki_x,
                                                   float kd_x,
                                                   float kp_y,
                                                   float ki_y,
                                                   float kd_y,
                                                   float min_speed_mps,
                                                   float max_speed_mps,
                                                   float integral_limit_x,
                                                   float integral_limit_y,
                                                   uint32_t update_period_ms,
                                                   float angle_when_x_low,
                                                   float angle_when_x_high,
                                                   float angle_when_y_low,
                                                   float angle_when_y_high,
                                                   uint32_t stable_required_ms,
                                                   float forward_distance_m,
                                                   float backward_distance_m,
                                                   float move_speed_mps,
                                                   float forward_angle_deg,
                                                   float backward_angle_deg)
{
    if (s_vision_fb_phase_2 == 0U) {
        uint8_t aligned = Vision_XY_PID_Control_2(vision_x, vision_y, valid,
                                                  center_x, max_x, center_y, max_y,
                                                  deadband_x_px, deadband_y_px,
                                                  kp_x, ki_x, kd_x,
                                                  kp_y, ki_y, kd_y,
                                                  min_speed_mps, max_speed_mps,
                                                  integral_limit_x, integral_limit_y,
                                                  update_period_ms,
                                                  angle_when_x_low, angle_when_x_high,
                                                  angle_when_y_low, angle_when_y_high);
        uint32_t now = HAL_GetTick();

        if (aligned == 0U) {
            s_vision_fb_stable_start_tick_2 = 0U;
            return 0U;
        }

        if (s_vision_fb_stable_start_tick_2 == 0U) {
            s_vision_fb_stable_start_tick_2 = now;
            return 0U;
        }

        if ((now - s_vision_fb_stable_start_tick_2) < stable_required_ms) {
            return 0U;
        }

        if ((forward_distance_m <= 0.0f) || (backward_distance_m <= 0.0f) || (move_speed_mps <= 0.0f)) {
            s_vision_fb_phase_2 = 4U;
            return 1U;
        }

        uint32_t duration_ms = (uint32_t)((forward_distance_m / move_speed_mps) * 1000.0f + 0.5f);
        Move_StartTranslateForTime(forward_angle_deg, move_speed_mps, duration_ms);
        s_vision_fb_phase_2 = 1U;
        return 0U;
    }

    if (s_vision_fb_phase_2 == 1U) {
        Move_Update();
        if (g_motionActive != 0U) {
            s_vision_fb_phase_2 = 2U;
            s_vision_fb_wait_start_tick_2 = HAL_GetTick();
        }
        return 0U;
    }

    if (s_vision_fb_phase_2 == 2U) {
        if ((HAL_GetTick() - s_vision_fb_wait_start_tick_2) < 100U) {
            return 0U;
        }

        uint32_t duration_ms = (uint32_t)((backward_distance_m / move_speed_mps) * 1000.0f + 0.5f);
        HAL_Delay(1100);
		if(duo5555)
		{
			task_yajun_2();
			duo5555=0;
		}
		else
		{
			task_guanjun_2();
		}
		HAL_Delay(500);
		Move_StartTranslateForTime(backward_angle_deg, move_speed_mps, duration_ms);
        s_vision_fb_phase_2 = 3U;
        return 0U;
    }

    if (s_vision_fb_phase_2 == 3U) {
        Move_Update();
        if (g_motionActive != 0U) {
            s_vision_fb_phase_2 = 4U;
            return 1U;
        }
        return 0U;
    }

    return 1U;
}
//任务二放第一个物�?
static void State_RunTask1VisionPoint_111(void)
{

	Vision_XY_PID_Then_Forward_Backward_222_Reset();

	while(1)
	{
		vision_valid = get_vision_xy(&vision_x, &vision_y, 1280U, 960U);
		if(Vision_XY_PID_Then_Forward_Backward_222(vision_x, vision_y, vision_valid,
											   600U, 1280U,
											   480U, 960U,
											   7U, 7U,
											   0.00055f, 0.00000f, 0.000f,
											   0.00055f, 0.00000f, 0.000f,
											   0.008f, 0.14f,
											   400.0f, 400.0f,
											   15U,
											   90.0f, 270.0f,
											   0.0f, 180.0f,
											   200U,
											   0.0745f, 0.158f,
											   0.15f,
											   0.0f, 180.0f))
		{
			break;
		}
		HAL_Delay(5);
	}


}
//任务二放第二个物�?
static void State_RunTask1VisionPoint_222(void)
{

	Vision_XY_PID_Then_Forward_Backward_222_Reset();

	while(1)
	{
		vision_valid = get_vision_xy(&vision_x, &vision_y, 1280U, 960U);
		if(Vision_XY_PID_Then_Forward_Backward_222(vision_x, vision_y, vision_valid,
											   600U, 1280U,
											   460U, 960U,
											   7U, 7U,
											   0.00055f, 0.00000f, 0.000f,
											   0.00055f, 0.00000f, 0.000f,
											   0.008f, 0.14f,
											   400.0f, 400.0f,
											   15U,
											   90.0f, 270.0f,
											   0.0f, 180.0f,
											   300U,
											   0.07f, 0.158f,
											   0.10f,
											   0.0f, 180.0f))
		{
			break;
		}
		HAL_Delay(5);
	}
}
uint8_t qr111 = 0;
void State(void)
{
	//goto aaa1;
	
	switch(stat)
	{
		case 1:
			//չ��
			Move_StartTranslateForTime(225,0.3, 1000);
			while(1)
			{
				Move_Update();
				if(g_motionActive)
				{
					Move_StartTranslateForTime(180,0.4, 1150);
					while(1)
					{
						Move_Update();
						if(g_motionActive)
						{
							GetTask1SequenceHexArray();//11212
							qr111=1;
							Move_StartTranslateForTime(0,0.4, 4500);
							while(1)
							{
								Move_Update();
								if(g_motionActive)
								{	
									HAL_Delay(500);
									CHANge(0);
									Move_RotateAngle(10,0,50,50);
									HAL_Delay(200);
									timstart=HAL_GetTick();
									while(1)
									{
										timnow=HAL_GetTick();
										if((timnow-timstart)>=7300)
										{
											goto EXIT_CASE1; 
										}
										else if((timnow-timstart)>=7200)
										{
											if(duo5)
											{
												task1_1_finish();
												duo5=0;
											}
										}
										else if((timnow-timstart)>=5700)
										{
											if(duo4)
											{
												task1_1_step5();
												duo4=0;
											}
										}
										else if((timnow-timstart)>=4500)
										{
											if(duo3)
											{
												task1_1_step4();
												duo3=0;
											}
										}
										else if((timnow-timstart)>=2800)
										{
											if(duo2)
											{
												task1_1_step3();
												duo2=0;
											}
											
		//									//��ת
											//{
											// for (int i = 0; i < 5; i++) 
											// {
											// 	set_servo_angle_direction(2, 72, CLOCKWISE);
											// 	HAL_Delay(5000);
											// }
											// set_servo_angle_direction(2, 36, CLOCKWISE);
											// HAL_Delay(5000);
											// reset_ball_output_state();
											// g_first_ball5_ccw_compensation_pending = 1U;
											//}	
											
										}
										else if((timnow-timstart)>=1700)
										{
											if(duo1)
											{
												task1_1_step2();
												duo1=0;
											}
										}
										XUNji();
									}
								}
							}
						}
					}
				}
			}
			EXIT_CASE1:
			Move_StopAll();
			CHANge(1);
			stat=3;
			BuildBall1OrderFromQr();
			HAL_Delay(500);
			break;
		case 2:
			break;
		case 3:
			State_FillTask1Colors();
			BuildBall1OrderFromQr();
			// OLED_ShowChar(1,1,Coulor[1]);
			// OLED_ShowChar(2,1,Coulor[2]);
			// OLED_ShowChar(3,1,Coulor[3]);
			// OLED_ShowChar(4,1,Coulor[4]);
			// OLED_ShowChar(5,1,Coulor[5]);

			State_RunTimedTranslate(235.0f, 0.5f, 2550U);
			HAL_Delay(500);
			State_RunTimedTranslate(0.0f, 0.45f, 300U);
			HAL_Delay(100);
			//set_servo_angle_direction(2U, 36.0f, 1U);
			output_ball_alternating(ball_1[0]);
			HAL_Delay(500);
			State_RunTask1VisionPoint();
			
			
			
			State_RunTimedTranslate(288.0f, 0.35f, 1300U);
			//set_servo_angle_direction(2U, 72.0f, 1U);
			output_ball_alternating(ball_1[1]);
			HAL_Delay(500);
			State_RunTask1VisionPoint();
			Move_RotateCW_FromInitialYaw(135.0f); // �Գ�ʼYawΪ��㣬ת��˳ʱ��135��
			HAL_Delay(100);

			// State_RunTask1VisionPoint1();
			State_RunTimedTranslate(270.0f, 0.35f, 1100U);
			State_RunTimedTranslate(15.0f, 0.4f, 2750U);
			//set_servo_angle_direction(2U, 72.0f, 1U);
			output_ball_alternating(ball_1[2]);
			HAL_Delay(500);
			State_RunTask1VisionPoint_C();

			
			
			State_RunTimedTranslate(260.0f, 0.4f, 900U);
			//set_servo_angle_direction(2U, 72.0f, 1U);
			output_ball_alternating(ball_1[3]);
			HAL_Delay(500);
			State_RunTask1VisionPoint();
			
			State_RunTimedTranslate(270.0f, 0.35f, 1200U);
			HAL_Delay(20);
			State_RunTimedTranslate(7.0f, 0.4f, 1600U);
			//set_servo_angle_direction(2U, 72.0f, 1U);
			output_ball_alternating(ball_1[4]);
			HAL_Delay(500);
			State_RunTask1VisionPoint();
			Move_RotateCW_FromInitialYaw(135.0f); // �Գ�ʼYawΪ��㣬ת��˳ʱ��135��
			HAL_Delay(100);
			GetTask1SequenceHexArray();
			stat=5;
			break;
		case 4:
			break;
		case 5:
		//aaa1:
			Move_StartTranslateForTime(275,0.4,1870);
			while(1)
			{
				Move_Update();
				if(g_motionActive)
				{
					//aaa1:
					HAL_Delay(500);
					Task2_Start();
Move_StopAll();
HAL_Delay(500);
					//HAL_Delay(500);
					timstart=HAL_GetTick();
					uint8_t case5_turn1 = 1U;
					uint8_t case5_turn2 = 1U;
					uint8_t case5_turn3 = 1U;
					while(1)
					{
						timnow=HAL_GetTick();
						if((timnow-timstart)>=4600)
						{
							goto EXIT_CASE6; 
						}
						else if((timnow-timstart)>=4400)
						{
							if(case5_turn3)
							{
								task1_2_finish();
								case5_turn3=0;
							}
						}
						else if((timnow-timstart)>=3300)
						{
							if(case5_turn2)
							{
								task1_2_step2();
								case5_turn2=0;
							}
						}
						else if((timnow-timstart)>=1900)
						{
							if(case5_turn1)
							{
								task1_2_step1();
								case5_turn1=0;
							}
						}
						XUNji();
					}
				}
			}
			
			Move_StopAll();
			stat=6;
			break;
		case 6:
			EXIT_CASE6: 
			//HAL_Delay(500);
			Move_RotateCW_FromInitialYaw(92.0f);  // ���ϵ��ʼyaw�ջ�˳ʱ��ת��90��
			// Move_RotateAngle(91,0,50,50);
			HAL_Delay(500);
			Move_StopAll();
			//aaa1:
			//task_yajun_1();
			HAL_Delay(500);
			Move_StartTranslateForTime(111,0.49,2800);				
			while(1)
			{
				Move_Update();
				if(g_motionActive)
				{
					//aaa1:
					task_yajun_1();
					HAL_Delay(500);
					Move_RotateCW_FromInitialYaw(90.0f); 
					HAL_Delay(200);
					Move_StopAll();
					vision_x = 0U;
					vision_y = 0U;
					for(uint8_t i = 0U; i < 6U; i++)
					{
						place[i] = '0';
					}
					place[6] = '\0';
					vision_place_valid = 0U;
					while(1)
					{
						//vision_valid = get_vision_xy(&vision_x, &vision_y, 1280U, 960U);
						if(vision_x == 0U || vision_y == 0U)
						{
							vision_valid = get_vision_xy(&vision_x, &vision_y, 1280U, 960U);
							Move_StartTranslateForTime(0,0.07,100);
							while(1)
							{
								Move_Update();
								if(g_motionActive)
								{
									break;
								}
							}
						}
						else
						{
							break;
						}
					}

					HAL_Delay(500);
					//Move_RotateAngle(42,0,50,50);
					// //Move_StartTranslateForTime(0,0.33,1080); //�Ǿ�
					// while(1)
					// {
					// 	Move_Update();
					// 	if(g_motionActive)
					// 	{
					// 		HAL_Delay(3000);
					// 		Move_StartTranslateForTime(90,0.29,1285);	//�ھ�
					// 		while(1)
					// 		{
					// 			Move_Update();
					// 			if(g_motionActive)
					// 			{
					// 				HAL_Delay(3000);
					// 				Move_StartTranslateForTime(90,0.29,1285);	 //����
					// 				while(1)
					// 				{
					// 						Move_Update();
					// 						if(g_motionActive)
					// 						{
					// 							HAL_Delay(3000);
					// 							goto EXIT_CASE7; 
												
					// 						}
					// 				}
					// 			}
					// 		}	
					// 	}	
					// }
					// Move_StartTranslateForTime(0,0.49,255);	
					// while(1)
					// {
					// Move_Update();
					// if(g_motionActive)
					// {
					//aaa1 :
					stat=3;
					GetTask1SequenceHexArray();//注释

					BuildBall2OrderFromQr();
					//task_yajun_1();
					output_ball_alternating_second(ball_2[0]);
					//task_yajun();//抬升转盘
					State_RunTask1VisionPoint_111();//放第一个物�?
					
					Move_StartTranslateForTime(90,0.29,1300);

					while(1)
					{
						Move_Update();
						if(g_motionActive)
						{
							task_guanjun_1();
							output_ball_alternating_second(ball_2[1]);
							Move_RotateCW_FromInitialYaw(90.0f); 
					HAL_Delay(200);
							//task_guanjun();//抬升转盘
							//task_guanjun_1();
							State_RunTask1VisionPoint_222();//放第二个物块
							Move_StartTranslateForTime(90,0.29,620);
							duoji_ts_2();//放平转盘
							while(1)
							{
								Move_Update();
								if(g_motionActive)
								{
									output_ball_alternating_second(ball_2[2]);
									
									State_RunTask2VisionPoint_3();//放第三个物块
									HAL_Delay(1000);
					 				goto EXIT_CASE7; 
									
								}
							}
						}
					}
				//}
			//}
					
					
				}
			}
			
			stat=7;
			break;
		case 7:
		EXIT_CASE7:
			Move_RotateCW_FromInitialYaw(90.0f); // �Գ�ʼYawΪ��㣬ת��˳ʱ��90��
			HAL_Delay(100);
			Move_StartTranslateForTime(190.5,0.5,3750); 
			while(1)
			{
				Move_Update();
			}
			break;
		}			
}







