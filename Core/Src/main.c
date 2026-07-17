/* USER CODE BEGIN Header */
/**
  ******************************************************************************
  * @file           : main.c
  * @brief          : Main program body
  ******************************************************************************
  * @attention
  *
  * Copyright (c) 2025 STMicroelectronics.
  * All rights reserved.
  *
  * This software is licensed under terms that can be found in the LICENSE file
  * in the root directory of this software component.
  * If no LICENSE file comes with this software, it is provided AS-IS.
  *
  ******************************************************************************
  */
/* USER CODE END Header */
/* Includes ------------------------------------------------------------------*/
#include "main.h"
#include "dma.h"
#include "stm32f4xx_hal.h"
#include "tim.h"
#include "usart.h"
#include "gpio.h"

/* Private includes ----------------------------------------------------------*/
/* USER CODE BEGIN Includes */
#include "oled.h"
#include "jy61p.h"
#include "EMM_V5.H"
#include "move.H"
#include "gray.H"
#include "string.h"
#include "math.h"
#include "stdio.h"
#include "state.h"
#include "duoji.h"
#include "shijue.h"
/* USER CODE END Includes */

/* Private typedef -----------------------------------------------------------*/
/* USER CODE BEGIN PTD */

/* USER CODE END PTD */

/* Private define ------------------------------------------------------------*/
/* USER CODE BEGIN PD */
#define PACKET_TIMEOUT 100  
/* USER CODE END PD */

/* Private macro -------------------------------------------------------------*/
/* USER CODE BEGIN PM */

/* USER CODE END PM */

/* Private variables ---------------------------------------------------------*/

/* USER CODE BEGIN PV */

uint16_t count;
uint8_t count1;
uint8_t count2;

uint8_t a;
uint8_t b;
KinematicsParam_t MyChassisParam; // 底盘运动学参�?
extern uint8_t g_motionActive;
extern uint8_t stat;
extern uint8_t qr111;
uint8_t rxBuffer1[256];
uint8_t rxBuffer2[10];
uint8_t txBuffer2[10];
uint8_t rxBuffer3[100];
uint8_t QRPacke[2];
uint8_t QRPacke1[2];
uint8_t Coulor[5];
uint8_t place[7] = {'0', '0', '0', '0', '0', '0', '\0'};
uint8_t debugTxBuffer[20];
volatile uint8_t vision_place_valid = 0U;
uint8_t distancestate=0;
uint8_t accValid = 0;
char displayBuffer[20];
volatile uint8_t jy61p_rx_enabled = 0U;
typedef enum {
    MOTOR_IDLE,
    MOTOR_ENABLING,
    MOTOR_MOVING,
    MOTOR_FINISHED
} MotorState_t;
extern int ball_2[5];
extern uint8_t outLetter[4];
MotorState_t motorState = MOTOR_IDLE;
uint32_t motorTimer = 0;
#define SERVO_BOOT_MAGIC_VALUE 0x53455256UL
#define SERVO_BOOT_MAGIC_ADDR  ((volatile uint32_t *)BKPSRAM_BASE)

static uint8_t boot_requires_servo_rehome(void)
{
    uint8_t requires_rehome = 0U;

    __HAL_RCC_PWR_CLK_ENABLE();
    HAL_PWR_EnableBkUpAccess();
    __HAL_RCC_BKPSRAM_CLK_ENABLE();

    if (*SERVO_BOOT_MAGIC_ADDR != SERVO_BOOT_MAGIC_VALUE) {
        *SERVO_BOOT_MAGIC_ADDR = SERVO_BOOT_MAGIC_VALUE;
        requires_rehome = 1U;
    }

    return requires_rehome;
}

/* USER CODE END PV */

/* Private function prototypes -----------------------------------------------*/
void SystemClock_Config(void);
/* USER CODE BEGIN PFP */

/* USER CODE END PFP */

/* Private user code ---------------------------------------------------------*/
/* USER CODE BEGIN 0 */
static uint8_t is_ascii_digit(uint8_t value)
{
    return (value >= (uint8_t)'0') && (value <= (uint8_t)'9');
}

static uint16_t s_filtered_vision_x = 0U;
static uint16_t s_filtered_vision_y = 0U;
static uint8_t s_filtered_vision_valid = 0U;

static uint8_t get_vision_xy_raw(uint16_t *vision_x, uint16_t *vision_y, uint16_t max_x, uint16_t max_y)
{
    uint8_t place_snapshot[6];
    uint8_t valid = 0U;

    __disable_irq();
    for (uint8_t i = 0U; i < 6U; i++) {
        place_snapshot[i] = place[i];
    }
    valid = vision_place_valid;
    __enable_irq();

    if (valid == 0U) {
        *vision_x = 0U;
        *vision_y = 0U;
        return 0U;
    }

    for (uint8_t i = 0U; i < 6U; i++) {
        if (is_ascii_digit(place_snapshot[i]) == 0U) {
            *vision_x = 0U;
            *vision_y = 0U;
            return 0U;
        }
    }

    *vision_x = 100U * (place_snapshot[0] - (uint8_t)'0') +
                10U * (place_snapshot[1] - (uint8_t)'0') +
                (place_snapshot[2] - (uint8_t)'0');
    *vision_y = 100U * (place_snapshot[3] - (uint8_t)'0') +
                10U * (place_snapshot[4] - (uint8_t)'0') +
                (place_snapshot[5] - (uint8_t)'0');

    if ((*vision_x > max_x) || (*vision_y > max_y)) {
        return 0U;
    }

    return 1U;
}

uint8_t get_vision_xy(uint16_t *vision_x, uint16_t *vision_y, uint16_t max_x, uint16_t max_y)
{
    uint16_t raw_x = 0U;
    uint16_t raw_y = 0U;
    uint8_t valid = get_vision_xy_raw(&raw_x, &raw_y, max_x, max_y);

    if (valid == 0U) {
        return 0U;
    }

    if (s_filtered_vision_valid == 0U) {
        s_filtered_vision_x = raw_x;
        s_filtered_vision_y = raw_y;
        s_filtered_vision_valid = 1U;
    } else {
        const float alpha = 0.25f;
        s_filtered_vision_x = (uint16_t)((1.0f - alpha) * s_filtered_vision_x + alpha * raw_x + 0.5f);
        s_filtered_vision_y = (uint16_t)((1.0f - alpha) * s_filtered_vision_y + alpha * raw_y + 0.5f);
    }

    *vision_x = s_filtered_vision_x;
    *vision_y = s_filtered_vision_y;
    return 1U;
}

static float clamp_float(float value, float min_value, float max_value)
{
    if (value > max_value) {
        return max_value;
    }

    if (value < min_value) {
        return min_value;
    }

    return value;
}

static void add_vector_by_angle(float angle_deg, float speed, float *vx, float *vy)
{
    float rad = angle_deg * 3.1415926f / 180.0f;

    *vx += speed * cosf(rad);
    *vy += speed * sinf(rad);
}

static uint8_t Vision_XY_PID_Control(uint16_t vision_x,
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
        integral_x = clamp_float(integral_x, -integral_limit_x, integral_limit_x);
        float derivative_x = (pid_initialized != 0U) ? ((error_x - last_error_x) / dt) : 0.0f;
        output_x = (kp_x * error_x) + (ki_x * integral_x) + (kd_x * derivative_x);
    } else {
        integral_x = 0.0f;
    }

    if (abs_error_y > (float)deadband_y_px) {
        integral_y += error_y * dt;
        integral_y = clamp_float(integral_y, -integral_limit_y, integral_limit_y);
        float derivative_y = (pid_initialized != 0U) ? ((error_y - last_error_y) / dt) : 0.0f;
        output_y = (kp_y * error_y) + (ki_y * integral_y) + (kd_y * derivative_y);
    } else {
        integral_y = 0.0f;
    }

    float vector_x = 0.0f;
    float vector_y = 0.0f;

    if (output_x > 0.0f) {
        add_vector_by_angle(angle_when_x_low, fabsf(output_x), &vector_x, &vector_y);
    } else if (output_x < 0.0f) {
        add_vector_by_angle(angle_when_x_high, fabsf(output_x), &vector_x, &vector_y);
    }

    if (output_y > 0.0f) {
        add_vector_by_angle(angle_when_y_low, fabsf(output_y), &vector_x, &vector_y);
    } else if (output_y < 0.0f) {
        add_vector_by_angle(angle_when_y_high, fabsf(output_y), &vector_x, &vector_y);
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
            speed = clamp_float(speed, min_speed_mps, max_speed_mps);
        }

        speed = clamp_float(speed, 0.0f, max_speed_mps);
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

static uint8_t s_vision_fb_phase = 0U;
static uint32_t s_vision_fb_stable_start_tick = 0U;
static uint32_t s_vision_fb_wait_start_tick = 0U;

void Vision_XY_PID_Then_Forward_Backward_Reset(void)
{
    s_vision_fb_phase = 0U;
    s_vision_fb_stable_start_tick = 0U;
    s_vision_fb_wait_start_tick = 0U;
}

uint8_t Vision_XY_PID_Then_Forward_Backward(uint16_t vision_x,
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
    if (s_vision_fb_phase == 0U) {
        uint8_t aligned = Vision_XY_PID_Control(vision_x, vision_y, valid,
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
            s_vision_fb_stable_start_tick = 0U;
            return 0U;
        }

        if (s_vision_fb_stable_start_tick == 0U) {
            s_vision_fb_stable_start_tick = now;
            return 0U;
        }

        if ((now - s_vision_fb_stable_start_tick) < stable_required_ms) {
            return 0U;
        }

        if ((forward_distance_m <= 0.0f) || (backward_distance_m <= 0.0f) || (move_speed_mps <= 0.0f)) {
            s_vision_fb_phase = 4U;
            return 1U;
        }

        uint32_t duration_ms = (uint32_t)((forward_distance_m / move_speed_mps) * 1000.0f + 0.5f);
        Move_StartTranslateForTime(forward_angle_deg, move_speed_mps, duration_ms);
        s_vision_fb_phase = 1U;
        return 0U;
    }

    if (s_vision_fb_phase == 1U) {
        Move_Update();
        if (g_motionActive != 0U) {
            s_vision_fb_phase = 2U;
            s_vision_fb_wait_start_tick = HAL_GetTick();
        }
        return 0U;
    }

    if (s_vision_fb_phase == 2U) {
        if ((HAL_GetTick() - s_vision_fb_wait_start_tick) < 500U) {
            return 0U;
        }

        uint32_t duration_ms = (uint32_t)((backward_distance_m / move_speed_mps) * 1000.0f + 0.5f);
        HAL_Delay(100);
        Move_StartTranslateForTime(backward_angle_deg, move_speed_mps, duration_ms);
        s_vision_fb_phase = 3U;
        return 0U;
    }

    if (s_vision_fb_phase == 3U) {
        Move_Update();
        if (g_motionActive != 0U) {
            s_vision_fb_phase = 4U;
            return 1U;
        }
        return 0U;
    }

    return 1U;
}

void JY61P_RxStart(void)
{
    jy61p_rx_enabled = 1U;
    angleValid = 0U;
    __HAL_UART_CLEAR_IDLEFLAG(&huart3);
    HAL_NVIC_ClearPendingIRQ(USART3_IRQn);
    HAL_NVIC_ClearPendingIRQ(DMA1_Stream1_IRQn);
    HAL_NVIC_EnableIRQ(DMA1_Stream1_IRQn);
    HAL_NVIC_EnableIRQ(USART3_IRQn);
    HAL_UARTEx_ReceiveToIdle_DMA(&huart3, rxBuffer3, sizeof(rxBuffer3));
    __HAL_DMA_DISABLE_IT(&hdma_usart3_rx, DMA_IT_HT);
}

void JY61P_RxStop(void)
{
    jy61p_rx_enabled = 0U;
    HAL_UART_DMAStop(&huart3);
    __HAL_UART_DISABLE_IT(&huart3, UART_IT_IDLE | UART_IT_RXNE | UART_IT_PE | UART_IT_ERR);
    HAL_NVIC_DisableIRQ(USART3_IRQn);
    HAL_NVIC_DisableIRQ(DMA1_Stream1_IRQn);
    HAL_NVIC_ClearPendingIRQ(USART3_IRQn);
    HAL_NVIC_ClearPendingIRQ(DMA1_Stream1_IRQn);
}
void HAL_UARTEx_RxEventCallback(UART_HandleTypeDef *huart, uint16_t Size)
{
    if(huart == &huart3)
    {
        if (jy61p_rx_enabled != 0U)
        {
            for(int i = 0; i < Size; i++)
            {
               ProcessReceivedData(rxBuffer3[i]);
            }
            HAL_UARTEx_ReceiveToIdle_DMA(&huart3, rxBuffer3, sizeof(rxBuffer3));
            __HAL_DMA_DISABLE_IT(&hdma_usart3_rx, DMA_IT_HT);
        }
    }
	if(huart==&huart5)
	{
	//HAL_UART_Transmit_DMA(&huart5,rxBuffer5,Size);
	//HAL_UARTEx_ReceiveToIdle_DMA(&huart5,rxBuffer5,sizeof(rxBuffer5));

	}
	__HAL_DMA_DISABLE_IT(&hdma_uart5_rx, DMA_IT_HT);
	if(huart==&huart4)
	{
	//HAL_UART_Transmit_DMA(&huart4,rxBuffer4,Size);
	//HAL_UARTEx_ReceiveToIdle_DMA(&huart4,rxBuffer4,sizeof(rxBuffer4));

	}
	__HAL_DMA_DISABLE_IT(&hdma_uart4_rx, DMA_IT_HT);
	if(huart == &huart2)
    {
        if(rxBuffer2[0] == 0xAA && rxBuffer2[3] == 0x55)
		{	 
			a = rxBuffer2[1];
          b = rxBuffer2[2];
          if (qr111 == 0)
          {
            QRPacke1[0]=a; QRPacke1[1]=b;          // GetTask1SequenceHexArray()之前收到的二维码
          } 
          else 
          {
            QRPacke[0]=a; QRPacke[1]=b;            // GetTask1SequenceHexArray()之后收到的二维码
          }
		}
		else if(rxBuffer2[0] == 0xAB && rxBuffer2[2] >= 0x55 && rxBuffer2[2] <= 0x59)
		{
			Coulor[rxBuffer2[2] - 0x55] = rxBuffer2[1];
			snprintf((char *)debugTxBuffer, sizeof(debugTxBuffer), "C:%c%c%c%c%c\r\n",
			         Coulor[0], Coulor[1], Coulor[2], Coulor[3], Coulor[4]);
			HAL_UART_Transmit(&huart3, debugTxBuffer, strlen((char *)debugTxBuffer), 10);
		}
		else if(rxBuffer2[0] == 0xAD && rxBuffer2[7] == 0x55)
		{
			place[0]=rxBuffer2[1];
			place[1]=rxBuffer2[2];
			place[2]=rxBuffer2[3];
			place[3]=rxBuffer2[4];
			place[4]=rxBuffer2[5];
			place[5]=rxBuffer2[6];
            vision_place_valid = 1U;
			snprintf((char *)debugTxBuffer, sizeof(debugTxBuffer), "P:%c%c%c,%c%c%c\r\n",
			         place[0], place[1], place[2], place[3], place[4], place[5]);
			HAL_UART_Transmit(&huart3, debugTxBuffer, strlen((char *)debugTxBuffer), 10);
		}
        HAL_UARTEx_ReceiveToIdle_DMA(&huart2, rxBuffer2, sizeof(rxBuffer2));    
		__HAL_DMA_DISABLE_IT(&hdma_usart2_rx, DMA_IT_HT);
    }
	
}
/* USER CODE END 0 */

/**
  * @brief  The application entry point.
  * @retval int
  */
int main(void)
{

  /* USER CODE BEGIN 1 */

  /* USER CODE END 1 */

  /* MCU Configuration--------------------------------------------------------*/

  /* Reset of all peripherals, Initializes the Flash interface and the Systick. */
  HAL_Init();

  /* USER CODE BEGIN Init */

  /* USER CODE END Init */

  /* Configure the system clock */
  SystemClock_Config();

  /* USER CODE BEGIN SysInit */

  /* USER CODE END SysInit */

  /* Initialize all configured peripherals */
  MX_GPIO_Init();
  MX_DMA_Init();
  MX_TIM4_Init();
  MX_TIM5_Init();
  MX_TIM8_Init();
  MX_UART4_Init();
  MX_UART5_Init();
  MX_USART1_UART_Init();
  MX_USART2_UART_Init();
  MX_USART3_UART_Init();
  HAL_NVIC_DisableIRQ(USART3_IRQn);
  HAL_NVIC_DisableIRQ(DMA1_Stream1_IRQn);
  //TIM4_CH1_Servo_Init();
  MX_TIM3_Init();
  /* USER CODE BEGIN 2 */
    if (TIM4_CH1_Servo_Init() != HAL_OK)
    {
      Error_Handler();
    }
    // 启动UART DMA接收
    HAL_UARTEx_ReceiveToIdle_DMA(&huart1,rxBuffer1,sizeof(rxBuffer1));
	__HAL_DMA_DISABLE_IT(&hdma_usart1_rx,DMA_IT_HT);
	
    //HAL_UARTEx_ReceiveToIdle_DMA(&huart4,rxBuffer4,sizeof(rxBuffer4));
	__HAL_DMA_DISABLE_IT(&hdma_uart4_rx,DMA_IT_HT);
	
	//HAL_UARTEx_ReceiveToIdle_DMA(&huart5,rxBuffer5,sizeof(rxBuffer5));
	__HAL_DMA_DISABLE_IT(&hdma_uart5_rx,DMA_IT_HT);
	
	HAL_UARTEx_ReceiveToIdle_DMA(&huart2,rxBuffer2,sizeof(rxBuffer2));
	__HAL_DMA_DISABLE_IT(&hdma_usart2_rx,DMA_IT_HT);
	
	// USART3�����ǽ��հ��迪��
    // 传感器初始化配置
	//HAL_TIM_Base_Start_IT(&htim8);
    JY61P_RxStart();
    JY61P_InitConfig();
    uint32_t gyro_wait_start = HAL_GetTick();  // �ȴ������ǽǶȰ������ڼ�¼��ʼyaw
    while ((angleValid == 0U) && ((HAL_GetTick() - gyro_wait_start) < 2000U))
    {
      HAL_Delay(10);
    }
    Move_Init();  // �����ǽǶ���Ч���¼��ʼyaw
    JY61P_RxStop();
  /* USER CODE END 2 */

  /* Infinite loop */
  /* USER CODE BEGIN WHILE */
	OLED_Init();
	//Gray_Trace_GPIO_Init(); 
  //Gray_Trace_GPIO_Init(); //确保GPIO已初始化
	//JY61P_CalibrateAccel();
//Move_StartTranslateForTime(0,0.1, 1000);
//Move_CircleForTime(0.8,0.13,0,10000);
//	Emm_V5_MMCL_Pos_Control(3, 1, 500, 30, 6400, false, true);
//	Emm_V5_MMCL_Pos_Control(4, 1, 500, 30, 6400, false, true);

////	// 然后发送多电机同步命令
//	Emm_V5_Multi_Motor_Cmd_UART5(0); HAL_Delay(1); 
//	Emm_V5_MMCL_Pos_Control(1, 1, 500, 30, 6400, false, true);
//	Emm_V5_MMCL_Pos_Control(2, 1, 500, 30, 6400, false, true);
//	Emm_V5_Multi_Motor_Cmd_UART4(0);  
// Move_RotateAngle(90,0,500, 30);
// //	Move_StartCircleForTime(0.8, 0.13,0,10000);
// Emm_V5_MMCL_Vel_Control(1, 1,100, 30,true);
// Emm_V5_MMCL_Vel_Control(2, 1,100, 30,true);
// Emm_V5_MMCL_Vel_Control(4, 1, 100, 30,true);
// Emm_V5_MMCL_Vel_Control(3, 1, 100, 30,true);
// Emm_V5_Multi_Motor_Cmd_UART5(0); HAL_Delay(1); 

//Emm_V5_Multi_Motor_Cmd_UART4(0); HAL_Delay(1);

stat=1;
	//开始之�?
	// task3(95);
	// task2(0); 
	// HAL_Delay(3000);
	//开始之�?
//   task2(-44); //舵机向上为负，向下为�?
//	task3(-23); //舵机向上为正，向下为�?
  HAL_TIM_PWM_Start(&htim4, TIM_CHANNEL_1);
  duoji_ts_2();
//   task_guanjun_1();
//  HAL_Delay(5000);
//   task_guanjun_2();
  if (boot_requires_servo_rehome()) {
    servo_set_start_position(2);
  } else {
    servo_sync_start_position(2);
  }
  task1_1_step1();
  //duoji_ts_2();
// __HAL_TIM_SET_COMPARE(&htim4, TIM_CHANNEL_1, 1400); // 新占空比30%
// task_yajun_1();
// HAL_Delay(3320);
// task_yajun_2();
// HAL_Delay(3320);
// task_guanjun_1();
// HAL_Delay(3000);
// task_guanjun_2();
// task_guanjun_up();
  //Move_StartTranslateForTime(225,0.3, 1000);
//   Vision_XY_PID_Then_Forward_Backward_Reset();
//CHANge(0);
CHANge(1);
//task_yajun_1();

  while (1)
  {
    			
    //   uint16_t vision_x = 0U;
    //   uint16_t vision_y = 0U;
    //   uint8_t vision_valid = get_vision_xy(&vision_x, &vision_y, 1280U, 960U);

    //   Vision_XY_PID_Then_Forward_Backward(vision_x, vision_y, vision_valid,
	// 										   610U, 1280U,
	// 										   470U, 960U,
	// 										   2U, 2U,
	// 										   0.0006f, 0.00000f, 0.0000f,
	// 										   0.0006f, 0.00000f, 0.0000f,
	// 										   0.007f, 0.14f,
	// 										   400.0f, 400.0f,
	// 										   15U,
	// 										   90.0f, 270.0f,
	// 										   0.0f, 180.0f,
	// 										   50U,
	// 										   0.053f, 0.108f,
	// 										   0.15f,
	// 										   0.0f, 180.0f);
    State();
   HAL_Delay(5);
   //task_guanjun_1();

    // task1_2_finish();
    //   int QR=2;
	// 	switch(QR)
	// 	{
	// 		case 1:  outLetter[0]='a'; outLetter[1]='b'; outLetter[2]='c';
	// 		break;
	// 		case 2:  outLetter[0]='a'; outLetter[1]='c'; outLetter[2]='b';
	// 		break;
	// 		case 3:  outLetter[0]='b'; outLetter[1]='a'; outLetter[2]='c';
	// 		break;
	// 		case 4:  outLetter[0]='b'; outLetter[1]='c'; outLetter[2]='a';
	// 		break;
	// 		case 5:  outLetter[0]='c'; outLetter[1]='a'; outLetter[2]='b';
	// 		break;
	// 		case 6:  outLetter[0]='c'; outLetter[1]='b'; outLetter[2]='a';
	// 		break;
	// 		default: 
	// 			outLetter[0]=outLetter[1]=outLetter[2]=outLetter[3]=0;
	// 			break;
	// 	}
    //     //task1_2_finish();
    //     HAL_Delay(1000);
    //     BuildBall2OrderFromQr();
    //     output_ball_alternating_second(ball_2[0]);
    //     HAL_Delay(1000);
    //     output_ball_alternating_second(ball_2[1]);
    //     HAL_Delay(1000);
    //     output_ball_alternating_second(ball_2[2]);
    //     HAL_Delay(1000);
    //     while(1)
    //     {

    //     };
    // OLED_ShowString(1, 1, "X:");
	  // OLED_ShowNum(1, 3, vision_x, 3);
	  // OLED_ShowString(2, 1, "Y:");
	  // OLED_ShowNum(2, 3, vision_y, 3);
	  // HAL_Delay(30);
	  
	 // HAL_Delay(1000);
    //Move_StopAll();
    //State();
	 //Move_Update();  
	  //XUNji();
   //Move_Circle(0.8, 0.4, 1);
   //HAL_Delay(8);
//	  OLED_ShowChar(1,1,Coulor[0]);
//	  OLED_ShowChar(2,1,Coulor[1]);
//	  OLED_ShowChar(3,1,Coulor[2]);
//	  OLED_ShowChar(4,1,Coulor[3]);
//	  OLED_ShowChar(4,3,Coulor[4]);
	  
//	  OLED_ShowHexNum(1, 1, place[0], 3);
//	  OLED_ShowHexNum(1, 5, place[1], 3);
//	  OLED_ShowHexNum(2, 1, place[2], 3);
//	  OLED_ShowHexNum(3, 1, place[3], 3);
//	  OLED_ShowHexNum(3, 5, place[4], 3);
//	  OLED_ShowHexNum(4, 1, place[5], 3);

//	  OLED_ShowHexNum(1, 1, QRPacke[0], 2);
//	  OLED_ShowHexNum(2, 1, QRPacke[1], 2);
		
//	  HAL_Delay(2000);
	  
    /* USER CODE END WHILE */

    /* USER CODE BEGIN 3 */
  }
  /* USER CODE END 3 */
}

/**
  * @brief System Clock Configuration
  * @retval None
  */
void SystemClock_Config(void)
{
  RCC_OscInitTypeDef RCC_OscInitStruct = {0};
  RCC_ClkInitTypeDef RCC_ClkInitStruct = {0};

  /** Configure the main internal regulator output voltage
  */
  __HAL_RCC_PWR_CLK_ENABLE();
  __HAL_PWR_VOLTAGESCALING_CONFIG(PWR_REGULATOR_VOLTAGE_SCALE1);

  /** Initializes the RCC Oscillators according to the specified parameters
  * in the RCC_OscInitTypeDef structure.
  */
  RCC_OscInitStruct.OscillatorType = RCC_OSCILLATORTYPE_HSE;
  RCC_OscInitStruct.HSEState = RCC_HSE_ON;
  RCC_OscInitStruct.PLL.PLLState = RCC_PLL_ON;
  RCC_OscInitStruct.PLL.PLLSource = RCC_PLLSOURCE_HSE;
  RCC_OscInitStruct.PLL.PLLM = 4;
  RCC_OscInitStruct.PLL.PLLN = 144;
  RCC_OscInitStruct.PLL.PLLP = RCC_PLLP_DIV2;
  RCC_OscInitStruct.PLL.PLLQ = 4;
  if (HAL_RCC_OscConfig(&RCC_OscInitStruct) != HAL_OK)
  {
    Error_Handler();
  }

  /** Initializes the CPU, AHB and APB buses clocks
  */
  RCC_ClkInitStruct.ClockType = RCC_CLOCKTYPE_HCLK|RCC_CLOCKTYPE_SYSCLK
                              |RCC_CLOCKTYPE_PCLK1|RCC_CLOCKTYPE_PCLK2;
  RCC_ClkInitStruct.SYSCLKSource = RCC_SYSCLKSOURCE_PLLCLK;
  RCC_ClkInitStruct.AHBCLKDivider = RCC_SYSCLK_DIV1;
  RCC_ClkInitStruct.APB1CLKDivider = RCC_HCLK_DIV4;
  RCC_ClkInitStruct.APB2CLKDivider = RCC_HCLK_DIV2;

  if (HAL_RCC_ClockConfig(&RCC_ClkInitStruct, FLASH_LATENCY_4) != HAL_OK)
  {
    Error_Handler();
  }
}

/* USER CODE BEGIN 4 */
//void HAL_TIM_PeriodElapsedCallback(TIM_HandleTypeDef *htim)
//{
//	if(htim==&htim8)
//	{
//		count++;
//		if(count>=1000)
//		{
//			count=0;
//			count1++;
//		}
//	}
//}
/* USER CODE END 4 */

/**
  * @brief  This function is executed in case of error occurrence.
  * @retval None
  */
void Error_Handler(void)
{
  /* USER CODE BEGIN Error_Handler_Debug */
  /* User can add his own implementation to report the HAL error return state */
  __disable_irq();
  while (1)
  {
  }
  /* USER CODE END Error_Handler_Debug */
}
#ifdef USE_FULL_ASSERT
/**
  * @brief  Reports the name of the source file and the source line number
  *         where the assert_param error has occurred.
  * @param  file: pointer to the source file name
  * @param  line: assert_param error line source number
  * @retval None
  */
void assert_failed(uint8_t *file, uint32_t line)
{
  /* USER CODE BEGIN 6 */
  /* User can add his own implementation to report the file name and line number,
     ex: printf("Wrong parameters value: file %s on line %d\r\n", file, line) */
  /* USER CODE END 6 */
}
#endif /* USE_FULL_ASSERT */
