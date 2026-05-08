/*
 * main.c
 *
 *  Created on: Mar 26, 2026
 *      Author: bhoomika
 */

#include "main.h"
#include "string.h"
#include "math.h"
#include <stdio.h>
#include <stdint.h>
#include <stdbool.h>
#include <stdlib.h>

#define TRUE   1
#define FALSE  0

TIM_HandleTypeDef htim2;
TIM_HandleTypeDef htim3;
UART_HandleTypeDef huart1;

#define RX_BUFFER_SIZE  32
uint16_t idx = 0;
uint8_t rx_char;
uint8_t rx_buffer[RX_BUFFER_SIZE];
uint8_t msg_buffer[RX_BUFFER_SIZE];
volatile uint8_t rx_cplt_flag = 0;
volatile uint8_t prev_z = 0;

typedef struct{
	volatile bool is_moving;
	volatile float start, target, duration_ms;
	volatile float a0, a2, a3, curr, curr_time;
} ServoState;

typedef struct{
	volatile bool is_moving;
	volatile float start, target, duration_ms;
	volatile float curr_time, calculated_pos;
	volatile int32_t step_cnt;
	float steps_per_mm;
} LinearActuator;

ServoState servo_shoulder;
ServoState servo_elbow;
ServoState servo_wrist;
ServoState servo_cutter;

LinearActuator actuator_z;

float goal_x = 0.0f, goal_y = 0.0f, goal_z = 0.0f, goal_pitch = 0.0f, goal_cut = 0.0f;
float angle[4] = {0.0f, 0.0f, 0.0f, 0.0f};

uint8_t state = STATE_IDLE;

void SystemClockConfig(uint8_t clock_freq);

void TIM2_Init(void);

void UART1_Init(void);

void GPIO_Init(void);

void Compute_RX_Angles(void);

void PWM_Driver_Update(uint32_t channel, float angle);

void Plan_Servo_Move(ServoState *servo, float goal, float duration_s);

void Plan_Stepper_Move(float goal_mm, float duration_s);

void Calculate_IK(void);

void Error_Handler(void);

int main(void){

	HAL_Init();

	SystemClockConfig(SYS_CLK_FREQ_50MHZ);

	GPIO_Init();

	TIM2_Init();

	UART1_Init();

	if(HAL_TIM_PWM_Start(&htim2, TIM_CHANNEL_1) != HAL_OK)
	{
		Error_Handler();
	}
	HAL_Delay(500);
	if(HAL_TIM_PWM_Start(&htim2, TIM_CHANNEL_2) != HAL_OK)
	{
		Error_Handler();
	}
	HAL_Delay(500);
	if(HAL_TIM_PWM_Start(&htim2, TIM_CHANNEL_3) != HAL_OK)
	{
		Error_Handler();
	}
	HAL_Delay(500);
	if(HAL_TIM_Base_Start_IT(&htim3) != HAL_OK)
	{
		Error_Handler();
	}
	HAL_Delay(500);
	actuator_z.steps_per_mm = 25.0f;
	actuator_z.step_cnt = 0;
	actuator_z.is_moving = false;

	while(HAL_UART_Receive_IT(&huart1, &rx_char, 1) != HAL_OK);

	servo_shoulder.curr = 90.0f;
	PWM_Driver_Update(TIM_CHANNEL_1, 90.0f);
	HAL_Delay(1000);

	servo_elbow.curr = 90.0f;
	PWM_Driver_Update(TIM_CHANNEL_2, 90.0f);
	HAL_Delay(1000);

	servo_wrist.curr = 90.0f;
	PWM_Driver_Update(TIM_CHANNEL_3, 90.0f);
	HAL_Delay(500);
//	rx_cplt_flag = 1;
	while(1)
	{
		if(rx_cplt_flag == 1)
		{
			if(!servo_shoulder.is_moving && !servo_elbow.is_moving)
			{
				Compute_RX_Angles();
				if(state == STATE_IDLE)
				{
				if((((goal_x * goal_x) + (goal_y*goal_y))/100) < 2704)

				{
					Calculate_IK();

					Plan_Servo_Move(&servo_shoulder, angle[0], 5.0f);
//					HAL_Delay(500);
					Plan_Servo_Move(&servo_elbow, angle[1], 5.0f);
//					HAL_Delay(500);
//					Plan_Servo_Move(&servo_wrist, angle[3], 2.0f);
//					HAL_Delay(500);
					Plan_Stepper_Move(angle[2], 5.0f);

//					HAL_Delay(500);
					sprintf((char*)msg_buffer, "ARRIVED\n");
					while(HAL_UART_Transmit_IT(&huart1, msg_buffer, strlen((char*)msg_buffer)) != HAL_OK);
						state = STATE_MOVING_ARM;

				}
				}

				else if(state == STATE_WAITING_SEG)
				{
					Plan_Servo_Move(&servo_wrist, goal_pitch, 2.0f);
					state = STATE_MOVING_WRIST;
				}
				rx_cplt_flag = 0;
			}

		}

		if(state == STATE_MOVING_ARM)
		{
			if(!servo_shoulder.is_moving && !servo_elbow.is_moving && !actuator_z.is_moving)
			{
				sprintf((char*)msg_buffer, "ARRIVED\n");
				while(HAL_UART_Transmit_IT(&huart1, msg_buffer, strlen((char*)msg_buffer)) != HAL_OK);

				state = STATE_WAITING_SEG;
			}
		}
		else if(state == STATE_MOVING_WRIST)
		{
			if(!servo_wrist.is_moving)
			{
				if(goal_cut == 1)
				{
					Plan_Servo_Move(&servo_cutter, CUTTER_CLOSED, 0.5f);
					while(servo_cutter.is_moving) { HAL_Delay(10); }

					HAL_Delay(500);

					Plan_Servo_Move(&servo_cutter, CUTTER_OPEN, 0.5f);
					while(servo_cutter.is_moving) { HAL_Delay(10); }
				}

				sprintf((char*)msg_buffer, "COMPLETED\n");
				while(HAL_UART_Transmit_IT(&huart1, msg_buffer, strlen((char*)msg_buffer)) != HAL_OK);

				state = STATE_IDLE;
			}
		}
	}
	return 0;
}
void SystemClockConfig(uint8_t clock_freq)
{
	RCC_OscInitTypeDef osc_init;
	RCC_ClkInitTypeDef clk_init;
	uint32_t flatency = 0;

	osc_init.OscillatorType       = RCC_OSCILLATORTYPE_HSE | RCC_OSCILLATORTYPE_LSE;
	osc_init.HSEState             = RCC_HSE_ON;
	osc_init.LSEState             = RCC_LSE_ON;
	osc_init.PLL.PLLState         = RCC_PLL_ON;
	osc_init.PLL.PLLSource        = RCC_PLLSOURCE_HSE;

	switch(clock_freq)
	{
	case SYS_CLK_FREQ_50MHZ:
	{
		osc_init.PLL.PLLM = 25;
		osc_init.PLL.PLLN = 100;
		osc_init.PLL.PLLP = 2;
		osc_init.PLL.PLLQ = 2;

		clk_init.ClockType      = RCC_CLOCKTYPE_SYSCLK | RCC_CLOCKTYPE_HCLK | RCC_CLOCKTYPE_PCLK1 | RCC_CLOCKTYPE_PCLK2;
		clk_init.SYSCLKSource   = RCC_SYSCLKSOURCE_PLLCLK;
		clk_init.AHBCLKDivider  = RCC_SYSCLK_DIV1;
		clk_init.APB1CLKDivider = RCC_HCLK_DIV1;
		clk_init.APB2CLKDivider = RCC_HCLK_DIV1;

		flatency = FLASH_ACR_LATENCY_1WS;

		break;

	}
	case SYS_CLK_FREQ_80MHZ:
	{
		osc_init.PLL.PLLM = 25;
		osc_init.PLL.PLLN = 160;
		osc_init.PLL.PLLP = 2;
		osc_init.PLL.PLLQ = 2;

		clk_init.ClockType      = RCC_CLOCKTYPE_SYSCLK | RCC_CLOCKTYPE_HCLK | RCC_CLOCKTYPE_PCLK1 | RCC_CLOCKTYPE_PCLK2;
		clk_init.SYSCLKSource   = RCC_SYSCLKSOURCE_PLLCLK;
		clk_init.AHBCLKDivider  = RCC_SYSCLK_DIV1;
		clk_init.APB1CLKDivider = RCC_HCLK_DIV2;
		clk_init.APB2CLKDivider = RCC_HCLK_DIV1;

		flatency = FLASH_ACR_LATENCY_3WS;

		break;

	}
	case SYS_CLK_FREQ_100MHZ:
	{
		//enable the clock for power controller//
		__HAL_RCC_PWR_CLK_ENABLE();

		//set regulator voltage scale as 1//
		__HAL_PWR_VOLTAGESCALING_CONFIG(PWR_REGULATOR_VOLTAGE_SCALE1);

//		//turn on the over drive mode of the voltage regulator//
		osc_init.PLL.PLLM = 25;
		osc_init.PLL.PLLN = 200;
		osc_init.PLL.PLLP = 2;
		osc_init.PLL.PLLQ = 2;

		clk_init.ClockType      = RCC_CLOCKTYPE_SYSCLK | RCC_CLOCKTYPE_HCLK | RCC_CLOCKTYPE_PCLK1 | RCC_CLOCKTYPE_PCLK2;
		clk_init.SYSCLKSource   = RCC_SYSCLKSOURCE_PLLCLK;
		clk_init.AHBCLKDivider  = RCC_SYSCLK_DIV1;
		clk_init.APB1CLKDivider = RCC_HCLK_DIV2;
		clk_init.APB2CLKDivider = RCC_HCLK_DIV1;

		flatency = FLASH_ACR_LATENCY_4WS;

		break;
	}
	default:
		return;

	}

	//enables the PLL engine//
	if(HAL_RCC_OscConfig(&osc_init) != HAL_OK)
	{
		Error_Handler();
	}

	if(HAL_RCC_ClockConfig(&clk_init, flatency) != HAL_OK)
	{
		Error_Handler();
	}

	//SYSTICK Configurations//
	//to enable the interrupts for every 1ms//
	HAL_SYSTICK_Config(HAL_RCC_GetHCLKFreq() / 1000);

	HAL_SYSTICK_CLKSourceConfig(SYSTICK_CLKSOURCE_HCLK);

}

void TIM2_Init(void)
{
	TIM_OC_InitTypeDef TIM2_PWM_Config;
	htim2.Instance               = TIM2;
	htim2.Init.CounterMode       = TIM_COUNTERMODE_UP;
	htim2.Init.Prescaler         = 50 - 1;
	htim2.Init.Period            = 20000 - 1;

	htim3.Instance               = TIM3;
	htim3.Init.CounterMode       = TIM_COUNTERMODE_UP;
	htim3.Init.Prescaler         = 50 - 1;
	htim3.Init.Period            = 1000 - 1;

	if( HAL_TIM_Base_Init(&htim3) != HAL_OK)
	{
		Error_Handler();
	}

	if(HAL_TIM_PWM_Init(&htim2) != HAL_OK)
	{
		Error_Handler();
	}

	TIM2_PWM_Config.OCMode     = TIM_OCMODE_PWM1;
	TIM2_PWM_Config.OCPolarity = TIM_OCPOLARITY_HIGH;
	TIM2_PWM_Config.Pulse      = 1500;

	if(HAL_TIM_PWM_ConfigChannel(&htim2, &TIM2_PWM_Config, TIM_CHANNEL_1) != HAL_OK)
	{
		Error_Handler();
	}
	TIM2_PWM_Config.Pulse      = 1500;
	if(HAL_TIM_PWM_ConfigChannel(&htim2, &TIM2_PWM_Config, TIM_CHANNEL_2) != HAL_OK)
	{
		Error_Handler();
	}
//	TIM2_PWM_Config.Pulse      = 1500;
	if(HAL_TIM_PWM_ConfigChannel(&htim2, &TIM2_PWM_Config, TIM_CHANNEL_3) != HAL_OK)
	{
		Error_Handler();
	}

}

void UART1_Init(void){
	huart1.Instance         = USART1;
	huart1.Init.BaudRate    = 115200;
	huart1.Init.WordLength  = UART_WORDLENGTH_8B;
	huart1.Init.StopBits    = UART_STOPBITS_1;
	huart1.Init.Parity      = UART_PARITY_NONE;
	huart1.Init.HwFlowCtl   = UART_HWCONTROL_NONE;
	huart1.Init.Mode        = UART_MODE_TX_RX;

	if(HAL_UART_Init(&huart1) != HAL_OK)
	{	//Problem has been occured
		Error_Handler();
	}
}

void GPIO_Init(void)
{
	GPIO_InitTypeDef GPIO_InitStruct = {0};
	__HAL_RCC_GPIOB_CLK_ENABLE();
	HAL_GPIO_WritePin(DIR_PORT, DIR_PIN, GPIO_PIN_RESET);
	HAL_GPIO_WritePin(STEP_PORT, STEP_PIN, GPIO_PIN_RESET);
	GPIO_InitStruct.Pin   = DIR_PIN | STEP_PIN;
	GPIO_InitStruct.Mode  = GPIO_MODE_OUTPUT_PP;
	GPIO_InitStruct.Pull  = GPIO_NOPULL;
	GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_HIGH;

	HAL_GPIO_Init(GPIOB, &GPIO_InitStruct);

	__HAL_RCC_GPIOC_CLK_ENABLE();
	GPIO_InitTypeDef LED;
	LED.Mode = GPIO_MODE_OUTPUT_PP;
	LED.Pin  = GPIO_PIN_13;
	LED.Pull = GPIO_NOPULL;
	HAL_GPIO_Init(GPIOC, &LED);
}

void HAL_UART_RxCpltCallback(UART_HandleTypeDef *huart)
{
	if(huart->Instance == USART1)
	{
		if(rx_char == '\n')
		{
			if(idx > 0)
			{
				rx_buffer[idx] = '\0';
				idx = 0;
				rx_cplt_flag = 1;
			}
		}
		else if(idx < RX_BUFFER_SIZE - 1)
		{
			rx_buffer[idx++] = rx_char;
		}
	}
	HAL_UART_Receive_IT(&huart1, &rx_char, 1);
}

void HAL_TIM_PeriodElapsedCallback(TIM_HandleTypeDef *htim)
{
	if(htim->Instance == TIM3)
	{
		HAL_GPIO_TogglePin(GPIOC, GPIO_PIN_13);

        // --- Z-AXIS STEPPER ---
		if(actuator_z.is_moving)
		{
			static uint8_t step_div = 0;
			step_div++;
			if(step_div >= 10)
			{
				step_div = 0;
				actuator_z.curr_time += 1.0f;
				if(actuator_z.curr_time >= actuator_z.duration_ms) actuator_z.is_moving = false;
				else
				{
					float t = actuator_z.curr_time / actuator_z.duration_ms;
					float e = (3.0f * t * t) - (2.0f * t * t * t);
					actuator_z.calculated_pos = actuator_z.start + ((actuator_z.target - actuator_z.start) * e);

					int32_t req_steps = (int32_t)(actuator_z.calculated_pos * actuator_z.steps_per_mm);

					if(req_steps > actuator_z.step_cnt)
					{
						HAL_GPIO_WritePin(DIR_PORT, DIR_PIN, GPIO_PIN_RESET);
						for(volatile int d = 0; d < 100; d++);
						HAL_GPIO_WritePin(STEP_PORT, STEP_PIN, GPIO_PIN_RESET);
						for(volatile int d = 0; d < 100; d++);
						HAL_GPIO_WritePin(STEP_PORT, STEP_PIN, GPIO_PIN_SET);
						actuator_z.step_cnt ++;
					}
					else if(req_steps < actuator_z.step_cnt)
					{
						HAL_GPIO_WritePin(DIR_PORT, DIR_PIN, GPIO_PIN_SET);
						for(volatile int d = 0; d < 100; d++);
						HAL_GPIO_WritePin(STEP_PORT, STEP_PIN, GPIO_PIN_RESET);
						for(volatile int d = 0; d < 100; d++);
						HAL_GPIO_WritePin(STEP_PORT, STEP_PIN, GPIO_PIN_SET);
						actuator_z.step_cnt --;
					}
				}
			}
		}



        // --- SERVOS ---
		static uint8_t tick_divider = 0;
		tick_divider++;
		if(tick_divider >= 10)
		{
			tick_divider = 0;

            // SHOULDER
			if(servo_shoulder.is_moving)
			{
				servo_shoulder.curr_time += 10.0f;
				if(servo_shoulder.curr_time >= servo_shoulder.duration_ms)
				{
					servo_shoulder.curr = servo_shoulder.target;
					servo_shoulder.is_moving = false;
				}
				else
				{
                    // Normalized time (0.0 to 1.0)
                    float u = servo_shoulder.curr_time / servo_shoulder.duration_ms;
                    // Safe S-Curve math
                    float ease = (3.0f * u * u) - (2.0f * u * u * u);
                    servo_shoulder.curr = servo_shoulder.start + ((servo_shoulder.target - servo_shoulder.start) * ease);
				}
                PWM_Driver_Update(TIM_CHANNEL_1, servo_shoulder.curr);
			}

            // ELBOW
			if(servo_elbow.is_moving)
			{
			    servo_elbow.curr_time += 10.0f;
				if(servo_elbow.curr_time >= servo_elbow.duration_ms)
				{
					servo_elbow.curr = servo_elbow.target;
					servo_elbow.is_moving = false;
				}
				else
				{
                    float u = servo_elbow.curr_time / servo_elbow.duration_ms;
                    float ease = (3.0f * u * u) - (2.0f * u * u * u);
                    servo_elbow.curr = servo_elbow.start + ((servo_elbow.target - servo_elbow.start) * ease);
				}
                PWM_Driver_Update(TIM_CHANNEL_2, servo_elbow.curr);
			}

            // WRIST
			if(servo_wrist.is_moving)
			{
				servo_wrist.curr_time += 10.0f;
				if(servo_wrist.curr_time >= servo_wrist.duration_ms)
				{
					servo_wrist.curr = servo_wrist.target;
					servo_wrist.is_moving = false;
				}
				else
				{
                    float u = servo_wrist.curr_time / servo_wrist.duration_ms;
                    float ease = (3.0f * u * u) - (2.0f * u * u * u);
                    servo_wrist.curr = servo_wrist.start + ((servo_wrist.target - servo_wrist.start) * ease);
				}
                PWM_Driver_Update(TIM_CHANNEL_3, servo_wrist.curr);
			}
		}
	}
}

void Compute_RX_Angles(void)
{
	char *token = strtok((char*)rx_buffer, "#");
	if(state == STATE_IDLE)
	{
		if(token != NULL)
		{
		goal_x = atof(token);
		token = strtok(NULL, "#");

			if(token != NULL)
			{
				goal_y = atof(token);
				token = strtok(NULL, "\n");

				if(token != NULL) goal_z = atof(token) - 11.5f;
			}
		}
	}

	else if(state == STATE_WAITING_SEG)
	{
		goal_pitch = atof(token);
		token = strtok(NULL, "\n");
		if(token != NULL) goal_cut = atoi(token);
	}
}

void PWM_Driver_Update(uint32_t channel, float angle)
{
	if(channel == TIM_CHANNEL_1) angle = 180.0 - angle;
	if(angle < 0.0f) angle = 0.0f;
	if(angle > 170.0f) angle = 170.0f;

	uint16_t ticks = SERVO_MIN_TICKS + (uint16_t)((angle / 180.0f) * (SERVO_MAX_TICKS - SERVO_MIN_TICKS));

	__HAL_TIM_SET_COMPARE(&htim2, channel, ticks);
}

//void Plan_Servo_Move(ServoState *servo, float goal, float duration_s)
//{
//	if(servo->is_moving) return;
//	servo->start       = servo->curr;
//	servo->target      = goal;
//	servo->duration_ms = duration_s * 1000.0f;
//
//	float D = servo->duration_ms;
//	float del = goal - servo->start;
//
//	servo->a0 = servo->start;
//	servo->a2 = (3.0f / (D * D)) * del;
//	servo->a3 = (-2.0f / (D * D * D)) * del;
//
//	servo->curr_time = 0.0f;
//	servo->is_moving = true;
//}

void Plan_Servo_Move(ServoState *servo, float goal, float duration_s)
{
    if(servo->is_moving) return;
    servo->start       = servo->curr;
    servo->target      = goal;
    servo->duration_ms = duration_s * 1000.0f;
    servo->curr_time   = 0.0f;
    servo->is_moving   = true;
}

void Plan_Stepper_Move(float goal_mm, float duration_s)
{
	if(actuator_z.is_moving) return;
	actuator_z.start = (1.0f * actuator_z.step_cnt) / actuator_z.steps_per_mm;
	actuator_z.target = goal_mm;
	actuator_z.duration_ms = duration_s * 1000.0f;
    actuator_z.curr_time = 0.0f;
	actuator_z.is_moving = true;
}
//void Plan_Stepper_Move(float goal_mm, float duration_s)
//{
//	if(actuator_z.is_moving) return;
//	actuator_z.start = (1.0f * actuator_z.step_cnt) / actuator_z.steps_per_mm;
//	actuator_z.target = goal_mm;
//	actuator_z.duration_ms = duration_s * 1000.0f;
//
//	float D = actuator_z.duration_ms;
//	float del = goal_mm - actuator_z.start;
//
//	actuator_z.a0 = actuator_z.start;
//	actuator_z.a2 = (3.0f / (D * D)) * del;
//	actuator_z.a3 = -(2.0f / (D * D * D)) * del;
//
//	actuator_z.curr_time = 0.0f;
//	actuator_z.is_moving = true;
//
//}

void Calculate_IK(void)
{

    // Z AXIS & WORKSPACE CLAMPS
    angle[2] = goal_z - POST_OFFSET;
    if(angle[2] < 0.0f) angle[2] = 0.0f;

    float reach_sq   = (goal_x * goal_x) + (goal_y * goal_y);
    float reach_dist = sqrtf(reach_sq);
    float max_reach  = L1 + L2 - 0.5f;

    if(reach_dist > max_reach)
    {
        float scale  = max_reach / reach_dist;
        goal_x      *= scale;
        goal_y      *= scale;
        reach_sq     = (goal_x * goal_x) + (goal_y * goal_y);
        reach_dist   = max_reach;
    }

    float min_reach = fabsf(L1 - L2) + 0.5f;
    if(reach_dist < min_reach)
    {
        float scale  = min_reach / reach_dist;
        goal_x      *= scale;
        goal_y      *= scale;
        reach_sq     = (goal_x * goal_x) + (goal_y * goal_y);
        reach_dist   = min_reach;
    }

    // RAW TRIGONOMETRY

    float cos_theta2 = (reach_sq - (L1 * L1) - (L2 * L2)) / (2.0f * L1 * L2);
    if(cos_theta2 >  1.0f) cos_theta2 =  1.0f;
    if(cos_theta2 < -1.0f) cos_theta2 = -1.0f;

    float theta2_rad = acosf(cos_theta2);
    float theta2_deg = theta2_rad * (180.0f / PI);

    float k1 = L1 + L2 * cosf(theta2_rad);
    float k2 =       L2 * sinf(theta2_rad);


    // DYNAMIC CONFIGURATION CALCULATOR
    // Calculate both possible physical solutions


    //  Elbow-Up (Subtracting atan2, Adding to 90)
    float t1_rad_up = atan2f(goal_y, goal_x) - atan2f(k2, k1);
    float t1_up     = t1_rad_up * (180.0f / PI);
    float t2_up     = 90.0f + theta2_deg;

    //Elbow-Down (Adding atan2, Subtracting from 90)
    float t1_rad_down = atan2f(goal_y, goal_x) + atan2f(k2, k1);
    float t1_down     = t1_rad_down * (180.0f / PI);
    float t2_down     = 90.0f - theta2_deg;

    bool up_valid   = (t1_up >= 45.0f && t1_up <= 135.0f) && (t2_up >= 5.0f && t2_up <= 175.0f);
    bool down_valid = (t1_down >= 45.0f && t1_down <= 135.0f) && (t2_down >= 5.0f && t2_down <= 175.0f);

    float final_t1 = 0.0f;
    float final_t2 = 0.0f;

    if (up_valid && !down_valid)
    {
        // Only Elbow-Up is safe
        final_t1 = t1_up;
        final_t2 = t2_up;
    }
    else if (!up_valid && down_valid)
    {
        // Only Elbow-Down is safe
        final_t1 = t1_down;
        final_t2 = t2_down;
    }
    else
    {
        float up_penalty   = fabsf(t1_up - 90.0f) + fabsf(t2_up - 90.0f);
        float down_penalty = fabsf(t1_down - 90.0f) + fabsf(t2_down - 90.0f);

        if (down_penalty < up_penalty)
        {
            final_t1 = t1_down;
            final_t2 = t2_down;
        }
        else
        {
            final_t1 = t1_up;
            final_t2 = t2_up;
        }
    }


    angle[0] = final_t1;
    angle[1] = final_t2;
    angle[3] = 90.0f;

    if(angle[0] <   45.0f) angle[0] =   45.0f;
    if(angle[0] > 135.0f) angle[0] = 135.0f;

    if(angle[1] <   5.0f) angle[1] =   5.0f;
    if(angle[1] > 180.0f) angle[1] = 180.0f;

    if(angle[3] <   0.0f) angle[3] =   0.0f;
    if(angle[3] > 180.0f) angle[3] = 180.0f;
}

void Error_Handler(void)
{
	while(1);
}
