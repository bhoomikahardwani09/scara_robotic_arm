/*
 * msp.c
 *
 *  Created on: Mar 26, 2026
 *      Author: bhoomika
 */

#include "stm32f4xx_hal.h"

//LOW LEVEL PROCESSOR SPECIFIC INITIALISATIONS
void HAL_MspInit(void)
{
	//1. Set up the priority grouping of the arm cortex mx processor
	HAL_NVIC_SetPriorityGrouping(NVIC_PRIORITYGROUP_4);

	//2.enable the required system exceptions of the arm cortex mx processor
	//Enabled the system exception : USGFAULTENA, BUSFAULTENA, MEMFAULTENA
	SCB->SHCSR |= 0x7 << 16;

	//3.configure the priority for the system exceptions
	//default priority will be set to 0
	HAL_NVIC_SetPriority(MemoryManagement_IRQn, 0, 0);
	HAL_NVIC_SetPriority(BusFault_IRQn, 0, 0);
	HAL_NVIC_SetPriority(UsageFault_IRQn, 0, 0);

}
void HAL_TIM_Base_MspInit(TIM_HandleTypeDef* htim_base)
{
  GPIO_InitTypeDef GPIO_InitStruct = {0};
  if(htim_base->Instance == TIM3)
  {
    /* Peripheral clock enable */
    __HAL_RCC_TIM3_CLK_ENABLE();
    /**TIM3 GPIO Configuration
       PA6     ------> TIM3_CH1
   */
    GPIO_InitStruct.Pin = GPIO_PIN_6;
    GPIO_InitStruct.Mode = GPIO_MODE_AF_PP;
    GPIO_InitStruct.Pull = GPIO_NOPULL;
    GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_LOW;
    GPIO_InitStruct.Alternate = GPIO_AF2_TIM3;
    HAL_GPIO_Init(GPIOA, &GPIO_InitStruct);

    /* Enable the Interrupt in the NVIC */
    HAL_NVIC_SetPriority(TIM3_IRQn, 0, 0);
    HAL_NVIC_EnableIRQ(TIM3_IRQn);
  }
}

void HAL_TIM_PWM_MspInit(TIM_HandleTypeDef *htim)
{
	GPIO_InitTypeDef timoc_ch_gpio = {0}; // Fix garbage memory

	if(htim->Instance == TIM2)
	{
		// 1. TURN ON ALL PERIPHERAL CLOCKS FIRST
		__HAL_RCC_TIM2_CLK_ENABLE();
		__HAL_RCC_GPIOA_CLK_ENABLE(); // <--- FIXED: Turn on Port A power!
		__HAL_RCC_GPIOB_CLK_ENABLE(); // <--- FIXED: Turn on Port B power!

		// 2. Configure PA0, PA1, PA3 (Channels 1, 2, 4)
		timoc_ch_gpio.Pin       = GPIO_PIN_5 | GPIO_PIN_1 | GPIO_PIN_3;
		timoc_ch_gpio.Mode      = GPIO_MODE_AF_PP;
		timoc_ch_gpio.Pull      = GPIO_NOPULL;
		timoc_ch_gpio.Speed     = GPIO_SPEED_FREQ_LOW;
		timoc_ch_gpio.Alternate = GPIO_AF1_TIM2;
		HAL_GPIO_Init(GPIOA, &timoc_ch_gpio);

		// 3. Configure PB10 (Channel 3 / Wrist)
		timoc_ch_gpio.Pin       = GPIO_PIN_10;
		timoc_ch_gpio.Mode      = GPIO_MODE_AF_PP;
		timoc_ch_gpio.Pull      = GPIO_NOPULL;
		timoc_ch_gpio.Speed     = GPIO_SPEED_FREQ_LOW;
		timoc_ch_gpio.Alternate = GPIO_AF1_TIM2;
		HAL_GPIO_Init(GPIOB, &timoc_ch_gpio);

		// 4. NVIC settings
		HAL_NVIC_SetPriority(TIM2_IRQn, 15, 0);
		HAL_NVIC_EnableIRQ(TIM2_IRQn);
	}
}

void HAL_TIM_MspPostInit(TIM_HandleTypeDef* htim)
{
  GPIO_InitTypeDef GPIO_InitStruct = {0};
  if(htim->Instance==TIM2)
  {
    /* USER CODE BEGIN TIM2_MspPostInit 0 */

    /* USER CODE END TIM2_MspPostInit 0 */
    __HAL_RCC_GPIOA_CLK_ENABLE();
    /**TIM2 GPIO Configuration
    PA0-WKUP     ------> TIM2_CH1
    PA1     ------> TIM2_CH2
    */
    GPIO_InitStruct.Pin = GPIO_PIN_0|GPIO_PIN_1;
    GPIO_InitStruct.Mode = GPIO_MODE_AF_PP;
    GPIO_InitStruct.Pull = GPIO_NOPULL;
    GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_LOW;
    GPIO_InitStruct.Alternate = GPIO_AF1_TIM2;
    HAL_GPIO_Init(GPIOA, &GPIO_InitStruct);

    /* USER CODE BEGIN TIM2_MspPostInit 1 */

    /* USER CODE END TIM2_MspPostInit 1 */
  }
  else if(htim->Instance==TIM3)
  {
    /* USER CODE BEGIN TIM3_MspPostInit 0 */

    /* USER CODE END TIM3_MspPostInit 0 */

    __HAL_RCC_GPIOA_CLK_ENABLE();
    /**TIM3 GPIO Configuration
    PA6     ------> TIM3_CH1
    */
    GPIO_InitStruct.Pin = GPIO_PIN_6;
    GPIO_InitStruct.Mode = GPIO_MODE_AF_PP;
    GPIO_InitStruct.Pull = GPIO_NOPULL;
    GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_LOW;
    GPIO_InitStruct.Alternate = GPIO_AF2_TIM3;
    HAL_GPIO_Init(GPIOA, &GPIO_InitStruct);

    /* USER CODE BEGIN TIM3_MspPostInit 1 */

    /* USER CODE END TIM3_MspPostInit 1 */
  }

}
void HAL_UART_MspInit(UART_HandleTypeDef *huart)
{
	GPIO_InitTypeDef GPIO_UART;
	//This function is for the low level initializations of the USART2 peripherals.

	//1. Enable the clock for the USART2 peripherals
	__HAL_RCC_USART1_CLK_ENABLE();
	__HAL_RCC_GPIOA_CLK_ENABLE();

	//2. Do the pin muxing configurations
	//PA2 => TX, PA3 => RX
	GPIO_UART.Pin        = GPIO_PIN_9;
	GPIO_UART.Mode       = GPIO_MODE_AF_PP;
	GPIO_UART.Pull       = GPIO_PULLUP;
	GPIO_UART.Speed      = GPIO_SPEED_FREQ_LOW;
	GPIO_UART.Alternate  = GPIO_AF7_USART1;
	HAL_GPIO_Init(GPIOA, &GPIO_UART);

	GPIO_UART.Pin        = GPIO_PIN_10;
	HAL_GPIO_Init(GPIOA, &GPIO_UART);

	//3.Enable the IRQ and set up the priority (NVIC Settings)
	HAL_NVIC_EnableIRQ(USART1_IRQn);
	HAL_NVIC_SetPriority(USART1_IRQn, 15, 0);

}

