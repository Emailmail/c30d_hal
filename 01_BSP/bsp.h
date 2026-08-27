#ifndef BSP_H
#define BSP_H

#include "stm32f4xx_hal.h"

extern ADC_HandleTypeDef hadc1;
extern ADC_HandleTypeDef hadc2;
extern I2C_HandleTypeDef hi2c2;
extern UART_HandleTypeDef huart1;
extern UART_HandleTypeDef huart2;
extern UART_HandleTypeDef huart5;
extern TIM_HandleTypeDef htim1;
extern TIM_HandleTypeDef htim2;
extern TIM_HandleTypeDef htim3;
extern TIM_HandleTypeDef htim4;
extern TIM_HandleTypeDef htim5;
extern TIM_HandleTypeDef htim8;
extern TIM_HandleTypeDef htim9;
extern TIM_HandleTypeDef htim10;
extern TIM_HandleTypeDef htim11;
extern HCD_HandleTypeDef hhcd_USB_OTG_FS;

void BSP_Init(void);
void BSP_EnsureUsbClock48MHz(void);
void BSP_TIM_PWM_Init(TIM_HandleTypeDef *htim, TIM_TypeDef *instance,
                      uint32_t period, uint32_t prescaler);
void BSP_TIM_Encoder_Init(TIM_HandleTypeDef *htim, TIM_TypeDef *instance);
void BSP_UART_Reconfigure(UART_HandleTypeDef *huart, uint32_t baudrate);

#endif
