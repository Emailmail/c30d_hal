#include "timer.h"
#include "bsp.h"
#include "main.h"

void TIM8_SERVO_Init(u16 arr, u16 psc)
{
    BSP_TIM_PWM_Init(&htim8, TIM8, arr, psc);
    if (HAL_TIM_PWM_Start(&htim8, TIM_CHANNEL_4) != HAL_OK) {
        Error_Handler();
    }
}
