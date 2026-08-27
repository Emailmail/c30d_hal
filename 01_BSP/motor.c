#include "motor.h"
#include "bsp.h"
#include "main.h"

void Enable_Pin(void)
{
    GPIO_InitTypeDef gpio = {0};
    __HAL_RCC_GPIOD_CLK_ENABLE();
    gpio.Pin = GPIO_PIN_3;
    gpio.Mode = GPIO_MODE_INPUT;
    gpio.Pull = GPIO_PULLUP;
    gpio.Speed = GPIO_SPEED_FREQ_LOW;
    HAL_GPIO_Init(GPIOD, &gpio);
}

static void pwm_start(TIM_HandleTypeDef *htim, uint32_t channel)
{
    if (HAL_TIM_PWM_Start(htim, channel) != HAL_OK) {
        Error_Handler();
    }
}

void TIM1_PWM_Init(u16 arr, u16 psc)
{
    BSP_TIM_PWM_Init(&htim1, TIM1, arr, psc);
    pwm_start(&htim1, TIM_CHANNEL_1);
    pwm_start(&htim1, TIM_CHANNEL_2);
    pwm_start(&htim1, TIM_CHANNEL_3);
    pwm_start(&htim1, TIM_CHANNEL_4);
}

void TIM9_PWM_Init(u16 arr, u16 psc)
{
    BSP_TIM_PWM_Init(&htim9, TIM9, arr, psc);
    pwm_start(&htim9, TIM_CHANNEL_1);
    pwm_start(&htim9, TIM_CHANNEL_2);
}

void TIM10_PWM_Init(u16 arr, u16 psc)
{
    BSP_TIM_PWM_Init(&htim10, TIM10, arr, psc);
    pwm_start(&htim10, TIM_CHANNEL_1);
}

void TIM11_PWM_Init(u16 arr, u16 psc)
{
    BSP_TIM_PWM_Init(&htim11, TIM11, arr, psc);
    pwm_start(&htim11, TIM_CHANNEL_1);
}

void Motor_SetPwm(MotorPwm channel, uint16_t compare)
{
    switch (channel) {
        case MOTOR_PWM_A1:
            __HAL_TIM_SET_COMPARE(&htim10, TIM_CHANNEL_1, compare);
            break;
        case MOTOR_PWM_A2:
            __HAL_TIM_SET_COMPARE(&htim11, TIM_CHANNEL_1, compare);
            break;
        case MOTOR_PWM_B1:
            __HAL_TIM_SET_COMPARE(&htim9, TIM_CHANNEL_1, compare);
            break;
        case MOTOR_PWM_B2:
            __HAL_TIM_SET_COMPARE(&htim9, TIM_CHANNEL_2, compare);
            break;
        case MOTOR_PWM_C1:
            __HAL_TIM_SET_COMPARE(&htim1, TIM_CHANNEL_2, compare);
            break;
        case MOTOR_PWM_C2:
            __HAL_TIM_SET_COMPARE(&htim1, TIM_CHANNEL_1, compare);
            break;
        case MOTOR_PWM_D1:
            __HAL_TIM_SET_COMPARE(&htim1, TIM_CHANNEL_4, compare);
            break;
        case MOTOR_PWM_D2:
            __HAL_TIM_SET_COMPARE(&htim1, TIM_CHANNEL_3, compare);
            break;
    }
}

void Servo_SetPwm(uint16_t compare)
{
    __HAL_TIM_SET_COMPARE(&htim8, TIM_CHANNEL_4, compare);
}

uint8_t Motor_EnableState(void)
{
    return HAL_GPIO_ReadPin(GPIOD, GPIO_PIN_3) == GPIO_PIN_SET;
}
