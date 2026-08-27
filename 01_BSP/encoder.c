#include "encoder.h"
#include "bsp.h"
#include "main.h"

static void encoder_start(TIM_HandleTypeDef *htim, TIM_TypeDef *instance)
{
    BSP_TIM_Encoder_Init(htim, instance);
    __HAL_TIM_SET_COUNTER(htim, 0);
    if (HAL_TIM_Encoder_Start_IT(htim, TIM_CHANNEL_ALL) != HAL_OK) {
        Error_Handler();
    }
}

void Encoder_Init_TIM2(void)
{
    encoder_start(&htim2, TIM2);
}
void Encoder_Init_TIM3(void)
{
    encoder_start(&htim3, TIM3);
}
void Encoder_Init_TIM4(void)
{
    encoder_start(&htim4, TIM4);
}
void Encoder_Init_TIM5(void)
{
    encoder_start(&htim5, TIM5);
}

int Read_Encoder(u8 timer)
{
    TIM_HandleTypeDef *htim = NULL;
    switch (timer) {
        case 2:
            htim = &htim2;
            break;
        case 3:
            htim = &htim3;
            break;
        case 4:
            htim = &htim4;
            break;
        case 5:
            htim = &htim5;
            break;
        default:
            return 0;
    }
    int16_t value = (int16_t)__HAL_TIM_GET_COUNTER(htim);
    __HAL_TIM_SET_COUNTER(htim, 0);
    return value;
}
