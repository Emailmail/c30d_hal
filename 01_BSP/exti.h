#ifndef C30D_EXTI_H
#define C30D_EXTI_H
#include "bsp_types.h"
#define INT (HAL_GPIO_ReadPin(GPIOB, GPIO_PIN_15) == GPIO_PIN_SET)
void EXTI_Init(void);
#endif /* C30D_EXTI_H */
