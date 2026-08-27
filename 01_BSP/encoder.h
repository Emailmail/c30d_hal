#ifndef C30D_ENCODER_H
#define C30D_ENCODER_H
#include "bsp_types.h"
#include "system.h"

/* 定时器计数器为 16 位，自动重装值不超过 65535。 */
#define ENCODER_TIM_PERIOD (u16)(65535)

void Encoder_Init_TIM2(void);
void Encoder_Init_TIM3(void);
void Encoder_Init_TIM4(void);
void Encoder_Init_TIM5(void);

int Read_Encoder(u8 TIMX);

void TIM2_IRQHandler(void);
void TIM3_IRQHandler(void);
void TIM4_IRQHandler(void);
void TIM5_IRQHandler(void);
void TIM8_BRK_TIM12_IRQHandler(void);

#endif /* C30D_ENCODER_H */
