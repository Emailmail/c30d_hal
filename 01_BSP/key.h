#ifndef C30D_KEY_H
#define C30D_KEY_H
#include "system.h"
#define KEY (HAL_GPIO_ReadPin(GPIOE, GPIO_PIN_0) == GPIO_PIN_SET)
void KEY_Init(void);
u8 click(void);
void Delay_ms(void);
u8 click_N_Double(u8 time);
u8 click_N_Double_MPU6050(u8 time);
u8 Long_Press(void);
u8 KEY_Scan(u16 Frequency, u16 filter_times);
enum { key_stateless, single_click, double_click, long_click };
#endif /* C30D_KEY_H */
