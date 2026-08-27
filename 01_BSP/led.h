#ifndef C30D_LED_H
#define C30D_LED_H
#include "system.h"
#define LED_TASK_PRIO 2
#define LED_STK_SIZE 128
void V1_1_LED_Init(void);
void V1_0_LED_Init(void);
void Buzzer_Init(void);
void Led_Flash(u16 time);
void led_task(void *pvParameters);
void Buzzer_Alarm(u16 count);
extern int Led_Count;
#endif /* C30D_LED_H */
