#ifndef MOTOR_H
#define MOTOR_H

#include "system.h"

typedef enum
{
    MOTOR_PWM_A1, MOTOR_PWM_A2, MOTOR_PWM_B1, MOTOR_PWM_B2,
    MOTOR_PWM_C1, MOTOR_PWM_C2, MOTOR_PWM_D1, MOTOR_PWM_D2
} MotorPwm;

#define SERVO_INIT 1500

void Enable_Pin(void);
void TIM1_PWM_Init(u16 arr, u16 psc);
void TIM9_PWM_Init(u16 arr, u16 psc);
void TIM10_PWM_Init(u16 arr, u16 psc);
void TIM11_PWM_Init(u16 arr, u16 psc);
void Motor_SetPwm(MotorPwm channel, uint16_t compare);
void Servo_SetPwm(uint16_t compare);
uint8_t Motor_EnableState(void);

#endif
