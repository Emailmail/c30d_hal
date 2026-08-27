#ifndef C30D_SYSTEM_H
#define C30D_SYSTEM_H

#include <math.h>
#include <stdarg.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#include "FreeRTOS.h"
#include "FreeRTOSConfig.h"
#include "queue.h"
#include "semphr.h"
#include "task.h"
#include "timers.h"

#include "I2C.h"
#include "ICM20948.h"
#include "MPU6050.h"
#include "adc.h"
#include "balance.h"
#include "bsp_delay.h"
#include "bsp_ps2.h"
#include "bsp_types.h"
#include "encoder.h"
#include "key.h"
#include "led.h"
#include "motor.h"
#include "oled.h"
#include "pstwo.h"
#include "robot_select_init.h"
#include "show.h"
#include "stm32f4xx.h"
#include "timer.h"
#include "usartx.h"
#include "usb_host.h"

#define PI 3.14159265f

/** 支持的底盘类型。枚举值同时用于电位器档位映射。 */
typedef enum
{
    Mec_Car = 0,
    Omni_Car,
    Akm_Car,
    Diff_Car,
    FourWheel_Car,
    Tank_Car,
} CarMode;

/** 单路电机的速度环状态。 */
typedef struct
{
    float Encoder;
    float Motor_Pwm;
    float Target;
    float Velocity_KP;
    float Velocity_KI;
} Motor_parameter;

/** 平滑处理后的三轴目标速度。 */
typedef struct
{
    float VX;
    float VY;
    float VZ;
} Smooth_Control;

extern uint8_t Flag_Stop;
extern int Divisor_Mode;
extern uint8_t Car_Mode;
extern int Servo;
extern float RC_Velocity;
extern float Move_X, Move_Y, Move_Z;
extern float Velocity_KP, Velocity_KI;
extern Smooth_Control smooth_control;
extern Motor_parameter MOTOR_A, MOTOR_B, MOTOR_C, MOTOR_D;
extern float Encoder_precision;
extern float Wheel_perimeter;
extern float Wheel_spacing;
extern float Axle_spacing;
extern float Omni_turn_radiaus;
extern uint8_t CCD_ON_Flag, APP_ON_Flag, ELE_ON_Flag, Avoid_ON_Flag, Follow_ON_Flag, Along_wall, PS2_ON_Flag;
extern uint8_t Flag_Left, Flag_Right, Flag_Direction, Turn_Flag;
extern uint8_t PID_Send;
extern float PS2_LX, PS2_LY, PS2_RX, PS2_RY, PS2_KEY;
extern float CCD_KP, CCD_KI;
extern float ELE_KP, ELE_KI;
extern float Omni_Car_CCD_KP, Omni_Car_CCD_KI;
extern float Omni_Car_ELE_KP, Omni_Car_ELE_KI;
extern float Tank_Car_CCD_KP, Tank_Car_CCD_KI;
extern float Tank_Car_ELE_KP, Tank_Car_ELE_KI;

extern int POT_val;
extern int Full_rotation;

void systemInit(void);

/* 100 Hz 控制任务启动 10 秒后才允许车辆运动。 */
#define CONTROL_DELAY 1000
#define CAR_NUMBER 8

#define RATE_1_HZ    1
#define RATE_5_HZ    5
#define RATE_10_HZ   10
#define RATE_20_HZ   20
#define RATE_25_HZ   25
#define RATE_50_HZ   50
#define RATE_100_HZ  100
#define RATE_200_HZ  200
#define RATE_250_HZ  250
#define RATE_500_HZ  500
#define RATE_1000_HZ 1000

#endif /* C30D_SYSTEM_H */
