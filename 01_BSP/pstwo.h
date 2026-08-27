#ifndef C30D_PSTWO_H
#define C30D_PSTWO_H
#include "bsp_delay.h"
#include "bsp_types.h"
#include "system.h"

#define PS2_TASK_PRIO       4 // 任务优先级
#define PS2_STK_SIZE        256 // 任务堆栈大小

#define DI   (HAL_GPIO_ReadPin(GPIOE, GPIO_PIN_15) == GPIO_PIN_SET)

#define DO_H HAL_GPIO_WritePin(GPIOE, GPIO_PIN_12, GPIO_PIN_SET)
#define DO_L HAL_GPIO_WritePin(GPIOE, GPIO_PIN_12, GPIO_PIN_RESET)

#define CS_H HAL_GPIO_WritePin(GPIOE, GPIO_PIN_10, GPIO_PIN_SET)
#define CS_L HAL_GPIO_WritePin(GPIOE, GPIO_PIN_10, GPIO_PIN_RESET)

#define CLK_H HAL_GPIO_WritePin(GPIOE, GPIO_PIN_8, GPIO_PIN_SET)
#define CLK_L HAL_GPIO_WritePin(GPIOE, GPIO_PIN_8, GPIO_PIN_RESET)

#define PSB_SELECT      1
#define PSB_L3          2
#define PSB_R3          3
#define PSB_START       4
#define PSB_PAD_UP      5
#define PSB_PAD_RIGHT   6
#define PSB_PAD_DOWN    7
#define PSB_PAD_LEFT    8
#define PSB_L2          9
#define PSB_R2          10
#define PSB_L1          11
#define PSB_R1          12
#define PSB_GREEN       13
#define PSB_RED         14
#define PSB_BLUE        15
#define PSB_PINK        16

#define PSB_TRIANGLE    13
#define PSB_CIRCLE      14
#define PSB_CROSS       15
#define PSB_SQUARE      16

#define PSS_RX 5 // 右摇杆X轴数据
#define PSS_RY 6 // 左摇杆Y轴数据
#define PSS_LX 7 // 右摇杆X轴数据
#define PSS_LY 8 // 左摇杆Y轴数据

extern u8 Data[9];
extern u16 MASK[16];
extern u16 Handkey;
extern int Strat;

void USB_PS2_Read(void);
void PS2_Read(void);
void PS2_Init(void);
u8 PS2_RedLight(void);
void PS2_ReadData(void);
void PS2_Cmd(u8 CMD);
u8 PS2_DataKey(void);
u8 PS2_AnologData(u8 button);
void PS2_ClearData(void);
void PS2_Vibration(u8 motor1, u8 motor2);

void PS2_EnterConfing(void);
void PS2_TurnOnAnalogMode(void);
void PS2_VibrationMode(void);
void PS2_ExitConfing(void);
void PS2_SetInit(void);
void PS2_Receive(void);
void pstwo_task(void *pvParameters);

extern u8 usb_ps2_ready;

#endif /* C30D_PSTWO_H */
