#ifndef C30D_ADC_H
#define C30D_ADC_H
#include "bsp_types.h"
#include "system.h"
#define Battery_Ch    8 // 电池电压，ADC通道8
#define Potentiometer 9 // 电位器，ADC通道9

#define ADC_STK_SIZE   512
#define ADC_TASK_PRIO  4

extern float Voltage, Voltage_Count, Voltage_All;
extern u16 CCD_Median, CCD_Threshold, ADV[128];
extern int Sensor_Left, Sensor_Middle, Sensor_Right, Sensor, sum;

void Adc_Init(void);
void  Adc_POWER_Init(void);
u16 Get_Adc(u8 ch);
u16 Get_Adc2(u8 ch);
float Get_battery_volt(void);
u16 Get_adc_Average(u8 chn, u8 times);
void adc_task(void *pvParameters);
void  ccd_Init(void);
void Dly_us(void);
void RD_TSL(void);
void  Find_CCD_Median(void);
void  ele_Init(void);
#endif /* C30D_ADC_H */
