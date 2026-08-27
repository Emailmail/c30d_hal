#include "adc.h"
#include "bsp.h"

float Voltage, Voltage_Count, Voltage_All;
static const float Revise = 0.99f;
u16 CCD_Median, CCD_Threshold, ADV[128];
int Sensor_Left, Sensor_Middle, Sensor_Right, Sensor, sum;

void Adc_Init(void)
{
}
void Adc_POWER_Init(void)
{
}

static u16 adc_read(ADC_HandleTypeDef *hadc, uint32_t channel)
{
    ADC_ChannelConfTypeDef config = {0};
    config.Channel = channel;
    config.Rank = 1;
    config.SamplingTime = ADC_SAMPLETIME_480CYCLES;
    if (HAL_ADC_ConfigChannel(hadc, &config) != HAL_OK ||
        HAL_ADC_Start(hadc) != HAL_OK ||
        HAL_ADC_PollForConversion(hadc, 10) != HAL_OK) {
        return 0;
    }
    uint16_t value = (uint16_t)HAL_ADC_GetValue(hadc);
    HAL_ADC_Stop(hadc);
    return value;
}

u16 Get_Adc(u8 ch)
{
    return adc_read(&hadc1, ch);
}
u16 Get_Adc2(u8 ch)
{
    return adc_read(&hadc2, ch);
}

u16 Get_adc_Average(u8 channel, u8 times)
{
    u32 total = 0;
    if (times == 0) {
        return 0;
    }
    for (u8 i = 0; i < times; ++i) {
        total += Get_Adc(channel);
        BSP_DelayMs(5);
    }
    return (u16)(total / times);
}

float Get_battery_volt(void)
{
    return Get_Adc2(Battery_Ch) * 3.3f * 11.0f * Revise / 4096.0f;
}

void adc_task(void *argument)
{
    (void)argument;
    TickType_t last_wake = xTaskGetTickCount();
    for (;;) {
        vTaskDelayUntil(&last_wake, pdMS_TO_TICKS(10));
        if (Mode == CCD_Line_Patrol_Mode) {
            RD_TSL();
            Find_CCD_Median();
        } else if (Mode == ELE_Line_Patrol_Mode) {
            Sensor_Left = Get_Adc(ADC_CHANNEL_14);
            Sensor_Right = Get_Adc(ADC_CHANNEL_4);
            Sensor_Middle = Get_Adc(ADC_CHANNEL_5);
            int denominator = Sensor_Left + Sensor_Middle + Sensor_Right;
            if (denominator != 0) {
                sum = Sensor_Left + Sensor_Middle * 100 + Sensor_Right * 199;
                Sensor = sum / denominator;
            }
        }
    }
}

void ccd_Init(void)
{
    GPIO_InitTypeDef gpio = {0};
    __HAL_RCC_GPIOA_CLK_ENABLE();
    __HAL_RCC_GPIOC_CLK_ENABLE();
    gpio.Mode = GPIO_MODE_ANALOG;
    gpio.Pull = GPIO_NOPULL;
    gpio.Pin = GPIO_PIN_4;
    HAL_GPIO_Init(GPIOA, &gpio);
    gpio.Mode = GPIO_MODE_OUTPUT_PP;
    gpio.Pull = GPIO_PULLUP;
    gpio.Speed = GPIO_SPEED_FREQ_LOW;
    gpio.Pin = GPIO_PIN_4;
    HAL_GPIO_Init(GPIOC, &gpio);
    gpio.Pin = GPIO_PIN_5;
    HAL_GPIO_Init(GPIOA, &gpio);
}

void Dly_us(void)
{
    BSP_DelayUs(1);
}

void RD_TSL(void)
{
    HAL_GPIO_WritePin(GPIOC, GPIO_PIN_4, GPIO_PIN_RESET);
    HAL_GPIO_WritePin(GPIOA, GPIO_PIN_5, GPIO_PIN_RESET);
    Dly_us();
    HAL_GPIO_WritePin(GPIOC, GPIO_PIN_4, GPIO_PIN_SET);
    Dly_us();
    HAL_GPIO_WritePin(GPIOA, GPIO_PIN_5, GPIO_PIN_SET);
    Dly_us();
    HAL_GPIO_WritePin(GPIOC, GPIO_PIN_4, GPIO_PIN_RESET);
    for (u8 i = 0; i < 128; ++i) {
        HAL_GPIO_WritePin(GPIOA, GPIO_PIN_5, GPIO_PIN_RESET);
        Dly_us();
        ADV[i] = Get_Adc(ADC_CHANNEL_4) >> 4;
        HAL_GPIO_WritePin(GPIOA, GPIO_PIN_5, GPIO_PIN_SET);
        Dly_us();
    }
}

void Find_CCD_Median(void)
{
    static u16 last;
    u16 maximum = ADV[5], minimum = ADV[5], left = last, right = last;
    for (u16 i = 5; i < 123; ++i) {
        if (ADV[i] > maximum) {
            maximum = ADV[i];
        }
        if (ADV[i] < minimum) {
            minimum = ADV[i];
        }
    }
    CCD_Threshold = (maximum + minimum) / 2;
    for (u16 i = 5; i < 118; ++i) {
        if (ADV[i] > CCD_Threshold && ADV[i + 1] > CCD_Threshold && ADV[i + 2] > CCD_Threshold &&
            ADV[i + 3] < CCD_Threshold && ADV[i + 4] < CCD_Threshold && ADV[i + 5] < CCD_Threshold) {
            left = i + 2;
            break;
        }
    }
    for (int i = 118; i > 5; --i) {
        if (ADV[i] < CCD_Threshold && ADV[i + 1] < CCD_Threshold && ADV[i + 2] < CCD_Threshold &&
            ADV[i + 3] > CCD_Threshold && ADV[i + 4] > CCD_Threshold && ADV[i + 5] > CCD_Threshold) {
            right = (u16)i + 2;
            break;
        }
    }
    CCD_Median = (left + right) / 2;
    if (myabs((int)CCD_Median - (int)last) > 90) {
        CCD_Median = last;
    }
    last = CCD_Median;
}

void ele_Init(void)
{
    GPIO_InitTypeDef gpio = {0};
    __HAL_RCC_GPIOA_CLK_ENABLE();
    __HAL_RCC_GPIOC_CLK_ENABLE();
    gpio.Mode = GPIO_MODE_ANALOG;
    gpio.Pull = GPIO_NOPULL;
    gpio.Pin = GPIO_PIN_4 | GPIO_PIN_5;
    HAL_GPIO_Init(GPIOA, &gpio);
    gpio.Pin = GPIO_PIN_4;
    HAL_GPIO_Init(GPIOC, &gpio);
}
