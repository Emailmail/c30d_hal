#include "led.h"

#include "FreeRTOS.h"
#include "task.h"

int Led_Count = 500;

static void output_init(GPIO_TypeDef *port, uint16_t pin, GPIO_PinState initial_state)
{
    GPIO_InitTypeDef gpio = {0};

    HAL_GPIO_WritePin(port, pin, initial_state);
    gpio.Pin = pin;
    gpio.Mode = GPIO_MODE_OUTPUT_PP;
    gpio.Pull = GPIO_PULLUP;
    gpio.Speed = GPIO_SPEED_FREQ_HIGH;
    HAL_GPIO_Init(port, &gpio);
}

void V1_0_LED_Init(void)
{
    __HAL_RCC_GPIOA_CLK_ENABLE();
    output_init(GPIOA, GPIO_PIN_12, GPIO_PIN_SET);
}

void V1_1_LED_Init(void)
{
    __HAL_RCC_GPIOE_CLK_ENABLE();
    output_init(GPIOE, GPIO_PIN_8, GPIO_PIN_SET);
}

void Buzzer_Init(void)
{
    __HAL_RCC_GPIOA_CLK_ENABLE();
    output_init(GPIOA, GPIO_PIN_8, GPIO_PIN_RESET);
}

void led_task(void *argument)
{
    (void)argument;

    for (;;) {
        if (SysVal.HardWare_Ver == V1_0) {
            HAL_GPIO_TogglePin(GPIOA, GPIO_PIN_12);
        } else if (SysVal.HardWare_Ver == V1_1) {
            HAL_GPIO_TogglePin(GPIOE, GPIO_PIN_8);
        }
        vTaskDelay(pdMS_TO_TICKS((uint32_t)Led_Count));
    }
}

void Led_Flash(u16 time)
{
    static u16 count;
    GPIO_TypeDef *port = (SysVal.HardWare_Ver == V1_1) ? GPIOE : GPIOA;
    uint16_t pin = (SysVal.HardWare_Ver == V1_1) ? GPIO_PIN_8 : GPIO_PIN_12;

    if (time == 0U) {
        HAL_GPIO_WritePin(port, pin, GPIO_PIN_RESET);
        count = 0;
    } else if (++count >= time) {
        HAL_GPIO_TogglePin(port, pin);
        count = 0;
    }
}

void Buzzer_Alarm(u16 count)
{
    static u16 elapsed;

    if (count == 0U) {
        HAL_GPIO_WritePin(GPIOA, GPIO_PIN_8, GPIO_PIN_RESET);
        elapsed = 0;
    } else if (++elapsed >= count) {
        HAL_GPIO_TogglePin(GPIOA, GPIO_PIN_8);
        elapsed = 0;
    }
}
