#include "app_tasks.h"

#include "cmsis_os2.h"
#include "system.h"

static const osThreadAttr_t balance_task_attributes = {
    .name = "balance",
    .stack_size = BALANCE_STK_SIZE * sizeof(StackType_t),
    .priority = (osPriority_t)BALANCE_TASK_PRIO,
};

static const osThreadAttr_t show_task_attributes = {
    .name = "show",
    .stack_size = SHOW_STK_SIZE * sizeof(StackType_t),
    .priority = (osPriority_t)SHOW_TASK_PRIO,
};

static const osThreadAttr_t led_task_attributes = {
    .name = "led",
    .stack_size = LED_STK_SIZE * sizeof(StackType_t),
    .priority = (osPriority_t)LED_TASK_PRIO,
};

static const osThreadAttr_t ps2_task_attributes = {
    .name = "ps2",
    .stack_size = PS2_STK_SIZE * sizeof(StackType_t),
    .priority = (osPriority_t)PS2_TASK_PRIO,
};

static const osThreadAttr_t adc_task_attributes = {
    .name = "adc",
    .stack_size = ADC_STK_SIZE * sizeof(StackType_t),
    .priority = (osPriority_t)ADC_TASK_PRIO,
};

void App_Init(void)
{
    systemInit();
}

void App_CreateTasks(void)
{
    (void)osThreadNew(Balance_task, NULL, &balance_task_attributes);
    (void)osThreadNew(show_task, NULL, &show_task_attributes);
    (void)osThreadNew(led_task, NULL, &led_task_attributes);
    (void)osThreadNew(pstwo_task, NULL, &ps2_task_attributes);
    (void)osThreadNew(adc_task, NULL, &adc_task_attributes);
}
