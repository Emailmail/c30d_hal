#include "bsp_delay.h"
#include "bsp_types.h"
#include "FreeRTOS.h"
#include "task.h"

void BSP_DelayInit(u8 SYSCLK)
{
    (void)SYSCLK;
    CoreDebug->DEMCR |= CoreDebug_DEMCR_TRCENA_Msk;
    DWT->CYCCNT = 0U;
    DWT->CTRL |= DWT_CTRL_CYCCNTENA_Msk;
}

void BSP_DelayUs(u32 nus)
{
    uint32_t start = DWT->CYCCNT;
    uint32_t cycles = (SystemCoreClock / 1000000U) * nus;
    while ((uint32_t)(DWT->CYCCNT - start) < cycles) {
    }
}

void BSP_DelayMs(u32 nms)
{
    if (nms == 0U) {
        return;
    }
    if (xTaskGetSchedulerState() != taskSCHEDULER_NOT_STARTED) {
        vTaskDelay(pdMS_TO_TICKS(nms));
    } else {
        HAL_Delay(nms);
    }
}
