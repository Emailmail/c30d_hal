#ifndef C30D_BSP_DELAY_H
#define C30D_BSP_DELAY_H
#include "bsp_types.h"

void BSP_DelayInit(u8 SYSCLK);
void BSP_DelayUs(u32 nus);
void BSP_DelayMs(u32 nms);
#endif
