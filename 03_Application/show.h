#ifndef C30D_SHOW_H
#define C30D_SHOW_H
#include "bsp_types.h"
#include "oled.h"
#include "system.h"
#define SHOW_TASK_PRIO      3
#define SHOW_STK_SIZE       512

void show_task(void *argument);
void oled_show(void);
void APP_Show(void);
void OLED_ShowCheckConfirming(void);
void OLED_ShowChecking(void);
void OLED_ShowCheckResult(void);

extern u8 oled_page, oled_refresh_flag;
#define OLED_MAX_Page 2 // OLED菜单页数

extern float base_vol;
float VolMean_Filter(float data);

#endif /* C30D_SHOW_H */
