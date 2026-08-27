#ifndef C30D_BSP_TYPES_H
#define C30D_BSP_TYPES_H
#include "stm32f4xx_hal.h"
#include <stdint.h>
#include <stdbool.h>
typedef uint8_t u8;
typedef uint16_t u16;
typedef uint32_t u32;
typedef enum { HW_NONE=0, V1_0=0x0001, V1_1=0x0002 } HARDWARE_VERSION;
typedef enum { SW_NONE=0, V1_00=0x0001 } SOFTWARE_VERSION;
typedef struct { HARDWARE_VERSION HardWare_Ver;
                 SOFTWARE_VERSION SoftWare_Ver;
                 int Time_count;
                 u8 HardWare_charger;
                 u8 SecurityLevel;
                 u16 LED_delay;
} SYS_VAL_t;
extern SYS_VAL_t SysVal;
#endif
