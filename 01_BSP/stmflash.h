#ifndef C30D_STMFLASH_H
#define C30D_STMFLASH_H
#include "bsp_types.h"
#include "system.h"
#define STM32_FLASH_SIZE 512U
#define STM32_FLASH_BASE 0x08000000UL
#define FLASH_SAVE_ADDR 0x08060000UL
void STMFLASH_Unlock(void);
void STMFLASH_Lock(void);
u8 STMFLASH_GetStatus(void);
u8 STMFLASH_WaitDone(u16 time);
u8 STMFLASH_ErasePage(u32 address);
u8 STMFLASH_WriteHalfWord(u32 address, u16 data);
u16 STMFLASH_ReadHalfWord(u32 address);
void STMFLASH_WriteLenByte(u32 address, u32 data, u16 len);
u32 STMFLASH_ReadLenByte(u32 address, u16 len);
void STMFLASH_Write(u32 address, u16 *buffer, u16 count);
void STMFLASH_Read(u32 address, u16 *buffer, u16 count);
void Test_Write(u32 address, u16 data);
void Flash_Read(void);
void Flash_Write(void);
#endif /* C30D_STMFLASH_H */
