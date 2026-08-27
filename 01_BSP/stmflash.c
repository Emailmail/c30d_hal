#include "stmflash.h"
#include "system.h"
#include "balance.h"

#define PARAM_END 0x08080000UL

void STMFLASH_Unlock(void)
{
    (void)HAL_FLASH_Unlock();
}

void STMFLASH_Lock(void)
{
    (void)HAL_FLASH_Lock();
}

u8 STMFLASH_GetStatus(void)
{
    return (FLASH->SR & FLASH_SR_BSY) ? 1U : 0U;
}

u8 STMFLASH_WaitDone(u16 timeout)
{
    while ((FLASH->SR & FLASH_SR_BSY) && timeout--) {
    }
    return (FLASH->SR & FLASH_SR_BSY) ? 0xffU : 0U;
}

u8 STMFLASH_ErasePage(u32 address)
{
    FLASH_EraseInitTypeDef erase = {0};
    uint32_t error = 0;

    if (address < FLASH_SAVE_ADDR || address >= PARAM_END) {
        return 1;
    }
    erase.TypeErase = FLASH_TYPEERASE_SECTORS;
    erase.VoltageRange = FLASH_VOLTAGE_RANGE_3;
    erase.Sector = FLASH_SECTOR_7;
    erase.NbSectors = 1;
    return HAL_FLASHEx_Erase(&erase, &error) == HAL_OK ? 0U : 1U;
}

u8 STMFLASH_WriteHalfWord(u32 address, u16 data)
{
    if ((address & 1U) || address < FLASH_SAVE_ADDR || address + 2U > PARAM_END) {
        return 1;
    }
    return HAL_FLASH_Program(FLASH_TYPEPROGRAM_HALFWORD, address, data) == HAL_OK ? 0U : 1U;
}

u16 STMFLASH_ReadHalfWord(u32 address)
{
    return *(const volatile u16 *)(uintptr_t)address;
}
void STMFLASH_WriteLenByte(u32 address, u32 data, u16 length)
{
    u16 words[2] = {(u16)data, (u16)(data >> 16)};

    if (length > 4) {
        length = 4;
    }
    STMFLASH_Write(address, words, (u16)((length + 1) / 2));
}
u32 STMFLASH_ReadLenByte(u32 address, u16 length)
{
    u32 data = 0;

    if (length > 4) {
        length = 4;
    }
    for (u16 i = 0; i < length; i++) {
        data |= ((u32) * (const volatile u8 *)(uintptr_t)(address + i)) << (8U * i);
    }
    return data;
}
void STMFLASH_Write(u32 address, u16 *buffer, u16 count)
{
    if (!buffer || !count || (address & 1U) || address < FLASH_SAVE_ADDR ||
        address + (u32)count * 2U > PARAM_END) {
        return;
    }
    STMFLASH_Unlock();
    if (STMFLASH_ErasePage(address) == 0) {
        for (u16 i = 0; i < count; i++) {
            if (STMFLASH_WriteHalfWord(address + (u32)i * 2U, buffer[i])) {
                break;
            }
        }
    }
    STMFLASH_Lock();
}
void STMFLASH_Read(u32 address, u16 *buffer, u16 count)
{
    if (buffer) {
        for (u16 i = 0; i < count; i++) {
            buffer[i] = STMFLASH_ReadHalfWord(address + (u32)i * 2U);
        }
    }
}

void Test_Write(u32 address, u16 data)
{
    STMFLASH_Write(address, &data, 1);
}

void Flash_Read(void)
{
    u16 parameters[10];

    STMFLASH_Read(FLASH_SAVE_ADDR, parameters, 10);
    if (parameters[0] == 65535 && parameters[1] == 65535 && parameters[2] == 65535) {
        RC_Velocity = 30;
        Velocity_KP = 12;
        Velocity_KI = 12;
    } else {
        RC_Velocity = parameters[0];
        Velocity_KP = parameters[1];
        Velocity_KI = parameters[2];
    }
}

void Flash_Write(void)
{
    u16 parameters[10] = {0};

    parameters[0] = (u16)RC_Velocity;
    parameters[1] = (u16)Velocity_KP;
    parameters[2] = (u16)Velocity_KI;
    STMFLASH_Write(FLASH_SAVE_ADDR, parameters, 10);
}
