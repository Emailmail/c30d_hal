#include "I2C.h"
#include "bsp.h"

#define I2C_TIMEOUT_MS 20U

static uint16_t hal_address(uint8_t old_address)
{
    return (uint16_t)(old_address & 0xfeU);
}

void I2C_GPIOInit(void)
{
}
void I2C_SDAMode(uint8_t mode)
{
    (void)mode;
}
void I2C_Start(void)
{
}
void I2C_Stop(void)
{
}
bool I2C_WaiteForAck(void)
{
    return true;
}
void I2C_Ack(void)
{
}
void I2C_NAck(void)
{
}
void I2C_WriteByte(uint8_t data)
{
    (void)data;
}
uint8_t I2C_ReadByte(uint8_t ack)
{
    (void)ack;
    return 0xff;
}

u8 I2C_WriteOneByte(uint8_t dev, uint8_t reg, uint8_t data)
{
    return HAL_I2C_Mem_Write(&hi2c2, hal_address(dev), reg,
                             I2C_MEMADD_SIZE_8BIT, &data, 1, I2C_TIMEOUT_MS) == HAL_OK;
}

uint8_t I2C_ReadOneByte(uint8_t dev, uint8_t reg)
{
    uint8_t data = 0xff;
    (void)HAL_I2C_Mem_Read(&hi2c2, hal_address(dev), reg,
                           I2C_MEMADD_SIZE_8BIT, &data, 1, I2C_TIMEOUT_MS);
    return data;
}

bool I2C_WriteBuff(uint8_t dev, uint8_t reg, uint8_t count, uint8_t *buffer)
{
    if (buffer == NULL || count == 0) {
        return false;
    }
    return HAL_I2C_Mem_Write(&hi2c2, hal_address(dev), reg,
                             I2C_MEMADD_SIZE_8BIT, buffer, count, I2C_TIMEOUT_MS) == HAL_OK;
}

bool I2C_ReadBuff(uint8_t dev, uint8_t reg, uint8_t count, uint8_t *buffer)
{
    if (buffer == NULL || count == 0) {
        return false;
    }
    return HAL_I2C_Mem_Read(&hi2c2, hal_address(dev), reg,
                            I2C_MEMADD_SIZE_8BIT, buffer, count, I2C_TIMEOUT_MS) == HAL_OK;
}

bool I2C_WriteOneBit(uint8_t dev, uint8_t reg, uint8_t bit, uint8_t data)
{
    uint8_t value = I2C_ReadOneByte(dev, reg);
    if (data) {
        value |= (uint8_t)(1U << bit);
    } else {
        value &= (uint8_t) ~(1U << bit);
    }
    return I2C_WriteOneByte(dev, reg, value) != 0;
}

bool I2C_WriteBits(uint8_t dev, uint8_t reg, uint8_t start, uint8_t length, uint8_t data)
{
    if (length == 0 || length > 8 || start > 7 || length > start + 1U) {
        return false;
    }
    uint8_t value = I2C_ReadOneByte(dev, reg);
    uint8_t shift = (uint8_t)(start - length + 1U);
    uint8_t mask = (uint8_t)(((1U << length) - 1U) << shift);
    value = (uint8_t)((value & ~mask) | ((data << shift) & mask));
    return I2C_WriteOneByte(dev, reg, value) != 0;
}
