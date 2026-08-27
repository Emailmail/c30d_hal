#ifndef I2C_COMPAT_H
#define I2C_COMPAT_H

#include "bsp_types.h"

#define I2C_Direction_Transmitter 0U
#define I2C_Direction_Receiver    1U
#define I2C_ACK                   1U
#define I2C_NACK                  0U

void I2C_GPIOInit(void);
void I2C_SDAMode(uint8_t mode);
void I2C_Start(void);
void I2C_Stop(void);
bool I2C_WaiteForAck(void);
void I2C_Ack(void);
void I2C_NAck(void);
void I2C_WriteByte(uint8_t data);
uint8_t I2C_ReadByte(uint8_t ack);
bool I2C_WriteOneBit(uint8_t dev, uint8_t reg, uint8_t bit, uint8_t data);
bool I2C_WriteBits(uint8_t dev, uint8_t reg, uint8_t start, uint8_t length, uint8_t data);
u8 I2C_WriteOneByte(uint8_t dev, uint8_t reg, uint8_t data);
uint8_t I2C_ReadOneByte(uint8_t dev, uint8_t reg);
bool I2C_WriteBuff(uint8_t dev, uint8_t reg, uint8_t count, uint8_t *buffer);
bool I2C_ReadBuff(uint8_t dev, uint8_t reg, uint8_t count, uint8_t *buffer);

#endif
