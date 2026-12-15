#ifndef __MYI2C_H
#define __MYI2C_H

void MyI2C_Init(void);
void MyI2C_Start(void);
void MyI2C_Stop(void);
void MyI2C_SendByte(uint8_t Byte);
uint8_t MyI2C_ReceiveByte(void);
void MyI2C_SendAck(uint8_t AckBit);
uint8_t MyI2C_ReceiveAck(void);

void MyI2C_WriteReg(uint8_t SlaveAddress, uint8_t RegAddress, uint8_t Data);
void MyI2C_WriteRegs(uint8_t SlaveAddress, uint8_t RegAddress, uint8_t *DataArray, uint8_t Count);
uint8_t MyI2C_ReadReg(uint8_t SlaveAddress, uint8_t RegAddress);
void MyI2C_ReadRegs(uint8_t SlaveAddress, uint8_t RegAddress, uint8_t *DataArray, uint8_t Count);

void MyI2C_ClearError(void);
uint8_t MyI2C_GetError(void);
#endif
