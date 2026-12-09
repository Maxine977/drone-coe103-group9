#ifndef __MYI2C2_H
#define __MYI2C2_H

void MyI2C2_Init(void);
void MyI2C2_Start(void);
void MyI2C2_Stop(void);
void MyI2C2_SendByte(uint8_t Byte);
uint8_t MyI2C2_ReceiveByte(void);
void MyI2C2_SendAck(uint8_t AckBit);
uint8_t MyI2C2_ReceiveAck(void);

void MyI2C2_WriteReg(uint8_t SlaveAddress, uint16_t RegAddress, uint8_t Data);
void MyI2C2_WriteRegs(uint8_t SlaveAddress, uint16_t RegAddress, uint8_t *DataArray, uint8_t Count);
uint8_t MyI2C2_ReadReg(uint8_t SlaveAddress, uint16_t RegAddress);
void MyI2C2_ReadRegs(uint8_t SlaveAddress, uint16_t RegAddress, uint8_t *DataArray, uint8_t Count);

#endif
