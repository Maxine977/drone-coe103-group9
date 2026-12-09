#ifndef __MYSPI_H
#define __MYSPI_H

void MySPI_Init(void);
void MySPI_Start(void);
void MySPI_Stop(void);
uint8_t MySPI_SwapByte(uint8_t ByteSend);

void MySPI_WriteReg(uint8_t RegAddress, uint8_t Data);
uint8_t MySPI_ReadReg(uint8_t RegAddress);

#endif
