#ifndef __SERIAL_H
#define __SERIAL_H

#include <stdio.h>
#include <stdint.h>

extern char Serial_RxPacket[];
extern uint8_t Serial_RxFlag;

void Serial_Init(uint32_t BuadRate);
void Serial_SendByte(uint8_t Byte);
void Serial_SendArray(uint8_t *Array, uint16_t Length);
void Serial_SendString(char *String);
void Serial_SendNumber(uint32_t Number, uint8_t Length);
void Serial_Printf(char *format, ...);

void Serial_ChangeMode(uint8_t Mode);
uint8_t Serial_ReadRaw(uint8_t *byte);
uint8_t Serial_TryWrite(const uint8_t *data,uint16_t length);
extern volatile uint32_t Serial_RxDropped,Serial_Errors,Serial_TxErrors;

#endif
