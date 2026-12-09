#include "stm32f10x.h"                  // Device header
#include "Delay.h"

void MyI2C2_W_SCL(uint8_t BitValue)
{
	GPIO_WriteBit(GPIOB, GPIO_Pin_10, (BitAction)BitValue);
//	Delay_us(10);
}

void MyI2C2_W_SDA(uint8_t BitValue)
{
	GPIO_WriteBit(GPIOB, GPIO_Pin_11, (BitAction)BitValue);
//	Delay_us(10);
}

uint8_t MyI2C2_R_SDA(void)
{
	uint8_t BitValue;
	BitValue = GPIO_ReadInputDataBit(GPIOB, GPIO_Pin_11);
//	Delay_us(10);
	return BitValue;
}

void MyI2C2_Init(void)
{
	RCC_APB2PeriphClockCmd(RCC_APB2Periph_GPIOB, ENABLE);
	
	GPIO_InitTypeDef GPIO_InitStructure;
	GPIO_InitStructure.GPIO_Mode = GPIO_Mode_Out_OD;
	GPIO_InitStructure.GPIO_Pin = GPIO_Pin_10 | GPIO_Pin_11;
	GPIO_InitStructure.GPIO_Speed = GPIO_Speed_50MHz;
	GPIO_Init(GPIOB, &GPIO_InitStructure);
	
	GPIO_SetBits(GPIOB, GPIO_Pin_10 | GPIO_Pin_11);
}

void MyI2C2_Start(void)
{
	MyI2C2_W_SDA(1);
	MyI2C2_W_SCL(1);
	MyI2C2_W_SDA(0);
	MyI2C2_W_SCL(0);
}

void MyI2C2_Stop(void)
{
	MyI2C2_W_SDA(0);
	MyI2C2_W_SCL(1);
	MyI2C2_W_SDA(1);
}

void MyI2C2_SendByte(uint8_t Byte)
{
	uint8_t i;
	for (i = 0; i < 8; i ++)
	{
		MyI2C2_W_SDA(!!(Byte & (0x80 >> i)));
		MyI2C2_W_SCL(1);
		MyI2C2_W_SCL(0);
	}
}

uint8_t MyI2C2_ReceiveByte(void)
{
	uint8_t i, Byte = 0x00;
	MyI2C2_W_SDA(1);
	for (i = 0; i < 8; i ++)
	{
		MyI2C2_W_SCL(1);
		if (MyI2C2_R_SDA()){Byte |= (0x80 >> i);}
		MyI2C2_W_SCL(0);
	}
	return Byte;
}

void MyI2C2_SendAck(uint8_t AckBit)
{
	MyI2C2_W_SDA(AckBit);
	MyI2C2_W_SCL(1);
	MyI2C2_W_SCL(0);
}

uint8_t MyI2C2_ReceiveAck(void)
{
	uint8_t AckBit;
	MyI2C2_W_SDA(1);
	MyI2C2_W_SCL(1);
	AckBit = MyI2C2_R_SDA();
	MyI2C2_W_SCL(0);
	return AckBit;
}

void MyI2C2_WriteReg(uint8_t SlaveAddress, uint16_t RegAddress, uint8_t Data)
{
	MyI2C2_Start();
	MyI2C2_SendByte(SlaveAddress);
	MyI2C2_ReceiveAck();
	MyI2C2_SendByte(RegAddress >> 8);
	MyI2C2_ReceiveAck();
	MyI2C2_SendByte(RegAddress);
	MyI2C2_ReceiveAck();
	MyI2C2_SendByte(Data);
	MyI2C2_ReceiveAck();
	MyI2C2_Stop();
}

void MyI2C2_WriteRegs(uint8_t SlaveAddress, uint16_t RegAddress, uint8_t *DataArray, uint8_t Count)
{
	uint8_t i;
	
	MyI2C2_Start();
	MyI2C2_SendByte(SlaveAddress);
	MyI2C2_ReceiveAck();
	MyI2C2_SendByte(RegAddress >> 8);
	MyI2C2_ReceiveAck();
	MyI2C2_SendByte(RegAddress);
	MyI2C2_ReceiveAck();
	for (i = 0; i < Count; i ++)
	{
		MyI2C2_SendByte(DataArray[i]);
		MyI2C2_ReceiveAck();
	}
	MyI2C2_Stop();
}

uint8_t MyI2C2_ReadReg(uint8_t SlaveAddress, uint16_t RegAddress)
{
	uint8_t Data;
	
	MyI2C2_Start();
	MyI2C2_SendByte(SlaveAddress);
	MyI2C2_ReceiveAck();
	MyI2C2_SendByte(RegAddress >> 8);
	MyI2C2_ReceiveAck();
	MyI2C2_SendByte(RegAddress);
	MyI2C2_ReceiveAck();
	
	MyI2C2_Start();
	MyI2C2_SendByte(SlaveAddress | 0x01);
	MyI2C2_ReceiveAck();
	Data = MyI2C2_ReceiveByte();
	MyI2C2_SendAck(1);
	MyI2C2_Stop();
	
	return Data;
}

void MyI2C2_ReadRegs(uint8_t SlaveAddress, uint16_t RegAddress, uint8_t *DataArray, uint8_t Count)
{
	uint8_t i;
	
	MyI2C2_Start();
	MyI2C2_SendByte(SlaveAddress);
	MyI2C2_ReceiveAck();
	MyI2C2_SendByte(RegAddress >> 8);
	MyI2C2_ReceiveAck();
	MyI2C2_SendByte(RegAddress);
	MyI2C2_ReceiveAck();
	
	MyI2C2_Start();
	MyI2C2_SendByte(SlaveAddress | 0x01);
	MyI2C2_ReceiveAck();
	for (i = 0; i < Count; i ++)
	{
		DataArray[i] = MyI2C2_ReceiveByte();
		if (i < Count - 1)
		{
			MyI2C2_SendAck(0);
		}
		else
		{
			MyI2C2_SendAck(1);
		}
	}
	MyI2C2_Stop();
}
