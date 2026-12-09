#include "stm32f10x.h"                  // Device header
#include "MyI2C.h"
#include "QMC6309_Reg.h"

#define QMC6309_ADDRESS				(0x7C << 1)

void QMC6309_Init(void)
{
	MyI2C_Init();
	
	MyI2C_WriteReg(QMC6309_ADDRESS, QMC6309_CTRL2, 0x40);	//磁力计：32Gauss，200Hz
	MyI2C_WriteReg(QMC6309_ADDRESS, QMC6309_CTRL1, 0x01);	//配置为正常工作模式
}

uint8_t QMC6309_GetID(void)
{
	return MyI2C_ReadReg(QMC6309_ADDRESS, QMC6309_CHIP_ID);
}

void QMC6309_GetData(int16_t *MagX, int16_t *MagY, int16_t *MagZ)
{
	uint8_t Data[6];
	MyI2C_ReadRegs(QMC6309_ADDRESS, QMC6309_XOUT_L, Data, 6);
	
	*MagX = Data[1] << 8 | Data[0];
	*MagY = Data[3] << 8 | Data[2];
	*MagZ = Data[5] << 8 | Data[4];
}
