#include "stm32f10x.h"                  // Device header
#include "MySPI.h"
#include "PAA3905_Reg.h"
#include "Delay.h"

void PAA3905_StandardDetectionSetting(void);
void PAA3905_EnhancedDetectionSetting(void);

void PAA3905_AutomaticSwitchingMode012(void);
void PAA3905_AutomaticSwitchingMode01(void);
void PAA3905_ManualSwitchingMode0(void);
void PAA3905_ManualSwitchingMode1(void);
void PAA3905_ManualSwitchingMode2(void);

void PAA3905_Init(void)
{
	MySPI_Init();
	
	MySPI_WriteReg(PAA3905_POWER_UP_RESET, 0x5A);
	
	Delay_ms(1);
	
	MySPI_ReadReg(PAA3905_MOTION);
	MySPI_ReadReg(PAA3905_DELTA_X_L);
	MySPI_ReadReg(PAA3905_DELTA_X_H);
	MySPI_ReadReg(PAA3905_DELTA_Y_L);
	MySPI_ReadReg(PAA3905_DELTA_Y_H);
	
	PAA3905_StandardDetectionSetting();
	PAA3905_AutomaticSwitchingMode012();
}

uint8_t PAA3905_GetID(void)
{
	return MySPI_ReadReg(PAA3905_PRODUCT_ID);
}

void PAA3905_GetData(int16_t *DeltaX, int16_t *DeltaY)
{
	uint8_t Motion, X_L, X_H, Y_L, Y_H;
	
	*DeltaX = 0;
	*DeltaY = 0;
	
	Motion = MySPI_ReadReg(PAA3905_MOTION);
	if (Motion & 0x80)
	{
		X_L = MySPI_ReadReg(PAA3905_DELTA_X_L);
		X_H = MySPI_ReadReg(PAA3905_DELTA_X_H);
		Y_L = MySPI_ReadReg(PAA3905_DELTA_Y_L);
		Y_H = MySPI_ReadReg(PAA3905_DELTA_Y_H);
		
		*DeltaX = X_H << 8 | X_L;
		*DeltaY = Y_H << 8 | Y_L;
	}
}

void PAA3905_StandardDetectionSetting(void)
{
	MySPI_WriteReg(0x7F, 0x00);
	MySPI_WriteReg(0x51, 0xFF);
	MySPI_WriteReg(0x4E, 0x2A);
	MySPI_WriteReg(0x66, 0x3E);
	MySPI_WriteReg(0x7F, 0x14);
	MySPI_WriteReg(0x7E, 0x71);
	MySPI_WriteReg(0x55, 0x00);
	MySPI_WriteReg(0x59, 0x00);
	MySPI_WriteReg(0x6F, 0x2C);
	MySPI_WriteReg(0x7F, 0x05);
	MySPI_WriteReg(0x4D, 0xAC);
	MySPI_WriteReg(0x4E, 0x32);
	MySPI_WriteReg(0x7F, 0x09);
	MySPI_WriteReg(0x5C, 0xAF);
	MySPI_WriteReg(0x5F, 0xAF);
	MySPI_WriteReg(0x70, 0x08);
	MySPI_WriteReg(0x71, 0x04);
	MySPI_WriteReg(0x72, 0x06);
	MySPI_WriteReg(0x74, 0x3C);
	MySPI_WriteReg(0x75, 0x28);
	MySPI_WriteReg(0x76, 0x20);
	MySPI_WriteReg(0x4E, 0xBF);
	MySPI_WriteReg(0x7F, 0x03);
	MySPI_WriteReg(0x64, 0x14);
	MySPI_WriteReg(0x65, 0x0A);
	MySPI_WriteReg(0x66, 0x10);
	MySPI_WriteReg(0x55, 0x3C);
	MySPI_WriteReg(0x56, 0x28);
	MySPI_WriteReg(0x57, 0x20);
	MySPI_WriteReg(0x4A, 0x2D);

	MySPI_WriteReg(0x4B, 0x2D);
	MySPI_WriteReg(0x4E, 0x4B);
	MySPI_WriteReg(0x69, 0xFA);
	MySPI_WriteReg(0x7F, 0x05);
	MySPI_WriteReg(0x69, 0x1F);
	MySPI_WriteReg(0x47, 0x1F);
	MySPI_WriteReg(0x48, 0x0C);
	MySPI_WriteReg(0x5A, 0x20);
	MySPI_WriteReg(0x75, 0x0F);
	MySPI_WriteReg(0x4A, 0x0F);
	MySPI_WriteReg(0x42, 0x02);
	MySPI_WriteReg(0x45, 0x03);
	MySPI_WriteReg(0x65, 0x00);
	MySPI_WriteReg(0x67, 0x76);
	MySPI_WriteReg(0x68, 0x76);
	MySPI_WriteReg(0x6A, 0xC5);
	MySPI_WriteReg(0x43, 0x00);
	MySPI_WriteReg(0x7F, 0x06);
	MySPI_WriteReg(0x4A, 0x18);
	MySPI_WriteReg(0x4B, 0x0C);
	MySPI_WriteReg(0x4C, 0x0C);
	MySPI_WriteReg(0x4D, 0x0C);
	MySPI_WriteReg(0x46, 0x0A);
	MySPI_WriteReg(0x59, 0xCD);
	MySPI_WriteReg(0x7F, 0x0A);
	MySPI_WriteReg(0x4A, 0x2A);
	MySPI_WriteReg(0x48, 0x96);
	MySPI_WriteReg(0x52, 0xB4);
	MySPI_WriteReg(0x7F, 0x00);
	MySPI_WriteReg(0x5B, 0xA0);
}

void PAA3905_EnhancedDetectionSetting(void)
{
	MySPI_WriteReg(0x7F, 0x00);
	MySPI_WriteReg(0x51, 0xFF);
	MySPI_WriteReg(0x4E, 0x2A);
	MySPI_WriteReg(0x66, 0x26);
	MySPI_WriteReg(0x7F, 0x14);
	MySPI_WriteReg(0x7E, 0x71);
	MySPI_WriteReg(0x55, 0x00);
	MySPI_WriteReg(0x59, 0x00);
	MySPI_WriteReg(0x6F, 0x2C);
	MySPI_WriteReg(0x7F, 0x05);
	MySPI_WriteReg(0x4D, 0xAC);
	MySPI_WriteReg(0x4E, 0x65);
	MySPI_WriteReg(0x7F, 0x09);
	MySPI_WriteReg(0x5C, 0xAF);
	MySPI_WriteReg(0x5F, 0xAF);
	MySPI_WriteReg(0x70, 0x00);
	MySPI_WriteReg(0x71, 0x00);
	MySPI_WriteReg(0x72, 0x00);
	MySPI_WriteReg(0x74, 0x14);
	MySPI_WriteReg(0x75, 0x14);
	MySPI_WriteReg(0x76, 0x06);
	MySPI_WriteReg(0x4E, 0x8F);
	MySPI_WriteReg(0x7F, 0x03);
	MySPI_WriteReg(0x64, 0x00);
	MySPI_WriteReg(0x65, 0x00);
	MySPI_WriteReg(0x66, 0x00);
	MySPI_WriteReg(0x55, 0x14);
	MySPI_WriteReg(0x56, 0x14);
	MySPI_WriteReg(0x57, 0x06);
	MySPI_WriteReg(0x4A, 0x20);

	MySPI_WriteReg(0x4B, 0x20);
	MySPI_WriteReg(0x4E, 0x32);
	MySPI_WriteReg(0x69, 0xFE);
	MySPI_WriteReg(0x7F, 0x05);
	MySPI_WriteReg(0x69, 0x14);
	MySPI_WriteReg(0x47, 0x14);
	MySPI_WriteReg(0x48, 0x1C);
	MySPI_WriteReg(0x5A, 0x20);
	MySPI_WriteReg(0x75, 0xE5);
	MySPI_WriteReg(0x4A, 0x05);
	MySPI_WriteReg(0x42, 0x04);
	MySPI_WriteReg(0x45, 0x03);
	MySPI_WriteReg(0x65, 0x00);
	MySPI_WriteReg(0x67, 0x50);
	MySPI_WriteReg(0x68, 0x50);
	MySPI_WriteReg(0x6A, 0xC5);
	MySPI_WriteReg(0x43, 0x00);
	MySPI_WriteReg(0x7F, 0x06);
	MySPI_WriteReg(0x4A, 0x1E);
	MySPI_WriteReg(0x4B, 0x1E);
	MySPI_WriteReg(0x4C, 0x34);
	MySPI_WriteReg(0x4D, 0x34);
	MySPI_WriteReg(0x46, 0x32);
	MySPI_WriteReg(0x59, 0x0D);
	MySPI_WriteReg(0x7F, 0x0A);
	MySPI_WriteReg(0x4A, 0x2A);
	MySPI_WriteReg(0x48, 0x96);
	MySPI_WriteReg(0x52, 0xB4);
	MySPI_WriteReg(0x7F, 0x00);
	MySPI_WriteReg(0x5B, 0xA0);
}
	
void PAA3905_AutomaticSwitchingMode012(void)
{
	MySPI_WriteReg(0x7F, 0x08);
	MySPI_WriteReg(0x68, 0x02);
	MySPI_WriteReg(0x7F, 0x00);
}

void PAA3905_AutomaticSwitchingMode01(void)
{
	MySPI_WriteReg(0x7F, 0x08);
	MySPI_WriteReg(0x68, 0x01);
	MySPI_WriteReg(0x7F, 0x00);
}

void PAA3905_ManualSwitchingMode0(void)
{
	MySPI_WriteReg(0x7F, 0x08);
	MySPI_WriteReg(0x68, 0x00);
	MySPI_WriteReg(0x7F, 0x00);
}

void PAA3905_ManualSwitchingMode1(void)
{
	MySPI_WriteReg(0x7F, 0x08);
	MySPI_WriteReg(0x68, 0x11);
	MySPI_WriteReg(0x7F, 0x00);
}

void PAA3905_ManualSwitchingMode2(void)
{
	MySPI_WriteReg(0x7F, 0x08);
	MySPI_WriteReg(0x68, 0x22);
	MySPI_WriteReg(0x7F, 0x00);
}
