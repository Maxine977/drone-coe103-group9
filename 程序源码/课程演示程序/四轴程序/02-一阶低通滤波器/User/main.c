#include "stm32f10x.h"                  // Device header
#include "Delay.h"
#include "OLED.h"
#include "LED.h"
#include "Timer.h"
#include "Key.h"
#include "AD.h"
#include "PWM.h"
#include "NRF24L01.h"
#include "Serial.h"
#include "MyI2C.h"
#include "QMI8658.h"
#include "QMC6309.h"
#include "SPA06.h"
#include "MyI2C2.h"
#include "VL53L1X.h"
#include "MySPI.h"
#include "PAA3905.h"

int16_t AX, AY, AZ, GX, GY, GZ;

float AX_Filter;

int main(void)
{
	OLED_Init();
	QMI8658_Init();
	Serial_Init();
	
	Timer_Init();
	
	while (1)
	{
		OLED_Printf(0, 0, OLED_8X16, "%+06d  %+06d", AX, GX);
		OLED_Printf(0, 16, OLED_8X16, "%+06d  %+06d", AY, GY);
		OLED_Printf(0, 32, OLED_8X16, "%+06d  %+06d", AZ, GZ);
		OLED_Update();
		
		Serial_Printf("[plot,%d,%f]", AX, AX_Filter);
	}
}

void TIM1_UP_IRQHandler(void)
{
	static uint16_t Count;
	
	if (TIM_GetITStatus(TIM1, TIM_IT_Update) == SET)
	{
		Count ++;
		if (Count >= 5)
		{
			Count = 0;
			
			QMI8658_GetData(&AX, &AY, &AZ, &GX, &GY, &GZ);
			
			static uint8_t Flag;
			if (Flag == 0)
			{
				AX_Filter = AX;
				Flag = 1;
			}
			
			AX_Filter += 0.01 * (AX - AX_Filter);
		}
		
		TIM_ClearITPendingBit(TIM1, TIM_IT_Update);
	}
}
