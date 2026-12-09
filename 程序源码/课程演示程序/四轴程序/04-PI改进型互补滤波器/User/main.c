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

#include <math.h>

int16_t AX, AY, AZ, GX, GY, GZ;

float RollAcc;
float RollGyro;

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
		
		Serial_Printf("[plot,%f,%f]", RollAcc, RollGyro);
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
			
			GY += 500;
			
			RollAcc = -atan2f(AX, AZ) / 3.14159 * 180;
			
			float Error;
			static float ErrorInt;
			
			Error = RollAcc - RollGyro;
			ErrorInt += Error;
			
			RollGyro += GY / 32768.0 * 2048.0 * 0.005;
			
			RollGyro += 0.02 * Error + 0.0001 * ErrorInt;
		}
		
		TIM_ClearITPendingBit(TIM1, TIM_IT_Update);
	}
}
