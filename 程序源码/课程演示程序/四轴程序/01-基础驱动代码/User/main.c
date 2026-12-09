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

/*OLED和LED测试*/
//int main(void)
//{
//	OLED_Init();
//	LED_Init();
//	
//	OLED_Printf(0, 0, OLED_8X16, "Hello World!");
//	OLED_Printf(0, 16, OLED_6X8, "Hello World!");
//	OLED_Update();
//	
//	while (1)
//	{
//		LED_Set(1, 1);
//		Delay_ms(500);
//		LED_Set(1, 0);
//		Delay_ms(500);
//		
//		LED_Set(2, 1);
//		Delay_ms(500);
//		LED_Set(2, 0);
//		Delay_ms(500);
//		
//		LED_Set(3, 1);
//		Delay_ms(500);
//		LED_Set(3, 0);
//		Delay_ms(500);
//		
//		LED_Set(4, 1);
//		Delay_ms(500);
//		LED_Set(4, 0);
//		Delay_ms(500);
//	}
//}


/*定时中断和按键测试*/
//uint16_t Count;
//uint8_t Num;

//int main(void)
//{
//	OLED_Init();
//	Key_Init();
//	
//	Timer_Init();
//	
//	while (1)
//	{
//		if (Key_Check(KEY_1, KEY_SINGLE))
//		{
//			Num ++;
//		}
//		if (Key_Check(KEY_1, KEY_LONG))
//		{
//			Num = 0;
//		}
//		
//		OLED_Printf(0, 0, OLED_8X16, "Count:%05d", Count);
//		OLED_Printf(0, 16, OLED_8X16, "Num:%03d", Num);
//		OLED_Update();
//	}
//}

//void TIM1_UP_IRQHandler(void)
//{
//	if (TIM_GetITStatus(TIM1, TIM_IT_Update) == SET)
//	{
//		Count ++;
//		
//		Key_Tick();
//		
//		TIM_ClearITPendingBit(TIM1, TIM_IT_Update);
//	}
//}


/*AD读取电池电压测试*/
//int main(void)
//{
//	OLED_Init();
//	AD_Init();
//	
//	while (1)
//	{
//		OLED_Printf(0, 0, OLED_8X16, "ADValue:%04d", AD_GetValue());
//		OLED_Printf(0, 16, OLED_8X16, "Voltage:%4.2f", AD_GetBatteryVoltage());
//		OLED_Update();
//	}
//}


/*电机测试*/
//int main(void)
//{
//	PWM_Init();
//	
//	PWM_SetCompare1(20);
//	Delay_ms(500);
//	PWM_SetCompare1(0);
//	Delay_ms(500);
//	
//	PWM_SetCompare2(20);
//	Delay_ms(500);
//	PWM_SetCompare2(0);
//	Delay_ms(500);
//	
//	PWM_SetCompare3(20);
//	Delay_ms(500);
//	PWM_SetCompare3(0);
//	Delay_ms(500);
//	
//	PWM_SetCompare4(20);
//	Delay_ms(500);
//	PWM_SetCompare4(0);
//	Delay_ms(500);
//	
//	while (1)
//	{
//		
//	}
//}


/*遥控器测试*/
//uint8_t ID, KEY;
//int8_t LH, LV, RH, RV;

//int main(void)
//{
//	OLED_Init();
//	NRF24L01_Init();
//	
//	OLED_Printf(0, 0, OLED_8X16, "Rx");
//	OLED_Update();
//	
//	while (1)
//	{
//		if (NRF24L01_Receive() == 1)
//		{
//			ID = NRF24L01_RxPacket[0];
//			LH = NRF24L01_RxPacket[1];
//			LV = NRF24L01_RxPacket[2];
//			RH = NRF24L01_RxPacket[3];
//			RV = NRF24L01_RxPacket[4];
//			KEY = NRF24L01_RxPacket[5];
//			
//			OLED_Printf(0, 16, OLED_8X16, "LH:%+04d RH:%+04d", LH, RH);
//			OLED_Printf(0, 32, OLED_8X16, "LV:%+04d RV:%+04d", LV, RV);
//			OLED_Printf(0, 48, OLED_8X16, "ID:%02X   KEY:%03d", ID, KEY);
//			OLED_Update();
//		}
//	}
//}


/*串口测试*/
//int main(void)
//{
//	OLED_Init();
//	Serial_Init();
//	
//	OLED_Printf(0, 0, OLED_8X16, "Rx");
//	OLED_Update();
//	
//	Serial_SendString("Hello");
//	Serial_Printf("World");
//	
//	while (1)
//	{
//		if (Serial_RxFlag == 1)
//		{
//			OLED_Printf(0, 16, OLED_8X16, "%s", Serial_RxPacket);
//			OLED_Update();
//			
//			Serial_RxFlag = 0;
//		}
//	}
//}


/*QMI8658测试*/
//int16_t AX, AY, AZ, GX, GY, GZ;

//int main(void)
//{
//	OLED_Init();
//	QMI8658_Init();
//	
////	MyI2C_Init();
////	
////	for (uint8_t i = 0; i <= 0x7F; i ++)
////	{
////		MyI2C_Start();
////		MyI2C_SendByte(i << 1);
////		uint8_t Ack = MyI2C_ReceiveAck();
////		MyI2C_Stop();
////		
////		if (Ack == 0)
////		{
////			OLED_Printf(0, 0, OLED_8X16, "%02X", i);
////			OLED_Update();
////			Delay_ms(1000);
////		}
////	}
//	
//	OLED_Printf(0, 0, OLED_8X16, "ID:%02X", QMI8658_GetID());
//	OLED_Update();
//	
//	while (1)
//	{
//		QMI8658_GetData(&AX, &AY, &AZ, &GX, &GY, &GZ);
//		OLED_Printf(0, 16, OLED_8X16, "%+06d  %+06d", AX, GX);
//		OLED_Printf(0, 32, OLED_8X16, "%+06d  %+06d", AY, GY);
//		OLED_Printf(0, 48, OLED_8X16, "%+06d  %+06d", AZ, GZ);
//		OLED_Update();
//	}
//}


/*QMC6309测试*/
//int16_t MX, MY, MZ;

//int main(void)
//{
//	OLED_Init();
//	QMC6309_Init();
//	
//	OLED_Printf(0, 0, OLED_8X16, "ID:%02X", QMC6309_GetID());
//	OLED_Update();
//	
//	while (1)
//	{
//		QMC6309_GetData(&MX, &MY, &MZ);
//		OLED_Printf(0, 16, OLED_8X16, "%+06d", MX);
//		OLED_Printf(0, 32, OLED_8X16, "%+06d", MY);
//		OLED_Printf(0, 48, OLED_8X16, "%+06d", MZ);
//		OLED_Update();
//	}
//}


/*SPA06测试*/
//float P, T;

//int main(void)
//{
//	OLED_Init();
//	SPA06_Init();
//	
//	OLED_Printf(0, 0, OLED_8X16, "ID:%02X", SPA06_GetID());
//	OLED_Update();
//	
//	while (1)
//	{
//		SPA06_GetData(&P, &T);
//		OLED_Printf(0, 16, OLED_8X16, "%+010.2f", P);
//		OLED_Printf(0, 32, OLED_8X16, "%+010.2f", T);
//		OLED_Update();
//	}
//}


/*VL53L1X测试*/
//int main(void)
//{
//	Delay_ms(100);
//	
//	OLED_Init();
//	VL53L1X_Init();
//	
////	MyI2C2_Init();
//	
////	for (uint8_t i = 0; i <= 0x7F; i ++)
////	{
////		MyI2C2_Start();
////		MyI2C2_SendByte(i << 1);
////		uint8_t Ack = MyI2C2_ReceiveAck();
////		MyI2C2_Stop();
////		
////		if (Ack == 0)
////		{
////			OLED_Printf(0, 0, OLED_8X16, "%02X", i << 1);
////			OLED_Update();
////			Delay_ms(1000);
////		}
////	}
//	
//	
//	OLED_Printf(0, 0, OLED_8X16, "ID:%04X", VL53L1X_GetID());
//	OLED_Update();
//	
//	
//	while (1)
//	{
//		
//		OLED_Printf(0, 16, OLED_8X16, "D:%05d", VL53L1X_GetData());
//		OLED_Update();
//	}
//}


/*PAA3905测试*/
int16_t DX, DY;

int main(void)
{
	OLED_Init();
	PAA3905_Init();
	
	OLED_Printf(0, 0, OLED_8X16, "ID:%02X", PAA3905_GetID());
	OLED_Update();
	
	while (1)
	{
		PAA3905_GetData(&DX, &DY);
		
		OLED_Printf(0, 16, OLED_8X16, "DX:%+06d", DX);
		OLED_Printf(0, 32, OLED_8X16, "DY:%+06d", DY);
		OLED_Update();
		
		Delay_ms(100);
	}
}
