#include "stm32f10x.h"                  // Device header
#include "Delay.h"
#include "LED.h"
#include "OLED.h"
#include "Timer.h"
#include "Key.h"
#include "PWM.h"
#include "Serial.h"
#include "QMI8658.h"
#include "Store.h"
#include "IMU.h"
#include "Utils.h"

#include "VL53L1X.h"
#include "PAA3905.h"
#include "PAA3905_Reg.h"

#include <math.h>
#include <stdio.h>

/*
 * 光流记录程序：只采集数据，不驱动电机，不接收遥控。烧录前请拆下螺旋桨。
 *
 * 作用：把光流、激光高度、陀螺仪的数据通过串口发给电脑，
 *       用来实测光流的比例误差、噪声和漂移，校准仿真参数。
 *
 * 串口：115200，8N1，PA9 输出 CSV 文本，每秒约 21 行。
 * 接线：板子底部 6 针里的 TX 接 USB 转串口的 RX，GND 接 GND，其余不接。
 *       电脑的 TX 不接，避免和板载蓝牙芯片同时驱动同一根接收线。
 * 操作：板载按键 K1 单击，在 等待 -> 记录 -> 暂停 -> 记录 之间切换。
 *       从等待进入记录时，计数清零，电脑端记为一次新实验。
 */

#define LOG_IDLE		0		/* 等待：读传感器，不发送，不累计 */
#define LOG_RUN			1		/* 记录：发送并累计 */
#define LOG_PAUSE		2		/* 暂停：不发送，累计值保留 */

#define LOG_BAUD		115200	/* 9600 发不完一行，必须用 115200 */
#define SEND_EVERY		6		/* 每 6 个光流周期(8ms)发一行，约 48ms，每秒约 21 行 */
#define DELAY_N			6		/* 陀螺仪移相点数，与原飞控程序一致 */

/* 以下三项是 DebugMode.c 和 Menu.c 需要的全局量，本程序不使用调试模式 */
uint8_t DebugFlag;
int16_t AXOffset, AYOffset, AZOffset, GXOffset, GYOffset, GZOffset;
void LoadParam(void)
{
	AXOffset = Store_Data[1]; AYOffset = Store_Data[2]; AZOffset = Store_Data[3];
	GXOffset = Store_Data[4]; GYOffset = Store_Data[5]; GZOffset = Store_Data[6];
}

volatile uint8_t LogState = LOG_IDLE;

int16_t AX, AY, AZ, GX, GY, GZ;
float ax, ay, az, gx, gy, gz;
float Roll, Pitch, Yaw;
uint8_t IMUFlag;

float LaserHeight;					/* cm，读失败时保持上一次的值 */
uint8_t LaserOk;
uint8_t FlowSqual, FlowObs;
uint32_t FlowShutter;
volatile int32_t SumX, SumY;		/* 光流原始计数累计，仅在记录状态下累加 */
volatile uint32_t Tms;				/* 启动后的毫秒数 */
volatile uint8_t ResetReq;			/* 主循环置 1，中断里清零累计值和计数 */

/* 一行数据的快照。中断里只填快照，格式化和发送在主循环里做 */
typedef struct {
	uint32_t Seq, Tms, Shutter;
	int32_t SumX, SumY;
	int16_t DX, DY;
	float Fx, Fy, Vx, Vy, Gx, Gy, H;	/* Fx/Fy 光流速度，Vx/Vy 与加速度计融合后的速度，单位未标定 */
	uint8_t Squal, Obs, LaserOk;
} LogLine_t;

#define QUEUE_N			16
LogLine_t Queue[QUEUE_N];
volatile uint8_t QHead, QTail;		/* 中断写 QHead，主循环读 QTail */
volatile uint16_t DropCount;		/* 队列满而丢掉的行数 */
volatile uint16_t OverrunCount;		/* 中断执行超时的次数，应为 0 */
uint32_t Seq;

/* 把队列里的一行格式化后从串口发出。只在主循环里调用 */
static void SendLine(const LogLine_t *L)
{
	char Buf[200];
	sprintf(Buf, "%lu,%lu,%d,%d,%ld,%ld,%.2f,%.2f,%.2f,%.2f,%u,%lu,%u,%.1f,%.1f,%.1f,%u,%u,%u\r\n",
		L->Seq, L->Tms, L->DX, L->DY, L->SumX, L->SumY,
		L->Fx, L->Fy, L->Vx, L->Vy,
		L->Squal, L->Shutter, L->Obs,
		L->Gx, L->Gy, L->H, L->LaserOk,
		DropCount, OverrunCount);
	Serial_SendString(Buf);
}

int main(void)
{
	uint32_t OledNext = 0;

	OLED_Init();
	OLED_Clear();
	OLED_ShowString(0, 0,  "  FLOW LOGGER   ", OLED_8X16);
	OLED_ShowString(0, 16, "  NO MOTOR OUT  ", OLED_8X16);
	OLED_ShowString(0, 32, "  115200 8N1    ", OLED_8X16);
	OLED_ShowString(0, 48, "  PRESS K1      ", OLED_8X16);
	OLED_Update();
	Delay_ms(100);

	LED_Init();
	Key_Init();
	PWM_Init();			/* 比较值初始为 0，电机不转 */
	Serial_Init(LOG_BAUD);
	QMI8658_Init();
	VL53L1X_Init();
	PAA3905_Init();

	/* 开机自检信息：没有 OLED 时，靠串口确认程序在跑、串口线路通 */
	{
		char Boot[80];
		sprintf(Boot, "BOOT laser_id=0x%04X flow_id=0x%02X\r\n",
			(unsigned)VL53L1X_GetID(), (unsigned)PAA3905_GetID());
		Serial_SendString(Boot);
	}

	if (VL53L1X_GetID() != 0xEACC || PAA3905_GetID() != 0xA2)
	{
		OLED_Clear();
		OLED_ShowString(0, 0,  " MODULE MISSING ", OLED_8X16);
		OLED_ShowString(0, 16, " CHECK LASER+   ", OLED_8X16);
		OLED_ShowString(0, 32, " FLOW MODULE    ", OLED_8X16);
		OLED_Update();
		LED_Set(2, LED_ON);		/* 2 号灯常亮，表示模块没认到 */
		while (1)				/* 停住，避免记下无效数据；每 0.5 秒报一次 */
		{
			Serial_SendString("MODULE MISSING\r\n");
			Delay_ms(500);
		}
	}

	Store_Init();
	LoadParam();
	IMUFlag = 1;
	Timer_Init();		/* TIM1，1ms 中断 */

	while (1)
	{
		/* 按键：等待 -> 记录 -> 暂停 -> 记录 */
		if (Key_Check(KEY_1, KEY_SINGLE))
		{
			if (LogState == LOG_IDLE)
			{
				DropCount = 0;
				OverrunCount = 0;
				ResetReq = 1;				/* 让中断把累计值和行号清零 */
				while (ResetReq);			/* 等中断处理完，最多 8ms */
				Serial_SendString("seq,t_ms,dx,dy,sumx,sumy,fx,fy,vx,vy,squal,shutter,obs,gx,gy,h_cm,laser_ok,drop,overrun\r\n");
				LogState = LOG_RUN;
			}
			else if (LogState == LOG_RUN)
			{
				LogState = LOG_PAUSE;
			}
			else
			{
				LogState = LOG_RUN;
			}
		}

		LED_SetMode(1, LogState == LOG_RUN ? LED_FLASH : (LogState == LOG_PAUSE ? LED_ON : LED_OFF));

		/* 发送队列里的数据 */
		while (QTail != QHead)
		{
			SendLine(&Queue[QTail]);
			QTail = (QTail + 1) % QUEUE_N;
		}

		/* OLED 每 200ms 刷新一次。只用英文，避免字库里没有的汉字 */
		if (Tms >= OledNext)
		{
			OledNext = Tms + 200;
			OLED_Clear();
			OLED_Printf(0, 0, OLED_8X16, "%s", LogState == LOG_RUN ? "RUN  " : (LogState == LOG_PAUSE ? "PAUSE" : "IDLE "));
			OLED_Printf(48, 0, OLED_8X16, "n:%lu", Seq);
			OLED_Printf(0, 16, OLED_8X16, "X:%+8ld", SumX);
			OLED_Printf(0, 32, OLED_8X16, "Y:%+8ld", SumY);
			OLED_Printf(0, 48, OLED_8X16, "H:%3.0f Q:%3u", LaserHeight, FlowSqual);
			OLED_Update();
		}
	}
}

/* 定时中断，1ms 一次。传感器读取的节拍与原飞控程序相同 */
void TIM1_UP_IRQHandler(void)
{
	static uint16_t Count;
	static uint8_t SendDiv;
	static float a_forward, a_right;
	static float ForwardVel, RightVel, ForwardAccCor, RightAccCor;
	static float ForwardFlowVel, RightFlowVel;

	if (TIM_GetITStatus(TIM1, TIM_IT_Update) == SET)
	{
		TIM_ClearITPendingBit(TIM1, TIM_IT_Update);

		LED_Tick();
		Key_Tick();
		Tms ++;

		/* 主循环请求开始新一次实验：清零累计值、行号和融合状态 */
		if (ResetReq)
		{
			SumX = 0;
			SumY = 0;
			Seq = 0;
			SendDiv = 0;
			ForwardVel = 0;
			RightVel = 0;
			ForwardAccCor = 0;
			RightAccCor = 0;
			ResetReq = 0;
		}

		Count ++;
		Count %= 8;

		/* 2ms：读加速度计陀螺仪，坐标系转换与原程序一致 */
		if (Count % 2 == 0)
		{
			QMI8658_GetData(&AX, &AY, &AZ, &GX, &GY, &GZ);

			AX -= AXOffset;
			AY -= AYOffset;
			AZ -= AZOffset;
			GX -= GXOffset;
			GY -= GYOffset;
			GZ -= GZOffset;

			ax = -AY / 32768.0f * 16.0f;
			ay = -AX / 32768.0f * 16.0f;
			az = AZ / 32768.0f * 16.0f;
			gx = GY / 32768.0f * 2048.0f;
			gy = GX / 32768.0f * 2048.0f;
			gz = -GZ / 32768.0f * 2048.0f;

			if (IMUFlag)
			{
				IMUFlag = 0;
				IMU_InitQuaternion(ax, ay, az);
			}
		}

		/* 4ms：姿态解算 */
		if (Count % 4 == 1)
		{
			IMU_6Axis_Gyro_Acc(ax, ay, az, gx, gy, gz, &Roll, &Pitch, &Yaw, 0.004f);
		}

		/* 8ms：读激光高度，算向前、向右加速度（与原程序 660~679 行一致） */
		if (Count == 3)
		{
			float LaserTemp = VL53L1X_GetData();
			if (LaserTemp != -1)
			{
				LaserHeight = LaserTemp / 10.0f;	/* mm 转 cm */
				LaserOk = 1;
			}
			else
			{
				LaserOk = 0;
			}

			float SinRoll = sinf(Roll * DEG_TO_RAD);
			float CosRoll = cosf(Roll * DEG_TO_RAD);
			float SinPitch = sinf(Pitch * DEG_TO_RAD);
			float CosPitch = cosf(Pitch * DEG_TO_RAD);
			a_forward = ax * CosPitch + ay * SinRoll * SinPitch + az * CosRoll * SinPitch;
			a_right = ay * CosRoll - az * SinRoll;
			a_forward = a_forward * 9.8f * 100.0f;
			a_right = a_right * 9.8f * 100.0f;
		}

		/* 8ms：读光流，处理链与原程序 752~806 行一致 */
		if (Count == 7)
		{
			int16_t DX, DY;

			/* 增量数据读法与原飞控程序相同 */
			PAA3905_GetData(&DX, &DY);

			/* 附加的质量信息，原飞控程序不读，这里只用于记录 */
			FlowSqual = PAA3905_ReadReg(PAA3905_SQUAL);
			FlowShutter = ((uint32_t)PAA3905_ReadReg(PAA3905_SHUTTER_UPPER) << 16)
						| ((uint32_t)PAA3905_ReadReg(PAA3905_SHUTTER_MIDDLE) << 8)
						| PAA3905_ReadReg(PAA3905_SHUTTER_LOWER);
			FlowObs = PAA3905_ReadReg(PAA3905_OBSERVATION);

			if (LogState == LOG_RUN)
			{
				SumX += DX;
				SumY += DY;
			}

			/* 中值滤波 */
			static float DeltaXBuffer[3], DeltaYBuffer[3];
			float dx = MedianFilter(DeltaXBuffer, 3, DX);
			float dy = MedianFilter(DeltaYBuffer, 3, DY);

			/* 陀螺仪角速度移相 */
			static float gxBuffer[DELAY_N], gyBuffer[DELAY_N];
			float gxDelay = Shifter(gxBuffer, DELAY_N, gx);
			float gyDelay = Shifter(gyBuffer, DELAY_N, gy);

			/* 旋转补偿 */
			float ForwardFlow = -dx - gyDelay * 0.10f;
			float RightFlow = -dy - (-gxDelay * 0.10f);

			/* 低通 */
			static float ForwardFlowLPF, RightFlowLPF;
			ForwardFlowLPF += 0.1f * (ForwardFlow - ForwardFlowLPF);
			RightFlowLPF += 0.1f * (RightFlow - RightFlowLPF);

			/* 激光高度中值加低通，再乘到光流上 */
			static float LaserBuffer[3];
			float LaserMF = MedianFilter(LaserBuffer, 3, LaserHeight);
			static float LaserLPF;
			LaserLPF += 0.1f * (LaserMF - LaserLPF);

			ForwardFlowVel = ForwardFlowLPF * LaserLPF;
			RightFlowVel = RightFlowLPF * LaserLPF;

			/* 与加速度计积分的速度做互补融合 */
			float ForwardError = ForwardFlowVel - ForwardVel;
			ForwardAccCor += 0.01f * ForwardError;
			float ForwardAcc = -a_forward * 2.5f + ForwardAccCor;
			ForwardVel += ForwardAcc * 0.008f;
			ForwardVel += 0.02f * ForwardError;

			float RightError = RightFlowVel - RightVel;
			RightAccCor += 0.01f * RightError;
			float RightAcc = -a_right * 2.5f + RightAccCor;
			RightVel += RightAcc * 0.008f;
			RightVel += 0.02f * RightError;

			/* 每 SEND_EVERY 个周期把一行放进队列，由主循环发送 */
			SendDiv ++;
			if (SendDiv >= SEND_EVERY)
			{
				SendDiv = 0;
				if (LogState == LOG_RUN)
				{
					uint8_t Next = (QHead + 1) % QUEUE_N;
					if (Next == QTail)
					{
						DropCount ++;		/* 队列满，丢弃这一行并计数 */
					}
					else
					{
						LogLine_t *L = &Queue[QHead];
						Seq ++;
						L->Seq = Seq;
						L->Tms = Tms;
						L->DX = DX;
						L->DY = DY;
						L->SumX = SumX;
						L->SumY = SumY;
						L->Fx = ForwardFlowVel;
						L->Fy = RightFlowVel;
						L->Vx = ForwardVel;
						L->Vy = RightVel;
						L->Squal = FlowSqual;
						L->Shutter = FlowShutter;
						L->Obs = FlowObs;
						L->Gx = gx;
						L->Gy = gy;
						L->H = LaserHeight;
						L->LaserOk = LaserOk;
						QHead = Next;
					}
				}
			}
		}

		/* 超时判断：处理时间超过 1ms，更新标志会在中断内再次置位 */
		if (TIM_GetITStatus(TIM1, TIM_IT_Update) == SET)
		{
			TIM_ClearITPendingBit(TIM1, TIM_IT_Update);
			if (OverrunCount < 65535)
			{
				OverrunCount ++;
			}
		}
	}
}
