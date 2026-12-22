#include "stm32f10x.h"                  // Device header
#include "Delay.h"

static volatile uint8_t Key_Num;

void Key_Init(void)
{
	RCC_APB2PeriphClockCmd(RCC_APB2Periph_GPIOB, ENABLE);
	RCC_APB2PeriphClockCmd(RCC_APB2Periph_GPIOA, ENABLE);
	
	GPIO_InitTypeDef GPIO_InitStructure;
	GPIO_InitStructure.GPIO_Mode = GPIO_Mode_IPU;
	GPIO_InitStructure.GPIO_Pin = GPIO_Pin_6 | GPIO_Pin_7 | GPIO_Pin_11 | GPIO_Pin_12 | GPIO_Pin_4 | GPIO_Pin_5;
	GPIO_InitStructure.GPIO_Speed = GPIO_Speed_50MHz;
	GPIO_Init(GPIOA, &GPIO_InitStructure);
	
	GPIO_InitStructure.GPIO_Pin = GPIO_Pin_0 | GPIO_Pin_1 | GPIO_Pin_2 | GPIO_Pin_10 | GPIO_Pin_5 | GPIO_Pin_6;
	GPIO_Init(GPIOB, &GPIO_InitStructure);
}

uint8_t Key_GetNum(void)
{
	/* A TIM1 stop event must survive a concurrent foreground read. */
	uint32_t mask = __get_PRIMASK();
	__disable_irq();
	uint8_t key = Key_Num;
	Key_Num = 0;
	__set_PRIMASK(mask);
	return key;
}

uint8_t Key_GetState(void)
{
	if (GPIO_ReadInputDataBit(GPIOA, GPIO_Pin_7) == 0)
	{
		return 2;
	}
	if (GPIO_ReadInputDataBit(GPIOA, GPIO_Pin_6) == 0)
	{
		return 1;
	}
	if (GPIO_ReadInputDataBit(GPIOB, GPIO_Pin_0) == 0)
	{
		return 3;
	}
	if (GPIO_ReadInputDataBit(GPIOB, GPIO_Pin_1) == 0)
	{
		return 4;
	}
	if (GPIO_ReadInputDataBit(GPIOB, GPIO_Pin_2) == 0)
	{
		return 5;
	}
	if (GPIO_ReadInputDataBit(GPIOB, GPIO_Pin_10) == 0)
	{
		return 6;
	}
	if (GPIO_ReadInputDataBit(GPIOA, GPIO_Pin_11) == 0)
	{
		return 7;
	}
	if (GPIO_ReadInputDataBit(GPIOA, GPIO_Pin_12) == 0)
	{
		return 8;
	}
	if (GPIO_ReadInputDataBit(GPIOB, GPIO_Pin_5) == 0)
	{
		return 9;
	}
	if (GPIO_ReadInputDataBit(GPIOB, GPIO_Pin_6) == 0)
	{
		return 10;
	}
	if (GPIO_ReadInputDataBit(GPIOA, GPIO_Pin_4) == 0)
	{
		return 11;
	}
	if (GPIO_ReadInputDataBit(GPIOA, GPIO_Pin_5) == 0)
	{
		return 12;
	}
	return 0;
}

void Key_Tick(uint8_t stop_pending)
{
	static uint8_t count, previous, inhibit;
	if (++count < 20) return;
	count = 0;
	uint8_t key = Key_GetState();
	/* Stop on the first pressed sample, including K1+K2. Suppress other
	 * keys until the stop is consumed and the whole chord is released. */
	if (key == 2 && previous != 2) Key_Num = 2;
	if (key == 2 || Key_Num == 2 || stop_pending)
		inhibit = 1;
	else if (inhibit)
		inhibit = key != 0;
	else if (!key && previous)
		Key_Num = previous;
	previous = key;
}
