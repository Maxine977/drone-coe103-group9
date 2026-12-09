#include "stm32f10x.h"                  // Device header

void LED_Init(void)
{
	RCC_APB2PeriphClockCmd(RCC_APB2Periph_GPIOA, ENABLE);
	
	GPIO_InitTypeDef GPIO_InitStructure;
	GPIO_InitStructure.GPIO_Mode = GPIO_Mode_Out_PP;
	GPIO_InitStructure.GPIO_Pin = GPIO_Pin_4 | GPIO_Pin_5 | GPIO_Pin_6 | GPIO_Pin_7;
	GPIO_InitStructure.GPIO_Speed = GPIO_Speed_50MHz;
	GPIO_Init(GPIOA, &GPIO_InitStructure);
	
	GPIO_SetBits(GPIOA, GPIO_Pin_4 | GPIO_Pin_5 | GPIO_Pin_6 | GPIO_Pin_7);
}

void LED_Set(uint8_t n, uint8_t ON_OFF)
{
	if (n == 1)
	{
		GPIO_WriteBit(GPIOA, GPIO_Pin_4, (BitAction)(!ON_OFF));
	}
	else if (n == 2)
	{
		GPIO_WriteBit(GPIOA, GPIO_Pin_5, (BitAction)(!ON_OFF));
	}
	else if (n == 3)
	{
		GPIO_WriteBit(GPIOA, GPIO_Pin_6, (BitAction)(!ON_OFF));
	}
	else if (n == 4)
	{
		GPIO_WriteBit(GPIOA, GPIO_Pin_7, (BitAction)(!ON_OFF));
	}
}
