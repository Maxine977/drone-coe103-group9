#include "stm32f10x.h"                  // Device header
#include <stdio.h>
#include <stdarg.h>

char Serial_RxPacket[100];
uint8_t Serial_RxFlag;

uint8_t RxData;
uint8_t RxMode;
uint8_t RxState;
uint8_t pRxPacket;

/* One producer/consumer per ring. Foreground TX uses DMA1 channel4. */
static uint8_t RxRing[256],TxRing[256];
static volatile uint16_t RxHead,RxTail,TxHead,TxTail,TxCount;
volatile uint32_t Serial_RxDropped,Serial_Errors,Serial_TxErrors;
static void Serial_TxKick(void) {
    uint16_t available;
    if(TxCount||TxHead==TxTail)return;
    available=(uint16_t)((TxHead-TxTail)&255U);
    if(available>256U-TxTail)available=(uint16_t)(256U-TxTail);
    DMA_Cmd(DMA1_Channel4,DISABLE);DMA_ClearFlag(DMA1_FLAG_GL4);
    DMA1_Channel4->CMAR=(uint32_t)&TxRing[TxTail];DMA1_Channel4->CNDTR=available;
    TxCount=available;DMA_Cmd(DMA1_Channel4,ENABLE);
}
uint8_t Serial_TryWrite(const uint8_t *data,uint16_t length) {
    uint32_t mask;uint16_t free_space,head;
    if(!data||!length||length>255)return 0;
    mask=__get_PRIMASK();__disable_irq();free_space=(uint16_t)((TxTail-TxHead-1U)&255U);
    if(length>free_space){__set_PRIMASK(mask);return 0;}
    head=TxHead;for(uint16_t i=0;i<length;++i) {TxRing[head]=data[i];head=(uint16_t)((head+1U)&255U);}
    TxHead=head;Serial_TxKick();__set_PRIMASK(mask);return 1;
}
uint8_t Serial_ReadRaw(uint8_t *byte) {
    if(!byte||RxHead==RxTail)return 0;
    *byte=RxRing[RxTail];RxTail=(uint16_t)((RxTail+1U)&255U);return 1;
}
void DMA1_Channel4_IRQHandler(void) {
    if(DMA_GetITStatus(DMA1_IT_TE4)) {
        DMA_Cmd(DMA1_Channel4,DISABLE);DMA_ClearFlag(DMA1_FLAG_GL4);
        TxCount=0;TxTail=TxHead;++Serial_TxErrors;return;
    }
    if(DMA_GetITStatus(DMA1_IT_TC4)) {
        DMA_Cmd(DMA1_Channel4,DISABLE);DMA_ClearFlag(DMA1_FLAG_GL4);
        TxTail=(uint16_t)((TxTail+TxCount)&255U);TxCount=0;Serial_TxKick();
    }
}

void Serial_Init(uint32_t BuadRate)
{
	RCC_APB2PeriphClockCmd(RCC_APB2Periph_USART1, ENABLE);
	RCC_APB2PeriphClockCmd(RCC_APB2Periph_GPIOA, ENABLE);
	
	GPIO_InitTypeDef GPIO_InitStructure;
	GPIO_InitStructure.GPIO_Mode = GPIO_Mode_AF_PP;
	GPIO_InitStructure.GPIO_Pin = GPIO_Pin_9;
	GPIO_InitStructure.GPIO_Speed = GPIO_Speed_50MHz;
	GPIO_Init(GPIOA, &GPIO_InitStructure);
	
	GPIO_InitStructure.GPIO_Mode = GPIO_Mode_IPU;
	GPIO_InitStructure.GPIO_Pin = GPIO_Pin_10;
	GPIO_InitStructure.GPIO_Speed = GPIO_Speed_50MHz;
	GPIO_Init(GPIOA, &GPIO_InitStructure);
	
	USART_InitTypeDef USART_InitStructure;
	USART_InitStructure.USART_BaudRate = BuadRate;
	USART_InitStructure.USART_HardwareFlowControl = USART_HardwareFlowControl_None;
	USART_InitStructure.USART_Mode = USART_Mode_Tx | USART_Mode_Rx;
	USART_InitStructure.USART_Parity = USART_Parity_No;
	USART_InitStructure.USART_StopBits = USART_StopBits_1;
	USART_InitStructure.USART_WordLength = USART_WordLength_8b;
	USART_Init(USART1, &USART_InitStructure);
	
	USART_ITConfig(USART1, USART_IT_RXNE, ENABLE);
	
	NVIC_PriorityGroupConfig(NVIC_PriorityGroup_2);
	
	NVIC_InitTypeDef NVIC_InitStructure;
	NVIC_InitStructure.NVIC_IRQChannel = USART1_IRQn;
	NVIC_InitStructure.NVIC_IRQChannelCmd = ENABLE;
	NVIC_InitStructure.NVIC_IRQChannelPreemptionPriority = 1;
	NVIC_InitStructure.NVIC_IRQChannelSubPriority = 1;
	NVIC_Init(&NVIC_InitStructure);
	
    RCC_AHBPeriphClockCmd(RCC_AHBPeriph_DMA1,ENABLE);
    DMA_InitTypeDef dma;DMA_StructInit(&dma);
    dma.DMA_PeripheralBaseAddr=(uint32_t)&USART1->DR;dma.DMA_MemoryBaseAddr=(uint32_t)TxRing;
    dma.DMA_DIR=DMA_DIR_PeripheralDST;dma.DMA_BufferSize=1;dma.DMA_PeripheralInc=DMA_PeripheralInc_Disable;
    dma.DMA_MemoryInc=DMA_MemoryInc_Enable;dma.DMA_PeripheralDataSize=DMA_PeripheralDataSize_Byte;
    dma.DMA_MemoryDataSize=DMA_MemoryDataSize_Byte;dma.DMA_Mode=DMA_Mode_Normal;dma.DMA_Priority=DMA_Priority_Low;
    DMA_Init(DMA1_Channel4,&dma);DMA_ITConfig(DMA1_Channel4,DMA_IT_TC|DMA_IT_TE,ENABLE);
    NVIC_InitStructure.NVIC_IRQChannel=DMA1_Channel4_IRQn;NVIC_Init(&NVIC_InitStructure);
    USART_DMACmd(USART1,USART_DMAReq_Tx,ENABLE);
    USART_Cmd(USART1,ENABLE);
}

void Serial_SendByte(uint8_t Byte)
{
	USART_SendData(USART1, Byte);
	while (USART_GetFlagStatus(USART1, USART_FLAG_TXE) == RESET);
}

void Serial_SendArray(uint8_t *Array, uint16_t Length)
{
	uint16_t i;
	for (i = 0; i < Length; i ++)
	{
		Serial_SendByte(Array[i]);
	}
}

void Serial_SendString(char *String)
{
	while(*String) Serial_SendByte((uint8_t)*String++);
}

uint32_t Serial_Pow(uint32_t X, uint32_t Y)
{
	uint32_t Result = 1;
	while (Y --)
	{
		Result *= X;
	}
	return Result;
}

void Serial_SendNumber(uint32_t Number, uint8_t Length)
{
	uint8_t i;
	for (i = 0; i < Length; i ++)
	{
		Serial_SendByte(Number / Serial_Pow(10, Length - i - 1) % 10 + '0');
	}
}

int fputc(int ch, FILE *f)
{
	Serial_SendByte(ch);
	return ch;
}

void Serial_Printf(char *format, ...)
{
	char String[100];
	va_list arg;
	va_start(arg, format);
	vsnprintf(String, sizeof(String), format, arg);
	va_end(arg);
	Serial_SendString(String);
}

void Serial_ChangeMode(uint8_t Mode)
{
    uint32_t mask=__get_PRIMASK();__disable_irq();
    RxHead=RxTail=0;Serial_RxFlag=0;
	RxMode = Mode;
	RxState = 0;
	pRxPacket = 0;
    __set_PRIMASK(mask);
}

void USART1_IRQHandler(void)
{
    uint32_t status=USART1->SR;
    if(status & (USART_SR_ORE|USART_SR_FE|USART_SR_NE)) {
        (void)USART1->DR;RxState=0;pRxPacket=0;++Serial_Errors;return;
    }
    if(!(status & USART_SR_RXNE)) return;
    RxData=(uint8_t)USART_ReceiveData(USART1);
    if(RxMode==2) {
        uint16_t next=(uint16_t)((RxHead+1U)&255U);
        if(next==RxTail)++Serial_RxDropped;else{RxRing[RxHead]=RxData;RxHead=next;}
        return;
    }
    if(Serial_RxFlag) return;
    if(RxMode==0) {
        if(RxData=='[') { RxState=1;pRxPacket=0; }
        else if(RxState==1 && RxData==']') {
            Serial_RxPacket[pRxPacket]='\0';Serial_RxFlag=1;RxState=0;
        } else if(RxState==1) {
            if(pRxPacket<sizeof(Serial_RxPacket)-1U) Serial_RxPacket[pRxPacket++]=RxData;
            else { RxState=0;pRxPacket=0; }
        }
    } else if(RxMode==1) {
        if(RxState==2) { if(RxData=='\n') {RxState=0;pRxPacket=0;} }
        else if(RxState==1) {
            if(RxData=='\n') {Serial_RxPacket[pRxPacket]='\0';Serial_RxFlag=1;}
            RxState=0;pRxPacket=0;
        } else if(RxData=='\r') RxState=1;
        else if(pRxPacket<sizeof(Serial_RxPacket)-1U) Serial_RxPacket[pRxPacket++]=RxData;
        else {RxState=2;pRxPacket=0;}
    }
}
