#include "stm32f10x.h"                  // Device header
#include "Delay.h"
#include "Perf.h"

static uint8_t BusFault;
uint8_t MyI2C_GetError(void) { return BusFault; }
void MyI2C_ClearError(void) { BusFault=0; }
void MyI2C_W_SCL(uint8_t high) {
    uint32_t limit=720;
    if(BusFault) return;
    GPIOA->BSRR=high?(1UL<<11):(1UL<<(11+16));
    if(high) {
        while(!(GPIOA->IDR&(1UL<<11)) && limit) --limit;
        if(!limit) BusFault=1;
    }
    /* START / STOP setup at 72 MHz. */
    Perf_DelayCycles(high ? 84U : 96U);
}
void MyI2C_W_SDA(uint8_t high) { GPIOA->BSRR=high?(1UL<<12):(1UL<<(12+16)); }
uint8_t MyI2C_R_SDA(void) { return (GPIOA->IDR&(1UL<<12))?1:0; }

void MyI2C_Init(void)
{
	RCC_APB2PeriphClockCmd(RCC_APB2Periph_GPIOA, ENABLE);
	
	GPIO_InitTypeDef GPIO_InitStructure;
	GPIO_InitStructure.GPIO_Mode = GPIO_Mode_Out_OD;
	GPIO_InitStructure.GPIO_Pin = GPIO_Pin_11 | GPIO_Pin_12;
	GPIO_InitStructure.GPIO_Speed = GPIO_Speed_50MHz;
	GPIO_Init(GPIOA, &GPIO_InitStructure);
	
	GPIO_SetBits(GPIOA, GPIO_Pin_11 | GPIO_Pin_12);
}

void MyI2C_Start(void)
{
	MyI2C_W_SDA(1);
	Perf_DelayCycles(96U);
	MyI2C_W_SCL(1);
	MyI2C_W_SDA(0);
	Perf_DelayCycles(48U);
	MyI2C_W_SCL(0);
}

void MyI2C_Stop(void)
{
	/* Release both open-drain pins even after a clock-stretch timeout. */
	if(BusFault) { GPIOA->BSRR=GPIO_Pin_11|GPIO_Pin_12;return; }
	MyI2C_W_SDA(0);
	Perf_DelayCycles(96U);
	MyI2C_W_SCL(1);
	MyI2C_W_SDA(1);
}

/* Perf_Init enables DWT at 72 MHz before the first sensor read.
 * Count GPIO work toward the 180-cycle bit period. Preserve minimum
 * low (1.3 us) and high (0.6 us) times even with clock stretching. */
#ifndef I2C_CYCLES
#define I2C_CYCLES() (*(volatile uint32_t *)0xE0001004UL)
#endif
static uint8_t clock_bit(uint8_t release)
{
    if(BusFault) return 1;
    /* Entry and exit with SCL low, including the first bit after START. */
    uint32_t start=I2C_CYCLES();
    MyI2C_W_SDA(release);
    while((uint32_t)(I2C_CYCLES()-start)<96U) {}
    GPIOA->BSRR=GPIO_Pin_11;
    uint32_t limit=720;
    while(!(GPIOA->IDR & GPIO_Pin_11) && limit) --limit;
    if(!limit) { BusFault=1;return 1; }
    uint32_t high=I2C_CYCLES();
    while((uint32_t)(I2C_CYCLES()-high)<48U) {}
    while((uint32_t)(I2C_CYCLES()-start)<180U) {}
    uint8_t sample=MyI2C_R_SDA();
    GPIOA->BSRR=1UL<<(11+16);
    return sample;
}

void MyI2C_SendByte(uint8_t Byte)
{
    for(uint8_t mask=0x80;mask;mask>>=1) clock_bit(Byte & mask);
}

uint8_t MyI2C_ReceiveByte(void)
{
    uint8_t data=0;
    for(unsigned i=0;i<8;++i) data=(uint8_t)((data<<1)|clock_bit(1));
    return data;
}

void MyI2C_SendAck(uint8_t AckBit) { clock_bit(AckBit); }
uint8_t MyI2C_ReceiveAck(void) { return clock_bit(1); }

void MyI2C_WriteReg(uint8_t SlaveAddress, uint8_t RegAddress, uint8_t Data)
{
	MyI2C_Start();
	MyI2C_SendByte(SlaveAddress);
	MyI2C_ReceiveAck();
	MyI2C_SendByte(RegAddress);
	MyI2C_ReceiveAck();
	MyI2C_SendByte(Data);
	MyI2C_ReceiveAck();
	MyI2C_Stop();
}

void MyI2C_WriteRegs(uint8_t SlaveAddress, uint8_t RegAddress, uint8_t *DataArray, uint8_t Count)
{
	uint8_t i;
	
	MyI2C_Start();
	MyI2C_SendByte(SlaveAddress);
	MyI2C_ReceiveAck();
	MyI2C_SendByte(RegAddress);
	MyI2C_ReceiveAck();
	for (i = 0; i < Count; i ++)
	{
		MyI2C_SendByte(DataArray[i]);
		MyI2C_ReceiveAck();
	}
	MyI2C_Stop();
}

uint8_t MyI2C_ReadReg(uint8_t SlaveAddress, uint8_t RegAddress)
{
	uint8_t Data;
	
	MyI2C_Start();
	MyI2C_SendByte(SlaveAddress);
	MyI2C_ReceiveAck();
	MyI2C_SendByte(RegAddress);
	MyI2C_ReceiveAck();
	
	MyI2C_Start();
	MyI2C_SendByte(SlaveAddress | 0x01);
	MyI2C_ReceiveAck();
	Data = MyI2C_ReceiveByte();
	MyI2C_SendAck(1);
	MyI2C_Stop();
	
	return Data;
}

void MyI2C_ReadRegs(uint8_t SlaveAddress, uint8_t RegAddress, uint8_t *DataArray, uint8_t Count)
{
	uint8_t i;
	
	MyI2C_Start();
	MyI2C_SendByte(SlaveAddress);
	MyI2C_ReceiveAck();
	MyI2C_SendByte(RegAddress);
	MyI2C_ReceiveAck();
	
	MyI2C_Start();
	MyI2C_SendByte(SlaveAddress | 0x01);
	MyI2C_ReceiveAck();
	for (i = 0; i < Count; i ++)
	{
		DataArray[i] = MyI2C_ReceiveByte();
		if (i < Count - 1)
		{
			MyI2C_SendAck(0);
		}
		else
		{
			MyI2C_SendAck(1);
		}
	}
	MyI2C_Stop();
}
