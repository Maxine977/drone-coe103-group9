#ifndef G9_DRIVER_STUB_H
#define G9_DRIVER_STUB_H
/* Register/interrupt boundary model only; not an electrical timing simulator. */
#include <stdint.h>
#include <stddef.h>
#include <string.h>
#define ENABLE 1
#define DISABLE 0
#define RESET 0
#define SET 1
typedef int BitAction;
typedef struct { volatile uint32_t BSRR,IDR; } GPIO_TypeDef;
typedef struct { volatile uint32_t SR,DR; } USART_TypeDef;
typedef struct { volatile uint32_t CMAR,CNDTR; } DMA_Channel_TypeDef;
typedef struct { volatile uint32_t SR,DR; } SPI_TypeDef;
extern GPIO_TypeDef stub_a,stub_b;
extern USART_TypeDef stub_usart;
extern DMA_Channel_TypeDef stub_dma;
extern SPI_TypeDef stub_spi;
#define GPIOA (&stub_a)
#define GPIOB (&stub_b)
#define USART1 (&stub_usart)
#define DMA1_Channel4 (&stub_dma)
#define SPI2 (&stub_spi)
#define GPIO_Pin_3 (1U<<3)
#define GPIO_Pin_4 (1U<<4)
#define GPIO_Pin_5 (1U<<5)
#define GPIO_Pin_6 (1U<<6)
#define GPIO_Pin_7 (1U<<7)
#define GPIO_Pin_9 (1U<<9)
#define GPIO_Pin_10 (1U<<10)
#define GPIO_Pin_11 (1U<<11)
#define GPIO_Pin_12 (1U<<12)
#define GPIO_Pin_13 (1U<<13)
#define GPIO_Pin_14 (1U<<14)
#define GPIO_Pin_15 (1U<<15)
#define USART_SR_ORE 8U
#define USART_SR_FE 2U
#define USART_SR_NE 4U
#define USART_SR_RXNE 32U
#define DMA1_IT_TC4 1U
#define DMA1_IT_TE4 2U
#define DMA1_FLAG_GL4 3U
#define SPI_SR_RXNE 1U
#define SPI_SR_TXE 2U
#define SPI_SR_MODF 32U
#define SPI_SR_OVR 64U
#define SPI_SR_BSY 128U
typedef struct { int GPIO_Mode,GPIO_Pin,GPIO_Speed; } GPIO_InitTypeDef;
typedef struct { uint32_t USART_BaudRate; int USART_HardwareFlowControl,USART_Mode,USART_Parity,USART_StopBits,USART_WordLength; } USART_InitTypeDef;
typedef struct { int NVIC_IRQChannel,NVIC_IRQChannelCmd,NVIC_IRQChannelPreemptionPriority,NVIC_IRQChannelSubPriority; } NVIC_InitTypeDef;
typedef struct { uint32_t DMA_PeripheralBaseAddr,DMA_MemoryBaseAddr; int DMA_DIR,DMA_BufferSize,DMA_PeripheralInc,DMA_MemoryInc,DMA_PeripheralDataSize,DMA_MemoryDataSize,DMA_Mode,DMA_Priority; } DMA_InitTypeDef;
typedef struct { int SPI_Direction,SPI_Mode,SPI_DataSize,SPI_CPOL,SPI_CPHA,SPI_NSS,SPI_BaudRatePrescaler,SPI_FirstBit; } SPI_InitTypeDef;
/* Configuration constants are inert; assertions below cover stateful operations. */
enum { RCC_APB2Periph_USART1,RCC_APB2Periph_GPIOA,RCC_APB2Periph_GPIOB,RCC_APB2Periph_AFIO,
 RCC_AHBPeriph_DMA1,RCC_APB1Periph_SPI2,GPIO_Remap_SWJ_JTAGDisable,
 GPIO_Mode_AF_PP,GPIO_Mode_IPU,GPIO_Mode_Out_PP,GPIO_Mode_Out_OD,GPIO_Speed_50MHz,
 USART_HardwareFlowControl_None,USART_Mode_Tx,USART_Mode_Rx,USART_Parity_No,USART_StopBits_1,
 USART_WordLength_8b,USART_IT_RXNE,NVIC_PriorityGroup_2,USART1_IRQn,DMA1_Channel4_IRQn,
 DMA_DIR_PeripheralDST,DMA_PeripheralInc_Disable,DMA_MemoryInc_Enable,DMA_PeripheralDataSize_Byte,
 DMA_MemoryDataSize_Byte,DMA_Mode_Normal,DMA_Priority_Low,DMA_IT_TC,DMA_IT_TE,USART_DMAReq_Tx,USART_FLAG_TXE,
 SPI_Direction_2Lines_FullDuplex,SPI_Mode_Master,SPI_DataSize_8b,SPI_CPOL_High,SPI_CPHA_2Edge,
 SPI_NSS_Soft,SPI_BaudRatePrescaler_32,SPI_FirstBit_MSB };
#define RCC_APB2PeriphClockCmd(...) ((void)0)
#define RCC_APB1PeriphClockCmd(...) ((void)0)
#define RCC_AHBPeriphClockCmd(...) ((void)0)
#define GPIO_Init(...) ((void)0)
#define GPIO_SetBits(...) ((void)0)
#define GPIO_PinRemapConfig(...) ((void)0)
#define USART_Init(...) ((void)0)
#define USART_ITConfig(...) ((void)0)
#define NVIC_PriorityGroupConfig(...) ((void)0)
#define NVIC_Init(...) ((void)0)
#define DMA_StructInit(p) memset(p,0,sizeof(*(p)))
#define DMA_Init(...) ((void)0)
#define DMA_ITConfig(...) ((void)0)
#define USART_DMACmd(...) ((void)0)
#define USART_Cmd(...) ((void)0)
#define SPI_StructInit(p) memset(p,0,sizeof(*(p)))
#define SPI_Init(...) ((void)0)
#define SPI_Cmd(...) ((void)0)
extern uint32_t stub_mask,stub_dma_flags,stub_dma_enabled,stub_delay_calls,stub_fail_at,stub_spi_resets,stub_sent;
static inline uint32_t __get_PRIMASK(void) { return stub_mask; }
static inline void __disable_irq(void) { stub_mask=1; }
static inline void __set_PRIMASK(uint32_t m) { stub_mask=m; }
static inline void DMA_Cmd(DMA_Channel_TypeDef *d,int e) { (void)d;stub_dma_enabled=(uint32_t)e; }
static inline void DMA_ClearFlag(uint32_t f) { stub_dma_flags&=~f; }
static inline int DMA_GetITStatus(uint32_t f) { return (stub_dma_flags&f)!=0; }
static inline uint16_t USART_ReceiveData(USART_TypeDef *u) { u->SR&=~USART_SR_RXNE;return (uint16_t)u->DR; }
static inline void USART_SendData(USART_TypeDef *u,uint16_t d) { u->DR=d;++stub_sent; }
static inline int USART_GetFlagStatus(USART_TypeDef *u,int f) { (void)u;(void)f;return 1; }
static inline void RCC_APB1PeriphResetCmd(int p,int e) { (void)p;if(e) { stub_spi.SR=SPI_SR_TXE;stub_spi.DR=0;++stub_spi_resets; } }
void GPIO_WriteBit(GPIO_TypeDef*,uint16_t,BitAction);
uint8_t GPIO_ReadInputDataBit(GPIO_TypeDef*,uint16_t);
void Perf_DelayCycles(uint32_t);
void Perf_DelayUs(uint32_t);
void Delay_ms(uint32_t);
#endif
