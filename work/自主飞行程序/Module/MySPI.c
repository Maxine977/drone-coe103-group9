#include "stm32f10x.h"
#include "Perf.h"
static uint8_t Fault;
uint8_t MySPI_GetFault(void) { return Fault; }
void MySPI_W_SS(uint8_t b) { GPIOB->BSRR=b?GPIO_Pin_12:((uint32_t)GPIO_Pin_12<<16); }
void MySPI_W_SCK(uint8_t b) { (void)b; } /* SCLK owned by SPI2 */
void MySPI_W_MOSI(uint8_t b) { (void)b; } /* MOSI owned by SPI2 */
uint8_t MySPI_R_MISO(void) { return (GPIOB->IDR&GPIO_Pin_14)?1:0; }
void MySPI_Init(void) {
    GPIO_InitTypeDef g;SPI_InitTypeDef s;
    RCC_APB2PeriphClockCmd(RCC_APB2Periph_GPIOB,ENABLE);
    RCC_APB1PeriphClockCmd(RCC_APB1Periph_SPI2,ENABLE);
    /* Preload the latch before switching PB12 from input to output. */
    MySPI_W_SS(1);
    g.GPIO_Mode=GPIO_Mode_Out_PP;g.GPIO_Pin=GPIO_Pin_12;g.GPIO_Speed=GPIO_Speed_50MHz;GPIO_Init(GPIOB,&g);
    g.GPIO_Mode=GPIO_Mode_AF_PP;g.GPIO_Pin=GPIO_Pin_13|GPIO_Pin_15;GPIO_Init(GPIOB,&g);
    g.GPIO_Mode=GPIO_Mode_IPU;g.GPIO_Pin=GPIO_Pin_14;GPIO_Init(GPIOB,&g);
    SPI_StructInit(&s);s.SPI_Direction=SPI_Direction_2Lines_FullDuplex;s.SPI_Mode=SPI_Mode_Master;
    s.SPI_DataSize=SPI_DataSize_8b;s.SPI_CPOL=SPI_CPOL_High;s.SPI_CPHA=SPI_CPHA_2Edge;
    s.SPI_NSS=SPI_NSS_Soft;s.SPI_BaudRatePrescaler=SPI_BaudRatePrescaler_32;s.SPI_FirstBit=SPI_FirstBit_MSB;
    SPI_Init(SPI2,&s);SPI_Cmd(SPI2,ENABLE);Fault=0;
    /* PAA3905 datasheet p28: mode 3, SCLK <=2 MHz. APB1=36 MHz /32=1.125 MHz. */
}
void MySPI_Start(void) {
    Fault=0;
    if(SPI2->SR&SPI_SR_RXNE) { (void)SPI2->DR; }
    MySPI_W_SS(0);Perf_DelayCycles(12);
}
void MySPI_Stop(void) {
    uint32_t remaining=720;
    while((SPI2->SR&SPI_SR_BSY)&&remaining)--remaining;
    if(!remaining)Fault=1;
    MySPI_W_SS(1);Perf_DelayUs(2);
    if(Fault) {
        /* Discard a late byte and restore mode after timeout/OVR/MODF. */
        RCC_APB1PeriphResetCmd(RCC_APB1Periph_SPI2,ENABLE);
        RCC_APB1PeriphResetCmd(RCC_APB1Periph_SPI2,DISABLE);
        MySPI_Init();Fault=1; /* Caller must reject this entire burst. */
    }
}
uint8_t MySPI_SwapByte(uint8_t byte) {
    uint32_t remaining=720;
    if(Fault)return 0xff;
    if(SPI2->SR&(SPI_SR_OVR|SPI_SR_MODF)) { Fault=1;return 0xff; }
    while(!(SPI2->SR&SPI_SR_TXE)&&remaining)--remaining;
    if(!remaining || (SPI2->SR&(SPI_SR_OVR|SPI_SR_MODF))) { Fault=1;return 0xff; }
    SPI2->DR=byte;remaining=720;
    while(!(SPI2->SR&SPI_SR_RXNE)&&remaining)--remaining;
    if(!remaining || (SPI2->SR&(SPI_SR_OVR|SPI_SR_MODF))) { Fault=1;return 0xff; }
    return (uint8_t)SPI2->DR;
}
