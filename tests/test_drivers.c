/* Compile authoritative C drivers unchanged against register-boundary substitutes. */
#include <assert.h>
#include <stdio.h>
#include "stm32f10x.h"
GPIO_TypeDef stub_a,stub_b;
USART_TypeDef stub_usart;
DMA_Channel_TypeDef stub_dma;
SPI_TypeDef stub_spi;
uint32_t stub_mask,stub_dma_flags,stub_dma_enabled,stub_delay_calls,stub_fail_at,stub_spi_resets,stub_sent;
void Perf_DelayCycles(uint32_t n) {
    (void)n;++stub_delay_calls;
    if(stub_fail_at && stub_delay_calls==stub_fail_at) { stub_a.IDR=stub_b.IDR=0; }
}
void Perf_DelayUs(uint32_t n) { (void)n; }
void Delay_ms(uint32_t n) { (void)n; }
/* nRF SPI mode-0 model: register commands, W1C status, three-packet RX FIFO.
 * SPI edges are driven by the real software SPI code, not replaced at byte level. */
static uint8_t regs[32][5],rx_fifo[3][32],rx_pipe[3],rx_count,tx_payload[32];
static uint8_t csn=1,ce,mosi,bits,in_byte,out_byte,miso,command;
static unsigned spi_bytes,rx_flushes,tx_flushes;
static uint8_t radio_missing;
static uint8_t radio_status(void) { return radio_missing?255:(uint8_t)((regs[7][0]&0x70)|(rx_count?rx_pipe[0]<<1:14)); }
static uint8_t response(void) {
    if(radio_missing)return 255;
    if(spi_bytes==0)return radio_status();
    if(command<32) {
        if(command==7)return radio_status();
        if(command==0x17)return rx_count?0:1;
        return regs[command][(spi_bytes-1)%5];
    }
    if(command==0x61 && rx_count && spi_bytes<=32)return rx_fifo[0][spi_bytes-1];
    return radio_status();
}
static void consume_byte(uint8_t b) {
    if(spi_bytes==0) {
        command=b;
        if(b==0xe1)++tx_flushes;
        if(b==0xe2) { ++rx_flushes;rx_count=0; }
    } else if((command&0xe0)==0x20) {
        uint8_t reg=command&31;
        if(reg==7)regs[7][0]&=(uint8_t)~(b&0x70);
        else regs[reg][(spi_bytes-1)%5]=b;
    } else if(command==0xa0 && spi_bytes<=32)tx_payload[spi_bytes-1]=b;
    ++spi_bytes;
}
void GPIO_WriteBit(GPIO_TypeDef *port,uint16_t pin,BitAction value) {
    (void)port;
    if(pin==GPIO_Pin_7)ce=(uint8_t)value;
    if(pin==GPIO_Pin_4)mosi=(uint8_t)value;
    if(pin==GPIO_Pin_6) {
        if(csn && !value) { spi_bytes=bits=in_byte=0;command=255;out_byte=response(); }
        if(!csn && value && command==0x61 && spi_bytes==33 && rx_count) {
            --rx_count;memmove(rx_fifo,rx_fifo+1,rx_count*32);memmove(rx_pipe,rx_pipe+1,rx_count);
        }
        csn=(uint8_t)value;
    }
    if(pin==GPIO_Pin_5 && value && !csn) {
        miso=(out_byte&128)!=0;out_byte<<=1;in_byte=(uint8_t)((in_byte<<1)|mosi);
        if(++bits==8) { consume_byte(in_byte);bits=in_byte=0;out_byte=response(); }
    }
}
uint8_t GPIO_ReadInputDataBit(GPIO_TypeDef *p,uint16_t pin) { (void)p;(void)pin;return miso; }

#define fputc driver_fputc
#include "Serial.c"
#undef fputc
#include "NRF24L01.c"
static uint32_t bus_cycles;
static uint32_t test_clock(void) {
    Perf_DelayCycles(1);
    return bus_cycles++;
}
#define I2C_CYCLES test_clock
#include "MyI2C.c"
#undef I2C_CYCLES
#define BusFault BusFault2
#include "MyI2C2.c"
#undef BusFault
#include "MySPI.c"
#include "MySPI.h"
#include "MyI2C.h"
#include "vl53l1_platform.c"
/* Additional SensorHub test boundary: full burst, each partial-byte failure and
 * stop failure. The SPI driver itself remains separately tested above/below. */
static uint8_t flow_script,flow_bytes[14],flow_script_fault;
static unsigned flow_byte,flow_fail_byte;
static void sensor_spi_start(void) { flow_byte=0;flow_script_fault=0;MySPI_Start(); }
static uint8_t sensor_spi_swap(uint8_t b) {
    if(!flow_script)return MySPI_SwapByte(b);
    if(flow_byte==flow_fail_byte)flow_script_fault=1;
    unsigned i=flow_byte++;
    return flow_script_fault?255:i==0?0:flow_bytes[i-1];
}
static void sensor_spi_stop(void) {
    MySPI_Stop();if(flow_script&&flow_fail_byte==15)flow_script_fault=1;
}
static uint8_t sensor_spi_fault(void) { return (uint8_t)(MySPI_GetFault()||flow_script_fault); }
/* I2C-byte boundary model for QMI shadow locking. Bus transaction logic stays
 * authoritative; earlier tests exercise the physical bit-bang separately. */
static uint8_t qmi_script,qmi_locked,qmi_fault,qmi_reg,qmi_value=1,qmi_fail_reg=255;
static unsigned qmi_sent,qmi_byte,qmi_fail_byte,qmi_releases;
static void hub_i2c_clear(void){if(qmi_script){qmi_fault=0;qmi_sent=qmi_byte=0;}else MyI2C_ClearError();}
static uint8_t hub_i2c_error(void){return qmi_script?qmi_fault:MyI2C_GetError();}
static void hub_i2c_start(void){if(!qmi_script)MyI2C_Start();}
static void hub_i2c_stop(void){if(!qmi_script)MyI2C_Stop();}
static void hub_i2c_send(uint8_t b){if(qmi_script){if(qmi_sent++==1)qmi_reg=b;}else MyI2C_SendByte(b);}
static uint8_t hub_i2c_ack(void){return qmi_script?0:MyI2C_ReceiveAck();}
static void hub_i2c_send_ack(uint8_t b){if(!qmi_script)MyI2C_SendAck(b);}
static uint8_t hub_i2c_read(void){
    if(!qmi_script)return MyI2C_ReceiveByte();
    unsigned i=qmi_byte++;
    if(qmi_reg==0x2d)qmi_locked=1; // locking may happen before the host detects an error
    if(qmi_reg==0x35)assert(qmi_locked);
    if(qmi_reg==0x40||(qmi_reg==0x35&&i==11)){qmi_locked=0;++qmi_releases;}
    if(qmi_reg==qmi_fail_reg&&i==qmi_fail_byte)qmi_fault=1;
    return qmi_reg==0x2d?3:qmi_value;
}
/* Only unrelated sensor API calls are substituted. SensorBus uses real I2C. */
#include "VL53L1X_api.h"
#include "PAA3905.h"
#include "SPA06.h"
#define VL53L1X_GetSensorId(...) 1
#define VL53L1X_SensorInit(...) 1
#define VL53L1X_GetDistanceMode(...) 1
#define VL53L1X_GetTimingBudgetInMs(...) 1
#define VL53L1X_GetInterMeasurementInMs(...) 1
#define VL53L1X_StopRanging(...) 1
#define VL53L1X_SetDistanceMode(...) 1
#define VL53L1X_SetTimingBudgetInMs(...) 1
#define VL53L1X_SetInterMeasurementInMs(...) 1
#define VL53L1X_ClearInterrupt(...) 1
#define VL53L1X_StartRanging(...) 1
#define VL53L1X_CheckForDataReady(...) 1
#define VL53L1X_GetResult(...) 1
#define PAA3905_GetID(...) 0
#define SPA06_GetData(...) ((void)0)
#define SPA06_InitChecked(...) 0
#define SPA06_GetDataChecked(...) 0
#define PAA3905_IsReady(...) 0
#define PAA3905_ProbeFault(...) 0
#define PAA3905_InitFault(...) 0
#define PAA3905_Init(...) ((void)0)
#define MySPI_Start sensor_spi_start
#define MySPI_SwapByte sensor_spi_swap
#define MySPI_Stop sensor_spi_stop
#define MySPI_GetFault sensor_spi_fault
#define MyI2C_ClearError hub_i2c_clear
#define MyI2C_GetError hub_i2c_error
#define MyI2C_Start hub_i2c_start
#define MyI2C_Stop hub_i2c_stop
#define MyI2C_SendByte hub_i2c_send
#define MyI2C_ReceiveAck hub_i2c_ack
#define MyI2C_SendAck hub_i2c_send_ack
#define MyI2C_ReceiveByte hub_i2c_read
#include "SensorHub.c"
#undef MySPI_Start
#undef MySPI_SwapByte
#undef MySPI_Stop
#undef MySPI_GetFault
#undef MyI2C_ClearError
#undef MyI2C_GetError
#undef MyI2C_Start
#undef MyI2C_Stop
#undef MyI2C_SendByte
#undef MyI2C_ReceiveAck
#undef MyI2C_SendAck
#undef MyI2C_ReceiveByte

static void receive(uint8_t b) { stub_usart.DR=b;stub_usart.SR=USART_SR_RXNE;USART1_IRQHandler(); }
static void serial_test(void) {
    uint8_t data[255],b;unsigned i;
    for(i=0;i<255;++i)data[i]=(uint8_t)i;
    Serial_Init(115200);stub_mask=1;Serial_ChangeMode(2);assert(stub_mask==1);stub_mask=0;
    for(i=0;i<260;++i)receive((uint8_t)i);
    assert(Serial_RxDropped==5);
    for(i=0;i<255;++i) { assert(Serial_ReadRaw(&b));assert(b==(uint8_t)i); }
    assert(!Serial_ReadRaw(&b));receive(42);assert(Serial_ReadRaw(&b)&&b==42);
    stub_usart.SR=USART_SR_ORE|USART_SR_RXNE;USART1_IRQHandler();assert(Serial_Errors==1&&!Serial_ReadRaw(&b));
    assert(!Serial_TryWrite(NULL,1)&&!Serial_TryWrite(data,0));
    assert(Serial_TryWrite(data,250));assert(stub_dma.CNDTR==250&&stub_dma_enabled);
    assert(!Serial_TryWrite(data,6));assert(stub_mask==0);
    assert(Serial_TryWrite(data,5));stub_dma_flags=DMA1_IT_TC4;DMA1_Channel4_IRQHandler();
    assert(stub_dma.CNDTR==5&&TxTail==250);
    stub_mask=1;assert(Serial_TryWrite(data,10));assert(stub_mask==1);stub_mask=0;
    stub_dma_flags=DMA1_IT_TC4;DMA1_Channel4_IRQHandler();assert(stub_dma.CNDTR==1&&TxTail==255);
    stub_dma_flags=DMA1_IT_TC4;DMA1_Channel4_IRQHandler();assert(stub_dma.CNDTR==9&&TxTail==0);
    assert(TxRing[255]==data[0]&&!memcmp(TxRing,data+1,9));
    stub_dma_flags=DMA1_IT_TE4|DMA1_IT_TC4;DMA1_Channel4_IRQHandler();
    assert(Serial_TxErrors==1&&!TxCount&&TxTail==TxHead&&!stub_dma_enabled);
    assert(Serial_TryWrite(data,32));stub_dma_flags=DMA1_IT_TC4;DMA1_Channel4_IRQHandler();assert(!TxCount);
    Serial_ChangeMode(0);receive('[');for(i=0;i<120;++i)receive('x');receive(']');assert(!Serial_RxFlag);
    receive('[');receive('a');receive(']');assert(Serial_RxFlag&&!strcmp(Serial_RxPacket,"a"));
    Serial_ChangeMode(1);for(i=0;i<120;++i)receive('x');receive('\r');receive('\n');assert(!Serial_RxFlag);
    receive('b');receive('\r');receive('\n');assert(Serial_RxFlag&&!strcmp(Serial_RxPacket,"b"));
    { char long_string[601];memset(long_string,'x',600);long_string[600]=0;Serial_SendString(long_string);assert(stub_sent==600); }
}
static void radio_test(void) {
    unsigned i,old_flush;
    NRF24L01_Init();assert(regs[0][0]==0x0f&&ce&&regs[2][0]==3&&regs[0x11][0]==32&&regs[0x12][0]==32);
    assert(regs[5][0]==G9_RF_CH && regs[6][0]==0x0f);
    assert(!memcmp(regs[0xa],NRF24L01_RxAddress,5)&&!memcmp(regs[0xb],NRF24L01_PcAddress,5));
    rx_count=3;rx_pipe[0]=0;rx_pipe[1]=1;rx_pipe[2]=0;
    for(i=0;i<3;++i)memset(rx_fifo[i],(int)(i+1),32);
    old_flush=rx_flushes;
    for(i=0;i<3;++i) { assert(NRF24L01_Receive()==1);assert(NRF24L01_RxPacket[0]==i+1);assert(NRF24L01_RxPipe==(i==1)); }
    assert(!NRF24L01_Receive()&&rx_flushes==old_flush);
    memcpy(NRF24L01_TxAddress,NRF24L01_PcAddress,5);memset(NRF24L01_TxPacket,0xa5,32);
    NRF24L01_TxPacket[0]=31;
    assert(NRF24L01_SendStart(0xfffffffeU)&&NRF24L01_IsBusy());assert(!NRF24L01_SendStart(0)&&!NRF24L01_Receive());
    assert(regs[4][0]==1);
    assert(!memcmp(tx_payload,NRF24L01_TxPacket,32)&&!memcmp(regs[0xa],NRF24L01_PcAddress,5));
    assert(!NRF24L01_SendPoll(1));assert(NRF24L01_SendPoll(2)==4);
    assert(!NRF24L01_IsBusy()&&ce&&regs[0][0]==0x0f&&!memcmp(regs[0xa],NRF24L01_RxAddress,5));
    NRF24L01_TxPacket[0]=0x12;
    for(i=1;i<=3;++i) {
        assert(NRF24L01_SendStart(10));assert(regs[4][0]==5);regs[7][0]=(uint8_t)(i==1?0x20:i==2?0x10:0x30);
        assert(NRF24L01_SendPoll(11)==i);assert(!NRF24L01_IsBusy()&&rx_flushes==old_flush);
    }
    assert(NRF24L01_SendStart(20));NRF24L01_Init();assert(!NRF24L01_IsBusy());
    assert(NRF24L01_SendStart(21));radio_missing=1;assert(NRF24L01_SendPoll(22)==3);radio_missing=0;
    assert(NRF24L01_SendStart(23));regs[7][0]=0x20;assert(NRF24L01_SendPoll(24)==1);
    regs[0][0]=0;assert(NRF24L01_Receive()==3);assert(regs[0][0]==0x0f&&ce);
}
static void bus_setup(unsigned fail) {
    stub_a.IDR=GPIO_Pin_11;stub_b.IDR=GPIO_Pin_10;
    stub_delay_calls=0;stub_fail_at=fail;
}
static void bus_test(void) {
    uint8_t bytes[12];unsigned i,faults=0;uint32_t old;
    bus_setup(0);bus_cycles=0xffffffd0U;
    MyI2C_ClearError();MyI2C_Start();
    uint32_t start=bus_cycles;
    assert(MyI2C_ReceiveByte()==0 && bus_cycles-start>=8U*180U);
    stub_a.IDR|=GPIO_Pin_12;assert(MyI2C_ReceiveByte()==255);MyI2C_Stop();
    bus_setup(0);assert(SensorBus_Read(0xd6,0x35,bytes,12));assert(VL53L1_ReadMulti(0x52,0x100,bytes,12)==0);
    for(i=1;i<=125;++i) {
        bus_setup(1+(i-1)*181);old=Sensors.bus_errors;
        uint8_t good=SensorBus_Read(0xd6,0x35,bytes,12);
        if(MyI2C_GetError()) { ++faults;assert(!good&&Sensors.bus_errors==old+1); }
        bus_setup(i);int good2=VL53L1_ReadMulti(0x52,0x100,bytes,12);
        if(MyI2C2_GetError()) { ++faults;assert(good2==-1); }
    }
    assert(faults>200); /* includes address ACK, repeated START and data-phase faults */
    bus_setup(0);stub_a.IDR|=GPIO_Pin_12;assert(!SensorBus_Write(0xd6,1,2));
    stub_b.IDR|=GPIO_Pin_11;assert(VL53L1_WriteMulti(0x52,1,bytes,2)==-1);
    bus_setup(0);assert(SensorBus_Write(0xd6,1,2));assert(VL53L1_WriteMulti(0x52,1,bytes,2)==0);
    assert(!SensorBus_Read(0xd6,1,NULL,12));assert(VL53L1_ReadMulti(0x52,1,bytes,257)==-1);
    /* A clock failure on a read must not publish a fresh sample. */
    Sensors.imu_ms=100;Sensors.imu_ready=1;bus_setup(60);assert(!SensorHub_Imu(200));assert(Sensors.imu_ms==100);
    bus_setup(1);MyI2C_ClearError();MyI2C_Start();MyI2C_ReceiveByte();MyI2C_Stop();assert(stub_a.BSRR==(GPIO_Pin_11|GPIO_Pin_12));
    bus_setup(1);MyI2C2_ClearError();MyI2C2_Start();MyI2C2_ReceiveByte();MyI2C2_Stop();assert(stub_b.BSRR==(GPIO_Pin_10|GPIO_Pin_11));
}
static void spi_test(void) {
    unsigned i;uint32_t old;
    const uint32_t bad[]={0,SPI_SR_TXE,SPI_SR_TXE|SPI_SR_MODF,SPI_SR_TXE|SPI_SR_OVR};
    MySPI_Init();
    for(i=0;i<4;++i) {
        MySPI_Start();stub_spi.SR=bad[i];old=stub_spi_resets;
        assert(MySPI_SwapByte(0xa5)==255&&MySPI_GetFault());MySPI_Stop();
        assert(stub_spi_resets==old+1&&MySPI_GetFault()&&stub_b.BSRR==GPIO_Pin_12);
        MySPI_Start();stub_spi.SR=SPI_SR_TXE|SPI_SR_RXNE;
        assert(MySPI_SwapByte(0x42)==0x42&&!MySPI_GetFault());MySPI_Stop();
    }
    MySPI_Start();stub_spi.SR=SPI_SR_BSY;old=stub_spi_resets;MySPI_Stop();assert(MySPI_GetFault()&&stub_spi_resets==old+1);
    Sensors.flow_ms=100;Sensors.flow_ready=1;stub_spi.SR=0;assert(!SensorHub_Flow(200)&&Sensors.flow_ms==100);
}
static void flow_recovery_test(void) {
    flow_script=1;memset(flow_bytes,0,sizeof(flow_bytes));flow_bytes[0]=0x80;flow_bytes[1]=0x3f;
    flow_bytes[2]=8;flow_bytes[4]=0xfc;flow_bytes[5]=0xff;flow_bytes[7]=100;flow_bytes[13]=50;
    for(unsigned failure=0;failure<=15;++failure) {
        FlowBoundaryKnown=0;Sensors.flow_ready=1;Sensors.flow_ms=123;Sensors.flow_resyncs=0;
        flow_fail_byte=99;stub_spi.SR=SPI_SR_TXE|SPI_SR_RXNE;
        assert(!SensorHub_Flow(1000)&&Sensors.flow_ms==123&&Sensors.flow_resyncs==1);
        assert(SensorHub_Flow(1008)&&Sensors.flow_interval_ms==8&&Sensors.dx==8&&Sensors.dy==-4);
        flow_fail_byte=failure;uint32_t errors=Sensors.bus_errors;
        assert(!SensorHub_Flow(1016)&&Sensors.bus_errors==errors+1&&Sensors.flow_ms==1008);
        flow_fail_byte=99;
        assert(!SensorHub_Flow(1024)&&Sensors.flow_ms==1008&&Sensors.flow_resyncs==2);
        assert(SensorHub_Flow(1032)&&Sensors.flow_interval_ms==8); // not 24 ms since last publication!
        assert(SensorHub_Flow(1072)&&Sensors.flow_interval_ms==40); // known uninterrupted accumulation
        assert(!SensorHub_Flow(1130)&&Sensors.flow_ms==1072); // excessive interval drains/resynchronizes
        assert(SensorHub_Flow(1138)&&Sensors.flow_interval_ms==8);
    }
    FlowBoundaryKnown=0;Sensors.sample_seen=0;assert(!SensorHub_Flow(0xfffffff8UL));assert(!Sensors.sample_seen);
    assert(SensorHub_Flow(0)&&Sensors.flow_interval_ms==8);assert(Sensors.sample_seen==4);
    assert(!SensorHub_Flow(0));assert(SensorHub_Flow(8)&&Sensors.flow_interval_ms==8);
    Sensors.flow_ready=0;assert(!SensorHub_Flow(16));Sensors.flow_ready=1;
    assert(!SensorHub_Flow(24));assert(SensorHub_Flow(32));flow_script=0;
}
static void imu_recovery_test(void) {
    qmi_script=1;Sensors.imu_ready=1;
    for(unsigned failure=0;failure<13;++failure){
        qmi_locked=ImuReleasePending=0;qmi_fail_reg=255;qmi_value=1;
        assert(SensorHub_Imu(100)&&Sensors.ax==257&&!qmi_locked);assert(Sensors.sample_seen&1U);
        qmi_value=2;qmi_fail_reg=failure?0x35:0x2d;qmi_fail_byte=failure?failure-1:0;
        uint32_t misses=Sensors.imu_misses;
        assert(!SensorHub_Imu(102)&&ImuReleasePending&&Sensors.imu_ms==100&&Sensors.ax==257);
        assert(Sensors.imu_misses==misses+1);
        qmi_fail_reg=0x40;qmi_fail_byte=0;
        assert(!SensorHub_Imu(104)&&ImuReleasePending&&Sensors.imu_ms==100);
        qmi_fail_reg=255;unsigned released=qmi_releases;
        assert(!SensorHub_Imu(106)&&!ImuReleasePending&&qmi_releases==released+1&&Sensors.imu_ms==100);
        qmi_value=3;assert(SensorHub_Imu(108)&&Sensors.ax==771&&Sensors.imu_ms==108&&!qmi_locked);
    }
    qmi_script=0;
}
int main(void) { serial_test();radio_test();bus_test();spi_test();flow_recovery_test();imu_recovery_test();puts("actual serial/radio/I2C/SPI drivers and sensor recovery: passed");return 0; }
