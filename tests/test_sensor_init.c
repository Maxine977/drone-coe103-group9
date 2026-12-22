/* Authoritative SensorHub, SPA06 and PAA3905 startup using a register model.
 * Tests failed transactions/readback, not real silicon settling or bus timing. */
#include <assert.h>
#include <stdio.h>
#include "stm32f10x.h"
#include "MyI2C.h"
#include "MySPI.h"
#include "VL53L1X_api.h"
static uint8_t chip[3][256],optical[128][128],bank,spi_address,spi_write,spi_step,spi_fault;
static unsigned transactions,fail_transaction,failed_chip,spi_transactions,fail_spi,wait_ms,spi_corrupt;
static unsigned step,index_,device;static uint8_t address,reg,bus_fault,corrupt_reg=255,corrupt_device;
static uint8_t timeout_qmi,timeout_baro,timeout_mag;
static uint8_t range_failure,range_mode=2;
static unsigned range_probes,range_late,range_started,flow_probes,flow_late;
static uint8_t reading;
void MyI2C_Init(void){}
void MyI2C2_Init(void){}
void MyI2C_ClearError(void){++transactions;step=index_=bus_fault=reading=0;}
uint8_t MyI2C_GetError(void){return bus_fault;}
void MyI2C_Start(void){if(step==2)reading=1;}
void MyI2C_Stop(void){}
void MyI2C_SendByte(uint8_t b){
    if(step==0){address=b;device=b==0xd6?0:b==0xec?1:2;}
    else if(step==1)reg=b;
    if(step==2&&!reading){
        if(reg!=corrupt_reg||device!=corrupt_device)chip[device][reg]=b;
        if(device==0&&reg==0x0a)chip[0][0x2d]=(b==0x12&&!timeout_qmi)?0x80:0;
    }
    ++step;
}
uint8_t MyI2C_ReceiveAck(void){
    if(transactions==fail_transaction){failed_chip=device;bus_fault=1;return 1;}return 0;
}
void MyI2C_SendAck(uint8_t b){(void)b;}
uint8_t MyI2C_ReceiveByte(void){
    uint8_t r=(uint8_t)(reg+index_++);
    if(device==1&&r==8)return (uint8_t)((chip[1][8]&15)|(timeout_baro?0:0xc0));
    if(device==2&&r==9&&timeout_mag)return 0;
    return chip[device][r];
}
uint8_t MyI2C_ReadReg(uint8_t a,uint8_t r){return chip[a==0xd6?0:a==0xec?1:2][r];}
void MySPI_Init(void){}
void MySPI_Start(void){++spi_transactions;spi_step=0;spi_fault=(spi_transactions==fail_spi);}
void MySPI_Stop(void){}
uint8_t MySPI_GetFault(void){return spi_fault;}
uint8_t MySPI_SwapByte(uint8_t b){
    if(spi_step++==0){spi_address=b&127;spi_write=b>>7;return 0;}
    if(!spi_write && bank==0 && spi_address==0 && ++flow_probes<=flow_late)return 255;
    if(spi_fault)return 255;
    if(spi_write){if(spi_address==0x7f)bank=b;else if(!spi_corrupt||spi_address!=0x5b)optical[bank][spi_address]=b;return 0;}
    return optical[bank][spi_address];
}
void Delay_ms(uint32_t n){wait_ms+=n;}
void Perf_DelayUs(uint32_t n){(void)n;}
void Perf_DelayCycles(uint32_t n){(void)n;}
#define VL53L1X_GetSensorId(a,p) (*(p)=++range_probes<=range_late?0xffff:0xeacc,0)
#define VL53L1X_SensorInit(...) (++range_started,range_failure)
#define VL53L1X_GetDistanceMode(a,p) (*(p)=range_mode,0)
#define VL53L1X_GetTimingBudgetInMs(a,p) (*(p)=33,0)
#define VL53L1X_GetInterMeasurementInMs(a,p) (*(p)=40,0)
#define VL53L1X_StopRanging(...) 0
#define VL53L1X_SetDistanceMode(...) 0
#define VL53L1X_SetTimingBudgetInMs(...) 0
#define VL53L1X_SetInterMeasurementInMs(...) 0
#define VL53L1X_ClearInterrupt(...) 0
#define VL53L1X_StartRanging(...) 0
#define VL53L1X_CheckForDataReady(...) 1
#define VL53L1X_GetResult(...) 1
#include "SensorHub.c"
#include "SPA06.c"
#include "PAA3905.c"
static void reset_model(void){
    memset(chip,0,sizeof(chip));memset(optical,0,sizeof(optical));
    chip[0][0]=5;chip[1][13]=0x11;chip[2][0]=0x90;chip[2][9]=0x18;
    /* c0=50 => 25 C, c00=101325 Pa; all other coefficients zero. */
    chip[1][16]=3;chip[1][17]=0x20;chip[1][19]=0x18;chip[1][20]=0xbc;chip[1][21]=0xd0;
    optical[0][0]=0xa2;optical[0][0x5f]=0x5d;
    transactions=fail_transaction=spi_transactions=fail_spi=wait_ms=spi_corrupt=0;
    range_probes=range_late=range_started=flow_probes=flow_late=0;
    corrupt_reg=255;timeout_qmi=timeout_baro=timeout_mag=bank=0;
}
int main(void){
    reset_model();PAA3905_Init();SensorHub_Init();
    assert(Sensors.imu_ready&&Sensors.baro_ready&&Sensors.mag_ready&&Sensors.flow_ready);
    assert(Sensors.sample_seen==0);
    assert(wait_ms>=41 && !PAA3905_InitFault() && !Sensors.range_boot && !Sensors.flow_boot);
    assert(Sensors.range_ready && range_probes==1 && range_started==1);
    assert(chip[0][3]==0x33&&chip[0][4]==0x73&&chip[0][6]==0x77&&chip[0][8]==0x83);
    unsigned total=transactions,spi_total=spi_transactions;
    float p=7,t=8;assert(SPA06_GetDataChecked(&p,&t)&&p==101325&&t==25);
    fail_transaction=transactions+1;p=7;t=8;assert(!SPA06_GetDataChecked(&p,&t)&&p==7&&t==8);
    for(unsigned i=1;i<=total;++i){
        reset_model();PAA3905_Init();fail_transaction=i;SensorHub_Init();
        assert(Sensors.sample_seen==0);
        assert(failed_chip==0?!Sensors.imu_ready:failed_chip==1?!Sensors.baro_ready:!Sensors.mag_ready);
    }
    reset_model();fail_spi=1;PAA3905_Init();SensorHub_Init();
    assert(Sensors.flow_ready&&Sensors.flow_boot==1&&!PAA3905_InitFault());
    for(unsigned i=2;i<=spi_total;++i){reset_model();fail_spi=i;PAA3905_Init();assert(!PAA3905_IsReady());}
    reset_model();spi_corrupt=1;PAA3905_Init();assert(!PAA3905_IsReady()&&PAA3905_InitFault()==5);
    reset_model();optical[0][0]=0;PAA3905_Init();assert(!PAA3905_IsReady()&&PAA3905_InitFault()==2);
    reset_model();optical[0][0x5f]=0;PAA3905_Init();assert(!PAA3905_IsReady()&&PAA3905_InitFault()==4);
    const uint8_t qmi_regs[]={2,3,4,6,8,9,11};
    for(unsigned i=0;i<sizeof(qmi_regs);++i){reset_model();corrupt_device=0;corrupt_reg=qmi_regs[i];SensorHub_Init();assert(!Sensors.imu_ready);}
    const uint8_t baro_regs[]={6,7,8,9};
    for(unsigned i=0;i<sizeof(baro_regs);++i){reset_model();corrupt_device=1;corrupt_reg=baro_regs[i];SensorHub_Init();assert(!Sensors.baro_ready);}
    reset_model();corrupt_device=2;corrupt_reg=11;SensorHub_Init();assert(!Sensors.mag_ready);
    reset_model();timeout_qmi=1;SensorHub_Init();assert(!Sensors.imu_ready&&wait_ms==50);
    reset_model();timeout_baro=1;SensorHub_Init();assert(!Sensors.baro_ready&&wait_ms==50);
    reset_model();timeout_mag=1;SensorHub_Init();assert(!Sensors.mag_ready&&wait_ms==50);
    reset_model();memset(chip[1]+16,0,21);SensorHub_Init();assert(!Sensors.baro_ready);
    reset_model();memset(chip[1]+16,255,21);SensorHub_Init();assert(!Sensors.baro_ready);
    reset_model();SensorHub_Init();assert(Sensors.baro_ready);chip[1][13]=0;SensorHub_Init();
    assert(!Sensors.baro_ready&&!SPA06_GetDataChecked(&p,&t)); // old calibration cannot survive failed re-init
    reset_model();range_failure=1;SensorHub_Init();assert(!Sensors.range_ready&&Sensors.range_boot==2);range_failure=0;
    reset_model();range_mode=1;SensorHub_Init();assert(!Sensors.range_ready&&Sensors.range_boot==3);range_mode=2;
    for(unsigned f=0;f<=6;++f)for(unsigned r=0;r<=4;++r){
        reset_model();flow_late=f;range_late=r;PAA3905_Init();SensorHub_Init();
        assert(Sensors.flow_ready==(f<6)&&Sensors.range_ready==(r<4)&&Sensors.sample_seen==0);
        assert(Sensors.flow_boot==(f?2:0)&&Sensors.range_boot==(r?1:0));
        assert(PAA3905_InitFault()==(f==6?2:0));
        assert(spi_transactions==(f==6?6:spi_total+f));
        assert(range_probes==(r==4?4:r+1)&&range_started==(r<4));
        assert(wait_ms<=361&&Sensors.imu_ready&&Sensors.mag_ready&&Sensors.baro_ready);
        if(!f&&!r)assert(wait_ms==41);
    }
    /* Never repeat the reset/configuration after a readback error. */
    reset_model();spi_corrupt=1;PAA3905_Init();SensorHub_Init();
    assert(!Sensors.flow_ready&&PAA3905_InitFault()==5&&spi_transactions==spi_total);
    printf("PASS sensor startup: %u I2C and %u SPI failure sites, readbacks, calibration and timeouts\n",total,spi_total);return 0;
}
