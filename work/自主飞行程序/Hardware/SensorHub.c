#include "stm32f10x.h"
#include "SensorHub.h"
#include "QMI8658_Reg.h"
#include "MyI2C.h"
#include "MyI2C2.h"
#include "MySPI.h"
#include "PAA3905.h"
#include "PAA3905_Reg.h"
#include "SPA06.h"
#include "VL53L1X_api.h"
#include "vl53l1_platform.h"
#include "Perf.h"
#include "Delay.h"
#include <string.h>
SensorHub_t Sensors;
static uint32_t FlowBoundaryMs;
static uint8_t FlowBoundaryKnown;
static uint8_t ImuReleasePending;
static uint8_t put(uint8_t b) { MyI2C_SendByte(b);return MyI2C_ReceiveAck()==0; }
uint8_t SensorBus_Write(uint8_t address,uint8_t reg,uint8_t value) {
    uint8_t ok;
    MyI2C_ClearError();MyI2C_Start();ok=put(address)&&put(reg)&&put(value);MyI2C_Stop();
    ok=ok && !MyI2C_GetError();
    if(!ok) ++Sensors.bus_errors;
    return ok;
}
uint8_t SensorBus_Read(uint8_t address,uint8_t reg,uint8_t *data,uint8_t length) {
    uint8_t i;
    if(!data||length==0||length>32) return 0;
    MyI2C_ClearError();MyI2C_Start();
    if(!put(address)||!put(reg)) goto failed;
    MyI2C_Start();if(!put(address|1U)) goto failed;
    for(i=0;i<length;++i) {
        data[i]=MyI2C_ReceiveByte();MyI2C_SendAck(i==length-1U?1U:0U);
        if(MyI2C_GetError()) goto failed;
    }
    MyI2C_Stop();if(MyI2C_GetError()) { ++Sensors.bus_errors;return 0; }return 1;
failed:
    MyI2C_Stop();++Sensors.bus_errors;return 0;
}
static int16_t signed_le(const uint8_t *p) { return (int16_t)((uint16_t)p[0]|((uint16_t)p[1]<<8)); }
uint8_t SensorBus_Configure(uint8_t address,uint8_t reg,uint8_t value,uint8_t mask) {
    uint8_t actual;
    if(!SensorBus_Write(address,reg,value)||!SensorBus_Read(address,reg,&actual,1))return 0;
    if((actual&mask)!=(value&mask)){++Sensors.bus_errors;return 0;}
    return 1;
}
static uint8_t status_wait(uint8_t address,uint8_t reg,uint8_t mask,uint8_t expected) {
    for(unsigned n=0;n<50;++n){uint8_t s;
        if(!SensorBus_Read(address,reg,&s,1))return 0;
        if((s&mask)==expected)return 1;
        Delay_ms(1);
    }
    return 0;
}
static void range_init(void);
void SensorHub_Init(void) {
    uint8_t id=0;
    MyI2C_Init();MyI2C2_Init();
    memset(&Sensors,0,sizeof(Sensors));
    FlowBoundaryKnown=0;FlowBoundaryMs=0;
    ImuReleasePending=0;
    /* QMI8658A rev D sections 11.2/11.3: lock coherent samples, release at GZ_H.
       Explicit little endian fixes ambiguity of the factory CTRL1=0x60 setting. */
    Sensors.imu_ready=SensorBus_Read(0xd6,0,&id,1)&&id==5 &&
        SensorBus_Configure(0xd6,0x08,0,0x83) && SensorBus_Configure(0xd6,0x02,0x40,0xff) &&
        SensorBus_Configure(0xd6,0x03,0x33,0xff) && SensorBus_Configure(0xd6,0x04,0x73,0xff) &&
        /* Matched bandwidth at the shared 896.8 Hz ODR. */
        SensorBus_Configure(0xd6,QMI8658_CTRL5,QMI8658_LPF_120HZ,0xff) && SensorBus_Configure(0xd6,0x09,0x80,0xff) &&
        SensorBus_Write(0xd6,0x0a,0) && status_wait(0xd6,0x2d,0x80,0) &&
        SensorBus_Configure(0xd6,0x0b,1,0xff) && SensorBus_Write(0xd6,0x0a,0x12) &&
        status_wait(0xd6,0x2d,0x80,0x80) && SensorBus_Write(0xd6,0x0a,0) &&
        status_wait(0xd6,0x2d,0x80,0) && SensorBus_Configure(0xd6,0x08,0x83,0x83);
    Sensors.baro_ready=SPA06_InitChecked();
    Sensors.mag_ready=SensorBus_Read(0xf8,0,&id,1)&&id==0x90 && status_wait(0xf8,0x09,0x18,0x18) &&
        SensorBus_Configure(0xf8,0x0a,0,0xfb) && SensorBus_Configure(0xf8,0x0b,0x40,0xff) &&
        SensorBus_Configure(0xf8,0x0a,1,0xfb);
    Sensors.flow_boot=PAA3905_ProbeFault();
    range_init();
    /* Both tail devices may power up late. Fault 2 means no product ID
       matched before reset. Never retry a partial configuration. */
    if(PAA3905_InitFault()==2) PAA3905_Init();
    Sensors.flow_ready=PAA3905_IsReady();
}
static void range_init(void) {
    uint16_t range_id=0;
    /* Probe only at boot, before TIM1 starts. No sensor writes until ID matches. */
    for(unsigned attempt=0;;++attempt) {
        if(VL53L1X_GetSensorId(0x52,&range_id)==0 && range_id==0xeaccU) break;
        Sensors.range_boot=1;
        if(attempt==3) return;
        Delay_ms(40);
    }
    /* Long range mode requires at least 33 ms (datasheet p11); 20 ms is short-only. */
    if(VL53L1X_SensorInit(0x52)==0) {
        uint16_t mode=0,budget=0,period=0;
        int status=VL53L1X_StopRanging(0x52);
        status|=VL53L1X_SetDistanceMode(0x52,2);
        status|=VL53L1X_SetTimingBudgetInMs(0x52,33);
        status|=VL53L1X_SetInterMeasurementInMs(0x52,40);
        status|=VL53L1X_GetDistanceMode(0x52,&mode);
        status|=VL53L1X_GetTimingBudgetInMs(0x52,&budget);
        status|=VL53L1X_GetInterMeasurementInMs(0x52,&period);
        status|=VL53L1X_ClearInterrupt(0x52);
        status|=VL53L1X_StartRanging(0x52);
        Sensors.range_ready=(status==0&&mode==2&&budget==33&&period>=39&&period<=41);
        if(!Sensors.range_ready) Sensors.range_boot=3;
    } else Sensors.range_boot=2;
}
uint8_t SensorHub_Imu(uint32_t now) {
    uint8_t s,d[12];
    if(!Sensors.imu_ready) { ++Sensors.imu_misses;return 0; }
    if(ImuReleasePending) {
        /* STATUSINT can lock even when the host read subsequently fails.
           QMI8658A rev D 11.2.3: reading GZ_H releases the shadow sample.
           Discard it, then wait for a new ready indication on a later tick. */
        if(SensorBus_Read(0xd6,0x40,&s,1))ImuReleasePending=0;
        ++Sensors.imu_misses;return 0;
    }
    if(!SensorBus_Read(0xd6,0x2d,&s,1)) { ImuReleasePending=1;++Sensors.imu_misses;return 0; }
    if(!(s&1U)) { ++Sensors.imu_misses;return 0; }
    if(!(s&2U)) Perf_DelayUs(6); // ODR=896.8 Hz, bounded locking delay
    if(!SensorBus_Read(0xd6,0x35,d,12)) { ImuReleasePending=1;++Sensors.imu_misses;return 0; }
    Sensors.ax=signed_le(d);Sensors.ay=signed_le(d+2);Sensors.az=signed_le(d+4);
    Sensors.gx=signed_le(d+6);Sensors.gy=signed_le(d+8);Sensors.gz=signed_le(d+10);
    Sensors.imu_ms=now;Sensors.sample_seen|=1U;return 1;
}
uint8_t SensorHub_Baro(uint32_t now) {
    uint8_t status;float pressure,temperature;
    if(!Sensors.baro_ready||!SensorBus_Read(0xec,0x08,&status,1)||(status&0x30)!=0x30) return 0;
    if(!SPA06_GetDataChecked(&pressure,&temperature))return 0;
    Sensors.pressure=pressure;Sensors.temperature=temperature;
    Sensors.baro_ms=now;Sensors.sample_seen|=8U;return 1;
}
uint8_t SensorHub_Mag(uint32_t now) {
    uint8_t status,d[6];
    if(!Sensors.mag_ready||!SensorBus_Read(0xf8,0x09,&status,1)||!(status&1U)||(status&2U)) return 0;
    if(!SensorBus_Read(0xf8,0x01,d,6)) return 0;
    Sensors.mx=signed_le(d);Sensors.my=signed_le(d+2);Sensors.mz=signed_le(d+4);
    Sensors.mag_ms=now;Sensors.sample_seen|=16U;return 1;
}
uint8_t SensorHub_Range(uint32_t now, uint16_t *mm, uint8_t *status, uint16_t *sigma_q2) {
    uint8_t ready=0;
    VL53L1X_Result_t result;
    (void)now;
    if(!Sensors.range_ready) return RangeNone;
    if(VL53L1X_CheckForDataReady(0x52,&ready)!=0) return RangeFault;
    if(!ready) return RangeNone;
    if(VL53L1X_GetResult(0x52,&result)!=0 || VL53L1X_ClearInterrupt(0x52)!=0) return RangeFault;
    *sigma_q2=result.SigmaQ2;
    *status=result.Status;
    *mm=result.Distance;
    return result.Status ? RangeInvalid : RangeOk;
}
uint8_t SensorHub_Flow(uint32_t now) {
    uint8_t d[14],i;
    uint32_t interval;
    if(!Sensors.flow_ready) { FlowBoundaryKnown=0;return 0; }
    MySPI_Start();Perf_DelayUs(1);MySPI_SwapByte(PAA3905_MOTION_BURST);Perf_DelayUs(2);
    for(i=0;i<14;++i) d[i]=MySPI_SwapByte(0xff);
    MySPI_Stop();Perf_DelayUs(1);
    if(MySPI_GetFault()) {
        /* A partial burst may already have frozen/consumed motion registers.
           PAA3905 v0.80 pp31,41,48: never infer its boundary from host success. */
        FlowBoundaryKnown=0;++Sensors.bus_errors;return 0;
    }
    interval=(uint32_t)(now-FlowBoundaryMs);FlowBoundaryMs=now;
    if(!FlowBoundaryKnown || interval<2U || interval>50U) {
        /* Drain one complete burst to establish a known accumulation boundary.
           No fresh observation/health timestamp is published for this drain. */
        FlowBoundaryKnown=1;++Sensors.flow_resyncs;return 0;
    }
    Sensors.motion=d[0];Sensors.observation=d[1];Sensors.dx=signed_le(d+2);Sensors.dy=signed_le(d+4);
    Sensors.quality=d[7];Sensors.shutter=((uint32_t)d[11]<<16)|((uint32_t)d[12]<<8)|d[13];
    Sensors.flow_interval_ms=(uint16_t)interval;Sensors.flow_ms=now;Sensors.sample_seen|=4U;return 1;
}
