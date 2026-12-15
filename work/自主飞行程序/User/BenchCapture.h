#ifndef G9_BENCH_CAPTURE_H
#define G9_BENCH_CAPTURE_H
/* Compile-time, motors-disabled, wired UART research image. Not an RF protocol. */
#include "SensorHub.h"
#include "Serial.h"
#include <string.h>
#define CAPTURE_PACKET_SIZE 96U
typedef struct { SensorHub_t sensors;uint32_t now,sequence,dropped; } CaptureSample;
static volatile CaptureSample CaptureQueue[8];
static volatile uint8_t CaptureHead,CaptureTail;
static uint32_t CaptureSequence,CaptureDropped;
static void capture_u16(uint8_t *p,uint16_t v) { p[0]=(uint8_t)v;p[1]=(uint8_t)(v>>8); }
static void capture_u32(uint8_t *p,uint32_t v) { for(unsigned i=0;i<4;++i)p[i]=(uint8_t)(v>>(8*i)); }
static void Capture_Push(uint32_t now) {
    uint8_t next=(uint8_t)((CaptureHead+1U)&7U);uint32_t sequence=CaptureSequence++;
    if(next==CaptureTail) { ++CaptureDropped;return; }
    CaptureQueue[CaptureHead].sensors=Sensors;CaptureQueue[CaptureHead].now=now;
    CaptureQueue[CaptureHead].sequence=sequence;CaptureQueue[CaptureHead].dropped=CaptureDropped;
    CaptureHead=next;
}
static void Capture_Pack(const CaptureSample *s,uint8_t p[CAPTURE_PACKET_SIZE]) {
    const SensorHub_t *v=&s->sensors;uint16_t crc=0xffff;
    memcpy(p,"G9CP",4);p[4]=2;p[5]=(uint8_t)(1U|(v->imu_ready?2U:0U)|(v->range_ready?4U:0U)|(v->flow_ready?8U:0U));capture_u16(p+6,CAPTURE_PACKET_SIZE);
    capture_u32(p+8,s->sequence);capture_u32(p+12,s->now);capture_u32(p+16,v->imu_ms);
    capture_u32(p+20,v->flow_ms);capture_u32(p+24,v->range_ms);capture_u32(p+28,v->mag_ms);capture_u32(p+32,v->baro_ms);
    capture_u16(p+36,(uint16_t)v->ax);capture_u16(p+38,(uint16_t)v->ay);capture_u16(p+40,(uint16_t)v->az);
    capture_u16(p+42,(uint16_t)v->gx);capture_u16(p+44,(uint16_t)v->gy);capture_u16(p+46,(uint16_t)v->gz);
    capture_u16(p+48,(uint16_t)v->mx);capture_u16(p+50,(uint16_t)v->my);capture_u16(p+52,(uint16_t)v->mz);
    capture_u16(p+54,(uint16_t)v->dx);capture_u16(p+56,(uint16_t)v->dy);
    p[58]=v->quality;p[59]=v->motion;p[60]=v->observation;p[61]=v->range_status;
    /* STM32F103 and capture schema are little-endian IEEE754 f32. */
    memcpy(p+62,&v->range_m,4);memcpy(p+66,&v->pressure,4);
    capture_u32(p+70,v->shutter);capture_u32(p+74,s->dropped);
    capture_u16(p+78,(v->sample_seen&4U)?v->flow_interval_ms:0xffffU);
    p[80]=(uint8_t)((v->imu_ready?1U:0U)|(v->range_ready?2U:0U)|(v->flow_ready?4U:0U)|(v->baro_ready?8U:0U)|(v->mag_ready?16U:0U));
    p[81]=v->sample_seen;
    capture_u32(p+82,v->flow_resyncs);capture_u32(p+86,v->imu_misses);capture_u32(p+90,v->bus_errors);
    for(unsigned i=0;i<CAPTURE_PACKET_SIZE-2U;++i) { crc^=(uint16_t)p[i]<<8;for(unsigned j=0;j<8;++j)crc=(uint16_t)((crc&0x8000)?(crc<<1)^0x1021:crc<<1); }
    capture_u16(p+CAPTURE_PACKET_SIZE-2U,crc);
}
static void Capture_Foreground(void) {
    CaptureSample sample;uint8_t packet[CAPTURE_PACKET_SIZE];uint32_t mask;
    if(CaptureHead==CaptureTail)return;
    mask=__get_PRIMASK();__disable_irq();sample=CaptureQueue[CaptureTail];__set_PRIMASK(mask);
    Capture_Pack(&sample,packet); /* CRC outside the control interrupt. */
    if(Serial_TryWrite(packet,CAPTURE_PACKET_SIZE))CaptureTail=(uint8_t)((CaptureTail+1U)&7U);
}
#endif
