#ifndef G9_SENSOR_HUB_H
#define G9_SENSOR_HUB_H
#include <stdint.h>
typedef struct {
    int16_t ax,ay,az,gx,gy,gz,mx,my,mz,dx,dy;
    uint8_t quality,observation,motion,range_status;
    uint32_t shutter,imu_ms,mag_ms,baro_ms,range_ms,flow_ms;
    float pressure,temperature,range_m;
    uint32_t bus_errors,imu_misses,range_invalid;
    uint8_t imu_ready,range_ready,flow_ready,baro_ready,mag_ready;
    uint8_t sample_seen; /* bits: IMU, range, flow, barometer, magnetic; zero timestamp is valid */
    uint8_t range_boot,flow_boot; /* Group 50 startup diagnostics, independent of live samples */
    uint16_t flow_interval_ms; /* interval between two complete burst boundaries */
    uint32_t flow_resyncs;
} SensorHub_t;
extern SensorHub_t Sensors;
void SensorHub_Init(void);
uint8_t SensorHub_Imu(uint32_t now);
uint8_t SensorHub_Baro(uint32_t now);
uint8_t SensorHub_Mag(uint32_t now);
/* Only the foreground owns the independent VL53 bus. The ISR commits results. */
enum { RangeNone, RangeOk, RangeInvalid, RangeFault };
uint8_t SensorHub_Range(uint32_t now, uint16_t *mm, uint8_t *status, uint16_t *sigma_q2);
uint8_t SensorHub_Flow(uint32_t now);
uint8_t SensorBus_Read(uint8_t address,uint8_t reg,uint8_t *data,uint8_t length);
uint8_t SensorBus_Write(uint8_t address,uint8_t reg,uint8_t value);
uint8_t SensorBus_Configure(uint8_t address,uint8_t reg,uint8_t value,uint8_t mask);
#endif
