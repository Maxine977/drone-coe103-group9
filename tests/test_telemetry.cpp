#include "Telemetry.h"
#include "Core/Protocol.hpp"
#include <string.h>
#include <stdio.h>
#include <stdlib.h>
#include <limits>
using namespace g9::wire;
int main(){
    Telemetry_t t;memset(&t,0,sizeof(t));
    t.now=1234;t.imu_ms=1200;t.attitude_ms=1201;t.flow_ms=1202;t.rate_ms=1203;t.velocity_ms=1204;t.mag_ms=1205;
    t.core.sample_ms=1206;t.run_state=2;t.fly_mode=1;t.core.mission_state=3;t.core.mission_reason=4;t.core.waypoint=5;t.core.completed=6;
    t.flags=0xabcd;t.battery=3.756f;t.rc_age=70000;t.core.flow_age_ms=80;t.core.range_age_ms=90;t.core.baro_age_ms=100;
    t.core.roll=.1f;t.core.pitch=-.2f;t.core.yaw=.3f;t.core.accel_weight=.75f;
    t.imu[0]=-32768;t.imu[1]=32767;t.imu[2]=2048;t.imu[3]=-10;t.imu[4]=20;t.imu[5]=-30;
    t.core.x=-1.234f;t.core.y=5.678f;t.core.height=.477f;t.core.vx=.123f;t.core.vy=-.456f;t.core.climb=.078f;t.core.position_variance=.0025f;
    t.core.target_x=2.345f;t.core.target_y=-6.789f;t.core.target_height=.9f;t.core.command_forward=.2f;t.core.command_right=-.1f;t.core.command_climb=.15f;t.core.yaw_target=-.5f;
    t.core.origin_x=1;t.core.origin_y=2;t.core.origin_height=.04f;t.core.total_time=12.5f;t.core.state_time=2;
    t.pwm[0]=0;t.pwm[1]=100;t.pwm[2]=50;t.pwm[3]=-1;t.throttle=std::numeric_limits<float>::quiet_NaN();
    t.dx=-25;t.dy=17;t.squal=120;t.observation=0x7f;t.motion=0x80;t.shutter=0x123456;t.range=.5f;t.core.flow_forward=-.321f;t.core.flow_right=.654f;
    t.irq_cycles=1440;t.irq_max_cycles=7200;t.overruns=5;t.bus_errors=6;t.serial_drops=7;t.radio_errors=8;t.queue_drops=9;t.serial_errors=10;
    t.revision=17;t.rx_packets=18;t.tx_packets=19;t.pressure=101234;t.temperature=23.45f;t.baro_height=-.12f;
    for(unsigned i=0;i<9;++i){t.rates[i]=float(i+1);t.angles[i]=-float(i+1);t.velocities[i]=float(i+1)*.01f;}
    for(unsigned i=0;i<3;++i){t.gyro[i]=float(i+1)*1.5f;t.acceleration[i]=float(i+1)*.1f;t.mag[i]=int16_t(100+int(i));t.mag_calibrated[i]=float(i+1)*10.5f;}
    t.mag_norm=50;t.declination=.1f;t.mag_flags=3;
    t.rc_received=500;t.rc_rx_gap_max=245;t.rc_apply_gap_max=247;t.stack_free_bytes=1024;t.stack_size_bytes=3072;t.resource_flags=769;
    for(unsigned i=0;i<8;++i)t.phase_cycles[i]=(i+1)*7200;
    t.interval_max_cycles=144000;t.phase_cycles[7]=0xffffffffUL;
    t.sensor_ready=31;t.sensor_seen=23;t.flow_interval_ms=8;t.imu_misses=65535;t.flow_resyncs=12;
    t.sensor_ms[0]=1234;t.sensor_ms[1]=1200;t.sensor_ms[2]=1202;t.sensor_ms[4]=0xfffffff0UL;
    t.navigation.enabled=1;t.navigation.valid=0;t.navigation.flow_result=2;t.navigation.pending_flow=13;
    t.navigation.window_end_age_ms=125;t.navigation.accepted_flow=300;t.navigation.rejected_queue=4;t.navigation.accepted_external=60;
    t.navigation.missing=70001;t.navigation.window=3;t.navigation.optical=9;
    t.navigation.innovation=70002;t.navigation.prepared=65535;
    t.roll_trim=-1.5f;t.pitch_trim=.5f;t.offsets[0]=-105;t.offsets[1]=-28;
    t.offsets[2]=-186;t.offsets[3]=8;t.zero_count=23;t.zero_mode=4;t.zero_reason=3;t.zero_detail=1841;
    t.phase=7;t.selected=2;t.cause=5;t.stop=7;t.transitions=255;t.control=3;
    t.phase_since=0xffffff90U;t.stick[0]=-100;t.stick[1]=75;t.stick[2]=-5;t.stick[3]=10;t.collective=30;
    t.horizontal_control_active=1;
    const float gains[8]={.015f,.001f,0,3,.015f,.001f,0,3};
    for(unsigned i=0;i<8;++i)t.horizontal_gains[i]=gains[i];
    for(unsigned group=32;group<=61;++group){
        if(group>51 && group<58)continue;
        Frame f;f.kind=Telemetry;f.type=uint8_t(group);f.sequence=9;f.session=42;
        if(!Telemetry_Pack(uint8_t(group),&t,f.payload,&f.length,&f.time_ms))return 1;
        uint8_t bytes[32];if(!encode(f,bytes))return 2;
        printf("%u ",group);for(unsigned j=0;j<32;++j)printf("%02x",bytes[j]);puts("");
    }
    uint8_t b[18],length;uint32_t sample;
    if(Telemetry_Pack(255,&t,b,&length,&sample)||Telemetry_Pack(32,0,b,&length,&sample))return 3;
    return 0;
}
