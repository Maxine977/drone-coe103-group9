#ifndef G9_TELEMETRY_H
#define G9_TELEMETRY_H
#include "FlightCore.h"
#ifdef __cplusplus
extern "C" {
#endif
typedef struct {
    FC_State_t core;
    uint32_t now, imu_ms, attitude_ms, mag_ms, baro_ms, flow_ms, rate_ms, velocity_ms;
    uint32_t rc_age, irq_cycles, irq_max_cycles, overruns, bus_errors, rx_packets, tx_packets,
        radio_errors, serial_errors, queue_drops, serial_drops;
    uint32_t revision, shutter;
    uint32_t rc_received, rc_rx_gap_max, rc_apply_gap_max, phase_cycles[8], interval_max_cycles;
    uint16_t stack_free_bytes, stack_size_bytes, resource_flags;
    uint32_t sensor_ms[5], imu_misses, flow_resyncs;
    uint16_t flow_interval_ms;
    uint8_t sensor_ready, sensor_seen;
    uint16_t flags;
    uint8_t run_state, fly_mode, squal, observation, motion, mag_flags;
    uint32_t phase_since;
    uint8_t phase, selected, cause, stop, transitions, control, collective;
    int8_t stick[4];
    int16_t imu[6], mag[3], pwm[4], dx, dy;
    float battery, gyro[3], acceleration[3], mag_calibrated[3], mag_norm, declination;
    float rates[9], angles[9], velocities[9]; /* axis-major target, actual, output */
    float horizontal_gains[8]; /* forward/right kp, ki, kd and output limit */
    uint8_t horizontal_control_active;
    float throttle, pressure, temperature, baro_height, range;
    FC_NavDiagnostics_t navigation;
    float roll_trim, pitch_trim;
    int16_t offsets[4], zero_detail;
    uint16_t zero_count;
    uint8_t zero_mode, zero_reason;
} Telemetry_t;

/* Fixed 18-byte groups. Invalid float -> reserved integer sentinel, never zero. */
void Telemetry_Scope (uint8_t *out, const float values[3], uint8_t raw);
uint8_t Telemetry_Pack (uint8_t group, const Telemetry_t *state, uint8_t payload[18],
                        uint8_t *length, uint32_t *sample_ms);
#ifdef __cplusplus
}
#endif
#endif
