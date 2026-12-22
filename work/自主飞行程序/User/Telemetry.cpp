#include "Telemetry.h"
#include "Pair.h"
#include "Core/Protocol.hpp"
#include "Core/Math.hpp"
#include <string.h>
using namespace g9;
using namespace g9::wire;

static void s16 (uint8_t *b, float v, float scale) {
    if (!finite (v)) {
        put16 (b, 0x8000);
        return;
    }
    float x = clamp (v * scale, -32767, 32767);
    int16_t i = int16_t (x + (x < 0 ? -.5f : .5f));
    put16 (b, uint16_t (i));
}

void Telemetry_Scope (uint8_t *out, const float values[3], uint8_t raw) {
    for (unsigned i = 0; i < 3; ++i) {
        if (raw)
            put16 (out + 2 * i, uint16_t (int16_t (values[i])));
        else
            s16 (out + 2 * i, values[i], i == 2 ? 100.0f : 10.0f);
    }
}

static void s32 (uint8_t *b, float v, float scale) {
    if (!finite (v)) {
        put32 (b, 0x80000000UL);
        return;
    }
    float x = clamp (v * scale, -2147483000.0f, 2147483000.0f);
    put32 (b, uint32_t (int32_t (x + (x < 0 ? -.5f : .5f))));
}

static void u16 (uint8_t *b, float v, float scale) {
    if (!finite (v) || v < 0) {
        put16 (b, 0xffff);
        return;
    }
    put16 (b, uint16_t (clamp (v * scale, 0, 65534) + .5f));
}

static void age (uint8_t *b, uint32_t v) {
    put16 (b, v >= 65535U ? 0xffffU : uint16_t (v));
}

// Keep the shared packer out of the board's large snapshot routine under AC6 LTO.
#if defined(__ARMCC_VERSION)
__attribute__ ((noinline))
#endif
uint8_t Telemetry_Pack (uint8_t group, const Telemetry_t *s, uint8_t b[18], uint8_t *length,
                        uint32_t *sample) {
    if (!s || !b || !length || !sample) return 0;
    memset (b, 0, 18);
    *length = 18;
    *sample = s->now;
    const FC_State_t& c = s->core;
    switch (group) {
    case CarryGroup: {
        s16 (b, c.x, 1000);
        s16 (b + 2, c.y, 1000);
        u16 (b + 4, s->range, 1000);
        put16 (b + 6, uint16_t (s->dx));
        put16 (b + 8, uint16_t (s->dy));
        s16 (b + 10, s->gyro[0], 100);
        s16 (b + 12, s->gyro[1], 100);
        s16 (b + 14, c.yaw, 18000 / pi);
        uint32_t elapsed = s->now - s->sensor_ms[1];
        b[16] = elapsed < 255 ? uint8_t (elapsed) : 255;
        b[17] = (s->squal & 0xfcU) | c.horizontal_valid |
                (s->now - s->imu_ms <= 2 ? 2U : 0U);
        break;
    }
    case FlightGroup:
        b[0] = G9_FLIGHT_SCHEMA;
        b[1] = s->phase;
        b[2] = s->selected;
        b[3] = s->fly_mode;
        b[4] = s->cause;
        b[5] = s->stop;
        b[6] = s->transitions;
        b[7] = s->control;
        put32 (b + 8, s->phase_since);
        memcpy (b + 12, s->stick, 4);
        b[16] = s->collective;
        b[17] = c.mission_state;
        break;
    case StatusGroup:
        b[0] = s->run_state;
        b[1] = s->fly_mode;
        b[2] = c.mission_state;
        b[3] = c.mission_reason;
        b[4] = c.waypoint;
        b[5] = c.completed;
        put16 (b + 6, s->flags);
        u16 (b + 8, s->battery, 1000);
        age (b + 10, s->rc_age);
        age (b + 12, uint32_t (s->now - s->imu_ms));
        age (b + 14, c.flow_age_ms);
        age (b + 16, c.range_age_ms);
        break;
    case AttitudeGroup:
        *sample = s->attitude_ms;
        s16 (b, c.roll, 18000 / pi);
        s16 (b + 2, c.pitch, 18000 / pi);
        s16 (b + 4, c.yaw, 18000 / pi);
        for (unsigned i = 0; i < 3; ++i) {
            s16 (b + 6 + i * 2, s->gyro[i], 10);
            s16 (b + 12 + i * 2, s->angles[i * 3], 100);
        }
        break;
    case ImuGroup:
        *sample = s->imu_ms;
        for (unsigned i = 0; i < 6; ++i) put16 (b + i * 2, uint16_t (s->imu[i]));
        u16 (b + 12, c.accel_weight, 1000);
        age (b + 14, uint32_t (s->now - s->imu_ms));
        put16 (b + 16, s->flags);
        break;
    case PositionGroup: {
        *sample = c.sample_ms;
        const float v[] = {c.x,
                           c.y,
                           c.height,
                           c.target_x,
                           c.target_y,
                           c.target_height,
                           c.command_forward,
                           c.command_right,
                           c.command_climb};
        for (unsigned i = 0; i < 9; ++i) s16 (b + i * 2, v[i], 1000);
        break;
    }
    case NavigationGroup:
        *sample = c.sample_ms;
        s32 (b, c.x, 1000);
        s32 (b + 4, c.y, 1000);
        s16 (b + 8, c.height, 1000);
        s16 (b + 10, c.vx, 1000);
        s16 (b + 12, c.vy, 1000);
        s16 (b + 14, c.climb, 1000);
        u16 (b + 16, sqrtf (c.position_variance), 1000);
        break;
    case TargetGroup:
        *sample = c.sample_ms;
        s32 (b, c.target_x, 1000);
        s32 (b + 4, c.target_y, 1000);
        s16 (b + 8, c.target_height, 1000);
        s16 (b + 10, c.command_forward, 1000);
        s16 (b + 12, c.command_right, 1000);
        s16 (b + 14, c.command_climb, 1000);
        s16 (b + 16, c.yaw_target, 18000 / pi);
        break;
    case MotorGroup: {
        *sample = s->rate_ms;
        uint16_t saturation = 0;
        for (unsigned i = 0; i < 4; ++i) {
            u16 (b + i * 2, float (s->pwm[i]), 100);
            if (s->pwm[i] == 0) saturation = uint16_t (saturation | (1U << i));
            if (s->pwm[i] >= 100) saturation = uint16_t (saturation | (1U << (i + 4)));
        }
        for (unsigned i = 0; i < 3; ++i) s16 (b + 8 + i * 2, s->rates[i * 3 + 2], 100);
        s16 (b + 14, s->throttle, 100);
        put16 (b + 16, saturation);
        break;
    }
    case SensorGroup:
        *sample = s->flow_ms;
        put16 (b, uint16_t (s->dx));
        put16 (b + 2, uint16_t (s->dy));
        b[4] = s->squal;
        b[5] = s->observation;
        b[6] = s->motion;
        b[7] = uint8_t (s->shutter);
        b[8] = uint8_t (s->shutter >> 8);
        b[9] = uint8_t (s->shutter >> 16);
        u16 (b + 10, s->range, 1000);
        s16 (b + 12, c.flow_forward, 1000);
        s16 (b + 14, c.flow_right, 1000);
        age (b + 16, c.flow_age_ms);
        break;
    case TimingGroup:
        age (b, s->irq_cycles / 72U);
        age (b + 2, s->irq_max_cycles / 72U);
        put32 (b + 4, s->overruns);
        put32 (b + 8, s->bus_errors);
        age (b + 12, s->serial_drops);
        age (b + 14, s->radio_errors);
        age (b + 16, s->queue_drops);
        break;
    case RateGroup:
        *sample = s->rate_ms;
        for (unsigned i = 0; i < 9; ++i) s16 (b + i * 2, s->rates[i], i % 3 == 2 ? 100.0f : 10.0f);
        break;
    case AttitudeControlGroup:
        *sample = s->attitude_ms;
        for (unsigned i = 0; i < 9; ++i) s16 (b + i * 2, s->angles[i], i % 3 == 2 ? 10.0f : 100.0f);
        break;
    case VelocityGroup:
        *sample = s->velocity_ms;
        for (unsigned i = 0; i < 9; ++i)
            s16 (b + i * 2, s->velocities[i], i % 3 == 2 ? 100.0f : 1000.0f);
        break;
    case MagneticGroup:
        *sample = s->mag_ms;
        for (unsigned i = 0; i < 3; ++i) {
            put16 (b + i * 2, uint16_t (s->mag[i]));
            s16 (b + 6 + i * 2, s->mag_calibrated[i], 100);
        }
        u16 (b + 12, s->mag_norm, 100);
        s16 (b + 14, s->declination, 18000 / pi);
        put16 (b + 16, s->mag_flags);
        break;
    case BarometerGroup:
        put32 (b, finite (s->pressure) && s->pressure > 0 && s->pressure < 2000000
                      ? uint32_t (s->pressure)
                      : 0xffffffffUL);
        s16 (b + 4, s->temperature, 100);
        s16 (b + 6, s->baro_height, 1000);
        s16 (b + 8, c.height, 1000);
        s16 (b + 10, c.climb, 1000);
        s16 (b + 12, s->range, 1000);
        age (b + 14, c.baro_age_ms);
        put16 (b + 16, s->flags);
        break;
    case CalibratedImuGroup:
        *sample = s->imu_ms;
        for (unsigned i = 0; i < 3; ++i) {
            s16 (b + i * 2, s->acceleration[i], 1000);
            s16 (b + 6 + i * 2, s->gyro[i], 10);
        }
        age (b + 12, uint32_t (s->now - s->imu_ms));
        u16 (b + 14, c.accel_weight, 1000);
        put16 (b + 16, s->flags);
        break;
    case LinkGroup:
        put32 (b, s->revision);
        put32 (b + 4, s->rx_packets);
        put32 (b + 8, s->tx_packets);
        age (b + 12, s->radio_errors);
        age (b + 14, s->serial_errors);
        age (b + 16, s->queue_drops);
        break;
    case ResourcesGroup:
        put32 (b, s->rc_received);
        put32 (b + 4, s->rc_rx_gap_max);
        put32 (b + 8, s->rc_apply_gap_max);
        put16 (b + 12, s->stack_free_bytes);
        put16 (b + 14, s->stack_size_bytes);
        put16 (b + 16, s->resource_flags);
        break;
    case SensorHealthGroup:
        b[0] = s->sensor_ready;
        b[1] = s->sensor_seen;
        for (unsigned i = 0; i < 5; ++i)
            age (b + 2 + i * 2,
                 (s->sensor_seen & (1U << i)) ? uint32_t (s->now - s->sensor_ms[i]) : 0xffffffffUL);
        put16 (b + 12, (s->sensor_seen & 4U) ? s->flow_interval_ms : 0xffffU);
        age (b + 14, s->imu_misses);
        age (b + 16, s->flow_resyncs);
        break;
    case PhasesGroup:
        for (unsigned i = 0; i < 8; ++i) age (b + i * 2, s->phase_cycles[i] / 72U);
        age (b + 16, s->interval_max_cycles / 72U);
        break;
    case ZeroHealthGroup:
        s16 (b, s->roll_trim, 100);
        s16 (b + 2, s->pitch_trim, 100);
        for (unsigned i = 0; i < 4; ++i) put16 (b + 4 + i * 2, uint16_t (s->offsets[i]));
        put16 (b + 12, s->zero_count);
        b[14] = s->zero_mode;
        b[15] = s->zero_reason;
        put16 (b + 16, uint16_t (s->zero_detail));
        break;
    case FlowHealthGroup:
        put32 (b, s->navigation.missing);
        put32 (b + 4, s->navigation.window);
        put32 (b + 8, s->navigation.optical);
        put32 (b + 12, s->navigation.innovation);
        put16 (b + 16, s->navigation.prepared);
        break;
    case NavigationHealthGroup:
        b[0] = s->navigation.enabled;
        b[1] = s->navigation.valid;
        b[2] = s->navigation.flow_result;
        b[3] = s->navigation.pending_flow;
        age (b + 4, s->navigation.window_end_age_ms);
        put32 (b + 6, s->navigation.accepted_flow);
        put32 (b + 10, s->navigation.rejected_queue);
        put32 (b + 14, s->navigation.accepted_external);
        break;
    case ControllerGroup:
        *sample = s->velocity_ms;
        b[0] = 1;
        b[1] = s->horizontal_control_active;
        for (unsigned i = 0; i < 8; ++i)
            u16 (b + 2 + i * 2, s->horizontal_gains[i], i % 4 == 3 ? 100.0f : 100000.0f);
        break;
    case OriginGroup:
        s32 (b, c.origin_x, 1000);
        s32 (b + 4, c.origin_y, 1000);
        s16 (b + 8, c.origin_height, 1000);
        s16 (b + 10, c.yaw_target, 18000 / pi);
        put32 (b + 12, uint32_t (c.total_time * 1000));
        u16 (b + 16, c.state_time, 1000);
        break;
    default:
        return 0;
    }
    return 1;
}
