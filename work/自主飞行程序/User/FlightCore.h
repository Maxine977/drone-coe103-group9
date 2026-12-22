#ifndef G9_FLIGHT_CORE_H
#define G9_FLIGHT_CORE_H
#include <stdint.h>
/* Bound AC6 LTO code growth when combining large ISR and foreground stages. */
#if defined(__ARMCOMPILER_VERSION)
#define FC_STAGE __attribute__ ((noinline))
#else
#define FC_STAGE
#endif
/* An unmodified board project must also fit below the configuration pages. */
#if defined(STM32F10X_MD) && !G9_BENCH_CAPTURE && !defined(G9_DELAYED_NAV) &&                      \
    !defined(G9_COMPACT_NAV)
#define G9_COMPACT_NAV 1
#endif
#if (G9_COMPACT_NAV || G9_DELAYED_NAV) && !defined(G9_SYNCHRONOUS_DELAYED)
#define G9_SYNCHRONOUS_DELAYED 0
#endif
#ifdef __cplusplus
extern "C" {
#endif
/* C ABI. All vectors are world x/y and UP height, SI; attitude radians.
 * Control/attitude/mission remain ISR-owned. NavigationCompute is the sole
 * foreground exception, operating only on a private worker estimator. */
typedef struct {
    float roll, pitch, yaw;
    float x, y, height, vx, vy, climb, forward, right;
    float target_x, target_y, target_height;
    float command_forward, command_right, command_climb, yaw_target;
    float flow_forward, flow_right, accel_weight, position_variance, velocity_variance;
    float origin_x, origin_y, origin_height, total_time, state_time;
    uint32_t sample_ms, flow_age_ms, range_age_ms, baro_age_ms;
    uint32_t rejected_flow, rejected_range, rejected_external;
    uint8_t horizontal_valid, vertical_valid, mission_state, mission_reason;
    uint8_t mission_active, waypoint, completed, stop_motors;
    uint8_t mission_xy_acquired;
} FC_State_t;

extern FC_State_t FC_State;
void FC_HoldVelocity (float x, float y, float gain, float limit, float *forward, float *right);

enum FC_MissionPhase {
    FC_IDLE,
    FC_TAKEOFF,
    FC_TRACK,
    FC_DWELL,
    FC_LAND,
    FC_DONE,
    FC_FAULT,
    FC_RETURN,
    FC_HOLD
};

typedef struct {
    uint32_t missing, window, optical, innovation;
    uint16_t prepared;
    uint32_t accepted_flow, rejected_queue, accepted_external, window_end_age_ms;
    uint8_t enabled, valid, flow_result, pending_flow;
} FC_NavDiagnostics_t;

void FC_NavigationDiagnostics (uint32_t now, FC_NavDiagnostics_t *result);

/* Detailed result in compact-profile telemetry group 51. */
enum {
    FC_FLOW_NONE, FC_FLOW_FUSED, FC_FLOW_QUEUED, FC_FLOW_GYRO,
    FC_FLOW_GEOMETRY, FC_FLOW_IMAGE, FC_FLOW_ACQUIRING, FC_FLOW_INNOVATION
};

typedef struct {
    uint32_t time_ms, shutter;
    int16_t dx, dy;
    uint16_t span_ms;
    uint8_t quality, observation, motion;
} FC_Optical_t;

void FC_BoardOptical (const FC_Optical_t *burst);

typedef struct {
    uint8_t count;
    float cruise_height, speed, acceleration, dwell, fence, timeout;
    float waypoint[16][3];
    float arrival_radius, arrival_speed;
} FC_Plan_t;

enum { FC_CONFIG_BYTES = 348 };

void FC_Init (void);
uint8_t FC_ProfileReady (void);
void FC_ResetEstimator (void);
/* Called before Timer_Init. Fixed images require parameter 21 to match. */
void FC_EnableNavigationWorker (void);
uint8_t FC_NavigationActive (void);
/* ISR/short saved-PRIMASK critical section, with compiler memory barriers. */
uint8_t FC_NavigationPoll (uint32_t now);
uint8_t FC_NavigationSubmit (uint32_t now);
uint8_t FC_NavigationBegin (uint32_t now);
uint8_t FC_NavigationFinish (uint32_t now);
uint8_t FC_NavigationExternal (float x, float y, float height, float variance, uint32_t sample,
                               uint32_t token);
uint8_t FC_NavigationExternalResult (uint32_t token, uint8_t *accepted);
/* Sole foreground consumer; interrupts MUST be enabled throughout compute. */
void FC_NavigationCompute (void);

typedef struct {
    uint32_t epoch, published, overflows, deadlines, cancelled, age_ms;
    uint8_t active, busy, queued, fault;
} FC_WorkerStatus_t;

void FC_NavigationWorkerStatus (uint32_t now, FC_WorkerStatus_t *status);
uint8_t FC_GetParameter (uint16_t id, uint8_t pending, float *value);
uint8_t FC_SetParameter (uint16_t id, float value);
uint8_t FC_ApplyParameters (void);
void FC_DiscardParameters (void);
float FC_Parameter (uint16_t id);
uint32_t FC_ConfigurationRevision (void);
void FC_ExportConfiguration (uint8_t data[FC_CONFIG_BYTES]);
uint8_t FC_ImportConfiguration (const uint8_t data[FC_CONFIG_BYTES]);
void FC_CalibrateImu (float input_output[6]);
uint8_t FC_MagneticRaw (int16_t mx, int16_t my, int16_t mz, float dt);
uint8_t FC_Heading (float yaw, float variance, float dt);
uint8_t FC_SetPlan (const FC_Plan_t *plan);
void FC_GetPlan (FC_Plan_t *plan);
uint8_t FC_Land (uint32_t now, uint8_t can_steer);
void FC_SeedAttitude (float ax, float ay, float az, float yaw);
void FC_RestoreTilt (float ax, float ay, float az);
uint8_t FC_Attitude (float ax, float ay, float az, float gx_rad, float gy_rad, float gz_rad,
                     float dt);
uint8_t FC_Predict (float ax, float ay, float az, float dt);
/* Required for delayed navigation. First sample seeds an 8ms start segment;
 * later calls use actual timestamps. Duplicate/backward time is rejected. */
uint8_t FC_PredictAt (float ax, float ay, float az, uint32_t now);
uint8_t FC_BoardPredict (float ax, float ay, float az, uint32_t now, uint8_t stopped);
uint8_t FC_Range (float slant_m, uint32_t now);
uint8_t FC_PredictionFailed (void);
uint8_t FC_LaunchRange (float slant_m, uint32_t now);
uint8_t FC_BoardRange (float slant, uint32_t now, uint8_t stable);
uint8_t FC_Barometer (float relative_m, uint32_t now);
uint8_t FC_GyroSample (uint32_t sample_ms, float gx_rad, float gy_rad, float gz_rad);
void FC_PrepGyro (uint32_t next_ms);
uint8_t FC_FlowGyro (uint32_t optical_ms, uint16_t interval_ms, float *gx_rad, float *gy_rad,
                     float *gz_rad);
void FC_FlowGap (void); /* missing/uncertain burst: reset flow LPF, retain navigation aging */
uint8_t FC_Flow (int16_t dx, int16_t dy, uint8_t quality, uint8_t observation, uint8_t motion,
                 uint32_t shutter, float dt, float gx_rad, float gy_rad, float gz_rad,
                 uint32_t now);
/* FC_Flow: 0 rejected, 1 fused, 2 queued. Only fused observations update health. */
uint8_t FC_Magnetic (float mx, float my, float mz, float norm, float declination, float dt);
uint8_t FC_External (float x, float y, float h, float variance, uint32_t sample_ms, uint32_t now);
void FC_Refresh (uint32_t now);
void FC_PressureMode (uint8_t enabled, float reference);
void FC_StartOnPad (void);
uint8_t FC_StartMission (uint32_t now, uint8_t low_battery);
void FC_SeedTakeoffClimb (void);
void FC_StopMission (void);
void FC_MissionTick (uint32_t now, float dt, uint8_t low_battery, uint8_t critical_battery,
                     uint8_t can_steer);
const char *FC_MissionStateText (void);
#ifdef __cplusplus
}
#endif
#endif
