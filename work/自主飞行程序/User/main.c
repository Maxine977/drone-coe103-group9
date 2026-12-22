#include "stm32f10x.h" // Device header
#include "Delay.h"
#include "LED.h"
#include "OLED.h"
#include "Timer.h"
#include "Key.h"
#include "PWM.h"
#include "AD.h"
#include "NRF24L01.h"
#include "Serial.h"
#include "MyI2C.h"
#include "QMI8658.h"
#include "QMC6309.h"
#include "SPA06.h"

#include "VL53L1X.h"
#include "PMW3901.h"
#include "PAA3905.h"
#include "PAA3905_Reg.h"

#include "Store.h"
#include "IMU.h"
#include "PID.h"
#include "Utils.h"
#include "DebugMode.h"
#include "FlightCore.h"
#include "FlightLink.h"
#include "Telemetry.h"
#include "StatusDisplay.h"
#include "Zero.h"
#include "Bridge.h"
#ifndef G9_ENABLE_LEGACY_MENU
#define G9_ENABLE_LEGACY_MENU 0
#endif
#include "SensorHub.h"
#include "Perf.h"

#include <math.h>
#include <string.h>
#include <stdlib.h>

#ifndef G9_BENCH_CAPTURE
#define G9_BENCH_CAPTURE 0
#endif
#if G9_BENCH_CAPTURE
#include "BenchCapture.h"
#endif

#include "FlightSupervisor.h"

static FlightSupervisor flight = {.selected = MODE_ALT, .mode = MODE_ALT};

/* Store calls under its IRQ lock. Keep the interlock tied to the sole phase. */
uint8_t Flight_Stopped (void) {
    return flight.phase == PhaseStopped;
}

/*姿态相关数据*/
uint8_t IMUFlag;                //姿态初始化标志位，置1后，自动用加速度计初始化一次姿态四元数
int16_t AX, AY, AZ, GX, GY, GZ; //加速度计陀螺仪原始数据，坐标系为芯片自身坐标系
int16_t AXOffset, AYOffset, AZOffset, GXOffset, GYOffset, GZOffset; //原始数据零偏，用于零偏校准
float ax, ay, az, gx, gy, gz; //加速度计陀螺仪处理后的数据，坐标系为机体坐标系（前X，右Y，下Z）
float Roll, Pitch, Yaw;       //姿态解算后的欧拉角

/*定高和定点相关数据*/
static uint8_t AutoBaro, HoldHeight;
static float HoldCm;
static float BaroRelM; // 相对开机时的气压高度，单位：m

float LaserHeight; //激光测距得到的高度，单位：cm

float Height; //高度，单位：cm

uint8_t RedefineHeightFlag; //重定高度标志位，用于定高模式和定点模式切换时高度的平滑过渡

int16_t DeltaX, DeltaY; //光流原始数据
uint8_t FlowSqual;      //光流图像质量，低于阈值时任务暂停并降落

float ForwardAcc, ForwardVel; //向前的加速度，向前的速度
float ForwardAccCor;          //向前加速度的校正量

float RightAcc, RightVel; //向右的加速度，向右的速度
float RightAccCor;        //向右加速度的校正量

float DownAcc, DownVel, DownPos; //向下的加速度，向下的速度，向下的位置
float DownAccCor;                //向下加速度的校正量

static ControlBank loops;
static int16_t motors[4];
int16_t Throttle;          //油门，范围：0~100
int8_t LH, LV, RH, RV;     //摇杆值，范围：-100~100
float RollTrim, PitchTrim; //角度微调，当四轴悬停偏飞时可以用遥控器适当调整此值

/*其他数据*/
float BatteryVoltage; //电池电压

uint8_t ModuleExist;     //激光+光流模块是否存在
uint16_t RemoteWatchDog; // Remaining RC lease, ms
uint16_t LaserWatchDog;  // Remaining age allowance for accepted range, ms

#define UNDER_VOLTAGE_THRESHOLD 2.8 //欠压自动降落的判定阈值
uint8_t UnderVoltageFlag;           //欠压标志位，电池电压低于判定阈值时置1

float Plot1, Plot2, Plot3, Plot4; //绘图临时变量

volatile uint8_t DebugFlag; //调试标志位，进入调试模式时置1
uint16_t TimerCount;        //定时中断执行时间
uint16_t TimerCountMax;     //定时中断执行时间的最大值

/*加载掉电不丢失的参数*/
void LoadParam (void) {
    /*以下参数修改后，会存入FLASH，掉电不丢失，在上电时会回读这些参数*/
    AXOffset = Store_Data[1]; //加速度计零偏
    AYOffset = Store_Data[2];
    AZOffset = Store_Data[3];
    GXOffset = Store_Data[4]; //陀螺仪零偏
    GYOffset = Store_Data[5];
    GZOffset = Store_Data[6];
    memcpy (&RollTrim, &Store_Data[7], sizeof (RollTrim));   //横滚微调
    memcpy (&PitchTrim, &Store_Data[9], sizeof (PitchTrim)); //俯仰微调
}

/* Control ownership: only TIM1 changes run state, setpoints and core state.
 * The foreground validates radio input and publishes a bounded mailbox.
 * Pipe 0 carries paired remote input. Pipe 1 carries grouped PC frames. */
static volatile uint8_t RcPending, EmergencyPending, SavePending, MaintenanceBusy;
static volatile int8_t RcLH, RcLV, RcRH, RcRV;
static volatile uint8_t RcKey, RcToken;
static volatile uint8_t ZeroMode, ZeroToken;
static ZeroWindow ZeroWin;
static uint32_t LastRcMs, LastBaroMs, LastMagMs;
static volatile uint32_t RcReceived, LastRcReceivedMs, RcRxGapMax;
static uint32_t RcApplyGapMax;
static volatile uint8_t RcRxSeen;
static uint8_t RcSeen, AttitudeSeeded;
static uint8_t LinkRequest[32], LinkReply[32];
static uint8_t ExternalReply[32];
static FL_ExternalJob_t ExternalJob;
static volatile uint8_t ExternalPending, ExternalReplyPending, ExternalReplySource;
static volatile uint8_t LinkPending, ReplyPending, ReplySource, SaveResultPending, SaveResultCode,
    SaveNeedsResult;
static volatile uint16_t SaveSequence;
static volatile uint32_t StreamDrops;
static uint32_t LinkDrops, RadioReceived, RadioSent, RadioErrors, RateMs, AngleMs, VelocityMs;

/* The factory transmitter sends one command every 100 ms. Keep a symmetric
 * guard around that slot for radio traffic addressed to the ground station. */
enum { RcRadioPeriodMs = 100, RcRadioGuardMs = 5 };

static uint8_t radio_rc_slot (uint32_t now) {
    if (!RcRxSeen) return 0;
    uint32_t phase = (now - LastRcReceivedMs) % RcRadioPeriodMs;
    return phase < RcRadioGuardMs || phase >= RcRadioPeriodMs - RcRadioGuardMs;
}
static uint8_t MagAccepted;
static const float FlowUnitToMps = 0.00266493f;

static uint8_t finite_value (float x) {
    uint32_t bits;
    memcpy (&bits, &x, sizeof (bits));
    return (bits & 0x7f800000U) != 0x7f800000U;
}

static uint32_t lock_irq (void) {
    uint32_t mask = __get_PRIMASK ();
    __disable_irq ();
    __asm volatile ("" ::: "memory");
    return mask;
}

static void unlock_irq (uint32_t mask) {
    __asm volatile ("" ::: "memory");
    __set_PRIMASK (mask);
}

static void apply_motors (void) {
    PWM_SetCompare1 (motors[0]);
    PWM_SetCompare2 (motors[1]);
    PWM_SetCompare3 (motors[2]);
    PWM_SetCompare4 (motors[3]);
}

static void motors_off (void) {
    memset (motors, 0, sizeof (motors));
    Throttle = 0;
    apply_motors ();
}

static void reset_controllers (void) {
    PID_ResetBank (&loops, Yaw);
    HoldHeight = 0;
}

static void stop_for (enum StopCause cause) {
    flight_stop (&flight, FlightMillis, cause);
    RcPending = 0;
    motors_off ();
    FC_PressureMode (0, 0);
    if (cause != StopMission) FC_StopMission ();
    reset_controllers ();
    LH = LV = RH = RV = 0;
}

static void stop_flight (void) {
    stop_for (StopService);
}

static uint8_t neutral (void) {
    return abs (LH) <= 10 && abs (LV) <= 10 && abs (RH) <= 10 && abs (RV) <= 10;
}

static uint8_t zero_begin (uint8_t token, uint16_t seq) {
    if (ZeroMode == ZeroSample || ZeroMode == ZeroWrite || SavePending || SaveResultPending ||
        MaintenanceBusy || Store_Busy)
        return 6;
    ZeroToken = token;
    ZeroMode = ZeroDenied;
    memset (&ZeroWin, 0, sizeof (ZeroWin));
    if (flight_run (&flight) != STATE_STOP)
        ZeroWin.reason = ZeroRunning;
    else if (!neutral ())
        ZeroWin.reason = ZeroStick;
    else if (!Sensors.imu_ready)
        ZeroWin.reason = ZeroNotReady;
    else if (!(BatteryVoltage > FC_Parameter (14)))
        ZeroWin.reason = ZeroBattery;
    else if (FC_Parameter (19) || FC_Parameter (20))
        ZeroWin.reason = ZeroMatrix;
    if (ZeroWin.reason) return 7;
    SaveNeedsResult = !token;
    SaveSequence = seq;
    ZeroMode = ZeroSample;
    return 9;
}

static void zero_end (uint8_t state) {
    ZeroMode = state;
    if (SaveNeedsResult) {
        SaveResultCode = state == ZeroSaved ? 0 : state == ZeroIO ? 10 : 7;
        SaveResultPending = 1;
        SaveNeedsResult = 0;
    }
}

static void zero_cancel (void) {
    if (ZeroMode == ZeroSample || (ZeroMode == ZeroWrite && !MaintenanceBusy)) {
        SavePending = 0;
        zero_end (ZeroCancel);
    }
}

static uint8_t prepare_flight (uint8_t remote) {
    if (!FC_ProfileReady ()) {
        flight.cause = CauseProfile;
        return 7;
    }
    if (flight.phase != PhaseStopped || !neutral () ||
        !(BatteryVoltage > FC_Parameter (14) + .05f) || !Sensors.imu_ready || !AttitudeSeeded ||
        (!FC_State.vertical_valid && !(remote && flight.mode == MODE_STAB)))
        return 7;
    FC_StopMission ();
    reset_controllers ();
    UnderVoltageFlag = 0;
    flight_prepare (&flight, FlightMillis);
    return 0;
}

/* Both start paths require a deliberate READY transition. */
static uint8_t begin_run (uint32_t now, uint8_t autonomous) {
    if (flight.phase != PhaseReady || !(BatteryVoltage > FC_Parameter (14) + .05f) ||
        !AttitudeSeeded || !Sensors.imu_ready || (uint32_t)(now - Sensors.imu_ms) > 20U)
        return 0;
    uint8_t pressure = !autonomous || AutoBaro;
    if (pressure && FC_State.baro_age_ms > 200U && (autonomous || flight.mode != MODE_STAB))
        return 0;
    if ((autonomous || flight.mode != MODE_STAB) && !FC_State.vertical_valid) return 0;
    if (autonomous && (!ModuleExist || !neutral ())) return 0;
    FC_PressureMode (pressure, BaroRelM);
    if (autonomous) {
        if (!FC_StartMission (now, 0)) {
            FC_PressureMode (0, 0);
            return 0;
        }
    }
    reset_controllers ();
    uint8_t blind =
        (Sensors.sample_seen & 2U) && now - Sensors.range_ms <= RawRangeMs && Sensors.range_m == 0;
    flight_start (&flight, now, autonomous, blind, BaroRelM);
    return 1;
}

/* Return control to the pilot at the current altitude and heading. Do not
 * transfer a waypoint velocity integral or switch to direct throttle. */
static void release_mission (void) {
    if (!FC_State.mission_active) return;
    FC_StopMission ();
    HoldHeight = 0;
    loops.axis[AngleYaw].Target = Yaw;
    PID_Init (&loops.axis[SpeedForward]);
    PID_Init (&loops.axis[SpeedRight]);
    loops.axis[AngleRoll].Target = loops.axis[AnglePitch].Target = 0;
    flight.mode = flight.selected == MODE_ALT ? MODE_ALT : MODE_POS;
}

static void mode_key (uint32_t now, uint8_t key) {
    uint8_t mode = flight.mode;
    if (key == 3) {
        release_mission ();
        if (mode > MODE_STAB) --mode;
    } else if (mode == MODE_POS) {
        /* K4 toggles the mission only. Do not reapply the pre-cancel POS mode. */
        if (neutral ()) {
            if (FC_State.mission_active)
                release_mission ();
            else if (flight.phase == PhaseReady)
                begin_run (now, 1);
        }
        return;
    } else if (mode == MODE_STAB)
        mode = MODE_ALT;
    else if (ModuleExist)
        mode = MODE_POS;
    if (mode == flight.mode) return;
    /* Even a neutral climb stick would cut thrust in STAB.
     * ALT and POS share the same vertical loop and height reference. */
    if (mode == MODE_STAB || flight.mode == MODE_STAB) {
        if (flight_run (&flight) == STATE_RUNNING) return;
        reset_controllers ();
    }
    flight.selected = flight.mode = mode;
    flight.cause = CauseNone;
}

static void consume_remote (uint32_t now) {
#if G9_BENCH_CAPTURE
    (void)now;
    RcPending = 0;
    stop_flight ();
    return;
#endif
    uint8_t key;
    if (MaintenanceBusy || Store_Busy) {
        RcPending = 0;
        stop_flight ();
        return;
    }
    if (EmergencyPending) {
        zero_cancel ();
        EmergencyPending = 0;
        RcPending = 0;
        stop_for (StopRemote);
        return;
    }
    /* Check the previous heartbeat before accepting a reconnect with a raised stick. */
    if (RcPending && flight.phase == PhaseReady && now - LastRcMs > (uint32_t)FC_Parameter (16)) {
        stop_for (StopRc);
        return;
    }
    if (!RcPending) return;
    if (RcSeen && (uint32_t)(now - LastRcMs) > RcApplyGapMax)
        RcApplyGapMax = (uint32_t)(now - LastRcMs);
    LH = RcLH;
    LV = RcLV;
    RH = RcRH;
    RV = RcRV;
    key = RcKey;
    RcPending = 0;
    LastRcMs = now;
    RcSeen = 1;
    if (key == 2) {
        zero_cancel ();
        stop_for (StopRemote);
        return;
    }
    if (ZeroMode == ZeroSample || ZeroMode == ZeroWrite) {
        if (!neutral ()) zero_cancel ();
        return;
    }
    if (key == G9_RC_LASER || key == G9_RC_BARO) {
        if (flight.phase == PhaseStopped && neutral ()) AutoBaro = key == G9_RC_BARO;
        return;
    }
    if (key == G9_RC_ZERO && RcToken && RcToken != ZeroToken) {
        zero_begin (RcToken, 0);
        return;
    }
    /* Keep STOP available. A held stick cannot override a vertical fault. */
    if (flight_protected (&flight)) return;
    if (abs (LH) > 15 || abs (LV) > 15 || abs (RH) > 15 || abs (RV) > 15) release_mission ();
    if (key == 1) prepare_flight (1);
    if (key == 3 || key == 4) mode_key (now, key);
    if (LV > 10 && flight.phase == PhaseReady) begin_run (now, 0);
    /* Persistent trims are edited and saved ONLY while stopped. */
    if (flight.phase == PhaseStopped && key >= 5 && key <= 8) {
        float *trim = key < 7 ? &PitchTrim : &RollTrim;
        *trim = fmaxf (-10, fminf (10, *trim + ((key & 1) ? .5f : -.5f)));
        SavePending = 1;
    }
}

static uint8_t horizontal_control (void) {
    if (flight_protected (&flight) || !FC_State.horizontal_valid || !FC_State.vertical_valid)
        return 0;
    /* A zero speed demand can still command full tilt through the velocity PID. */
    if (FC_State.mission_active) {
        if (FC_State.mission_state == FC_FAULT || FC_State.mission_state == FC_HOLD) return 0;
        if (FC_State.mission_state != FC_TAKEOFF) return 1;
        if (!(FC_State.height >= .15f)) return 0;
    }
    return FC_State.range_age_ms <= 100U && Sensors.range_m >= .15f;
}

static void pilot_targets (void) {
    if (flight.mode == MODE_STAB) {
        Throttle = LV < 0 ? 0 : LV;
    } else {
        if (!LV && !HoldHeight) {
            HoldCm = Height;
            HoldHeight = 1;
        }
        loops.axis[SpeedClimb].Target =
            LV ? LV * .5f : fmaxf (-15, fminf (15, (HoldCm - Height) * .5f));
    }
    if (flight.mode == MODE_POS) {
        loops.axis[SpeedRight].Target = RH * 4;
        loops.axis[SpeedForward].Target = RV * 4;
    } else {
        loops.axis[AngleRoll].Target = RH * .2f;
        loops.axis[AnglePitch].Target = -RV * .2f;
    }
}

static void protected_targets (void) {
    if (FC_State.mission_active) FC_StopMission ();
    loops.axis[SpeedForward].Target = loops.axis[SpeedRight].Target = 0;
    if (flight.phase == PhaseLimited) {
        if (Throttle > LimitedMax) Throttle = LimitedMax;
        PID_Init (&loops.axis[SpeedClimb]);
    } else {
        loops.axis[SpeedClimb].Target = flight.phase == PhaseSafeLand ? -15 : LV * .5f;
    }
}

static void targets (uint32_t now) {
    uint32_t timeout = (uint32_t)FC_Parameter (16);
    uint8_t connected = RcSeen && (uint32_t)(now - LastRcMs) <= timeout;
    RemoteWatchDog = connected ? (uint16_t)(timeout - (uint32_t)(now - LastRcMs)) : 0;
    LaserWatchDog = FC_State.range_age_ms < 120U ? (uint16_t)(120U - FC_State.range_age_ms) : 0;
    if (flight.phase == PhaseStopped) return;
    const FlightInput input = {now,
                               now - LastRcMs,
                               now - Sensors.baro_ms,
                               now - Sensors.range_ms,
                               FC_State.height,
                               Sensors.range_m,
                               BaroRelM,
                               FC_State.climb,
                               LV,
                               connected,
                               UnderVoltageFlag,
                               FC_State.vertical_valid,
                               FC_State.range_age_ms <= 120U,
                               FC_State.horizontal_valid,
                               FC_State.mission_active,
                               FC_State.mission_active && (FC_State.mission_state == FC_LAND ||
                                                           FC_State.mission_state == FC_FAULT)};
    enum StopCause stop = flight_step (&flight, &input);
    if (stop != StopNone) {
        stop_for (stop);
        return;
    }
    if (flight.phase == PhaseReady) return;
    if (FC_State.mission_active || LV || flight.mode == MODE_STAB || flight_protected (&flight))
        HoldHeight = 0;
    if (flight.mode != MODE_POS || !horizontal_control ()) {
        if (loops.axis[SpeedForward].Primed || loops.axis[SpeedRight].Primed) {
            PID_Init (&loops.axis[SpeedForward]);
            PID_Init (&loops.axis[SpeedRight]);
        }
        loops.axis[AngleRoll].Target = loops.axis[AnglePitch].Target = 0;
    }
    if (flight_protected (&flight)) {
        protected_targets ();
    } else if (FC_State.mission_active) {
        loops.axis[SpeedForward].Target = FC_State.command_forward / FlowUnitToMps;
        loops.axis[SpeedRight].Target = FC_State.command_right / FlowUnitToMps;
        loops.axis[SpeedClimb].Target = FC_State.command_climb * 100;
        loops.axis[AngleYaw].Target = FC_State.yaw_target * RAD_TO_DEG;
    } else {
        pilot_targets ();
    }
}

/* Keep the four large IRQ stages out of the handler's shared register
 * allocation. AC6 -Oz otherwise spills their locals across unrelated phases. */
#if defined(__ARMCOMPILER_VERSION)
#define IRQ_STAGE __attribute__ ((noinline))
#else
#define IRQ_STAGE
#endif
static IRQ_STAGE void rate_control (void) {
#if G9_BENCH_CAPTURE
    motors_off ();
    return;
#endif
    if (flight_run (&flight) != STATE_RUNNING) {
        motors_off ();
        return;
    }
    if (Throttle > 90) Throttle = 90;
    if (Throttle < 0) Throttle = 0;
    PID_Rates (&loops, gx, gy, gz, Throttle, motors);
    apply_motors ();
}

/* One 4 ms window for attitude and one 8 ms window for navigation.
 * Samples are calibrated, in g and rad/s. Never count a failed read twice. */
typedef struct {
    float sum[6];
    uint8_t count;
} ImuWin;

static ImuWin AttWin, NavWin;

/* Learn residual roll/pitch rate only while resting on the floor.
 * Use the same corrected rate for attitude, control and optical compensation.
 * A slow turn on the floor is indistinguishable from yaw bias: leave Z alone. */
static IRQ_STAGE void rest_gyro (float v[6], uint32_t now) {
    static ZeroWindow win;
    static float sum[2], bias[2];
    if (!AttitudeSeeded) {
        win.count = 0;
        bias[0] = bias[1] = 0;
    }

    if (flight.phase == PhaseStopped && ZeroMode != ZeroSample && ZeroMode != ZeroWrite &&
        (Sensors.sample_seen & 2U) && now - Sensors.range_ms <= 100U && Sensors.range_m < .08f &&
        fabsf (v[3]) < 1.5f * DEG_TO_RAD && fabsf (v[4]) < 1.5f * DEG_TO_RAD &&
        fabsf (v[5]) < 1.5f * DEG_TO_RAD) {
        int16_t raw[6] = {AX, AY, AZ, GX, GY, GZ};
        if (!win.count) {
            memset (&win, 0, sizeof (win));
            sum[0] = sum[1] = 0;
        }

        uint8_t step = zero_push (&win, raw, now, FC_Parameter (19) ? 0 : AZOffset);
        sum[0] += v[3];
        sum[1] += v[4];

        /* Slow tilting also passes the rate check. Limit the change in
         * horizontal gravity to 32/2048 g (about 0.9 degrees near level). */
        if (step == ZeroWrite && win.hi[0] - win.lo[0] <= 32 && win.hi[1] - win.lo[1] <= 32) {
            bias[0] = sum[0] / ZeroCount;
            bias[1] = sum[1] / ZeroCount;
        }
        if (step != ZeroSample) win.count = 0;
    } else
        win.count = 0;

    v[3] -= bias[0];
    v[4] -= bias[1];
}

static void imu_add (ImuWin *win, const float *v, unsigned axes) {
    for (unsigned i = 0; i < axes; ++i) win->sum[i] = win->count ? win->sum[i] + v[i] : v[i];
    ++win->count;
}

static uint8_t imu_mean (ImuWin *win, float *v, unsigned axes) {
    if (!win->count) return 0;
    float scale = 1.0f / win->count;
    for (unsigned i = 0; i < axes; ++i) v[i] = win->sum[i] * scale;
    win->count = 0;
    return 1;
}

static IRQ_STAGE void attitude_control (void) {
    float v[6];
    if (!AttitudeSeeded || !imu_mean (&AttWin, v, 6)) return;
    if (!FC_Attitude (v[0], v[1], v[2], v[3], v[4], v[5], .004f)) {
        stop_for (StopAttitude);
        return;
    }
    Roll = FC_State.roll * RAD_TO_DEG;
    Pitch = FC_State.pitch * RAD_TO_DEG;
    Yaw = FC_State.yaw * RAD_TO_DEG;
    if (fabsf (Roll) > 70 || fabsf (Pitch) > 70) {
        stop_for (StopTilt);
        return;
    }
    if (flight_run (&flight) != STATE_RUNNING) return;
    PID_Angles (&loops, Roll + RollTrim, Pitch + PitchTrim, Yaw,
                FC_State.mission_active || flight_protected (&flight) ? 0 : LH);
}

static void apply_controller_gains (void) {
    float gains[LoopCount * 3];
    for (uint16_t i = 0; i < LoopCount * 3; ++i) gains[i] = FC_Parameter ((uint16_t)(96 + i));
    PID_Configure (&loops, gains);
    loops.axis[AngleYaw].Target = Yaw;
    HoldHeight = 0;
}

static uint8_t Flight_ProtocolCommand (uint8_t command, uint16_t sequence) {
#if G9_BENCH_CAPTURE
    if (command != 0) return 7;
#endif
    uint32_t now = FlightMillis;
    if (command && (ZeroMode == ZeroSample || ZeroMode == ZeroWrite)) return 6;
    switch (command) {
    case FL_Stop:
        zero_cancel ();
        stop_for (StopStation);
        return 0;
    case FL_ZeroImu:
        return zero_begin (0, sequence);
    case FL_Arm:
        if (!RcSeen || now - LastRcMs > (uint32_t)FC_Parameter (16)) return 7;
        return prepare_flight (0);
    case FL_StartMission:
        if (!RcSeen || now - LastRcMs > (uint32_t)FC_Parameter (16)) return 7;
        return begin_run (now, 1) ? 0 : 7;
    case FL_LaserPrimary:
    case FL_BaroPrimary:
        if (flight.phase != PhaseStopped) return 7;
        AutoBaro = command == FL_BaroPrimary;
        return 0;
    case FL_CancelMission:
        if (flight_protected (&flight)) return 7;
        release_mission ();
        return 0;
    case FL_Land:
        if (flight_run (&flight) != STATE_RUNNING || flight_protected (&flight) ||
            flight.mode == MODE_STAB || !FC_Land (now))
            return 7;
        flight.mode = FC_State.horizontal_valid ? MODE_POS : MODE_ALT;
        loops.axis[AngleRoll].Target = loops.axis[AnglePitch].Target = 0;
        return 0;
    case FL_SaveParameters:
        if (flight.phase != PhaseStopped || SavePending || Store_Busy) return 6;
        SaveSequence = sequence;
        SaveNeedsResult = 1;
        SavePending = 1;
        return 9;
    case FL_ApplyParameters:
        if (flight.phase != PhaseStopped || !FC_ApplyParameters ()) return 5;
        AttitudeSeeded = 0;
        apply_controller_gains ();
        flight.cause = FC_ProfileReady () ? CauseNone : CauseProfile;
        return 0;
    case FL_DiscardParameters:
        FC_DiscardParameters ();
        return 0;
    default:
        return 5;
    }
}

static uint8_t Flight_ProtocolTelemetry (uint8_t group, uint8_t payload[18], uint8_t *length,
                                         uint32_t *sample_ms) {
    static Telemetry_t t;
    t.core = FC_State;
    t.now = FlightMillis;
    t.imu_ms = Sensors.imu_ms;
    t.attitude_ms = AngleMs;
    if (group == 60) {
        t.phase = flight.phase;
        t.phase_since = flight.entered_ms;
        t.selected = flight.selected;
        t.fly_mode = flight.mode;
        t.cause = flight.cause;
        t.stop = flight.stop;
        t.transitions = flight.transitions;
        t.control = (FC_State.vertical_valid ? 1U : 0U) | (FC_State.horizontal_valid ? 2U : 0U) |
                    (FC_State.mission_active ? 4U : 0U) | (flight.launch_allowed ? 8U : 0U) |
                    (flight.mode == MODE_POS && flight_run (&flight) == STATE_RUNNING &&
                             horizontal_control ()
                         ? 16U
                         : 0U);
        t.stick[0] = LH;
        t.stick[1] = LV;
        t.stick[2] = RH;
        t.stick[3] = RV;
        t.collective = (uint8_t)(Throttle < 0 ? 0 : Throttle > 90 ? 90 : Throttle);
        return Telemetry_Pack (group, &t, payload, length, sample_ms);
    }
    if (group == 59) {
        t.roll_trim = RollTrim;
        t.pitch_trim = PitchTrim;
        t.offsets[0] = AXOffset;
        t.offsets[1] = AYOffset;
        t.offsets[2] = AZOffset;
        t.offsets[3] = GZOffset;
        t.zero_count = ZeroWin.count;
        t.zero_mode = ZeroMode;
        t.zero_reason = ZeroWin.reason;
        t.zero_detail = ZeroWin.detail;
        return Telemetry_Pack (group, &t, payload, length, sample_ms);
    }
    if (group == 52 || group == 35 || group == 36)
        return Telemetry_Pack (group, &t, payload, length, sample_ms);
    if (group == 51 || group == 58) FC_NavigationDiagnostics (t.now, &t.navigation);
    t.mag_ms = Sensors.mag_ms;
    t.baro_ms = Sensors.baro_ms;
    t.flow_ms = Sensors.flow_ms;
    t.rate_ms = RateMs;
    t.velocity_ms = VelocityMs;
    t.sensor_ready = (Sensors.imu_ready ? 1U : 0U) | (Sensors.range_ready ? 2U : 0U) |
                     (Sensors.flow_ready ? 4U : 0U) | (Sensors.baro_ready ? 8U : 0U) |
                     (Sensors.mag_ready ? 16U : 0U);
    t.sensor_seen = Sensors.sample_seen;
    t.sensor_ms[0] = Sensors.imu_ms;
    t.sensor_ms[1] = Sensors.range_ms;
    t.sensor_ms[2] = Sensors.flow_ms;
    t.sensor_ms[3] = Sensors.baro_ms;
    t.sensor_ms[4] = Sensors.mag_ms;
    t.flow_interval_ms = Sensors.flow_interval_ms;
    t.imu_misses = Sensors.imu_misses;
    t.flow_resyncs = Sensors.flow_resyncs;
    t.run_state = flight_run (&flight);
    t.fly_mode = flight.mode;
    t.rc_age = RcSeen ? (uint32_t)(FlightMillis - LastRcMs) : 0xffffffffUL;
    t.rc_received = RcReceived;
    t.rc_rx_gap_max = RcRxSeen ? RcRxGapMax : 0xffffffffUL;
    if (RcRxSeen && (uint32_t)(FlightMillis - LastRcReceivedMs) > t.rc_rx_gap_max)
        t.rc_rx_gap_max = (uint32_t)(FlightMillis - LastRcReceivedMs);
    t.rc_apply_gap_max = RcSeen ? RcApplyGapMax : 0xffffffffUL;
    if (RcSeen && t.rc_age > t.rc_apply_gap_max) t.rc_apply_gap_max = t.rc_age;
    t.stack_free_bytes = Perf.stack_free_bytes;
    t.stack_size_bytes = Perf.stack_size_bytes;
    t.resource_flags = (uint16_t)(Perf.stack_flags | (RcRxSeen ? 256U : 0U) | (RcSeen ? 512U : 0U) |
                                  ((uint16_t)flight.stop << 12));
    t.interval_max_cycles = Perf.interval_max_cycles;
    for (unsigned i = 0; i < 8; ++i) t.phase_cycles[i] = Perf.phase_max_cycles[i];
    t.battery = BatteryVoltage;
    t.irq_cycles = Perf.last_cycles;
    t.irq_max_cycles = Perf.max_cycles;
    t.overruns = Perf.overruns;
    t.bus_errors = Sensors.bus_errors;
    t.rx_packets = RadioReceived;
    t.tx_packets = RadioSent;
    t.radio_errors = RadioErrors;
    t.serial_errors = Serial_Errors + Serial_TxErrors;
    t.queue_drops = LinkDrops + StreamDrops;
    t.serial_drops = Serial_RxDropped;
    t.revision = FC_ConfigurationRevision ();
    t.shutter = Sensors.shutter;
    t.flags = 1024U | (AutoBaro ? 2048U : 0U) | (FC_State.horizontal_valid ? 1U : 0U) |
              (FC_State.vertical_valid ? 2U : 0U) | (FC_Parameter (11) != 0 ? 4U : 0U) |
              (FC_Parameter (19) != 0 ? 8U : 0U) | (FC_Parameter (20) != 0 ? 16U : 0U) |
              (FC_State.range_age_ms <= 120 ? 32U : 0U) | (MagAccepted ? 64U : 0U) |
              (FC_State.mission_active ? 256U : 0U) | (AttitudeSeeded ? 512U : 0U) |
              ((uint16_t)PAA3905_InitFault () << 12);
    t.imu[0] = Sensors.ax;
    t.imu[1] = Sensors.ay;
    t.imu[2] = Sensors.az;
    t.imu[3] = Sensors.gx;
    t.imu[4] = Sensors.gy;
    t.imu[5] = Sensors.gz;
    t.mag[0] = Sensors.mx;
    t.mag[1] = Sensors.my;
    t.mag[2] = Sensors.mz;
    memcpy (t.pwm, motors, sizeof (motors));
    t.throttle = loops.axis[SpeedClimb].Out;
    t.gyro[0] = gx;
    t.gyro[1] = gy;
    t.gyro[2] = gz;
    t.acceleration[0] = ax;
    t.acceleration[1] = ay;
    t.acceleration[2] = az;
    t.mag_norm = FC_Parameter (12);
    t.declination = FC_Parameter (13);
    t.mag_flags = (FC_Parameter (11) != 0 ? 2U : 0U) | (MagAccepted ? 1U : 0U);
    for (uint16_t i = 0; i < 3; ++i) {
        t.mag_calibrated[i] = 0;
        if (group == 42)
            for (uint16_t j = 0; j < 3; ++j)
                t.mag_calibrated[i] += FC_Parameter ((uint16_t)(67 + i * 3 + j)) *
                                       ((float)t.mag[j] - FC_Parameter ((uint16_t)(64 + j)));
        PID_t *rate = &loops.axis[RateRoll + i], *angle = &loops.axis[AngleRoll + i],
              *velocity = &loops.axis[SpeedForward + i];
        t.rates[i * 3] = rate->Target;
        t.rates[i * 3 + 1] = rate->Actual;
        t.rates[i * 3 + 2] = rate->Out;
        t.angles[i * 3] = angle->Target;
        t.angles[i * 3 + 1] = angle->Actual;
        t.angles[i * 3 + 2] = angle->Out;
        float unit = i == 2 ? .01f : FlowUnitToMps;
        t.velocities[i * 3] = velocity->Target * unit;
        t.velocities[i * 3 + 1] = velocity->Actual * unit;
        t.velocities[i * 3 + 2] = velocity->Out;
    }
    t.squal = Sensors.quality;
    t.observation = Sensors.observation;
    t.motion = Sensors.motion;
    t.dx = Sensors.dx;
    t.dy = Sensors.dy;
    t.pressure = Sensors.pressure;
    t.temperature = Sensors.temperature;
    t.baro_height = BaroRelM;
    t.range = Sensors.range_m;
    return Telemetry_Pack (group, &t, payload, length, sample_ms);
}

static void receive_link (const uint8_t packet[32], uint8_t source) {
    uint32_t mask = lock_irq ();
    /* An unsent external reply owns only its own slot. Ordinary commands
     * (especially STOP) may still run and use the normal reply slot. */
    if (LinkPending || ReplyPending || (ExternalReplyPending && packet[2] == 9))
        ++LinkDrops;
    else {
        memcpy (LinkRequest, packet, 32);
        LinkPending = source;
    }
    unlock_irq (mask);
}

/* Only pipe 1 crosses the USB bridge. Keep cached replies in v1 format. */
static void link_foreground (uint32_t now) {
    uint8_t tx = NRF24L01_SendPoll (now), byte, packet[32];
    if (tx == 1)
        ++RadioSent;
    else if (tx)
        ++RadioErrors;
    if (ReplyPending || ExternalReplyPending) {
        uint8_t normal = ReplyPending != 0, source = normal ? ReplySource : ExternalReplySource,
                sent = 0;
        uint8_t *reply = normal ? LinkReply : ExternalReply;
        if (source == 1) {
            if (Serial_TryWrite (reply, 32)) sent = 1;
        } else if (!NRF24L01_IsBusy () && (source != 3 || !radio_rc_slot (now))) {
            memcpy (NRF24L01_TxAddress, source == 3 ? NRF24L01_PcAddress : NRF24L01_RxAddress, 5);
            memcpy (NRF24L01_TxPacket, reply, 32);
            if (source == 3) bridge_pack (NRF24L01_TxPacket);
            if (NRF24L01_SendStart (now)) sent = 1;
        }
        if (sent) {
            if (normal)
                ReplyPending = 0;
            else
                ExternalReplyPending = 0;
        }
    }
    for (unsigned i = 0; i < 64 && Serial_ReadRaw (&byte); ++i)
        if (FL_ReceiveByte (byte, packet)) receive_link (packet, 1);
}

static void link_tick (uint32_t now) {
    if (SaveResultPending) {
        FL_Complete (SaveSequence, SaveResultCode, now);
        SaveResultPending = 0;
    }
    if (LinkPending && !ReplyPending && !MaintenanceBusy && !Store_Busy) {
        uint8_t source = LinkPending;
        if (FC_NavigationActive () && LinkRequest[2] == 9) {
            uint8_t admission = FL_BeginExternal (LinkRequest, LinkReply, &ExternalJob, now);
            if (admission == FL_EXTERNAL_REPLY) {
                ReplySource = source;
                ReplyPending = 1;
            } else if (admission == FL_EXTERNAL_EXECUTE) {
                if (FC_NavigationExternal (ExternalJob.x, ExternalJob.y, ExternalJob.height,
                                           ExternalJob.variance, ExternalJob.sample_ms,
                                           ExternalJob.token))
                    ExternalPending = source;
                else if (FL_CompleteExternal (ExternalJob.token, 0, LinkReply, now)) {
                    ReplySource = source;
                    ReplyPending = 1;
                }
            }
        } else if (FL_ProcessOn (LinkRequest, LinkReply, now,
                                 flight.phase == PhaseStopped && ZeroMode != ZeroSample &&
                                     ZeroMode != ZeroWrite,
                                 source)) {
            ReplySource = source;
            ReplyPending = 1;
        }
        LinkPending = 0;
    }
}

static void stream_foreground (uint32_t now) {
    if (LinkPending || ReplyPending || ExternalReplyPending || MaintenanceBusy || Store_Busy)
        return;
    /* Leave the pending sample in its slot during a reply or RC receive window. */
    uint8_t busy = NRF24L01_IsBusy () || radio_rc_slot (now);
    uint32_t mask = lock_irq ();
    uint8_t source = FL_StreamTake (busy);
    unlock_irq (mask);
    if (!source) return;
    uint8_t packet[32];
    FL_StreamEncode (packet);
    if (source == 1) {
        if (!Serial_TryWrite (packet, 32)) ++LinkDrops;
    } else {
        memcpy (NRF24L01_TxAddress, NRF24L01_PcAddress, 5);
        memcpy (NRF24L01_TxPacket, packet, 32);
        bridge_pack (NRF24L01_TxPacket);
        if (!NRF24L01_SendStart (now)) ++LinkDrops;
    }
}

static void external_tick (uint32_t now) {
    uint8_t accepted;
    if (!ExternalPending || ExternalReplyPending ||
        !FC_NavigationExternalResult (ExternalJob.token, &accepted))
        return;
    if (FL_CompleteExternal (ExternalJob.token, accepted, ExternalReply, now)) {
        if (accepted && ExternalJob.heading) FC_Heading (ExternalJob.yaw, .04f, .04f);
        ExternalReplySource = ExternalPending;
        ExternalReplyPending = 1;
    }
    ExternalPending = 0;
}

static __attribute__ ((noinline)) void navigation_foreground (void) {
    uint32_t mask = lock_irq ();
    uint8_t begin = FC_NavigationBegin (FlightMillis);
    unlock_irq (mask);
    if (begin) {
        FC_NavigationCompute (); // TIM1 may preempt every phase, including fuse.
        mask = lock_irq ();
        FC_NavigationFinish (FlightMillis);
        unlock_irq (mask);
    }
}

/* Do not keep startup's configuration and journal temporaries on the
 * foreground stack for the lifetime of the control interrupt. */
static __attribute__ ((noinline)) void flight_initialize (void) {
    Perf_Init ();
    PWM_Init ();
    motors_off ();
    OLED_Init ();
    LED_Init ();
    Key_Init ();
    AD_Init ();
    NRF24L01_Init ();
    Serial_Init (G9_BENCH_CAPTURE ? 921600 : 115200);
    Serial_ChangeMode (2);
    PAA3905_Init ();
    SensorHub_Init ();
    ModuleExist = Sensors.range_ready && Sensors.flow_ready;
    FC_Init ();
    FL_Bind (Flight_ProtocolCommand, Flight_ProtocolTelemetry);
    FL_Init ();
    Store_Init ();
    LoadParam ();
    apply_controller_gains ();
    if (!FC_ProfileReady ()) flight.cause = CauseProfile;
#if !G9_BENCH_CAPTURE
    FC_EnableNavigationWorker ();
#endif
    if (!finite_value (RollTrim) || fabsf (RollTrim) > 10) RollTrim = 0;
    if (!finite_value (PitchTrim) || fabsf (PitchTrim) > 10) PitchTrim = 0;
    BatteryVoltage = AD_GetBatteryVoltage ();
    Timer_Init ();
}

/* VL53 uses PB10/11 exclusively. A full read can exceed one 1 ms tick.
 * Let TIM1 preempt the bus, and publish only complete, timestamped results. */
static volatile uint8_t range_due, range_result;
static uint8_t range_status;
static uint16_t range_mm;
static uint32_t range_stamp;

static void range_foreground (void) {
    if (!range_due || range_result) return;
    range_due = 0;
    uint32_t stamp = FlightMillis;
    uint16_t mm = 0;
    uint8_t status = 0;
    uint8_t result = SensorHub_Range (stamp, &mm, &status);
    if (!result) return;
    uint32_t mask = lock_irq ();
    range_stamp = stamp;
    range_mm = mm;
    range_status = status;
    range_result = result;
    unlock_irq (mask);
}

enum { BaroReadMs = 32, BaroFuseMs = 96 };

static IRQ_STAGE void baro_tick (uint32_t now) {
    static uint32_t fuse_ms;
    static float ref_pa, m_per_pa;

    LastBaroMs = now;
    if (!SensorHub_Baro (now)) return;

    /* Linearize at the first valid pressure for short indoor height changes. */
    if (!ref_pa) {
        ref_pa = Sensors.pressure;
        m_per_pa = (44330.0f / 5.255f) / ref_pa;
        fuse_ms = now - BaroFuseMs;
    }
    BaroRelM = (ref_pa - Sensors.pressure) * m_per_pa;

    /* Keep full-rate telemetry; adjacent pressure samples share slow drift. */
    if ((uint32_t)(now - fuse_ms) < BaroFuseMs) return;
    fuse_ms = now;
    FC_Barometer (BaroRelM, now);
}

static void range_tick (uint32_t now) {
    static uint16_t prev_mm;
    if (range_result == RangeFault || range_result == RangeInvalid) prev_mm = 0;
    if (range_result == RangeFault)
        ++Sensors.bus_errors;
    else if (range_result) {
        Sensors.range_status = range_status;
        if (range_result == RangeInvalid)
            ++Sensors.range_invalid;
        else if (now - range_stamp <= 16U) {
            /* Re-anchor barometric drift only after two consistent returns. */
            uint8_t stable = prev_mm && range_stamp != Sensors.range_ms &&
                             range_stamp - Sensors.range_ms <= 100U &&
                             abs ((int)prev_mm - range_mm) <= 30;
            prev_mm = (flight.phase == PhaseStopped || flight.launch_allowed) && range_mm >= 40 &&
                              range_mm <= 4000
                          ? range_mm
                          : 0;
            Sensors.range_m = range_mm * .001f;
            Sensors.range_ms = range_stamp;
            Sensors.sample_seen |= 2U;
            LaserHeight = Sensors.range_m * 100;
            if (range_mm)
                FC_BoardRange (Sensors.range_m, range_stamp, stable && prev_mm);
            else
                ++Sensors.range_invalid;
        }
    }
    range_result = 0;
    range_due = 1;
}

static void flight_foreground (void) {
    Perf_StackPoll ();
#if G9_BENCH_CAPTURE
    Capture_Foreground ();
    range_foreground ();
    return;
#endif
    static uint32_t display_ms, battery_ms;
    static uint8_t display_slice = 64;
    {
        uint32_t now = FlightMillis;
        link_foreground (now);
        if ((uint32_t)(now - battery_ms) >= 50U) {
            float v = AD_GetBatteryVoltage ();
            battery_ms = now;
            if (v > 0 && v < 6) BatteryVoltage += .2f * (v - BatteryVoltage);
        }
        if (NRF24L01_Receive () == 1) {
            ++RadioReceived;
            uint8_t id = NRF24L01_RxPacket[0];
            int8_t lh = (int8_t)NRF24L01_RxPacket[1], lv = (int8_t)NRF24L01_RxPacket[2];
            int8_t rh = (int8_t)NRF24L01_RxPacket[3], rv = (int8_t)NRF24L01_RxPacket[4];
            uint8_t key = NRF24L01_RxPacket[5];
            if (NRF24L01_RxPipe == 1 && bridge_unpack (NRF24L01_RxPacket)) {
                receive_link (NRF24L01_RxPacket, 3);
            }
            if (NRF24L01_RxPipe == 0 && (id == 0x10 || id == 0x11) && abs (lh) <= 100 &&
                abs (lv) <= 100 && abs (rh) <= 100 && abs (rv) <= 100 &&
                (key <= 8 || key == G9_RC_LASER || key == G9_RC_BARO ||
                 (key == G9_RC_ZERO && NRF24L01_RxPacket[6]))) {
                uint32_t mask = lock_irq ();
                uint32_t received = FlightMillis;
                if (RcRxSeen && (uint32_t)(received - LastRcReceivedMs) > RcRxGapMax)
                    RcRxGapMax = (uint32_t)(received - LastRcReceivedMs);
                ++RcReceived;
                LastRcReceivedMs = received;
                RcRxSeen = 1;
                RcLH = lh;
                RcLV = lv;
                RcRH = rh;
                RcRV = rv;
                RcKey = key;
                RcToken = NRF24L01_RxPacket[6];
                RcPending = 1;
                if (key == 2) EmergencyPending = 1;
                unlock_irq (mask);
                if (id == 0x11) {
                    float r, p, y, h, b;
                    int16_t t;
                    FlightSupervisor snapshot;
                    mask = lock_irq ();
                    r = Roll;
                    p = Pitch;
                    y = Yaw;
                    h = Height;
                    b = BatteryVoltage;
                    t = Throttle;
                    snapshot = flight;
                    unlock_irq (mask);
                    memcpy (NRF24L01_TxAddress, NRF24L01_RxAddress, 5);
                    memset (NRF24L01_TxPacket, 0, 32);
                    NRF24L01_TxPacket[0] = 0x12;
                    NRF24L01_TxPacket[1] = snapshot.mode;
                    memcpy (&NRF24L01_TxPacket[2], &t, 2);
                    memcpy (&NRF24L01_TxPacket[4], &b, 4);
                    memcpy (&NRF24L01_TxPacket[8], &r, 4);
                    memcpy (&NRF24L01_TxPacket[12], &p, 4);
                    memcpy (&NRF24L01_TxPacket[16], &y, 4);
                    memcpy (&NRF24L01_TxPacket[20], &h, 4);
                    NRF24L01_TxPacket[24] = ZeroMode;
                    NRF24L01_TxPacket[25] = ZeroToken;
                    NRF24L01_TxPacket[26] = flight_run (&snapshot);
                    NRF24L01_TxPacket[27] = 1 + AutoBaro;
                    NRF24L01_TxPacket[28] = G9_RC_PHASE_TAG;
                    NRF24L01_TxPacket[29] = snapshot.phase;
                    NRF24L01_TxPacket[30] = snapshot.cause;
                    NRF24L01_TxPacket[31] = (snapshot.stop << 4) | snapshot.selected;
                    NRF24L01_SendStart (now);
                }
            }
        }
        navigation_foreground ();
        stream_foreground (FlightMillis);
        range_foreground ();
        if (SavePending && flight.phase == PhaseStopped) {
            uint32_t mask = lock_irq ();
            if (flight.phase == PhaseStopped && SavePending) MaintenanceBusy = 1;
            unlock_irq (mask);
            if (MaintenanceBusy) {
                uint16_t prior[10];
                uint8_t zero = ZeroMode == ZeroWrite;
                if (zero) {
                    memcpy (prior, Store_Data + 1, sizeof (prior));
                    zero_store (&ZeroWin, Store_Data);
                } else {
                    memcpy (&Store_Data[7], &RollTrim, 4);
                    memcpy (&Store_Data[9], &PitchTrim, 4);
                }

                uint8_t saved = Store_SaveChecked ();
                mask = lock_irq ();
                SavePending = RcPending = 0;
                if (zero) {
                    if (saved)
                        LoadParam ();
                    else
                        memcpy (Store_Data + 1, prior, sizeof (prior));
                    zero_end (saved ? ZeroSaved : ZeroIO);
                    reset_controllers ();
                } else if (SaveNeedsResult) {
                    SaveResultCode = saved ? 0 : 10;
                    SaveResultPending = 1;
                    SaveNeedsResult = 0;
                }
                if (zero || FC_NavigationActive ()) {
                    FC_ResetEstimator ();
                    AttitudeSeeded = 0;
                }
                MaintenanceBusy = 0;
                unlock_irq (mask);
            }
        }
#if G9_ENABLE_LEGACY_MENU
        if (Key_Check (KEY_1, KEY_LONG) && flight.phase == PhaseStopped) {
            uint32_t mask = lock_irq ();
            if (flight.phase == PhaseStopped) {
                DebugFlag = 1;
                stop_flight ();
            }
            unlock_irq (mask);
            if (DebugFlag) {
                display_slice = 64;
                OLED_Clear ();
                Key_Clear ();
                DebugMode ();
                mask = lock_irq ();
                stop_flight ();
                RcSeen = RcPending = EmergencyPending = 0;
                AttitudeSeeded = 0;
                FC_ResetEstimator ();
                FL_Init ();
                Serial_ChangeMode (2);
                DebugFlag = 0;
                unlock_irq (mask);
            }
        }
#endif
        if (!NRF24L01_IsBusy () && !LinkPending && !ReplyPending && !ExternalReplyPending &&
            display_slice == 64U && (uint32_t)(now - display_ms) >= 200U) {
            StatusDisplayState display;
            char lines[4][17];
            uint32_t mask = lock_irq ();
            display.roll = Roll;
            display.pitch = Pitch;
            display.yaw = Yaw;
            display.height = Height * .01f;
            display.battery = BatteryVoltage;
            display.throttle = Throttle;
            display.imu_ready = Sensors.imu_ready;
            display.mission = FC_MissionStateText ();
            unlock_irq (mask);
            display_ms = now;
            LED_SetMode (1, flight.mode == MODE_STAB
                                ? LED_FLASH
                                : (flight.phase == PhaseStopped ? LED_OFF : LED_ON));
            LED_SetMode (2, flight.mode == MODE_ALT
                                ? LED_FLASH
                                : (flight.phase == PhaseStopped ? LED_OFF : LED_ON));
            LED_SetMode (3, flight.mode == MODE_POS
                                ? LED_FLASH
                                : (flight.phase == PhaseStopped ? LED_OFF : LED_ON));
            LED_SetMode (4, UnderVoltageFlag ? LED_FLASH : LED_OFF);
            StatusDisplay_Format (lines, &display);
            OLED_Clear ();
            for (uint8_t row = 0; row < 4; ++row)
                for (uint8_t col = 0; col < 16; ++col)
                    OLED_ShowChar ((int16_t)(col * 8U), (int16_t)(row * 16U), lines[row][col],
                                   OLED_8X16);
            display_slice = 0;
        }
        /* Keep the framebuffer stable until all slices finish. Link service and
         * the next foreground navigation pass can run between each 16 bytes. */
        if (display_slice < 64U && !NRF24L01_IsBusy () && !LinkPending && !ReplyPending &&
            !ExternalReplyPending)
            OLED_UpdateSlice (display_slice++);
    }
}

int main (void) {
    flight_initialize ();
    while (1) flight_foreground ();
}

void TIM1_UP_IRQHandler (void) {
    static uint8_t phase;
    static uint16_t low_count;
    static uint8_t deadline_misses;
    uint32_t started, now;
    if (TIM_GetITStatus (TIM1, TIM_IT_Update) != SET) return;
    TIM_ClearITPendingBit (TIM1, TIM_IT_Update);
    started = Perf_Begin ();
    now = FlightMillis;
    phase = (phase + 1U) & 7U;
    LED_Tick ();
    Key_Tick ();
#if G9_ENABLE_LEGACY_MENU
    if (DebugFlag) {
        DebugMode_Tick ();
        Perf_End (started, phase);
        return;
    }
#endif
    consume_remote (now);
    if (!FC_NavigationPoll (now)) {
        if (flight.phase != PhaseStopped) stop_for (StopNavAge);
        if (!MaintenanceBusy && !Store_Busy) {
            FC_ResetEstimator ();
            AttitudeSeeded = 0;
        }
    }
    external_tick (now);
    if (BatteryVoltage < FC_Parameter (15)) {
        if (low_count < 1000)
            ++low_count;
        else
            UnderVoltageFlag = 1;
    } else
        low_count = 0;
    if ((phase & 1U) == 0) {
        uint8_t fresh_imu = SensorHub_Imu (now);
        if (ZeroMode == ZeroSample) {
            int16_t raw[6] = {Sensors.ax, Sensors.ay, Sensors.az,
                              Sensors.gx, Sensors.gy, Sensors.gz};
            uint8_t step = fresh_imu ? zero_push (&ZeroWin, raw, now, AZOffset)
                                     : zero_reject (&ZeroWin, ZeroMissing, 0);
            if (step == ZeroMotion)
                zero_end (step);
            else if (step == ZeroWrite) {
                if (BatteryVoltage > FC_Parameter (14)) {
                    ZeroMode = ZeroWrite;
                    SavePending = 1;
                } else {
                    ZeroWin.reason = ZeroBattery;
                    zero_end (ZeroDenied);
                }
            }
        }
        if (fresh_imu) {
            AX = Sensors.ax;
            AY = Sensors.ay;
            AZ = Sensors.az;
            GX = Sensors.gx;
            GY = Sensors.gy;
            GZ = Sensors.gz;
            uint8_t acc_cal = FC_Parameter (19) != 0, gyro_cal = FC_Parameter (20) != 0;
            float v[6];
            v[0] = -(float)((int32_t)AY - (acc_cal ? 0 : AYOffset)) / 2048;
            v[1] = -(float)((int32_t)AX - (acc_cal ? 0 : AXOffset)) / 2048;
            v[2] = (float)((int32_t)AZ - (acc_cal ? 0 : AZOffset)) / 2048;
            v[3] = (float)((int32_t)GY - (gyro_cal ? 0 : GYOffset)) / 16 * DEG_TO_RAD;
            v[4] = (float)((int32_t)GX - (gyro_cal ? 0 : GXOffset)) / 16 * DEG_TO_RAD;
            v[5] = -(float)((int32_t)GZ - (gyro_cal ? 0 : GZOffset)) / 16 * DEG_TO_RAD;
            FC_CalibrateImu (v);
            rest_gyro (v, now);
            ax = v[0];
            ay = v[1];
            az = v[2];
            gx = v[3] * RAD_TO_DEG;
            gy = v[4] * RAD_TO_DEG;
            gz = v[5] * RAD_TO_DEG;
            FC_GyroSample (Sensors.imu_ms, v[3], v[4], v[5]);
            if (!AttitudeSeeded && ax * ax + ay * ay + az * az > .5f &&
                ax * ax + ay * ay + az * az < 1.5f) {
                AttWin.count = NavWin.count = 0;
                FC_SeedAttitude (ax, ay, az, 0);
                AttitudeSeeded = 1;
            }
            if (AttitudeSeeded) {
                imu_add (&AttWin, v, 6);
                imu_add (&NavWin, v, 3);
            }
        }
        if (!Sensors.imu_ready || (uint32_t)(now - Sensors.imu_ms) > 20U) stop_for (StopImu);
        targets (now);
        RateMs = now;
        rate_control ();
#if !G9_BENCH_CAPTURE
        uint8_t scope = FL_ScopeGroup ();
        if (scope) {
            float sample[3];
            if (scope < 56) {
                PID_t *p = &loops.axis[scope - 53];
                sample[0] = p->Target;
                sample[1] = p->Actual;
                sample[2] = p->Out;
            } else if (scope == 56) {
                sample[0] = Sensors.ax;
                sample[1] = Sensors.ay;
                sample[2] = Sensors.az;
            } else {
                sample[0] = Sensors.gx;
                sample[1] = Sensors.gy;
                sample[2] = Sensors.gz;
            }
            if (scope < 56 || (Sensors.imu_ms == now && (Sensors.sample_seen & 1)))
                FL_ScopeSample (now, sample);
        }
#endif
    }
    if ((phase & 3U) == 1 && AttWin.count) {
        AngleMs = now;
        attitude_control ();
    }
    if (phase == 1) FC_PrepGyro (now + 6U);
    if (phase == 5 && !(FC_NavigationActive () && LinkPending && LinkRequest[2] == 9))
        link_tick (now);
    if (phase == 3) {
        range_tick (now);
        if ((uint32_t)(now - LastBaroMs) >= BaroReadMs) {
            baro_tick (now);
        } else if ((uint32_t)(now - LastMagMs) >= 40U) {
            float dt = (now - LastMagMs) * .001f;
            LastMagMs = now;
            if (SensorHub_Mag (now))
                MagAccepted = FC_MagneticRaw (Sensors.mx, Sensors.my, Sensors.mz, dt);
        }
        FC_Refresh (now);
        Height = FC_State.height * 100;
        DownPos = Height;
        DownVel = FC_State.climb * 100;
        targets (now); /* Apply newly refreshed validity before the vertical PID. */
        if (flight_run (&flight) == STATE_RUNNING && flight.mode != MODE_STAB &&
            flight.phase != PhaseLimited &&
            (FC_State.vertical_valid || flight.phase == PhaseInertial)) {
            /* Downward bias while resting on the pad must not add thrust. */
            float climb = flight.phase == PhaseInertial && DownVel < 0 ? 0 : DownVel;
            int16_t ceiling =
                flight.launch_allowed ? (Throttle < LaunchMax - 4 ? Throttle + 4 : LaunchMax) : 100;
            Throttle = PID_Climb (&loops, climb, ceiling);
        }
    }
    if (phase == 7) {
        uint8_t gyroFresh =
            AttitudeSeeded && Sensors.imu_ready && (uint32_t)(now - Sensors.imu_ms) <= 20U;
        VelocityMs = now;
        float acc[3];
        if (imu_mean (&NavWin, acc, 3) && gyroFresh)
            FC_BoardPredict (acc[0], acc[1], acc[2], now, flight.phase == PhaseStopped);
        /* External acquisition may be newer than the last navigation state.
         * Process after prediction, before optical input; never retimestamp it. */
        if (FC_NavigationActive () && LinkPending && LinkRequest[2] == 9) link_tick (now);
        if (SensorHub_Flow (now)) {
            float dt = (float)Sensors.flow_interval_ms * .001f, rate[3];
            DeltaX = Sensors.dx;
            DeltaY = Sensors.dy;
            FlowSqual = Sensors.quality;
            if (gyroFresh &&
                FC_FlowGyro (Sensors.flow_ms, Sensors.flow_interval_ms, rate, rate + 1, rate + 2))
                FC_Flow (DeltaX, DeltaY, FlowSqual, Sensors.observation, Sensors.motion,
                         Sensors.shutter, dt, rate[0], rate[1], rate[2], Sensors.flow_ms);
            else
                FC_FlowGap ();
        } else
            FC_FlowGap ();
        if (!FC_NavigationSubmit (now) && flight.phase != PhaseStopped) stop_for (StopNavSubmit);
        /* MissionTick already refreshes the navigation snapshot. */
        if (flight_run (&flight) == STATE_RUNNING && FC_State.mission_active &&
            now - LastRcMs <= (uint32_t)FC_Parameter (16)) {
            FC_MissionTick (now, .008f, BatteryVoltage < FC_Parameter (14), UnderVoltageFlag);
            if (FC_State.stop_motors) stop_for (StopMission);
        } else {
            FC_Refresh (now);
            if (FC_State.mission_active) FC_StopMission ();
        }
        ForwardVel = FC_State.forward / FlowUnitToMps;
        RightVel = FC_State.right / FlowUnitToMps;
        targets (now);
        if (flight_run (&flight) == STATE_RUNNING && flight.mode == MODE_POS &&
            horizontal_control ()) {
            PID_Horizontal (&loops, ForwardVel, RightVel);
        }
        uint8_t descending = flight.mode == MODE_STAB ? LV <= 0 : loops.axis[SpeedClimb].Target < 0;
        uint8_t contact = !FC_State.mission_active && descending && FC_State.vertical_valid &&
                          Height < 6 && fabsf (DownVel) < 8 &&
                          (FC_State.range_age_ms > 120U || Sensors.range_m < .10f);
        enum StopCause stop = flight_contact (&flight, contact);
        if (stop != StopNone) stop_for (stop);
    }
    if ((uint32_t)(now - Sensors.mag_ms) > 120U) MagAccepted = 0;
    TimerCount = (uint16_t)(Perf.last_cycles / 72U);
    TimerCountMax = (uint16_t)(Perf.max_cycles / 72U);
#if G9_BENCH_CAPTURE
    /* Periodic diagnostic snapshots also expose failed initialization and held samples. */
    if ((phase & 1U) == 0) Capture_Push (now);
#endif
#if !G9_BENCH_CAPTURE
    /* The fastest stream period is 4 ms. Pack on the two attitude ticks. */
    if ((phase & 3U) == 1) {
        static uint8_t transitions, mode, cause;
        if (transitions != flight.transitions || mode != flight.mode || cause != flight.cause) {
            transitions = flight.transitions;
            mode = flight.mode;
            cause = flight.cause;
            FL_FlightChanged ();
        }
        StreamDrops += FL_StreamTick (now);
    }
#endif
    Perf_End (started, phase);
    if (flight_run (&flight) == STATE_RUNNING && Perf.last_cycles >= 72000U) {
        if (++deadline_misses >= 3U || Perf.last_cycles >= 144000U) stop_for (StopDeadline);
    } else
        deadline_misses = 0;
}
