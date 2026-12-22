#ifndef G9_PID_H
#define G9_PID_H
#include <stdint.h>

typedef struct {
    float Target;
    float Actual;
    float Out;

    float Kp;
    float Ki;
    float Kd;

    /* Integral contribution in output units. No division by Ki on a hot path. */
    float Integral;

    float OutMax;
    float OutMin;
    float PreviousActual;
    float Derivative;
    unsigned char Primed;
} PID_t;

#ifdef __cplusplus
extern "C" {
#endif
enum { ManualTilt = 15, ManualTiltRate = 4 * ManualTilt, FullSpeedUnits = 400 };
enum HorizontalMode { HorizontalAssist, HorizontalPosition, HorizontalWaypoint };
enum LoopId {
    RateRoll,
    RatePitch,
    RateYaw,
    AngleRoll,
    AnglePitch,
    AngleYaw,
    SpeedForward,
    SpeedRight,
    SpeedClimb,
    LoopCount
};

typedef struct {
    PID_t axis[LoopCount];
    float applied_kp[2], applied_ki[2]; /* last horizontal update, forward then right */
    uint8_t clipped;
    uint8_t pos_mode;
    float remainder[4]; /* fractional PWM carried for one motor only */
    float trim[2], trim_travel; /* slow part of the launch I term and total variation */
    uint8_t launch; /* bit per default rate axis, cleared once per flight */
} ControlBank;

void PID_Configure (ControlBank *loops, const float gains[27]);
void PID_ResetBank (ControlBank *loops, float heading_deg);
void PID_BeginLaunch (ControlBank *loops);
void PID_EndLaunch (ControlBank *loops);
void PID_Angles (ControlBank *loops, float roll_deg, float pitch_deg, float yaw_deg,
                 float yaw_stick);
void PID_Rates (ControlBank *loops, float gx, float gy, float gz, int16_t collective,
                int16_t pwm[4]);
void PID_Horizontal (ControlBank *loops, float forward, float right, uint8_t learn, float limit_deg);
int16_t PID_Climb (ControlBank *loops, float climb_cm_s, int16_t ceiling);
void PID_Init (PID_t *p);
void PID_Update (PID_t *p, float dt);
void PID_UpdateVel (PID_t *p);
void G9_PID_Track (PID_t *p, float applied, float dt);
#ifdef __cplusplus
}
#endif

#endif
