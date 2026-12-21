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
} ControlBank;

void PID_Configure (ControlBank *loops, const float gains[27]);
void PID_ResetBank (ControlBank *loops, float heading_deg);
void PID_Angles (ControlBank *loops, float roll_deg, float pitch_deg, float yaw_deg,
                 float yaw_stick);
void PID_Rates (ControlBank *loops, float gx, float gy, float gz, int16_t collective,
                int16_t pwm[4]);
void PID_Horizontal (ControlBank *loops, float forward, float right);
int16_t PID_Climb (ControlBank *loops, float climb_cm_s, int16_t ceiling);
void PID_Init (PID_t *p);
void PID_Update (PID_t *p, float dt);
void PID_UpdateVel (PID_t *p);
void G9_PID_Track (PID_t *p, float applied, float dt);
#ifdef __cplusplus
}
#endif

#endif
