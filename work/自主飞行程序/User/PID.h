#ifndef G9_PID_H
#define G9_PID_H

typedef struct {
    float Target;
    float Actual;
    float Out;

    float Kp;
    float Ki;
    float Kd;

    float Error0;
    float Error1;
    float ErrorInt;

    float OutMax;
    float OutMin;
    float PreviousActual;
    float Derivative;
    unsigned char Primed;
} PID_t;

#ifdef __cplusplus
extern "C" {
#endif
void PID_Init (PID_t *p);
void PID_Update (PID_t *p, float dt);
void PID_UpdateVel (PID_t *p);
void G9_PID_Track (PID_t *p, float applied, float dt);
#ifdef __cplusplus
}
#endif

#endif
