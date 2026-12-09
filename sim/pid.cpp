#include "pid.h"

void PID::init() {
    Target = 0;
    Actual = 0;
    Out = 0;
    Error0 = 0;
    Error1 = 0;
    ErrorInt = 0;
}

void PID::update(float dt) {
    Error1 = Error0;
    Error0 = Target - Actual;           // 误差 = 目标 - 实际

    if (Ki != 0) {
        ErrorInt += Error0 * dt;        // 积分：误差随时间累加
    } else {
        ErrorInt = 0;
    }

    Out = Kp * Error0 + Ki * ErrorInt + Kd * (Error0 - Error1) / dt;

    if (Out > OutMax) Out = OutMax;     // 输出限幅
    if (Out < OutMin) Out = OutMin;
}
