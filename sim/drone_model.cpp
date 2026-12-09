#include "drone_model.h"
#include <cmath>

void DroneModel::update(float cmdVx, float cmdVy, float targetZ, float dt) {
    // 一阶响应：实际速度每一步向指令速度靠近一点
    vx += (cmdVx - vx) * dt / tau;
    vy += (cmdVy - vy) * dt / tau;

    // 高度：误差越大升降越快，但有上限
    float vzCmd = Kz * (targetZ - z);
    if (vzCmd > climbMax) vzCmd = climbMax;
    if (vzCmd < -climbMax) vzCmd = -climbMax;
    vz += (vzCmd - vz) * dt / tau;

    x += vx * dt;
    y += vy * dt;
    z += vz * dt;

    if (z < 0) {                        // 不能钻到地下
        z = 0;
        if (vz < 0) vz = 0;
    }
}

float DroneModel::speed() const {
    return std::sqrt(vx * vx + vy * vy);
}
