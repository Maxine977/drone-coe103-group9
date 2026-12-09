#include "position_control.h"
#include <cmath>

void PositionControl::update(float px, float py, float tx, float ty) {
    float ex = tx - px;                 // 位置误差
    float ey = ty - py;

    float vx = Kp * ex;                 // 误差越大，要求飞得越快
    float vy = Kp * ey;

    float speed = std::sqrt(vx * vx + vy * vy);
    if (speed > VMax) {                 // 限速：方向不变，只把速度缩到上限
        vx = vx * VMax / speed;
        vy = vy * VMax / speed;
    }

    outVx = vx;
    outVy = vy;
}
