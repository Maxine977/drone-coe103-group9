#pragma once
// 简化飞机模型：接收速度指令，更新位置，让仿真能跑起来
// 坐标：x 向前，y 向右（米）；z 是离地高度，向上为正（米）
struct DroneModel {
    float x = 0, y = 0, z = 0;          // 位置
    float vx = 0, vy = 0, vz = 0;       // 速度
    float tau = 0.5f;                   // 响应时间常数：速度大约用 0.5 秒追上指令
    float Kz = 1.0f;                    // 高度误差 -> 升降速度的系数
    float climbMax = 0.5f;              // 升降速度上限 (m/s)

    // cmdVx,cmdVy 水平速度指令；targetZ 目标高度；dt 时间间隔（秒）
    void update(float cmdVx, float cmdVy, float targetZ, float dt);
    float speed() const;                // 水平速度大小
};
