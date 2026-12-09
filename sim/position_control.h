#pragma once
// 位置控制：位置误差 -> 速度目标（飞控里目前没有这一层，是我们新增的）
// 坐标：场地坐标系，单位米；起点为原点，x 轴向前，y 轴向右
struct PositionControl {
    float Kp = 0.8f;        // 每差 1 米，速度目标增加 0.8 米每秒
    float VMax = 0.2f;      // 速度上限，开题报告的巡航速度约 0.2 米每秒

    float outVx = 0;        // 输出：x 方向速度目标 (m/s)
    float outVy = 0;        // 输出：y 方向速度目标 (m/s)

    // px,py 当前位置；tx,ty 目标位置
    void update(float px, float py, float tx, float ty);
};
