#pragma once
// 光流传感器模型：测出的速度带"比例误差 + 噪声 + 慢慢漂移的偏差"，
// 控制器看到的位置 = 把测出的速度一点点累加起来（和真机方案一致）。
// 三个误差全为 0 时，估计位置等于真实位置。
#include <random>

struct FlowModel {
    // 误差参数（都是假设值，不是实测值，需用真机数据校准）
    float scale = 0;                    // 比例误差：0.03 表示测出的速度比真实大 3%
    float noiseStd = 0;                 // 每次测量的随机噪声标准差 (m/s)
    float biasWalk = 0;                 // 偏差漂移强度 (m/s 每根号秒)，越大漂得越快

    // 输出
    float estX = 0, estY = 0;           // 控制器认为自己所在的位置（累加得到）
    float measVx = 0, measVy = 0;       // 本次测出的速度
    float biasX = 0, biasY = 0;         // 当前偏差（仅用于记录）

    void init(unsigned seed);           // 设定随机数种子，同一种子结果完全相同
    // trueVx,trueVy：飞机真实速度；dt：时间间隔
    void update(float trueVx, float trueVy, float dt);
    float speed() const;                // 测出的水平速度大小

private:
    std::mt19937 rng_;
    float gauss();                      // 均值 0、标准差 1 的随机数
};
