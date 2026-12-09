#pragma once
// PID 控制器：逻辑与飞控 PID.c 完全一致，只是改写成 C++
struct PID {
    float Kp = 0, Ki = 0, Kd = 0;       // 比例、积分、微分系数
    float OutMax = 0, OutMin = 0;       // 输出上下限
    float Target = 0, Actual = 0;       // 目标值、实际值
    float Out = 0;                      // 输出
    float Error0 = 0, Error1 = 0;       // 本次误差、上次误差
    float ErrorInt = 0;                 // 误差累加（积分）

    void init();                        // 清零
    void update(float dt);              // 计算一次，dt 为时间间隔（秒）
};
