#pragma once
// 任务状态机：起飞 -> 依次飞到 4 个节点并停留 -> 降落
enum class MissionState { IDLE, TAKEOFF, TRACK, DWELL, LAND, DONE };

struct Mission {
    // 任务参数（开题报告的初始讨论值，待教师确认）
    float cruiseHeight = 0.477f;        // 巡航高度 47.7 cm (m)
    float side = 5.0f;                  // 正方形边长 (m)
    float epsP = 0.15f;                 // 到点：水平距离阈值 (m)
    float epsH = 0.10f;                 // 到点：高度误差阈值 (m)
    float epsV = 0.05f;                 // 到点：水平速度阈值 (m/s)
    float confirmTime = 0.5f;           // 条件需连续满足的时间 (s)
    float dwellTime = 2.0f;             // 每个节点停留时间 (s)

    static const int kWpCount = 4;      // 节点数，最后一个回到起点

    MissionState state = MissionState::IDLE;
    int wpIndex = 0;                    // 当前要去的节点编号
    float timer = 0;                    // 停留计时
    float confirmTimer = 0;             // 到点确认计时

    // 输出：当前水平目标点和高度目标
    float tx = 0, ty = 0, tz = 0;

    void start();                       // 开始任务
    // px,py,pz 当前位置；speed 当前水平速度；dt 时间间隔
    void update(float px, float py, float pz, float speed, float dt);
    float wpX(int i) const;
    float wpY(int i) const;
    const char* stateName() const;
};
