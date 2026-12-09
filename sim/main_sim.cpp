// 仿真主程序：把任务状态机、位置控制、假飞机连起来，跑完整个正方形任务
// 输出：屏幕打印每次状态切换；output.csv 每 0.1 秒记录一行
#include <cstdio>
#include <cmath>
#include <cstdlib>
#include "pid.h"
#include "position_control.h"
#include "mission.h"
#include "drone_model.h"
#include "flow_model.h"

// PID 自检：用飞控 main.c 里向前速度 PID 的参数，和手算结果对比
static bool pidSelfCheck() {
    PID p;
    p.Kp = 0.20f; p.Ki = 0.05f; p.Kd = 0.0f; p.OutMax = 10; p.OutMin = -10;
    p.init();

    // 第 1 步：误差 10，积分 10*0.008=0.08，输出 0.2*10 + 0.05*0.08 = 2.004
    p.Target = 10; p.Actual = 0;
    p.update(0.008f);
    float out1 = p.Out;                 // 记下第 1 步的真实输出
    bool ok1 = std::fabs(out1 - 2.004f) < 1e-4f;

    // 第 2 步：误差 100，输出约 20.04，超过上限 10，应被截断为 10
    p.Target = 100;
    p.update(0.008f);
    float out2 = p.Out;
    bool ok2 = (out2 == 10.0f);

    std::printf("PID self-check: step1 out=%.4f (expect 2.0040) %s, step2 out=%.2f (expect 10.00) %s\n",
                out1, ok1 ? "OK" : "FAIL", out2, ok2 ? "OK" : "FAIL");
    return ok1 && ok2;
}

// 用法：sim.exe [输出csv] [比例误差] [噪声m/s] [漂移强度] [随机种子]
// 例如：sim.exe flow.csv 0.03 0.02 0.01 1
// 不带参数 = 光流完美（和模块 3 的结果一样）
int main(int argc, char** argv) {
    const char* outPath = (argc > 1) ? argv[1] : "output.csv";
    FlowModel flow;
    if (argc > 2) flow.scale = (float)std::atof(argv[2]);
    if (argc > 3) flow.noiseStd = (float)std::atof(argv[3]);
    if (argc > 4) flow.biasWalk = (float)std::atof(argv[4]);
    const unsigned seed = (argc > 5) ? (unsigned)std::atoi(argv[5]) : 1u;
    flow.init(seed);
    std::printf("flow model: scale=%.3f noise=%.3f m/s biasWalk=%.4f seed=%u\n",
                flow.scale, flow.noiseStd, flow.biasWalk, seed);

    bool pidOk = pidSelfCheck();

    const float dt = 0.01f;             // 仿真步长 0.01 秒
    const float tMax = 400.0f;          // 最长仿真 400 秒，超时算失败
    const int steps = (int)(tMax / dt);

    DroneModel drone;
    PositionControl pos;
    Mission mission;

    FILE* f = std::fopen(outPath, "w");
    if (!f) {
        std::printf("cannot open %s\n", outPath);
        return 1;
    }
    // x,y,z 是真实位置（评分用）；ex,ey 是控制器自己以为的位置
    std::fprintf(f, "t,state,wp,x,y,z,vx,vy,tx,ty,tz,ex,ey\n");

    mission.start();
    MissionState last = MissionState::IDLE;
    float t = 0;

    for (int k = 0; k <= steps; ++k) {
        t = k * dt;

        // 1. 任务状态机：只能用光流估计的位置和速度（高度假设测得准）
        mission.update(flow.estX, flow.estY, drone.z, flow.speed(), dt);

        if (mission.state != last) {    // 状态切换时打印：真实位置和"自以为"的位置
            std::printf("t=%7.2fs  %-8s wp=%d  true=(%5.2f, %5.2f, %4.2f)  est=(%5.2f, %5.2f)\n",
                        t, mission.stateName(), mission.wpIndex, drone.x, drone.y, drone.z,
                        flow.estX, flow.estY);
            last = mission.state;
        }

        if (k % 10 == 0 || mission.state == MissionState::DONE) {   // 每 0.1 秒记录一行
            std::fprintf(f, "%.2f,%s,%d,%.4f,%.4f,%.4f,%.4f,%.4f,%.2f,%.2f,%.2f,%.4f,%.4f\n",
                         t, mission.stateName(), mission.wpIndex,
                         drone.x, drone.y, drone.z, drone.vx, drone.vy,
                         mission.tx, mission.ty, mission.tz, flow.estX, flow.estY);
        }

        if (mission.state == MissionState::DONE) break;

        // 2. 位置控制：用估计位置算速度目标
        pos.update(flow.estX, flow.estY, mission.tx, mission.ty);

        // 3. 假飞机按指令运动，光流再测它的真实速度并累加
        drone.update(pos.outVx, pos.outVy, mission.tz, dt);
        flow.update(drone.vx, drone.vy, dt);
    }

    std::fclose(f);

    bool done = (mission.state == MissionState::DONE);
    std::printf("result: %s, total time %.1f s, csv: %s\n",
                done ? "MISSION COMPLETE" : "TIMEOUT", t, outPath);
    return (done && pidOk) ? 0 : 2;
}
