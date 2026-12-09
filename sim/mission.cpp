#include "mission.h"
#include <cmath>

// 节点顺序：(side,0) -> (side,side) -> (0,side) -> (0,0)
float Mission::wpX(int i) const {
    static const float k[kWpCount] = {1, 1, 0, 0};
    return k[i] * side;
}
float Mission::wpY(int i) const {
    static const float k[kWpCount] = {0, 1, 1, 0};
    return k[i] * side;
}

void Mission::start() {
    state = MissionState::TAKEOFF;
    wpIndex = 0;
    timer = 0;
    confirmTimer = 0;
}

void Mission::update(float px, float py, float pz, float speed, float dt) {
    switch (state) {
    case MissionState::IDLE:
        tx = 0; ty = 0; tz = 0;
        break;

    case MissionState::TAKEOFF:         // 原地爬升到巡航高度
        tx = 0; ty = 0; tz = cruiseHeight;
        if (std::fabs(pz - cruiseHeight) <= epsH) {
            state = MissionState::TRACK;
            wpIndex = 0;
            confirmTimer = 0;
        }
        break;

    case MissionState::TRACK: {         // 飞向当前节点
        tx = wpX(wpIndex); ty = wpY(wpIndex); tz = cruiseHeight;
        float dx = tx - px, dy = ty - py;
        float dist = std::sqrt(dx * dx + dy * dy);
        bool arrived = dist <= epsP && std::fabs(pz - cruiseHeight) <= epsH && speed <= epsV;
        if (arrived) confirmTimer += dt; else confirmTimer = 0;   // 必须连续满足
        if (confirmTimer >= confirmTime) {
            state = MissionState::DWELL;
            timer = 0;
        }
        break;
    }

    case MissionState::DWELL:           // 在节点上停留
        tx = wpX(wpIndex); ty = wpY(wpIndex); tz = cruiseHeight;
        timer += dt;
        if (timer >= dwellTime) {
            wpIndex++;
            confirmTimer = 0;
            state = (wpIndex >= kWpCount) ? MissionState::LAND : MissionState::TRACK;
        }
        break;

    case MissionState::LAND:            // 在起点上方下降
        tx = 0; ty = 0; tz = 0;
        if (pz <= 0.03f) state = MissionState::DONE;
        break;

    case MissionState::DONE:
        tx = 0; ty = 0; tz = 0;
        break;
    }
}

const char* Mission::stateName() const {
    switch (state) {
    case MissionState::IDLE: return "IDLE";
    case MissionState::TAKEOFF: return "TAKEOFF";
    case MissionState::TRACK: return "TRACK";
    case MissionState::DWELL: return "DWELL";
    case MissionState::LAND: return "LAND";
    default: return "DONE";
    }
}
