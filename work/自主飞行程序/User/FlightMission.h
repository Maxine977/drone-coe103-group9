#ifndef __FLIGHT_MISSION_H
#define __FLIGHT_MISSION_H

#include <stdint.h>

/*
 * 自主正方形任务。
 *
 * 单位统一：
 *   位置、高度：cm
 *   任务输入、输出速度：cm/s
 *   时间：s
 *
 * 本模块只产生速度和高度目标，不直接控制电机。
 */

#define FLIGHT_HEIGHT_CM                 47.7f
#define FLIGHT_SIDE_CM                  500.0f

#define FLIGHT_POSITION_KP                0.8f
#define FLIGHT_SPEED_LIMIT_CMS           20.0f
#define FLIGHT_HEIGHT_KP                  0.8f
#define FLIGHT_HEIGHT_SPEED_LIMIT_CMS    15.0f
#define FLIGHT_LAND_SPEED_CMS            50.0f

#define FLIGHT_ARRIVE_XY_CM              15.0f
#define FLIGHT_ARRIVE_HEIGHT_CM          10.0f
#define FLIGHT_ARRIVE_SPEED_CMS           5.0f
#define FLIGHT_ARRIVE_CONFIRM_S           0.5f
#define FLIGHT_DWELL_S                    2.0f

/*
 * 原固件 ForwardVel/RightVel 和速度环使用的是 PAA3905 处理链内部单位。
 * 乘以该系数后才是 cm/s；任务模块只接收物理单位，main.c 负责两次换算。
 */
#define FLIGHT_FLOW_RAW_TO_CMS             0.266493f
#define FLIGHT_FLOW_MIN_SQUAL                 25U

/* 起飞到目标高度后，静止采样 1 s，扣掉固定的光流速度零偏。 */
#define FLIGHT_ZERO_SAMPLE_S                1.0f
#define FLIGHT_MAX_FLOW_BIAS_CMS             5.0f
#define FLIGHT_FLOW_INVALID_TIMEOUT_S        0.3f

/* 每段允许的制动余量和横向偏差，不再等到估计位置到 12 m 才处理。 */
#define FLIGHT_SEGMENT_CORRIDOR_CM          50.0f
#define FLIGHT_SEGMENT_OVERSHOOT_CM         25.0f
#define FLIGHT_SEGMENT_BACKTRACK_CM         20.0f
#define FLIGHT_DWELL_ENVELOPE_CM            40.0f
#define FLIGHT_POSITION_LIMIT_CM           600.0f

#define FLIGHT_SEGMENT_TIMEOUT_S            40.0f
#define FLIGHT_TOTAL_TIMEOUT_S             160.0f

typedef enum {
    FLIGHT_IDLE = 0,
    FLIGHT_TAKEOFF,
    FLIGHT_TRACK,
    FLIGHT_DWELL,
    FLIGHT_LAND,
    FLIGHT_DONE,
    FLIGHT_FAULT
} FlightMissionState;

typedef struct {
    FlightMissionState state;
    uint8_t active;
    uint8_t waypointIndex;

    /* 光流速度积分得到的位置，起点为 0,0 */
    float positionX;
    float positionY;

    float targetX;
    float targetY;
    float targetHeight;

    /* 输出给原飞控速度环，单位 cm/s；高度正方向向上 */
    float commandForward;
    float commandRight;
    float commandHeight;

    /* 光流静止零偏，单位 cm/s；任务位置已扣除该零偏。 */
    float biasForward;
    float biasRight;
    float calibrationForwardSum;
    float calibrationRightSum;
    float calibrationTimer;
    float flowInvalidTimer;

    float dwellTimer;
    float confirmTimer;
    float segmentTimer;
    float totalTimer;
} FlightMission_t;

extern FlightMission_t FlightMission;

void FlightMission_Init(void);
void FlightMission_Start(void);
void FlightMission_Stop(void);
void FlightMission_Update(float forwardVelocityCms, float rightVelocityCms,
                          float height, uint8_t flowValid, float dt);

float FlightMission_FlowToCmS(float rawFlowVelocity);
float FlightMission_CmSToFlow(float velocityCms);

uint8_t FlightMission_IsActive(void);
const char *FlightMission_StateText(void);
float FlightMission_WaypointX(uint8_t index);
float FlightMission_WaypointY(uint8_t index);

#endif
