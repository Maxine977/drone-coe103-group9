#include "FlightMission.h"
#include <math.h>

FlightMission_t FlightMission;

float FlightMission_FlowToCmS(float rawFlowVelocity)
{
    return rawFlowVelocity * FLIGHT_FLOW_RAW_TO_CMS;
}

float FlightMission_CmSToFlow(float velocityCms)
{
    return velocityCms / FLIGHT_FLOW_RAW_TO_CMS;
}

static float FlightMission_Clamp(float value, float low, float high)
{
    if (value < low) {
        return low;
    }
    if (value > high) {
        return high;
    }
    return value;
}

float FlightMission_WaypointX(uint8_t index)
{
    static const float waypointX[4] = {
        FLIGHT_SIDE_CM, FLIGHT_SIDE_CM, 0.0f, 0.0f
    };
    if (index >= 4U) {
        return 0.0f;
    }
    return waypointX[index];
}

float FlightMission_WaypointY(uint8_t index)
{
    static const float waypointY[4] = {
        0.0f, FLIGHT_SIDE_CM, FLIGHT_SIDE_CM, 0.0f
    };
    if (index >= 4U) {
        return 0.0f;
    }
    return waypointY[index];
}

static void FlightMission_ResetOutputs(void)
{
    FlightMission.commandForward = 0.0f;
    FlightMission.commandRight = 0.0f;
    FlightMission.commandHeight = 0.0f;
}

static void FlightMission_UpdatePositionCommand(float height)
{
    float errorX;
    float errorY;
    float speed;
    float errorHeight;

    errorX = FlightMission.targetX - FlightMission.positionX;
    errorY = FlightMission.targetY - FlightMission.positionY;

    FlightMission.commandForward = FLIGHT_POSITION_KP * errorX;
    FlightMission.commandRight = FLIGHT_POSITION_KP * errorY;

    /* 水平合速度限幅，只缩短大小，不改变方向。 */
    speed = sqrtf(FlightMission.commandForward * FlightMission.commandForward +
                  FlightMission.commandRight * FlightMission.commandRight);
    if (speed > FLIGHT_SPEED_LIMIT_CMS) {
        FlightMission.commandForward *= FLIGHT_SPEED_LIMIT_CMS / speed;
        FlightMission.commandRight *= FLIGHT_SPEED_LIMIT_CMS / speed;
    }

    errorHeight = FlightMission.targetHeight - height;
    FlightMission.commandHeight =
        FlightMission_Clamp(FLIGHT_HEIGHT_KP * errorHeight,
                            -FLIGHT_HEIGHT_SPEED_LIMIT_CMS,
                            FLIGHT_HEIGHT_SPEED_LIMIT_CMS);
}

static void FlightMission_EnterFault(void)
{
    FlightMission.state = FLIGHT_FAULT;
    FlightMission.commandForward = 0.0f;
    FlightMission.commandRight = 0.0f;
    FlightMission.commandHeight = -FLIGHT_LAND_SPEED_CMS;
}

static uint8_t FlightMission_TrackingEnvelopeFault(void)
{
    float startX;
    float startY;
    float segmentX;
    float segmentY;
    float relativeX;
    float relativeY;
    float along;
    float cross;

    if (FlightMission.waypointIndex == 0U) {
        startX = 0.0f;
        startY = 0.0f;
    } else {
        startX = FlightMission_WaypointX(FlightMission.waypointIndex - 1U);
        startY = FlightMission_WaypointY(FlightMission.waypointIndex - 1U);
    }

    segmentX = FlightMission.targetX - startX;
    segmentY = FlightMission.targetY - startY;
    relativeX = FlightMission.positionX - startX;
    relativeY = FlightMission.positionY - startY;

    /*
     * 正方形每段长 500 cm，所以直接用 500 归一化，避免额外求平方根。
     * along 表示沿目标方向走了多远，cross 表示偏离这一段的距离。
     */
    along = (relativeX * segmentX + relativeY * segmentY) / FLIGHT_SIDE_CM;
    cross = fabsf((relativeX * segmentY - relativeY * segmentX) /
                  FLIGHT_SIDE_CM);

    if (along < -FLIGHT_SEGMENT_BACKTRACK_CM ||
        along > FLIGHT_SIDE_CM + FLIGHT_SEGMENT_OVERSHOOT_CM ||
        cross > FLIGHT_SEGMENT_CORRIDOR_CM) {
        return 1U;
    }
    return 0U;
}

static uint8_t FlightMission_DwellEnvelopeFault(void)
{
    float errorX = FlightMission.positionX - FlightMission.targetX;
    float errorY = FlightMission.positionY - FlightMission.targetY;
    float distance = sqrtf(errorX * errorX + errorY * errorY);

    return distance > FLIGHT_DWELL_ENVELOPE_CM;
}

void FlightMission_Init(void)
{
    FlightMission.state = FLIGHT_IDLE;
    FlightMission.active = 0U;
    FlightMission.waypointIndex = 0U;
    FlightMission.positionX = 0.0f;
    FlightMission.positionY = 0.0f;
    FlightMission.targetX = 0.0f;
    FlightMission.targetY = 0.0f;
    FlightMission.targetHeight = FLIGHT_HEIGHT_CM;
    FlightMission.dwellTimer = 0.0f;
    FlightMission.confirmTimer = 0.0f;
    FlightMission.segmentTimer = 0.0f;
    FlightMission.totalTimer = 0.0f;
    FlightMission.biasForward = 0.0f;
    FlightMission.biasRight = 0.0f;
    FlightMission.calibrationForwardSum = 0.0f;
    FlightMission.calibrationRightSum = 0.0f;
    FlightMission.calibrationTimer = 0.0f;
    FlightMission.flowInvalidTimer = 0.0f;
    FlightMission_ResetOutputs();
}

void FlightMission_Start(void)
{
    FlightMission_Init();
    FlightMission.state = FLIGHT_TAKEOFF;
    FlightMission.active = 1U;
}

void FlightMission_Stop(void)
{
    FlightMission.active = 0U;
    FlightMission.state = FLIGHT_IDLE;
    FlightMission_ResetOutputs();
}

void FlightMission_Update(float forwardVelocityCms, float rightVelocityCms,
                          float height, uint8_t flowValid, float dt)
{
    float distanceToTarget;
    float horizontalSpeed;
    float correctedForwardVelocity;
    float correctedRightVelocity;

    if (!FlightMission.active) {
        FlightMission_ResetOutputs();
        return;
    }

    /*
     * 正常调用周期是 8 ms。异常 dt 直接忽略，避免一次错误积分把位置
     * 拉飞；随后由调用方继续提供固定 8 ms 周期。
     */
    if (!(dt > 0.0f) || dt > 0.05f) {
        return;
    }

    FlightMission.totalTimer += dt;
    FlightMission.segmentTimer += dt;

    if (FlightMission.state != FLIGHT_FAULT &&
        FlightMission.totalTimer > FLIGHT_TOTAL_TIMEOUT_S) {
        FlightMission_EnterFault();
        return;
    }

    /*
     * 低质量光流不再继续积分，也不输出新的水平目标。短暂丢帧允许恢复，
     * 持续超过 0.3 s 就自动降落，避免拿坏数据继续控制。
     */
    if (!flowValid) {
        FlightMission.flowInvalidTimer += dt;
        if (FlightMission.state == FLIGHT_TAKEOFF ||
            FlightMission.state == FLIGHT_TRACK ||
            FlightMission.state == FLIGHT_DWELL) {
            FlightMission_UpdatePositionCommand(height);
            FlightMission.commandForward = 0.0f;
            FlightMission.commandRight = 0.0f;
            if (FlightMission.flowInvalidTimer >=
                FLIGHT_FLOW_INVALID_TIMEOUT_S) {
                FlightMission_EnterFault();
            }
            return;
        }
    } else {
        FlightMission.flowInvalidTimer = 0.0f;
    }

    correctedForwardVelocity = forwardVelocityCms - FlightMission.biasForward;
    correctedRightVelocity = rightVelocityCms - FlightMission.biasRight;

    /*
     * 零偏采样完成后才开始积分。采样期间只保持目标高度，不让起飞时的
     * 假速度积累成几米位置误差。
     */
    if (FlightMission.state == FLIGHT_TRACK ||
        FlightMission.state == FLIGHT_DWELL) {
        FlightMission.positionX += correctedForwardVelocity * dt;
        FlightMission.positionY += correctedRightVelocity * dt;
    }

    switch (FlightMission.state) {
    case FLIGHT_TAKEOFF:
        FlightMission.targetX = 0.0f;
        FlightMission.targetY = 0.0f;
        FlightMission.targetHeight = FLIGHT_HEIGHT_CM;
        FlightMission_UpdatePositionCommand(height);

        if (fabsf(height - FLIGHT_HEIGHT_CM) <= FLIGHT_ARRIVE_HEIGHT_CM) {
            FlightMission.calibrationForwardSum +=
                forwardVelocityCms * dt;
            FlightMission.calibrationRightSum +=
                rightVelocityCms * dt;
            FlightMission.calibrationTimer += dt;
        }

        if (FlightMission.calibrationTimer >= FLIGHT_ZERO_SAMPLE_S) {
            FlightMission.biasForward =
                FlightMission.calibrationForwardSum /
                FlightMission.calibrationTimer;
            FlightMission.biasRight =
                FlightMission.calibrationRightSum /
                FlightMission.calibrationTimer;

            if (fabsf(FlightMission.biasForward) >
                    FLIGHT_MAX_FLOW_BIAS_CMS ||
                fabsf(FlightMission.biasRight) >
                    FLIGHT_MAX_FLOW_BIAS_CMS) {
                FlightMission_EnterFault();
                return;
            }

            FlightMission.positionX = 0.0f;
            FlightMission.positionY = 0.0f;
            FlightMission.waypointIndex = 0U;
            FlightMission.segmentTimer = 0.0f;
            FlightMission.confirmTimer = 0.0f;
            FlightMission.state = FLIGHT_TRACK;
        }
        break;

    case FLIGHT_TRACK:
        FlightMission.targetX =
            FlightMission_WaypointX(FlightMission.waypointIndex);
        FlightMission.targetY =
            FlightMission_WaypointY(FlightMission.waypointIndex);
        FlightMission.targetHeight = FLIGHT_HEIGHT_CM;

        if (fabsf(FlightMission.positionX) > FLIGHT_POSITION_LIMIT_CM ||
            fabsf(FlightMission.positionY) > FLIGHT_POSITION_LIMIT_CM ||
            FlightMission_TrackingEnvelopeFault()) {
            FlightMission_EnterFault();
            return;
        }
        FlightMission_UpdatePositionCommand(height);

        distanceToTarget =
            sqrtf((FlightMission.targetX - FlightMission.positionX) *
                  (FlightMission.targetX - FlightMission.positionX) +
                  (FlightMission.targetY - FlightMission.positionY) *
                  (FlightMission.targetY - FlightMission.positionY));
        horizontalSpeed =
            sqrtf(correctedForwardVelocity * correctedForwardVelocity +
                  correctedRightVelocity * correctedRightVelocity);

        if (distanceToTarget <= FLIGHT_ARRIVE_XY_CM &&
            fabsf(height - FLIGHT_HEIGHT_CM) <= FLIGHT_ARRIVE_HEIGHT_CM &&
            horizontalSpeed <= FLIGHT_ARRIVE_SPEED_CMS) {
            FlightMission.confirmTimer += dt;
        } else {
            FlightMission.confirmTimer = 0.0f;
        }

        if (FlightMission.confirmTimer >= FLIGHT_ARRIVE_CONFIRM_S) {
            FlightMission.dwellTimer = 0.0f;
            FlightMission.state = FLIGHT_DWELL;
        } else if (FlightMission.segmentTimer > FLIGHT_SEGMENT_TIMEOUT_S) {
            FlightMission_EnterFault();
        }
        break;

    case FLIGHT_DWELL:
        FlightMission.targetX =
            FlightMission_WaypointX(FlightMission.waypointIndex);
        FlightMission.targetY =
            FlightMission_WaypointY(FlightMission.waypointIndex);
        FlightMission.targetHeight = FLIGHT_HEIGHT_CM;

        if (fabsf(FlightMission.positionX) > FLIGHT_POSITION_LIMIT_CM ||
            fabsf(FlightMission.positionY) > FLIGHT_POSITION_LIMIT_CM ||
            FlightMission_DwellEnvelopeFault()) {
            FlightMission_EnterFault();
            return;
        }
        FlightMission_UpdatePositionCommand(height);

        FlightMission.dwellTimer += dt;
        if (FlightMission.dwellTimer >= FLIGHT_DWELL_S) {
            FlightMission.waypointIndex++;
            FlightMission.confirmTimer = 0.0f;
            FlightMission.segmentTimer = 0.0f;
            if (FlightMission.waypointIndex >= 4U) {
                FlightMission.state = FLIGHT_LAND;
            } else {
                FlightMission.state = FLIGHT_TRACK;
            }
        }
        break;

    case FLIGHT_LAND:
        FlightMission.targetX = 0.0f;
        FlightMission.targetY = 0.0f;
        FlightMission.targetHeight = 0.0f;
        FlightMission.commandForward = 0.0f;
        FlightMission.commandRight = 0.0f;
        FlightMission.commandHeight = -FLIGHT_LAND_SPEED_CMS;
        if (height <= 2.5f) {
            FlightMission.state = FLIGHT_DONE;
        }
        break;

    case FLIGHT_DONE:
        FlightMission.commandForward = 0.0f;
        FlightMission.commandRight = 0.0f;
        FlightMission.commandHeight = -FLIGHT_LAND_SPEED_CMS;
        break;

    case FLIGHT_FAULT:
        FlightMission.commandForward = 0.0f;
        FlightMission.commandRight = 0.0f;
        FlightMission.commandHeight = -FLIGHT_LAND_SPEED_CMS;
        break;

    default:
        FlightMission_Stop();
        break;
    }
}

uint8_t FlightMission_IsActive(void)
{
    return FlightMission.active;
}

const char *FlightMission_StateText(void)
{
    switch (FlightMission.state) {
    case FLIGHT_TAKEOFF: return "TAKEOFF";
    case FLIGHT_TRACK:   return "TRACK";
    case FLIGHT_DWELL:   return "DWELL";
    case FLIGHT_LAND:    return "LAND";
    case FLIGHT_DONE:    return "DONE";
    case FLIGHT_FAULT:   return "FAULT";
    default:             return "IDLE";
    }
}
