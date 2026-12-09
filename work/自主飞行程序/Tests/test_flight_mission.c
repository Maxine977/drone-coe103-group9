#include "../User/FlightMission.h"

#include <math.h>
#include <stdio.h>

static int run_mission(float initialHeight)
{
    float height = initialHeight;
    float x = 0.0f;
    float y = 0.0f;
    float vx;
    float vy;
    int step;
    unsigned int seen;
    int passed;

    FlightMission_Start();
    seen = 1U << (unsigned int)FlightMission.state;
    for (step = 0; step < 16000; ++step) {
        vx = FlightMission.commandForward;
        vy = FlightMission.commandRight;
        x += vx * 0.01f;
        y += vy * 0.01f;
        height += FlightMission.commandHeight * 0.01f;
        if (height < 0.0f) {
            height = 0.0f;
        }

        FlightMission_Update(vx, vy, height, 1U, 0.01f);
        seen |= 1U << (unsigned int)FlightMission.state;
        if (FlightMission.state == FLIGHT_DONE) {
            break;
        }
        if (FlightMission.state == FLIGHT_FAULT) {
            printf("FAULT at %.2fs, position=(%.2f, %.2f), height=%.2f\n",
                   FlightMission.totalTimer, x, y, height);
            return 0;
        }
    }

    printf("completed=%s time=%.2fs position=(%.2f, %.2f), h=%.2f\n",
           FlightMission.state == FLIGHT_DONE ? "yes" : "no",
           FlightMission.totalTimer, x, y, height);

    passed = FlightMission.state == FLIGHT_DONE &&
             (seen & (1U << FLIGHT_TAKEOFF)) &&
             (seen & (1U << FLIGHT_TRACK)) &&
             (seen & (1U << FLIGHT_DWELL)) &&
             (seen & (1U << FLIGHT_LAND)) &&
             (FlightMission.commandHeight <= -20.0f);
    if (!passed) {
        printf("mission failed: state=%d seen=0x%02x height_cmd=%.2f\n",
               (int)FlightMission.state, seen, FlightMission.commandHeight);
    }
    return passed;
}

int main(void)
{
    int step;
    float converted;

    if (fabsf(FLIGHT_HEIGHT_CM - 47.7f) > 0.001f ||
        fabsf(FlightMission_WaypointX(0U) - 500.0f) > 0.001f ||
        fabsf(FlightMission_WaypointY(0U) - 0.0f) > 0.001f ||
        fabsf(FlightMission_WaypointX(1U) - 500.0f) > 0.001f ||
        fabsf(FlightMission_WaypointY(1U) - 500.0f) > 0.001f ||
        fabsf(FlightMission_WaypointX(2U) - 0.0f) > 0.001f ||
        fabsf(FlightMission_WaypointY(2U) - 500.0f) > 0.001f ||
        fabsf(FlightMission_WaypointX(3U) - 0.0f) > 0.001f ||
        fabsf(FlightMission_WaypointY(3U) - 0.0f) > 0.001f) {
        printf("mission geometry test failed\n");
        return 1;
    }

    FlightMission_Init();
    if (!run_mission(0.0f)) {
        return 1;
    }

    if (!run_mission(FLIGHT_HEIGHT_CM)) {
        return 1;
    }

    converted = FlightMission_FlowToCmS(20.0f);
    if (fabsf(converted - 5.32986f) > 0.001f ||
        fabsf(FlightMission_CmSToFlow(converted) - 20.0f) > 0.001f) {
        printf("flow unit conversion test failed: %.6f\n", converted);
        return 1;
    }

    /* One 10 ms input of 700 m/s forces a position beyond the task envelope. */
    FlightMission_Start();
    for (step = 0; step < 110 && FlightMission.state == FLIGHT_TAKEOFF; ++step) {
        FlightMission_Update(0.0f, 0.0f, FLIGHT_HEIGHT_CM, 1U, 0.01f);
    }
    FlightMission_Update(70000.0f, 0.0f, FLIGHT_HEIGHT_CM, 1U, 0.01f);
    if (FlightMission.state != FLIGHT_FAULT ||
        FlightMission.commandHeight > -20.0f ||
        FlightMission.commandForward != 0.0f ||
        FlightMission.commandRight != 0.0f) {
        printf("position limit fault test failed\n");
        return 1;
    }

    FlightMission_Start();
    FlightMission_Update(0.0f, 0.0f, FLIGHT_HEIGHT_CM, 1U, 0.06f);
    if (FlightMission.positionX != 0.0f ||
        FlightMission.positionY != 0.0f ||
        FlightMission.totalTimer != 0.0f) {
        printf("invalid dt guard test failed\n");
        return 1;
    }

    FlightMission_Start();
    for (step = 0; step < 110 && FlightMission.state == FLIGHT_TAKEOFF; ++step) {
        FlightMission_Update(0.0f, 0.0f, FLIGHT_HEIGHT_CM, 1U, 0.01f);
    }
    for (step = 0; step < 1100 && FlightMission.state == FLIGHT_TRACK; ++step) {
        FlightMission_Update(0.0f, 0.0f, FLIGHT_HEIGHT_CM, 1U, 0.05f);
    }
    if (FlightMission.state != FLIGHT_FAULT ||
        FlightMission.commandHeight > -20.0f) {
        printf("segment timeout test failed\n");
        return 1;
    }

    /* Constant fake drift must be removed before the first waypoint. */
    FlightMission_Start();
    for (step = 0; step < 110 && FlightMission.state == FLIGHT_TAKEOFF; ++step) {
        FlightMission_Update(4.0f, -2.0f, FLIGHT_HEIGHT_CM, 1U, 0.01f);
    }
    if (FlightMission.state != FLIGHT_TRACK ||
        fabsf(FlightMission.biasForward - 4.0f) > 0.01f ||
        fabsf(FlightMission.biasRight + 2.0f) > 0.01f ||
        fabsf(FlightMission.positionX) > 0.001f ||
        fabsf(FlightMission.positionY) > 0.001f) {
        printf("flow bias calibration failed\n");
        return 1;
    }

    /* A diagonal drift must stop the first forward leg when it leaves Y=0. */
    FlightMission_Start();
    for (step = 0; step < 110 && FlightMission.state == FLIGHT_TAKEOFF; ++step) {
        FlightMission_Update(0.0f, 0.0f, FLIGHT_HEIGHT_CM, 1U, 0.01f);
    }
    for (step = 0; step < 100 && FlightMission.state == FLIGHT_TRACK; ++step) {
        FlightMission_Update(5.0f, 20.0f, FLIGHT_HEIGHT_CM, 1U, 0.05f);
    }
    if (FlightMission.state != FLIGHT_FAULT ||
        fabsf(FlightMission.positionY) <= FLIGHT_SEGMENT_CORRIDOR_CM) {
        printf("track corridor test failed: state=%d y=%.2f\n",
               (int)FlightMission.state, FlightMission.positionY);
        return 1;
    }

    /* The first 5 m leg may not continue toward the old 12 m safety limit. */
    FlightMission_Start();
    for (step = 0; step < 110 && FlightMission.state == FLIGHT_TAKEOFF; ++step) {
        FlightMission_Update(0.0f, 0.0f, FLIGHT_HEIGHT_CM, 1U, 0.01f);
    }
    for (step = 0; step < 3000 && FlightMission.state == FLIGHT_TRACK; ++step) {
        FlightMission_Update(20.0f, 0.0f, FLIGHT_HEIGHT_CM, 1U, 0.01f);
    }
    if (FlightMission.state != FLIGHT_FAULT ||
        FlightMission.positionX <= FLIGHT_SIDE_CM + FLIGHT_SEGMENT_OVERSHOOT_CM) {
        printf("5 m overshoot test failed: state=%d x=%.2f\n",
               (int)FlightMission.state, FlightMission.positionX);
        return 1;
    }

    FlightMission_Start();
    for (step = 0; step < 40 && FlightMission.state != FLIGHT_FAULT; ++step) {
        FlightMission_Update(0.0f, 0.0f, FLIGHT_HEIGHT_CM, 0U, 0.01f);
    }
    if (FlightMission.state != FLIGHT_FAULT ||
        FlightMission.commandHeight > -20.0f) {
        printf("invalid flow timeout test failed\n");
        return 1;
    }

    FlightMission_Start();
    FlightMission_Update(0.0f, 0.0f, FLIGHT_HEIGHT_CM, 1U, 0.01f);
    FlightMission_Stop();
    if (FlightMission_IsActive() ||
        fabsf(FlightMission.commandForward) > 0.001f ||
        fabsf(FlightMission.commandRight) > 0.001f ||
        fabsf(FlightMission.commandHeight) > 0.001f) {
        printf("stop cleanup failed\n");
        return 1;
    }

    puts("flight mission tests passed");
    return 0;
}
