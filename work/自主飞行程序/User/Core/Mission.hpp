#ifndef G9_MISSION_HPP
#define G9_MISSION_HPP
#include "Control.hpp"
#include "../FlightCore.h"

namespace g9 {
enum MissionState {
    Idle = FC_IDLE, Takeoff = FC_TAKEOFF, Track = FC_TRACK, Dwell = FC_DWELL, Land = FC_LAND,
    Done = FC_DONE, Fault = FC_FAULT, Return = FC_RETURN, Hold = FC_HOLD
};

enum FaultReason {
    NoFault = 0,
    BadInput,
    HorizontalLost,
    VerticalLost,
    Envelope,
    Timeout,
    LowBattery,
    Emergency,
    Manual
};

struct MissionPlan {
    enum { Capacity = 16 };

    Vec3 waypoint[Capacity]; // x/y relative to start; z is absolute height above ground
    uint8_t count;
    float cruise_z, dwell_sec, fence, timeout;
    float arrival_radius, arrival_speed; // horizontal distance (m) and speed (m/s)
    PositionConfig limits;
    MissionPlan ();
    bool valid_header () const;
    bool valid () const;
};

struct MissionInput {
    Vec3 position, velocity;
    float yaw;
    uint8_t flow_streak;
    bool valid_xy, valid_z, low_bat, crit_bat, manual, estop, ground_start, clearance_above_floor;

    MissionInput ()
        : yaw (0), flow_streak (0), valid_xy (false), valid_z (false), low_bat (false), crit_bat (false),
          manual (false), estop (false), ground_start (false), clearance_above_floor (false) {}
};

class Mission {
public:
    MissionPlan plan;
    MissionState state;
    FaultReason reason;
    PositionControl control;
    Vec3 origin, target, leg_src;
    float yaw_ref, total_sec, state_sec, stable_sec;
    uint8_t index, completed;
    bool stop_mot, hold_touchdown, acquired;

    Mission () { reset (); }

    void reset ();
    bool configure (const MissionPlan& p);
    bool start (const MissionInput& in);
    void stop (FaultReason why = Manual);
    void lose_horizontal (bool ground_start);
    bool land (const MissionInput& in, bool can_steer = true);

    bool active () const { return state != Idle && state != Done; }

    void update (const MissionInput& in, float dt, bool can_steer = true);

private:
    MissionState suspended;
    float suspended_sec;
    float leg_yaw;
    enum TurnPhase { TurnDone, TurnHolding, TurnSlewing };
    uint8_t turn_phase;
    void descend (const MissionInput& in, float dt);
    void next_leg ();
    void enter (MissionState s);
    void fault (FaultReason why);
    bool arrived (const MissionInput& in) const;
    bool in_path (const Vec3& p) const;
};
}
#endif
