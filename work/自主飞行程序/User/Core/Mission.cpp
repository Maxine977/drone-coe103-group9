#include "Mission.hpp"

namespace g9 {
MissionPlan::MissionPlan () : count (4), cruise_z (.477f), dwell_sec (2), fence (6), timeout (240) {
    waypoint[0] = Vec3 (5, 0, cruise_z);
    waypoint[1] = Vec3 (5, 5, cruise_z);
    waypoint[2] = Vec3 (0, 5, cruise_z);
    waypoint[3] = Vec3 (0, 0, cruise_z);
}

bool MissionPlan::valid () const {
    if (count == 0 || count > Capacity || !limits.valid () || !finite (cruise_z) ||
        cruise_z < .15f || cruise_z > 2 || !finite (dwell_sec) || dwell_sec < .5f ||
        dwell_sec > 10 || !finite (fence) || fence < .5f || fence > 10 || !finite (timeout) ||
        timeout < 10 || timeout > 900)
        return false;
    Vec3 prev;
    float length = 0;
    for (unsigned i = 0; i < count; ++i) {
        const Vec3& p = waypoint[i];
        if (!p.valid () || fabsf (p.x) > fence - .25f || fabsf (p.y) > fence - .25f || p.z < .15f ||
            p.z > 2)
            return false;
        float d = Vec3 (p.x - prev.x, p.y - prev.y, 0).norm ();
        if (d < .05f) return false;
        length += d;
        prev = p;
    }
    length += Vec3 (prev.x, prev.y, 0).norm ();
    return length <= 100 && timeout > length / limits.speed + count * dwell_sec + 5;
}

void Mission::reset () {
    state = Idle;
    reason = NoFault;
    origin = target = leg_src = Vec3 ();
    control.reset ();
    yaw_ref = total_sec = state_sec = stable_sec = 0;
    index = completed = 0;
    stop_mot = false;
}

bool Mission::configure (const MissionPlan& p) {
    if (active () || !p.valid ()) return false;
    plan = p;
    control.config = p.limits;
    return true;
}

bool Mission::start (const MissionInput& in) {
    if (active () || !plan.valid () || !in.position.valid () || !in.velocity.valid () ||
        !finite (in.yaw) || (!in.valid_xy && !(in.ground_start && in.position.z < .12f)) ||
        !in.valid_z || in.low_bat || in.crit_bat || in.estop || in.manual)
        return false;
    reset ();
    control.config = plan.limits;
    origin = in.position;
    leg_src = in.position;
    yaw_ref = in.yaw;
    target = Vec3 (origin.x, origin.y, plan.cruise_z);
    enter (Takeoff);
    return true;
}

void Mission::stop (FaultReason why) {
    reset ();
    reason = why;
}

bool Mission::land (const MissionInput& in) {
    if (!in.valid_z || !in.position.valid () || !in.velocity.valid () || !finite (in.yaw))
        return false;
    reset ();
    origin = target = leg_src = in.position;
    yaw_ref = in.yaw;
    control.config = plan.limits;
    enter (Land);
    return true;
}

void Mission::enter (MissionState s) {
    state = s;
    state_sec = stable_sec = 0;
}

void Mission::fault (FaultReason why) {
    reason = why;
    enter (Fault);
    control.reset ();
}

bool Mission::arrived (const MissionInput& in) const {
    Vec3 e = target - in.position;
    return Vec3 (e.x, e.y, 0).norm () <= .15f && fabsf (e.z) <= .1f &&
           Vec3 (in.velocity.x, in.velocity.y, 0).norm () <= .05f && fabsf (in.velocity.z) <= .08f;
}

bool Mission::in_path (const Vec3& p) const {
    Vec3 d = Vec3 (target.x - leg_src.x, target.y - leg_src.y, 0);
    float length = d.norm ();
    if (length < .05f) return Vec3 (p.x - target.x, p.y - target.y, 0).norm () <= .4f;
    float rx = p.x - leg_src.x, ry = p.y - leg_src.y;
    float along = (rx * d.x + ry * d.y) / length;
    float cross = fabsf (rx * d.y - ry * d.x) / length;
    return along >= -.2f && along <= length + .25f && cross <= .5f;
}

void Mission::descend (const MissionInput& in, float dt) {
    float vz = -.15f;
    if (state == Fault) {
        control.reset ();
    } else {
        target.z = 0;
        if (in.valid_xy)
            control.update (in.position, target, in.yaw, dt);
        else
            control.reset ();
        vz = in.position.z > .15f ? -plan.limits.descent : -.08f;
    }
    control.world_cmd.z = control.body_cmd.z = vz;

    // Require half a second of continuous contact before stopping.
    bool down = in.position.z <= .06f && fabsf (in.velocity.z) < .08f;
    stable_sec = down ? stable_sec + dt : 0;
    if (stable_sec < .5f) return;
    stop_mot = true;
    enter (Done);
    control.reset ();
}

void Mission::next_leg () {
    if (index >= plan.count) {
        target = Vec3 (origin.x, origin.y, plan.cruise_z);
        enter (Return);
        return;
    }

    // Only x and y are relative to takeoff. Height is measured from the ground.
    const Vec3& pt = plan.waypoint[index];
    target = Vec3 (origin.x + pt.x, origin.y + pt.y, pt.z);
    enter (Track);
}

void Mission::update (const MissionInput& in, float dt) {
    if (!active ()) {
        control.reset ();
        return;
    }
    if (in.estop) {
        stop (Emergency);
        stop_mot = true;
        return;
    }
    if (in.manual) {
        stop (Manual);
        return;
    }
    if (!finite (dt) || dt <= 0 || dt > .05f || !in.position.valid () || !in.velocity.valid () ||
        !finite (in.yaw)) {
        fault (BadInput);
        return;
    }

    total_sec += dt;
    state_sec += dt;
    if (!in.valid_z) {
        fault (VerticalLost);
        return;
    }
    if (state != Fault && (fabsf (in.position.x - origin.x) > plan.fence ||
                           fabsf (in.position.y - origin.y) > plan.fence))
        fault (Envelope);
    if (state != Fault && total_sec > plan.timeout) fault (Timeout);
    if (in.crit_bat && state != Fault) fault (LowBattery);

    bool grace = state == Takeoff && in.ground_start && in.position.z < .12f && state_sec < 3;
    if (!in.valid_xy && !grace && state != Fault && state != Land && state != Hold) {
        reason = HorizontalLost;
        enter (Hold);
        control.reset ();
    }
    if (in.low_bat && in.valid_xy && state != Return && state != Land && state != Fault &&
        state != Hold) {
        // Empty rectangular indoor fence assumed; return path is the straight line inside it.
        reason = LowBattery;
        leg_src = in.position;
        target = Vec3 (origin.x, origin.y, in.position.z);
        enter (Return);
    }

    if (state == Fault || state == Land) {
        descend (in, dt);
        return;
    }
    if (state == Hold) {
        // Loss latches mission suspension. Reacquisition never resumes an old leg.
        control.reset ();
        if (state_sec >= .3f) {
            target = Vec3 (in.position.x, in.position.y, 0);
            enter (Land);
        }
        return;
    }

    if ((state == Track || state == Return) && !in_path (in.position)) {
        fault (Envelope);
        return;
    }
    if (state == Dwell &&
        Vec3 (in.position.x - target.x, in.position.y - target.y, 0).norm () > .4f) {
        fault (Envelope);
        return;
    }
    if (!control.update (in.position, target, in.yaw, dt)) {
        fault (BadInput);
        return;
    }
    if (grace) {
        control.world_cmd.x = control.world_cmd.y = control.body_cmd.x = control.body_cmd.y = 0;
    }

    // Each transition clears the timer. Leaving tolerance restarts the dwell.
    stable_sec = arrived (in) ? stable_sec + dt : 0;
    switch (state) {
    case Takeoff:
        if (state_sec > 30) return fault (Timeout);
        if (stable_sec < .5f) return;
        leg_src = Vec3 (origin.x, origin.y, plan.cruise_z);
        next_leg ();
        break;

    case Track:
    case Return: {
        float len = Vec3 (target.x - leg_src.x, target.y - leg_src.y, 0).norm ();
        if (state_sec > len / plan.limits.speed * 2 + 20) return fault (Timeout);
        if (stable_sec < .5f) return;
        if (state == Track) return enter (Dwell);
        target = Vec3 (origin.x, origin.y, 0);
        enter (Land);
        break;
    }

    case Dwell:
        if (state_sec > plan.dwell_sec + 20) return fault (Timeout);
        if (stable_sec < plan.dwell_sec) return;
        ++completed;
        ++index;
        leg_src = target;
        next_leg ();
        break;

    default:
        break;
    }
}
}
