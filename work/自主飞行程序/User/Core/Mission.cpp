#include "Mission.hpp"

namespace g9 {
MissionPlan::MissionPlan ()
    : count (4), cruise_z (1.f), dwell_sec (2), fence (6), timeout (240),
      arrival_radius (.25f), arrival_speed (.12f) {
    waypoint[0] = Vec3 (5, 0, cruise_z);
    waypoint[1] = Vec3 (5, 3.5f, cruise_z);
    waypoint[2] = Vec3 (0, 3.5f, cruise_z);
    waypoint[3] = Vec3 (0, 0, cruise_z);
}

bool MissionPlan::valid_header () const {
    if (count == 0 || count > Capacity || !limits.valid () || !finite (cruise_z) ||
        cruise_z < .15f || cruise_z > 2 || !finite (dwell_sec) || dwell_sec < .5f ||
        dwell_sec > 10 || !finite (fence) || fence < .5f || fence > 10 || !finite (timeout) ||
        timeout < 10 || timeout > 900 || !finite (arrival_radius) ||
        arrival_radius < .01f || arrival_radius > 1 || !finite (arrival_speed) ||
        arrival_speed < .01f || arrival_speed > MissionMaxSpeed)
        return false;
    return true;
}

bool MissionPlan::valid () const {
    if (!valid_header ()) return false;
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
    suspended = Idle;
    suspended_sec = 0;
    reason = NoFault;
    origin = target = leg_src = Vec3 ();
    control.reset ();
    yaw_ref = total_sec = state_sec = stable_sec = 0;
    index = completed = 0;
    stop_mot = false;
    hold_touchdown = true;
    acquired = false;
    turn_phase = TurnDone;
}

bool Mission::configure (const MissionPlan& p) {
    if (active () || !p.valid ()) return false;
    plan = p;
    control.config = p.limits;
    return true;
}

bool Mission::start (const MissionInput& in) {
    if (active () || !plan.valid () || !in.position.valid () || !in.velocity.valid () ||
        !finite (in.yaw) || (!in.valid_xy && !in.ground_start) ||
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

bool Mission::land (const MissionInput& in, bool can_steer) {
    if (!in.valid_z || !in.position.valid () || !in.velocity.valid () || !finite (in.yaw))
        return false;
    reset ();
    origin = target = leg_src = in.position;
    hold_touchdown = can_steer && in.valid_xy;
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
    float vx = in.velocity.x, vy = in.velocity.y;
    return planar_distance (in.position, target) <= plan.arrival_radius &&
           vx * vx + vy * vy < plan.arrival_speed * plan.arrival_speed &&
           fabsf (target.z - in.position.z) <= .1f && fabsf (in.velocity.z) <= .08f;
}

bool Mission::in_path (const Vec3& p) const {
    Vec3 d = Vec3 (target.x - leg_src.x, target.y - leg_src.y, 0);
    float length2 = d.x * d.x + d.y * d.y;
    if (length2 < .001f * .001f) return false; // co-located return uses the endpoint circle
    float rx = p.x - leg_src.x, ry = p.y - leg_src.y;
    float along = rx * d.x + ry * d.y;
    float cross = rx * d.y - ry * d.x;
    return along >= 0 && along <= length2 && cross * cross <= .25f * length2;
}

void Mission::descend (const MissionInput& in, float dt) {
    float vz = -.15f;
    if (state == Fault) {
        control.reset ();
    } else {
        target.z = 0;
        // Brake in place on abort. An XY correction after a late flow fix
        // must not drive the vehicle back to a stale touchdown point.
        if (hold_touchdown && reason == NoFault && in.position.z >= .15f)
            control.update (in.position, target, in.yaw, dt);
        else
            control.reset ();
        vz = in.position.z > .15f ? -plan.limits.descent : -.08f;
    }
    control.world_cmd.z = vz;
    control.world_cmd = limit (control.world_cmd, MissionMaxSpeed);
    control.body_cmd = to_body (control.world_cmd, in.yaw);

    // Require half a second of continuous contact before stopping.
    bool down = !in.clearance_above_floor && in.position.z <= .06f && fabsf (in.velocity.z) < .08f;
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
    } else {
        // XY is relative to launch. Height is absolute above the floor.
        const Vec3& pt = plan.waypoint[index];
        target = Vec3 (origin.x + pt.x, origin.y + pt.y, pt.z);
        enter (Track);
    }
    // Use planned endpoints, including the implicit return. A final point
    // at launch gives no new bearing. Keep the last heading for descent.
    const Vec3& from = index ? leg_src : origin;
    if (planar_distance (target, from) < .001f) return;
    leg_yaw = atan2f (target.y - from.y, target.x - from.x);
    if (fabsf (wrap (leg_yaw - yaw_ref)) > 4 * pi / 180)
        turn_phase = TurnHolding;
    else
        yaw_ref = leg_yaw;
}

void Mission::lose_horizontal (bool ground_start) {
    // Ground takeoff has no active leg. Keep Z continuous while waiting for a fix.
    if (state == Takeoff && ground_start) {
        stable_sec = 0;
        control.world_cmd.x = control.world_cmd.y = control.body_cmd.x = control.body_cmd.y = 0;
        return;
    }
    if (state == Hold) return;
    suspended = state;
    suspended_sec = state_sec;
    reason = HorizontalLost;
    enter (Hold);
    control.reset ();
}

void Mission::update (const MissionInput& in, float dt, bool can_steer) {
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

    const bool pad_feedback = state == Takeoff && in.ground_start && !acquired && can_steer;
    can_steer = can_steer && in.valid_xy;
    if (can_steer) acquired = true;
    if (!can_steer && !pad_feedback && state != Fault && state != Land && state != Hold)
        lose_horizontal (in.ground_start);
    // A straight shortcut to the launch point may cross occupied space.
    if (in.low_bat && state != Land && state != Fault) {
        reason = LowBattery;
        target = in.position;
        control.reset ();
        enter (Land);
    }

    if (state == Fault || state == Land) {
        if (!can_steer) hold_touchdown = false;
        descend (in, dt);
        return;
    }
    if (state == Hold) {
        control.reset ();
        if (!can_steer || (suspended != Track && suspended != Dwell && suspended != Return)) {
            // Discount only the current uninterrupted run of usable
            // exposures. A gap clears the credit, which saturates at lock.
            float recovering = in.valid_xy ? 0 : in.flow_streak * .008f;
            if (state_sec >= .3f + recovering) {
                target = Vec3 (in.position.x, in.position.y, 0);
                enter (Land);
            }
            return;
        }
        // Count the interruption against the leg timeout, never against dwell.
        state = suspended;
        state_sec += suspended_sec;
        reason = NoFault;
    }

    // Check the entry corridor from the actual join point, but guide along
    // the planned line from the launch datum even after takeoff drift.
    bool joining = false;
    if (state == Takeoff) {
        if (state_sec > 30) return fault (Timeout);
        if (can_steer && fabsf (target.z - in.position.z) <= .1f) {
            leg_src = in.position;
            joining = true;
            next_leg ();
        }
    }
    // Use the same recovery circle on entry, during dwell and on exit.
    // Tightening arrival confirmation must not cut a hole at a corner.
    const float recovery = fmaxf (.5f, plan.arrival_radius);
    const float offset = planar_distance (in.position, leg_src);
    if (turn_phase ? offset > recovery :
        state != Takeoff && planar_distance (in.position, target) > recovery &&
        (state == Dwell || (offset > recovery && !in_path (in.position))))
        return fault (Envelope);
    // Use the standard position response through launch and the first leg.
    // Enable stronger recovery only after a completed waypoint.
    PositionResponse response = completed ? FastRecovery : StandardResponse;
    // Keep the field frame fixed. Steer about the departure point before
    // allowing progress, with the angle loop at most 7 degrees ahead.
    if (turn_phase) {
        if (state_sec > 12) return fault (Timeout);
        float vx = in.velocity.x, vy = in.velocity.y;
        bool settled = offset <= .12f && vx * vx + vy * vy < .08f * .08f;
        bool aligned = false;
        if (settled) {
            turn_phase = TurnSlewing;
            // Leave margin below the 30 deg/s velocity integrator gate.
            float step = dt * (pi / 7.5f);
            float remaining = wrap (leg_yaw - yaw_ref);
            float next = yaw_ref + clamp (remaining, -step, step);
            const float lead = 7 * pi / 180;
            float ahead = wrap (next - in.yaw);
            yaw_ref = wrap (in.yaw + clamp (ahead, -lead, lead));
            aligned = fabsf (remaining) <= step && fabsf (ahead) <= 4 * pi / 180;
        } else if (turn_phase == TurnSlewing) {
            // Capture the hold heading only on entry. Following the
            // measured yaw every tick would remove restoring torque.
            yaw_ref = in.yaw;
            turn_phase = TurnHolding;
        }
        stable_sec = aligned ? stable_sec + dt : 0;
        if (stable_sec < .2f) {
            Vec3 anchor = leg_src;
            if (!index) anchor.z = plan.cruise_z;
            if (!control.update (in.position, anchor, in.yaw, dt, &in.velocity, 0, false, response))
                fault (BadInput);
            return;
        }
        turn_phase = TurnDone;
        yaw_ref = leg_yaw;
        stable_sec = state_sec = 0;
    }
    // Track the same centre throughout approach, confirmation and dwell.
    const Vec3* start = state == Takeoff ? 0 : (index == 0 ? &origin : &leg_src);
    if (!control.update (in.position, target, in.yaw, dt, &in.velocity, start, joining, response)) {
        fault (BadInput);
        return;
    }
    if (!can_steer && !pad_feedback) {
        control.world_cmd.x = control.world_cmd.y = control.body_cmd.x = control.body_cmd.y = 0;
    }

    if (state == Takeoff) return;
    // Each transition clears the timer. Leaving tolerance restarts the dwell.
    stable_sec = can_steer && arrived (in) ? stable_sec + dt : 0;
    switch (state) {
    case Track:
    case Return: {
        float len = planar_distance (target, leg_src);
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
