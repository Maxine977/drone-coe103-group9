#include "DelayedAxis.hpp"
#include <string.h>

namespace g9 {
typedef char WindowAxisLayoutCheck[sizeof (WindowAxis) == 80 ? 1 : -1];
typedef char DelayedAxisLayoutCheck[sizeof (DelayedAxis) == 732 ? 1 : -1];

static bool valid_in (float a, float dt) {
    return finite (a) && fabsf (a) <= 100 && finite (dt) && dt > 0 && dt <= .05f;
}

static bool pos_valid (float p, float variance, float gate) {
    return finite (p) && fabsf (p) <= 100 && finite (variance) && variance >= .0001f &&
           variance <= 1 && finite (gate) && gate > 0;
}

static void proc_noise (float dt, float q[3][3]) {
    const float qa = .002f, qb = .0001f;
    // Same continuous Q polynomial; only constant coefficients are divided.
    // Factoring saves runtime soft-float divisions and fourth/fifth powers.
    float d2 = dt * dt, d3 = d2 * dt;
    q[0][0] = d3 * (qa / 3 + (qb / 20) * d2);
    q[0][1] = q[1][0] = d2 * (qa / 2 + (qb / 8) * d2);
    q[0][2] = q[2][0] = -(qb / 6) * d3;
    q[1][1] = dt * (qa + (qb / 3) * d2);
    q[1][2] = q[2][1] = -(qb / 2) * d2;
    q[2][2] = qb * dt;
}

static void propagate (AxisFilter& s, float a, float dt, const float q[3][3], AxisFilter *peer = 0,
                       float peer_acc = 0) {
    float d2 = .5f * dt * dt, next[3][3];
    // Form the needed entries of F*P once, then multiply by F^T. Keep
    // symmetry explicit; this is a congruence, not an approximate prediction.
    float dtP12 = dt * s.P[1][2];
    float u02 = s.P[0][2] + dtP12 - d2 * s.P[2][2], u12 = s.P[1][2] - dt * s.P[2][2];
    float u01 = s.P[0][1] + dt * s.P[1][1] - d2 * s.P[1][2];
    next[0][0] = s.P[0][0] + dt * s.P[0][1] - d2 * s.P[0][2] + dt * u01 - d2 * u02 + q[0][0];
    next[0][1] = next[1][0] = u01 - dt * u02 + q[0][1];
    next[0][2] = next[2][0] = u02 + q[0][2];
    next[1][1] = s.P[1][1] - dtP12 - dt * u12 + q[1][1];
    next[1][2] = next[2][1] = u12 + q[1][2];
    next[2][2] = s.P[2][2] + q[2][2];
    s.position += s.velocity * dt + (a - s.bias) * d2;
    s.velocity += (a - s.bias) * dt;
    memcpy (s.P, next, sizeof (next));
    if (peer) {
        peer->position += peer->velocity * dt + (peer_acc - peer->bias) * d2;
        peer->velocity += (peer_acc - peer->bias) * dt;
        memcpy (peer->P, next, sizeof (next));
    }
}

bool pred_cont (AxisFilter& s, float a, float dt) {
    if (!valid_in (a, dt)) return false;
    float q[3][3];
    proc_noise (dt, q);
    propagate (s, a, dt, q);
    return true;
}

void WindowAxis::begin (const AxisFilter& initial) {
    state = initial;
    disp = disp_var = elapsed = 0;
    cross[0] = cross[1] = cross[2] = 0;
    consumed = false;
}

bool WindowAxis::predict (float a, float dt, WindowAxis *peer, float peer_acc) {
    if (consumed || !valid_in (a, dt) || elapsed + dt > .050001f) return false;
    float half = .5f * dt * dt, q[3][3];
    proc_noise (dt, q);
    float u[3];
    for (unsigned i = 0; i < 3; ++i) u[i] = cross[i] + dt * state.P[i][1] - half * state.P[i][2];
    float next[3] = {u[0] + dt * u[1] - half * u[2] + q[0][0], u[1] - dt * u[2] + q[1][0],
                     u[2] + q[2][0]};
    float next_var = disp_var + 2 * (dt * cross[1] - half * cross[2]) + dt * dt * state.P[1][1] -
                     2 * dt * half * state.P[1][2] + half * half * state.P[2][2] + q[0][0];
    disp += dt * state.velocity + half * (a - state.bias);
    elapsed += dt;
    disp_var = next_var;
    memcpy (cross, next, sizeof (next));
    if (peer) {
        peer->disp += dt * peer->state.velocity + half * (peer_acc - peer->state.bias);
        peer->elapsed = elapsed;
        peer->disp_var = next_var;
        memcpy (peer->cross, next, sizeof (next));
    }
    propagate (state, a, dt, q, peer ? &peer->state : 0, peer_acc);
    return true;
}

bool WindowAxis::obs_avg (float velocity, float variance, float gate) {
    return average (velocity, variance, gate, 0, 0) == 1;
}

unsigned WindowAxis::average (float velocity, float variance, float gate, WindowAxis *peer,
                              float peer_vel) {
    if (consumed || elapsed < .001999f || elapsed > .050001f || !finite (variance) ||
        variance <= 0 || !finite (gate) || gate <= 0) {
        ++state.rejected;
        if (peer) ++peer->state.rejected;
        return 0;
    }
    unsigned permitted = (finite (velocity) && fabsf (velocity) <= 3) ? 1U : 0U;
    if (peer && finite (peer_vel) && fabsf (peer_vel) <= 3) permitted |= 2U;
    unsigned passed = correct (velocity * elapsed, variance * elapsed * elapsed, 3, gate, true,
                               peer, peer_vel * elapsed, permitted);
    if (passed == (peer ? 3U : 1U)) {
        consumed = true;
        if (peer) peer->consumed = true;
    }
    return passed;
}

bool WindowAxis::obs_pos (float position, float variance, float gate) {
    if (consumed || !pos_valid (position, variance, gate)) {
        ++state.rejected;
        return false;
    }
    return correct (position, variance, 0, gate, true);
}

unsigned WindowAxis::correct (float value, float variance, unsigned comp, float gate, bool gated,
                              WindowAxis *peer, float peer_val, unsigned permitted) {
    float c[3];
    for (unsigned i = 0; i < 3; ++i) c[i] = comp == 0 ? state.P[i][0] : cross[i];
    float cd = comp == 0 ? cross[0] : disp_var;
    float innov = value - (comp == 0 ? state.position : disp);
    float s = (comp == 0 ? state.P[0][0] : disp_var) + variance;
    float peer_innov = peer ? peer_val - (comp == 0 ? peer->state.position : peer->disp) : 0;
    unsigned wanted = peer ? 3U : 1U, passed = permitted & wanted;
    if (!finite (s) || s <= 0) passed = 0;
    if (!finite (innov) || (gated && innov * innov > gate * gate * s)) passed &= ~1U;
    if (peer && (!finite (peer_innov) || (gated && peer_innov * peer_innov > gate * gate * s)))
        passed &= ~2U;
    if (passed != wanted) {
        if (!(passed & 1U)) ++state.rejected;
        if (peer && !(passed & 2U)) ++peer->state.rejected;
        return passed;
    }
    float k[3], next[3][3];
    for (unsigned i = 0; i < 3; ++i) k[i] = c[i] / s;
    for (unsigned i = 0; i < 3; ++i)
        for (unsigned j = i; j < 3; ++j)
            next[i][j] = next[j][i] = state.P[i][j] - k[i] * c[j] - c[i] * k[j] + k[i] * s * k[j];
    state.position += k[0] * innov;
    state.velocity += k[1] * innov;
    state.bias += k[2] * innov;
    memcpy (state.P, next, sizeof (next));
    float kd = cd / s;
    for (unsigned i = 0; i < 3; ++i) cross[i] = cross[i] - k[i] * cd - c[i] * kd + k[i] * s * kd;
    disp += kd * innov;
    disp_var = disp_var - 2 * kd * cd + kd * s * kd;
    if (peer) {
        peer->state.position += k[0] * peer_innov;
        peer->state.velocity += k[1] * peer_innov;
        peer->state.bias += k[2] * peer_innov;
        memcpy (peer->state.P, next, sizeof (next));
        memcpy (peer->cross, cross, sizeof (cross));
        peer->disp += kd * peer_innov;
        peer->disp_var = disp_var;
    }
    return passed;
}

void DelayedAxis::reset (uint32_t now, float p, float v) {
    valid = finite (p) && finite (v);
    anchor.reset (finite (p) ? p : 0, finite (v) ? v : 0);
    current = anchor;
    currentTime = anchorTime = now;
    obs_end_ms = positionTime = 0;
    head = count = pointCount = 0;
    observed = has_ext_obs = false;
    accepted = rejectedPredictions = rejectedObservations = acceptedPositions = rejectedPositions =
        0;
    lastReplaySteps = maximumReplaySteps = 0;
}

bool DelayedAxis::predict (uint32_t now, float acc) {
    return pred_pair (now, acc, 0, 0);
}

bool DelayedAxis::pred_pair (uint32_t now, float acc, DelayedAxis *peer, float peer_acc) {
    lastReplaySteps = 0;
    if (peer) peer->lastReplaySteps = 0;
    uint32_t span = now - currentTime;
    if (!valid || span == 0 || int32_t (span) < 0) {
        ++rejectedPredictions;
        if (peer) ++peer->rejectedPredictions;
        return false;
    }
    if (span > MaximumPredictionGapMs || !finite (acc) || fabsf (acc) > 100) {
        valid = false;
        ++rejectedPredictions;
        if (peer) {
            peer->valid = false;
            ++peer->rejectedPredictions;
        }
        return false;
    }
    if (count == Capacity) {
        const Input& old = inputs[head];
        if (int32_t (old.end - anchorTime) > 0) {
            // Retire unobserved history once its bounded storage is exhausted.
            WindowAxis retiring (anchor), other (peer ? peer->anchor : anchor);
            if (int32_t (anchorTime - old.begin) < 0 ||
                !advance (retiring, anchorTime, old.end, false, peer, peer ? &other : 0)) {
                valid = false;
                ++rejectedPredictions;
                if (peer) {
                    peer->valid = false;
                    ++peer->rejectedPredictions;
                }
                return false;
            }
            anchor = retiring.state;
            anchorTime = old.end;
            drop_pos ();
            if (peer) {
                peer->anchor = other.state;
                peer->anchorTime = anchorTime;
                peer->drop_pos ();
            }
        }
    }
    inputs[head].begin = currentTime;
    inputs[head].end = now;
    inputs[head].acc = acc;
    if (peer) {
        peer->inputs[head] = inputs[head];
        peer->inputs[head].acc = peer_acc;
    }
    if (++head == Capacity) head = 0;
    if (count < Capacity) ++count;
    float dt = float (span) * .001f, q[3][3];
    proc_noise (dt, q);
    propagate (current, acc, dt, q, peer ? &peer->current : 0, peer_acc);
    currentTime = now;
    if (peer) {
        peer->head = head;
        peer->count = count;
        peer->currentTime = now;
    }
    return true;
}

bool DelayedAxis::advance (WindowAxis& s, uint32_t from, uint32_t to, bool window,
                           DelayedAxis *peer, WindowAxis *peer_state) {
    if (from == to) return true;
    if (int32_t (to - from) < 0) return false;
    unsigned index = unsigned (head) + Capacity - unsigned (count);
    if (index >= Capacity) index -= Capacity;
    unsigned point = 0;
    while (point < pointCount && int32_t (points[point].time - from) <= 0) ++point;
    uint32_t cursor = from, batch_ms = from;
    float vel_imp = 0, pos_imp = 0, peer_vel_imp = 0, peer_pos_imp = 0;
    for (unsigned n = 0; n < count; ++n) {
        const Input& in = inputs[index];
        float peer_acc = peer ? peer->inputs[index].acc : 0;
        if (++index == Capacity) index = 0;
        if (int32_t (in.end - cursor) <= 0) continue;
        if (int32_t (in.begin - cursor) > 0) return false;
        uint32_t right = int32_t (in.end - to) > 0 ? to : in.end;
        while (int32_t (right - cursor) > 0) {
            uint32_t cut = right;
            if (point < pointCount && int32_t (points[point].time - right) <= 0)
                cut = points[point].time;
            if (int32_t (cut - cursor) <= 0) return false;
            float dt = float (cut - cursor) * .001f;
            // F(dt) and continuous Q form a semigroup independent of acceleration.
            // Integrate both input moments over the piecewise-constant inputs;
            // a single mean acceleration would give the wrong position moment.
            pos_imp += vel_imp * dt + .5f * in.acc * dt * dt;
            vel_imp += in.acc * dt;
            cursor = cut;
            if (peer) {
                peer_pos_imp += peer_vel_imp * dt + .5f * peer_acc * dt * dt;
                peer_vel_imp += peer_acc * dt;
            }
            bool pos_edge = point < pointCount && points[point].time == cursor;
            if (pos_edge || cursor == to) {
                float dur = float (cursor - batch_ms) * .001f;
                ++lastReplaySteps;
                if (lastReplaySteps > maximumReplaySteps) maximumReplaySteps = lastReplaySteps;
                if (peer) {
                    peer->lastReplaySteps = lastReplaySteps;
                    if (lastReplaySteps > peer->maximumReplaySteps)
                        peer->maximumReplaySteps = lastReplaySteps;
                }
                if (window) {
                    if (!s.predict (0, dur, peer_state, 0)) return false;
                } else {
                    // Internal replay may span up to 40*20ms. Public live
                    // prediction still enforces its original 20ms gap limit.
                    float q[3][3];
                    proc_noise (dur, q);
                    propagate (s.state, 0, dur, q, peer_state ? &peer_state->state : 0, 0);
                }
                s.state.position += pos_imp;
                s.state.velocity += vel_imp;
                if (window) s.disp += pos_imp;
                if (peer_state) {
                    peer_state->state.position += peer_pos_imp;
                    peer_state->state.velocity += peer_vel_imp;
                    if (window) peer_state->disp += peer_pos_imp;
                }
                pos_imp = vel_imp = 0;
                batch_ms = cursor;
                peer_pos_imp = peer_vel_imp = 0;
            }
            if (pos_edge) {
                // Accepted observations are replayed exactly once per forecast,
                // without changing their earlier outlier decision retrospectively.
                if (s.correct (points[point].value, points[point].variance, 0, 0, false, peer_state,
                               peer ? peer->points[point].value : 0) != (peer ? 3U : 1U))
                    return false;
                ++point;
            }
        }
        if (cursor == to) return true;
    }
    return false;
}

static bool rej_obs (DelayedAxis& axis, DelayedAxis *peer, bool position, unsigned passed = 0) {
    if (!(passed & 1U)) {
        if (position)
            ++axis.rejectedPositions;
        else
            ++axis.rejectedObservations;
    }
    if (peer && !(passed & 2U)) {
        if (position)
            ++peer->rejectedPositions;
        else
            ++peer->rejectedObservations;
    }
    return false;
}

bool DelayedAxis::prep_avg (float velocity, float variance, uint32_t end, uint16_t width_ms,
                            float gate, Prepared& result, DelayedAxis *peer, float peer_vel,
                            Prepared *peer_res) {
    lastReplaySteps = 0;
    uint32_t start = end - width_ms;
    if (peer) peer->lastReplaySteps = 0;
    if (!valid || width_ms < 2 || width_ms > 50 || uint32_t (currentTime - end) > MaximumAgeMs ||
        int32_t (start - anchorTime) < 0)
        return rej_obs (*this, peer, false);
    WindowAxis cand (anchor), other (peer ? peer->anchor : anchor);
    if (!advance (cand, anchorTime, start, false, peer, peer ? &other : 0) ||
        !advance (cand, start, end, true, peer, peer ? &other : 0))
        return rej_obs (*this, peer, false);
    unsigned passed = cand.average (velocity, variance, gate, peer ? &other : 0, peer_vel);
    if (passed != (peer ? 3U : 1U)) return rej_obs (*this, peer, false, passed);
    // Save the accepted horizon before reusing the same two window workspaces.
    // No live estimator state changes until commit; failed forecasts remain
    // transactional. This avoids two additional 80-byte stack objects.
    result.anchor = cand.state;
    if (peer_res) peer_res->anchor = other.state;
    cand.begin (cand.state);
    if (peer) other.begin (other.state);
    if (!advance (cand, end, currentTime, false, peer, peer ? &other : 0))
        return rej_obs (*this, peer, false);
    if (peer_res) {
        peer_res->current = other.state;
        peer_res->end = end;
    }
    result.current = cand.state;
    result.end = end;
    return true;
}

void DelayedAxis::commit (const Prepared& result) {
    anchor = result.anchor;
    current = result.current;
    anchorTime = obs_end_ms = result.end;
    observed = true;
    ++accepted;
    drop_pos ();
}

bool DelayedAxis::obs_avg (float velocity, float variance, uint32_t end, uint16_t width_ms,
                           float gate) {
    Prepared result;
    if (!prep_avg (velocity, variance, end, width_ms, gate, result)) return false;
    commit (result);
    return true;
}

void DelayedAxis::drop_pos () {
    unsigned first = 0;
    while (first < pointCount && int32_t (points[first].time - anchorTime) <= 0) ++first;
    if (first) {
        for (unsigned i = first; i < pointCount; ++i) points[i - first] = points[i];
        pointCount = uint8_t (unsigned (pointCount) - first);
    }
}

bool DelayedAxis::prep_pos (float position, float variance, uint32_t sample, float gate,
                            Prepared& result, DelayedAxis *peer, float peer_pos,
                            Prepared *peer_res) {
    lastReplaySteps = 0;
    if (peer) peer->lastReplaySteps = 0;
    if (!valid || uint32_t (currentTime - sample) > MaximumPositionAgeMs ||
        int32_t (sample - anchorTime) < 0 ||
        (has_ext_obs && int32_t (sample - positionTime) <= 0) ||
        (sample != anchorTime && pointCount == PositionCapacity))
        return rej_obs (*this, peer, true);
    unsigned permitted = pos_valid (position, variance, gate) ? 1U : 0U;
    if (peer && pos_valid (peer_pos, variance, gate)) permitted |= 2U;
    if (!permitted) return rej_obs (*this, peer, true);
    WindowAxis cand (anchor), other (peer ? peer->anchor : anchor);
    if (!advance (cand, anchorTime, sample, false, peer, peer ? &other : 0))
        return rej_obs (*this, peer, true);
    unsigned passed =
        cand.correct (position, variance, 0, gate, true, peer ? &other : 0, peer_pos, permitted);
    if (passed != (peer ? 3U : 1U)) return rej_obs (*this, peer, true, passed);
    result.anchor = sample == anchorTime ? cand.state : anchor;
    if (peer_res) peer_res->anchor = sample == anchorTime ? other.state : peer->anchor;
    if (!advance (cand, sample, currentTime, false, peer, peer ? &other : 0))
        return rej_obs (*this, peer, true);
    if (peer_res) {
        peer_res->current = other.state;
        peer_res->end = sample;
    }
    result.current = cand.state;
    result.end = sample;
    return true;
}

void DelayedAxis::commit_pos (const Prepared& result, float position, float variance) {
    anchor = result.anchor;
    current = result.current;
    positionTime = result.end;
    has_ext_obs = true;
    ++acceptedPositions;
    if (int32_t (result.end - anchorTime) > 0) {
        Position& p = points[pointCount++];
        p.time = result.end;
        p.value = position;
        p.variance = variance;
    }
}

bool DelayedAxis::obs_pos (float position, float variance, uint32_t sample, float gate) {
    Prepared result;
    if (!prep_pos (position, variance, sample, gate, result)) return false;
    commit_pos (result, position, variance);
    return true;
}
}
