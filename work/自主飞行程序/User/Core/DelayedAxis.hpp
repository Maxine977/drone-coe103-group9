#ifndef G9_DELAYED_AXIS_HPP
#define G9_DELAYED_AXIS_HPP
#include "Estimation.hpp"

namespace g9 {
/* Opt-in FlightCore path. Continuous process noise
 * makes splitting a retained input at an optical boundary covariance-consistent.
 * q_a=.002 m^2/s^3, q_b=.0001 (m/s^2)^2/s; NOT AxisFilter's discrete Q. */
bool pred_cont (AxisFilter& state, float acc, float dt);

class WindowAxis {
public:
    AxisFilter state;
    float disp, cross[3], disp_var, elapsed;
    bool consumed;

    WindowAxis () { begin (state); }

    explicit WindowAxis (const AxisFilter& initial) { begin (initial); }

    void begin (const AxisFilter& initial);
    bool predict (float acc, float dt, WindowAxis *peer = 0, float peer_acc = 0);
    // Measurement is the AVERAGE world-axis velocity over the whole window.
    // Integrating a relative displacement state avoids subtracting large P_pp.
    bool obs_avg (float velocity, float variance, float gate = 5);
    // Position at the current point INSIDE the active integration window.
    // Corrects displacement and its cross-covariance as well as p/v/b.
    bool obs_pos (float position, float variance, float gate = 5);

private:
    friend class DelayedAxis;
    // Paired callers guarantee identical covariance/times/variance. Means differ.
    // Return per-axis gate bits; update neither covariance unless both pass.
    unsigned average (float velocity, float variance, float gate, WindowAxis *peer, float peer_vel);
    unsigned correct (float value, float variance, unsigned comp, float gate, bool gated,
                      WindowAxis *peer = 0, float peer_val = 0, unsigned permitted = 3);
};

class DelayedAxis {
public:
    enum {
        Capacity = 40,
        PositionCapacity = 8,
        MaximumPredictionGapMs = 20,
        MaximumAgeMs = 200,
        MaximumPositionAgeMs = 100,
        MaximumReplayPredictions = PositionCapacity + 3
    };

    AxisFilter current;
    bool valid;
    uint32_t accepted, rejectedPredictions, rejectedObservations;
    uint32_t acceptedPositions, rejectedPositions;
    // Covariance propagations, not retained input segments visited. Runs between
    // observation boundaries are integrated analytically in one propagation.
    uint16_t lastReplaySteps, maximumReplaySteps;

    DelayedAxis () { reset (0); }

    void reset (uint32_t now, float position = 0, float velocity = 0);
    // Acceleration applies over (previous prediction timestamp, now].
    // A forward gap >20ms or invalid acceleration invalidates until reset.
    bool predict (uint32_t now, float acc);
    // Chronological, nonoverlapping windows only. Rejections are transactional.
    bool obs_avg (float velocity, float variance, uint32_t end, uint16_t width_ms, float gate = 5);
    // Position timestamps are chronological and no earlier than the committed
    // optical horizon. Retain accepted observations newer than that horizon so
    // later optical replay cannot erase them. No silent queue eviction.
    bool obs_pos (float position, float variance, uint32_t sample, float gate = 5);

    uint32_t time () const { return currentTime; }

    uint32_t horizon () const { return anchorTime; }

    bool has_obs () const { return observed; }

    uint32_t obs_end () const { return obs_end_ms; }

    unsigned hist_len () const { return count; }

    unsigned pos_len () const { return pointCount; }

    bool has_pos () const { return has_ext_obs; }

    uint32_t last_pos_ms () const { return positionTime; }

private:
    friend class DelayedHorizontal;
    friend struct DelayedPairAccess; // host reference/target-image fixtures; no runtime code
    bool pred_pair (uint32_t now, float acc, DelayedAxis *peer, float peer_acc);

    struct Prepared {
        AxisFilter anchor, current;
        uint32_t end;
    };

    bool prep_avg (float velocity, float variance, uint32_t end, uint16_t width_ms, float gate,
                   Prepared& result, DelayedAxis *peer = 0, float peer_vel = 0,
                   Prepared *peer_res = 0);
    void commit (const Prepared& result);
    bool prep_pos (float position, float variance, uint32_t sample, float gate, Prepared& result,
                   DelayedAxis *peer = 0, float peer_pos = 0, Prepared *peer_res = 0);
    void commit_pos (const Prepared& result, float position, float variance);
    void drop_pos ();

    struct Input {
        uint32_t begin, end;
        float acc;
    };

    struct Position {
        uint32_t time;
        float value, variance;
    };

    Input inputs[Capacity];
    Position points[PositionCapacity];
    AxisFilter anchor;
    uint32_t currentTime, anchorTime, obs_end_ms, positionTime;
    uint8_t head, count, pointCount;
    bool observed, has_ext_obs;
    bool advance (WindowAxis& state, uint32_t from, uint32_t to, bool window, DelayedAxis *peer = 0,
                  WindowAxis *peer_state = 0);
};
}
#endif
