#ifndef G9_NAVIGATION_WORKER_HPP
#define G9_NAVIGATION_WORKER_HPP
#include "DelayedHorizontal.hpp"

namespace g9 {
// FlightCore captures inputs on the board clock. The foreground exclusively
// owns the estimator while the control interrupt consumes published state.
class NavigationWorker {
public:
    enum { QueueCapacity = 2, MaximumAgeMs = 16 };

    enum InputFlag { Range = 1, Barometer = 2, Flow = 4, External = 8, Stopped = 16, StableRange = 32, PressureFirst = 64 };

    enum Fault { NoFault = 0, QueueOverflow = 1, Deadline = 2 };

    enum Phase {
        Idle = 0,
        Reset = 1,
        Vertical = 2,
        Predict = 3,
        Position = 4,
        Optical = 5,
        Snapshot = 6,
        Ready = 7
    };

    struct Config {
        FlowConfig flow;
        uint16_t img_lag, pos_lag;
        float acc_lim;
        bool require_confidence;

        Config () : img_lag (0), pos_lag (100), acc_lim (40), require_confidence (false) {}

        bool valid () const;
    };

    struct Frame {
        uint32_t time, range_ms, baro_ms, ext_ms, ext_token;
        Vec3 world_down; // -specific force/g rotated at capture
        Vec3 ext_pos;
        float yaw, tilt, slant, range_tilt; // slant includes the calibrated offset
        float down_x, down_y, range_delta;
        float barometer, ext_var, pressure_ref;
        FlowSample optical; // gyro already aligned over the image window
        uint16_t opt_span;
        uint8_t flags;
        bool start_on_pad;
        Frame ();
    };

    struct Publication {
        Vec3 position, velocity, world_vel;
        float pos_var, vel_var, clearance;
        uint32_t time, epoch, sequence, flow_ms, flow_end_ms, range_ms, baro_ms, ext_ms, ext_token;
        uint32_t flow_ok, rej_flow, rej_queue, ext_ok, rej_ext, rej_range;
        uint8_t present, valid_xy, valid_z, has_flow, has_range, has_baro, has_ext;
        uint8_t pred_res, range_res, baro_res, flow_res, ext_res, flow_streak, pend_flow;
        Publication ();
    };

    struct Status {
        uint32_t epoch, pushed, published, cancelled, overflows, deadlines, rej_input, resets;
        uint8_t queued, busy, fault;
    };

    NavigationWorker ();

    // Guard these calls with a short IRQ lock. Reset advances the epoch,
    // discards queued frames and leaves the running estimator to finish.
    bool req_reset (const Config& config);
    bool submit (const Frame& frame, uint32_t now);
    bool begin (uint32_t now);
    bool finish (uint32_t now, uint32_t *rejects = 0); // only after Ready; true is the publication commit
    bool check_age (uint32_t now);
    void read_pub (uint32_t now, Publication& out) const;
    void status (Status& out) const;

    uint32_t ext_token () const { return busy && (work.flags & External) ? work.ext_token : 0; }

    // Foreground only, with interrupts enabled. A phase may exceed 1 ms.
    Phase step ();

    Phase phase () const { return stage; } // worker-only, not an ISR status API
private:
    Config next_cfg, run_cfg;
    Frame queue[QueueCapacity], work;
    Publication published, result;
    Status stats;
    uint32_t last_push, run_epoch, run_seq, run_ms;
    uint8_t head, count;
    bool has_push, busy, need_reset, run_reset;
    Fault fault;
    Phase stage;

    // Entire estimator belongs exclusively to step(). No ISR references.
    Navigation nav;
    DelayedHorizontal delayed;
    bool has_pred;
    uint32_t pred_ms, ext_count;
    void fail (Fault reason);
    void sync_xy ();
    void predict ();
    void external ();
    void snapshot ();
};
}
#endif
