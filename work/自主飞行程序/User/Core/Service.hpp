#ifndef G9_SERVICE_HPP
#define G9_SERVICE_HPP
#include "Protocol.hpp"
#include "Mission.hpp"

namespace g9 {
struct ServiceHooks {
    void *context;
    uint32_t caps;
    wire::ResultCode (*command) (void *, uint8_t, uint16_t);
    bool (*get_param) (void *, uint16_t, bool, float&);
    bool (*set_param) (void *, uint16_t, float);
    bool (*set_plan) (void *, const MissionPlan&);
    bool (*read_plan) (void *, MissionPlan&);
    bool (*external) (void *, const Vec3&, float, uint32_t, uint32_t, bool, float);
    bool (*telemetry) (void *, uint8_t, wire::Frame&);
};

class Service {
public:
    Service () : next_token (0) { reset (); }

    void reset ();
    bool handle (const wire::Frame& req, wire::Frame& reply, const ServiceHooks& app, uint32_t now,
                 bool stopped);

    bool complete (uint16_t sequence, uint8_t result, uint32_t now) {
        return txns.complete (sequence, result, now);
    }

    uint16_t session () const { return txns.session (); }

    enum ExternalAdmission {
        ExternalIgnored = 0,
        ExternalReply = 1,
        ExternalExecute = 2,
        ExternalWaiting = 3
    };

    struct ExternalJob {
        Vec3 position;
        float variance, yaw;
        uint32_t sample, received, token;
        bool heading;
    };

    // Same single owner as handle(). Execute reserves one request; it is NOT an
    // ACK. Waiting means an identical pending request and produces no reply.
    // The caller may publish Ok only after the estimator's publication commits.
    ExternalAdmission begin_ext (const wire::Frame& req, wire::Frame& reply, ExternalJob& job,
                                 uint32_t now, bool supported = true);
    bool end_ext (uint32_t token, bool accepted, wire::Frame& reply, uint32_t now);

    bool ext_busy () const { return ext_wait; }

    static uint8_t pack_head (const MissionPlan& plan, uint8_t out[15]);
    static void pack_point (const MissionPlan& plan, uint8_t i, uint8_t out[11]);
    static uint16_t plan_crc (const MissionPlan& plan);

private:
    wire::Transactions txns;
    MissionPlan staged;
    uint16_t received;
    uint32_t start_ms;
    bool uploading, seen_ext;
    wire::Frame ext_req, ext_res;
    wire::Frame wait_req;
    uint32_t next_token, ext_token;
    bool ext_wait;
    wire::ResultCode process (const wire::Frame&, wire::Frame&, const ServiceHooks&, uint32_t,
                              bool);
};
}
#endif
