#pragma once
#include "roboguard/fsm.hpp"
#include "roboguard/ring_buffer.hpp"
#include "roboguard/watchdog.hpp"

namespace roboguard {
class GuardrailPipeline {
public:
    explicit GuardrailPipeline(const GuardrailConfig&);
    GuardrailOutput step(const GuardrailInput&) noexcept;
    bool pop_telemetry(TelemetryFrame& frame) noexcept { return telemetry_.pop(frame); }
    std::uint64_t dropped() const noexcept { return telemetry_.dropped(); }
    FsmState state() const noexcept { return fsm_.state(); }
private:
    GuardrailConfig config_;
    Watchdog watchdog_;
    Fsm fsm_;
    RingBuffer<TelemetryFrame, 256> telemetry_;
    bool clock_started_{};
    double last_time_{};
    Axes previous_{};
};
}
