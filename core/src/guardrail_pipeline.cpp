#include "roboguard/guardrail_pipeline.hpp"
#include "roboguard/safety_filter.hpp"
#include <algorithm>
#include <chrono>
#include <cmath>
#include <limits>
#include <numbers>

namespace roboguard {
namespace {
FaultFlags feedback(const GuardrailConfig& c, const GuardrailInput& in) {
    FaultFlags f = in.external_estop ? FaultFlags(EXTERNAL_ESTOP) : 0;
    if ((c.monitor_tau && !in.has_tau_meas) || (c.monitor_temp && !in.has_temperature) ||
        (c.monitor_tilt && !in.has_tilt)) f |= MISSING_FEEDBACK;
    for (std::size_t i = 0; i < c.dof; ++i) {
        if (!std::isfinite(in.q[i]) || !std::isfinite(in.dq[i])) f |= NONFINITE;
        if (in.q[i] < c.q_min[i] || in.q[i] > c.q_max[i]) f |= HARD_POSITION;
        if (std::abs(in.dq[i]) > c.dq_max[i]) f |= OVER_SPEED;
        if (c.monitor_tau && in.has_tau_meas) {
            if (!std::isfinite(in.tau_meas[i])) f |= NONFINITE;
            if (std::abs(in.tau_meas[i]) >= c.tau_trip[i]) f |= OVER_TORQUE;
        }
        if (c.monitor_temp && in.has_temperature) {
            if (!std::isfinite(in.temperature[i])) f |= NONFINITE;
            if (in.temperature[i] >= c.temp_trip[i]) f |= OVER_TEMP;
        }
    }
    if (c.monitor_tilt && in.has_tilt) {
        if (!std::isfinite(in.tilt)) f |= NONFINITE;
        if (in.tilt < 0 || in.tilt > std::numbers::pi) f |= INVALID_FEEDBACK;
        if (in.tilt >= c.tilt_trip) f |= OVER_TILT;
    }
    if (f & NONFINITE) f |= FILTER_FAILURE;
    return f;
}
}

GuardrailPipeline::GuardrailPipeline(const GuardrailConfig& config) : config_(config) {
    config_.validate();
}

GuardrailOutput GuardrailPipeline::step(const GuardrailInput& in) noexcept {
    using Clock = std::chrono::steady_clock;
    const auto& c = config_;
    GuardrailOutput out{};
    out.fault_flags = feedback(c, in);
    const double expected = clock_started_ ? in.t_now-last_time_ : c.nominal_dt;
    // Subtracting two absolute timestamps loses up to a few ulps of precision.
    const double tolerance = std::min(1e-5 * std::abs(expected),
        8*std::numeric_limits<double>::epsilon()*std::max(1.0,std::abs(in.t_now)));
    const bool clock_ok = std::isfinite(in.t_now) && std::isfinite(in.dt) &&
        std::isfinite(expected) && expected > 0 && in.dt > 0 &&
        std::abs(in.dt-expected) <= tolerance;
    watchdog_.update(c, in, out, clock_ok);
    if (!clock_ok) {
        out.fault_flags |= INVALID_TIME;
        if (!std::isfinite(in.t_now) || !std::isfinite(in.dt)) out.fault_flags |= NONFINITE | FILTER_FAILURE;
    }
    // A finite increasing timestamp re-anchors the next cycle even after a bad dt.
    if (std::isfinite(in.t_now) && (!clock_started_ || in.t_now > last_time_)) {
        last_time_ = in.t_now;
        clock_started_ = true;
    }
    constexpr FaultFlags trips = FILTER_FAILURE | EXTERNAL_ESTOP | HARD_POSITION |
        OVER_TORQUE | OVER_TEMP | OVER_TILT | MISSING_FEEDBACK | INVALID_FEEDBACK;
    // Recheck a latched numerical failure at the disabled (zero-torque) start point.
    // A persistent solver failure must not accumulate healthy ticks or clear its latch.
    if (fsm_.state() == FsmState::ESTOP && (fsm_.latched() & FILTER_FAILURE) &&
        clock_ok && !(out.fault_flags & trips) && out.command_valid) {
        if (!project(c, in.q, in.dq, out.tau_raw, previous_, in.dt).valid) {
            out.fault_flags |= FILTER_FAILURE;
        }
    }
    out.state = fsm_.advance(in.enable, in.reset, out.command_valid, out.fault_flags,
                             !clock_ok || (out.fault_flags & trips), c.recovery_ticks);
    out.drive_enable = out.state == FsmState::ACTIVE || out.state == FsmState::DEGRADED ||
                       out.state == FsmState::SAFE_DAMPING;
    if (out.drive_enable) {
        Axes target = out.tau_raw;
        for (std::size_t i = 0; i < c.dof; ++i) {
            if (out.state == FsmState::SAFE_DAMPING) target[i] = -c.kd[i]*in.dq[i];
            else if (out.state == FsmState::DEGRADED) target[i] *= c.degraded_target_scale;
        }
        const auto start = Clock::now();
        const double rate_scale = out.state == FsmState::DEGRADED ? c.degraded_rate_scale : 1.;
        const auto result = project(c, in.q, in.dq, target, previous_, in.dt, rate_scale);
        out.solve_us = std::chrono::duration<double, std::micro>(Clock::now()-start).count();
        bool valid = result.valid;
        if (valid) {
            for (std::size_t i = 0; i < c.dof; ++i) {
                out.dtau_dt[i] = (result.tau[i]-previous_[i])/in.dt;
                valid = valid && std::isfinite(out.dtau_dt[i]);
            }
        }
        if (!valid) {
            out.fault_flags |= FILTER_FAILURE;
            fsm_.stop(out.fault_flags);
            out.drive_enable = false;
            out.dtau_dt = {};
        } else {
            out.tau_safe = result.tau;
            out.position_slack = result.position_slack;
            out.speed_slack = result.speed_slack;
            out.power_slack = result.power_slack;
            out.coupling_slack = result.coupling_slack;
            for (std::size_t i = 0; i < c.dof; ++i) {
                if (out.position_slack[i] > 0 || out.speed_slack[i] > 0 ||
                    out.power_slack[i] > 0 || out.coupling_slack > 0) out.fault_flags |= SOFT_RELAXED;
            }
        }
    }
    previous_ = out.tau_safe;
    out.state = fsm_.state();
    out.latched_flags = fsm_.latched();
    TelemetryFrame frame{c.dof, in.t_now, in.dt, {}, {}, out};
    std::copy_n(in.q.begin(), c.dof, frame.q.begin());
    std::copy_n(in.dq.begin(), c.dof, frame.dq.begin());
    telemetry_.push(frame);
    return out;
}
}
