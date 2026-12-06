#include "roboguard/types.hpp"

#include <algorithm>
#include <cmath>
#include <numbers>
#include <stdexcept>

namespace roboguard {
GuardrailConfig::GuardrailConfig(std::size_t axes) : dof(axes) {
    // Synthetic defaults for tests and simulation. Adapters supply robot limits.
    for (std::size_t i = 0; i < kMaxDof; ++i) {
        joint_names[i] = "joint_" + std::to_string(i);
    }
    q_min.fill(-2); q_soft_min.fill(-1.5); q_soft_max.fill(1.5); q_max.fill(2);
    dq_max.fill(8); tau_max.fill(40); dtau_max.fill(1000); power_max.fill(150);
    kd.fill(2); weight.fill(1); tau_trip.fill(50); temp_trip.fill(80);
}

void GuardrailConfig::validate() const {
    auto positive = [](double x) { return std::isfinite(x) && x > 0; };
    if (!positive(degraded_target_scale) || degraded_target_scale > 1 ||
        !positive(degraded_rate_scale) || degraded_rate_scale > 1 || !dof || dof > kMaxDof || !positive(nominal_dt) || !positive(age_soft) ||
        !positive(age_hard) || age_hard <= age_soft || !positive(slack_weight) ||
        !recovery_ticks || !max_iterations || max_iterations > 256 ||
        (monitor_tilt && (!positive(tilt_trip) || tilt_trip > std::numbers::pi))) {
        throw std::invalid_argument("invalid dimensions, timing, solver or tilt configuration");
    }
    if (coupling != Coupling::OFF && coupling != Coupling::LINEAR &&
        coupling != Coupling::TOTAL_ABS_POWER) {
        throw std::invalid_argument("unknown coupling mode");
    }
    if (coupling != Coupling::OFF &&
        (!std::isfinite(coupling_limit) || !positive(coupling_weight) ||
         (coupling == Coupling::TOTAL_ABS_POWER && coupling_limit <= 0))) {
        throw std::invalid_argument("invalid coupling parameters");
    }
    for (std::size_t i = 0; i < dof; ++i) {
        const auto first = joint_names.begin();
        if (joint_names[i].empty() || std::find(first, first+i, joint_names[i]) != first+i ||
            !std::isfinite(q_min[i]) || !std::isfinite(q_max[i]) ||
            !(q_min[i] < q_soft_min[i] && q_soft_min[i] < q_soft_max[i] &&
              q_soft_max[i] < q_max[i]) || !positive(q_max[i]-q_soft_max[i]) ||
            !positive(q_soft_min[i]-q_min[i]) || !positive(dq_max[i]) || !positive(tau_max[i]) ||
            !positive(dtau_max[i]) || !positive(power_max[i]) || !positive(weight[i]) ||
            !std::isfinite(kd[i]) || kd[i] < 0 ||
            (monitor_tau && !positive(tau_trip[i])) ||
            (monitor_temp && !std::isfinite(temp_trip[i])) ||
            (coupling == Coupling::LINEAR && !std::isfinite(coupling_row[i]))) {
            throw std::invalid_argument("invalid axis configuration at " + std::to_string(i));
        }
    }
}
}  // namespace roboguard
