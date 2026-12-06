#pragma once
#include "roboguard/types.hpp"

namespace roboguard {
// Config is validated at pipeline construction. Only [0,dof) is active.
FilterResult project(const GuardrailConfig&, const Axes& q, const Axes& dq,
                     const Axes& target, const Axes& previous, double dt) noexcept;
FilterResult project(const GuardrailConfig&, const Axes& q, const Axes& dq,
                     const Axes& target, const Axes& previous, double dt, double rate_scale) noexcept;
}
