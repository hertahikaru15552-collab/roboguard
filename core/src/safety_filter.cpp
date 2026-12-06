#include "roboguard/safety_filter.hpp"

#include <algorithm>
#include <cmath>
#include <limits>
#include <numeric>

namespace roboguard {
namespace {
// Each soft row contributes rho/2 * max(0, a*t-b)^2.
struct Row {
    double a{}, b{};
    double slack(double t) const { return std::max(0.0, a*t-b); }
};
struct Segment {
    double lo, hi, slope, rhs, coupling_gradient;
};
struct Axis {
    Row position{}, speed{}, power{};
    double coefficient{};
    std::array<Segment, 5> pieces;
    std::size_t count{};

    double solve(double lambda) const {
        for (std::size_t j = 0; j < count; ++j) {
            const auto& p = pieces[j];
            const double x = (p.rhs - lambda*p.coupling_gradient) / p.slope;
            if (!std::isfinite(x)) return std::numeric_limits<double>::quiet_NaN();
            if (x <= p.hi || j+1 == count) return std::clamp(x, p.lo, p.hi);
        }
        return std::numeric_limits<double>::quiet_NaN();
    }
};

bool prepare(Axis& axis, const GuardrailConfig& c, std::size_t i, double q, double v,
             double target, double prev, double dt, double rate_scale) {
    const double cap = c.tau_max[i];
    const double step = (c.dtau_max[i]*dt)*rate_scale;
    if (!std::isfinite(q) || !std::isfinite(v) || !std::isfinite(target) ||
        !std::isfinite(prev) || !std::isfinite(step) || std::abs(prev) > cap) return false;
    double lo = std::max(-cap, prev-step);
    double hi = std::min(cap, prev+step);
    // Round inward if floating-point addition put an endpoint beyond the hard rate.
    if (prev-lo > step) lo = std::nextafter(lo, prev);
    if (hi-prev > step) hi = std::nextafter(hi, prev);
    if (!(lo <= hi)) return false;

    if (q >= c.q_soft_max[i]) {
        const double fraction = (c.q_max[i]-q)/(c.q_max[i]-c.q_soft_max[i]);
        axis.position = {1, cap*std::clamp(fraction, 0.0, 1.0)};
    } else if (q <= c.q_soft_min[i]) {
        const double fraction = (q-c.q_min[i])/(c.q_soft_min[i]-c.q_min[i]);
        axis.position = {-1, cap*std::clamp(fraction, 0.0, 1.0)};
    }
    if (std::abs(v) >= c.dq_max[i]) axis.speed = {std::copysign(1.0, v), 0};
    axis.power = {v, c.power_max[i]};
    const bool absolute = c.coupling == Coupling::TOTAL_ABS_POWER;
    axis.coefficient = absolute ? std::abs(v) : c.coupling_row[i];
    if (c.coupling == Coupling::OFF) axis.coefficient = 0;

    // Three hinge breakpoints, plus zero for the absolute-power subgradient.
    std::array<double, 6> knots{lo};
    std::size_t n = 1;
    auto insert = [&](double x) {
        if (!(lo < x && x < hi)) return;
        std::size_t pos = n;
        while (pos > 0 && knots[pos-1] > x) { knots[pos] = knots[pos-1]; --pos; }
        knots[pos] = x;
        ++n;
    };
    const std::array rows{axis.position, axis.speed, axis.power};
    for (const Row& r : rows) if (r.a != 0) insert(r.b/r.a);
    if (absolute) insert(0);
    knots[n++] = hi;
    for (std::size_t j = 1; j < n; ++j) {
        if (knots[j] == knots[j-1] && lo < hi) continue;
        const double mid = std::midpoint(knots[j-1], knots[j]);
        double slope = c.weight[i], rhs = slope*target;
        for (const Row& r : rows) {
            if (r.a*mid > r.b) {
                slope += c.slack_weight*r.a*r.a;
                rhs += c.slack_weight*r.a*r.b;
            }
        }
        if (!std::isfinite(slope) || !std::isfinite(rhs)) return false;
        const double a = absolute && mid < 0 ? -axis.coefficient : axis.coefficient;
        axis.pieces[axis.count++] = {knots[j-1], knots[j], slope, rhs, a};
    }
    return true;
}
} // namespace

FilterResult project(const GuardrailConfig& c, const Axes& q, const Axes& dq,
                     const Axes& target, const Axes& previous, double dt) noexcept {
    return project(c,q,dq,target,previous,dt,1.);
}

FilterResult project(const GuardrailConfig& c, const Axes& q, const Axes& dq,
                     const Axes& target, const Axes& previous, double dt, double rate_scale) noexcept {
    FilterResult out{};
    if (!(rate_scale > 0 && rate_scale <= 1)) return out;
    if (!c.dof || c.dof > kMaxDof || !std::isfinite(dt) || dt <= 0) return out;
    std::array<Axis, kMaxDof> axes;
    for (std::size_t i = 0; i < c.dof; ++i) {
        if (!prepare(axes[i], c, i, q[i], dq[i], target[i], previous[i], dt, rate_scale)) return out;
    }
    // At the optimum lambda = rho_group * max(0, group(tau)-limit).
    // Each box-constrained scalar minimizer makes group(tau(lambda)) nonincreasing.
    auto evaluate = [&](double lambda) {
        double group = 0;
        for (std::size_t i = 0; i < c.dof; ++i) {
            const double t = axes[i].solve(lambda);
            out.tau[i] = t;
            group += axes[i].coefficient * (c.coupling == Coupling::TOTAL_ABS_POWER ?
                                             std::abs(t) : t);
        }
        return group;
    };
    double group = evaluate(0);
    if (!std::isfinite(group)) return out;
    if (c.coupling != Coupling::OFF && group > c.coupling_limit) {
        double lo = 0, hi = c.coupling_weight*(group-c.coupling_limit);
        if (!std::isfinite(hi)) return out;
        bool converged = false;
        for (std::uint32_t k = 0; k < c.max_iterations; ++k) {
            const double lambda = std::midpoint(lo, hi);
            group = evaluate(lambda);
            const double residual = (group-c.coupling_limit) - lambda/c.coupling_weight;
            if (!std::isfinite(residual)) return out;
            if (residual == 0 || hi-lo <= 1e-13*std::max(1.0, lambda)) {
                converged = true;
                break;
            }
            if (residual > 0) lo = lambda;
            else hi = lambda;
        }
        if (!converged) return out;
    }
    if (c.coupling != Coupling::OFF) out.coupling_slack = std::max(0.0, group-c.coupling_limit);
    for (std::size_t i = 0; i < c.dof; ++i) {
        const auto& a = axes[i];
        const double t = out.tau[i];
        out.position_slack[i] = a.position.slack(t);
        out.speed_slack[i] = a.speed.slack(t);
        out.power_slack[i] = a.power.slack(t);
        if (!std::isfinite(t) || !std::isfinite(out.power_slack[i])) return out;
    }
    out.valid = true;
    return out;
}
}
