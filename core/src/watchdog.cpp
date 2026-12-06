#include "roboguard/watchdog.hpp"
#include <algorithm>
#include <cmath>
#include <limits>

namespace roboguard {
void Watchdog::update(const GuardrailConfig& c, const GuardrailInput& in,
                      GuardrailOutput& out, bool clock_valid) noexcept {
    bool accepted = false;
    auto& f = out.fault_flags;
    if (clock_valid && in.has_command) {
        const auto end = in.tau_cmd.begin() + c.dof;
        if (!std::isfinite(in.t_issue) || !std::all_of(in.tau_cmd.begin(), end,
                [](double x) { return std::isfinite(x); })) {
            f |= NONFINITE | FILTER_FAILURE;
        } else if (in.t_issue > in.t_now) {
            f |= INVALID_TIME;
        } else if (valid_ && (in.seq_id <= seq_ || in.t_issue < issue_)) {
            f |= STALE_PACKET;
        } else {
            if (valid_ && in.seq_id - seq_ > 1) {
                f |= SEQ_GAP;
                out.sequence_gap = in.seq_id - seq_ - 1;
                gaps_ += out.sequence_gap;
            }
            valid_ = accepted = true;
            seq_ = in.seq_id;
            issue_ = in.t_issue;
            std::copy(in.tau_cmd.begin(), end, request_.begin());
        }
    }
    if (accepted) ticks_ = 0;
    else if (ticks_ < std::numeric_limits<std::uint64_t>::max()) ++ticks_;
    out.command_valid = valid_;
    out.accepted_seq = seq_;
    out.missing_sequences = gaps_;
    out.ticks_without_accept = ticks_;
    out.tau_raw = request_;
    if (clock_valid && valid_) age_ = in.t_now - issue_;
    out.plan_age = age_;
    if (!std::isfinite(out.plan_age)) f |= NONFINITE | FILTER_FAILURE;
    if (out.plan_age >= c.age_hard) f |= AGE_HARD;
    else if (out.plan_age >= c.age_soft) f |= AGE_SOFT;
}
}
