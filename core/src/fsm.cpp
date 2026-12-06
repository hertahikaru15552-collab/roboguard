#include "roboguard/fsm.hpp"

namespace roboguard {
void Fsm::stop(FaultFlags reason) noexcept {
    state_ = FsmState::ESTOP;
    latched_ |= reason;
    healthy_ = 0;
}

FsmState Fsm::advance(bool enable, bool reset, bool valid, FaultFlags flags,
                      bool trip, std::uint32_t recovery_ticks) noexcept {
    const bool rising = reset && !previous_reset_;
    previous_reset_ = reset;
    const bool fresh = valid && !(flags & (AGE_SOFT | AGE_HARD));
    const bool clean = fresh && !(flags & (OVER_SPEED | STALE_PACKET | INVALID_TIME | SEQ_GAP));
    if (!clean) healthy_ = 0;
    else if (healthy_ < recovery_ticks) ++healthy_;

    if (trip) {
        stop(flags);
    } else if (state_ == FsmState::ESTOP) {
        latched_ |= flags;
        if (rising && healthy_ == recovery_ticks) {
            state_ = FsmState::IDLE;
            latched_ = 0;
        }
    } else if (state_ == FsmState::INIT || !enable) {
        state_ = FsmState::IDLE;
    } else if (state_ == FsmState::IDLE) {
        if (fresh && !(flags & OVER_SPEED)) state_ = FsmState::ACTIVE;
    } else if (flags & AGE_HARD) {
        state_ = FsmState::SAFE_DAMPING;
        healthy_ = 0;
    } else if (state_ == FsmState::SAFE_DAMPING) {
        if (healthy_ == recovery_ticks) {
            state_ = FsmState::DEGRADED;
            healthy_ = 0;
        }
    } else if (flags & (AGE_SOFT | OVER_SPEED)) {
        state_ = FsmState::DEGRADED;
        healthy_ = 0;
    } else if (state_ == FsmState::DEGRADED && healthy_ == recovery_ticks) {
        state_ = FsmState::ACTIVE;
    }
    return state_;
}
}
