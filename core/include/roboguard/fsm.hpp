#pragma once
#include "roboguard/types.hpp"

namespace roboguard {
class Fsm {
public:
    FsmState advance(bool enable, bool reset, bool valid_command, FaultFlags flags,
                     bool trip, std::uint32_t recovery_ticks) noexcept;
    void stop(FaultFlags reason) noexcept;
    FsmState state() const noexcept { return state_; }
    FaultFlags latched() const noexcept { return latched_; }
private:
    FsmState state_ = FsmState::INIT;
    FaultFlags latched_{};
    std::uint32_t healthy_{};
    bool previous_reset_{};
};
}
