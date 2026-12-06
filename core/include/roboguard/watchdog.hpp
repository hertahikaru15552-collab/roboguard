#pragma once
#include "roboguard/types.hpp"

namespace roboguard {
class Watchdog {
public:
    void update(const GuardrailConfig&, const GuardrailInput&, GuardrailOutput&,
                bool clock_valid = true) noexcept;
private:
    bool valid_{};
    std::uint64_t seq_{}, gaps_{}, ticks_{};
    double issue_{}, age_{};
    Axes request_{};
};
}
