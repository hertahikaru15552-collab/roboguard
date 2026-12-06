#include "roboguard/guardrail_pipeline.hpp"
#include <algorithm>
#include <chrono>
#include <cmath>
#include <iomanip>
#include <iostream>
#include <string_view>
#include <vector>

using namespace roboguard;

int main(int argc, char** argv) {
    const bool coupled = argc == 2 && std::string_view(argv[1]) == "--total-abs-power";
    if (argc != 1 && !coupled) return 1;
    using Clock = std::chrono::steady_clock;
    constexpr int warmup = 2000, samples = 100000;
    std::cout << "dof,steps,p50_us,p95_us,p99_us,p99_9_us\n";
    for (const std::size_t n : {6, 12, 29}) {
        GuardrailConfig config(n);
        if (coupled) {
            config.coupling = Coupling::TOTAL_ABS_POWER;
            config.coupling_limit = 12.0*n;
        }
        GuardrailPipeline pipe(config);
        GuardrailInput in{};
        in.enable = true;
        in.dt = config.nominal_dt;
        std::vector<double> times;
        times.reserve(samples);
        TelemetryFrame frame{};
        for (int k = 0; k < samples+warmup; ++k) {
            in.t_now = k*in.dt;
            in.has_command = k % 500 < 430;
            in.t_issue = in.t_now;
            in.seq_id = k;
            for (std::size_t j = 0; j < n; ++j) {
                const double phase = 0.011*k+0.31*j;
                in.q[j] = 1.98*std::sin(phase);
                in.dq[j] = (k % 500 < 50 ? 8.5 : 7.8)*std::cos(phase);
                in.tau_cmd[j] = 38*std::sin(phase+0.7);
            }
            const auto start = Clock::now();
            const auto out = pipe.step(in);
            const auto elapsed = Clock::now()-start;
            if (out.state == FsmState::ESTOP || (k >= warmup && !out.drive_enable) || !pipe.pop_telemetry(frame)) return 2;
            if (k >= warmup) times.push_back(std::chrono::duration<double,std::micro>(elapsed).count());
        }
        std::sort(times.begin(), times.end());
        auto percentile = [&](double p) { return times[std::size_t(std::ceil(p*samples))-1]; };
        std::cout << n << ',' << samples << std::fixed << std::setprecision(3)
                  << ',' << percentile(.50) << ',' << percentile(.95)
                  << ',' << percentile(.99) << ',' << percentile(.999) << '\n';
    }
}
