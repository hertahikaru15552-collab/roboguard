#pragma once
#include <tuple>
#include <yaml-cpp/yaml.h>
#include <algorithm>
#include <cmath>
#include <cstdint>
#include <map>
#include <optional>
#include <vector>

namespace chaos {
// One tick is one millisecond. Counter-based draws do not depend on mode or queue state.
inline double draw(std::uint32_t seed, int tick, int lane) {
    std::uint32_t x=seed ^ (0x9e3779b9u*(tick+1u)) ^ (0x85ebca6bu*(lane+1u));
    x ^= x>>16; x*=0x7feb352du; x ^= x>>15; x*=0x846ca68bu; x ^= x>>16;
    return (double(x)+.5)/4294967296.;
}
template<class Torque> struct Packet { int issue; Torque tau; bool replay; };
template<class Torque> class Injector {
    using Message = Packet<Torque>;
public:
    Injector(const YAML::Node& n, std::uint32_t seed) :
        seed_(seed), start_(n["start_ms"].as<int>()), delay_(n["delay_ms"].as<int>()),
        jitter_(n["jitter_ms"].as<int>()), burst_(n["burst_start_ms"].as<int>()),
        width_(n["burst_ms"].as<int>()), lag_(n["replay_lag_ms"].as<int>()),
        loss_(n["loss_prob"].as<double>()), replay_(n["reorder_prob"].as<double>()),
        q_noise_(n["q_noise_rad"].as<double>()), v_noise_(n["dq_noise_rad_s"].as<double>()) {
        if (start_<0 || delay_<0 || delay_>60 || jitter_<0 || jitter_>60 || width_<0 ||
            burst_<0 || lag_<1 || lag_>60 || !(loss_>=0 && loss_<=1 && replay_>=0 && replay_<=1) ||
            (!std::isfinite(q_noise_) || !std::isfinite(v_noise_) || q_noise_<0 || v_noise_<0)) throw std::invalid_argument("invalid fault configuration");
    }
    double noise(int tick,int axis,bool velocity) const {
        if (tick<start_) return 0;
        return (2*draw(seed_,tick,(velocity?40:8)+axis)-1)*std::sqrt(3.)*(velocity?v_noise_:q_noise_);
    }
    std::optional<Message> transmit(int tick,const Torque& torque) {
        const bool active=tick>=start_;
        const bool blackout=tick>=burst_ && tick-burst_<width_;
        if (!blackout && !(active && draw(seed_,tick,0)<loss_)) {
            int delay=0;
            if (active) delay=std::clamp(delay_+int(draw(seed_,tick,1)*(2*jitter_+1))-jitter_,0,60);
            queue_[tick+delay].push_back({tick,torque,false});
            if (active && draw(seed_,tick,2)<replay_)
                queue_[tick+std::min(60,delay+lag_)].push_back({tick,torque,true});
        }
        auto batch=queue_.extract(tick);
        if (blackout || batch.empty()) return std::nullopt;
        // A replay wins this receive slot; within a class the latest issue wins.
        auto& packets=batch.mapped();
        return *std::max_element(packets.begin(),packets.end(),[](const auto& a,const auto& b){
            return std::tie(a.replay,a.issue)<std::tie(b.replay,b.issue);
        });
    }
private:
    std::uint32_t seed_;
    int start_,delay_,jitter_,burst_,width_,lag_;
    double loss_,replay_,q_noise_,v_noise_;
    std::map<int,std::vector<Message>> queue_;
};
}
