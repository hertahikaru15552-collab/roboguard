#pragma once
#include "roboguard/types.hpp"
#include <yaml-cpp/yaml.h>
#include <algorithm>
#include <vector>

namespace adapters {
inline roboguard::GuardrailConfig read_config(const YAML::Node& n) {
    using namespace roboguard;
    const auto names=n["joints"].as<std::vector<std::string>>();
    if (names.empty() || names.size()>kMaxDof) throw std::invalid_argument("invalid joint count");
    GuardrailConfig c(names.size());
    auto read=[&](const char* key,Axes& values) {
        const auto a=n[key].as<std::vector<double>>();
        if (a.size()!=c.dof) throw std::invalid_argument(key);
        std::copy(a.begin(),a.end(),values.begin());
    };
    read("q_min",c.q_min); read("q_max",c.q_max); read("q_soft_min",c.q_soft_min);
    read("q_soft_max",c.q_soft_max); read("tau_max",c.tau_max); read("dtau_max",c.dtau_max);
    read("dq_max",c.dq_max); read("power_max",c.power_max); read("kd",c.kd);

    std::copy(names.begin(),names.end(),c.joint_names.begin());
    c.age_soft=n["age_soft"].as<double>(); c.age_hard=n["age_hard"].as<double>();
    c.recovery_ticks=n["recovery_ticks"].as<unsigned>();
    c.degraded_target_scale=n["degraded_target_scale"].as<double>();
    c.degraded_rate_scale=n["degraded_rate_scale"].as<double>();
    c.monitor_tilt=n["monitor_tilt"].as<bool>(false);
    c.tilt_trip=n["tilt_trip"].as<double>(c.tilt_trip);
    c.validate(); return c;
}
}
