#pragma once
#include <Eigen/Dense>
#include <mujoco/mujoco.h>
#include "roboguard/types.hpp"
#include <memory>

namespace go2sil {
constexpr double dt=.001, period=.40, stance=.63, gait_start=.55, target_speed=.30;
using Vec=Eigen::Vector3d;
using Mat=Eigen::Matrix<double,3,3,Eigen::RowMajor>;
using LegJac=Eigen::Matrix<double,3,18,Eigen::RowMajor>;
using Wrench=Eigen::Matrix<double,6,1>;
using Torques=Eigen::Matrix<double,12,1>;
constexpr const char* feet[]{"FL","FR","RL","RR"};
struct Plant {
    Plant(const std::string& scene,double friction,const roboguard::GuardrailConfig& cfg);
    Torques request(double t);
    std::array<Wrench,4> loads() const;
    double reference_speed(double t) const;
    double phase(double t) const;
    std::unique_ptr<mjModel,decltype(&mj_deleteModel)> m{nullptr,mj_deleteModel};
    std::unique_ptr<mjData,decltype(&mj_deleteData)> d{nullptr,mj_deleteData};
    int base{},floor{};
    std::array<int,4> foot{};
    std::array<int,12> motor{},qp{},qv{};
    std::array<Vec,4> rest{}, lift{}, land{};
    std::array<bool,4> was_stance{true,true,true,true};
    double mass{}, speed_error_integral{};
};
}
