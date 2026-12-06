#pragma once
#include <mujoco/mujoco.h>
#include <Eigen/Dense>
#include <memory>
#include <string>

namespace ur {
using V3 = Eigen::Vector3d;
using V6 = Eigen::Matrix<double,6,1>;
using M6 = Eigen::Matrix<double,6,6,Eigen::RowMajor>;
using R3 = Eigen::Matrix<double,3,3,Eigen::RowMajor>;
using Read3 = Eigen::Map<const V3>;
using Read6 = Eigen::Map<const V6>;
using Model = std::unique_ptr<mjModel, decltype(&mj_deleteModel)>;
using Data = std::unique_ptr<mjData, decltype(&mj_deleteData)>;
constexpr double dt = .001;
struct Scene {
    Model nominal{nullptr,mj_deleteModel}, plant{nullptr,mj_deleteModel};
    Data truth{nullptr,mj_deleteData}, sensed{nullptr,mj_deleteData};
    bool wipe;
    int tip{}, probe{}, table{};
    V3 origin;
    Eigen::Vector4d orientation;

    Scene(const std::string& xml, bool wipe_task, double tilt_offset_deg,
          double friction, double extra_mass, double stiffness_scale);
    V6 contact_wrench() const;
};

struct Control {
    V6 request;
    V3 target;
    double sigma_min{}, requested_speed{};
};
class Controller {
public:
    Control compute(const Scene&, double t, double previous_fz);
private:
    double filtered_fz_{}, integral_{};
};
}
