#include "scene.hpp"
#include <algorithm>
#include <cmath>
#include <numbers>

namespace ur {
Control Controller::compute(const Scene& scene,double t,double previous_fz) {
    const auto* m=scene.nominal.get(); const auto* d=scene.sensed.get();
    const int tip=scene.tip;
    M6 j,mass;
    mj_jacSite(m,d,j.data(),j.data()+18,tip);
    mj_fullM(m,d,mass.data());
    const V3 pos=Read3(d->site_xpos+3*tip);
    const V6 vel=Read6(d->qvel), twist=j*vel;
    double actual[4], inverse[4], delta[4];
    V3 rot_error;
    mju_mat2Quat(actual,d->site_xmat+9*tip); mju_negQuat(inverse,actual);
    mju_mulQuat(delta,scene.orientation.data(),inverse); mju_quat2Vel(rot_error.data(),delta,1.);
    Control out{}; out.target=scene.origin;
    if (scene.wipe) {
        const double u=std::clamp((t-1.)/3.,0.,1.);
        const double omega=2*std::numbers::pi/3;
        const double phase=3*omega*u*u*u*(10-15*u+6*u*u);
        const double speed=omega*30*u*u*(1-u)*(1-u);
        const double accel=omega*20*u*(1-u)*(1-2*u);
        const V3 radial(std::cos(phase),std::sin(phase),0), tangent(-radial.y(),radial.x(),0);
        out.target+=.08*(radial-V3::UnitX());
        V6 command;
        command.head<3>()=.08*(accel*tangent-speed*speed*radial)+400*(out.target-pos)
                          +40*(.08*speed*tangent-twist.head<3>());
        command[2]=0;
        command.tail<3>()=400*rot_error-40*twist.tail<3>();
        M6 inv_inertia=j*mass.ldlt().solve(j.transpose()), jdot;
        inv_inertia.diagonal().array()+=1e-6;
        mj_jacDot(m,d,jdot.data(),jdot.data()+18,d->site_xpos+3*tip,m->site_bodyid[tip]);
        V6 wrench=inv_inertia.ldlt().solve(command-jdot*vel);
        filtered_fz_+=dt/(.0113+dt)*(previous_fz-filtered_fz_);
        const double desired=10*std::min(1.,t/.4);
        const double error=desired-filtered_fz_;
        integral_=std::clamp(integral_+dt*error,-10.,10.);
        wrench[2]=-(desired+.5*error+12*integral_)-50*twist[2];
        out.request=j.transpose()*wrench+Read6(d->qfrc_bias);
    } else {
        const double u=std::clamp((t<.8?t:1.6-t)/.8,0.,1.);
        out.target.y()-=.05*u*u*u*(10-15*u+6*u*u);
        V6 desired;
        desired.head<3>()=8*(out.target-pos);
        desired[1]+=(t<.8?-1.:1.)*.05/.8*30*u*u*(1-u)*(1-u);
        desired.tail<3>()=.30*8*rot_error;
        j.bottomRows<3>()*=.30;
        Eigen::JacobiSVD<M6> svd(j,Eigen::ComputeFullU|Eigen::ComputeFullV);
        const V6 s=svd.singularValues();
        out.sigma_min=s.minCoeff();
        // Weak DLS deliberately exposes wrist amplification at the torque interface.
        V6 gains=s.array()/(s.array().square()+.004*.004);
        V6 qdot=svd.matrixV()*gains.asDiagonal()*svd.matrixU().transpose()*desired;
        out.requested_speed=qdot.cwiseAbs().maxCoeff();
        out.request=mass*(65*(qdot-vel))+Read6(d->qfrc_bias);
    }
    return out;
}
}
