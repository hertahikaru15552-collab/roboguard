#include "go2_guard/plant.hpp"
#include <algorithm>
#include <cmath>
#include <numbers>
#include <stdexcept>

namespace go2sil {
using Map3=Eigen::Map<const Vec>;
using Rot=Eigen::Map<const Mat>;
namespace {
int id(const mjModel* m,mjtObj type,const std::string& name) {
    const int idx=mj_name2id(m,type,name.c_str());
    if (idx<0) throw std::runtime_error("missing MJCF object "+name);
    return idx;
}
Mat skew(const Vec& p) {
    Mat a;
    a<<0,-p.z(),p.y(),p.z(),0,-p.x(),-p.y(),p.x(),0;
    return a;
}
}
Plant::Plant(const std::string& scene,double friction,const roboguard::GuardrailConfig& c) {
    static_assert(mjVERSION_HEADER==4000001);
    if(mj_version()!=mjVERSION_HEADER) throw std::runtime_error("MuJoCo SDK version mismatch");
    char error[2048]{};
    m.reset(mj_loadXML(scene.c_str(),nullptr,error,sizeof(error)));
    if (!m) throw std::runtime_error(error);
    if(m->nu!=12 || m->nv!=18 || m->nq!=19 || c.dof!=12)
        throw std::runtime_error("expected floating base and twelve actuators");
    if(!std::isfinite(friction) || friction<0) throw std::invalid_argument("invalid friction");
    m->opt.timestep=dt;
    base=id(m.get(),mjOBJ_BODY,"base"); floor=id(m.get(),mjOBJ_GEOM,"floor");
    // Give the plane priority so its friction coefficient also applies to body contacts.
    m->geom_priority[floor]=1;
    m->geom_friction[3*floor]=friction;
    for(int i=0;i<12;++i) {
        auto name=c.joint_names[i];
        const int a=motor[i]=id(m.get(),mjOBJ_ACTUATOR,name);
        const int j=id(m.get(),mjOBJ_JOINT,name+"_joint");
        qp[i]=m->jnt_qposadr[j]; qv[i]=m->jnt_dofadr[j];
        const std::string expected=std::string(feet[i/3])+"_"+std::array{"hip","thigh","calf"}[i%3];
        const double limit=i%3==2?45.43:23.7;
        if(name!=expected || m->actuator_trnid[2*a]!=j || m->actuator_gear[6*a]!=1 ||
           !m->actuator_ctrllimited[a] || m->actuator_ctrlrange[2*a]!=-limit ||
           m->actuator_ctrlrange[2*a+1]!=limit || c.q_min[i]<m->jnt_range[2*j] ||
           c.q_max[i]>m->jnt_range[2*j+1]) throw std::runtime_error("MJCF/config joint mapping: "+name);
    }
    d.reset(mj_makeData(m.get()));
    mj_resetDataKeyframe(m.get(),d.get(),id(m.get(),mjOBJ_KEY,"home"));
    mj_forward(m.get(),d.get());
    for(int l=0;l<4;++l) {
        foot[l]=id(m.get(),mjOBJ_GEOM,feet[l]);
        rest[l]=Map3(d->geom_xpos+3*foot[l])-Map3(d->xpos+3*base);
    }
    mass=mj_getTotalmass(m.get());
}
double Plant::phase(double t) const { return std::fmod(std::max(0.,t-gait_start)/period,1.); }
double Plant::reference_speed(double t) const {
    return target_speed*std::clamp((t-gait_start)/.45,0.,1.);
}
Torques Plant::request(double t) {
    const auto* data=d.get();
    const Mat rotation=Rot(data->xmat+9*base);
    const Vec pos=Map3(data->xpos+3*base), vel=Map3(data->qvel);
    const Vec omega=rotation*Map3(data->qvel+3);
    const double vx=reference_speed(t);
    const Vec desired_vel(vx,std::clamp(-2.*pos.y(),-.4,.4),0.);
    std::array<LegJac,4> jac;
    std::array<Vec,4> p;
    std::array<double,4> phases;
    std::array<bool,4> support;
    Eigen::Matrix<double,6,12> mapping=Eigen::Matrix<double,6,12>::Zero();
    for(int l=0;l<4;++l) {
        p[l]=Map3(data->geom_xpos+3*foot[l]);
        mj_jacGeom(m.get(),data,jac[l].data(),nullptr,foot[l]);
        phases[l]=std::fmod(phase(t)+(l==1 || l==2?.5:0.),1.);
        support[l]=t<gait_start || phases[l]<stance;
        if(support[l]) {
            mapping.block<3,3>(0,3*l).setIdentity();
            mapping.block<3,3>(3,3*l)=skew(p[l]-Map3(data->subtree_com+3*base));
        } else if(was_stance[l]) {
            lift[l]=p[l];
            land[l]=pos+rest[l]+vel*((1-stance)*period)+desired_vel*(stance*period*.5)
                    +.065*(vel-desired_vel);
            land[l].z()=.022;
        }
        was_stance[l]=support[l];
    }
    speed_error_integral=std::clamp(speed_error_integral+(vx-vel.x())*dt,-.16,.16);
    Wrench goal;
    goal.head<3>()=mass*(Vec(0,0,9.81+110*(.29-pos.z())-13*vel.z())
                         +Vec(8*(vx-vel.x())+12*speed_error_integral,5*(desired_vel.y()-vel.y()),0));
    const Vec attitude=.5*(rotation.col(0).cross(Vec::UnitX())+
                            rotation.col(1).cross(Vec::UnitY())+rotation.col(2).cross(Vec::UnitZ()));
    goal.tail<3>()=Vec(52,52,20).cwiseProduct(attitude)-Vec(5,5,2).cwiseProduct(omega);
    Eigen::Matrix<double,6,6> normal=mapping*mapping.transpose();
    normal.diagonal().array()+=.0005;
    const Torques forces=mapping.transpose()*normal.ldlt().solve(goal);
    Torques command;
    for(int l=0;l<4;++l) {
        Vec applied;
        if(support[l]) {
            Vec f=forces.segment<3>(3*l);
            f.z()=std::clamp(f.z(),0.,170.);
            const double tangent=f.head<2>().norm(), budget=.75*f.z();
            if(tangent>budget) f.head<2>()*=budget/tangent;
            applied=-f;
        } else {
            const double u=(phases[l]-stance)/(1.-stance), duration=(1.-stance)*period;
            const double blend=u*u*(3-2*u), db=6*u*(1-u)/duration;
            Vec desired=lift[l]+blend*(land[l]-lift[l]);
            Vec desired_v=db*(land[l]-lift[l]);
            desired.z()+=.055*std::pow(std::sin(std::numbers::pi*u),2);
            desired_v.z()+=.055*std::numbers::pi*std::sin(2*std::numbers::pi*u)/duration;
            applied=760*(desired-p[l])+14*(desired_v-jac[l]*Eigen::Map<const Eigen::Matrix<double,18,1>>(data->qvel));
        }
        for(int h=0;h<3;++h) {
            const int i=3*l+h;
            command[i]=jac[l].col(qv[i]).dot(applied)+data->qfrc_bias[qv[i]]-.15*data->qvel[qv[i]];
        }
    }
    return command;
}
std::array<Wrench,4> Plant::loads() const {
    std::array<Wrench,4> out;
    for(auto& w:out) w.setZero();
    for(int k=0;k<d->ncon;++k) {
        const auto& c=d->contact[k];
        for(int l=0;l<4;++l) {
            if(!((c.geom[0]==floor && c.geom[1]==foot[l])||(c.geom[1]==floor && c.geom[0]==foot[l]))) continue;
            Wrench local;
            mj_contactForce(m.get(),d.get(),k,local.data());
            const double sign=c.geom[1]==foot[l]?1.:-1.;
            const Vec f=sign*Rot(c.frame).transpose()*local.head<3>();
            out[l].head<3>()+=f;
            out[l].tail<3>()+=sign*Rot(c.frame).transpose()*local.tail<3>()
                              +(Map3(c.pos)-Map3(d->geom_xpos+3*foot[l])).cross(f);
        }
    }
    return out;
}
}
