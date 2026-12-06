#include "scene.hpp"
#include <algorithm>
#include <cmath>
#include <numbers>
#include <stdexcept>

namespace ur {
namespace {
int id(const mjModel* m, mjtObj type, const char* name) {
    const int result = mj_name2id(m,type,name);
    if (result < 0) throw std::runtime_error(std::string("model lacks ")+name);
    return result;
}
}
Scene::Scene(const std::string& xml, bool wipe_task, double tilt_offset_deg,
             double friction, double extra_mass, double stiffness_scale) : wipe(wipe_task) {
    static_assert(mjVERSION_HEADER == 4000001);
    if (std::string(mj_versionString()) != "4.0.1") throw std::runtime_error("expected MuJoCo 4.0.1");
    if (!std::isfinite(extra_mass) || extra_mass<0 || !std::isfinite(tilt_offset_deg) ||
        !std::isfinite(stiffness_scale) || stiffness_scale<=0 || std::abs(tilt_offset_deg)>=45 || !std::isfinite(friction) || friction<0)
        throw std::invalid_argument("invalid payload, plane orientation or friction");
    char err[2048]{};
    std::unique_ptr<mjSpec,decltype(&mj_deleteSpec)> spec(
        mj_parseXML(xml.c_str(),nullptr,err,sizeof(err)),mj_deleteSpec);
    if (!spec) throw std::runtime_error(err);
    spec->option.timestep = dt;
    spec->option.cone = mjCONE_ELLIPTIC;
    for (auto e=mjs_firstElement(spec.get(),mjOBJ_ACTUATOR); e; e=mjs_nextElement(spec.get(),e)) {
        auto* a=mjs_asActuator(e);
        a->gaintype=mjGAIN_FIXED; a->gainprm[0]=1; a->biastype=mjBIAS_NONE;
        std::fill_n(a->biasprm,mjNBIAS,0.);
        a->ctrllimited=mjLIMITED_FALSE; // Physical actuator forcerange is common to all modes.
    }
    auto* wrist=mjs_findBody(spec.get(),"wrist_3_link");
    if (!wrist) throw std::runtime_error("missing wrist body");
    for (auto e=mjs_firstChild(wrist,mjOBJ_GEOM,0); e; e=mjs_nextChild(wrist,e,0)) {
        auto* g=mjs_asGeom(e); g->contype=g->conaffinity=0;
    }
    auto* mount=mjs_addBody(wrist,nullptr);
    mjs_setName(mount->element,"probe_mount");
    auto* sphere=mjs_addGeom(mount,nullptr);
    mjs_setName(sphere->element,"ee_probe");
    sphere->type=mjGEOM_SPHERE; sphere->pos[1]=.10; sphere->size[0]=.015; sphere->mass=.05;
    sphere->friction[0]=friction; sphere->condim=friction>0 ? 3 : 1;
    if (wipe) {
        auto* body=mjs_addBody(mjs_findBody(spec.get(),"world"),nullptr);
        mjs_setName(body->element,"work_table");
        body->mocap=1; body->pos[2]=-3;
        auto* g=mjs_addGeom(body,nullptr);
        mjs_setName(g->element,"table_top");
        g->type=mjGEOM_BOX; Eigen::Map<V3>(g->size)=V3(.2,.2,.02);
        g->condim=sphere->condim; g->friction[0]=sphere->friction[0];
    }
    nominal.reset(mj_compile(spec.get(),nullptr));
    if (!nominal) throw std::runtime_error(mjs_getError(spec.get()));
    plant.reset(mj_copyModel(nullptr,nominal.get()));
    truth.reset(mj_makeData(plant.get())); sensed.reset(mj_makeData(nominal.get()));
    auto* m=plant.get(); auto* d=truth.get();
    if (m->nv!=6 || m->nq!=6 || m->nu!=6) throw std::runtime_error("expected six torque axes");
    const char* names[]{"shoulder_pan","shoulder_lift","elbow","wrist_1","wrist_2","wrist_3"};
    for (int i=0;i<6;++i) {
        const double motor_limit=i<3 ? 150. : 28.;
        if (!m->actuator_forcelimited[i] || m->actuator_forcerange[2*i]!=-motor_limit ||
            m->actuator_forcerange[2*i+1]!=motor_limit)
            throw std::runtime_error("unexpected physical actuator force range");
        int j=id(m,mjOBJ_JOINT,names[i]);
        if (id(m,mjOBJ_ACTUATOR,names[i])!=i || m->actuator_trnid[2*i]!=j ||
            m->jnt_qposadr[j]!=i || m->jnt_dofadr[j]!=i || m->actuator_gear[6*i]!=1.)
            throw std::runtime_error("unexpected joint or actuator mapping");
    }
    tip=id(m,mjOBJ_SITE,"attachment_site"); probe=id(m,mjOBJ_GEOM,"ee_probe");
    if (extra_mass>0) {
        int mount_id=id(m,mjOBJ_BODY,"probe_mount");
        m->body_mass[mount_id]+=extra_mass;
        for (int j=0;j<3;++j) m->body_inertia[3*mount_id+j]+=.4*extra_mass*.015*.015;
        mj_setConst(m,d);
    }
    const double pi=std::numbers::pi;
    V6 initial;
    if (wipe) initial << -pi/2,-1.5708,1.5708,-1.5708,-1.5708,0.;
    else initial << -pi/2,-1.,1.2,-pi/2+1.-1.2,-.08,0.;
    Eigen::Map<V6>(d->qpos)=initial;
    mj_forward(m,d);
    origin=Read3(d->site_xpos+3*tip);
    mju_mat2Quat(orientation.data(),d->site_xmat+9*tip);
    if (wipe) {
        table=id(m,mjOBJ_GEOM,"table_top");
        // In the positive solref format, reference stiffness scales as 1/timeconst^2.
        // Set both partners so the contact parameter mixing rule preserves the factor.
        for (const int geom : {probe, table}) {
            double& time_constant = m->geom_solref[geom*mjNREF];
            time_constant /= std::sqrt(stiffness_scale);
            if (!std::isfinite(time_constant) || time_constant < 2*dt)
                throw std::invalid_argument("contact time constant is below solver resolution");
        }
        Eigen::Map<V3>(d->mocap_pos)=origin+V3(-.08,0,-.035);
        const double angle=(3+tilt_offset_deg)*pi/360.;
        d->mocap_quat[0]=std::cos(angle); d->mocap_quat[2]=std::sin(angle);
        mj_forward(m,d);
    }
}
V6 Scene::contact_wrench() const {
    V6 sum=V6::Zero();
    const auto* d=truth.get();
    const V3 center=Read3(d->site_xpos+3*tip);
    for (int i=0;i<d->ncon;++i) {
        const auto& c=d->contact[i];
        if (!((c.geom[0]==probe && c.geom[1]==table)||(c.geom[1]==probe && c.geom[0]==table))) continue;
        V6 local;
        mj_contactForce(plant.get(),d,i,local.data());
        const auto rotation=Eigen::Map<const R3>(c.frame).transpose();
        const double sign=c.geom[1]==probe ? 1. : -1.;
        const V3 force=sign*rotation*local.head<3>();
        sum.head<3>()+=force;
        sum.tail<3>()+=sign*rotation*local.tail<3>()+(Read3(c.pos)-center).cross(force);
    }
    return sum;
}
}
