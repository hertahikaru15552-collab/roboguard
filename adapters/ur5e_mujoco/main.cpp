#include "../common/config.hpp"
#include "faults.hpp"
#include "roboguard/guardrail_pipeline.hpp"
#include <filesystem>
#include <fstream>
#include <iomanip>
#include <iostream>
#include <limits>

namespace fs=std::filesystem;
using namespace ur;
using namespace roboguard;
namespace {
std::ofstream file(const fs::path& path) {
    std::ofstream f(path);
    f.exceptions(std::ios::failbit|std::ios::badbit);
    f<<std::setprecision(17);
    return f;
}

struct Baseline {
    V6 held=V6::Zero(), previous=V6::Zero();
    int accepted=-1;
    std::uint64_t gaps{},missing_ticks{};
    GuardrailOutput step(int k,const std::optional<Packet>& packet,const GuardrailConfig& c,bool clamp) {
        GuardrailOutput o;
        if (packet) {
            o.sequence_gap=accepted>=0 && packet->issue>accepted ? packet->issue-accepted-1 : 0;
            gaps+=o.sequence_gap; accepted=packet->issue; held=packet->tau; missing_ticks=0;
        } else ++missing_ticks;
        o.command_valid=accepted>=0; o.drive_enable=k>0 && o.command_valid;
        o.accepted_seq=std::max(0,accepted); o.plan_age=o.command_valid?(k-accepted)*dt:0;
        o.state=o.drive_enable?FsmState::ACTIVE:FsmState::IDLE;
        o.missing_sequences=gaps; o.ticks_without_accept=missing_ticks;
        for (int i=0;i<6;++i) {
            o.tau_raw[i]=held[i];
            o.tau_safe[i]=o.drive_enable?(clamp?std::clamp(held[i],-c.tau_max[i],c.tau_max[i]):held[i]):0;
            o.dtau_dt[i]=o.drive_enable?(o.tau_safe[i]-previous[i])/dt:0;
            previous[i]=o.tau_safe[i];
        }
        return o;
    }
};

void header(std::ostream& f) {
    f<<"t_now_s,dt_s,state,fault_flags,latched_flags,command_valid,drive_enable,accepted_seq,"
        "sequence_gap,missing_sequences,ticks_without_accept,plan_age_s,solve_us,coupling_slack";
    for (const auto& [name,unit]:{std::pair{"q","rad"},{"dq","rad_s"},{"tau_raw","Nm"},
            {"tau_safe","Nm"},{"dtau_dt","Nm_s"},{"position_slack","Nm"},{"speed_slack","Nm"},
            {"power_slack","W"},{"tau_applied","Nm"},{"q_sensed","rad"},{"dq_sensed","rad_s"}})
        for (int j=0;j<6;++j) f<<','<<name<<'_'<<j<<'_'<<unit;
    f<<",received_seq,replay,sigma_min_m,requested_speed_rad_s,target_x,target_y,target_z,x,y,z\n";
}
void row(std::ostream& f,const GuardrailOutput& o,double t,const V6& q,const V6& v,
         const Scene& scene,const Control& ctrl,const std::optional<Packet>& received) {
    f<<t<<','<<dt<<','<<int(o.state)<<','<<o.fault_flags<<','<<o.latched_flags<<','<<o.command_valid
     <<','<<o.drive_enable<<','<<o.accepted_seq<<','<<o.sequence_gap<<','<<o.missing_sequences
     <<','<<o.ticks_without_accept<<','<<o.plan_age<<','<<o.solve_us<<','<<o.coupling_slack;
    const double* arrays[]={q.data(),v.data(),o.tau_raw.data(),o.tau_safe.data(),o.dtau_dt.data(),
        o.position_slack.data(),o.speed_slack.data(),o.power_slack.data(),scene.truth->qfrc_actuator,
        scene.sensed->qpos,scene.sensed->qvel};
    for (auto a:arrays) for (int j=0;j<6;++j) f<<','<<a[j];
    f<<','<<(received?received->issue:-1)<<','<<(received && received->replay)
     <<','<<ctrl.sigma_min<<','<<ctrl.requested_speed;
    for (int i=0;i<3;++i) f<<','<<ctrl.target[i];
    for (int i=0;i<3;++i) f<<','<<scene.truth->site_xpos[3*scene.tip+i];
    f<<'\n';
}

void simulate(const YAML::Node& job,const fs::path& dest) {
    const auto task=job["task"].as<std::string>(), mode=job["mode"].as<std::string>();
    const bool wipe=task=="tilted_wipe", guarded=mode=="roboguard";
    if ((!wipe && task!="near_singular") || (!guarded && mode!="raw" && mode!="clamp_only"))
        throw std::invalid_argument("unknown task/mode");
    int steps=job["steps"].as<int>();
    if (steps<1 || steps>1000000) throw std::invalid_argument("invalid trial length");
    auto faults=job["faults"];
    const auto seed=job["seed"].as<std::uint32_t>();
    Injector injector(faults,seed);
    auto c=adapters::read_config(job["guardrail"]);
    if (c.dof!=6) throw std::invalid_argument("expected six UR5e axes");
    Scene scene(job["model_xml"].as<std::string>(),wipe,faults["tilt_offset_deg"].as<double>(),
                faults["friction_coefficient"].as<double>(),faults["payload_kg"].as<double>(),
                faults["contact_stiffness_scale"].as<double>(1.));
    const auto* m=scene.plant.get(); auto* d=scene.truth.get(); auto* sense=scene.sensed.get();
    for (int j=0;j<6;++j)
        if (c.joint_names[j]!=mj_id2name(m,mjOBJ_ACTUATOR,j)) throw std::invalid_argument("config joint order");
    GuardrailPipeline pipeline(c);
    Baseline baseline; Controller controller;
    fs::create_directories(dest);
    auto log=file(dest/"telemetry.csv"); header(log);
    std::ofstream loads;
    if (wipe) { loads=file(dest/"wrench.csv"); loads<<"t,Fx,Fy,Fz,Mx,My,Mz\n"; }
    V6 previous_wrench=V6::Zero();
    double err2=0,force2=0,minimum_sigma=1,peak_speed=0,peak_request_speed=0,contact_shock=0,shock_t=0;
    int scored=0,touch=0,degraded=0,damping=0,estop=0,disabled=0,limit=0,stale=0,hardware_clip=0;
    // The wipe score starts after the approach; short diagnostic trials score their whole trace.
    const int first_score=wipe && steps>1000 ? 1000:0;
    for (int k=0;k<steps;++k) {
        const double t=k*dt;
        mj_step1(m,d);
        const V6 q=Read6(d->qpos), v=Read6(d->qvel);
        GuardrailInput in{};
        for (int j=0;j<6;++j) {
            in.q[j]=sense->qpos[j]=q[j]+injector.noise(k,j,false);
            in.dq[j]=sense->qvel[j]=v[j]+injector.noise(k,j,true);
        }
        mj_fwdPosition(scene.nominal.get(),sense);
        mj_fwdVelocity(scene.nominal.get(),sense);
        const Control cmd=controller.compute(scene,t,previous_wrench[2]);
        if (!cmd.request.allFinite()) throw std::runtime_error("nonfinite controller output");
        const auto packet=injector.transmit(k,cmd.request);
        in.t_now=t; in.dt=dt; in.enable=k>0; in.has_command=packet.has_value();
        if (packet) {
            in.t_issue=packet->issue*dt; in.seq_id=packet->issue;
            std::copy_n(packet->tau.data(),6,in.tau_cmd.begin());
        }
        const auto out=guarded?pipeline.step(in):baseline.step(k,packet,c,mode=="clamp_only");
        if (guarded) { TelemetryFrame drained; pipeline.pop_telemetry(drained); }
        std::copy_n(out.tau_safe.begin(),6,d->ctrl);
        const V3 error=cmd.target-Read3(d->site_xpos+3*scene.tip);
        mj_step2(m,d); // contact, actuator force and site pose still refer to this force evaluation.
        if (!Read6(d->qpos).allFinite() || std::abs(d->time-(k+1)*dt)>1e-8)
            throw std::runtime_error("MuJoCo instability/time reset");
        bool hit=false, clipped=false;
        for (int j=0;j<6;++j) {
            hit |= q[j]<c.q_min[j] || q[j]>c.q_max[j];
            clipped |= std::abs(d->qfrc_actuator[j]-d->ctrl[j])>1e-7;
        }
        limit+=hit; hardware_clip+=clipped;
        row(log,out,t,q,v,scene,cmd,packet);
        const V6 wrench=wipe?scene.contact_wrench():V6::Zero();
        if (wipe) {
            loads<<t; for (double component:wrench) loads<<','<<component; loads<<'\n';
            const double shock=(wrench-previous_wrench).head<3>().norm()/dt;
            if (shock>contact_shock) {contact_shock=shock; shock_t=t;}
        }
        previous_wrench=wrench;
        if (k>=first_score) {
            ++scored; err2+=wipe?error.head<2>().squaredNorm():error.squaredNorm();
            force2+=std::pow(wrench[2]-10,2); touch+=wrench[2]>.1;
        }
        minimum_sigma=std::min(minimum_sigma,cmd.sigma_min);
        peak_speed=std::max(peak_speed,v.cwiseAbs().maxCoeff());
        peak_request_speed=std::max(peak_request_speed,cmd.requested_speed);
        degraded+=out.state==FsmState::DEGRADED; damping+=out.state==FsmState::SAFE_DAMPING;
        estop+=out.state==FsmState::ESTOP; disabled+=!out.drive_enable;
        stale+=bool(out.fault_flags & STALE_PACKET);
    }
    for (int i=0;i<mjNWARNING;++i)
        if (d->warning[i].number) throw std::runtime_error("MuJoCo warning "+std::to_string(i));
    std::map<std::string,double> metrics{
        {"steps",steps*1.},{"tracking_rmse_mm",1000*std::sqrt(err2/scored)},{"score_start_s",first_score*dt},
        {"peak_speed_rad_s",peak_speed},{"degraded_frames",degraded*1.},{"damping_frames",damping*1.},
        {"estop_frames",estop*1.},{"disabled_frames",disabled*1.},{"hard_limit_frames",limit*1.},
        {"stale_rejections",stale*1.},{"hardware_clip_frames",hardware_clip*1.}};
    if (wipe) {
        metrics["force_rmse_N"]=std::sqrt(force2/scored); metrics["contact_rate"]=double(touch)/scored;
        metrics["peak_contact_dF_N_s"]=contact_shock; metrics["contact_shock_time_s"]=shock_t;
    } else {
        metrics["minimum_sigma_m"]=minimum_sigma; metrics["peak_requested_speed_rad_s"]=peak_request_speed;
    }
    auto summary=file(dest/"run.json");
    summary<<"{\n  \"task\": \""<<task<<"\", \"mode\": \""<<mode<<"\", \"seed\": "<<seed;
    for (auto& [name,val]:metrics) summary<<",\n  \""<<name<<"\": "<<val;
    summary<<"\n}\n";
}
}
int main(int argc,char** argv) {
    try {
        if (argc!=3) throw std::invalid_argument("usage: ur5e_trial trial.json output-directory");
        simulate(YAML::LoadFile(argv[1]),argv[2]);
    } catch(const std::exception& e) {
        std::cerr<<e.what()<<'\n'; return 1;
    }
}
