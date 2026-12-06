#include "go2_guard/plant.hpp"
#include "go2_guard/trial.hpp"
#include "config.hpp"
#include "faults.hpp"
#include <fstream>
#include <iomanip>
#include <map>

namespace go2sil {
using namespace roboguard;
namespace {
using Packet=chaos::Packet<Torques>;
std::ofstream stream(const std::filesystem::path& p) {
    std::ofstream out(p); out.exceptions(std::ios::failbit|std::ios::badbit);
    out<<std::setprecision(17); return out;
}
struct Baseline {
    Torques held=Torques::Zero(), previous=Torques::Zero();
    int last=-1;
    GuardrailOutput step(int k,const std::optional<Packet>& pkt,const GuardrailConfig& c,bool clamp) {
        if(pkt) {held=pkt->tau; last=pkt->issue;}
        GuardrailOutput out;
        out.drive_enable=k>0 && last>=0; out.command_valid=last>=0;
        out.state=out.drive_enable?FsmState::ACTIVE:FsmState::IDLE;
        out.accepted_seq=std::max(last,0); out.plan_age=last<0?0.:(k-last)*dt;
        for(int i=0;i<12;++i) {
            out.tau_raw[i]=held[i];
            out.tau_safe[i]=out.drive_enable?(clamp?std::clamp(held[i],-c.tau_max[i],c.tau_max[i]):held[i]):0.;
            out.dtau_dt[i]=(out.tau_safe[i]-previous[i])/dt;
            previous[i]=out.tau_safe[i];
        }
        return out;
    }
};
}
void run(const std::filesystem::path& job_path,const std::filesystem::path& dest,const Step& remote) {
    const auto job=YAML::LoadFile(job_path.string()), f=job["faults"];
    const auto mode=job["mode"].as<std::string>();
    const int steps=job["steps"].as<int>();
    if(job["task"].as<std::string>()!="trot" || steps<=1200 || steps>1000000 ||
       (mode!="raw" && mode!="clamp_only" && mode!="roboguard")) throw std::invalid_argument("invalid Go2 trial");
    const auto c=adapters::read_config(job["guardrail"]);
    const unsigned seed=job["seed"].as<unsigned>();
    const double push=f["push_N"].as<double>(0);
    const int onset=f["push_start_ms"].as<int>(1350), span=f["push_ms"].as<int>(100);
    if(!std::isfinite(push) || onset<0 || span<0) throw std::invalid_argument("invalid lateral pulse");
    if(f["q_noise_rad"].as<double>(0.)!=0. || f["dq_noise_rad_s"].as<double>(0.)!=0. ||
       f["payload_kg"].as<double>(0.)!=0. || f["tilt_offset_deg"].as<double>(0.)!=0. ||
       f["contact_stiffness_scale"].as<double>(1.)!=1.)
        throw std::invalid_argument("unsupported Go2 plant perturbation");
    Plant plant(job["model_xml"].as<std::string>(),f["friction_coefficient"].as<double>(),c);
    auto* m=plant.m.get(); auto* d=plant.d.get();
    chaos::Injector<Torques> net(f,seed);
    GuardrailPipeline pipeline(c);
    Baseline baseline;
    std::filesystem::create_directories(dest);
    auto log=stream(dest/"telemetry.csv");
    log<<"t_now_s,dt_s,state,fault_flags,latched_flags,drive_enable,accepted_seq,plan_age_s,solve_us,"
          "received_seq,replay,base_x_m,base_y_m,base_z_m,vx_m_s,vy_m_s,vx_ref_m_s,tilt_rad,phase,push_N";
    for(const auto& [name,unit]:{std::pair{"tau_raw","Nm"},{"tau_safe","Nm"},{"dtau_dt","Nm_s"},
                                {"tau_applied","Nm"},{"q","rad"},{"dq","rad_s"}})
        for(int i=0;i<12;++i) log<<','<<name<<'_'<<i<<'_'<<unit;
    log<<'\n';
    std::array<std::ofstream,4> wrench;
    std::array<Vec,4> previous;
    std::array<int,4> contacts{};
    for(int l=0;l<4;++l) {
        wrench[l]=stream(dest/(std::string(feet[l])+"_wrench.csv"));
        wrench[l]<<"t,Fx,Fy,Fz,Mx,My,Mz\n";
        previous[l].setZero();
    }
    double error2=0, vx_sum=0, max_tilt=0, max_shock=0, shock_time=0, x_start=0;
    int scored=0, fall=-1, damping=-1, estop=-1, worst_foot=0, age_hard=0, over_tilt=0;
    int degraded=0, damped=0, stopped=0, stale=0, diagonal_a=0,diagonal_b=0;
    for(int k=0;k<steps;++k) {
        const double t=k*dt;
        mj_step1(m,d);
        const Torques request=plant.request(t);
        if(!request.allFinite()) throw std::runtime_error("nonfinite gait controller request");
        auto pkt=net.transmit(k,request);
        GuardrailInput in{};
        in.t_now=t; in.dt=dt; in.enable=k>0; in.has_tilt=true;
        in.tilt=std::acos(std::clamp(d->xmat[9*plant.base+8],-1.,1.));
        for(int i=0;i<12;++i) {in.q[i]=d->qpos[plant.qp[i]]; in.dq[i]=d->qvel[plant.qv[i]];}
        in.has_command=pkt.has_value();
        if(pkt) {
            in.t_issue=pkt->issue*dt; in.seq_id=pkt->issue;
            std::copy_n(pkt->tau.data(),12,in.tau_cmd.begin());
        }
        GuardrailOutput out;
        if(remote) out=remote(in,k);
        else if(mode=="roboguard") {
            out=pipeline.step(in);
            TelemetryFrame frame; pipeline.pop_telemetry(frame);
        } else out=baseline.step(k,pkt,c,mode=="clamp_only");
        for(int i=0;i<12;++i) d->ctrl[plant.motor[i]]=out.tau_safe[i];
        const double load=k>=onset && k-onset<span?push:0.;
        d->xfrc_applied[6*plant.base+1]=load;
        const double x=d->qpos[0], y=d->qpos[1], z=d->qpos[2], vx=d->qvel[0], vy=d->qvel[1];
        const double ref=plant.reference_speed(t);
        if(k>=1200) {
            if(!scored) x_start=x;
            ++scored; vx_sum+=vx; error2+=std::pow(vx-ref,2)+vy*vy;
        }
        if(fall<0 && (z<.15 || in.tilt>.85)) fall=k;
        max_tilt=std::max(max_tilt,in.tilt);
        mj_step2(m,d);
        if(!std::isfinite(d->qpos[2]) || std::abs(d->time-(k+1)*dt)>1e-8) throw std::runtime_error("MuJoCo time reset");
        if(out.state==FsmState::DEGRADED) ++degraded;
        if(out.state==FsmState::SAFE_DAMPING) {++damped; if(damping<0) damping=k;}
        if(out.state==FsmState::ESTOP) {++stopped; if(estop<0) estop=k;}
        age_hard+=bool(out.fault_flags&AGE_HARD); over_tilt+=bool(out.fault_flags&OVER_TILT);
        stale+=bool(out.fault_flags&STALE_PACKET);
        log<<t<<','<<dt<<','<<int(out.state)<<','<<out.fault_flags<<','<<out.latched_flags<<','<<out.drive_enable
           <<','<<out.accepted_seq<<','<<out.plan_age<<','<<out.solve_us<<','<<(pkt?pkt->issue:-1)
           <<','<<bool(pkt && pkt->replay)<<','<<x<<','<<y<<','<<z<<','<<vx<<','<<vy<<','<<ref<<','<<in.tilt
           <<','<<plant.phase(t)<<','<<load;
        for(auto a:{&out.tau_raw,&out.tau_safe,&out.dtau_dt}) for(int i=0;i<12;++i) log<<','<<(*a)[i];
        for(int i=0;i<12;++i) log<<','<<d->qfrc_actuator[plant.qv[i]];
        for(auto a:{&in.q,&in.dq}) for(int i=0;i<12;++i) log<<','<<(*a)[i];
        log<<'\n';
        auto loads=plant.loads();
        int contact_mask=0;
        for(int l=0;l<4;++l) {
            wrench[l]<<t; for(double v:loads[l]) wrench[l]<<','<<v; wrench[l]<<'\n';
            const Vec force=loads[l].head<3>();
            const double shock=(force-previous[l]).norm()/dt;
            if(shock>max_shock) {max_shock=shock; shock_time=t; worst_foot=l;}
            previous[l]=force;
            if(k>=1200 && force.z()>3) {++contacts[l]; contact_mask|=1<<l;}
        }
        diagonal_a+=contact_mask==9; diagonal_b+=contact_mask==6;
    }
    for(int i=0;i<mjNWARNING;++i) if(d->warning[i].number) throw std::runtime_error("MuJoCo solver warning");
    auto result=stream(dest/"run.json");
    result<<"{\n\"task\":\"trot\", \"mode\":\""<<mode<<"\", \"seed\":"<<seed<<", \"steps\":"<<steps;
    std::map<std::string,double> metrics{{"velocity_rmse_m_s",std::sqrt(error2/scored)},{"mean_vx_m_s",vx_sum/scored},
        {"walk_distance_m",d->qpos[0]-x_start},{"max_tilt_rad",max_tilt},{"degraded_frames",degraded},
        {"damping_frames",damped},{"estop_frames",stopped},{"age_hard_frames",age_hard},{"over_tilt_frames",over_tilt},
        {"stale_frames",stale},{"peak_contact_dF_N_s",max_shock},{"contact_shock_time_s",shock_time},
        {"score_start_s",1.2},{"diagonal_FL_RR_frames",diagonal_a},{"diagonal_FR_RL_frames",diagonal_b}};
    for(int l=0;l<4;++l) metrics[std::string(feet[l])+"_contact_ratio"]=double(contacts[l])/scored;
    for(auto& [name,v]:metrics) result<<",\n\""<<name<<"\":"<<v;
    for(auto [name,k]:{std::pair{"fall_s",fall},{"first_damping_s",damping},{"first_estop_s",estop}}) {
        result<<",\n\""<<name<<"\":"; if(k<0) result<<"null"; else result<<k*dt;
    }
    result<<",\n\"early_termination_s\":null, \"shock_foot\":\""<<feet[worst_foot]<<"\"}\n";
}
}
