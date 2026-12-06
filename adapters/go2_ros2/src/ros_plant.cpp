#include "go2_guard/topics.hpp"
#include "go2_guard/trial.hpp"
#include <rclcpp/rclcpp.hpp>
#include <chrono>
#include <fstream>
#include <iomanip>
#include <optional>
#include <thread>

namespace {
using namespace std::chrono_literals;
using Clock=std::chrono::steady_clock;
class PlantPeer final : public rclcpp::Node {
public:
    PlantPeer(const std::filesystem::path& dest,bool barrier):Node("go2_sil_plant"),barrier_(barrier) {
        std::filesystem::create_directories(dest);
        wirelog_.open(dest/"dds_samples.csv");
        wirelog_.exceptions(std::ios::failbit|std::ios::badbit);
        wirelog_<<std::setprecision(17)<<"recv_steady_ns,state_sequence,stamp,plan_sent,issued_seq,plan_stamp,"
             "accepted_seq,fsm_state,fault_flags,latched_flags,plan_age_ms,solve_us,drive_enable";
        for(int i=0;i<12;++i) wirelog_<<",tau_"<<i<<"_Nm";
        wirelog_<<",rx_plan,rx_seq,rx_stamp";
        for(int i=0;i<12;++i) wirelog_<<",rx_tau_"<<i<<"_Nm";
        wirelog_<<'\n';
        const auto qos=rclcpp::QoS(10).reliable();
        state_=create_publisher<wire::State>(wire::state,qos);
        plan_=create_publisher<wire::Plan>(wire::plan,qos);
        ack_=create_subscription<wire::Ack>(wire::receipt,qos,[this](wire::Ack::ConstSharedPtr m){receipt_=m->data;});
        control_=create_subscription<wire::Control>(wire::control,qos,[this](wire::Control::ConstSharedPtr m){cmd_=*m;});
        telemetry_=create_subscription<wire::Telemetry>(wire::telemetry,qos,[this](wire::Telemetry::ConstSharedPtr m){t_=*m;});
        executor_.add_node(get_node_base_interface());
        await([this]{return state_->get_subscription_count() && plan_->get_subscription_count() &&
                    control_->get_publisher_count() && telemetry_->get_publisher_count() && (!barrier_ || ack_->get_publisher_count());});
    }
    roboguard::GuardrailOutput exchange(const roboguard::GuardrailInput& in,int tick) {
        const auto seq=static_cast<std::uint64_t>(tick);
        if(in.has_command) {
            wire::Plan p; p.sequence=in.seq_id; p.stamp=in.t_issue; p.delivery_id=seq;
            std::copy_n(in.tau_cmd.begin(),12,p.tau.begin()); plan_->publish(p);
            // Cross-topic ordering barrier only in this deterministic SIL driver.
            if(barrier_) await([&]{return receipt_ && *receipt_==seq;});
        }
        wire::State s; s.sequence=seq; s.stamp=in.t_now; s.dt=in.dt; s.tilt_rad=in.tilt;
        s.enable=in.enable; s.reset=in.reset; s.external_estop=in.external_estop;
        std::copy_n(in.q.begin(),12,s.q.begin()); std::copy_n(in.dq.begin(),12,s.dq.begin());
        state_->publish(s);
        await([&]{return cmd_ && t_ && cmd_->state_sequence==seq && t_->state_sequence==seq;});
        if(cmd_->stamp!=in.t_now || t_->stamp!=in.t_now || cmd_->drive_enable!=t_->drive_enable)
            throw std::runtime_error("inconsistent DDS output stamp or drive enable");
        const auto ns=std::chrono::duration_cast<std::chrono::nanoseconds>(Clock::now().time_since_epoch()).count();
        wirelog_<<ns<<','<<seq<<','<<s.stamp<<','<<in.has_command<<','<<(in.has_command?static_cast<long>(in.seq_id):-1L)
                <<','<<in.t_issue<<','<<t_->accepted_seq<<','<<int(t_->fsm_state)<<','<<t_->fault_flags<<','<<t_->latched_flags
                <<','<<t_->plan_age_ms<<','<<t_->solve_us<<','<<cmd_->drive_enable;
        for(double v:cmd_->tau) wirelog_<<','<<v;
        wirelog_<<','<<t_->received_plan<<','<<t_->received_seq<<','<<t_->received_stamp;
        for(double v:t_->received_tau) wirelog_<<','<<v;
        wirelog_<<'\n';
        roboguard::GuardrailOutput o;
        o.state=static_cast<roboguard::FsmState>(t_->fsm_state); o.drive_enable=cmd_->drive_enable;
        o.fault_flags=t_->fault_flags; o.latched_flags=t_->latched_flags; o.accepted_seq=t_->accepted_seq;
        o.command_valid=t_->command_valid; o.plan_age=t_->plan_age_ms*.001; o.solve_us=t_->solve_us;
        std::copy(cmd_->tau.begin(),cmd_->tau.end(),o.tau_safe.begin());
        std::copy(t_->tau_raw.begin(),t_->tau_raw.end(),o.tau_raw.begin());
        std::copy(t_->dtau_dt.begin(),t_->dtau_dt.end(),o.dtau_dt.begin());
        return o;
    }
private:
    template<class Predicate> void await(Predicate ready) {
        const auto deadline=Clock::now()+10s;
        while(!ready()) {
            if(!rclcpp::ok() || Clock::now()>deadline) throw std::runtime_error("timed out waiting for ROS peer");
            executor_.spin_some();
            if(!ready()) std::this_thread::sleep_for(40us);
        }
    }
    rclcpp::executors::SingleThreadedExecutor executor_;
    rclcpp::Publisher<wire::State>::SharedPtr state_;
    rclcpp::Publisher<wire::Plan>::SharedPtr plan_;
    rclcpp::Subscription<wire::Ack>::SharedPtr ack_;
    rclcpp::Subscription<wire::Control>::SharedPtr control_;
    rclcpp::Subscription<wire::Telemetry>::SharedPtr telemetry_;
    std::optional<wire::Control> cmd_;
    std::optional<wire::Telemetry> t_;
    std::optional<std::uint64_t> receipt_;
    std::ofstream wirelog_;
    bool barrier_;
};
}
int main(int argc,char** argv) {
    try {
        auto args=rclcpp::init_and_remove_ros_arguments(argc,argv);
        if(args.size()!=3 && (args.size()!=4 || args[3]!="--async"))
            throw std::invalid_argument("usage: sil_plant trial.json output_dir [--async]");
        PlantPeer peer(args[2],args.size()==3);
        go2sil::run(args[1],args[2],[&peer](const auto& in,int k){return peer.exchange(in,k);});
        rclcpp::shutdown();
    } catch(const std::exception& e) {std::cerr<<e.what()<<'\n';return 1;}
}
