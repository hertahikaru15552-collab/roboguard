#include "go2_guard/topics.hpp"
#include "config.hpp"
#include "roboguard/guardrail_pipeline.hpp"
#include <ament_index_cpp/get_package_share_directory.hpp>
#include <rclcpp/rclcpp.hpp>
#include <chrono>
#include <cmath>
#include <optional>

namespace {
using Clock=std::chrono::steady_clock;
using namespace roboguard;
class GuardNode final : public rclcpp::Node {
public:
    GuardNode():Node("roboguard_go2_node") {
        const auto path=declare_parameter("config",ament_index_cpp::get_package_share_directory(
            "roboguard_go2_node")+"/config/go2_guardrail.yaml");
        auto cfg=adapters::read_config(YAML::LoadFile(path));
        if(cfg.dof!=12 || !cfg.monitor_tilt) throw std::invalid_argument("expected twelve axes and tilt protection");
        pipeline_.emplace(cfg);
        // Default mutually exclusive callback group: subscriptions and tick share bounded snapshots.
        const auto qos=rclcpp::QoS(10).reliable();
        output_=create_publisher<wire::Control>(wire::control,qos);
        observ_=create_publisher<wire::Telemetry>(wire::telemetry,qos);
        if(declare_parameter("sil_ack",false)) ack_=create_publisher<wire::Ack>(wire::receipt,qos);
        state_sub_=create_subscription<wire::State>(wire::state,qos,[this](wire::State::ConstSharedPtr m){
            if(state_ && m->sequence<=state_->sequence) return;
            state_=*m; received_at_=Clock::now(); fresh_state_=true;
        });
        plan_sub_=create_subscription<wire::Plan>(wire::plan,qos,[this](wire::Plan::ConstSharedPtr m){
            plan_=*m;
            if(ack_) {wire::Ack a; a.data=m->delivery_id; ack_->publish(a);}
        });
        timer_=create_wall_timer(std::chrono::milliseconds(1),[this]{tick();});
    }
private:
    void tick() {
        if(!state_) return;
        const auto& s=*state_;
        const double silence=std::chrono::duration<double>(Clock::now()-received_at_).count();
        if(!fresh_state_ && (silence<.100 || timeout_published_)) return;
        GuardrailInput in{};
        in.t_now=s.stamp; in.dt=s.dt; in.has_tilt=true; in.tilt=s.tilt_rad;
        in.enable=s.enable; in.reset=s.reset; in.external_estop=s.external_estop;
        std::copy(s.q.begin(),s.q.end(),in.q.begin());
        std::copy(s.dq.begin(),s.dq.end(),in.dq.begin());
        if(!fresh_state_) {
            in.t_now+=silence; in.has_tilt=false; timeout_published_=true;
        } else {
            timeout_published_=false;
            if(plan_) {
                in.has_command=true; in.t_issue=plan_->stamp; in.seq_id=plan_->sequence;
                std::copy(plan_->tau.begin(),plan_->tau.end(),in.tau_cmd.begin());
                plan_.reset();
            }
        }
        if(last_time_ && std::abs((in.t_now-*last_time_)-in.dt)>1e-12)
            in.dt=in.t_now-*last_time_;
        last_time_=in.t_now; fresh_state_=false;
        const auto o=pipeline_->step(in);
        TelemetryFrame drained; pipeline_->pop_telemetry(drained);
        wire::Control cmd; cmd.state_sequence=s.sequence; cmd.stamp=in.t_now; cmd.drive_enable=o.drive_enable;
        std::copy_n(o.tau_safe.begin(),12,cmd.tau.begin()); output_->publish(cmd);
        wire::Telemetry t; t.state_sequence=s.sequence; t.stamp=in.t_now;
        t.fsm_state=static_cast<std::uint8_t>(o.state); t.fault_flags=o.fault_flags;
        t.latched_flags=o.latched_flags; t.accepted_seq=o.accepted_seq; t.command_valid=o.command_valid;
        t.plan_age_ms=o.plan_age*1000.; t.solve_us=o.solve_us; t.drive_enable=o.drive_enable;
        std::copy_n(o.tau_raw.begin(),12,t.tau_raw.begin()); std::copy_n(o.dtau_dt.begin(),12,t.dtau_dt.begin());
        t.received_plan=in.has_command; t.received_stamp=in.t_issue; t.received_seq=in.seq_id;
        std::copy_n(in.tau_cmd.begin(),12,t.received_tau.begin());
        observ_->publish(t);
    }
    std::optional<GuardrailPipeline> pipeline_;
    std::optional<wire::State> state_;
    std::optional<wire::Plan> plan_;
    std::optional<double> last_time_;
    bool fresh_state_{},timeout_published_{};
    Clock::time_point received_at_{};
    rclcpp::Subscription<wire::State>::SharedPtr state_sub_;
    rclcpp::Subscription<wire::Plan>::SharedPtr plan_sub_;
    rclcpp::Publisher<wire::Control>::SharedPtr output_;
    rclcpp::Publisher<wire::Telemetry>::SharedPtr observ_;
    rclcpp::Publisher<wire::Ack>::SharedPtr ack_;
    rclcpp::TimerBase::SharedPtr timer_;
};
}
int main(int argc,char** argv) {
    rclcpp::init(argc,argv);
    rclcpp::spin(std::make_shared<GuardNode>());
    rclcpp::shutdown();
}
