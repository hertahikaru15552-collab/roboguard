#pragma once
#include "roboguard_go2_node/msg/robot_state.hpp"
#include "roboguard_go2_node/msg/raw_plan.hpp"
#include "roboguard_go2_node/msg/protected_command.hpp"
#include "roboguard_go2_node/msg/telemetry.hpp"
#include <std_msgs/msg/u_int64.hpp>

namespace wire {
using State=roboguard_go2_node::msg::RobotState;
using Plan=roboguard_go2_node::msg::RawPlan;
using Control=roboguard_go2_node::msg::ProtectedCommand;
using Telemetry=roboguard_go2_node::msg::Telemetry;
using Ack=std_msgs::msg::UInt64;
constexpr auto state="/roboguard/state_legged", plan="/roboguard/raw_control_legged";
constexpr auto control="/roboguard/control_signal_legged", telemetry="/roboguard/telemetry";
constexpr auto receipt="/roboguard/sil_plan_received";
}
