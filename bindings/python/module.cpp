#include "roboguard/guardrail_pipeline.hpp"
#include "roboguard/safety_filter.hpp"
#include <pybind11/numpy.h>
#include <pybind11/pybind11.h>
#include <pybind11/stl.h>
#include <algorithm>
#include <vector>

namespace py = pybind11;
using namespace roboguard;

namespace {
template<class T>
void bind_axes(py::class_<T>& cls, const char* name, Axes T::*member) {
    cls.def_property_readonly(name, [member](T& obj) {
        auto& data = obj.*member;
        return py::array_t<double>({data.size()}, {sizeof(double)}, data.data(),
                                   py::cast(&obj, py::return_value_policy::reference));
    });
}

Axes active_vector(const std::vector<double>& values, std::size_t n) {
    if (values.size() != n) throw py::value_error("expected exactly dof values");
    Axes result{};
    std::copy(values.begin(), values.end(), result.begin());
    return result;
}
}

PYBIND11_MODULE(roboguard_py, m) {
    m.doc() = "RoboGuard fixed-capacity C++20 guardrail";
    m.attr("kMaxDof") = kMaxDof;
    py::enum_<FsmState>(m, "FsmState")
        .value("INIT", FsmState::INIT)
        .value("IDLE", FsmState::IDLE)
        .value("ACTIVE", FsmState::ACTIVE)
        .value("DEGRADED", FsmState::DEGRADED)
        .value("SAFE_DAMPING", FsmState::SAFE_DAMPING)
        .value("ESTOP", FsmState::ESTOP);
    py::enum_<Coupling>(m, "Coupling")
        .value("OFF", Coupling::OFF)
        .value("LINEAR", Coupling::LINEAR)
        .value("TOTAL_ABS_POWER", Coupling::TOTAL_ABS_POWER);
    py::enum_<Fault>(m, "FaultFlags", py::arithmetic())
        .value("NONFINITE", NONFINITE)
        .value("OVER_TEMP", OVER_TEMP)
        .value("OVER_TORQUE", OVER_TORQUE)
        .value("OVER_SPEED", OVER_SPEED)
        .value("OVER_TILT", OVER_TILT)
        .value("AGE_SOFT", AGE_SOFT)
        .value("AGE_HARD", AGE_HARD)
        .value("EXTERNAL_ESTOP", EXTERNAL_ESTOP)
        .value("STALE_PACKET", STALE_PACKET)
        .value("SEQ_GAP", SEQ_GAP)
        .value("INVALID_TIME", INVALID_TIME)
        .value("HARD_POSITION", HARD_POSITION)
        .value("FILTER_FAILURE", FILTER_FAILURE)
        .value("MISSING_FEEDBACK", MISSING_FEEDBACK)
        .value("SOFT_RELAXED", SOFT_RELAXED)
        .value("INVALID_FEEDBACK", INVALID_FEEDBACK);

    auto config = py::class_<GuardrailConfig>(m, "GuardrailConfig");
    config.def(py::init<std::size_t>(), py::arg("dof") = 1)
        .def("validate", &GuardrailConfig::validate)
        .def_readwrite("dof", &GuardrailConfig::dof)
        .def_readwrite("degraded_target_scale", &GuardrailConfig::degraded_target_scale)
        .def_readwrite("degraded_rate_scale", &GuardrailConfig::degraded_rate_scale)
        .def_readwrite("nominal_dt", &GuardrailConfig::nominal_dt)
        .def_readwrite("age_soft", &GuardrailConfig::age_soft)
        .def_readwrite("age_hard", &GuardrailConfig::age_hard)
        .def_readwrite("monitor_tau", &GuardrailConfig::monitor_tau)
        .def_readwrite("monitor_temp", &GuardrailConfig::monitor_temp)
        .def_readwrite("monitor_tilt", &GuardrailConfig::monitor_tilt)
        .def_readwrite("tilt_trip", &GuardrailConfig::tilt_trip)
        .def_readwrite("slack_weight", &GuardrailConfig::slack_weight)
        .def_readwrite("coupling", &GuardrailConfig::coupling)
        .def_readwrite("coupling_weight", &GuardrailConfig::coupling_weight)
        .def_readwrite("coupling_limit", &GuardrailConfig::coupling_limit)
        .def_readwrite("recovery_ticks", &GuardrailConfig::recovery_ticks)
        .def_readwrite("max_iterations", &GuardrailConfig::max_iterations)
        .def_property("joint_names", [](const GuardrailConfig& c) {
            const auto n = std::min(kMaxDof, c.dof);
            return std::vector<std::string>(c.joint_names.begin(), c.joint_names.begin()+n);
        }, [](GuardrailConfig& c, const std::vector<std::string>& names) {
            if (names.size() != c.dof || c.dof > kMaxDof) throw py::value_error("expected dof names");
            std::copy(names.begin(), names.end(), c.joint_names.begin());
        });
    bind_axes(config, "q_min", &GuardrailConfig::q_min);
    bind_axes(config, "q_soft_min", &GuardrailConfig::q_soft_min);
    bind_axes(config, "q_soft_max", &GuardrailConfig::q_soft_max);
    bind_axes(config, "q_max", &GuardrailConfig::q_max);
    bind_axes(config, "dq_max", &GuardrailConfig::dq_max);
    bind_axes(config, "tau_max", &GuardrailConfig::tau_max);
    bind_axes(config, "dtau_max", &GuardrailConfig::dtau_max);
    bind_axes(config, "power_max", &GuardrailConfig::power_max);
    bind_axes(config, "kd", &GuardrailConfig::kd);
    bind_axes(config, "weight", &GuardrailConfig::weight);
    bind_axes(config, "tau_trip", &GuardrailConfig::tau_trip);
    bind_axes(config, "temp_trip", &GuardrailConfig::temp_trip);
    bind_axes(config, "coupling_row", &GuardrailConfig::coupling_row);
    auto input = py::class_<GuardrailInput>(m, "GuardrailInput");
    input.def(py::init<>())
        .def_readwrite("t_now", &GuardrailInput::t_now)
        .def_readwrite("dt", &GuardrailInput::dt)
        .def_readwrite("t_issue", &GuardrailInput::t_issue)
        .def_readwrite("tilt", &GuardrailInput::tilt)
        .def_readwrite("seq_id", &GuardrailInput::seq_id)
        .def_readwrite("has_command", &GuardrailInput::has_command)
        .def_readwrite("enable", &GuardrailInput::enable)
        .def_readwrite("external_estop", &GuardrailInput::external_estop)
        .def_readwrite("reset", &GuardrailInput::reset)
        .def_readwrite("has_tau_meas", &GuardrailInput::has_tau_meas)
        .def_readwrite("has_temperature", &GuardrailInput::has_temperature)
        .def_readwrite("has_tilt", &GuardrailInput::has_tilt);
    bind_axes(input, "tau_cmd", &GuardrailInput::tau_cmd);
    bind_axes(input, "q", &GuardrailInput::q);
    bind_axes(input, "dq", &GuardrailInput::dq);
    bind_axes(input, "tau_meas", &GuardrailInput::tau_meas);
    bind_axes(input, "temperature", &GuardrailInput::temperature);
    py::class_<GuardrailOutput>(m, "GuardrailOutput")
        .def_readonly("state", &GuardrailOutput::state)
        .def_readonly("fault_flags", &GuardrailOutput::fault_flags)
        .def_readonly("latched_flags", &GuardrailOutput::latched_flags)
        .def_readonly("command_valid", &GuardrailOutput::command_valid)
        .def_readonly("drive_enable", &GuardrailOutput::drive_enable)
        .def_readonly("accepted_seq", &GuardrailOutput::accepted_seq)
        .def_readonly("sequence_gap", &GuardrailOutput::sequence_gap)
        .def_readonly("missing_sequences", &GuardrailOutput::missing_sequences)
        .def_readonly("ticks_without_accept", &GuardrailOutput::ticks_without_accept)
        .def_readonly("plan_age", &GuardrailOutput::plan_age)
        .def_readonly("solve_us", &GuardrailOutput::solve_us)
        .def_readonly("coupling_slack", &GuardrailOutput::coupling_slack)
        .def_readonly("tau_raw", &GuardrailOutput::tau_raw)
        .def_readonly("tau_safe", &GuardrailOutput::tau_safe)
        .def_readonly("dtau_dt", &GuardrailOutput::dtau_dt)
        .def_readonly("position_slack", &GuardrailOutput::position_slack)
        .def_readonly("speed_slack", &GuardrailOutput::speed_slack)
        .def_readonly("power_slack", &GuardrailOutput::power_slack);
    py::class_<TelemetryFrame>(m, "TelemetryFrame")
        .def_readonly("dof", &TelemetryFrame::dof)
        .def_readonly("t_now", &TelemetryFrame::t_now)
        .def_readonly("dt", &TelemetryFrame::dt)
        .def_readonly("q", &TelemetryFrame::q)
        .def_readonly("dq", &TelemetryFrame::dq)
        .def_readonly("output", &TelemetryFrame::output);
    py::class_<GuardrailPipeline>(m, "GuardrailPipeline")
        .def(py::init<const GuardrailConfig&>())
        .def("step", &GuardrailPipeline::step)
        .def_property_readonly("state", &GuardrailPipeline::state)
        .def_property_readonly("dropped", &GuardrailPipeline::dropped)
        .def("drain_telemetry", [](GuardrailPipeline& p) {
            std::vector<TelemetryFrame> frames;
            TelemetryFrame frame;
            while (p.pop_telemetry(frame)) frames.push_back(frame);
            return frames;
        });

    m.attr("export_telemetry") = py::module_::import("roboguard_telemetry").attr("export_telemetry");

    // Stateless entry to the exact filter used by step; used for independent oracle tests.
    m.def("project", [](const GuardrailConfig& c, const std::vector<double>& q,
                        const std::vector<double>& dq, const std::vector<double>& target,
                        const std::vector<double>& previous, double dt) {
        c.validate();
        auto result = project(c, active_vector(q,c.dof), active_vector(dq,c.dof),
                              active_vector(target,c.dof), active_vector(previous,c.dof), dt);
        if (!result.valid) throw py::value_error("filter failed");
        return std::vector<double>(result.tau.begin(), result.tau.begin()+c.dof);
    });
}
