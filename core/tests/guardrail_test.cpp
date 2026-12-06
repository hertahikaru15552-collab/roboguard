#include "roboguard/guardrail_pipeline.hpp"
#include "roboguard/safety_filter.hpp"
#include <gtest/gtest.h>

#include <cmath>
#include <limits>
#include <stdexcept>

using namespace roboguard;
namespace {
constexpr double nan = std::numeric_limits<double>::quiet_NaN();
using S = FsmState;

struct Driver {
    GuardrailPipeline pipeline;
    GuardrailInput in{};
    int tick{};
    explicit Driver(const GuardrailConfig& c = GuardrailConfig{}) : pipeline(c) {
        in.dt = c.nominal_dt;
        in.enable = in.has_command = true;
    }
    GuardrailOutput step() {
        in.seq_id = tick;
        in.t_issue = in.t_now = tick++*in.dt;
        return pipeline.step(in);
    }
};

TEST(Pipeline, ConfigurableDegradedTargetAndRate) {
    for (double target_scale : {0.5,1.0}) {
        GuardrailConfig c;
        c.degraded_target_scale = target_scale;
        c.degraded_rate_scale = .5;
        Driver d(c);
        d.in.tau_cmd[0] = 8;
        for (int i=0;i<10;++i) d.step();
        d.in.dq[0] = c.dq_max[0]+.1;
        d.in.tau_cmd[0] = -8;
        const auto first = d.step();
        ASSERT_EQ(first.state,S::DEGRADED);
        EXPECT_DOUBLE_EQ(first.tau_safe[0],7.5);
        EXPECT_DOUBLE_EQ(first.dtau_dt[0],-500);
        for (int i=0;i<40;++i) d.step();
        EXPECT_DOUBLE_EQ(d.step().tau_safe[0],-8*target_scale);
    }
}
TEST(Pipeline, TinyDegradedRateHoldsTorqueWithoutInvalidatingClock) {
    GuardrailConfig c;
    c.degraded_rate_scale=std::numeric_limits<double>::denorm_min();
    Driver d(c);
    d.in.tau_cmd[0]=10;
    d.step();
    const auto active=d.step();
    d.in.dq[0]=c.dq_max[0]+.1;
    const auto limited=d.step();
    EXPECT_EQ(limited.state,S::DEGRADED);
    EXPECT_EQ(limited.tau_safe[0],active.tau_safe[0]);
}
TEST(Config, RejectsInvalidDimensionsNamesTimingAndAxisParameters) {
    for (auto n : {1,6,12,29,32}) EXPECT_NO_THROW(GuardrailConfig(n).validate());
    for (auto n : {0,33}) EXPECT_THROW(GuardrailConfig(n).validate(), std::invalid_argument);
    const auto reject = [](auto change) {
        GuardrailConfig c(2);
        change(c);
        EXPECT_THROW((void)GuardrailPipeline{c}, std::invalid_argument);
    };
    for (double x : {0.0, -1.0, 1.01, nan}) {
        reject([&](auto& c){ c.degraded_target_scale=x; });
        reject([&](auto& c){ c.degraded_rate_scale=x; });
    }
    reject([](auto& c){ c.joint_names[1] = c.joint_names[0]; });
    reject([](auto& c){ c.q_soft_min[1] = nan; });
    reject([](auto& c){ c.age_soft = c.age_hard; });
    reject([](auto& c){ c.dtau_max[0] = 0; });
    reject([](auto& c){ c.dq_max[0] = -1; });
    reject([](auto& c){ c.power_max[0] = 0; });
    reject([](auto& c){ c.weight[0] = 0; });
    reject([](auto& c){ c.kd[1] = -1; });
    reject([](auto& c){ c.slack_weight = nan; });
    reject([](auto& c){ c.recovery_ticks = 0; });
    reject([](auto& c){ c.max_iterations = 0; });
    reject([](auto& c){ c.monitor_tau = true; c.tau_trip[0] = -1; });
    reject([](auto& c){ c.monitor_temp = true; c.temp_trip[0] = nan; });
    reject([](auto& c){ c.monitor_tilt = true; c.tilt_trip = 4; });
    reject([](auto& c){ c.coupling = Coupling::TOTAL_ABS_POWER; c.coupling_limit = -2; });
    reject([](auto& c){ c.coupling = Coupling::LINEAR; c.coupling_row[1] = nan; });
}

TEST(Watchdog, SequenceZeroRejectionsGapsAndAgeAreIndependent) {
    GuardrailConfig c;
    c.age_soft = 0.125; c.age_hard = 0.25;
    Watchdog w;
    GuardrailInput in{};
    auto update = [&] { GuardrailOutput o{}; w.update(c,in,o); return o; };
    EXPECT_FALSE(update().command_valid);
    in.has_command = true;
    in.t_now = in.t_issue = 1;
    in.tau_cmd[0] = 7;
    EXPECT_TRUE(update().command_valid);
    in.tau_cmd[0] = 5;
    in.t_now += c.age_soft;
    auto o = update();
    EXPECT_EQ(o.fault_flags, FaultFlags(STALE_PACKET | AGE_SOFT));
    EXPECT_DOUBLE_EQ(o.tau_raw[0],7);
    in.t_now += c.age_soft;
    in.t_issue = 2; in.seq_id = 3;
    o = update();
    EXPECT_EQ(o.fault_flags, FaultFlags(INVALID_TIME | AGE_HARD));
    EXPECT_EQ(o.ticks_without_accept,2u);
    EXPECT_EQ(o.accepted_seq,0u);
    in.t_issue = .5;
    EXPECT_TRUE(update().fault_flags & STALE_PACKET);
    in.t_issue = in.t_now;
    o = update();
    EXPECT_EQ(o.fault_flags, FaultFlags(SEQ_GAP));
    EXPECT_EQ(o.missing_sequences,2u);
    EXPECT_EQ(o.sequence_gap,2u);
    EXPECT_EQ(o.ticks_without_accept,0u);
    in.seq_id = 2;
    EXPECT_TRUE(update().fault_flags & STALE_PACKET);
    in.seq_id = 4; in.tau_cmd[0] = nan;
    o = update();
    EXPECT_TRUE(o.fault_flags & NONFINITE);
    EXPECT_EQ(o.accepted_seq,3u);
}

Fsm at(S state) {
    Fsm f;
    if (state == S::INIT) return f;
    f.advance(true,false,true,0,false,2);
    if (state == S::IDLE) return f;
    f.advance(true,false,true,0,false,2);
    if (state == S::DEGRADED) f.advance(true,false,true,AGE_SOFT,false,2);
    if (state == S::SAFE_DAMPING) f.advance(true,false,true,AGE_HARD,false,2);
    if (state == S::ESTOP) f.stop(EXTERNAL_ESTOP);
    return f;
}
TEST(Fsm, TripAndDisableFromEveryState) {
    for (auto s : {S::INIT,S::IDLE,S::ACTIVE,S::DEGRADED,S::SAFE_DAMPING,S::ESTOP}) {
        auto trip = at(s), off = at(s);
        ASSERT_EQ(trip.state(),s);
        EXPECT_EQ(trip.advance(false,true,true,HARD_POSITION,true,2),S::ESTOP);
        EXPECT_TRUE(trip.latched() & HARD_POSITION);
        EXPECT_EQ(off.advance(false,false,true,0,false,2), s == S::ESTOP ? S::ESTOP : S::IDLE);
    }
}
TEST(Fsm, FreshStartTimeoutEscalationAndInterruptedRecovery) {
    auto f = at(S::IDLE);
    auto step = [&](FaultFlags flags, bool valid=true) { return f.advance(true,false,valid,flags,false,2); };
    EXPECT_EQ(step(0,false),S::IDLE);
    EXPECT_EQ(step(AGE_SOFT),S::IDLE);
    EXPECT_EQ(step(OVER_SPEED),S::IDLE);
    EXPECT_EQ(step(0),S::ACTIVE);
    EXPECT_EQ(step(0),S::ACTIVE);
    EXPECT_EQ(step(OVER_SPEED),S::DEGRADED);
    EXPECT_EQ(step(0),S::DEGRADED);
    EXPECT_EQ(step(AGE_SOFT),S::DEGRADED);
    EXPECT_EQ(step(AGE_HARD),S::SAFE_DAMPING);
    EXPECT_EQ(step(AGE_SOFT),S::SAFE_DAMPING);
    EXPECT_EQ(step(0),S::SAFE_DAMPING);
    EXPECT_EQ(step(AGE_HARD),S::SAFE_DAMPING);
    EXPECT_EQ(step(0),S::SAFE_DAMPING);
    EXPECT_EQ(step(0),S::DEGRADED);
    EXPECT_EQ(step(0),S::DEGRADED);
    EXPECT_EQ(step(0),S::ACTIVE);
    EXPECT_EQ(step(AGE_HARD),S::SAFE_DAMPING);
}
TEST(Fsm, ResetRequiresNewEdgeAfterHealthyWindow) {
    auto f = at(S::ESTOP);
    EXPECT_EQ(f.advance(true,true,true,OVER_TEMP,true,2),S::ESTOP);
    EXPECT_EQ(f.latched(),FaultFlags(EXTERNAL_ESTOP | OVER_TEMP));
    EXPECT_EQ(f.advance(true,true,true,0,false,2),S::ESTOP);
    EXPECT_EQ(f.advance(true,true,true,0,false,2),S::ESTOP);
    EXPECT_EQ(f.advance(true,false,true,OVER_SPEED,false,2),S::ESTOP);
    EXPECT_EQ(f.advance(true,true,true,0,false,2),S::ESTOP);
    EXPECT_EQ(f.advance(true,false,true,0,false,2),S::ESTOP);
    EXPECT_EQ(f.advance(true,true,true,0,false,2),S::IDLE);
    EXPECT_EQ(f.latched(),0u);
    EXPECT_EQ(f.advance(true,true,true,0,false,2),S::ACTIVE);
}

TEST(Pipeline, FeedbackTripsDisableSameFrameAndPreserveLatch) {
    const auto check = [](auto fault, FaultFlags expected) {
        GuardrailConfig c;
        c.monitor_tau = c.monitor_temp = c.monitor_tilt = true;
        Driver d(c);
        d.in.has_tau_meas = d.in.has_temperature = d.in.has_tilt = true;
        d.in.tau_cmd[0] = 12;
        d.step();
        ASSERT_TRUE(d.step().drive_enable);
        fault(d.in,c);
        const auto o = d.step();
        EXPECT_EQ(o.state,S::ESTOP);
        EXPECT_FALSE(o.drive_enable);
        EXPECT_EQ(o.latched_flags & expected,expected);
        EXPECT_EQ(bool(o.fault_flags & FILTER_FAILURE),bool(expected & FILTER_FAILURE));
        EXPECT_EQ(o.tau_safe[0],0);
        EXPECT_EQ(o.dtau_dt[0],0);
    };
    check([](auto& in,auto&){in.dq[0]=std::numeric_limits<double>::infinity();}, NONFINITE | FILTER_FAILURE);
    check([](auto& in,auto&){in.q[0]=nan;}, NONFINITE | FILTER_FAILURE);
    check([](auto& in,auto&){in.tau_cmd[0]=nan;}, NONFINITE | FILTER_FAILURE);
    check([](auto& in,auto& c){in.q[0]=c.q_min[0]-1;}, HARD_POSITION);
    check([](auto& in,auto& c){in.temperature[0]=c.temp_trip[0];}, OVER_TEMP);
    check([](auto& in,auto& c){in.tau_meas[0]=-c.tau_trip[0];}, OVER_TORQUE);
    check([](auto& in,auto& c){in.tilt=c.tilt_trip;}, OVER_TILT);
    check([](auto& in,auto&){in.tilt=-1;}, INVALID_FEEDBACK);
    check([](auto& in,auto&){in.has_temperature=false;}, MISSING_FEEDBACK);
    check([](auto& in,auto&){in.external_estop=true;}, EXTERNAL_ESTOP);
}
TEST(Pipeline, BadLocalClockTripsFutureCommandOnlyRejected) {
    Driver d;
    d.step(); d.step();
    d.in.t_now += d.in.dt;
    d.in.t_issue = d.in.t_now + 1;
    auto o = d.pipeline.step(d.in);
    EXPECT_TRUE(o.fault_flags & INVALID_TIME);
    EXPECT_EQ(o.state,S::ACTIVE);
    d.in.dt = 0;
    o = d.pipeline.step(d.in);
    EXPECT_EQ(o.state,S::ESTOP);
    EXPECT_TRUE(o.latched_flags & INVALID_TIME);
    EXPECT_TRUE(o.command_valid);
    EXPECT_EQ(o.accepted_seq,1u);
}
TEST(Pipeline, DisablingClearsPreviousTorqueAndReenableRampsFromZero) {
    Driver d;
    d.in.tau_cmd[0] = 30;
    for (int k = 0; k < 20; ++k) d.step();
    d.in.enable = false;
    const auto idle = d.step();
    EXPECT_FALSE(idle.drive_enable);
    EXPECT_EQ(idle.tau_safe[0], 0);
    d.in.enable = true;
    EXPECT_DOUBLE_EQ(d.step().tau_safe[0], 1);
}
TEST(Filter, WeightedProjectionAndDirectionalLowerPositionBarrier) {
    GuardrailConfig c(2);
    c.weight[0] = 1;
    c.weight[1] = 4;
    c.coupling = Coupling::LINEAR;
    c.coupling_limit = 5;
    c.coupling_row.fill(1);
    Axes q{}, v{}, request{10,10}, prev{};
    auto result = project(c,q,v,request,prev,1);
    ASSERT_TRUE(result.valid);
    EXPECT_NEAR(10-result.tau[0], 4*(10-result.tau[1]), 1e-10);
    c.coupling = Coupling::OFF;
    q[0] = -2; request[0] = -12;
    result = project(c,q,v,request,prev,1);
    ASSERT_TRUE(result.valid);
    EXPECT_NEAR(result.position_slack[0], 12.0/1001, 1e-12);
    request[0] = 12;
    EXPECT_DOUBLE_EQ(project(c,q,v,request,prev,1).tau[0],12);
}
TEST(Pipeline, PositionAndSlewConflictReportsSlackWithoutStopping) {
    Driver d;
    d.in.tau_cmd[0]=30;
    for (int k=0;k<36;++k) d.step();
    d.in.q[0]=2;
    const auto o=d.step();
    EXPECT_EQ(o.state,S::ACTIVE);
    EXPECT_DOUBLE_EQ(o.tau_safe[0],29);
    EXPECT_DOUBLE_EQ(o.position_slack[0],29);
    EXPECT_TRUE(o.fault_flags & SOFT_RELAXED);
    EXPECT_FALSE(o.fault_flags & FILTER_FAILURE);
}
TEST(Pipeline, DampingAndDegradedTransitionsRespectRateAndTorqueLimits) {
    GuardrailConfig c;
    c.age_soft=.003; c.age_hard=.008;
    Driver d(c);
    d.in.tau_cmd[0]=80; d.in.dq[0]=2;
    for (int k=0;k<50;++k) d.step();
    d.in.has_command=false;
    double prev=40;
    bool saw_degraded=false, saw_damping=false;
    for (int k=0;k<60;++k) {
        const auto o=d.step();
        saw_degraded |= o.state==S::DEGRADED;
        saw_damping |= o.state==S::SAFE_DAMPING;
        EXPECT_TRUE(o.drive_enable);
        EXPECT_LE(std::abs(o.tau_safe[0]-prev),1.0);
        EXPECT_LE(std::abs(o.tau_safe[0]),40);
        prev=o.tau_safe[0];
    }
    EXPECT_TRUE(saw_degraded && saw_damping);
    EXPECT_DOUBLE_EQ(prev,-4);
}
TEST(Filter, PerAxisDirectionalPenaltyPreservesBrakingBothSigns) {
    GuardrailConfig c;
    c.power_max[0]=4;
    Axes q{},v{},target{},prev{};
    for (int sign : {-1,1}) {
        v[0]=sign*2;
        target[0]=-sign*10;
        auto r=project(c,q,v,target,prev,1);
        ASSERT_TRUE(r.valid);
        EXPECT_EQ(r.tau[0],target[0]);
        EXPECT_EQ(r.power_slack[0],0);
        target[0]=sign*10;
        r=project(c,q,v,target,prev,1);
        EXPECT_NEAR(r.tau[0],sign*(10.0+8000)/4001,1e-12);
        EXPECT_GT(r.power_slack[0],0);
        v[0]=sign*10;
        r=project(c,q,v,target,prev,1);
        EXPECT_GT(r.speed_slack[0],0);
        EXPECT_LT(std::abs(r.tau[0]),.02);
    }
}
TEST(Filter, LinearAndAbsolutePowerCoupleAxes) {
    GuardrailConfig c(2);
    c.coupling_row[0]=1; c.coupling_row[1]=-1;
    c.coupling_limit=4;
    Axes q{}, v{1,1}, target{10,-10}, prev{};
    for (auto mode : {Coupling::LINEAR,Coupling::TOTAL_ABS_POWER}) {
        c.coupling=mode;
        auto r=project(c,q,v,target,prev,1);
        ASSERT_TRUE(r.valid);
        EXPECT_NEAR(r.tau[0],10-16/2.01,1e-9);
        EXPECT_NEAR(r.tau[1],-r.tau[0],1e-10);
        EXPECT_GT(r.coupling_slack,0);
    }
    c.max_iterations=1;
    EXPECT_FALSE(project(c,q,v,target,prev,1).valid);
    prev[0]=100;
    EXPECT_FALSE(project(c,q,v,target,prev,1).valid);
    prev[0]=nan;
    EXPECT_FALSE(project(c,q,v,target,prev,1).valid);
}
TEST(Pipeline, SolverFailureTripsAndSuppressesPartialOutputs) {
    GuardrailConfig c(2);
    c.coupling=Coupling::LINEAR; c.coupling_limit=0;
    c.coupling_row.fill(1); c.max_iterations=1;
    Driver d(c);
    d.in.tau_cmd.fill(2);
    d.step();
    auto o=d.step();
    EXPECT_EQ(o.state,S::ESTOP);
    EXPECT_TRUE(o.latched_flags & FILTER_FAILURE);
    EXPECT_FALSE(o.drive_enable);
    EXPECT_EQ(o.tau_safe,Axes{});
    for (int i = 0; i < 5; ++i) d.step();
    d.in.reset = true;
    EXPECT_EQ(d.step().state,S::ESTOP);
    d.in.reset = false;
    d.in.tau_cmd.fill(0);
    for (int i = 0; i < 3; ++i) EXPECT_EQ(d.step().state,S::ESTOP);
    d.in.reset = true;
    EXPECT_EQ(d.step().state,S::IDLE);
}
TEST(Telemetry, BoundedFifoWrapDroppedCountAndSnapshots) {
    Driver d;
    for (int k=0;k<300;++k) d.step();
    EXPECT_EQ(d.pipeline.dropped(),44u);
    TelemetryFrame f;
    for (int k=0;k<256;++k) {
        ASSERT_TRUE(d.pipeline.pop_telemetry(f));
        EXPECT_DOUBLE_EQ(f.t_now,k*.001);
        EXPECT_EQ(f.output.accepted_seq,std::uint64_t(k));
    }
    EXPECT_FALSE(d.pipeline.pop_telemetry(f));
    d.step();
    ASSERT_TRUE(d.pipeline.pop_telemetry(f));
    EXPECT_EQ(f.output.accepted_seq,300u);
    EXPECT_EQ(f.output.state,S::ACTIVE);
    EXPECT_EQ(f.output.tau_safe[31],0);
}
}  // namespace
