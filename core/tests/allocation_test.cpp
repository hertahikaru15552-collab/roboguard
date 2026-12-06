#include "roboguard/guardrail_pipeline.hpp"
#include <Eigen/Core>
#include <gtest/gtest.h>
#include <cstdio>
#include <cstdlib>
#include <new>

namespace {
thread_local bool counting = false;
thread_local std::size_t cpp_calls{}, c_calls{};
void record_c() noexcept { if (counting) ++c_calls; }
void record_new() noexcept { if (counting) ++cpp_calls; }

void* allocate(std::size_t n) {
    record_new();
    if (auto* p = std::malloc(n ? n : 1)) return p;
    throw std::bad_alloc{};
}
void* allocate_aligned(std::size_t n, std::align_val_t alignment) {
    record_new();
    void* p = nullptr;
    if (posix_memalign(&p, static_cast<std::size_t>(alignment), n ? n : 1) == 0) return p;
    throw std::bad_alloc{};
}
}
extern "C" {
void* __real_malloc(std::size_t);
void* __real_calloc(std::size_t,std::size_t);
void* __real_realloc(void*,std::size_t);
void* __real_aligned_alloc(std::size_t,std::size_t);
int __real_posix_memalign(void**,std::size_t,std::size_t);
void* __wrap_malloc(std::size_t n) { record_c(); return __real_malloc(n); }
void* __wrap_calloc(std::size_t n,std::size_t s) { record_c(); return __real_calloc(n,s); }
void* __wrap_realloc(void* p,std::size_t n) { record_c(); return __real_realloc(p,n); }
void* __wrap_aligned_alloc(std::size_t a,std::size_t n) { record_c(); return __real_aligned_alloc(a,n); }
int __wrap_posix_memalign(void** p,std::size_t a,std::size_t n) {
    record_c(); return __real_posix_memalign(p,a,n);
}
}
void* operator new(std::size_t n) { return allocate(n); }
void* operator new[](std::size_t n) { return allocate(n); }
void* operator new(std::size_t n, std::align_val_t a) { return allocate_aligned(n,a); }
void* operator new[](std::size_t n, std::align_val_t a) { return allocate_aligned(n,a); }
void operator delete(void* p) noexcept { std::free(p); }
void operator delete[](void* p) noexcept { std::free(p); }
void operator delete(void* p, std::size_t) noexcept { std::free(p); }
void operator delete[](void* p, std::size_t) noexcept { std::free(p); }
void operator delete(void* p, std::align_val_t) noexcept { std::free(p); }
void operator delete[](void* p, std::align_val_t) noexcept { std::free(p); }
void operator delete(void* p, std::size_t, std::align_val_t) noexcept { std::free(p); }
void operator delete[](void* p, std::size_t, std::align_val_t) noexcept { std::free(p); }

TEST(Allocation, TenThousandSteps) {
    using namespace roboguard;
    // Indirect calls prevent the compiler from eliding the control allocations.
    void* (*volatile new_probe)(std::size_t) = ::operator new;
    void* (*volatile malloc_probe)(std::size_t) = std::malloc;
    counting = true;
    auto* p = new_probe(16);
    auto* q = malloc_probe(16);
    counting = false;
    ::operator delete(p);
    std::free(q);
    ASSERT_GE(cpp_calls,1u);
    ASSERT_GE(c_calls,1u);

    GuardrailConfig c(32);
    c.coupling = Coupling::TOTAL_ABS_POWER;
    c.coupling_limit = 40;
    GuardrailPipeline pipeline(c);
    GuardrailInput in{};
    in.dt = c.nominal_dt;
    in.enable = true;
    in.tau_cmd.fill(20);
    in.dq.fill(3);
    TelemetryFrame frame{};
    bool active=false, degraded=false, damping=false, stopped=false, relaxed=false;
    const bool before = Eigen::internal::is_malloc_allowed();
    Eigen::internal::set_is_malloc_allowed(false);
    const bool eigen_disabled = !Eigen::internal::is_malloc_allowed();
    cpp_calls = c_calls = 0;
    counting = true;
    for (int k=0; k<10000; ++k) {
        in.seq_id=k;
        in.t_now=in.t_issue=k*in.dt;
        in.has_command = k % 200 < 120;
        const auto out = pipeline.step(in);
        active |= out.state==FsmState::ACTIVE;
        degraded |= out.state==FsmState::DEGRADED;
        damping |= out.state==FsmState::SAFE_DAMPING;
        stopped |= out.state==FsmState::ESTOP;
        relaxed |= bool(out.fault_flags & SOFT_RELAXED);
        pipeline.pop_telemetry(frame);
    }
    counting = false;
    Eigen::internal::set_is_malloc_allowed(before);
    EXPECT_TRUE(active && degraded && damping && relaxed);
    EXPECT_FALSE(stopped);
    EXPECT_TRUE(eigen_disabled);
    EXPECT_EQ(cpp_calls,0u);
    EXPECT_EQ(c_calls,0u);
    std::printf("steps=10000 dof=32 new_calls=%zu malloc_family_calls=%zu eigen_malloc_allowed=%d\n",
                cpp_calls,c_calls,int(!eigen_disabled));
}
