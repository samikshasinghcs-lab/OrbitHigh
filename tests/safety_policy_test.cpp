#include "safety_policy.hpp"
#include <cassert>
#include <cmath>
#include <limits>
using namespace orbitguard::policy;
static Input safe_case() {
    Input v{}; v.state_timestamp_ns=1'000'000'000ULL; v.planner_compute_ns=1'000'000ULL;
    v.miss_distance_m=900; v.collision_probability=1e-7; v.secondary_miss_distance_m=800;
    v.remaining_fuel_kg=10; v.estimated_fuel_cost_kg=.1; v.solar_kp=2;
    v.dv_x_mps=.3; v.dv_y_mps=.4; v.dv_z_mps=0; v.slew_rate_deg_s=2; return v;
}
int main() {
    const std::uint64_t now=1'010'000'000ULL; auto v=safe_case();
    assert(evaluate(v,now).verdict==Verdict::accepted);
    v=safe_case(); v.state_timestamp_ns=now+1; assert(evaluate(v,now).verdict==Verdict::safe_hold);
    v=safe_case(); v.planner_compute_ns=8'000'001; assert(evaluate(v,now).verdict==Verdict::safe_hold);
    v=safe_case(); v.remaining_fuel_kg=1.25; assert(evaluate(v,now).verdict==Verdict::rejected);
    v=safe_case(); v.miss_distance_m=100; assert(evaluate(v,now).verdict==Verdict::rejected);
    v=safe_case(); v.secondary_miss_distance_m=100; assert(evaluate(v,now).verdict==Verdict::rejected);
    v=safe_case(); v.dv_x_mps=3; v.slew_rate_deg_s=9; auto r=evaluate(v,now);
    assert(r.verdict==Verdict::clamped);
    assert(std::abs(std::hypot(r.dv_x_mps,std::hypot(r.dv_y_mps,r.dv_z_mps))-2.5)<1e-9);
    assert(r.slew_rate_deg_s==5);
    v=safe_case(); v.collision_probability=std::numeric_limits<double>::quiet_NaN();
    assert(evaluate(v,now).verdict==Verdict::safe_hold);
    v=safe_case(); v.solar_kp=8; v.remaining_fuel_kg=1.5; assert(evaluate(v,now).verdict==Verdict::rejected);
}
