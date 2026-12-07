#pragma once
#include <cmath>
#include <cstdint>

namespace orbitguard::policy {
struct Limits {
    double min_miss_distance_m = 250.0;
    double max_collision_probability = 1.0e-4;
    double max_delta_v_mps = 2.5;
    double max_slew_rate_deg_s = 5.0;
    double min_fuel_reserve_kg = 1.2;
    double storm_fuel_margin_kg = 0.35;
    double storm_kp_threshold = 7.0;
    std::uint64_t max_state_age_ns = 25'000'000ULL;
    std::uint64_t max_planner_latency_ns = 8'000'000ULL;
};
enum class Verdict : std::uint8_t { accepted, clamped, rejected, safe_hold };
enum Reason : std::uint32_t {
    none=0, invalid_input=1u<<0, stale_state=1u<<1, planner_deadline=1u<<2,
    fuel_floor=1u<<3, unsafe_primary=1u<<4, unsafe_secondary=1u<<5,
    delta_v_limited=1u<<6, slew_limited=1u<<7
};
struct Input {
    std::uint64_t state_timestamp_ns{}, planner_compute_ns{};
    double miss_distance_m{}, collision_probability{}, secondary_miss_distance_m{};
    double remaining_fuel_kg{}, estimated_fuel_cost_kg{}, solar_kp{};
    double dv_x_mps{}, dv_y_mps{}, dv_z_mps{}, slew_rate_deg_s{};
};
struct Output {
    Verdict verdict{Verdict::accepted};
    std::uint32_t reasons{none};
    double dv_x_mps{}, dv_y_mps{}, dv_z_mps{}, slew_rate_deg_s{};
};
inline bool finite_input(const Input& v) noexcept {
    return std::isfinite(v.miss_distance_m) && v.miss_distance_m>=0 &&
      std::isfinite(v.collision_probability) && v.collision_probability>=0 && v.collision_probability<=1 &&
      std::isfinite(v.secondary_miss_distance_m) && v.secondary_miss_distance_m>=0 &&
      std::isfinite(v.remaining_fuel_kg) && v.remaining_fuel_kg>=0 &&
      std::isfinite(v.estimated_fuel_cost_kg) && v.estimated_fuel_cost_kg>=0 &&
      std::isfinite(v.solar_kp) && v.solar_kp>=0 && v.solar_kp<=9 &&
      std::isfinite(v.dv_x_mps) && std::isfinite(v.dv_y_mps) && std::isfinite(v.dv_z_mps) &&
      std::isfinite(v.slew_rate_deg_s) && v.slew_rate_deg_s>=0;
}
inline Output evaluate(const Input& in, std::uint64_t now_ns, const Limits& limits = {}) noexcept {
    Output out{}; out.dv_x_mps=in.dv_x_mps; out.dv_y_mps=in.dv_y_mps;
    out.dv_z_mps=in.dv_z_mps; out.slew_rate_deg_s=in.slew_rate_deg_s;
    const auto hold=[&](){out.verdict=Verdict::safe_hold;out.dv_x_mps=out.dv_y_mps=out.dv_z_mps=out.slew_rate_deg_s=0;};
    const auto reject=[&](){out.verdict=Verdict::rejected;out.dv_x_mps=out.dv_y_mps=out.dv_z_mps=out.slew_rate_deg_s=0;};
    if (!finite_input(in)) { out.reasons|=invalid_input; hold(); return out; }
    if (in.state_timestamp_ns>now_ns || now_ns-in.state_timestamp_ns>limits.max_state_age_ns) {
        out.reasons|=stale_state; hold(); return out;
    }
    if (in.planner_compute_ns>limits.max_planner_latency_ns) { out.reasons|=planner_deadline; hold(); return out; }
    const double reserve=limits.min_fuel_reserve_kg+(in.solar_kp>=limits.storm_kp_threshold?limits.storm_fuel_margin_kg:0.0);
    if (in.remaining_fuel_kg-in.estimated_fuel_cost_kg<reserve) { out.reasons|=fuel_floor; reject(); return out; }
    if (in.miss_distance_m<limits.min_miss_distance_m || in.collision_probability>limits.max_collision_probability) {
        out.reasons|=unsafe_primary; reject(); return out;
    }
    if (in.secondary_miss_distance_m<limits.min_miss_distance_m) { out.reasons|=unsafe_secondary; reject(); return out; }
    const double magnitude=std::hypot(in.dv_x_mps,std::hypot(in.dv_y_mps,in.dv_z_mps));
    if (magnitude>limits.max_delta_v_mps && magnitude>0) {
        const double scale=limits.max_delta_v_mps/magnitude;
        out.dv_x_mps*=scale; out.dv_y_mps*=scale; out.dv_z_mps*=scale;
        out.reasons|=delta_v_limited; out.verdict=Verdict::clamped;
    }
    if (out.slew_rate_deg_s>limits.max_slew_rate_deg_s) {
        out.slew_rate_deg_s=limits.max_slew_rate_deg_s;
        out.reasons|=slew_limited; out.verdict=Verdict::clamped;
    }
    return out;
}
} // namespace orbitguard::policy
