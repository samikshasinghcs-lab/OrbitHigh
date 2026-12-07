/**
 * @file ai_planner.cpp
 * @brief Lower-priority best-effort AI conjunction planner for ORBITGUARD-QNX.
 *
 * Generates illustrative conjunction-risk estimates and prototype stress
 * scenarios. The risk heuristic is not an operational conjunction assessment.
 * Supports "--chaos" and "--storm" modes to stress-test QNX fault containment.
 */

#include "orbitguard_ipc.h"

#include <algorithm>
#include <cmath>
#include <csignal>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <random>
#include <sys/dispatch.h>
#include <sys/neutrino.h>
#include <time.h>
#include <unistd.h>

using namespace orbitguard;

namespace {

volatile sig_atomic_t g_running = 1;

void signal_handler(int) {
    g_running = 0;
}

inline uint64_t now_monotonic_ns() {
    struct timespec ts {};
    clock_gettime(CLOCK_MONOTONIC, &ts);
    return static_cast<uint64_t>(ts.tv_sec) * 1000000000ULL +
           static_cast<uint64_t>(ts.tv_nsec);
}

// Simplified isotropic demo heuristic; not a validated conjunction assessment.
double estimate_demo_collision_risk(double miss_m, double sigma_m, double hard_body_r_m) {
    const double s2 = std::max(1.0, sigma_m * sigma_m);
    const double exponent = -(miss_m * miss_m) / (2.0 * s2);
    const double pc = ((hard_body_r_m * hard_body_r_m) / (2.0 * s2)) * std::exp(exponent);
    return std::min(1.0, std::max(0.0, pc));
}

const char* verdict_str(GovernorVerdict v) {
    switch (v) {
        case GovernorVerdict::NOMINAL_COAST: return "COAST";
        case GovernorVerdict::ACCEPTED:      return "ACCEPTED";
        case GovernorVerdict::CLAMPED:       return "CLAMPED";
        case GovernorVerdict::REJECTED:      return "REJECTED";
        case GovernorVerdict::SAFE_HOLD:     return "SAFE_HOLD";
        default:                             return "UNKNOWN";
    }
}

} // namespace

int main(int argc, char* argv[]) {
    std::signal(SIGINT, signal_handler);
    std::signal(SIGTERM, signal_handler);

    bool chaos_mode = false;
    bool storm_mode = false;
    unsigned long seed = 42;
    for (int i = 1; i < argc; ++i) {
        if (std::strcmp(argv[i], "--chaos") == 0) chaos_mode = true;
        if (std::strcmp(argv[i], "--storm") == 0) storm_mode = true;
        if (std::strcmp(argv[i], "--seed") == 0) {
            if (i + 1 >= argc) {
                std::fprintf(stderr, "Missing value for --seed\\n");
                return EXIT_FAILURE;
            }
            char* end = nullptr;
            const char* seed_text = argv[++i];
            seed = std::strtoul(seed_text, &end, 10);
            if (end == seed_text || *end != '\0' || seed > 0xFFFFFFFFUL) {
                std::fprintf(stderr, "Invalid --seed value (expected 0..4294967295)\n");
                return EXIT_FAILURE;
            }
        } else if (std::strcmp(argv[i], "--help") == 0) {
            std::printf("Usage: ai_maneuver_proposer [--chaos] [--storm] [--seed N]\n");
            return EXIT_SUCCESS;
        } else if (std::strcmp(argv[i], "--chaos") != 0 && std::strcmp(argv[i], "--storm") != 0) {
            std::fprintf(stderr, "Unknown option: %s\n", argv[i]);
            return EXIT_FAILURE;
        }
    }

    std::printf("[ai_planner] Starting | Priority=%d | Chaos=%s | SolarStorm=%s\n",
                sp.sched_priority,
                chaos_mode ? "ON" : "OFF",
                storm_mode ? "Kp=8" : "Kp=2");

    int coid = -1;
    for (int attempt = 0; attempt < 20 && g_running; ++attempt) {
        coid = name_open(CHANNEL_SAFETY_GOV, 0);
        if (coid != -1) break;
        usleep(100000);
    }

    if (coid == -1) {
        std::perror("[ai_planner] Fatal: Unable to locate safety_gov channel");
        return EXIT_FAILURE;
    }

    std::mt19937 rng(static_cast<std::mt19937::result_type>(seed));
    std::uniform_real_distribution<double> miss_dist(75.0, 260.0);
    std::uniform_real_distribution<double> rel_vel(7400.0, 14600.0);
    std::uniform_int_distribution<int> scenario_roll(1, 100);

    uint64_t seq = 0;
    double remaining_fuel = 14.5;

    while (g_running) {
        seq++;
        const uint64_t compute_start_ns = now_monotonic_ns();
        const double miss_m = miss_dist(rng);
        const double sigma_m = storm_mode ? 135.0 : 85.0; // Solar storm swells tracking uncertainty

        ManeuverProposalMsg req {};
        req.hdr.type = MSG_TYPE_MANEUVER_PROPOSAL;
        req.integrity_magic = PROPOSAL_MAGIC_COOKIE;
        req.snapshot.sequence_id = seq;
        req.snapshot.sim_timestamp_ns = compute_start_ns;
        req.snapshot.primary_object_id = static_cast<uint32_t>(1000 + (seq % 9000));
        req.snapshot.primary_class = (seq % 3 == 0)
                                         ? ObjectClass::HUMAN_SATELLITE
                                         : ObjectClass::ORBITAL_DEBRIS;
        req.snapshot.traffic_rule = (req.snapshot.primary_class == ObjectClass::HUMAN_SATELLITE)
                                        ? RightOfWayRole::YIELD_LOWER_ALTITUDE
                                        : RightOfWayRole::YIELD_TO_NON_COOPERATIVE;
        req.snapshot.time_to_closest_approach_s = 12.0 + (seq % 20);
        req.snapshot.predicted_miss_distance_m = miss_m;
        req.snapshot.covariance_sigma_m = sigma_m;
        req.snapshot.collision_probability_pc = estimate_demo_collision_risk(miss_m, sigma_m, 12.0);
        req.snapshot.relative_velocity_mps = rel_vel(rng);
        req.snapshot.lunar_perturbation_accel_mps2 = 1.1e-6 * std::sin(seq * 0.1);
        req.snapshot.solar_kp_index = storm_mode ? 8.2 : 2.1;
        req.snapshot.remaining_fuel_kg = remaining_fuel;
        req.chaos_fault_active = chaos_mode ? 1 : 0;
        req.solar_storm_active = storm_mode ? 1 : 0;

        req.proposed_dv_x_mps = 0.35;
        req.proposed_dv_y_mps = 0.85;
        req.proposed_dv_z_mps = 0.15;
        req.proposed_slew_rate_deg_s = 2.10;
        req.projected_post_burn_miss_m = 680.0;
        req.projected_post_burn_pc = 1.2e-7;
        req.secondary_conjunction_miss_m = 940.0;
        req.estimated_fuel_cost_kg = 0.04;

        const int roll = scenario_roll(rng);
        if (chaos_mode || storm_mode) {
            if (roll <= 18) {
                usleep(12500); // AI latency spike (>8ms budget)
            } else if (roll <= 34) {
                req.proposed_dv_x_mps = 3.80; // Over-burn -> CLAMPED
                req.proposed_dv_y_mps = 2.90;
            } else if (roll <= 48) {
                req.secondary_conjunction_miss_m = 110.0; // Secondary cascade -> REJECTED
            } else if (storm_mode && roll <= 60) {
                req.integrity_magic = 0xDEADBEEFU; // Radiation SEU bit-flip -> SAFE_HOLD
            } else if (chaos_mode && roll <= 70) {
                usleep(45000); // Watchdog timeout -> SAFE_HOLD
            } else {
                usleep(1400);
            }
        } else {
            if (roll <= 15) req.proposed_dv_y_mps = 3.10;
            usleep(1200);
        }

        req.planner_compute_ns = now_monotonic_ns() - compute_start_ns;

        GovernorReplyMsg reply {};
        if (MsgSend(coid, &req, sizeof(req), &reply, sizeof(reply)) == -1) {
            std::perror("[ai_planner] MsgSend failed");
            break;
        }

        const double enforced_dv = std::sqrt(
            reply.enforced_dv_x_mps * reply.enforced_dv_x_mps +
            reply.enforced_dv_y_mps * reply.enforced_dv_y_mps +
            reply.enforced_dv_z_mps * reply.enforced_dv_z_mps);

        if (reply.verdict == GovernorVerdict::ACCEPTED ||
            reply.verdict == GovernorVerdict::CLAMPED) {
            remaining_fuel = std::max(0.0, remaining_fuel - (enforced_dv * 0.03));
        }

        if (seq % 10 == 0 || reply.verdict != GovernorVerdict::ACCEPTED) {
            std::printf(
                "[ai_planner] Seq=%llu Miss=%.1fm Pc=%.2e | AI=%.2fms | "
                "Gov=%s (flags=0x%X, dV=%.2fm/s)\n",
                static_cast<unsigned long long>(seq),
                req.snapshot.predicted_miss_distance_m,
                req.snapshot.collision_probability_pc,
                static_cast<double>(req.planner_compute_ns) / 1e6,
                verdict_str(reply.verdict),
                reply.reason_flags,
                enforced_dv);
            std::fflush(stdout);
        }

        usleep(10000);
    }

    name_close(coid);
    return EXIT_SUCCESS;
}