/**
 * @file orbitguard_ipc.h
 * @brief Shared QNX 8.0 IPC definitions, prototype configuration and telemetry structures, and telemetry structures for ORBITGUARD-QNX.
 */

#ifndef ORBITGUARD_IPC_H
#define ORBITGUARD_IPC_H

#include <cstdint>
#include <sys/neutrino.h>

namespace orbitguard {

constexpr const char* CHANNEL_SAFETY_GOV  = "orbitguard/safety_gov";
constexpr const char* CHANNEL_ORBIT_VAULT = "orbitguard/orbit_vault";
constexpr const char* DEVICE_ORBIT_VAULT  = "/dev/orbit_vault";

constexpr int16_t MSG_TYPE_MANEUVER_PROPOSAL = 0x0101;
constexpr int16_t MSG_TYPE_VAULT_RECORD      = 0x0102;
constexpr int16_t MSG_TYPE_TELEMETRY_QUERY   = 0x0103;

constexpr int8_t  PULSE_CODE_CONTROL_TICK    = _PULSE_CODE_MINAVAIL + 1;

// Prototype timing budgets and configurable demonstration limits
constexpr uint64_t CONTROL_TICK_NS           = 10000000ULL; // 10 ms (100 Hz deterministic tick)
constexpr uint64_t MAX_STATE_AGE_NS          = 25000000ULL; // 25 ms max allowable state staleness
constexpr uint64_t MAX_PLANNER_LATENCY_NS    = 8000000ULL;  // 8 ms hard deadline for AI proposal

constexpr double   MIN_SAFE_MISS_DISTANCE_M  = 250.0;       // Minimum hard miss distance (m)
constexpr double   NASA_RED_PC_THRESHOLD     = 1.0e-4;      // prototype collision-probability limit (not operational policy)
constexpr double   MAX_SINGLE_BURN_DV_MPS    = 2.50;        // Max single maneuver delta-v (m/s)
constexpr double   MAX_SLEW_RATE_DEG_S       = 5.00;        // Max attitude slew rate (deg/s)
constexpr double   MIN_RESERVE_FUEL_KG       = 1.20;        // Mandatory reserve propellant floor (kg)
constexpr uint32_t PROPOSAL_MAGIC_COOKIE     = 0x4F524238U; // "ORB8" SEU integrity guard

enum class ObjectClass : uint8_t {
    HUMAN_SATELLITE = 1,
    ORBITAL_DEBRIS  = 2,
    NATURAL_BODY    = 3
};

enum class RightOfWayRole : uint8_t {
    YIELD_TO_NON_COOPERATIVE = 0, // Debris or natural body: QNX spacecraft must maneuver
    YIELD_LOWER_ALTITUDE     = 1, // Active human sat with right-of-way: QNX yields
    HOLD_RIGHT_OF_WAY        = 2  // QNX holds priority; broadcasts ephemeris intent beacon
};

enum class GovernorVerdict : uint8_t {
    NOMINAL_COAST = 0,
    ACCEPTED      = 1,
    CLAMPED       = 2,
    REJECTED      = 3,
    SAFE_HOLD     = 4
};

struct ConjunctionSnapshot {
    uint64_t       sequence_id;
    uint64_t       sim_timestamp_ns;
    uint32_t       primary_object_id;
    ObjectClass    primary_class;
    RightOfWayRole traffic_rule;
    double         time_to_closest_approach_s;
    double         predicted_miss_distance_m;
    double         covariance_sigma_m;          // 1-sigma combined 3D uncertainty ellipsoid radius (m)
    double         collision_probability_pc;    // Foster/Chan 2D-projected Pc
    double         relative_velocity_mps;
    double         lunar_perturbation_accel_mps2;
    double         solar_kp_index;              // Geomagnetic storm index (0..9)
    double         remaining_fuel_kg;
};

struct ManeuverProposalMsg {
    _pulse              hdr;
    uint32_t            integrity_magic;        // Detects radiation SEU bit-flips in AI memory
    ConjunctionSnapshot snapshot;
    uint64_t            planner_compute_ns;
    double              proposed_dv_x_mps;
    double              proposed_dv_y_mps;
    double              proposed_dv_z_mps;
    double              proposed_slew_rate_deg_s;
    double              projected_post_burn_miss_m;
    double              projected_post_burn_pc;
    double              secondary_conjunction_miss_m; // Lookahead check for Kessler cascade avoidance
    double              estimated_fuel_cost_kg;
    uint8_t             chaos_fault_active;
    uint8_t             solar_storm_active;
};

struct GovernorReplyMsg {
    GovernorVerdict verdict;
    uint32_t        reason_flags;
    double          enforced_dv_x_mps;
    double          enforced_dv_y_mps;
    double          enforced_dv_z_mps;
    double          enforced_slew_rate_deg_s;
    uint64_t        governor_eval_ns;
    uint64_t        loop_jitter_ns;
};

enum ReasonFlags : uint32_t {
    REASON_NONE                  = 0,
    REASON_STALE_STATE           = 1 << 0,
    REASON_DEADLINE_EXCEEDED     = 1 << 1,
    REASON_DV_EXCEEDED           = 1 << 2,
    REASON_SLEW_EXCEEDED         = 1 << 3,
    REASON_FUEL_FLOOR            = 1 << 4,
    REASON_UNSAFE_MISS_DIST      = 1 << 5,
    REASON_PLANNER_TIMEOUT       = 1 << 6,
    REASON_SECONDARY_CONJUNCTION = 1 << 7, // Dodging primary threat hits a secondary object
    REASON_SEU_BITFLIP           = 1 << 8  // Radiation bit-flip / NaN corruption caught
};

struct VaultAuditRecord {
    uint64_t        sequence_id;
    uint64_t        timestamp_ns;
    GovernorVerdict verdict;
    uint32_t        reason_flags;
    double          raw_miss_distance_m;
    double          collision_probability_pc;
    double          enforced_dv_mag_mps;
    uint64_t        planner_latency_ns;
    uint64_t        governor_eval_ns;
    uint64_t        tick_period_ns;
};

} // namespace orbitguard

#endif // ORBITGUARD_IPC_H