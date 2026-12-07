# Safety model and limitations

## Decision order
1. Reject malformed, non-finite, or out-of-domain input into `SAFE_HOLD`.
2. Reject future-dated or stale state and planner computation beyond the configured budget into `SAFE_HOLD`.
3. Reject a maneuver that would cross the configured propellant reserve.
4. Reject primary conjunction results outside configured miss-distance or collision-probability bounds.
5. Reject a maneuver whose secondary lookahead violates the configured miss-distance bound.
6. Clamp delta-v vector magnitude and slew-rate request to configured maxima.

The portable policy kernel returns a zero vector on `SAFE_HOLD` or `REJECTED`. A vehicle-specific safe response must be engineered and validated separately; zero delta-v, coast, or any fixed vector is not guaranteed safe in every orbital state.

## Configuration is not policy authority
Defaults in `safety_policy.hpp` are demonstration values inherited from this prototype. They are not universal spacecraft constraints, official NASA CARA thresholds, or mission-approved criteria. Collision probability requires a validated covariance model, encounter-plane projection, hard-body radius, numerical-method validation, and uncertainty handling. A scalar approximation is not a substitute for operational conjunction assessment.

## Fault model
The integrity cookie detects some accidental corruption but is not authentication, memory ECC, or complete single-event-upset mitigation. Validate message size, sender identity/permissions, versioning, replay/sequence behavior, timeout behavior, and every numeric field at the IPC boundary.

## Assurance status
Research/demo only. No certification, flight qualification, independent safety assessment, formal verification, or target-hardware timing evidence is claimed. Operational use requires hazard analysis, requirements traceability, independent verification, hardware-in-the-loop testing, configuration control, and mission authority approval.
