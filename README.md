# OrbitHigh — ORBITGUARD-QNX prototype

ORBITGUARD-QNX is a research/demo prototype combining a Three.js orbital-traffic visualization with QNX-oriented native C++ processes for maneuver proposals, policy checks, and audit telemetry.

> **Scope:** This is not flight software. The browser scene and generated traffic are illustrative, not live tracking. The native components are not certified, flight-qualified, formally verified, or validated for spacecraft operation. NASA CARA terminology is contextual only and does not imply NASA endorsement, use of NASA operational software, or official thresholds.

## Layout

```text
include/  shared QNX IPC ABI and portable safety policy kernel
src/      QNX proposer, governor, and resource manager
web/      standalone Three.js visualization
tests/    portable policy boundary tests
docs/     architecture, safety model, IPC, and test strategy
tools/    local validation helper
```

## Engineering changes

- The decision logic is isolated in `include/safety_policy.hpp`, which has no QNX dependency and can be tested on a host compiler.
- The governor maps the policy kernel's accepted/clamped/rejected/safe-hold outcomes to the QNX reply structure and reports the enforced slew-rate limit.
- Inputs are checked for finite values and valid domains, including future-dated state timestamps, invalid collision-probability ranges, invalid solar-index ranges, and invalid enum values.
- The resource-manager record chain is explicitly described as a non-cryptographic rolling checksum. It is in-memory and bounded; it is not durable or tamper-proof evidence.
- Native IPC structs still use QNX `_pulse` and native layout. They are ABI-coupled and must be versioned/serialized before use across architectures or network boundaries.

## Host-side policy tests

```sh
./tools/validate_repo.sh
```

These tests validate only the portable policy kernel; they do not compile or validate QNX processes.

## QNX build

Use a QNX 8.0 SDP toolchain file and set `-DORBITGUARD_BUILD_QNX=ON`. Build and integration-test on the supported target. This repository intentionally does not guess QNX-specific linker flags or claim a target build has passed. The QNX targets use Neutrino APIs and are not expected to compile with a generic Linux compiler.

## Run order (target integration)

1. Start the vault resource manager.
2. Start the safety governor.
3. Start the lower-priority proposer.
4. Open `web/orbitguard_console.html` separately for visualization.

The browser is not connected to the QNX telemetry path by default. Three.js is loaded from a CDN unless vendored locally.

## Safety and verification

See [docs/SAFETY_MODEL.md](docs/SAFETY_MODEL.md), [docs/ARCHITECTURE.md](docs/ARCHITECTURE.md), [docs/IPC_PROTOCOL.md](docs/IPC_PROTOCOL.md), and [docs/TESTING.md](docs/TESTING.md). Mission-specific thresholds, vehicle safe responses, fault handling, timing budgets, and assurance evidence require independent engineering and mission authority approval.
