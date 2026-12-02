# OrbitHigh

**ORBITGUARD-QNX** is a prototype orbital-traffic visualization and QNX-oriented safety-control project. It combines a browser-based 3D orbital console with native C++ components for telemetry IPC, maneuver proposal, deterministic safety checks, and an audit-record resource manager.

> **Safety and scope:** This repository is a research/demo prototype. The browser scene and sample telemetry are illustrative; they are not live tracking data. The C++ components have not been certified, flight-qualified, or validated for operational spacecraft control. NASA CARA terminology in the source describes the project's risk-analysis approach and does not imply NASA endorsement or use of NASA operational software.

## Repository layout

```text
web/
  orbitguard_console.html       Three.js 3D orbital traffic and telemetry console
include/
  orbitguard_ipc.h              Shared message types, limits, and telemetry structures
src/
  ai_maneuver_proposer.cpp      Lower-priority maneuver proposer and chaos/storm simulator
  safety_governor.cpp           Higher-priority deterministic safety governor
  orbit_vault_resmgr.cpp        QNX resource manager and tamper-evident flight recorder
```

## Components

- **3D console** — Earth, orbital shells, satellites, natural bodies, debris visualization, object inspection, camera presets, conjunction injection, chaos toggle, and telemetry panels.
- **Shared IPC protocol** — QNX message definitions, conjunction snapshots, maneuver proposals, governor replies, reason flags, and vault audit records.
- **AI maneuver proposer** — Best-effort, lower-priority proposal generation with collision-risk and traffic-rule inputs plus stress modes.
- **Safety governor** — Higher-priority validation and enforcement path for proposal freshness, timing, maneuver bounds, propellant reserve, miss distance, collision-probability threshold, secondary conjunction lookahead, and data-integrity conditions.
- **Orbit vault resource manager** — QNX-native resource-manager endpoint for recording and retrieving audit telemetry.

## Build and run

The native components target **QNX 8.0** and require a QNX SDP toolchain and target/runtime environment. They use QNX Neutrino APIs and are not expected to compile with a generic Linux compiler without porting.

1. Build the shared protocol into the native components by including `include/` in the compiler search path.
2. Build the resource manager, safety governor, and proposer as separate QNX processes using the QNX toolchain.
3. Start the vault resource manager first so its device/channel endpoint is available.
4. Start the safety governor, then the lower-priority proposer.
5. Open `web/orbitguard_console.html` in a modern browser for the standalone Three.js visualization. The page loads Three.js from a CDN, so an internet connection is required unless the library is vendored locally.

Exact linker flags, deployment commands, and target startup configuration should be finalized against the installed QNX 8.0 SDP and the target board/process architecture.

## Demo controls

The web console includes camera presets, object selection, conjunction injection, chaos-fault toggling, and a telemetry HUD. Values shown in the browser are demonstration values unless explicitly connected to a live telemetry source.

## Engineering notes

- Keep the safety governor independent of the AI proposer: the proposer may suggest, but the governor owns acceptance, clamping, rejection, and safe-hold decisions.
- Treat all external telemetry and maneuver proposals as untrusted input; validate freshness, numeric finiteness, bounds, and sequence/integrity fields before use.
- Do not interpret illustrative thresholds or simulated collision probabilities as operational policy. Mission-specific values require validated requirements and independent review.
- The audit stream is a prototype record format; production tamper evidence requires a defined threat model, durable storage guarantees, key management, and verification tooling.

## License

See [LICENSE](LICENSE).
