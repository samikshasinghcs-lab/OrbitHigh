# Architecture

## Trust boundaries
The proposer is an untrusted best-effort producer. It sends candidate maneuvers over QNX native message passing. The governor is the policy enforcement boundary and validates inputs before returning a decision. The vault is observational and must never feed back into maneuver authority. The browser console is a visualization/demo client, not a command authority.

## Processes
- **Proposer:** creates scenario inputs and candidate maneuver vectors; it cannot authorize execution.
- **Governor:** validates the integrity marker, timestamps, planner budget, numeric domains, fuel reserve, conjunction constraints, and actuator-related limits.
- **Vault:** accepts fixed-size audit records and exposes a bounded in-memory view. The current ring buffer is not durable storage.
- **Web console:** renders illustrative objects and simulated telemetry. No live feed is implied unless a separately documented adapter is implemented.

## Data flow
`proposer -> QNX MsgSend -> governor -> MsgReply` and `governor -> write(/dev/orbit_vault) -> resource manager`. The browser remains disconnected unless an explicit telemetry bridge is built.

## Timing
The 10 ms timer and configured latency limits are project simulation parameters, not evidence of a hard real-time guarantee. Measure worst-case execution time, scheduling latency, message backlog, priority inversion, and target-specific jitter on the actual QNX board before making timing claims.
