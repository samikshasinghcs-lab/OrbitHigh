# IPC protocol notes

The native prototype uses QNX Neutrino message passing. Shared structs in `include/orbitguard_ipc.h` contain native C++ layout and a QNX `_pulse`; they are ABI-coupled, not a portable or network wire format.

## Required hardening
- Add explicit protocol version, message kind, payload length, and reserved fields.
- Define fixed-width integer fields and explicit byte order/serialization if crossing process ABI, CPU, or network boundaries.
- Validate received message length, message type, enum ranges, and every numeric domain before using payload members.
- Define sender authorization, replay protection, sequence monotonicity, timeout behavior, and error replies.
- Add compatibility tests for supported QNX SDP/compiler/architecture combinations.

Do not change shared struct layout casually: all participating processes must be rebuilt and deployed together after an ABI change.
