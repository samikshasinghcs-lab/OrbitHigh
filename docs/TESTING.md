# Testing

## Portable policy tests
```sh
cmake -S . -B build -DORBITGUARD_BUILD_TESTS=ON -DORBITGUARD_BUILD_QNX=OFF
cmake --build build
ctest --test-dir build --output-on-failure
```

The tests cover accepted input, future timestamps, planner deadline, fuel reserve, primary and secondary conjunction rejection, delta-v and slew clamping, NaN rejection, and storm reserve margin.

## QNX integration tests still required
On supported QNX SDP and target hardware, test process startup/shutdown, malformed message lengths and enums, unauthorized senders, message backlog, timer overrun, resource-manager short/oversized writes, read offsets, device restart, buffer saturation, and fault injection. Capture toolchain version and target timing traces. Portable tests do not validate QNX APIs or real-time behavior.
