# Unreleased

- **Breaking API change.** The library now supports secure radio v1 exclusively. Update both peers. Devices moving from the old non-secure protocol require PIN enrollment. Existing secure installations keep their credentials and wire format. See the [migration guide](README.md#upgrading).
- Pass `roo_time::Duration` for check intervals, key rotation and operation budgets. Custom links use `Uptime` for deadlines and `WallTime` for optional UTC. The [clock migration](README.md#clocks-and-deadlines) preserves v1 frame, journal and sleep checkpoint formats.
- Start a `Hub`, `PairableDevice` or `Repeater` from a scheduler. The hub implements the transceiver universe and manages its default registry and radio.
- Give `Repeater` an optional [pairing indicator](README.md#pairing-indicators) with the same LED behavior as `PairableDevice`. Existing constructor calls keep working.
- Keep approvals tied to displayed candidates and match command results across key rotations. The hub exposes durable actuator history separately from current readings.
- Check stored hardware profiles before applying outputs, allow sleeping devices to complete due maintenance, and report negative local send completions.

---

# roo_comms 1.3.0

- Require `roo_pb` 1.0.0, use length-aware string views for protobuf fields, and add `DebugString()` to generated messages. Rebuild consumers for the new storage layout. Wire encoding and payload capacities are preserved.
- Validate relay sensor and actuator IDs over their full length, rejecting IDs with extra bytes after a NUL.
- Require `roo_scheduler` 2.4.0 and adopt the `SchedulerClient` to `Scheduler` rename in hub, receiver, pairable device, button, and LED signaler constructors.
- Fix Arduino dependency discovery for nested headers in the library and relay controller example.
- Update Bazel and PlatformIO dependencies to `roo_blink` 1.3.0, `roo_collections` 2.0.2, `roo_control` 1.3.0, `roo_io` 2.5.0, `roo_logging` 1.6.1, `roo_prefs` 2.0.4, `roo_threads` 1.4.0, `roo_time` 2.2.1, and `roo_transceivers` 1.4.0.
- Update `roo_testing` to 2.7.1 in Bazel and 2.7.0 in CI. Add local Bazel profile definitions for ESP32-C3, ESP32-S3, and RP2040, and expand the local test runner’s profile list from two to nine.

---

# roo_comms 1.2.1

- Update hub, receiver, pairable device, button, and LED signaler constructors to accept the restricted `roo_scheduler::Scheduler&` interface.
- Upgrade Bazel and PlatformIO dependencies to `roo_scheduler` 2.3.0, `roo_blink` 1.2.0, `roo_control` 1.2.9, and `roo_prefs` 2.0.3.

---

# roo_comms 1.2.0

- **Breaking API change:** Replace nanopb with `roo_pb` 0.1.0. Messages now use `roo::comms` types with getters, setters, and mutable submessages; C++17 is required. Existing devices and stored pairings remain wire compatible.
- Reject packets shorter than the protocol prefix and skip malformed stored device descriptors during hub restoration.
- Upgrade dependencies, including `roo_io` 2.4.0, `roo_prefs` 2.0.2, `roo_transceivers` 1.3.0, and `roo_testing` 2.3.0.
- Add protocol regression tests covering wire compatibility, sensor field presence, descriptor limits, and malformed packets; enable tests in CI.
- Update relay examples and document API migration and protobuf regeneration.

---

# roo_comms 1.1.6

- Upgrade Bazel and PlatformIO dependencies, including roo_time 2.0.0, roo_io 2.3.0, roo_scheduler 2.2.0, roo_transceivers 1.2.0, and roo_blink 1.1.0.
- Update Bazel tooling and test dependencies: rules_cc 0.2.25, GoogleTest 1.18.0.bcr.1, and nanopb 0.4.9.1.bcr.3.
- Update shared CI workflows to roo_testing 2.1.2.
- Add consolidated release notes for previous releases.

---

# [roo_comms 1.1.5](https://github.com/dejwk/roo_comms/releases/tag/1.1.5)

Published 2026-08-30.

### Highlights

- Added runnable ESP-NOW relay examples:
  - `relay_controller`
  - `relay_device`
- Examples run on the host emulator with Bazel and include guidance for deploying to physical ESP32 hardware.

### Build and CI

- Adopted `roo_testing` 2.0 host profiles for Arduino ESP32 emulation.
- Modernized GitHub Actions CI with pull-request and manual-dispatch triggers.
- Centralized AddressSanitizer configuration.
- Updated Bazel/Bazelisk configuration and moved vendored Bazel patches under `.roo_testing`.

### Upgrade notes

This release contains no intended public API changes. It primarily improves examples, host emulation, and project tooling.

**Full Changelog:** https://github.com/dejwk/roo_comms/compare/1.1.4...1.1.5

---

# [roo_comms 1.1.4](https://github.com/dejwk/roo_comms/releases/tag/1.1.4)

Published 2026-02-26.

* Fixing CI, patching nanopb and updating BUILD files, after Bazel behavior changed.
* Doxygen documentation.
* Updated dependencies. Builds without warnings now.

---

# [roo_comms 1.1.3](https://github.com/dejwk/roo_comms/releases/tag/1.1.3)

Published 2026-01-06.

Updated dependencies.

**Full Changelog**: https://github.com/dejwk/roo_comms/compare/1.1.2...1.1.3

---

# [roo_comms 1.1.2](https://github.com/dejwk/roo_comms/releases/tag/1.1.2)

Published 2025-11-12.

* Bug fixes.

**Full Changelog**: https://github.com/dejwk/roo_comms/compare/1.1.1...1.1.2

---

# [roo_comms 1.1.1](https://github.com/dejwk/roo_comms/releases/tag/1.1.1)

Published 2025-10-31.

* Bugfix: hub crashing when registering a previously known device.
* Updated deps, CI, .gitignore.

**Full Changelog**: https://github.com/dejwk/roo_comms/compare/1.0.0...1.1.1

---

# [roo_comms 1.1.0](https://github.com/dejwk/roo_comms/releases/tag/1.0.0)

Published 2025-10-19.

Initial release.

---

