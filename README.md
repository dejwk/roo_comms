# roo_comms

roo_comms connects sleeping sensors, relay actuators and a home automation hub over ESP-NOW. A terminal pairs directly with its hub once. Powered repeaters can then extend either leg of an exchange by up to three hops.

- The [protocol and architecture specification](docs/secure_radio_protocol.md) defines wire version 1, pairing, delivery, sleep and recovery.
- The [implementation design and plan](docs/design/proposed/secure_radio_protocol.md) tracks work to meet the specification, including fixed frame lengths and on-device key generation.

## Run the secure protocol

Use the `roo_comms::radio::Station` API and the ESP32 Arduino SDK with Mbed TLS 3.x, libsodium and ESP-NOW receive metadata. The examples build with Arduino-ESP32 3.3.7. Host tests use OpenSSL and the Bazel-pinned Mbed TLS dependency.

1. Flash [relay_controller](examples/relay_controller/relay_controller.ino) to the hub. On first boot it creates an installation identity in NVS. On its 115200-baud serial console, enter `open`.
2. Supply each terminal and repeater with a ten-digit **pairing key**. The example sketches currently take a string literal in `ROO_DEVICE_CASE_CODE` at build time. Generate one per board with `python3 -c 'import secrets; print(f"{secrets.randbits(32):010d}")'` and keep a copy beside its station MAC. The specification describes [on-device key generation](docs/secure_radio_protocol.md#pairing-key-generation-and-storage) and [local Serial recovery](docs/secure_radio_protocol.md#local-recovery-over-serial) for devices that support them.
3. On the [relay device](examples/relay_device/relay_device.ino), hold BOOT for two seconds. At the hub, compare the candidate MAC and role with the board in hand. Enter `pair MAC PAIRING_KEY` to approve it or `replace MAC PAIRING_KEY` for an explicitly selected replacement.
4. Use `read MAC`, `on MAC` and `off MAC` at the hub. The result reports the logical state of GPIO 2 on the example relay board. To extend coverage, repeat the pairing procedure for each [repeater](examples/repeater/repeater.ino) while it is in direct range, then move it into position.

## Reporting and sleep

Call `EspNowLink::service` from the application loop on one task. Supply monotonic milliseconds and, when available, trusted UTC milliseconds as the third argument. UTC lets a restarted hub recover a lost final enrollment reply within its original expiry. The device and hub use monotonic deadlines during a boot. Keep a single station and registry owner per radio and NVS namespace.

```cpp
roo_comms::radio::Data reading;
reading.mutable_environmental_sensor_readings()->set_generic_temperature_celsius(temperature);
station.report(now_ms, reading);  // Checks on the first reporting wake and every five minutes by default.
```

The optional final `Station` constructor argument sets the local check interval in milliseconds. For a one-minute cadence, pass `60000` after the channel count. Zero disables scheduled checks. `Check::Now` and `probe()` explicitly request a receipt and restart the interval. Powered devices can call `endpoint->checkDue(now_ms)` after servicing the station to decide when to probe. A changed interval takes effect on the first eligible report after wake.

A later reading can go out immediately while the previous check is pending. Read `station.endpoint(link.address())->status()` after enrollment. `Recognized` means the hub received the checked frame under the current pairing. `Unconfirmed` means the deadline expired. Only a verified `PairingLost` disables the terminal’s enrolled traffic. The optional final argument to `report`, `probe` and `command` sets the wake budget in milliseconds. Use `Check::None` for transmit-only samples.

The [sleeping sensor example](examples/sleeping_sensor/sleeping_sensor.ino) sends a synthetic temperature, waits for local ESP-NOW transmit completion and enters timer-driven deep sleep between notifications.

For deep sleep, retain `endpoint->sleepSchedule(now_ms)` in RTC memory immediately before sleeping. Only after an ESP32 deep-sleep reset with the expected timer wake, call `station.resumeChecks(now_ms, actual_sleep_ms, retained)` after `begin()`. The call consumes the RTC checkpoint and resumes the unused notification reservation. Discard RTC state on every other reset. Cold boots start a new check schedule. Protect the NVS recovery and pairing records as device secrets. Restoring old counter images or copying active credentials to another board requires new enrollment. Use `Station::reset()` for an intentional terminal reset that preserves the signing identity and enrolled repeaters. Keep the two roo_prefs payload collections and their authoritative head collection private. A raw full-flash restore requires a fresh identity and new enrollment.

Applications using the earlier `Hub`, `PairableDevice` or raw `WriteRelay` helpers still select the unauthenticated protocol. Migrate both endpoints to `Station` and enroll them with their pairing keys. The secure station accepts only its versioned radio frames.

## Coverage measurements

The [coverage sensor](examples/coverage_sensor/coverage_sensor.ino) sends 1,000 checked 75-byte reports with fixed sensor values. Pair it like a relay, enter `b` on its serial console, and capture the outcome and elapsed milliseconds for each sample. Run once with a direct link and once for each chain length from one to three. Isolate the intermediate links to eliminate shortcuts. Capture radio traffic to count transmissions and use an external power monitor for awake energy. `ROO_CHECK_BUDGET_MS` defaults to 550 and can be set to 750 for the follow-up profile.

The hardware report records 1,000 direct and 1,000 forced one-repeater checks, timer-driven deep sleep, and signed absence after a reset. The emulator also covers chains of two and three repeaters. [Measurements and raw traces](docs/validation/secure_radio/README.md)

## Host emulation

Host builds use the roo_testing 2.0 Arduino ESP32 profile. With Bazelisk 1.21
or newer, a plain command defaults to that profile and prints a notice:

    bazel test ...
    bazel test ... --config=asan
    bazel test ... --config=roo_testing_arduino_esp32

The files under .roo_testing/bazelrc/esp32 are vendored from roo_testing;
follow their canonical-source headers when refreshing them.

## Protocol buffers

Messages use `roo_pb` 1.0.0 and require C++17 and `roo_io` 2.4.0 or newer.
Hub adapters use the `roo_pb` descriptor API from `roo_transceivers` 1.3.0.
The generated `src/comms.pb.h` is checked in for Arduino and PlatformIO builds.
Regenerate it from any working directory with:

```sh
ROO_PB_ROOT=/path/to/roo_pb bash proto/generate.sh
```

The default generator path is a sibling `roo_pb` checkout. Generation requires
Python 3.11+ and clang-format. Field storage limits live in
`proto/comms.roo_pb.toml`; device descriptor payloads remain bounded to 128 bytes.

Types live in `roo::comms`
(for example, `roo::comms::DataMessage`). Use getters, setters, and mutable
submessages instead of nanopb fields and union discriminators:

```cpp
roo::comms::DataMessage message;
message.mutable_relay_request()->set_mask(1);
message.mutable_relay_request()->set_write(1);
station.command(now_ms, relay_mac, message);
```

Read oneof selection with `contents_case()` and the generated `ContentsCase`
enum. Optional scalar presence uses methods such as `has_temperature_celsius()`.
The enrolled header carries the sequence ID. The serialized protobuf contains only application data.

Run the protocol regression tests and compile the examples against a local
`roo_pb` checkout with:

```sh
bazel test --override_module=roo_pb=/path/to/roo_pb \
  --override_module=roo_transceivers=/path/to/roo_transceivers //...
```
