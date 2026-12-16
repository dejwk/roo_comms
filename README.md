# roo_comms

roo_comms connects sleeping sensors, relay actuators and a home automation hub over ESP-NOW. A terminal pairs directly with its hub once. Powered repeaters can then extend either leg of an exchange by up to three hops.

- The [protocol and architecture specification](docs/secure_radio_protocol.md) defines wire version 1, pairing, delivery, sleep and recovery.
- The [implementation design and plan](docs/design/proposed/secure_radio_protocol.md) tracks the implementation and remaining hardware qualification.

## Run the secure protocol

For new pairings, update both peers to the [100-iteration PIN derivation](docs/secure_radio_protocol.md#key-derivation-and-confirmation). A peer using the earlier 10,000-iteration build cannot confirm a new pairing with this build. Existing pairings and printed PINs remain valid.

Use the secure radio classes with Arduino-ESP32 3.3.x or 4.0.0, libsodium and ESP-NOW receive metadata. The radio selects the Mbed TLS 3 AES and PBKDF2 APIs on 3.3.x and PSA Crypto on 4.0.0. Both use the same v1 frames, PIN derivation and stored credentials. SPAKE2 still needs the P-256 point operations exposed by the ESP-IDF Mbed TLS port.

The ESP32-C3 sensor firmware builds with PioArduino `55.03.313` (Arduino-ESP32 3.3.13) and `61.04.00` (4.0.0). Host tests compare PSA ciphertext and sequence masks with OpenSSL and check all 48 PIN derivation bytes against Mbed TLS 3. Mixed-version over-the-air testing remains outstanding.

1. Flash [relay_controller](examples/relay_controller/relay_controller.ino) to the hub. On first boot it creates an installation identity in NVS. On its 115200-baud serial console, enter `open`.
2. Each terminal and repeater generates a random six-digit pairing key on first boot and stores the exact digits with its MAC in NVS. Set `ROO_COMMS_PIN_DIGITS` for newly provisioned boards and `ROO_COMMS_HUB_MIN_PIN_DIGITS` for admission. Both default to six and accept 4 through 10. Changing the default preserves existing keys. Use the local recovery procedure below to label the board.
3. On the [relay device](examples/relay_device/relay_device.ino), hold the pairing button for two seconds. At the hub, compare the candidate MAC, PIN width, capabilities and role with the board in hand. Enter `pair MAC PAIRING_KEY` to approve it or `replace MAC PAIRING_KEY` for an explicitly selected replacement.
4. Use `read MAC`, `on MAC` and `off MAC` at the hub. The result reports the logical state of GPIO 2 on the example relay board. To extend coverage, repeat the pairing procedure for each [repeater](examples/repeater/repeater.ino) while it is in direct range, then move it into position.

### Recover a pairing key locally

Use a trusted USB data connection at 115200 baud. Disconnect power, including batteries. For the C3 and S3 examples hold the active-low pairing button on GPIO 4 during power-on. Override `ROO_PAIRING_BUTTON` for your board. Open the console within 15 seconds and press Enter for a UART bridge. The key prints once, including leading zeros. Release the button before pairing. A normal wake never prints it.

On a classic ESP32 using GPIO 0, power on with BOOT released, then tap it within two seconds of the local prompt. Holding it for two seconds starts pairing. Never route recovery output to a remote console. See [local recovery](docs/secure_radio_protocol.md#local-recovery-over-serial).

The [motion example](examples/binary_sensor/binary_sensor.ino) uses GPIO 5 and a retriggerable three-second interval. The [plug example](examples/smart_plug/smart_plug.ino) models an unloaded outlet with an indicator on GPIO 2. Press `t` for a local change or `w` to simulate one additional watt-hour in the persistent meter. Both examples use a separate pairing button on GPIO 4.

For a powered terminal, construct `LocalPairing pairing(scheduler, gpio, memory)`. Call `pairing.begin(blobs)` before Wi-Fi starts and `pairing.listen(station, descriptor, flags)` after the station starts. Both this helper and `PairableDevice` use GPIO interrupts and one-shot timers. A press or release must settle for 20 ms. The two-second hold includes that interval. A held button cannot cancel its own pairing request.

A hub receives every committed snapshot through `state()` and common power through `powerStateReceived()`. Track the pairing, generation and ID returned by `command()`. A covering State resolves each still-live goal through `commandFinished()`. A mismatch reports only the remaining differing bits. Issuing a corrective Command is an application decision.

### Serve a secure hub through roo_transceivers

Use `roo_comms/radio/hub_universe.h` to expose the hub as a `roo_transceivers::Universe`. The adapter owns the hub station and forwards its callbacks to your `HubEvents`. With a loaded registry, a started link and a channel and executor that run on the station task, keep these objects alive for the lifetime of the server.

```cpp
roo_comms::radio::HubUniverse hub(registry, link, events);
roo_transceivers::UniverseServer server(hub, channel, executor);
if (!hub.station().begin()) return;
server.begin();
```

Include `roo_transceivers/remote/server.h` for the server. Devices retain the `roo` schema, MAC address and existing AHT20, BMP280 and relay port IDs. Remote clients can enumerate terminals, read authenticated snapshots and set relay or plug outputs. A write waits up to 100 ms for the local ESP-NOW completion callback. A timeout leaves delivery uncertain. Use `station().command()` for asynchronous submission or `commandAndWait()` for the same bounded wait as a universe write. Readings change only on a device report. Refresh requests skip pending commands and sleeping sensors. Pairing approval and removal stay on `hub.station()`. Repeaters have no remote ports.

Supply a `HubDeviceFactory` as the fifth constructor argument to map a custom role to ports. Delegate standard roles to `MakeHubDevice` and return `nullptr` to hide a device. A custom device can send up to 128 bytes per sample and use up to eight masked binary outputs. See the [terminal types](docs/secure_radio_protocol.md#terminal-types) and [factory test](test/radio_hub_universe_test.cpp).

## Reporting and sleep

For a sleeping sensor, use `roo_comms::radio::PairableDevice` from `roo_comms/radio/pairable_device.h`. It owns local pairing, the secure terminal, ESP-NOW callbacks, receipt timeouts and the single-use sleep checkpoint. Supply a `roo_comms::RgbLedSignaler` or `MonochromeLedSignaler` for pairing indications. The RGB signaler flashes white on local transmission, including retries while waiting for a requested receipt. A missed receipt or local report failure flashes red. Only `ReportResult::Confirmed` establishes hub reception.

Keep a `PairableDevice::Memory` in trusted RTC memory. Pass the descriptor and a state callback to `device.begin()`, then run `scheduler.run()`. Measure on `DeviceState::Ready` and call `device.publishState(reading, done)`. Wait for the completion callback before calling `device.sleepFor()`. On `ReportResult::Interrupted`, let the next state transition handle pairing or recovery. See the [sleeping sensor](examples/sleeping_sensor/sleeping_sensor.ino) for a complete sketch.

For a [relay](examples/relay_device/relay_device.ino) or [smart plug](examples/smart_plug/smart_plug.ino), pass `PairableDevice::Options` as the third argument to `begin()`. Set `events` to a long-lived `TerminalEvents` implementing `apply()`. The device keeps the radio on, reconciles saved outputs and checks membership between reports. Use `setLocalOutputs()` for local controls. Sensors can also opt into `always_on`. Set `reports_power` and implement `powerState()` to add supply information at enrollment.

To forget a network, hold the button for two seconds to open pairing, release it, then hold again for five seconds. A shorter second press cancels pairing and keeps the previous enrollment. Calling `forget()` also preserves the PIN. Remove the old entry separately at the hub.

For low-level applications, choose a role from `roo_comms::radio`. The abstract `Station` handles common framing, channel validation and event dispatch. Give a terminal or repeater a `PairingStore` for its one local enrollment. Only a hub needs a `Registry` with its recovery identity and member catalog. Both stores use `load(StorageSource::CurrentInstallation)` for the original installation and retain the v1 records. Use `StorageSource::RestoredOrUnknown` to disable traffic when the records may have been rolled back.

| Role header under `roo_comms/radio/` | Station | Callbacks |
| --- | --- | --- |
| `terminal_station.h` | `TerminalStation` | `TerminalEvents` |
| `repeater_station.h` | `RepeaterStation` | `TerminalEvents` |
| `hub_station.h` | `HubStation` | `HubEvents` |

Only a `RepeaterStation` enrolled with a repeater descriptor forwards broadcasts. A hub owns admission, approval, report delivery and command tracking.

Construct `EspNowLink` with a `roo_scheduler::SchedulingService`, call `link.begin()`, then `station.begin()`. Long range is the default. For standard Wi-Fi rates, use `link.begin(roo_comms::kNormalMode)` and the same `PairableDevice::Options::mode` on all terminals. Dispatch the scheduler with `scheduler.run()`. ESP-NOW receive and transmit callbacks queue work on that task. Each station arms its own one-shot alarm for discovery, retries, timeouts and forwarding. Terminal applications can handle `pairingChanged`, `statusChanged` and `transmitDrained` on `TerminalEvents`. For trusted UTC, override `EspNowLink::onFrame` and supply UTC milliseconds to `received`. UTC lets a restarted hub recover a lost final enrollment reply within its original expiry. The link supplies the monotonic clock and legal channel range. Call `hub.openPairing()` on the hub or `terminal.openPairing(descriptor, digits, length)` on the device. Keep a single station and storage owner per radio and NVS namespace.

```cpp
// Enroll with one independent temperature probe.
roo_comms::radio::State reading;
reading.mutable_sensor()->add_probe_temperatures_celsius(temperature);
station.publishState(reading);  // Checks on the first reporting wake and every five minutes by default.
```

The optional `TerminalOptions` argument sets the local check interval in milliseconds. For a one-minute cadence, pass `TerminalOptions{60000}` after the events object. Zero disables routine checks. The optional `HubOptions` argument to `HubStation` sets the hub PIN minimum and rotation interval in days (default 90). Zero days disables calendar rotation. Counter maintenance and successor confirmation remain automatic. `Check::Now` and `probe()` explicitly request a receipt and restart the interval. Set `TerminalOptions::periodic_probes` on a powered station to check automatically between reports. The relay and repeater examples use this option and sleep in the scheduler between events. A changed interval takes effect on the first eligible report after wake.

A later reading can go out immediately while the previous check is pending. Read `station.endpoint()->status()` after enrollment. `Recognized` means the hub received the checked frame under the current pairing. `Unconfirmed` means the deadline expired. Only a verified `PairingLost` disables the terminal’s enrolled traffic. The optional final argument to `publishState`, `probe` and `command` sets the wake budget in milliseconds. Use `Check::None` for transmit-only samples.

The [sleeping sensor example](examples/sleeping_sensor/sleeping_sensor.ino) sends a synthetic temperature, waits for local ESP-NOW transmit completion and enters timer-driven deep sleep between notifications.

For deep sleep, retain `endpoint->sleepSchedule(now_ms)` in RTC memory immediately before sleeping. Only after an ESP32 deep-sleep reset with the expected timer wake, call `station.resumeChecks(actual_sleep_ms, retained)` after `begin()`. The call consumes the RTC checkpoint and resumes the unused shared sender reservation. Discard RTC state on every other reset. Cold boots start a new check schedule. Protect the NVS recovery and pairing records as device secrets. Restoring old counter images or copying active credentials to another board requires new enrollment. Use `HubStation::reset()` for an intentional terminal reset that preserves the signing identity and enrolled repeaters. Keep the two roo_prefs payload collections and their authoritative head collection private. A raw full-flash restore requires a fresh identity and new enrollment.

Applications using the earlier `roo_comms::Hub`, `roo_comms::PairableDevice` or raw `WriteRelay` helpers still select the unauthenticated protocol. Migrate both endpoints to the secure radio classes and enroll them with their pairing keys. The secure station accepts only its versioned radio frames.

## Coverage measurements

The [coverage sensor](examples/coverage_sensor/coverage_sensor.ino) sends 1,000 checked 68-byte reports with fixed sensor values. Pair it like a relay, enter `b` on its serial console, and capture the outcome and elapsed milliseconds for each sample. Run once with a direct link and once for each chain length from one to three. Isolate the intermediate links to eliminate shortcuts. Capture radio traffic to count transmissions and use an external power monitor for awake energy. `ROO_CHECK_BUDGET_MS` defaults to 550 and can be set to 750 for the follow-up profile.

The [December 15 v1 bench](docs/validation/secure_radio/v1/README.md) records 1,000 direct and 1,000 forced one-repeater checks, timer-driven deep sleep, rotation, signed absence after a reset and PIN derivation timings at both work factors. The emulator also covers chains of two and three repeaters. [Measurements and raw traces](docs/validation/secure_radio/README.md)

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
Use the current sibling checkouts of `roo_pb`, `roo_collections`, `roo_transceivers` and `roo_prefs` while the required updates are unreleased. The sleeping example uses `roo_prefs::RetainedPref`.

The generated `src/comms.pb.h` is checked in for Arduino and PlatformIO builds.
Regenerate it from any working directory with:

```sh
ROO_PB_ROOT=/path/to/roo_pb bash proto/generate.sh
```

The default generator path is a sibling `roo_pb` checkout. Generation requires
Python 3.11+ and clang-format. Field storage limits live in
`proto/comms.roo_pb.toml`; device descriptor payloads remain bounded to 128 bytes.

Types live in `roo::comms`
(for example, `roo::comms::Command`). Use getters, setters, and mutable
submessages instead of nanopb fields and union discriminators:

```cpp
roo::comms::Command message;
message.mutable_relay()->set_mask(1);
message.mutable_relay()->set_outputs(1);
station.command(relay_mac, message);
```

Read oneof selection with `contents_case()` and the generated `ContentsCase`
enum. Optional scalar presence uses methods such as `has_outputs()`.
The enrolled header carries the sequence ID. The serialized protobuf contains only application data.

Run the protocol regression tests and compile the examples against a local
`roo_pb` checkout with:

```sh
bazel test --override_module=roo_pb=/path/to/roo_pb \
  --override_module=roo_collections=/path/to/roo_collections \
  --override_module=roo_prefs=/path/to/roo_prefs \
  --override_module=roo_transceivers=/path/to/roo_transceivers //...
```
