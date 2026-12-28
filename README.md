# roo_comms

roo_comms connects sleeping sensors, relay actuators and a home automation hub over ESP-NOW. A terminal pairs directly with its hub once. Powered repeaters can then extend either leg of an exchange by up to three hops.

- The [protocol and architecture specification](docs/secure_radio_protocol.md) defines wire version 1, pairing, delivery, sleep and recovery.
- The [implementation design and plan](docs/design/proposed/secure_radio_protocol.md) tracks the implementation and remaining hardware qualification.

## Choose a role

Include `roo_comms.h` for all three roles or include the header for your board. The public types live in `roo_comms`. Use a single role per radio and run its callbacks on the scheduler task.

| Board | Header | Class | Example |
| --- | --- | --- | --- |
| Sensor or actuator | [device/pairable_device.h](src/roo_comms/device/pairable_device.h) | `PairableDevice` | [Sleeping sensor](examples/sleeping_sensor/sleeping_sensor.ino), [relay](examples/relay_device/relay_device.ino) |
| Hub and transceiver universe | [hub/hub.h](src/roo_comms/hub/hub.h) | `Hub` | [Relay controller](examples/relay_controller/relay_controller.ino) |
| Powered repeater | [repeater.h](src/roo_comms/repeater.h) | `Repeater` | [Repeater](examples/repeater/repeater.ino) |

Prefix each role header with `roo_comms/`. [messages.h](src/roo_comms/messages.h) defines common types such as `Address`, `Descriptor`, `State`, `Snapshot` and `Command`. [DeviceEvents](src/roo_comms/device/device_events.h) handles hardware and membership callbacks. [HubEvents](src/roo_comms/hub/hub_events.h) handles discovery, authenticated observations and command outcomes. The [radio](src/roo_comms/radio) layer supports custom links and storage. Treat [internal](src/roo_comms/internal) as private implementation code.

## Upgrading

- **From the non-secure API**, update both ends and enroll each device using its PIN. The old pairing records, raw sends, `WriteRelay` helpers and unprotected protobuf messages are retired. The familiar `Hub` and `PairableDevice` names now use secure v1 exclusively.
- **From the earlier secure API**, keep your current NVS data and PINs. Move role and message names from `roo_comms::radio` to `roo_comms`. Replace `HubUniverse` with `Hub`, `TerminalEvents` with `DeviceEvents`, `Status` with `RadioStatus` and `Selection` with `PairingSelection`. Call hub operations directly, including `begin()` and `cancelPairing()`. The wire format and existing v1 enrollments are preserved.
- **For explicit timing settings**, replace `check_interval_ms` with `check_interval` and `rotation_days` with `rotation_interval`. Pass `roo_time::Duration` values for these fields, report and command budgets, and binary sensor hold and refresh intervals. Custom links and clock callbacks use the [clock types below](#clocks-and-deadlines). The v1 timestamps and retained sleep checkpoint keep their existing formats.
- **After changing hardware**, a differing descriptor or capability set puts `PairableDevice` in `DeviceState::Incompatible`. The device keeps the old credentials disabled and skips output restoration. Pair again with explicit replacement approval or call `forget()`.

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

The pairing button uses GPIO interrupts and one-shot timers. A press or release must settle for 20 ms. The two-second hold includes that interval. A held button cannot cancel its own pairing request.

### Run a hub

Construct `Hub hub(scheduler, events)` and call `hub.begin()` before running the scheduler. On empty storage, `hub.begin(3)` chooses channel 3 if permitted. Zero selects the first legal channel. An existing installation uses its saved channel. The default storage uses the three collections `roo-v1-hub`, `roo-v1-hub-b` and `roo-v1-hub-h`. A read error stops startup.

Open admission with `hub.openPairing()` after user interaction. In `candidate(selection, profile)`, display the MAC, PIN length, capabilities, role and replacement status together. Keep the exact `PairingSelection` per MAC. Pass it to `hub.approve(selection, digits, length, replace)` only after user approval. On `selectionCleared(mac)`, discard that selection and its partially typed digits. The optional [PairingInput](src/roo_comms/hub/pairing_input.h) helper does this for the trusted serial console in the relay controller. Call `hub.cancelPairing()` to close the window.

Use `hub.getProfile(device, profile)` to choose a command. An accepted `hub.command(device, message)` returns a valid `CommandId`. Match the **whole ID** to `commandFinished()` because sequences can repeat after rotation or replacement. The ID carries the pairing, generation and sequence. A covering report resolves each live goal. A mismatch reports the remaining differing bits. The application decides whether to issue a corrective command.

The `state(device, sequence, snapshot)` callback delivers the complete supported snapshot. Check `snapshot.has_ack` before using `snapshot.ack_id`. The separate `powerStateReceived()` hook also works for unfamiliar roles. `hub.lastOutputs(device)` returns the last durable actuator mask when known, including observations from a previous boot. An empty value means no observation. A zero mask means all outputs were off.

### Poll idle actuators

Background polling is off by default. To refresh relay banks and smart plugs
about once a minute, pass these settings when constructing the hub.

```cpp
roo_comms::HubOptions options;
options.poll_interval = roo_time::Minutes(1);
options.poll_jitter_percent = 20;  // Default.
roo_comms::Hub hub(scheduler, events, options);
```

Each actuator starts at a random time in the first minute. The hub draws a
new delay of 48–72 seconds after each opportunity. Pairing and pending
commands skip a read. Calling `hub.requestUpdate()` still requests all idle
actuators immediately and leaves the background deadlines unchanged. A
membership probe carries no output reading. Only an authenticated snapshot
refreshes the last reading. Match your own command completions by full ID,
since background reads also generate completion events.

Use whole milliseconds from 2 seconds through 24 hours and jitter from 0 to
50 percent. Invalid settings fail `begin()`. Zero interval disables polling
and ignores jitter. A successful read updates persistent journals on both
ends even for unchanged outputs. At one read per minute, budget about 1,440
such updates per day per actuator on each side. See the
[polling design](docs/design/proposed/randomized_actuator_polling.md)
for traffic estimates.

Custom adapters opt in by implementing a read-only
`HubDevice::makeUpdate()`. Direct `HubStation` users supply
`HubEvents::makePollCommand()` instead.

### Serve a hub through roo_transceivers

`Hub` implements `roo_transceivers::Universe` directly. Include `roo_transceivers/remote/server.h` for the server. Keep the hub, channel, executor and event sink alive for the lifetime of the server. Dispatch the channel and executor on the hub task and defer mutations from callbacks.

```cpp
roo_comms::Hub hub(scheduler, events);
roo_transceivers::UniverseServer server(hub, channel, executor);

void setup() {
  if (!hub.begin()) return;
  server.begin();
  hub.requestUpdate();
}

void loop() { scheduler.run(); }
```

Devices retain the `roo` schema, MAC address and existing AHT20, BMP280 and relay port IDs. Remote clients can enumerate terminals, read authenticated snapshots and set relay or plug outputs. A write waits up to 100 ms for local ESP-NOW completion. A timeout leaves delivery uncertain. Only received reports update readings. Refresh requests skip actuators with pending commands and sleeping sensors. Repeaters have no remote ports.

Pass a `HubDeviceFactory` after the hub options to map a custom role to ports. Delegate standard roles to `MakeHubDevice` and return `nullptr` to hide a device. A custom device can send up to 128 bytes per sample and use up to eight masked binary outputs. See the [terminal types](docs/secure_radio_protocol.md#terminal-types) and [factory test](test/radio_hub_test.cpp).

### Run a repeater

Construct `Repeater repeater(scheduler, button_gpio, events)` with a long-lived `DeviceEvents` instance. Call `repeater.begin()` once before starting the scheduler. The repeater listens for the local button, stores its enrollment and checks membership while idle. It forwards only while enrolled as a repeater. Use `repeater.forget()` to stop forwarding and remove the enrollment locally.

### Pairing indicators

`Repeater` and `PairableDevice` share the same pairing signals. Pass a long-lived `MonochromeLedSignaler`, `RgbLedSignaler` or custom `StateSignaler`. The [repeater sketch](examples/repeater/repeater.ino) uses Serial alone by default. Define `ROO_PAIRING_LED` to select an active-high monochrome LED on a separate GPIO.

```cpp
// Use the default NVS store and an LED supplied by the application.
roo_comms::MonochromeLedSignaler signaler(led, scheduler);
roo_comms::Repeater repeater(scheduler, button_gpio, events, nullptr, &signaler);
```

| Event | Indication |
| --- | --- |
| Missing, incompatible, forgotten or revoked enrollment | `signalUnpaired()` |
| Pairing window opens | `signalPairing()` |
| New enrollment succeeds | `signalPaired()` for `pairedDuration()`, then `signalReady()` |
| Valid enrollment restored at startup | `signalReady()` |
| Window canceled or expired | Return to the indication for the stored enrollment |

A missed membership reply leaves the current enrollment intact. The repeater keeps forwarding eligible traffic during the success animation. Application callbacks still run through `DeviceEvents`. Only `PairableDevice` uses `signalReport()` and manages sleep.

## Reporting and sleep

For a sleeping sensor, use `roo_comms::PairableDevice` from `roo_comms/device/pairable_device.h`. It owns local pairing, the secure terminal, ESP-NOW callbacks, receipt timeouts and the single-use sleep checkpoint. Supply a `roo_comms::RgbLedSignaler` or `MonochromeLedSignaler` for pairing indications. The RGB signaler flashes white on local transmission, including retries while waiting for a requested receipt. A missed receipt or local report failure flashes red. Only `ReportResult::Confirmed` establishes hub reception.

Keep a `PairableDevice::Memory` in trusted RTC memory. Pass the descriptor and a state callback to `device.begin()`, then run `scheduler.run()`. Measure on `DeviceState::Ready` and call `device.publishState(reading, done)`. A false return means the report was rejected and no callback will run. For an accepted report, wait for the completion callback before calling `device.sleepFor()`. The device allows due key maintenance to run within the wake budget. `Sent` indicates local completion, `Unconfirmed` indicates a missed receipt, and `Failed` includes local broadcast batch failures. A separate membership probe cannot confirm the report. On `ReportResult::Interrupted`, let the next state transition handle pairing or recovery. See the [sleeping sensor](examples/sleeping_sensor/sleeping_sensor.ino) for a complete sketch.

For a [relay](examples/relay_device/relay_device.ino) or [smart plug](examples/smart_plug/smart_plug.ino), pass `PairableDevice::Options` as the third argument to `begin()`. Set `events` to a long-lived `DeviceEvents` implementing `apply()`. The device keeps the radio on, reconciles saved outputs and checks membership between reports. Use `setLocalOutputs()` for local controls. Sensors can also opt into `always_on`. Set `reports_power` and implement `powerState()` to add supply information at enrollment.

After restoring a compatible actuator pairing, the terminal applies the saved
outputs and automatically sends one State, including when all outputs are off.
The first due membership check normally rides on that report. Setting
`check_interval` to zero still allows the startup report. A missed report
leaves the hub's previous observation intact until the next successful read
or report. Application code need not publish again at startup.

To forget a network, hold the button for two seconds to open pairing, release it, then hold again for five seconds. A shorter second press cancels pairing and keeps the previous enrollment. Calling `forget()` also preserves the PIN. Remove the old entry separately at the hub.

## Advanced station API

For low-level applications, choose a role from `roo_comms::radio`. The abstract `Station` handles common framing, channel validation and event dispatch. Give a terminal or repeater a `PairingStore` for its one local enrollment. Only a hub needs a `Registry` with its recovery identity and member catalog. Both stores use `load(StorageSource::CurrentInstallation)` for the original installation and retain the v1 records. Use `StorageSource::RestoredOrUnknown` to disable traffic when the records may have been rolled back.

| Role header under `roo_comms/radio/` | Station | Callbacks |
| --- | --- | --- |
| `terminal_station.h` | `TerminalStation` | `DeviceEvents` |
| `repeater_station.h` | `RepeaterStation` | `DeviceEvents` |
| `hub_station.h` | `HubStation` | `HubEvents` |

To handle a local button with a station, construct `LocalPairing pairing(scheduler, gpio, memory)`. Call `pairing.begin(blobs)` before Wi-Fi starts and `pairing.listen(station, descriptor, flags)` after `station.begin(descriptor, flags)`. Only a `RepeaterStation` enrolled with a repeater descriptor forwards broadcasts.

For an injected hub, load the registry, start the link and construct `Hub hub(registry, link, events)`. Call `hub.begin()` with no arguments. A standalone `HubStation` also provides `commandAndWait()` for a bounded local wait without a transceiver universe.

Construct `EspNowLink` with a `roo_scheduler::SchedulingService`, call `link.begin()`, then `station.begin(descriptor, flags)` for a terminal or `station.begin()` for a hub. Long range is the default. For standard Wi-Fi rates, use `link.begin(roo_comms::kNormalMode)` and the same `PairableDevice::Options::mode` on all terminals. Dispatch the scheduler with `scheduler.run()`. ESP-NOW receive and transmit callbacks queue work on that task. Each station arms its own one-shot alarm for discovery, retries, timeouts and forwarding. Terminal applications can handle `pairingChanged`, `statusChanged` and `transmitDrained` on `DeviceEvents`. The link supplies the monotonic clock and legal channel range. Call `hub.openPairing()` on the hub or `terminal.openPairing(descriptor, digits, length)` on the device. Keep a single station and storage owner per radio and NVS namespace.

```cpp
// Enroll with one independent temperature probe.
roo_comms::State reading;
reading.mutable_sensor()->add_probe_temperatures_celsius(temperature);
station.publishState(reading);  // Checks on the first reporting wake and every five minutes by default.
```

### Clocks and deadlines

A clock adjustment must leave a pending retry at its original deadline. Use `roo_time::Uptime` for instants on the current boot's monotonic clock, `roo_time::Duration` for intervals and `roo_time::WallTime` for UTC. A custom `Link` uses the same monotonic clock for `now()`, `received()`, `setTimer()` and `timerExpired()`. Cancel the alarm when given `Uptime::Max()`.

| Setting | Default | Example |
| --- | --- | --- |
| `DeviceOptions::check_interval` or `TerminalOptions::check_interval` | Five minutes | `roo_time::Minutes(1)` |
| `HubOptions::rotation_interval` | 90 days | `roo_time::Hours(24 * 30)` |
| Last argument of `publishState()`, `probe()` or `command()` | 550 ms | `roo_time::Millis(750)` |

For a one-minute cadence, pass `TerminalOptions{roo_time::Minutes(1)}` after the events object. Set `check_interval` or `rotation_interval` to `roo_time::Duration()` to disable routine checks or calendar rotation, respectively. Explicit checks, counter maintenance and successor confirmation remain available. Check intervals must fit the retained 32-bit unsigned millisecond field. Budgets must be positive and have a finite deadline.

`Check::Now` and `probe()` request a receipt and restart the interval. Set `TerminalOptions::periodic_probes` on a powered station to check automatically between reports. A changed interval takes effect on the first eligible report after wake.

By default, `EspNowLink` supplies `roo_time::WallTime::Unset()`. A hub with trusted UTC can override `EspNowLink::onFrame` and pass that time to `received()`. UTC lets a restarted hub recover a lost final enrollment reply within its original expiry. When a receipt contains a usable time, the device receives it through `DeviceEvents::hubTime(utc, received_at, elapsed)`. The last argument measures time since the matching attempt. An absent or unusable timestamp still allows a valid receipt to confirm membership. The library never sets the system clock from a receipt.

### Reporting and recovery

A low-level terminal station can send a new reading while an earlier check is pending. The higher-level `PairableDevice` accepts one report at a time. Read `station.endpoint()->status()` after enrollment. `Recognized` means the hub received the checked frame under the current pairing. `Unconfirmed` means the deadline expired. Only a verified `PairingLost` disables the terminal’s enrolled traffic. Use `Check::None` for transmit-only samples. To request an immediate receipt with an explicit budget, call `station.publishState(reading, Check::Now, roo_time::Millis(750))`.

The [sleeping sensor example](examples/sleeping_sensor/sleeping_sensor.ino) sends a synthetic temperature, waits for local ESP-NOW transmit completion and enters timer-driven deep sleep between notifications.

For low-level deep sleep, retain `endpoint->sleepSchedule(link.now())` in RTC memory immediately before sleeping. Uptime restarts at boot, so measure `elapsed` on a clock that continues across sleep. On the expected ESP32 timer wake, call `station.resumeChecks(elapsed, retained)` after `begin()` and before sending. This consumes the checkpoint and resumes the unused sender reservation. Discard the checkpoint on any other reset or if the clock is unavailable or moved backward. Cold boots start a new check schedule.

Protect the NVS recovery and pairing records as device secrets. Restoring old counter images or copying active credentials to another board requires new enrollment. Use `HubStation::reset()` for an intentional terminal reset that preserves the signing identity and enrolled repeaters. Keep the two roo_prefs payload collections and their authoritative head collection private. A raw full-flash restore requires a fresh identity and new enrollment.

## Coverage measurements

The [coverage sensor](examples/coverage_sensor/coverage_sensor.ino) sends 1,000 checked 68-byte reports with fixed sensor values. Pair it like a relay, enter `b` on its serial console, and capture the outcome and elapsed milliseconds for each sample. Run once with a direct link and once for each chain length from one to three. Isolate the intermediate links to eliminate shortcuts. Capture radio traffic to count transmissions and use an external power monitor for awake energy. `ROO_CHECK_BUDGET_MS` defaults to 550 and can be set to 750 for the follow-up profile.

The [December 15 v1 bench](docs/validation/secure_radio/v1/README.md) records 1,000 direct and 1,000 forced one-repeater checks, timer-driven deep sleep, rotation, signed absence after a reset and PIN derivation timings at both work factors. The emulator also covers chains of two and three repeaters. [Measurements and raw traces](docs/validation/secure_radio/README.md)

## Host emulation

Bazel supplies OpenSSL headers and libcrypto through `@openssl//:crypto`. Host builds and downstream emulators need no system OpenSSL development package.

Host builds use the roo_testing Arduino ESP32 profile. The host build also compiles the hardware bench sketch. Actual RF, deep sleep and power measurements require boards. With Bazelisk 1.21
or newer, a plain command defaults to that profile and prints a notice.

    bazel test ...
    bazel test ... --config=asan
    bazel test ... --config=roo_testing_arduino_esp32

The files under `.roo_testing/bazelrc/esp32` are vendored from roo_testing.
Follow their canonical-source headers when refreshing them.

## Protocol buffers

Messages require C++17 and `roo_io` 2.5.0 or newer. Hub adapters use the
descriptor API from `roo_transceivers` 1.4.0. The generated messages need
`roo_pb` unknown-field support and the examples use `roo_prefs::RetainedPref`.
Standalone Bazel builds pin compatible revisions of `roo_pb`, `roo_collections`
and `roo_prefs` in `MODULE.bazel`. Downstream Bazel workspaces must select
compatible revisions in their own root module until those APIs are released.

The generated `src/comms.pb.h` is checked in for Arduino and PlatformIO builds.
Regenerate it from any working directory with:

```sh
ROO_PB_ROOT=/path/to/roo_pb bash proto/generate.sh
```

The default generator path is a sibling `roo_pb` checkout. Generation requires
Python 3.11+ and clang-format. Field storage limits live in
`proto/comms.roo_pb.toml`. A custom descriptor can carry 48 bytes of configuration and a custom state can carry 128 bytes of data.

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
