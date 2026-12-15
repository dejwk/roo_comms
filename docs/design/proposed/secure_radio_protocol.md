# Secure radio implementation design

**Proposed implementation for wire version 1 · 2026-12-14**

The [secure radio protocol and architecture](../../secure_radio_protocol.md) defines the device behavior and wire format. This design maps those requirements to the ESP32 implementation, explains the tradeoffs and gives a [commit plan](#implementation-plan) and [validation criteria](#testing-plan).

## Objective

Let a home automation terminal communicate with its hub across up to three repeaters and periodically verify that the hub still recognizes its pairing. A user can enroll a terminal or add a repeater with a button press and approval at the hub. Let the hub change individual outputs and observe their current state over a lossy radio link.

## Motivation

A greenhouse sensor might wake every five seconds to send a reading, while its owner needs to know within a few minutes when the hub has forgotten it. A useful protocol lets the sensor spend most wakes transmitting briefly, then occasionally listen for an answer it can trust.

## Background

- **Routine monitoring.** A battery-powered greenhouse sensor sends temperature and humidity. Heat from the processor and radio can bias the temperature reading inside a small enclosure. By default, once every five minutes it stays awake after sending so the hub can confirm that the sensor still belongs to the installation.
- **Recovery.** After a normal controller restart the sensor should hear a positive acknowledgment. After an intentional pairing-table reset it needs a distinct answer that tells the user to pair again. A flat repeater battery or a lost radio packet can also cause silence.
- **Coverage and control.** A controller in a house can reach a greenhouse via powered repeaters in a shed and at the greenhouse door. It asks an electrical relay to turn on ventilation and report its output state. The relay's State can reach the hub via a different set of repeaters.

ESP-NOW broadcasts reach listening devices on the same radio channel within range. A radio transmit callback describes local transmission or link-layer delivery. Knowledge of a pairing belongs to the hub. [ESP-NOW delivery semantics](https://docs.espressif.com/projects/esp-idf/en/stable/esp32/api-reference/network/esp_now.html)

The [radio library](../../../src/roo_comms/radio) already implements commissioning, authenticated exchanges, durable journals and forwarding. The [bench results](../../validation/secure_radio/README.md) cover direct delivery and one physical repeater. The [frame parser](../../../src/roo_comms/radio/frame.cpp) still accepts variable data lengths and the [schema](../../../proto/comms.proto) uses implicit presence for relay fields. The [endpoint](../../../src/roo_comms/radio/endpoint.cpp) currently uses separate sequences per kind and correlates each relay write with a specific reply. The proposed protocol combines all snapshots in one State stream. The [examples](../../../examples) take build-time pairing keys, and the [sleeping sensor](../../../examples/sleeping_sensor/sleeping_sensor.ino) starts the radio before preparing its synthetic reading.

## Requirements

- Authenticate the terminal, the hub and their application messages. Keep readings, commands and terminal credentials confidential from repeaters.
- Allow direct communication and paths through one, two or three repeaters in each direction without changing terminal pairings. Bound forwarding and time awake.
- Pair devices with different PIN lengths to one hub within direct radio range. Show the requester’s MAC address and required digit count. Require human approval and support cancellation and recovery from a lost confirmation. Allow an older hub to enroll a device whose application capabilities it does not understand.
- Minimize sensor wake time, radio use and temperature bias from board heating, including when a hub is unreachable.
- Support multi-probe weather stations, contacts and other binary sensors, relay banks and metered plugs. Report the active power source and battery condition and offer approximate wall time without extra radio exchanges.
- Support enrollment and cancellation with one exposed pairing button. Allow the owner to recover a lost pairing key locally over USB-C after disconnecting all power, including batteries. Assume anyone with physical access can read the enclosure label or use the local USB port. Prevent accidental disclosure and keep the key out of remote consoles, logs and radio traffic.
- Distinguish a live hub recognizing the terminal, a live hub reporting that it has forgotten the pairing, and an exchange with no trustworthy answer.
- Let the controller determine which requested outputs match the latest relay snapshot despite missing, duplicated or reordered packets. After a power outage, restore relay outputs with the hub offline and let the hub issue masked writes without first polling the installation.

## Design Overview

A battery sensor can send a new reading while the hub's reply to the previous one is still in flight. Its application needs to know when to turn the radio off, which reading the hub acknowledged and whether a timeout changes the pairing. The [two-repeater example](../../secure_radio_protocol.md#one-exchange-across-two-repeaters) shows how the exchanges overlap.

Keep radio events on one application task. Separate the state that expires with an exchange from the state that must survive a reboot.

| Responsibility | Implementation | Protocol contract |
| --- | --- | --- |
| Local admission and recovery | The device stores its PIN and profile together. The hub checks the [announced format](../../secure_radio_protocol.md#pairing-key-length-and-shorter-pins) against its own minimum. [Station](../../../src/roo_comms/radio/station.h) drives discovery and proof exchange after local authorization. | [On-air pairing](../../secure_radio_protocol.md#on-air-pairing) |
| Confidentiality and forwarding | Use the [frame codec](../../../src/roo_comms/radio/frame.cpp) to round each application frame up to the smallest fitting [allowed size](../../secure_radio_protocol.md#frame-sizes-and-padding) and seal it. A [repeater](../../../src/roo_comms/radio/repeater.h) verifies the group tag and bounds duplicate work without access to the reading. | [Enrolled traffic](../../secure_radio_protocol.md#enrolled-traffic) and [forwarding](../../secure_radio_protocol.md#bounded-multi-hop-forwarding) |
| Independent State and membership | Each [Endpoint](../../../src/roo_comms/radio/endpoint.h) keeps a pending membership check and deadline separate from the latest reading. Only an authenticated response can change membership status. | [Membership checks and reset](../../secure_radio_protocol.md#membership-checks-and-reset-behavior) |
| Command and State | A common [State header](../../secure_radio_protocol.md#state-header) tells the hub which Commands to stop retrying. The role determines how to check the snapshot against each goal. | [Command acknowledgments](../../secure_radio_protocol.md#state-ordering-and-command-acknowledgments) |
| Terminal types and power | Use a [typed descriptor](../../secure_radio_protocol.md#terminal-types) per device. The common State header carries the active source and optional battery voltage and charge. | [Snapshot layout](../../secure_radio_protocol.md#state-header) |
| Wall time | The hub returns an optional UTC sample in its authenticated positive membership reply. | [Time and delay](../../secure_radio_protocol.md#wall-time-in-recognized) |
| Restart and sleep | The [registry](../../../src/roo_comms/radio/registry.h) and journals protect credentials, replay state and relay targets. Retained memory reduces flash traffic on scheduled wakes. | [Persistence](../../secure_radio_protocol.md#persistent-state-and-deep-sleep) and [application delivery](../../secure_radio_protocol.md#application-delivery-and-sleep) |

## Design Details

### Pairing key generation and storage

Use the [pairing key format and lifecycle](../../secure_radio_protocol.md#pairing-key-generation-and-storage) for both terminals and repeaters. Latch a [local recovery request](../../secure_radio_protocol.md#local-recovery-over-serial) before storage or radio initialization. Track a consumed button press separately from the pairing window so a timeout cannot turn a held press into a new request. On boards with BOOT wired to a USB bridge, accept the documented short press on the trusted local port. Keep the readout path separate from logging and remote consoles. For a held-at-power-on request, use the console's open indication or wait for Enter on UART bridges that only report driver initialization.

A batch can share one firmware image. The build chooses a digit count. Each device generates its own PIN. Resolve the profile and PIN together according to the wake reason and the result of the storage read.

1. **Scheduled wake.** A routine report uses the enrollment root. Skip the pairing key lookup entirely, even when its RTC cache is empty. If a local action requests pairing during that wake, reuse the stored profile and digits in retained RTC RAM only after confirming a deep-sleep timer wake and validating the record version, station MAC, profile, digits and checksum. A cache miss defers the NVS read until the key is needed.
2. **Cold boot or requested key missing from cache.** Read one versioned record containing the station MAC, profile and exact PIN digits from a private `roo_prefs` collection in NVS. A valid record repopulates the RTC cache. Discard retained state on reset causes other than the expected timer wake. On a read error, malformed record or MAC mismatch, report a local fault and block commissioning and key display. Preserve any valid enrollment.
3. **First startup.** Only a confirmed missing record permits generation. Draw random bytes with `esp_fill_random()` while a hardware entropy source is active. Apply the [per-digit rejection rule](../../secure_radio_protocol.md#pairing-key-generation-and-storage) until the configured count is complete. Values 0–249 supply 25 equally likely encodings for each digit. On ESP32 use the first Wi-Fi startup for this draw, then turn the radio off before local readout. Check the [SPAKE2 scalar](../../secure_radio_protocol.md#pairing-exchange) once and redraw in the negligible zero-scalar case. Commit the entire profile and PIN record synchronously, then cache and expose the key. If the commit fails, discard the candidate and reread NVS before retrying. Never derive a key from the MAC, boot time or a fleet-wide constant. [ESP-IDF random number generation](https://docs.espressif.com/projects/esp-idf/en/stable/esp32/api-reference/system/random.html)

#### Pairing key length

The [PIN profile](../../secure_radio_protocol.md#pairing-key-length-and-shorter-pins) lets the keypad adapt to each device. Six digits save four keystrokes compared with ten and give a 1 in 1,000,000 chance per online guess. A four-digit device is 100 times easier to guess. Because every enrollment grants the shared forwarding key, the hub decides which profiles it will accept, independently of the role advertised by the device. Both peers prove knowledge of the same [device PIN](../../secure_radio_protocol.md#which-keys-go-over-the-air). On the hub, use the operator's entry for the selected device. The public pairing ID routes frames after enrollment and never serves as a password.

| Proposed build flag | Range | Default | Scope |
| --- | --- | ---: | --- |
| `ROO_COMMS_PIN_DIGITS` | 4–10 | 6 | Terminal or repeater. Select the profile when creating or deliberately replacing a PIN. |
| `ROO_COMMS_HUB_MIN_PIN_DIGITS` | 4–10 | 6 | Hub. Reject shorter PINs during admission, including replacements. |

Reject out-of-range settings at compile time. Apply the constants in the application that constructs the station and provisions the device. Keep the library codec able to read every v1 profile. For example, `-DROO_COMMS_PIN_DIGITS=8` creates eight-digit PINs on new devices that a default hub accepts. A four-digit deployment needs `-DROO_COMMS_PIN_DIGITS=4` on those devices and `-DROO_COMMS_HUB_MIN_PIN_DIGITS=4` on the hub.

The saved profile controls the label, local readout and future Discover messages even after a firmware update. Apply a new device default only on explicit key replacement or confirmed first creation. Raising the hub minimum leaves existing enrollments and their traffic keys intact. Require the current minimum for every new approval.

Represent the PIN as one profile byte plus a bounded array of ten ASCII digits. Replace the numeric conversion in [ParseCode](../../../src/roo_comms/radio/commissioning.cpp) and the four-byte PIN arguments in [Station](../../../src/roo_comms/radio/station.h), [Enrollment](../../../src/roo_comms/radio/enrollment.h) and [SPAKE2](../../../src/roo_comms/radio/spake.h). Check the exact input length and digit range before copying. Use only the active bytes as the password and include the binary profile byte in the [salt](../../secure_radio_protocol.md#key-derivation-and-confirmation). This preserves leading zeros and supports all ten-digit strings, including values above the 32-bit range. Wipe the entire temporary buffer on every exit.

### Discovery time

Target **100 ms per permitted channel** for the [full discovery sweep](../../secure_radio_protocol.md#discovery-and-approval). On 13 channels that gives 1.30 seconds of dwell after the two-second button hold, plus startup and channel changes. The [current scanner](../../../src/roo_comms/radio/station.cpp) uses one second per channel. The [bench data](../../validation/secure_radio/README.md) measure enrolled exchanges and cannot establish the discovery dwell.

Scan all permitted channels in ascending order. Service incoming Ready messages and wait for local transmit completion before retuning. Keep the one-second unicast retry during human approval separate. Stopping at the first response can strand the user at a neighboring hub. Validate the [Discover layout](../../secure_radio_protocol.md#commissioning-frame-layout) and local admission policy before replying Ready. Skip unsupported or disallowed profiles so an ineligible hub cannot make a sweep ambiguous. Report the reason locally without soliciting a PIN.

| Qualification order | Dwell | Dwell for 13 channels |
| --- | ---: | ---: |
| First choice | 100 ms | 1.30 s |
| If 100 ms misses the target | 200 ms | 2.60 s |
| Existing baseline | 1,000 ms | 13 s |

### Candidate lifetime and approval

A device can restart while the operator is entering its PIN. In [Station](../../../src/roo_comms/radio/station.cpp), separate the pending Discover from the approved exchange. The UI owns masked input for the selected MAC, PIN profile and exact descriptor. Replace an unapproved request in place when only nonce D changes. A different profile or descriptor for that selection clears the digits even when the replacement is disallowed. Recheck the selection and hub minimum on the station task at approval. Freeze the exact approved packet, clear the input and keep that exchange isolated from competing advertisements until it finishes, times out or the operator cancels it.

When the exchange ends, release its approval slot and retain the finished D on the candidate until a fresh Discover replaces it or the window closes. Ignore repeats of that finished Discover. Keep the committed step 6 recovery record separate. Verify the device proof against the approved transcript before installing credentials. Follow the [candidate transition table](../../secure_radio_protocol.md#failures-retries-and-replacement) for changes of selection and retries.

#### Devices with unfamiliar roles

The [current station](../../../src/roo_comms/radio/station.cpp) and [registry](../../../src/roo_comms/radio/registry.cpp) require a recognized role. Use the same [descriptor validation](../../secure_radio_protocol.md#descriptor-extensions) during discovery, installation, startup and registry reset. Scan the outer fields before decoding. Require one length-delimited role and allow one `reports_power_state` boolean in either order. Field 1 explicitly declares power reporting. It never selects a role. A generated [oneof accessor](https://protobuf.dev/programming-guides/proto3/#oneof) alone cannot distinguish an unknown selection from an absent one.

The [registry entry](../../../src/roo_comms/radio/registry.h) reserves 64 bytes for the descriptor even when the role uses only six. The transport alone would allow 220 bytes (250 − 30). Raising the fixed slot to 220 would add 156 bytes per member to both the in-memory catalog and each serialized copy, or 4,992 bytes per copy for 32 members. It would also require larger [commissioning buffers](../../../src/roo_comms/radio/commissioning.h) and [transcript storage](../../../src/roo_comms/radio/enrollment.cpp).

Keep the exact length and bytes in the existing 64-byte slot. Validate the framing of an unknown role's embedded message and display its field number. Apply the same restrictions to an unknown binary sensor classification. After approval, restore it as an active member with probe support only. No application dispatch or repeater privileges follow from an unknown role. A later firmware release can decode the original bytes. Only explicitly recognized repeaters survive a terminal registry reset.

### Device capabilities

A smart plug's voltage, power and switch describe one outlet. Two temperature readings on a weather board can come from different chips. Keep these relationships in a single typed descriptor. The hub maps supported values to named sensors and actuators as in the [environmental](../../../src/roo_comms/hub/devices/hub_device_environmental_sensor.cpp) and [relay](../../../src/roo_comms/hub/devices/hub_device_relay.cpp) adapters. Keep the names on the hub.

| Terminal | Implementation |
| --- | --- |
| Environmental sensor | Keep independent temperature probes in installation order, separate from the AHT20 and BMP280 readings. Validate `temperature_probe_count` from 0 to 6, requiring a probe when neither chip is present. Bound the [packed array](https://protobuf.dev/programming-guides/encoding/#packed) to six elements in the [generator settings](../../../proto/comms.roo_pb.toml). |
| Binary sensor | Present the enrolled condition, report each change and schedule the next refresh. For motion and vibration, track the [hold interval](../../secure_radio_protocol.md#environmental-and-binary-sensors) across timer sleep. A new detection replaces the expiry. The last active report alone cannot reconstruct a count of events. |
| Relay | Keep up to eight independent output goals and report all ports together. |
| Smart plug | Present one controllable outlet with its own advertised meter channels. Store cumulative Wh as an integer, independent of the output journal. Use a meter that retains its total or omit that capability. |

An input-only role has no actuator journal or pending Commands. A repeater keeps its infrastructure permissions separate from all four terminal types.

### Command and State streams

Use [`Command` and `State`](../../secure_radio_protocol.md#protobuf-bodies) as the two application messages. The authenticated kind chooses the decoder. Match each oneof field number to its descriptor role. Follow the [protobuf style guide](https://protobuf.dev/programming-guides/style/) with the repository's `kValue` convention for enum constants. Only the two membership replies use a saved check digest.

Use descriptor field 1 for `reports_power_state` and consecutive role numbers starting at 2. Number 15 is simply the highest [single-byte field number](https://protobuf.dev/programming-guides/proto3/). Field 1 costs the same and keeps the common capability visible at the start of the message. There is no cross-message reservation. For future roles the decoder must support multi-byte tags and lengths.

Use the [seven-byte State header](../../secure_radio_protocol.md#state-header) for every terminal. The endpoint supplies `ack_id` from the durable Command cursor, or zero for sensors. The board supplies an optional `power_state` with `on_battery`, optional battery millivolts and an optional percentage. Capture the active supply independently of any battery gauge. Take scheduled measurements during the normal wake, after temperature sampling and before radio startup. A missing measurement must never postpone a transmission.

Encode `on_battery` in bit 7 of byte 26. Seven bits suffice for 0–100% and the unavailable value, so the source costs no extra bytes. Handle the no-report marker `FF FF 7E` before extracting the bit. Deliver an absent `power_state` for that sample. Never infer the supply from battery voltage, battery presence or an earlier snapshot.

#### Sizing Command and State frames

A growing weather station should be able to add temperature probes without increasing the cost of a contact sensor's reports. Choose the [smallest permitted frame](../../secure_radio_protocol.md#frame-sizes-and-padding) after serializing the selection. The table shows representative complete messages. P includes the outer protobuf tag and length. Padding follows the protobuf.

| Payload | Field | P | Unpadded frame | Padding | Frame |
| --- | ---: | ---: | ---: | ---: | ---: |
| `Command.relay` | 3 | 12 | 56 | 0 | 56 |
| `Command.smart_plug`, read / write | 6 | 2 / 4 | 46 / 48 | 10 / 8 | 56 |
| `State.sensor`, one temperature probe only | 2 | 8 | 59 | 5 | 64 |
| `State.sensor`, both chips and one probe | 2 | 28 | 79 | 1 | 80 |
| `State.sensor`, both chips and six probes | 2 | 48 | 99 | 13 | 112 |
| `State.relay` | 3 | 7 | 58 | 6 | 64 |
| `State.binary_sensor` | 5 | 4 | 55 | 1 | 56 |
| `State.smart_plug`, switch only / all measurements | 6 | 4 / 28 | 55 / 79 | 1 / 1 | 56 / 80 |

Six independent readings occupy 24 float bytes and two packed-field bytes. Both chips add 20 bytes, and the outer selection adds two. This yields a 48-byte maximum for the current environmental protobuf. A six-element array keeps storage bounded at 24 bytes of readings plus the count, independently of the installed chips. A plug uses two bytes for the selection, two for its switch, 15 for voltage, current and power and nine for cumulative energy.

The [packet and decryption buffers](../../../src/roo_comms/radio/frame.h) already allow 250 and 206 bytes respectively. Keep the existing [repeater queue](../../../src/roo_comms/radio/repeater.h) independent of the application schemas. All v1 implementations recognize the entire size table. A repeater can forward a future role before the hub has a decoder. Frame length can reveal approximate payload size, including a change in the number of available readings.

First validate the public kind and permitted total size in the shared parser. After authenticating at the endpoint, read the outer tag and length within the available space. Verify the [smallest fitting size, presence and padding](../../secure_radio_protocol.md#decoding-and-future-extensions) before dispatch. Never infer the end of the protobuf by trimming zeros. Skip compatible optional State extensions within the frame bound. Reject unknown operations. Verify the role, acknowledgment and `power_state` before committing any observation or resolving Commands.

#### Ordering and acknowledgment

Allocate new IDs for kinds 1–4 from one local counter per pairing in [Endpoint](../../../src/roo_comms/radio/endpoint.cpp). Keep per-kind encryption keys and separate receive cursors for Command, State and MembershipProbe. UnknownPairing echoes the checked ID. Receiving a hub membership reply never advances the terminal's Command cursor. Initialize the two send cursors and all receive cursors locally to zero under new keys. No seed travels in Enroll. The first hub packet might be Recognized. Only a processed Command can change the terminal's `ack_id`.

#### Providing wall time

A sleeping device already listens for Recognized on checked wakes. Carry [Unix milliseconds](../../secure_radio_protocol.md#wall-time-in-recognized) in that encrypted reply. The timestamp increases the reply from 44 to 52 bytes and costs 2,304 additional payload bytes per day on a direct link at 288 checks per day. No extra transmission or receive window is required. Reuse the trusted UTC input of [Station](../../../src/roo_comms/radio/station.h) for the packet being processed. Pass zero when the clock is unavailable.

Keep a 64-bit monotonic send time beside each saved check digest until the original deadline. This costs up to 24 extra bytes for a three-attempt probe and eight for a checked State. Match the attempt before computing elapsed time. Complete membership first, then offer a nonzero sample to the application. Keep time estimates separate from the durable registry, the replay journal and the monotonic timer used for `recognizedAt()`. Do not let a received value become the trusted UTC input for enrollment recovery.

#### Publishing State

On a relay or smart plug, serialize Commands, local actions and snapshot capture on one task. The durable Command cursor supplies `ack_id`, including for a read. Complete any pending output application before capturing the current outputs and cursor together. A change in the meter readings or a local switch action preserves the cursor. An eligible duplicate of the latest Command triggers a fresh State with the same `ack_id` and a new State sequence at attempt zero. No historical snapshot or Command digest needs storage.

For a [smart plug](../../secure_radio_protocol.md#smart-plugs), map an absent `on` to a read and a present value to an absolute write of bit 0. Keep the original presence on retries. The endpoint builds the switch value from the applied target and attaches available meter readings. A standalone measurement change can produce a fresh State without any pending Command.

#### Tracking outstanding Commands

Each accepted State can resolve several Commands. For example, [State 103](../../secure_radio_protocol.md#evaluating-acknowledged-state) reports port 2 ON after Command 40 for port 1 was lost. The hub can see that port 1 still needs attention without waiting for a separate timeout.

Keep at most one live goal per output bit and one pending read per pairing. Group bits from the same Command in one entry. Once successfully enqueued, a new write removes its selected bits from older entries and disables retransmission of any partially superseded Command. Retire a fully superseded entry immediately. A newer read replaces the pending read without superseding writes. A failed enqueue leaves earlier goals intact.

| Pending entry | Purpose |
| --- | --- |
| Command ID, original mask and outputs | Reproduce an unchanged retry under the next attempt. |
| Remaining mask | Track bits still controlled by this goal. Keep the original mask for distinguishing a read. |
| Monotonic start, budget and attempt | Bound retries and close the operation exactly once. |

An eight-port relay needs at most nine live entries. With a 64-bit start time, four 32-bit values (ID, original mask, outputs, remaining mask), a 16-bit budget and an 8-bit attempt, that is 27 bytes of fields per entry before alignment. Allocate this storage on the hub only for controllable terminals. A plug needs just two entries, one write and one read. A single pass over the entries suffices per new State.

The hub authenticates each State independently, then commits the [newest valid snapshot](../../secure_radio_protocol.md#state-ordering-and-command-acknowledgments) and cursor before exposing them. Bound `ack_id` by the working hub send cursor, initialized on a cold boot to the previous reservation end. Never copy a received `ack_id` into the send cursor. A delayed checked State can still earn Recognized without changing the saved snapshot or resolving a Command.

For each live Command with `command_id <= ack_id`, stop retries and compute `different = (state.outputs ^ command.outputs) & remaining_mask`. For a plug use bit 0 for both the requested and reported `on` value. A read or a write with no differing bits is satisfied. Otherwise report the difference to the controller. A late State updates the display if newer, even after the Command has expired. It cannot change a closed outcome.

#### Independent actuator and hub restarts

Keep the complete relay or plug output target and last processed Command ID (`ack_id`) in one terminal NVS journal record. On startup, validate the record and restore the target through [`restoreOutputs()`](../../../src/roo_comms/radio/endpoint.cpp) without waiting for radio service or hub contact. Apply a masked write against the terminal's own target. A power cut after commit but before application leaves the new target available for boot recovery.

After validating its local journals, the hub can issue a new masked write as its first transmission. The restored hub snapshot is only a last known observation. Never synthesize a whole-device write from that snapshot or reissue an interrupted Command automatically. See the [two-port example](../../secure_radio_protocol.md#relay-state-ordering).

Corrections belong to the controller. When policy still requires a change, issue a new Command with a fresh ID and mask limited to the differing bits the application still owns. Bound corrective writes and honor local overrides. Ordinary transport retries always preserve the original ID and body.

### ESP32 cryptography and SDK responsibilities

| When | Operations and ESP32 support |
| --- | --- |
| Each State, Recognized, Command or MembershipProbe | AES-128-GCM protects a small body. HMAC-SHA-256 covers the complete packet for forwarding. ESP-IDF provides these primitives through Mbed TLS. Hardware AES and SHA acceleration are configurable on ESP32, C3 and S3. Acceleration of an entire GCM or HMAC operation depends on the target, backend and message length. Cache the HKDF-derived traffic key while its pairing is active. |
| Each forwarded attempt | A repeater verifies one HMAC, hashes the immutable bytes for duplicate suppression, and produces one HMAC when forwarding. It uses no terminal root or public-key operation on this path. |
| Key generation and enrollment | P-256 arithmetic and PBKDF2-HMAC-SHA-256 are available through Mbed TLS. Check the [SPAKE2 implementation](../../../src/roo_comms/radio/spake.cpp) against RFC 9382 test vectors. Matter's SPAKE2+ is a different wire protocol. The 10,000-iteration password derivation runs at key generation and enrollment, outside routine reporting. |
| Pairing lost | The hub signs an UnknownPairing reply with Ed25519. The device verifies one for a matching pending check. Espressif distributes an ESP-IDF libsodium port providing signing and verification. Positive membership checks use symmetric authentication. Filter unrelated replies before signature verification and bound verification work per pending check. |

#### Cost of pairing

The [10,000-iteration setting](../../secure_radio_protocol.md#key-derivation-and-confirmation) sets the work required to derive the password scalar. [PBKDF2](https://www.rfc-editor.org/rfc/rfc8018.html#section-5.2) with HMAC-SHA-256 produces 32 bytes per block. The 48-byte output requires two blocks, hence **20,000 HMAC evaluations per derivation**. A terminal that generates its key and pairs once normally performs two derivations, one for each step. An ordinary reboot with the key already stored performs none.

Doubling the count roughly doubles derivation work for both peers and for anyone computing a candidate scalar. It leaves the PIN space and the success probability of an online guess unchanged. Under SPAKE2's assumptions a passive recording supplies no offline test for PIN guesses. The physical pairing action and explicit approval limit online attempts. Both peers must use the same count to derive the same scalar. [RFC 9382](https://www.rfc-editor.org/rfc/rfc9382.html#section-3.2) recommends a memory-hard function. PBKDF2 trades that resistance for bounded working memory on the device.

| Trigger | Permitted work |
| --- | --- |
| Local creation of a pairing key | Derive the scalar once per generated candidate to check for zero. |
| Device pairing | At most one derivation per deliberate pairing attempt, after hub selection. |
| Hub pairing | At most one derivation per explicit approval. |
| Discovery traffic at the hub, repeated packets, routine reports and timer wakes | No password derivation. Reuse the saved response for retransmissions. |

A received Ready can trigger the device's one derivation during an operator-opened window. Consume that allowance before starting the work. On failure require a fresh local action. Bound discovery entries, callback queues and Ready replies independently. A burst of Discover packets can still consume airtime and scheduling time. Keep expensive cryptography off the radio callback task.

Measure the exact 48-byte derivation separately from point arithmetic, discovery and keypad entry on ESP32-C3. Record median and p95 elapsed time, charge at the battery, and the longest gap in radio servicing during an approval. A derivation lasting 250 ms at an illustrative 100 mA costs 0.0069 mAh. Measure actual charge on the target board.

#### Routine traffic

The expected small cost for routine reports is an engineering estimate. Measure incremental firmware size, peak heap and stack, and seal/verify time on the smallest supported terminal. Measure energy from wake through confirmation on the actual radio profile. Record pairing and signed rejection separately so their public-key costs do not distort the periodic-report figure. [ESP-IDF Mbed TLS](https://docs.espressif.com/projects/esp-idf/en/stable/esp32c3/api-reference/protocols/mbedtls.html) · [Espressif libsodium](https://components.espressif.com/components/espressif/libsodium) · [Matter cryptography configuration](https://github.com/project-chip/connectedhomeip/blob/master/config/common/cmake/Kconfig)

**ESP-NOW provides the radio transport.** Native ESP-NOW offers CCMP for unicast when peers share a local master key (LMK). Initial discovery has no such shared key, and native ESP-NOW does not encrypt broadcasts. After pairing, encrypted unicast would protect a known immediate neighbor. This network broadcasts so a terminal can reach any nearby repeater, while only its hub can read a report or authorize a command. The wire profile therefore uses application-layer security on every path. The optional higher-level Espressif ESP-NOW component also offers group security, forwarding and ACKs. Its group credential and transport ACK do not establish which hub accepted a particular terminal's membership check. [ESP-IDF ESP-NOW security](https://docs.espressif.com/projects/esp-idf/en/stable/esp32/api-reference/network/esp_now.html#security) · [Espressif ESP-NOW component](https://docs.espressif.com/projects/esp-now/en/latest/esp32/api-reference/espnow/espnow.html)

### Persistent state and deep sleep

The [persistence rules](../../secure_radio_protocol.md#persistent-state-and-deep-sleep) distinguish reusable settings, a single-use checkpoint and authoritative durable records. On ESP32 use RTC RAM for retained copies and NVS for durable data. ESP32 boot-relative microseconds restart after deep sleep. [ESP-IDF timer](https://docs.espressif.com/projects/esp-idf/en/stable/esp32/api-reference/system/esp_timer.html#obtaining-current-time) Record elapsed sleep separately so the check schedule can resume on the new boot clock.

Replace the per-kind sender reservations in [Journal](../../../src/roo_comms/radio/endpoint.h) with one 32-bit high-water mark per local pairing. Use one working cursor in `Endpoint` and checkpoint it in `SleepSchedule` after the last send of any kind. Bind the checkpoint to the active pairing and the validated journal reservation. On a hard reset, start the working cursor at the durable high-water mark. The next allocation commits a new block before encryption. A missing or invalid journal for an existing pairing must never initialize an empty counter. Follow the [hard-reset rules](../../secure_radio_protocol.md#sequence-reservations-and-hard-resets).

#### Sequence exhaustion

Use a wider intermediate for the reservation end and test for exhaustion before incrementing a 32-bit cursor. Announce the [last block](../../secure_radio_protocol.md#sequence-exhaustion) locally, including on startup when the durable end is already at maximum. Surface exhaustion separately from pairing loss. Check the ability to publish State before committing a new remote output change. Replace the pairing through the existing approval path, invalidate old pending work and retain the output target.

At one new ID per second the full range lasts about 136 years. At ten per second it lasts about 13.6 years. Skipped reservations also count. A sensor that discards the rest of a 256-ID block on every five-second wake would reach the last block in about 2.7 years. Checkpoint reuse on a valid timer wake matters even at low traffic rates.

For a sensor publishing only State at five-second intervals, a full 256-number block lasts 21 minutes 20 seconds. A thousand such reports take four sender reservations from a fresh pairing. With two-bank witnessed records each reservation commits two blobs, one payload and one head. A terminal receiving a positive membership reply needs no extra durable write. The hub's durable incoming replay cursor has a different write load. At one accepted reading every five seconds, the hub makes 17,280 logical receive commits per terminal per day, in addition to its outgoing reservations. The two-bank backend writes two blobs per commit. Size the hub journal for the aggregate rate, wear leveling and garbage collection. A higher-endurance journal such as FRAM, or a transactional database on a gateway, can implement the same persistence interface. Physical sector erases and logical commits are different measurements.

#### Retained sensor settings

A sleeping sensor reads its sampling and membership-check intervals on every reporting wake. Use [`roo_prefs::RetainedPref<uint32_t>`](https://github.com/dejwk/roo_prefs/blob/main/doc/programming_guide.md#caching-preferences-across-deep-sleep) for each setting. A cached value or confirmed absence saves a storage lookup. The application supplies memory that survives sleep. On ESP32, keep the preference objects in working RAM and place their caches in RTC RAM. Together they occupy 16 bytes on ESP32-C3.

```cpp
#include "esp_attr.h"
#include "roo_prefs.h"

using Interval = roo_prefs::RetainedPref<uint32_t>;
RTC_DATA_ATTR Interval::Cache sample_cache{};
RTC_DATA_ATTR Interval::Cache check_cache{};

roo_prefs::Collection settings("sensor");
Interval sample_ms(settings, "sample_ms", sample_cache, 5000);
Interval check_ms(settings, "check_ms", check_cache, 300000);

void PrepareSettings(bool trusted_timer_wake) {
  if (!trusted_timer_wake) {
    sample_cache = {};
    check_cache = {};
  }
}
```

Call `PrepareSettings` at startup even on boots that skip reporting. Pass `true` only after verifying a deep-sleep reset, a timer-only wake and intact retention. Clear the affected cache after an external write, migration or erase. Route normal changes through the owning preference and check the return value of `set()` or `clear()`. Both operate synchronously. A failed update invalidates that cache.

After sampling, with the radio off, read `sample_ms.get()` to schedule the next sample and pass `check_ms.get()` to [`Station`](../../../src/roo_comms/radio/station.h) before restoring the check schedule. Reject zero when setting the sampling interval and fall back to 5,000 ms if a stored interval is zero. A zero check interval selects [manual checks](../../secure_radio_protocol.md#membership-checks-and-reset-behavior). On a read error, `get()` supplies the default for this access and retries on the next access. The single-use checkpoint carries the previous check interval so [`resumeChecks()`](../../../src/roo_comms/radio/endpoint.cpp) can detect a change while preserving a valid sequence cursor.

#### Durable protocol records

Pairing and replay decisions require explicit storage status. A retained preference trusts its cached value and `isSet()` returns false for both absence and read failure. Use checked blob operations in a [`roo_prefs::Transaction`](https://github.com/dejwk/roo_prefs/blob/main/doc/programming_guide.md#transactions) for the pairing key, registry and journals. Distinguish a missing key from an error. The ESP32 NVS backend commits each blob synchronously. Keep coupled fields in one atomic record and confirm the commit before using a reserved counter or applying an actuator target. Store the hub's latest State sequence, logical relay or plug output bits and acknowledged Command ID together. Restore them before accepting traffic. Reset both endpoints' stream cursors and acknowledgment history only under a new pairing.

**Pairing key.** Store the [pairing key record](#pairing-key-generation-and-storage) as 22 packed bytes in NVS and its RTC cache. Use one byte for the version, six for the station MAC, one for the profile, ten for the PIN buffer and four for the checksum. Zero-fill unused bytes with `0x00`. Validate the active bytes as ASCII digits, including `0x30` for zero, and require zero padding. Validate the stored profile against the v1 range independently of the current build default. Invalidate retained copies before replacement or erase. Refill them only after a validated durable read or successful commit. Protect retained secrets from dumps and diagnostics.

**Freshness and supported restores.** Implement the [restore rules](../../secure_radio_protocol.md#storage-freshness-and-restores) with [WitnessedBlobs](../../../src/roo_comms/radio/registry.h). A normal boot trusts only the current installation's in-place, exclusive durable head records. Each head selects one of two payload slots and contains its SHA-256 digest. Commit the new payload to the inactive slot first, then atomically replace the head. Validate the selected identity, catalog and each active journal before enabling the radio station. Restoring an older payload backup is supported only against independently retained current heads. A mismatch suspends service. Treat an unreadable head as an error. When supplying a snapshot of unknown freshness, select `Registry::Source::RestoredOrUnknown` and remain offline. The stock ESP32 profile offers no monotonic anchor outside flash. Rolling back or cloning the entire flash, heads included, is unsupported and cannot be detected from those bytes.

### Energy efficiency and temperature accuracy

For a sensor reporting every five seconds, saving 10 ms of radio-on time on each wake removes almost three minutes of radio operation per day. Heat from one transmission can persist until the next sample. Minimize both the work before sampling and the total heat generated over many cycles.

1. **Sample first.** Leave Wi-Fi off. Start a single sensor conversion as early as its power-up and settling requirements permit. Sleep the processor or do only essential low-power work during conversion. Capture the reading before radio startup, lengthy computation or Serial output. Return the sensor to standby as soon as the conversion completes.
2. **Prepare with the radio off.** Read the [sensor settings](#retained-sensor-settings), restore the [checkpoint](../../secure_radio_protocol.md#restoring-a-checkpoint), check enrollment and counter safety, and assemble the reading. Reserve another counter block only when needed. Skip discovery, channel scans, access-point association, key generation and pairing computations on ordinary enrolled wakes. Keep diagnostic output and indicator LEDs off. An unpaired sensor waits for local commissioning with the radio off.
3. **Transmit once.** Start ESP-NOW on the stored channel immediately before sending. If a check is due, enable reception before transmitting and set the flag on the same report. On an unchecked wake, stop the radio as soon as local transmission completes. A successful enqueue alone is too early. On a checked wake, stop as soon as transmission completes and a verified answer arrives, or at expiry. The 550 ms receive budget is a ceiling. Unrelated frames and duplicate copies never extend it.
4. **Return to sleep.** Bound local startup and transmit completion with a hardware-specific watchdog so a missing callback cannot leave the radio powered indefinitely. On local failure, shut down the radio, abandon the consumed sequence and try a fresh sample at the next scheduled wake. Silence leaves membership unconfirmed. When the [button wake rules](../../secure_radio_protocol.md#discovery-and-approval) permit sleep, save the checkpoint after the last send and schedule sleep for the time remaining until the next sample. Skip missed periods to avoid a burst of catch-up transmissions. Retain only the RTC memory and wake sources needed by the application. [ESP-IDF sleep modes](https://docs.espressif.com/projects/esp-idf/en/stable/esp32/api-reference/system/sleep_modes.html)

**Five-minute example.** With five-second sampling and the default interval, the sensor requests a receipt on report 1 and again on report 61. The other 59 reports in each cycle finish after local transmission. This reduces scheduled receive windows from 1,440 to 288 per day compared with a one-minute interval. An unreachable hub costs at most 550 ms per five-minute cycle in reply waiting, about 0.18% of the cycle. This excludes boot, measurement, radio startup, transmission and shutdown. A hub registry reset just after a successful check can take about five minutes to discover, plus any delay until the next report. Lost packets can extend that delay.

**Qualification.** Measure elapsed wake time, radio-on time and charge per cycle at the battery supply for unchecked reports, successful checks and timeouts. Record cold boots and reservation-boundary wakes separately. At the default interval, compare the charge for 59 unchecked cycles and one checked cycle over five minutes, including sleep. Choose the lowest-energy radio configuration that meets the [delivery target](#testing-plan) at the intended coverage limit. Lower transmit power can cost coverage and increase time spent waiting for missing replies.

To quantify self-heating, run the assembled enclosure beside an independent temperature reference in stable ambient conditions. Compare the steady-state sensor-minus-reference offset with the radio disabled, with normal traffic, and with an unreachable hub at the same sample cadence. Require the additional bias to fit the application's temperature error budget. If heat persists across wakes, improve thermal separation from the processor, regulator and antenna area or lengthen the sample interval and repeat the test.

## Proposed API

Use [Station](../../../src/roo_comms/radio/station.h) and [Endpoint](../../../src/roo_comms/radio/endpoint.h) on one application task. The sketch supplies the device key and wake information. The protocol library remains independent of the GPIO layout and the placement of retained variables.

- **Commissioning.** Pass the saved profile and exact PIN to `openDevice()`. Configure the hub minimum when constructing `Station`. After `openHub()`, `StationEvents::candidate(device, descriptor, pin_profile, replacement)` supplies the input format. Show the expected digit count, preserve leading zeros and wait for an explicit approval. Pass the displayed MAC, profile, descriptor and exact digit string to `approve()`. Reject a stale selection or policy mismatch before starting an exchange. Route cancellation to `cancel()`.
- **State.** Pass the check interval in milliseconds to the station constructor. Use `publishState()` with `EnvironmentalSensorState` or `BinarySensorState` and `Check::None`, `Check::IfDue` or `Check::Now`. Submit local output changes through `setLocalOutputs()`. The endpoint supplies the switch state and Command cursor. Provide optional readings through `StationEvents::powerState()` and `StationEvents::plugMeasurements()` from already sampled data. On the hub, `StationEvents::state(device, sequence, ack_id, power_state, state)` publishes each accepted snapshot, with or without a pending Command.
- **Command.** `command()` accepts a device, a Command matching its relay or plug role and a time budget, returning the assigned ID on enqueue or zero on local failure. `StationEvents::commandFinished(device, id, outcome, remaining_mask, different)` reports a single outcome for each tracked ID while the station runs. For a read or a fully superseded write, `remaining_mask` is zero. A nonzero `different` identifies the bits still mismatched. Callbacks run on the station task. Defer follow-up Commands until callback dispatch finishes.
- **Membership.** Call `probe()` for a standalone check. Use `endpoint(device)->status()` for membership status and `recognizedAt()` for the latest positive check in this boot. A State acknowledgment never sets this time. Keep servicing the station while a check is pending.
- **Clock.** Supply UTC milliseconds or zero to `Station::receive()`. The device receives `StationEvents::hubTime(utc_ms, received_at_ms, elapsed_ms)` at most once for a successful check with time. For a clockless hub, a valid Recognized confirms membership and updates `recognizedAt()` without invoking `hubTime()`. The default callback ignores the sample.
- **Sleep.** Save `Endpoint::sleepSchedule()` after the final transmission. On a trusted timer wake, call `Station::resumeChecks()` once after `begin()` and before sending.

| Command outcome | Meaning |
| --- | --- |
| `Satisfied` | A covering State arrived in time and satisfies the read or all remaining requested bits. |
| `Mismatch` | A covering State arrived in time and some remaining bits differ. |
| `Superseded` | No requested bits remain, or a new read replaced this read. |
| `Unconfirmed` | The deadline passed without a covering State. The actual outcome is unknown. |
| `LocalError` | A local error prevented completion. |

For a two-port controller, submit a `RelayCommand` with `mask = 1` and `outputs = 1` to turn on port 1. Save the returned ID. Update the display on every `state()` callback. Clear the pending indicator for that ID in `commandFinished()`, even if the remaining difference requires a new decision. An endpoint restart discards pending callbacks and goals.

For a smart plug, set `on` explicitly to false to switch it off. Leave the field absent to read. A hub can show 0 W while the switch is ON. Display the switch position from the boolean even in that case.

## Implementation Plan

Follow the [C++ authoring guidance](../../../.github/instructions/general-cpp-code-authoring-instructions.md). Each row is one proposed commit. Include its tests and any affected example or usage documentation in the same commit. For behavior already covered, extend the existing tests where coverage is missing.

| Proposed commit | Deliverable and validation |
| --- | --- |
| Define Command and State codecs | Generate the commented schema with matching role numbers and `kValue` enum constants. Test fixed membership layouts, selection presence, explicit zeros, wrong roles, power and acknowledgment fields and full and sparse readings. |
| Support common application frame sizes | Implement the [size table](../../secure_radio_protocol.md#frame-sizes-and-padding) in the shared codec. Add independent fixtures just below, at and above each boundary. Test overlong varints, oversize bodies, unnecessary padding, nonzero padding, a valid final zero and a future role with a two-byte tag and length. Update the radio examples. |
| Share one sender sequence across kinds | Update the journal, allocator, authenticated header, membership digests and sleep checkpoint together. Interleave message kinds across a reservation boundary, reboot each endpoint independently, and check that no allocated ID is reused. Test interrupted reservations, missing journals, the shortened final reservation, use of the last ID, reboot with no IDs left and fresh enrollment. Verify that neither wrap nor unsafe remote output changes occur at exhaustion. |
| Encode the PIN profile in Discover | Update the commissioning codec, stored transcript and fixtures for the [new offsets](../../secure_radio_protocol.md#commissioning-frame-layout). Test all seven profile bytes, an absent byte, reserved codes, wrong lengths and a 94-byte maximum Discover. Verify unchanged Ready and Invite layouts. |
| Bind PIN length and digits to SPAKE2 | Replace the integer PIN conversion, update the derivation and wipe temporary buffers. Verify the [six-digit test vector](../../secure_radio_protocol.md#key-derivation-and-confirmation), leading zeros, ten nines and rejection of wrong lengths or non-digits. Change only the profile in a saved Discover and verify that confirmation fails. |
| Persist a per-device PIN and profile | Add the build default, checked NVS record and RTC copy to the device startup path. Exercise first boot, rejected random bytes, interrupted commits, read errors, cache damage, a new firmware default with an existing label, explicit key replacement and timer wakes with zero pairing key reads using emulated NVS. |
| Add local pairing key recovery | Wire readout into the terminal and repeater examples and document the procedure in the README. Test USB-C power-on with batteries removed in paired, unpaired and lost states, plus the development-board BOOT fallback. Verify exact width and leading zeros at each length. Check early release, one readout across a held press and timer wake, UART readiness via Enter, console timeout and immediate startup with the button released. Check that normal boots, USB attachment during operation, sleep wakes, pairing, cancellation, remote consoles and hub logs never emit the key. |
| Handle pairing presses across sleep and cancellation | Update the button handling and hub approval examples. Test short release, a press spanning a scheduled sleep, pairing at two seconds and cancellation on a fresh press. Hold through timeout, wake on release and pair again before the next timer wake. Verify no wake loop. |
| Enforce local PIN policy and preserve input across restarts | Connect the hub minimum to Ready, candidate filtering and approval. Update keypad and terminal examples with both build flags. Check mixed lengths, default and lowered minima, compile-time range errors, a changed profile during entry, a stale UI approval and preservation only across a nonce change. Check one exchange per approval and no automatic fallback. |
| Accept future roles without granting application permissions | Share the descriptor validator across admission and restore. Test the six- and eight-byte sensor descriptors, `reports_power_state` in either order, an unknown binary classification, a 64-byte unknown role, authenticated round trip, restart, standalone probe, terminal reset and later recognition. Reject empty, truncated, duplicate, malformed and 65-byte descriptors. |
| Verify discovery and approval recovery | Exercise discovery with zero, one and two ready hubs, missed advertisements and an unexpected responder. Cover SPAKE2 vectors, leading zeros, all zeros and all nines at each width, MAC substitution, failed confirmation, channel discovery, lost-confirmation retries and reset-safe storage. Exercise a 30-second pause during keypad entry followed by a lost first Invite. Verify that approval remains usable, the hub resends the same Invite and duplicates cannot extend a deadline. Verify that even the sole visible candidate must complete key confirmation before enrollment. |
| Qualify the 100 ms discovery sweep | Run 1,000 sweeps per profile with one hub and two hubs on different channels, under idle and busy conditions at the intended range limit. Require detection of the intended hub in at least 99% of single-hub sweeps and both hubs in at least 99% of two-hub sweeps on every profile. If necessary test the [longer dwells](#discovery-time) in order. Retain the first passing dwell and report any failure even at baseline. |
| Bound and measure pairing work | Count derivations on both peers through duplicate traffic, failed confirmation and repeated sweeps. Verify the [per-action limits](#cost-of-pairing). Measure 100 derivations on ESP32-C3, then repeat approval while servicing an existing terminal. Check the ordinary delivery target during enrollment. |
| Verify membership checks across sleep and reset | Verify five-minute, custom and manual-only schedules across deep sleep. Exercise piggybacked and standalone probes, a lost return packet, reset classes, invalid replies and signing limits. Document sleep outcomes. |
| Share wall time on membership checks | Connect the UTC input and sample callback, and update the sleeping example. Test zero time, a delayed first attempt after a retry, an expired reply, a modified timestamp, no second callback and a wall-clock jump without deadline or journal changes. |
| Report `power_state` on State | Add the optional provider and display the active supply and battery readings in the hub example. Switch from external power to a backup battery and back with unchanged readings. Test both sources without a gauge, voltage alone, 0% and 100%, unknown source, undeclared reports, all 256 source and charge encodings, and unchanged wake counts. |
| Publish environmental and binary snapshots | Extend the sensor examples and hub adapters. Check all chip combinations with six independent temperature probes, an unavailable middle probe, rejected overflow, open and closed contacts, a retriggered motion interval, timer wake and periodic recovery from a missed change. |
| Verify forwarding through three repeaters | Exercise the repeater example and extend topology tests for chains, loops, diamonds and different return paths. |
| Publish acknowledged relay State | Update the terminal endpoint, output journal and relay example. Verify `ack_id = 0` on enrollment, durable reads and writes, local changes, stale Commands, duplicate attempts and the [lost State followed by a local change](../../secure_radio_protocol.md#retries-and-local-changes). Verify that every emitted State uses attempt zero. |
| Resolve live Command goals from State | Update the hub endpoint, callbacks and controller example. Cover disjoint and overlapping Commands, supersession, partial mismatches, bounded corrections, late packets, independent membership checks and expiry. Exercise all nine entries on an eight-port relay. |
| Add switched outlet metering | Reuse the single-output journal and add a plug example and hub adapter. Check a read versus explicit OFF, local action, retry, every subset of meter capabilities, zero load with the outlet ON, missing readings, a full energy counter and recovery of the meter total after power loss. |
| Restore relay outputs independently of the hub | Cut power before and after the terminal's NVS commit and before output application. Boot with the hub offline. Run the [two-port example](../../secure_radio_protocol.md#relay-state-ordering) with a stale hub snapshot, verify that the first hub transmission is a masked write and check that the other port stays ON. |
| Cache sensor settings across deep sleep | Update the [sleeping sensor](../../../examples/sleeping_sensor/sleeping_sensor.ino) to use both caches. Raise the roo_prefs minimum in [Bazel](../../../MODULE.bazel) and [PlatformIO](../../../library.json) from 2.0.4 to a release containing [RetainedPref](https://github.com/dejwk/roo_prefs/commit/086d69bcf4c6653461e59b46a892cb567562251c). Verify zero NVS lookups for warm settings and a fresh lookup on first use after cold boot, button wake or failed update. Change the check interval and verify that the validated sequence cursor survives. |
| Minimize sensor radio-on time and self-heating | Update the sleeping sensor example and test sample-before-radio ordering, immediate shutdown after completion, a missing callback and an offline hub. Check the wake sequence with radio and sensor traces. |
| Qualify delivery, power and storage endurance | Run the [physical measurements](#physical-qualification) and [thermal tests](#energy-efficiency-and-temperature-accuracy). Publish results and the exact device and radio configuration alongside the existing bench data. |

## Testing Plan

### Interoperability and fault injection

Use the [host radio tests](../../../test) to compare implementations against the specification and exercise failures at the boundaries between components.

- **Wire compatibility.** Check interoperable byte fixtures for pairing steps and all five enrolled message kinds. Compile the proto3 definitions and verify both directions with independent codecs. For Command and MembershipProbe check all 12 valid hop/attempt combinations and reject the other 244 byte values. For State accept only the four hop values with attempt zero. Check that unknown kinds never reach a handler or forwarding queue. Forward a 208-byte State from a future role through an older repeater and verify that an unsupported hub can still handle a standalone probe. Check that a known role retains its original meaning when optional State fields are added. For each attempt, verify that forwarding preserves the nonce and the endpoint-authenticated header. Verify rejection under a different local network ID, check the eight-byte forwarding-tag truncation, and exercise an active pairing-ID collision during enrollment. Verify failure of endpoint authentication when immutable fields change even with a valid group tag.
- **Mixed PIN profiles.** Pair six- and eight-digit devices to one default hub. Include a shorter profile at a hub with an explicit lower minimum. Check that the selected profile reaches confirmation unchanged, that a disallowed peer cannot trigger password derivation, and that policy changes affect only future admissions.
- **Independent streams.** Reproduce the [lost Command example](../../secure_radio_protocol.md#evaluating-acknowledged-state). Delay the first State until a newer snapshot has been accepted. Verify that old or duplicate State never changes the displayed outputs or completes an operation twice. Check the State header independently of the payload decoder. Verify the big-endian encoding of `ack_id = 0x01020304` and rejection of a nonzero sensor acknowledgment. Reject a newer snapshot whose `ack_id` regresses or exceeds the hub's working cursor. Verify that an invalid payload cannot complete any Command and that equal numeric Command and State sequence IDs have no effect on matching.
- **Membership during traffic.** Withhold Recognized for a checked State, then send another State immediately. Accept the delayed membership reply only within the original deadline. Deliver a probe before an earlier State and check their independent replay cursors. Retry a Command during a relay's pending membership check. Verify that fresh State can resolve the Command while the original check remains pending.
- **Recovery.** Cover valid forwarding changes, replay after cache expiry, membership replies bound to expired checks, old enrollments, repeated or lost final confirmation, full queues and restart at each persistence boundary. Verify that only an authoritative, freshly authenticated absence transitions a terminal to pairing lost. Exercise the [hard-reset example](../../secure_radio_protocol.md#sequence-reservations-and-hard-resets) with intact NVS, then with the active journal missing. Check that the first case skips the reservation tail and the second blocks use of the old credentials.

### Physical qualification

The [earlier three-radio bench](../../validation/secure_radio/README.md) measured delivery times, transmission counts and terminal journal commits with full 75-byte synthetic reports and 44-byte ACKs. Those measurements used the prototype wire format. Repeat them with the proposed kinds, 56-, 64-, 80- and 112-byte State frames from the four terminal types, a 52-byte Recognized, and a 56-byte Command followed by relay or plug State. Battery charge and thermal bias require a physical sensor and power instrumentation.

Measure at least 1,000 checked reports each over a direct link and chains of one, two and three repeaters with direct shortcuts unavailable. Include branching paths, an asymmetric return path and a lost first ACK. Record completion rate, transmissions, latency percentiles and awake energy. Retain the proposed 550 ms budget only if at least 99% of nominal checks complete on each profile. Otherwise measure 750 ms and return its energy and delivery tradeoff for review. Measure flash writes at the intended reporting cadence, including sequence reservation, durable acceptance and scheduled probes, and qualify storage endurance for the deployment lifetime.

Compare full-cycle charge with ordinary and retained preferences at the same sample and check cadence. Count interval lookups separately from checked registry and journal reads. Record how much storage work runs with Wi-Fi active. Verify that a warm preference cache cannot bypass checkpoint validation or a durable counter reservation.

## Caveats

Initial enrollment requires a local button press, direct radio range, access to the device’s pairing key and approval at the hub. Adding repeaters after enrollment requires no terminal visits. Group rekeying after compromise has a larger operational cost. Membership checks have no availability guarantee in the presence of radio interference or persistent resource exhaustion. The reset-recovery promise depends on retaining the hub recovery record separately from membership data. Discovery reveals the PIN length. A shorter PIN increases the probability of a successful online guess even though the number of exchanges is bounded by the [physical action and approval rules](../../secure_radio_protocol.md#failures-retries-and-replacement).

### Rejected Alternatives

#### Separate power and time packets

Separate packets could omit these fields on devices without the corresponding capability. Each would add a 20-byte header, 16-byte GCM tag and eight-byte forwarding tag, plus another opportunity for loss. The [common State fields](#command-and-state-streams) and [membership reply](#providing-wall-time) keep the same number of transmissions and avoid a separate time synchronization wake. Applications needing precise time must use another source.

#### Putting the acknowledgment in the relay protobuf or the clear header

A field in `RelayState` would leave sensors unchanged but require each future actuator to define the same metadata. A clear header field would expose the link between a snapshot and a particular Command to observers. The [encrypted State header](../../secure_radio_protocol.md#state-header) gives all roles a fixed offset and keeps that link private.

[TCP acknowledges the next expected sequence number](https://www.rfc-editor.org/rfc/rfc9293.html#section-3.1). Here the header carries the highest processed Command ID. The terminal can skip a lost Command and the hub can compare the next snapshot with its goals. Requiring a contiguous stream would block newer writes on lost packets or unused IDs after a restart.

#### A separate reply for every relay Command

A dedicated reply can record what happened to a particular write. Reproducing it after a lost packet requires the terminal to retain historical results. The controller needs the current outputs, including any intervening local changes. One [acknowledged State stream](#command-and-state-streams) lets a later snapshot resolve several Commands and orders all observations the same way.

Giving every retry a new ID would let an old write undo a [local switch change](../../secure_radio_protocol.md#retries-and-local-changes). Keeping the ID lets the terminal recognize a duplicate. The attempt number still changes so repeaters can forward the retry.

#### Random starting sequence IDs

Random offsets would obscure the initial message count briefly. They lose half the available range on average and do not guarantee nonce uniqueness after loss of a journal. The [counter design](../../secure_radio_protocol.md#sequence-allocation-and-replay) relies on authenticated IDs and durable ordering. Fresh roots and pairing IDs isolate different enrollments.

#### Padding every enrolled frame to 250 bytes

Uniform 250-byte packets would hide length variation but still reveal the kind, timing and identifiers. [Shared frame sizes](#sizing-command-and-state-frames) trade some length information for shorter reports. For a weather station with both chips and one independent temperature probe, padding an 80-byte State to 250 adds 170 bytes on every reporting wake. Padding its 52-byte ACK adds another 198 bytes on checked wakes.

| Extra payload airtime | 500 kbps | 250 kbps |
| --- | ---: | ---: |
| One State transmission | 2.72 ms | 5.44 ms |
| Checked State and ACK, direct | 5.89 ms | 11.78 ms |
| Checked State and ACK, three repeaters each way | 23.55 ms | 47.10 ms |

These estimates use the [Long Range PHY rates](https://docs.espressif.com/projects/esp-idf/en/latest/esp32c3/api-guides/wifi-driver/overview.html#lr-throughput) and exclude contention, processing and losses. At one report every five seconds, the extra 170 bytes on each of 17,280 reports cost the sensor 47–94 seconds of transmission per day. At an illustrative 250 mA during transmission that adds 3.26–6.53 mAh per day before receive time and power conversion losses.

#### Negotiating a weaker PIN during discovery

Negotiation could let a hub request fewer digits for convenience. Discovery is unauthenticated, so a change of policy at this point could be induced by a third party. The [device advertises a single stored profile](#pairing-key-length). The hub can accept it under local policy or refuse enrollment. Asking for a shorter prefix of a printed PIN would also train users to ignore a mismatch between the keypad and the label.

#### Printing the pairing key on every startup

Unconditional printing makes recovery convenient but copies a reusable secret into any attached log collector. A sensor waking every five seconds would expose it 17,280 times per day and spend time driving the UART. [Local recovery over Serial](../../secure_radio_protocol.md#local-recovery-over-serial) limits output to an explicit physical action.

#### Sending the pairing key by encrypted unicast to the sole visible hub

In this workflow the operator opens the hub first. The terminal scans, observes one ready hub and encrypts the pairing key for its advertised public key. The hub displays the decrypted key for comparison before the operator accepts. Encryption protects the key in transit from passive listeners. The recipient holding the corresponding private key can already read the reusable key before anyone compares it.

A scan establishes which advertisements arrived within a finite window. Packet loss and asymmetric radio range can leave only an unintended hub visible even while the intended hub is ready. Direct unicast, a matching MAC, strong signal and a self-signed public key give the terminal no independent evidence that its chosen recipient is the operator's hub. Aborting on two visible hubs is useful for accidental conflicts. It cannot authorize release of the pairing key. Later exposure of the pairing key affects future commissioning for that device.

A compare-only UI can preserve confidentiality if the terminal first authenticates the hub key through an independent physical channel, for example an NFC tap transferring a trusted hub-key fingerprint, and verifies possession of the matching private key in the live session. Another option for a terminal with a display is an established numeric-comparison protocol using a fresh session value shown at both ends. For a terminal with a button and LED, [manual entry of the pairing key](../../secure_radio_protocol.md#discovery-and-approval) at the hub provides the independent input using the available hardware.

#### Native encrypted ESP-NOW unicast

Pairwise unicast protects a direct radio link. It introduces next-hop peer configuration and gives a radio-level delivery indication. [Application-layer authentication](../../secure_radio_protocol.md#header-integrity-and-replay-protection) supports endpoint recognition across independently repeated outbound and return paths. [ESP-NOW](https://docs.espressif.com/projects/esp-idf/en/stable/esp32/api-reference/network/esp_now.html)

#### Group-authenticated NACK or automatic unpair on timeout

Every repeater knows the network forwarding key, and ordinary radio loss can suppress a reply. Neither observation establishes that the hub removed a pairing. A [pinned hub identity](../../secure_radio_protocol.md#membership-checks-and-reset-behavior) and a signature bound to the live check allow the terminal to act on an explicit rejection.

#### Shared repeaters without enrollment

Consider two neighboring buildings. Each has its own hub, signing identity, forwarding key and enrolled sensors. A powered repeater in the corridor can extend coverage for both buildings on one common Wi-Fi channel. No routing table or clear network ID is needed. The repeater can broadcast one eligible copy without knowing which hub will accept it. Commissioning stays direct, with the pairing key entered at the intended hub. The hub's receipt is still end-to-end.

The [authenticated forwarding profile](../../secure_radio_protocol.md#bounded-multi-hop-forwarding) requires a repeater to hold the forwarding key of every network it serves. An administrator could provision several network credentials into a single repeater, at the cost of managing admission and testing incoming tags against multiple keys. A separate **keyless forwarding profile** would work without repeater credentials.

1. The source emits hop zero. Compute the eight-byte network tag over the locally stored network ID and the frame with hop bits cleared. The hub and terminals can verify this tag after any number of honest forwards. Keep end-to-end AEAD, membership check binding, signed absence, and the 250-byte budget. Allocate a distinct wire discriminator and authentication domain for this profile.
2. A repeater listens on the common channel, validates public frame structure and bounds, and fingerprints the complete opaque packet with the hop bits cleared. The fingerprint includes the network tag, ciphertext and endpoint authenticator. This deduplicates paths without conflating equal sequence IDs used on different networks. Skip commissioning traffic. Delay briefly, increment only the hop bits, broadcast once, and stop at three forwards. Use a single bounded queue, duplicate cache and aggregate transmission limit across all networks.
3. Each hub verifies the network tag under its own key before looking up the pairing or considering an absence reply. Other hubs silently discard the frame. Only the enrolled hub can return a valid positive receipt or a signed rejection bound to the terminal's outstanding check. Resetting one hub's terminal registry has no effect on a keyless repeater.
4. Any nearby sender can consume some forwarding capacity with plausible frames. Cache and transmit ceilings bound each honest repeater's work. They cannot promise availability or enforce per-network quotas against an unauthenticated sender. The mutable hop is a limit observed by cooperative repeaters. A shared radio channel also shares congestion. For hubs on different fixed channels, provide a listening radio on each channel. Scanning can miss a sleeping terminal's entire exchange.

This choice trades authenticated repeater admission for plug-in coverage and costs zero additional bytes per frame. Qualify it with two independent hub identities, overlapping device sequence numbers, a shared repeater, isolated membership resets, duplicate paths and a busy channel before recommending a receive-window budget for it.

#### Routed mesh

Learned routes reduce duplicate airtime in larger networks but require route selection and repair. [Bounded broadcast forwarding](../../secure_radio_protocol.md#bounded-multi-hop-forwarding) targets short chains of powered repeaters and sleeping terminals.
