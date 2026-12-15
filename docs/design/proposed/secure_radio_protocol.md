# Secure radio implementation design

**Proposed implementation for wire version 1 · 2026-12-15**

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
- Renew credentials without a site visit, including after interrupted updates and before either sender runs out of message IDs. Limit what an intermittent observer can infer about activity between captures.
- Allow direct communication and paths through one, two or three repeaters in each direction without changing terminal pairings. Bound forwarding and time awake.
- Pair devices with different PIN lengths to one hub within direct radio range. Show the requester’s MAC address and required digit count. Require human approval and support cancellation and recovery from a lost confirmation. Allow an older hub to enroll an unfamiliar device and report its power source and battery readings without operating it.
- Minimize sensor wake time, radio use and temperature bias from board heating, including when a hub is unreachable.
- Support multi-probe weather stations, contacts and other binary sensors, relay banks and metered plugs. Report the active power source and battery condition and offer approximate wall time without extra radio exchanges.
- Support enrollment and cancellation with one exposed pairing button. Allow the owner to recover a lost pairing key locally over USB-C after disconnecting all power, including batteries. Assume anyone with physical access can read the enclosure label or use the local USB port. Prevent accidental disclosure and keep the key out of remote consoles, logs and radio traffic.
- Distinguish a live hub recognizing the terminal, a live hub reporting that it has forgotten the pairing, and an exchange with no trustworthy answer.
- Let the controller determine which requested outputs match the latest relay snapshot despite missing, duplicated or reordered packets. After a power outage, restore relay outputs with the hub offline and let the hub issue masked writes without first polling the installation.

## Design Overview

A battery sensor can send a new reading while the hub's reply to the previous one is still in flight. Its application needs to know when to turn the radio off, which reading the hub acknowledged and whether a timeout changes the pairing. The [two-repeater example](../../secure_radio_protocol.md#one-exchange-across-two-repeaters) shows how the exchanges overlap.

Keep radio events on one application task. Separate the state that expires with an exchange from the state that must survive a reboot. A **generation** spans the use of one shared per-device root. A membership reply can offer its successor. A sleeping sensor can accept the offer today and prove use of the new root on its next wake. The hub keeps the current root and one pending secret until it sees that proof.

| Responsibility | Implementation | Protocol contract |
| --- | --- | --- |
| Local admission and recovery | The device stores its PIN and profile together. The hub checks the [announced format](../../secure_radio_protocol.md#pairing-key-length-and-shorter-pins) against its own minimum. [Station](../../../src/roo_comms/radio/station.h) drives discovery and proof exchange after local authorization. | [On-air pairing](../../secure_radio_protocol.md#on-air-pairing) |
| Confidentiality and forwarding | Use the [frame codec](../../../src/roo_comms/radio/frame.cpp) to round each application frame up to the smallest fitting [allowed size](../../secure_radio_protocol.md#frame-sizes-and-padding) then seal it and mask the sequence ID. A [repeater](../../../src/roo_comms/radio/repeater.h) verifies the group tag and bounds duplicate work without access to the reading. | [Enrolled traffic](../../secure_radio_protocol.md#enrolled-traffic) and [forwarding](../../secure_radio_protocol.md#bounded-multi-hop-forwarding) |
| Independent State and membership | Each [Endpoint](../../../src/roo_comms/radio/endpoint.h) keeps a pending membership check and deadline separate from the latest reading. Only an authenticated response can change membership status. | [Membership checks and reset](../../secure_radio_protocol.md#membership-checks-and-reset-behavior) |
| Key renewal | The hub stages a secret before offering it. The device commits a fresh generation before sending proof. Reserve the last IDs so application traffic cannot prevent recovery. | [Automatic root rotation](../../secure_radio_protocol.md#automatic-root-rotation) and [sequence limits](../../secure_radio_protocol.md#sequence-exhaustion) |
| Command and State | The [actuator acknowledgment](../../secure_radio_protocol.md#state-header) tells the hub which Commands to stop retrying. The role determines how to check the snapshot against each goal. | [Command acknowledgments](../../secure_radio_protocol.md#state-ordering-and-command-acknowledgments) |
| Terminal types and power | Store the [capability byte](../../secure_radio_protocol.md#discover-capabilities) alongside each [typed descriptor](../../secure_radio_protocol.md#terminal-types). Read a common power report before role data, even on a member whose role the hub cannot interpret. | [Snapshot layout](../../secure_radio_protocol.md#state-header) |
| Wall time | The hub returns an optional UTC sample in its authenticated positive membership reply. | [Time and delay](../../secure_radio_protocol.md#wall-time-in-recognized) |
| Restart and sleep | The [registry](../../../src/roo_comms/radio/registry.h) and journals protect credentials, replay state and relay targets. Retained memory reduces flash traffic on scheduled wakes. | [Persistence](../../secure_radio_protocol.md#persistent-state-and-deep-sleep) and [application delivery](../../secure_radio_protocol.md#application-delivery-and-sleep) |

## Design Details

### Pairing key generation and storage

Use the [pairing key format and lifecycle](../../secure_radio_protocol.md#pairing-key-generation-and-storage) for both terminals and repeaters. Latch a [local recovery request](../../secure_radio_protocol.md#local-recovery-over-serial) before storage or radio initialization. Track a consumed button press separately from the pairing window so a timeout cannot turn a held press into a new request. On boards with BOOT wired to a USB bridge, accept the documented short press on the trusted local port. Keep the readout path separate from logging and remote consoles. For a held-at-power-on request, use the console's open indication or wait for Enter on UART bridges that only report driver initialization.

A batch can share one firmware image. The build chooses a digit count. Each device generates its own PIN. Resolve the profile and PIN together according to the wake reason and the result of the storage read.

1. **Scheduled wake.** A routine report uses the current generation root. Skip the pairing key lookup entirely, even when its RTC cache is empty. If a local action requests pairing during that wake, reuse the stored profile and digits in retained RTC RAM only after confirming a deep-sleep timer wake and validating the record version, station MAC, profile, digits and checksum. A cache miss defers the NVS read until the key is needed.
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

Represent the PIN as one profile byte plus a bounded array of ten ASCII digits. Replace the numeric conversion in [ParseCode](../../../src/roo_comms/radio/commissioning.cpp) and the four-byte PIN arguments in [Station](../../../src/roo_comms/radio/station.h), [Enrollment](../../../src/roo_comms/radio/enrollment.h) and [SPAKE2](../../../src/roo_comms/radio/spake.h). Check the exact input length and digit range before copying. Use only the active bytes as the password and include the binary profile byte in the [salt](../../secure_radio_protocol.md#key-derivation-and-confirmation). Keep the separate capability byte in the authenticated Discover transcript and out of the PIN record and password derivation. This preserves leading zeros and supports all ten-digit strings, including values above the 32-bit range. Wipe the entire temporary buffer on every exit.

### Discovery time

Target **100 ms per permitted channel** for the [full discovery sweep](../../secure_radio_protocol.md#discovery-and-approval). On 13 channels that gives 1.30 seconds of dwell after the two-second button hold, plus startup and channel changes. The [current scanner](../../../src/roo_comms/radio/station.cpp) uses one second per channel. The [bench data](../../validation/secure_radio/README.md) measure enrolled exchanges and cannot establish the discovery dwell.

Scan all permitted channels in ascending order. Service incoming Ready messages and wait for local transmit completion before retuning. Keep the one-second unicast retry during human approval separate. Stopping at the first response can strand the user at a neighboring hub. Validate the [Discover layout](../../secure_radio_protocol.md#commissioning-frame-layout) and local admission policy before replying Ready. Skip unsupported or disallowed profiles so an ineligible hub cannot make a sweep ambiguous. Report the reason locally without soliciting a PIN.

| Qualification order | Dwell | Dwell for 13 channels |
| --- | ---: | ---: |
| First choice | 100 ms | 1.30 s |
| If 100 ms misses the target | 200 ms | 2.60 s |
| Existing baseline | 1,000 ms | 13 s |

### Candidate lifetime and approval

A device can restart while the operator is entering its PIN. In [Station](../../../src/roo_comms/radio/station.cpp), separate the pending Discover from the approved exchange. The UI owns masked input for the selected MAC, PIN profile, capability byte and exact descriptor. Replace an unapproved request in place when only nonce D changes. A different profile, capability byte or descriptor for that selection clears the digits even when the replacement is disallowed. Recheck the selection and hub minimum on the station task at approval. Freeze the exact approved packet, clear the input and keep that exchange isolated from competing advertisements until it finishes, times out or the operator cancels it.

When the exchange ends, release its approval slot and retain the finished D on the candidate until a fresh Discover replaces it or the window closes. Ignore repeats of that finished Discover. Keep the committed step 6 recovery record separate. Verify the device proof against the approved transcript before installing credentials. Follow the [candidate transition table](../../secure_radio_protocol.md#failures-retries-and-replacement) for changes of selection and retries.

#### Devices with unfamiliar roles

The [current station](../../../src/roo_comms/radio/station.cpp) and [registry](../../../src/roo_comms/radio/registry.cpp) require a recognized role. Use the same [capability and descriptor validation](../../secure_radio_protocol.md#discover-capabilities) during discovery, installation, startup and registry reset.

1. For Discover, check that the packet contains 32–94 bytes before reading the PIN profile at offset 28 and capabilities at 29. Derive the descriptor length as `packet_size - 30`. Reject reserved bits before replying Ready.
2. Scan the bytes starting at 30 for exactly one length-delimited role spanning the entire descriptor. Check the encoded length against the remaining bytes before decoding. A generated [oneof accessor](https://protobuf.dev/programming-guides/proto3/#oneof) alone cannot distinguish an unknown selection from an absent one.
3. Validate capabilities against known roles. Retain the role number and the exact capability byte even when the role is unfamiliar.

The [registry entry](../../../src/roo_comms/radio/registry.h) reserves 64 bytes for the descriptor even when the role uses only six. The transport alone would allow 220 bytes (250 − 30). Raising the fixed slot to 220 would add 156 bytes per member to both the in-memory catalog and each serialized copy, or 4,992 bytes per copy for 32 members. It would also require larger [commissioning buffers](../../../src/roo_comms/radio/commissioning.h) and [transcript storage](../../../src/roo_comms/radio/enrollment.cpp).

Keep the serialized role in the existing 64-byte slot. Store its computed length in `descriptor_size` and the separate `uint8_t capabilities` in the same committed member record. Preserve both across rotation. This adds one byte per serialized member outside the descriptor slot. Validate the framing of an unknown role's embedded message and display its field number. Restore the approved entry and its capabilities after restart. A future decoder can use the original bytes. Only explicitly recognized repeaters survive a terminal registry reset.

**Power without a role decoder.** An older hub can show battery status for an unfamiliar paired actuator. Run the [common State validation](../../secure_radio_protocol.md#power-from-unfamiliar-terminals) before looking for a role adapter. Use the stored capability byte to find the start of the State protobuf. Check the outer role against the enrolled field number and skip the length-bounded, structurally valid submessage for an unknown role. For an unfamiliar binary classification still decode the known binary payload. Continue replay checks, membership and rotation. Publish only validated power data for unsupported roles. Leave command routing, typed notifications and repeater privileges disabled. A malformed known snapshot never takes this path.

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

[Discover byte 29](../../secure_radio_protocol.md#discover-capabilities) uses bit 0 for `reports_power_state` and bit 1 for `accepts_commands`. The remaining six bits are reserved. The descriptor occupies the rest of Discover, so the packet length already tells the decoder how many bytes to read. Reusing the length byte saves two bytes for a power-reporting sensor and four for a power-reporting relay. The role protobuf keeps its field numbers 2–6. Allow multi-byte tags and lengths for future roles.

Compute the [State header](../../secure_radio_protocol.md#state-header) from the installed capability byte, independently of the role decoder. Emit three bytes for advertised power first, then four for the durable `ack_id` only on Command-capable terminals. With neither flag the protobuf begins immediately. Use byte-wise access for the acknowledgment, which starts at offset 19 when both flags are set. Sample battery voltage and percentage independently of the active supply. Measure after temperature sampling and before radio startup. When data is unavailable send the documented marker in the advertised slot without delaying transmission.

Encode `on_battery` in bit 7 of byte 18. Seven bits suffice for 0–100% and the unavailable value, so the source costs no extra bytes. Handle the no-report marker `FF FF 7E` before extracting the bit. Deliver an absent `power_state` for that sample. Never infer the supply from battery voltage, battery presence or an earlier snapshot.

#### Sizing Command and State frames

Use the same [four-byte rounding rule](../../secure_radio_protocol.md#frame-sizes-and-padding) for every application frame. H counts the common bytes in the encrypted body. P counts the protobuf including its outer tag and length. Round 40 + H + P up to the next multiple of four, leaving exact multiples unchanged.

| Payload | Power | H | P | Unpadded frame | Padding | Frame |
| --- | --- | ---: | ---: | ---: | ---: | ---: |
| `Command.relay`, read / turn port 8 on | — | 0 | 6 / 8 | 46 / 48 | 2 / 0 | 48 |
| `Command.smart_plug`, read / write | — | 0 | 2 / 4 | 42 / 44 | 2 / 0 | 44 |
| `State.sensor`, one temperature probe only | Yes | 3 | 8 | 51 | 1 | 52 |
| `State.sensor`, both chips | No | 0 | 22 | 62 | 2 | 64 |
| `State.sensor`, both chips | Yes | 3 | 22 | 65 | 3 | 68 |
| `State.sensor`, both chips and one probe | Yes | 3 | 28 | 71 | 1 | 72 |
| `State.sensor`, both chips and six probes | Yes | 3 | 48 | 91 | 1 | 92 |
| `State.relay`, any output bitmap | No | 4 | 7 | 51 | 1 | 52 |
| `State.relay`, any output bitmap | Yes | 7 | 7 | 54 | 2 | 56 |
| `State.binary_sensor` | Yes | 3 | 4 | 47 | 1 | 48 |
| `State.smart_plug`, switch only / all measurements | No | 4 | 4 / 28 | 48 / 72 | 0 / 0 | 48 / 72 |
| `State.smart_plug`, switch only / all measurements | Yes | 7 | 4 / 28 | 51 / 75 | 1 / 1 | 52 / 76 |

A [protobuf varint](https://protobuf.dev/programming-guides/encoding/#varints) takes one or two value bytes for each `RelayCommand` bitmap. Every combination fits the same 48-byte frame. In a State without power reporting, a varint would make port 8 visible through the frame length. Use `fixed32` for `RelayState.outputs` to keep the size constant for each capability setting. This costs at most four extra bytes per frame after rounding. Keep explicit presence even for zero. Reject missing fields, nonminimal Command varints and out-of-range masks or reported outputs before narrowing.

For a sensor, six packed floats use 24 value bytes plus two field bytes. Both chips add 20 bytes and the outer selection adds two, for a 48-byte maximum. A fully metered plug uses two bytes for the selection, two for the switch, 15 for voltage, current and power and nine for cumulative energy.

Keep the [250-byte packet buffer](../../../src/roo_comms/radio/frame.h). Increase the plaintext buffer and any ciphertext limits from 206 to **208 bytes** for the 248-byte maximum. The [repeater queue](../../../src/roo_comms/radio/repeater.h) needs no role decoder. It accepts all 52 possible aligned application lengths. Padding costs at most three bytes.

After public length checks and authentication, validate H against the available body. Read the outer tag and length within the remaining space. Verify the [role, size, presence and padding](../../secure_radio_protocol.md#decoding-and-future-extensions) before dispatch. Never infer the end by trimming zeros. Skip compatible optional State extensions. Reject unknown operations. Verify any acknowledgment and power fields before committing an observation.

#### Ordering and acknowledgment

Allocate new IDs for kinds 1–4 from one local counter per pairing and generation in [Endpoint](../../../src/roo_comms/radio/endpoint.cpp). Keep per-kind encryption keys and separate receive cursors for Command, State and MembershipProbe. UnknownPairing echoes the protected wire bytes. A membership reply never acknowledges a Command. Initialize the two send cursors and all receive cursors locally to zero under new keys. No seed travels in Enroll. The first hub packet might be Recognized. Within a generation only a processed Command can change the terminal's `ack_id`.

#### Providing wall time

A sleeping device already listens for Recognized on checked wakes. Carry [Unix milliseconds](../../secure_radio_protocol.md#wall-time-in-recognized) in that encrypted reply. The timestamp increases an ordinary reply from 40 to 48 bytes and costs 2,304 additional payload bytes per day on a direct link at 288 checks per day. No extra transmission or receive window is required. Reuse the trusted UTC input of [Station](../../../src/roo_comms/radio/station.h) for the packet being processed. Pass zero when the clock is unavailable.

For each sent attempt retain the 16-byte digest, four masked sequence bytes and an eight-byte monotonic send time until the original deadline. That costs 28 bytes for a checked State or at most 84 bytes for a three-attempt probe, before alignment. Match the attempt before computing elapsed time. Complete membership first, then offer a nonzero sample to the application. Keep time estimates separate from the durable registry, the replay journal and the monotonic timer used for `recognizedAt()`. Do not let a received value become the trusted UTC input for enrollment recovery.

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

The hub authenticates each State independently, then commits the [newest valid snapshot](../../secure_radio_protocol.md#state-ordering-and-command-acknowledgments) and cursor before exposing them. When present, bound `ack_id` by the working hub send cursor, initialized on a cold boot to the previous reservation end. Never copy a received `ack_id` into the send cursor. A delayed checked State can still earn Recognized without changing the saved snapshot or resolving a Command.

Within a generation, for each live Command with `command_id <= ack_id`, stop retries and compute `different = (state.outputs ^ command.outputs) & remaining_mask`. For a plug use bit 0 for both the requested and reported `on` value. A read or a write with no differing bits is satisfied. Otherwise report the difference to the controller. A late State updates the display if newer, even after the Command has expired. It cannot change a closed outcome.

#### Independent actuator and hub restarts

Keep the complete relay or plug output target and last processed Command ID (`ack_id`) in one terminal NVS journal record. On startup, validate the record and restore the target through [`restoreOutputs()`](../../../src/roo_comms/radio/endpoint.cpp) without waiting for radio service or hub contact. Apply a masked write against the terminal's own target. A power cut after commit but before application leaves the new target available for boot recovery.

After validating its local journals and checking ordinary ID availability, the hub can issue a new masked write as its first transmission. The restored hub snapshot is only a last known observation. Never synthesize a whole-device write from that snapshot or reissue an interrupted Command automatically. See the [two-port example](../../secure_radio_protocol.md#relay-state-ordering).

Corrections belong to the controller. When policy still requires a change, issue a new Command with a fresh ID and mask limited to the differing bits the application still owns. Bound corrective writes and honor local overrides. Ordinary transport retries always preserve the original ID and body.

### ESP32 cryptography and SDK responsibilities

| When | Operations and ESP32 support |
| --- | --- |
| Each State, Recognized, Command or MembershipProbe | AES-128-GCM protects a small body. HMAC-SHA-256 covers the complete packet for forwarding. ESP-IDF provides these primitives through Mbed TLS. Hardware AES and SHA acceleration are configurable on ESP32, C3 and S3. Acceleration of an entire GCM or HMAC operation depends on the target, backend and message length. Cache the two 16-byte keys per active kind and generation. [Sequence protection](../../secure_radio_protocol.md#sequence-number-protection) adds one AES block per seal or open. No masking key is needed for UnknownPairing. |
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

**Frame identification.** Read the first two bytes in big-endian order. The [enrolled header](../../secure_radio_protocol.md#header-bytes) combines a 12-bit discriminator with a four-bit version (`52 C1` for v1). The shorter prefix saves three bytes per enrolled transmission and places ciphertext at offset 16. More unrelated packets can match this prefix than a four-byte magic and version. Check public structure and the forwarding tag before admission. Keep the existing `ROOP` commissioning parser separate.

**Kind and flags.** The hub must recognize a check even after losing its root. While rotation is pending it also needs the phase before opening a device frame. Decode [byte 3](../../secure_radio_protocol.md#message-kinds) once in the shared parser. Dispatch and derive keys using `byte[3] & 0x3F`. Keep the complete byte for authentication. Only State may set bit 6 to request a check. State and MembershipProbe carry the sender's phase in bit 7. Reject nonzero reserved bits before forwarding. The device has one installed root, so Command and both replies leave the high bits clear.

**Protected IDs.** Split [frame processing](../../../src/roo_comms/radio/frame.cpp) into public wire parsing and endpoint decoding. Preserve the exact 16 wire bytes while using a separate header for GCM. Authenticate the outer packet first. The endpoint unmasks the sequence before GCM verification, then validates the logical ID. Never reject a zero wire field in the shared parser. Use the hop-normalized **wire** representation for check digests, forwarding fingerprints and signed absence. A membership reply must match the saved attempt in the same generation. [Sequence number protection](../../secure_radio_protocol.md#sequence-number-protection)

The expected small cost for routine reports is an engineering estimate. Measure incremental firmware size, peak heap and stack, and seal/verify time on the smallest supported terminal. Measure energy from wake through confirmation on the actual radio profile. Record pairing and signed rejection separately so their public-key costs do not distort the periodic-report figure. [ESP-IDF Mbed TLS](https://docs.espressif.com/projects/esp-idf/en/stable/esp32c3/api-reference/protocols/mbedtls.html) · [Espressif libsodium](https://components.espressif.com/components/espressif/libsodium) · [Matter cryptography configuration](https://github.com/project-chip/connectedhomeip/blob/master/config/common/cmake/Kconfig)

**ESP-NOW provides the radio transport.** Native ESP-NOW offers CCMP for unicast when peers share a local master key (LMK). Initial discovery has no such shared key, and native ESP-NOW does not encrypt broadcasts. After pairing, encrypted unicast would protect a known immediate neighbor. This network broadcasts so a terminal can reach any nearby repeater, while only its hub can read a report or authorize a command. The wire profile therefore uses application-layer security on every path. The optional higher-level Espressif ESP-NOW component also offers group security, forwarding and ACKs. Its group credential and transport ACK do not establish which hub accepted a particular terminal's membership check. [ESP-IDF ESP-NOW security](https://docs.espressif.com/projects/esp-idf/en/stable/esp32/api-reference/network/esp_now.html#security) · [Espressif ESP-NOW component](https://docs.espressif.com/projects/esp-now/en/latest/esp32/api-reference/espnow/espnow.html)

### Persistent state and deep sleep

The [persistence rules](../../secure_radio_protocol.md#persistent-state-and-deep-sleep) distinguish reusable settings, a single-use checkpoint and authoritative durable records. On ESP32 use RTC RAM for retained copies and NVS for durable data. ESP32 boot-relative microseconds restart after deep sleep. [ESP-IDF timer](https://docs.espressif.com/projects/esp-idf/en/stable/esp32/api-reference/system/esp_timer.html#obtaining-current-time) Record elapsed sleep separately so the check schedule can resume on the new boot clock.

Replace the per-kind sender reservations in [Journal](../../../src/roo_comms/radio/endpoint.h) with one 32-bit high-water mark per local pairing and generation. Use one working cursor in `Endpoint` and checkpoint it in `SleepSchedule` after the last send of any kind. Bind the checkpoint to the active pairing, full generation and the validated journal reservation. On a hard reset, start the working cursor at the durable high-water mark. The next allocation commits a new block before encryption. A missing or invalid journal for an existing pairing must never initialize an empty counter. Follow the [hard-reset rules](../../secure_radio_protocol.md#sequence-reservations-and-hard-resets).

#### Automatic root rotation

A lost reply can leave the hub unable to tell whether a terminal changed keys. Implement the [rotation exchange](../../secure_radio_protocol.md#automatic-root-rotation) on the station task with a single pending successor per member. On a State or probe the hub selects active or staged keys using bit 7. Never advance based on the bit alone. A stale packet from two generations ago has the right bit and the wrong key.

Use the authenticated check ID and the hub's next reply ID to detect [renewal thresholds](../../secure_radio_protocol.md#sequence-exhaustion). An ordinary probe suffices at the threshold. In the Recognized decoder, accept only 48- or 80-byte frames. Expose a rotation secret only after verifying the entire longer form against the pending check. The signed absence path copies the four masked ID bytes and the attempt. Its digest already binds the original phase.

| Owner | Durable update | After restart |
| --- | --- | --- |
| Hub preparing an offer | Draw 32 secret bytes with the same entropy requirements as [initial pairing](#pairing-key-generation-and-storage). Commit the pending secret with the current generation. | Recompute the same successor from the stored root and secret. Bind each offer to the current check. |
| Device accepting an offer | After authenticating the live reply, install the derived root, clear the local renewal reminder and mark confirmation due. | Use only the new generation. Initiate a standalone probe even with routine checks disabled. |
| Hub receiving proof | Verify the staged probe or State using fresh receive cursors. Commit promotion with its accepted ID and consume the pending secret. | Accept only the promoted generation. Answer a repeat check without another promotion. |
| Device receiving confirmation | Clear the confirmation flag on an authenticated matching reply under the new root. | A missed commit leaves a harmless extra check due. |

**Atomicity.** Use the [durable head](#durable-protocol-records) to select a complete per-member generation record and matching journal. Include the root, a 64-bit local generation, transition state, reservation end, receive cursors, last acknowledgment and preserved output target in the transaction. An inactive slot remains invisible until publication. Never silently fall back to a previous generation. Retire queued work, derived keys, old enrollment receipts and sleep checkpoints tied to the superseded root. Clear obsolete key material from RAM and invalidate stale slots. Logical deletion alone cannot promise physical erasure from flash or backups.

**Application behavior.** Process a checked State under its original generation before offering a change. Until proof, the hub can receive old traffic. A Command racing the switch might never be applied. Retire unresolved goals as `Unconfirmed` before exposing new-generation events. A fresh actuator State supports reconciliation. Keep output targets and meter totals independent of generation. Never retry a retired write automatically. On a device reset, distinguish a durable need for confirmation from the volatile attempt and deadline that were lost.

**Cost.** The secret is 32 additional live bytes per pending hub member, or 32 × N bytes for N simultaneous rotations. Derive a candidate root on demand. A device needs only its active root after installation. Keep a generation counter and transition flags in each journal and the last rotation time on the hub. A successful offer and immediate proof add 32 + 40 + 48 = **120 bytes** to a routine direct exchange before retries. The only extra membership transmissions are the new probe and its reply. Budget separately for a fresh actuator State. A deferred confirmation can use the next wake. Neither peer needs a PIN lookup or a public-key exchange.

#### Sequence exhaustion

Apply the [three ID ranges](../../secure_radio_protocol.md#sequence-exhaustion) to the next allocation, including after a cold start. Use wider arithmetic and stop reservations at each boundary. In the reserve, four IDs per commit limit the cost of a cold boot to at most three unused IDs after a successful send. Check that the device can still allocate a State **before** a remote output commit. Reject new application sends with a local error in recovery. A broken journal cannot be repaired by resetting the generation counter.

At one fresh ID every five minutes, 65,536 emergency IDs last about 228 days. Three independently sealed hub replies per probe would reduce that to about 76 days. Gaps from failed sends and reboots reduce it further. Persist the last answered emergency check and suppress duplicates across restarts. On absolute exhaustion report a distinct local fault. Still process proof for a staged successor. Follow the [replacement procedure](../../secure_radio_protocol.md#sequence-exhaustion) if no safe automatic transition remains.

A device consuming one ID per second reaches the renewal threshold in about 102 years without earlier rotation. Discarding a 256-ID block every five seconds reduces that to about two years. Checkpoint reuse matters even with periodic rotation.

For a sensor publishing only State at five-second intervals, a full 256-number block lasts 21 minutes 20 seconds. A thousand such reports take four sender reservations from a fresh pairing. With two-bank witnessed records each reservation commits two blobs, one payload and one head. A terminal receiving an ordinary positive membership reply with no transition pending needs no extra durable write. The hub's durable incoming replay cursor has a different write load. At one accepted reading every five seconds, the hub makes 17,280 logical receive commits per terminal per day, in addition to its outgoing reservations. The two-bank backend writes two blobs per commit. Size the hub journal for the aggregate rate, wear leveling and garbage collection. A higher-endurance journal such as FRAM, or a transactional database on a gateway, can implement the same persistence interface. Physical sector erases and logical commits are different measurements.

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

After sampling, with the radio off, read `sample_ms.get()` to schedule the next sample and pass `check_ms.get()` to [`Station`](../../../src/roo_comms/radio/station.h) before restoring the check schedule. Reject zero when setting the sampling interval and fall back to 5,000 ms if a stored interval is zero. A zero check interval disables [routine checks](../../secure_radio_protocol.md#membership-checks-and-reset-behavior) while preserving explicit and mandatory checks. On a read error, `get()` supplies the default for this access and retries on the next access. The single-use checkpoint carries the previous check interval so [`resumeChecks()`](../../../src/roo_comms/radio/endpoint.cpp) can detect a change while preserving a valid sequence cursor.

#### Durable protocol records

Pairing and replay decisions require explicit storage status. A retained preference trusts its cached value and `isSet()` returns false for both absence and read failure. Use checked blob operations in a [`roo_prefs::Transaction`](https://github.com/dejwk/roo_prefs/blob/main/doc/programming_guide.md#transactions) for the pairing key, registry and journals. Distinguish a missing key from an error. The ESP32 NVS backend commits each blob synchronously. Keep coupled fields in one atomic record and confirm the commit before using a reserved counter or applying an actuator target. Store the hub's latest State sequence, logical relay or plug output bits and acknowledged Command ID together. Restore them before accepting traffic. Initialize sender and receive cursors and acknowledgment history only on fresh enrollment or [installation of a new generation](#automatic-root-rotation). On hub promotion, record the first accepted successor packet in that same commit. A restart within a generation preserves the durable cursors and acknowledgment history.

**Pairing key.** Store the [pairing key record](#pairing-key-generation-and-storage) as 22 packed bytes in NVS and its RTC cache. Use one byte for the version, six for the station MAC, one for the profile, ten for the PIN buffer and four for the checksum. Zero-fill unused bytes with `0x00`. Validate the active bytes as ASCII digits, including `0x30` for zero, and require zero padding. Validate the stored profile against the v1 range independently of the current build default. Invalidate retained copies before replacement or erase. Refill them only after a validated durable read or successful commit. Protect retained secrets from dumps and diagnostics.

**Freshness and supported restores.** Implement the [restore rules](../../secure_radio_protocol.md#storage-freshness-and-restores) with [WitnessedBlobs](../../../src/roo_comms/radio/registry.h). A normal boot trusts only the current installation's in-place, exclusive durable head records. Each head selects one of two payload slots and contains its SHA-256 digest. Commit the new payload to the inactive slot first, then atomically replace the head. Validate the selected identity, catalog and each active journal before enabling the radio station. Restoring an older payload backup is supported only against independently retained current heads. A mismatch suspends service. Treat an unreadable head as an error. When supplying a snapshot of unknown freshness, select `Registry::Source::RestoredOrUnknown` and remain offline. The stock ESP32 profile offers no monotonic anchor outside flash. Rolling back or cloning the entire flash, heads included, is unsupported and cannot be detected from those bytes.

### Energy efficiency and temperature accuracy

For a sensor reporting every five seconds, saving 10 ms of radio-on time on each wake removes almost three minutes of radio operation per day. Heat from one transmission can persist until the next sample. Minimize both the work before sampling and the total heat generated over many cycles.

1. **Sample first.** Leave Wi-Fi off. Start a single sensor conversion as early as its power-up and settling requirements permit. Sleep the processor or do only essential low-power work during conversion. Capture the reading before radio startup, lengthy computation or Serial output. Return the sensor to standby as soon as the conversion completes.
2. **Prepare with the radio off.** Read the [sensor settings](#retained-sensor-settings), restore the [checkpoint](../../secure_radio_protocol.md#restoring-a-checkpoint), check enrollment and counter safety, and assemble the reading. Reserve another counter block only when needed. Skip discovery, channel scans, access-point association, key generation and pairing computations on ordinary enrolled wakes. Keep diagnostic output and indicator LEDs off. An unpaired sensor waits for local commissioning with the radio off.
3. **Transmit.** Start ESP-NOW on the stored channel immediately before sending. Normally send the State once and request any due routine check on it. Use a standalone probe when [maintenance](../../secure_radio_protocol.md#sequence-exhaustion) requires it. Enable reception before a check. On an unchecked wake, stop the radio on transmit completion. On a checked wake, wait for both completion and a verified answer or the 550 ms deadline. A rotation offer can start one additional bounded probe within the available wake budget. Otherwise save confirmation due for the next wake. No unrelated frame or duplicate extends either deadline.
4. **Return to sleep.** Bound local startup and transmit completion with a hardware-specific watchdog so a missing callback cannot leave the radio powered indefinitely. On local failure, shut down the radio, abandon the consumed sequence and try a fresh sample at the next scheduled wake. Silence leaves membership unconfirmed. When the [button wake rules](../../secure_radio_protocol.md#discovery-and-approval) permit sleep, save the checkpoint after the last send and schedule sleep for the time remaining until the next sample. Skip missed periods to avoid a burst of catch-up transmissions. Retain only the RTC memory and wake sources needed by the application. [ESP-IDF sleep modes](https://docs.espressif.com/projects/esp-idf/en/stable/esp32/api-reference/system/sleep_modes.html)

**Five-minute example.** With five-second sampling and the default interval, the sensor requests a receipt on report 1 and again on report 61. The other 59 reports in each cycle finish after local transmission. This reduces scheduled receive windows from 1,440 to 288 per day compared with a one-minute interval. An unreachable hub costs at most 550 ms per five-minute cycle in reply waiting, about 0.18% of the cycle. This excludes boot, measurement, radio startup, transmission and shutdown. A hub registry reset just after a successful check can take about five minutes to discover, plus any delay until the next report. Lost packets can extend that delay.

**Qualification.** Measure elapsed wake time, radio-on time and charge per cycle at the battery supply for unchecked reports, successful checks and timeouts. Record cold boots and reservation-boundary wakes separately. At the default interval, compare the charge for 59 unchecked cycles and one checked cycle over five minutes, including sleep. Choose the lowest-energy radio configuration that meets the [delivery target](#testing-plan) at the intended coverage limit. Lower transmit power can cost coverage and increase time spent waiting for missing replies.

To quantify self-heating, run the assembled enclosure beside an independent temperature reference in stable ambient conditions. Compare the steady-state sensor-minus-reference offset with the radio disabled, with normal traffic, and with an unreachable hub at the same sample cadence. Require the additional bias to fit the application's temperature error budget. If heat persists across wakes, improve thermal separation from the processor, regulator and antenna area or lengthen the sample interval and repeat the test.

## Proposed API

Use [Station](../../../src/roo_comms/radio/station.h) and [Endpoint](../../../src/roo_comms/radio/endpoint.h) on one application task. The sketch supplies the device key and wake information. The protocol library remains independent of the GPIO layout and the placement of retained variables.

- **Commissioning.** Pass the saved profile and exact PIN, capability byte and descriptor to `openDevice()`. Configure the hub minimum when constructing `Station`. After `openHub()`, `StationEvents::candidate(device, descriptor, pin_profile, capabilities, replacement)` exposes both bytes separately. Show the role, common capabilities and expected digit count. Preserve leading zeros and wait for explicit approval. Pass the displayed MAC, profile, capabilities, descriptor and exact digit string to `approve()`. Verify the selection against the pending Discover, including the original role bytes for an unfamiliar device. Reject stale input or a policy mismatch. Route cancellation to `cancel()`.
- **State.** Pass the check interval in milliseconds to the station constructor. Use `publishState()` with `EnvironmentalSensorState` or `BinarySensorState` and `Check::None`, `Check::IfDue` or `Check::Now`. Submit local output changes through `setLocalOutputs()`. The endpoint supplies the switch state and Command cursor. Provide optional readings through `StationEvents::powerState()` and `StationEvents::plugMeasurements()` from already sampled data. On the hub, `StationEvents::state(device, sequence, ack_id, power_state, state)` publishes supported snapshots. An absent acknowledgment is distinct from an actuator reporting zero. Power is optional.
- **Power on the hub.** For every newly accepted State with advertised power, call `StationEvents::powerStateReceived(device, generation, sequence, power_state)` once after committing the cursor. Pass an absent reading when the source is unknown. The default handler does nothing. A hub can update a battery indicator by device ID here even when there is no typed `state()` callback. No callback fires for an absent capability, a replay or an invalid snapshot.
- **Command.** `command()` accepts a device, a Command matching its relay or plug role and a time budget, returning the assigned ID on enqueue or zero on local failure. `StationEvents::commandFinished(device, id, outcome, remaining_mask, different)` reports a single outcome for each tracked ID while the station runs. For a read or a fully superseded write, `remaining_mask` is zero. A nonzero `different` identifies the bits still mismatched. Callbacks run on the station task. Defer follow-up Commands until callback dispatch finishes.
- **Membership.** Call `probe()` for a standalone check. Use `endpoint(device)->status()` for membership status and `recognizedAt()` for the latest positive check in this boot. A State acknowledgment never sets this time. Keep servicing the station while a check is pending.
- **Renewal.** Set the hub's rotation interval in days at construction (default 90). Zero disables calendar renewal only. The library services [mandatory checks](../../secure_radio_protocol.md#sequence-exhaustion) even with routine checks disabled. Expose `Endpoint::generation()` alongside the pairing ID for consumers storing Command IDs or observations across rotations. Expose `Endpoint::rotationStatus()` as idle, due, offered, confirming, emergency or exhausted. Report local exhaustion independently of membership. Read the generation inside callbacks. Deliver any final old-generation outcomes before notifying the application of new State.
- **Clock.** Supply UTC milliseconds or zero to `Station::receive()`. The device receives `StationEvents::hubTime(utc_ms, received_at_ms, elapsed_ms)` at most once for a successful check with time. For a clockless hub, a valid Recognized confirms membership and updates `recognizedAt()` without invoking `hubTime()`. The default callback ignores the sample.
- **Sleep.** Save `Endpoint::sleepSchedule()` after the final transmission. On a trusted timer wake, call `Station::resumeChecks()` once after `begin()` and before sending.

| Command outcome | Meaning |
| --- | --- |
| `Satisfied` | A covering State arrived in time and satisfies the read or all remaining requested bits. |
| `Mismatch` | A covering State arrived in time and some remaining bits differ. |
| `Superseded` | No requested bits remain, or a new read replaced this read. |
| `Unconfirmed` | The deadline passed or the generation changed without a covering State. The actual outcome is unknown. |
| `LocalError` | A local error prevented completion. |

For a two-port controller, submit a `RelayCommand` with `mask = 1` and `outputs = 1` to turn on port 1. Save the pairing ID, generation and returned ID together. Update the display on every `state()` callback. Clear the pending indicator for that ID in `commandFinished()`, even if the remaining difference requires a new decision. An endpoint restart discards pending callbacks and goals.

For a smart plug, set `on` explicitly to false to switch it off. Leave the field absent to read. A hub can show 0 W while the switch is ON. Display the switch position from the boolean even in that case.

## Implementation Plan

Follow the [C++ authoring guidance](../../../.github/instructions/general-cpp-code-authoring-instructions.md). Each row is one proposed commit. Include its tests and any affected example or usage documentation in the same commit. For behavior already covered, extend the existing tests where coverage is missing.

| Proposed commit | Deliverable and validation |
| --- | --- |
| Encode the 16-byte enrolled header | Update the [header codec](../../secure_radio_protocol.md#header-bytes), body offsets, trace examples and repeater parser together. Verify the `52 C1` prefix, reject an unknown version and keep commissioning distinct. Check all 256 byte values against the [allowed encodings](../../secure_radio_protocol.md#message-kinds). Verify the key context excludes the high bits and authenticated inputs preserve them. |
| Define Command and State codecs | Generate the commented schema with matching role numbers and `kValue` enum constants. Test minimal `RelayCommand` varints around 127/128. Verify all 256 relay output bitmaps produce a 52-byte State without power reporting and 56 bytes with it. Test all four State header layouts, all four membership layouts, selection presence, explicit zeros, wrong roles, power and acknowledgment fields and full and sparse readings. |
| Round application frames to four bytes | Update the [length calculation](../../secure_radio_protocol.md#frame-sizes-and-padding), 208-byte receive buffer, examples and shared parser. Test all padding lengths, unnecessary or nonzero padding, a valid final zero, a multi-byte role tag and length, 248-byte frames and oversize inputs. |
| Share one sender sequence across kinds | Update the journal, allocator and sleep checkpoint. Verify independent reboot, interrupted reservations and no ID reuse across kinds. Reject untrusted journals and wraparound. Document the changed journal format. |
| Mask the sequence field | Update the frame codec, membership digests, signed echo and repeater example together. Check the [wire example](../../secure_radio_protocol.md#rotation-wire-example), short ciphertext samples, zero wire field, tampering, retry masks and absence without a root. |
| Stage one successor at the hub | Implement threshold detection, the longer Recognized body, timer, HKDF and durable offer. Document the hub setting. Test 48/80-byte forms, truncated and extended offers, repeat probes, interrupted staging, clockless operation, removal and restart. |
| Install and confirm a new root | Update the member journal, application callbacks and sleeping example. Test loss at each arrow, a State ahead of the probe, stale Commands, mixed generations, output preservation and a phase bit reused two rotations later. |
| Protect the emergency reserve | Add mandatory probes, restricted sends, persistent duplicate limits and status reporting. Show recovery in the hub example. Test both sides of each allocation boundary, three attempts across a restart, disabled routine checks, the final ID and promotion after old-ID exhaustion. |
| Encode the PIN profile and capability byte in Discover | Update the commissioning codec, stored transcript and examples for the [Discover layout](../../secure_radio_protocol.md#discover-capabilities). Check all seven PIN profiles, all 256 capability values, the 32- and 94-byte boundaries, truncated packets, embedded length mismatches and trailing data. Keep Ready and Invite unchanged. |
| Bind PIN length and digits to SPAKE2 | Replace the integer PIN conversion, update the derivation and wipe temporary buffers. Verify the [six-digit test vector](../../secure_radio_protocol.md#key-derivation-and-confirmation), leading zeros, ten nines and rejection of wrong lengths or non-digits. Change only the profile or only the capability byte in a saved Discover and verify that confirmation fails. Changing only capabilities must leave the derived PIN scalar unchanged. |
| Persist a per-device PIN and profile | Add the build default, checked NVS record and RTC copy to the device startup path. Exercise first boot, rejected random bytes, interrupted commits, read errors, cache damage, a new firmware default with an existing label, explicit key replacement and timer wakes with zero pairing key reads using emulated NVS. |
| Add local pairing key recovery | Wire readout into the terminal and repeater examples and document the procedure in the README. Test USB-C power-on with batteries removed in paired, unpaired and lost states, plus the development-board BOOT fallback. Verify exact width and leading zeros at each length. Check early release, one readout across a held press and timer wake, UART readiness via Enter, console timeout and immediate startup with the button released. Check that normal boots, USB attachment during operation, sleep wakes, pairing, cancellation, remote consoles and hub logs never emit the key. |
| Handle pairing presses across sleep and cancellation | Update the button handling and hub approval examples. Test short release, a press spanning a scheduled sleep, pairing at two seconds and cancellation on a fresh press. Hold through timeout, wake on release and pair again before the next timer wake. Verify no wake loop. |
| Enforce local PIN policy and preserve input across restarts | Connect the hub minimum to Ready, candidate filtering and approval. Update keypad and terminal examples with both build flags. Check mixed lengths, default and lowered minima, compile-time range errors, a changed profile or capability byte during entry, a stale UI approval and preservation only across a nonce change. Check one exchange per approval and no automatic fallback. |
| Read capabilities independently of the role | Remove both common booleans from `PairingDescriptor` and regenerate the codec. Carry the capability byte, role number and exact descriptor through approval and restore. Test known-role conflicts, all four flag combinations with an unfamiliar role, a 64-byte descriptor with both flags, unknown binary classification, restart, reset and later recognition. Reject missing or duplicate roles, extra top-level fields, malformed fields and 65-byte descriptors. |
| Verify discovery and approval recovery | Exercise discovery with zero, one and two ready hubs, missed advertisements and an unexpected responder. Cover SPAKE2 vectors, leading zeros, all zeros and all nines at each width, MAC substitution, failed confirmation, channel discovery, lost-confirmation retries and reset-safe storage. Exercise a 30-second pause during keypad entry followed by a lost first Invite. Verify that approval remains usable, the hub resends the same Invite and duplicates cannot extend a deadline. Verify that even the sole visible candidate must complete key confirmation before enrollment. |
| Qualify the 100 ms discovery sweep | Run 1,000 sweeps per profile with one hub and two hubs on different channels, under idle and busy conditions at the intended range limit. Require detection of the intended hub in at least 99% of single-hub sweeps and both hubs in at least 99% of two-hub sweeps on every profile. If necessary test the [longer dwells](#discovery-time) in order. Retain the first passing dwell and report any failure even at baseline. |
| Bound and measure pairing work | Count derivations on both peers through duplicate traffic, failed confirmation and repeated sweeps. Verify the [per-action limits](#cost-of-pairing). Measure 100 derivations on ESP32-C3, then repeat approval while servicing an existing terminal. Check the ordinary delivery target during enrollment. |
| Verify membership checks across sleep and reset | Verify five-minute, custom and manual-only schedules across deep sleep. Exercise piggybacked and standalone probes, a lost return packet, reset classes, invalid replies and signing limits. Document sleep outcomes. |
| Share wall time on membership checks | Connect the UTC input and sample callback, and update the sleeping example. Test zero time, a delayed first attempt after a retry, an expired reply, a modified timestamp, no second callback and a wall-clock jump without deadline or journal changes. |
| Report power for known and unfamiliar roles | Implement the device provider and common hub callback. Show the [role 16 example](../../secure_radio_protocol.md#power-from-unfamiliar-terminals) with its battery indicator and no controls. Switch to backup power and back with unchanged readings. Test both sources without a gauge, voltage alone, 0% and 100%, missing samples, all 256 source/charge encodings, undeclared reporting, delayed checks, mismatched roles, bad tags, replay after restart and unchanged wake counts. |
| Publish environmental and binary snapshots | Extend the sensor examples and hub adapters. Check all chip combinations with six independent temperature probes, an unavailable middle probe, rejected overflow, open and closed contacts, a retriggered motion interval, timer wake and periodic recovery from a missed change. |
| Verify forwarding through three repeaters | Exercise the repeater example and extend topology tests for chains, loops, diamonds and different return paths. With a forward queued, verify that [signed rejection of the repeater's own probe](../../secure_radio_protocol.md#membership-checks-and-reset-behavior) cancels the queue and disables forwarding across restart until re-enrollment. Check that a timeout, invalid signature or another member's rejection leaves forwarding active. |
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

- **Wire compatibility.** Check interoperable byte fixtures for pairing steps and all five enrolled message kinds, both phases on State and MembershipProbe and both Recognized lengths. Compile the proto3 definitions and verify both directions with independent codecs. For Command and MembershipProbe check all 12 valid hop/attempt combinations and reject the other 244 byte values. For State accept only the four hop values with attempt zero. Check that unknown kinds never reach a handler or forwarding queue. Forward a 184-byte State from a future role through an older repeater. Verify that an older hub can report power, answer checks and rotate keys without dispatching the role payload or allowing Commands. Check that a known role retains its original meaning when optional State fields are added. For each attempt, verify that forwarding preserves the nonce and the endpoint-authenticated header. Verify rejection under a different local network ID, check the eight-byte forwarding-tag truncation, and exercise an active pairing-ID collision during enrollment. Verify failure of endpoint authentication when immutable fields change even with a valid group tag.
- **Mixed PIN profiles.** Pair six- and eight-digit devices to one default hub. Include a shorter profile at a hub with an explicit lower minimum. Check that the selected profile reaches confirmation unchanged, that a disallowed peer cannot trigger password derivation, and that policy changes affect only future admissions.
- **Independent streams.** Reproduce the [lost Command example](../../secure_radio_protocol.md#evaluating-acknowledged-state). Delay the first State until a newer snapshot has been accepted. Verify that old or duplicate State never changes the displayed outputs or completes an operation twice. Check the State header independently of the payload decoder. Verify the big-endian encoding of `ack_id = 0x01020304` with and without power. Verify sensors omit the acknowledgment and a malformed known message cannot trigger a partial power event. Reject a newer snapshot whose `ack_id` regresses or exceeds the hub's working cursor. Verify that an invalid payload cannot complete any Command and that equal numeric Command and State sequence IDs have no effect on matching.
- **Membership during traffic.** Withhold Recognized for a checked State, then send another State immediately. Accept the delayed membership reply only within the original deadline. Deliver a probe before an earlier State and check their independent replay cursors. Retry a Command during a relay's pending membership check. Verify that fresh State can resolve the Command while the original check remains pending.
- **Recovery.** Cover valid forwarding changes, replay after cache expiry, membership replies bound to expired checks, old enrollments, repeated or lost final confirmation, full queues and restart at each persistence boundary. Verify that only an authoritative, freshly authenticated absence transitions a terminal to pairing lost. Exercise the [hard-reset example](../../secure_radio_protocol.md#sequence-reservations-and-hard-resets) with intact NVS, then with the active journal missing. Check that the first case skips the reservation tail and the second blocks use of the old credentials.
- **Forwarding key recovery.** Verify that a registry reset preserves repeater service. After [provisioning a fresh network](../../secure_radio_protocol.md#forwarding-key-compromise), verify that old frames fail outer authentication, then re-enroll a repeater and a sleeping terminal and confirm membership through the repeater.
- **Rotation.** Run each side against independent [wire fixtures](../../secure_radio_protocol.md#rotation-wire-example) and inject a reboot on each side of every generation commit. Require one root per generation, unique nonces per key, preserved outputs and convergence after finite loss with sufficient IDs and a working path. Include repeaters and unsupported roles.

### Physical qualification

The [earlier three-radio bench](../../validation/secure_radio/README.md) measured delivery times, transmission counts and terminal journal commits with full 75-byte synthetic reports and 44-byte ACKs. Those measurements used the prototype wire format. Repeat them with the proposed kinds, 48-, 52-, 56-, 68- and 92-byte State frames from the four terminal types, both 48- and 80-byte Recognized replies, and a 48-byte relay Command followed by relay or plug State. Battery charge and thermal bias require a physical sensor and power instrumentation. Measure the additional confirmation exchange and its wake cost separately from ordinary checks.

Measure at least 1,000 checked reports each over a direct link and chains of one, two and three repeaters with direct shortcuts unavailable. Include branching paths, an asymmetric return path and a lost first ACK. Record completion rate, transmissions, latency percentiles and awake energy. Retain the proposed 550 ms budget only if at least 99% of nominal checks complete on each profile. Otherwise measure 750 ms and return its energy and delivery tradeoff for review. Measure flash writes at the intended reporting cadence, including sequence reservation, durable acceptance and scheduled probes, and qualify storage endurance for the deployment lifetime.

Compare full-cycle charge with ordinary and retained preferences at the same sample and check cadence. Count interval lookups separately from checked registry and journal reads. Record how much storage work runs with Wi-Fi active. Verify that a warm preference cache cannot bypass checkpoint validation or a durable counter reservation.

## Caveats

Initial enrollment requires a local button press, direct radio range, access to the device’s pairing key and approval at the hub. Adding repeaters after enrollment requires no terminal visits. Membership checks have no availability guarantee in the presence of radio interference or persistent resource exhaustion. The reset-recovery promise depends on retaining the hub recovery record separately from membership data. Discovery reveals the PIN length. A shorter PIN increases the probability of a successful online guess even though the number of exchanges is bounded by the [physical action and approval rules](../../secure_radio_protocol.md#failures-retries-and-replacement).

**Shared forwarding key.** Ordinary removal affects one pairing. A copied key still passes the forwarding check anywhere a transmitter can reach a network receiver. For a small installation, v1 accepts the cost of [re-enrolling every trusted terminal and repeater](../../secure_radio_protocol.md#forwarding-key-compromise) after key exposure. This avoids coordinating a key change across sleeping devices and the repeaters they need to reach the hub. A terminal registry reset preserves the key and repeater memberships, so it cannot revoke forwarding access.

### Rejected Alternatives

#### Separate power and time packets

Separate packets could omit these fields on devices without the corresponding capability. Each would add a 16-byte header, 16-byte GCM tag and eight-byte forwarding tag, plus another opportunity for loss. The [common State fields](#command-and-state-streams) and [membership reply](#providing-wall-time) keep the same number of transmissions and avoid a separate time synchronization wake. Applications needing precise time must use another source.

#### Putting the acknowledgment in the relay protobuf or the clear header

A field in `RelayState` would leave sensors unchanged but require each future actuator to define the same metadata. A clear header field would expose the link between a snapshot and a particular Command to observers. The [encrypted State header](../../secure_radio_protocol.md#state-header) gives actuators a common encoding and keeps that link private. The enrolled capability byte fixes its position. Sensors spend no bytes on it.

[TCP acknowledges the next expected sequence number](https://www.rfc-editor.org/rfc/rfc9293.html#section-3.1). Here the header carries the highest processed Command ID. The terminal can skip a lost Command and the hub can compare the next snapshot with its goals. Requiring a contiguous stream would block newer writes on lost packets or unused IDs after a restart.

#### A separate reply for every relay Command

A dedicated reply can record what happened to a particular write. Reproducing it after a lost packet requires the terminal to retain historical results. The controller needs the current outputs, including any intervening local changes. One [acknowledged State stream](#command-and-state-streams) lets a later snapshot resolve several Commands and orders all observations the same way.

Giving every retry a new ID would let an old write undo a [local switch change](../../secure_radio_protocol.md#retries-and-local-changes). Keeping the ID lets the terminal recognize a duplicate. The attempt number still changes so repeaters can forward the retry.

#### Random starting IDs or a secret wire offset

Randomizing the actual starting ID loses half the range on average. A secret offset applied only on the wire preserves the range but reveals the exact difference between two captures. [Masking each protected attempt](../../secure_radio_protocol.md#sequence-number-protection) costs one AES block and zero extra bytes. Timing, packet counts during observation, uplink key phases, offer lengths and the pairing ID remain visible.

#### Counter rollover or extended sequence numbers

[Serial number arithmetic](https://www.rfc-editor.org/rfc/rfc1982.html#section-3.2) orders nearby packets across wrap. Reusing the same logical ID and attempt under a fixed key would repeat a [GCM nonce](https://www.rfc-editor.org/rfc/rfc5116.html#section-5.1.1). [Extended counters](https://www.rfc-editor.org/rfc/rfc4303.html#section-2.2.1) can avoid this at no wire cost but require reconstructing high bits after gaps. [Generation changes](#automatic-root-rotation) already renew keys and give each generation a fresh ID range.

#### Deterministic updates or a fresh key agreement

A [deterministic update](https://www.rfc-editor.org/rfc/rfc8446.html#section-7.2) saves 32 offer bytes and the pending secret. A copied root then suffices to calculate every subsequent root offline. [Mixing an encrypted random secret](../../secure_radio_protocol.md#automatic-root-rotation) requires a passive observer with an old root to capture at least one offer per transition. Someone who captures them all can still follow the chain. An authenticated ephemeral Diffie–Hellman exchange can help after passive compromise but requires public-key operations, shares in both directions and more exchange state. Treat suspected active compromise as a revocation and new enrollment.

#### Padding every enrolled frame to 250 bytes

Uniform 250-byte packets would hide length variation but still reveal the kind, timing and identifiers. [Four-byte rounding](#sizing-command-and-state-frames) trades some length information for shorter reports. For a weather station with both chips, power reporting and no independent probe, padding a 68-byte State to 250 adds 182 bytes on every reporting wake. Padding its 48-byte ACK adds another 202 bytes on checked wakes.

| Extra payload airtime | 500 kbps | 250 kbps |
| --- | ---: | ---: |
| One State transmission | 2.91 ms | 5.82 ms |
| Checked State and ACK, direct | 6.14 ms | 12.29 ms |
| Checked State and ACK, three repeaters each way | 24.58 ms | 49.15 ms |

These estimates use the [Long Range PHY rates](https://docs.espressif.com/projects/esp-idf/en/latest/esp32c3/api-guides/wifi-driver/overview.html#lr-throughput) and exclude contention, processing and losses. At one report every five seconds, the extra 182 bytes on each of 17,280 reports cost the sensor 50–101 seconds of transmission per day. At an illustrative 250 mA during transmission that adds 3.49–6.99 mAh per day before receive time and power conversion losses.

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
