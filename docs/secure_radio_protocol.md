# Secure radio protocol and architecture

**Proposed wire version 1**

This specification defines how roo_comms devices enroll, exchange authenticated messages over ESP-NOW and resume communication after sleep or reset. It defines the behavior required for interoperability. See the [project README](../README.md) for available features and examples.

- [Architecture](#architecture) introduces the [four terminal types](#terminal-types) and two streams and traces a [checked State across two repeaters](#one-exchange-across-two-repeaters).
- [On-air pairing](#on-air-pairing) covers [PIN profiles and shorter PINs](#pairing-key-length-and-shorter-pins), key recovery, approval, [commissioning frames](#commissioning-frame-layout), [descriptor extensions](#descriptor-extensions) and retries.
- [Enrolled traffic](#enrolled-traffic) gives the [State header and power source](#state-header), [frame sizes and padding](#frame-sizes-and-padding), [plaintext examples](#plaintext-payload-layout) and [authentication inputs](#authentication-inputs).
- [Delivery and membership](#delivery-and-membership) covers [acknowledged relay State](#relay-state-ordering), retries, membership, [automatic root rotation](#automatic-root-rotation), [wall time](#wall-time-in-recognized) and reset behavior.
- [Persistent state and deep sleep](#persistent-state-and-deep-sleep) covers [sequence exhaustion](#sequence-exhaustion) and defines what survives a restart and when to discard retained state.
- [Security boundaries](#security-boundaries) describes the effects of disclosure, compromise and delayed traffic.

## Architecture

### Roles and identity

One **hub** owns the membership registry. A **terminal** is a sensor or actuator. A **repeater** rebroadcasts a frame so the next receiver can hear it. The **hop count** counts repeater transmissions already made. A frame forwarded by three repeaters has crossed four radio links. Each leg of an exchange starts at zero.

Version 1 defines four [terminal types](#terminal-types). An environmental sensor reports measurements. A binary sensor reports a condition such as an open window. A relay controls up to eight outputs. A smart plug controls one outlet and can report electrical measurements for that outlet. Repeating is a separate infrastructure role.

Each terminal and repeater generates its own **pairing key** on first startup. This is a random decimal PIN with [4 to 10 digits](#pairing-key-length-and-shorter-pins), **six by default**. The PIN is normally printed on the enclosure. The owner can also [retrieve it over USB-C Serial](#local-recovery-over-serial). The device keeps it across enrollments. The hub needs it only while approving a pairing.

**Pairing** starts when the operator opens pairing mode on the intended hub, then holds the pairing button on the powered device for two seconds. The same press wakes a sleeping sensor. The device presents its Wi-Fi station MAC, a public **PIN profile** specifying the entry format, a **capability byte** for common State fields and a **descriptor** describing its role and hardware. The operator selects that candidate, enters its pairing key on the hub and approves it. A password-authenticated exchange proves both sides know the key without transmitting it.

Each successful enrollment creates a fresh **pairing ID** and **root key** shared by the device and hub. The hub uses the ID to look up that enrollment. The root protects ordinary traffic. All enrolled devices receive the network forwarding key to authenticate broadcasts. Only repeaters rebroadcast other devices' frames. Adding a repeater leaves terminal pairings intact. Both terminals and repeaters pin the hub's long-lived public signing key so they can verify a signed rejection even after the hub has forgotten their individual secrets.

A device may stay installed for years. To renew its keys before the sequence space runs out, the hub offers a fresh secret in an ordinary membership reply. Each **generation** is the lifetime of one per-device root and its counters. Enrollment starts generation 0. [Rotation](#automatic-root-rotation) changes that root without a button press, PIN entry or change of ownership.

#### Which keys go over the air?

Both sides use the **same device PIN** during [pairing](#pairing-exchange). The device already has it. The operator supplies a copy to the hub for this candidate. There is no hub PIN.

| Value | Size | What goes over the air |
| --- | --- | --- |
| Device PIN | 4–10 decimal digits, default 6 | Discover reveals the length. [SPAKE2](https://www.rfc-editor.org/rfc/rfc9382.html) proves knowledge of the PIN without transmitting its digits. |
| Network ID | 8 bytes | In clear in Ready and Invite. Identifies the hub's network. |
| Pairing ID | 8 random bytes | Inside encrypted Enroll, then in clear at bytes 4–11 of every enrolled frame for this pairing. Knowing it gives no authority. |
| Pairing root | 32 bytes per generation | Encrypted Enroll carries the initial random root. Each rotation carries a fresh encrypted 32-byte secret. Both sides derive subsequent roots locally. |
| Forwarding key | 32 bytes per network | Inside encrypted Enroll for every member, including repeaters. |
| Hub signing identity | 32-byte Ed25519 public key | Enroll carries the public key. The private key stays on the hub and signs UnknownPairing replies. |

See the [commissioning frames](#commissioning-frame-layout) and [encrypted credentials](#encrypted-credentials) for the exact fields.

### Command, State and membership

Each pairing carries two asynchronous application streams. Broadcasts can be lost, duplicated or reordered. Each sender assigns a four-byte **sequence ID** to each new message on its stream within a generation. The [wire encoding](#sequence-number-protection) conceals the counter. A terminal publishes a complete snapshot of its logical state, whether a Command, a local change or a sampling timer triggered it.

| Stream | Direction | Meaning of the header sequence ID |
| --- | --- | --- |
| `Command` | Hub → terminal | Identifies a new instruction. Retries keep this ID. |
| `State` | Terminal → hub | Orders snapshots. Every fresh snapshot gets a new ID, even when the values are unchanged. |

Every State has a sequence ID that orders snapshots. For terminals that accept Commands, the [encrypted State header](#state-header) also carries `ack_id`, the highest Command ID durably processed in the same generation. A State with sequence 103 and `ack_id = 41` tells the hub that Commands through 41 can no longer change the outputs if they arrive late. Packets may have been skipped.

A `RelayState` contains all logical output bits. To check a write, compare both the acknowledgment and the selected output bits. See the [lost Command example](#evaluating-acknowledged-state).

A terminal advertising [power reporting](#state-header) includes the current power source and any available battery readings in every State. Even a hub that cannot interpret the device role can [report its power](#power-from-unfamiliar-terminals). Each snapshot stands on its own. Send it once, even when requesting a membership check.

**Membership** is independent of the Command stream. A terminal can request a check on a State or send a standalone probe. The hub binds its answer to the [exact checked packet](#authentication-inputs).

- **Recognized (ACK).** The hub authenticated this State or probe under the active pairing and received it. This answers the device's membership question independently of telemetry storage or onward delivery. The same reply carries the [hub's wall time](#wall-time-in-recognized) when available.
- **UnknownPairing (NACK).** The same hub attests that the specified pairing is absent from its authoritative registry. The hub signs this answer with its long-lived identity key because the terminal's root may already be gone.

Only a membership check can solicit Recognized or UnknownPairing. Only processing a Command advances `ack_id`. Installing a new root resets it to zero.

### Sleeping sensors

A battery sensor takes its temperature reading while the board is still cool, starts the radio on the enrolled channel for a single report, then returns to deep sleep. Only a membership or rotation check keeps the receiver listening for a reply. A retained checkpoint lets the next wake continue the sequence and the configured check schedule. Powered hubs and repeaters stay available while sensors sleep.

### One exchange across two repeaters

Environmental State 81 requests a membership check. State 82 goes out while the membership ACK is in flight. The delayed ACK can still confirm membership for State 81. Each arrow traces one path taken by the broadcasts.

```mermaid
sequenceDiagram
    participant T as Sensor
    participant A as Repeater A
    participant B as Repeater B
    participant H as Hub
    T->>A: State 81, check requested, attempt 0
    A->>B: Forward, hop 1
    B->>H: Forward, hop 2
    H-->>B: Recognized for 81 with hub time if known
    T->>A: State 82, attempt 0
    A->>B: Forward, hop 1
    B->>H: Forward, hop 2
    Note over H: Update latest reading to 82
    B-->>A: Forward ACK for 81
    A-->>T: Forward ACK for 81
    Note over T: Verify ACK against saved digest of State 81 before deadline
```

## On-air pairing

### Pairing key generation and storage

Each terminal and repeater needs a device-specific pairing key before commissioning. Generate it only after confirming the record is absent. Choose the [PIN profile](#pairing-key-length-and-shorter-pins) locally and generate its exact number of independent, uniformly random decimal digits with a cryptographically secure source. For each digit, discard random bytes from 250 through 255 and take the first accepted byte modulo 10. Redraw the entire PIN if the [password scalar](#key-derivation-and-confirmation) is zero. Never derive the PIN from the MAC, boot time or a fleet-wide constant.

Commit the station MAC, profile and exact PIN together before use or display. On commit failure, discard the candidate and reread the record before retrying. On a read error, malformed record, unknown profile, wrong digit count or MAC mismatch, report a local fault and block commissioning and key display. Preserve any valid enrollment. Routine reports use the enrollment root and need no pairing key lookup.

Keep leading zeros. For example, a six-digit PIN `004271` can appear as **004 271** on the label. Display grouping is cosmetic. The hub takes exactly six ASCII digits in this example, including both zeros. Never truncate a longer entry, fill in missing digits, or submit automatically when the field fills. All-zero PINs are valid random outcomes. A fixed default PIN is forbidden.

Pairing, unpairing, a hub registry reset, a lost acknowledgment and a change to the firmware's default length all preserve the stored profile and PIN. A deliberate local key replacement or a full device erase creates a new PIN under the current local profile. Update any printed copy at that time. Changing the PIN affects future admission. Revoking an existing enrollment is a separate operation.

#### Pairing key length and shorter PINs

**Version 1 defaults to six decimal digits.** Each device announces a single public `pin_profile` in [Discover](#commissioning-frame-layout). A hub can show the right keypad and digit count for different devices in the same pairing window. The device never sends the digits or accepts a request to change profiles.

The profile is one binary byte. Values `0x04` through `0x0A` mean exactly 4 through 10 ASCII decimal digits respectively, including every intermediate length. For example, `0x06` means six digits. All other values are reserved. Zero never means PIN-less pairing. Every profile uses the same [cryptographic suite and work factor](#key-derivation-and-confirmation).

| `pin_profile` | PIN format | Chance of success for one online guess |
| --- | --- | ---: |
| `0x04` | 4 digits | 1 in 10,000 |
| `0x05` | 5 digits | 1 in 100,000 |
| `0x06` | **6 digits (default)** | 1 in 1,000,000 |
| `0x07` | 7 digits | 1 in 10,000,000 |
| `0x08` | 8 digits | 1 in 100,000,000 |
| `0x09` | 9 digits | 1 in 1,000,000,000 |
| `0x0A` | 10 digits | 1 in 10,000,000,000 |

The table assumes uniform device-generated keys and an attacker without [physical access](#local-recovery-over-serial). Under the [PAKE security assumptions](https://www.rfc-editor.org/rfc/rfc8125.html#section-1), recording a SPAKE2 exchange gives no offline test for guesses. A live peer gets one guess per distinct exchange. [Retries](#failures-retries-and-replacement) repeat the same exchange. Ten distinct guesses against the same four-digit PIN would give a 1 in 1,000 chance of success, but would require ten separate opportunities. Increasing the PBKDF2 iteration count leaves those odds unchanged.

During an open pairing window, a fake hub can try to guess the PIN stored by the device. A fake terminal can try to guess that same PIN when the operator enters it at the hub. If the hub approves that candidate and the proof succeeds, the impostor receives a new pairing root and the shared forwarding key. This is why even a sensor with no controls affects the whole network. The public [network and pairing IDs](#which-keys-go-over-the-air) are never treated as secrets.

**Hub policy.** The hub has its own minimum length, six digits by default. Accept profiles at or above that minimum within the v1 range. For example, a default hub accepts both six- and eight-digit devices. Four- and five-digit PINs require an explicit lower minimum on the hub. Changing the minimum affects new admission and replacement only. Existing enrollments continue to work. An advertisement can never lower the minimum. The [build settings](design/proposed/secure_radio_protocol.md#pairing-key-length) control device generation and hub admission independently.

**Before approval**, treat the profile as an unauthenticated input hint. Reject a missing, unknown or disallowed profile before sending Ready, prompting for digits or deriving a password. Recheck it on unicast Discover and at approval. Never fall back to another profile. The operator must compare the requested digit count with the full printed or locally recovered PIN and cancel on a mismatch. A modified profile can disrupt discovery or mislead the display, but both peers must confirm the same Discover bytes before credentials are installed.

**Proximity and PIN-less pairing.** Received signal strength (RSSI) can help the operator locate a candidate. Transmit power and the radio environment affect the reading, so no threshold proves proximity or compensates for fewer digits. The button press and hub approval limit when pairing can happen. Without a secret or another trusted way to authenticate the intended peer, those actions alone leave either side open to pairing with the wrong device. Version 1 therefore requires the key even when only one nearby candidate responds.

### Local recovery over Serial

Physical access to the device is sufficient to obtain its pairing key. Treat the local USB port and the connected computer as trusted. The recovery gesture prevents accidental printing. A USB bridge can drive the button input on some boards, so the gesture provides no proof of a human press. Never offer readout over a remote console or forward the recovery output to one.

Pairing and cancellation use the exposed button alone. Key recovery requires a full power cycle and a USB-C data cable. A sleeping sensor's [native USB Serial port](https://docs.espressif.com/projects/esp-idf/en/stable/esp32c3/api-guides/usb-serial-jtag-console.html#sleep-mode-considerations) can disappear from the computer, so the owner starts with the device powered off.

1. Disconnect USB and any other supply. Remove or disconnect the batteries.
2. Hold the pairing button and connect USB-C to a trusted computer to power the device.
3. Open the serial console at 115200 baud within 15 seconds of power-on. On a board that cannot detect an open console, press Enter within that window to confirm readiness.
4. Read the station MAC and the complete PIN including leading zeros, then release the button.

Prefer a button GPIO that allows normal startup while held and supports [deep-sleep wakeup on either level](https://docs.espressif.com/projects/esp-idf/en/stable/esp32c3/api-reference/system/sleep_modes.html).

At power-on, sample the button as soon as the input is configured, before loading or generating the key. If released, continue immediately with no prompt or delay. If pressed, latch the readout request even if the owner releases the button before the key is ready. Allow up to 15 seconds from power-on for console readiness. On timeout, discard the request without printing.

Once the console is ready and the key is committed, print the MAC, digit count and complete stored PIN once and finish transmitting the line before sleeping. Connecting USB to an already powered device, opening Serial during normal operation and waking from sleep never authorize disclosure.

**The power-on press is consumed**, including on timeout or a storage fault. Ignore it until release, even across timer wakes. A new press is required to start pairing. Follow the [button wake rules](#discovery-and-approval) if the button remains down.

**Development boards using BOOT.** On the original ESP32, holding GPIO0 low through reset selects the [serial bootloader](https://docs.espressif.com/projects/esptool/en/latest/esp32/advanced-topics/boot-mode-selection.html). Only on boards with this restriction, leave BOOT released through power-on. Keep the radio off during readout. Once the key is ready, prompt for a press to begin within two seconds. On a UART bridge, the deliberate short press after the prompt also confirms readiness in place of Enter. Release in under two seconds to print the key. A two-second hold starts pairing without printing it. Measure the hold from the start of the press, even if the prompt expires first. Use this fallback only on a trusted local connection because [USB control lines can drive GPIO0](https://docs.espressif.com/projects/esptool/en/latest/esp32/advanced-topics/boot-mode-selection.html#automatic-bootloader).

| State at startup | After showing the key |
| --- | --- |
| Already paired | Resume normal operation with the same hub, pairing ID, active generation, any pending rotation and durable counter reservations. Apply the usual cold-boot rule for unused sequence numbers. |
| New or unpaired | Keep the committed key available for the first enrollment. Wait for a separate pairing action. |
| Pairing lost | Preserve the lost status. The owner can use the recovered key to pair again. |

Readout is local and works with the hub offline. It never opens a pairing window, rotates a key, clears an enrollment or resets a counter. A missing cached key alone never authorizes disclosure.

Keep the key out of automatic startup output, crash reports and ordinary logs. The hub masks keypad entry and clears the digits after approval, failure, hub cancellation or expiry. It cannot recover the device's key later. [OWASP logging guidance](https://cheatsheetseries.owasp.org/cheatsheets/Logging_Cheat_Sheet.html#data-to-exclude)

### Discovery and approval

The operator opens a two-minute pairing window on the intended hub. The device handles the button independently of its reporting schedule.

| Button event | Device action |
| --- | --- |
| Fresh press during normal operation, including a button wake | Start the hold timer and inhibit deep sleep, even if a report finishes. On a button wake, keep the radio off until the press is resolved. |
| Release before two seconds | Resume the existing reporting schedule. If nothing is due or pending, go back to sleep for the remaining interval. |
| Held for two seconds | Open the device's two-minute pairing window once. Release leaves pairing active. |
| New press while pairing | Cancel locally and consume this press until release. If the device has sent step 5, the hub can already commit. Follow [lost-confirmation recovery](#failures-retries-and-replacement) in that case. |

**Button wake rules.** Normally arm wakeup on the pressed level. A stuck button can drain the battery by keeping the sensor awake or waking it repeatedly. If a consumed press is still down after recovery, cancellation, completion or timeout, arm wakeup on the released level and allow sleep. Preserve that choice across timer wakes while held. On release, rearm wakeup on press and resume the schedule. Keep the next reporting deadline across button wakes and skip missed sampling periods. Apply the [checkpoint rules](#persistent-state-and-deep-sleep) independently of the button state.

Both devices show a pairing indicator while their windows are open. The pairing device broadcasts Discover on each locally permitted channel, listening for Ready before moving to the next channel. The [proposed dwell](design/proposed/secure_radio_protocol.md#discovery-time) is 100 ms per channel, subject to radio qualification. Closed hubs stay silent. Count repeated responses with the same hub MAC and network ID once.

| Distinct ready hubs | Action |
| --- | --- |
| None after a complete sweep | Sweep again while the window remains open. |
| Exactly one after a complete sweep | Return to its channel and repeat Discover by unicast. Only this hub presents the candidate's MAC, PIN profile, [capabilities](#discover-capabilities) and [descriptor](#descriptor-extensions) for approval. |
| Two at any point before installing credentials | Abort locally and ask the operator to close the other window. If the hub already committed, follow [lost-confirmation recovery](#failures-retries-and-replacement). |

The operator matches the MAC and PIN length to the device, enters the full PIN on the hub and approves that candidate. Show the role, MAC and required length together. Only enable approval after the input matches the [accepted profile](#pairing-key-length-and-shorter-pins). Steps 2–6 use unicast between the two station MACs. The hub needs no preloaded device secrets or online registry. Enrolled repeaters ignore commissioning frames.

**What the operator verifies.** Direct reception and the MAC help locate the device. Discovery is unauthenticated. A matching MAC, PIN profile, capability byte, descriptor or nonce cannot establish that two requests came from the same physical device. Only after verifying the device proof in step 5 does the hub know that its peer knows the pairing key for this exchange. See [pairing key length and shorter PINs](#pairing-key-length-and-shorter-pins) for the limits of proximity checks and online guessing.

### Pairing exchange

Use [SPAKE2 with explicit mutual confirmation](https://www.rfc-editor.org/rfc/rfc9382.html#section-3.1) and the P-256/SHA-256/HKDF/HMAC suite. The hub creates its network ID, group forwarding key and Ed25519 signing identity locally and stores them separately from membership records.

| Meaning | Hub | Pairing device |
| --- | --- | --- |
| RFC party and identity | A, six hub station MAC bytes | B, six device station MAC bytes |
| Fresh session nonce | H, 16 random bytes | D, 16 random bytes |
| SPAKE2 masking point | RFC P-256 M | RFC P-256 N |
| Public share | pA, sent in Invite | pB, sent in Request |
| Confirmation proof | cA, verified by the device | cB, verified by the hub |

Time runs downward. The numbers on the radio messages are their wire step values. This example follows the successful path with one ready hub.

```mermaid
sequenceDiagram
    actor O as Operator
    participant D as Pairing device
    participant H as Hub
    O->>H: Open pairing window
    O->>D: Long-press pairing button
    Note over D: Generate fresh device nonce D
    D->>H: 1 Discover (broadcast MAC, nonce D, PIN profile, capabilities, descriptor)
    H-->>D: 0 Ready (hub MAC, network, channel)
    Note over D: Finish channel sweep and select sole ready hub
    D->>H: 1 Discover (same bytes, unicast)
    Note over D,H: Repeat Discover every second pending approval
    H-->>O: Show requester MAC, capabilities and required PIN length
    O->>H: Check length, enter full PIN and approve
    H->>D: 2 Invite (fresh hub nonce H, share pA)
    Note over H: Start 10-second wait for Request
    D->>H: 3 Request (fresh device share pB)
    H->>D: 4 Hub proof (cA)
    Note over D: Verify hub proof
    D->>H: 5 Device proof (cB)
    Note over H: Verify device proof, commit pairing and cache reply
    H->>D: 6 Enroll (encrypted credentials)
    Note over D: Authenticate reply, install credentials and pin hub key
```

A subsequent membership check reports completion to the hub.

#### Commissioning frame layout

Offsets start at zero in the ESP-NOW payload. Ranges include both ends. Every commissioning packet begins with the same 28 bytes.

| Offset | Bytes | Field | Value |
| ---: | ---: | --- | --- |
| 0–3 | 4 | Magic | ASCII `ROOP` |
| 4 | 1 | Wire version | 1 |
| 5 | 1 | Step | 0–6 as listed below |
| 6–11 | 6 | Device station MAC | Display order, echoed by the hub |
| 12–27 | 16 | Device nonce D | Fresh for a new discovery, unchanged through step 6 |

The remaining fields follow in the order shown. Reject extra or missing bytes.

| Step | Sender | Byte ranges after the common header | Total bytes |
| --- | --- | --- | ---: |
| 0 Ready | Hub | 28–33 hub MAC, 34–41 network ID, 42 channel | 43 |
| 1 Discover | Device | 28 `pin_profile`, 29 [capabilities](#discover-capabilities), 30 onward serialized `PairingDescriptor` | 30 + descriptor bytes, 32–94 |
| 2 Invite | Hub | 28–43 hub nonce H, 44–49 hub MAC, 50–57 network ID, 58 channel, 59–123 hub share pA | 124 |
| 3 Request | Device | 28–43 H, 44–108 device share pB | 109 |
| 4 Hub proof | Hub | 28–43 H, 44–75 cA | 76 |
| 5 Device proof | Device | 28–43 H, 44–75 cB | 76 |
| 6 Enroll | Hub | 28–43 H, 44–147 encrypted credentials, 148–163 AES-GCM tag | 164 |

Match device-originated packets to the radio source MAC. For Ready, check the hub MAC against the source and the channel against the receive channel. Require the selected hub as source thereafter. Match Invite to the selected hub MAC, network and legal channel. Reject inconsistent nonces, PIN profiles, capabilities or descriptors. Use the same Discover bytes for broadcast and unicast.

#### Discover capabilities

Discover carries the PIN format and common device capabilities in separate bytes. The role descriptor occupies the rest of the packet, so its length is implicit. Check that the received payload is **32–94 bytes** before subtracting 30. Decode exactly `packet_size - 30` bytes starting at offset 30, with no trailing padding.

| Offset | Bits | Meaning |
| --- | --- | --- |
| 28 | 7–0 | [PIN profile](#pairing-key-length-and-shorter-pins), unchanged by capabilities |
| 29 | 0 (`0x01`) | `reports_power_state` selects three bytes of power data at the start of every State. |
| 29 | 1 (`0x02`) | `accepts_commands` selects a four-byte acknowledgment after any power data. |
| 29 | 7–2 (`0xFC`) | Reserved. Send zero and reject any set bit in v1. |

Read byte 29 before interpreting the role. Validate the [role constraints](#terminal-types) before sending Ready and again at approval. An unfamiliar role can use any combination of the two defined bits. This lets a hub locate [power data](#power-from-unfamiliar-terminals) without understanding the role.

For example, after the common header, `06 01 12 04 08 01 10 01` announces a six-digit PIN and power reporting. The last six bytes describe a sensor with both chips. The same model without power reporting sends `06 00 12 04 08 01 10 01`. Only byte 29 differs.

#### Descriptor extensions

Allow **up to 64 bytes for the serialized `PairingDescriptor`**, including protobuf tags and lengths. The 28-byte commissioning header, PIN profile and capability byte are outside that budget. Every combination of common capabilities leaves the full descriptor slot available.

| Device | Byte 29 | Descriptor bytes | Discover bytes | Unused bytes in the 250-byte payload budget |
| --- | --- | ---: | ---: | ---: |
| Environmental sensor with both chips | `00` | 6 | 36 | 214 |
| Same sensor with power reporting | `01` | 6 | 36 | 214 |
| Eight-port relay | `02` | 4 | 34 | 216 |
| Same relay with power reporting | `03` | 4 | 34 | 216 |
| Largest descriptor | Any valid value | 64 | 94 | 156 |

Encode exactly one length-delimited role field and no other top-level fields. The shortest descriptor is two bytes, for example `22 00` for a repeater. Require the embedded length to consume the remaining bytes exactly. With a one-byte role tag and length, the nested role has at most 62 bytes. A two-byte role tag leaves at most 61 bytes.

New roles can use any unassigned valid protobuf field number in the [descriptor oneof](#protobuf-bodies) without changing the wire version. Keep existing numbers and meanings stable. Add optional capabilities inside the role only when older hubs can safely ignore them. If a new capability is essential to interpreting a snapshot, assign a new role so an older hub can still enroll it as unsupported.

| What the hub receives | Required behavior |
| --- | --- |
| Known role | Enforce the [role constraints](#terminal-types). Reject invalid known values such as a relay with zero ports. |
| Well-formed unknown role | Show the MAC and role number as unsupported. Allow explicit enrollment, [power reporting](#power-from-unfamiliar-terminals), membership checks and rotation. Disable Commands and role-specific events. As with all enrollments, approval grants access to the shared forwarding key. |
| Missing or multiple roles, reserved capability bits, invalid wire type or malformed descriptor | Reject discovery. Never interpret a decode error as a new role. |

Preserve the capability byte and exact descriptor together through approval, transcript authentication, durable storage and root rotation. An unsupported role remains an active member after restart. Never treat it as a repeater or issue a signed absence because its application schema is unknown. An older hub can answer a checked State as well as a standalone probe.

#### Terminal types

The descriptor identifies the installed hardware. State reports what the terminal can observe now. One typed role groups related inputs, measurements and controls, so the hub knows, for example, which outlet a power reading describes.

| Field | Role | Descriptor and behavior |
| ---: | --- | --- |
| 2 | `EnvironmentalSensor` | Advertise each installed chip and 0–6 independent temperature probes. At least one chip or probe is required. Publish one [sample](#environmental-and-binary-sensors) per reporting interval. |
| 3 | `Relay` | Declare 1–8 ports. Support masked writes and reads of the complete output bitmap. |
| 4 | `Repeater` | Empty role. No application State, power reporting or Commands. Use standalone membership probes. |
| 5 | `BinarySensor` | Declare one condition and, for motion or vibration, the [hold time](#environmental-and-binary-sensors). Report changes and refresh periodically. |
| 6 | `SmartPlug` | One switched outlet. Advertise voltage, current, active power and cumulative energy independently. Support [absolute writes and reads](#smart-plugs). |

Among the defined roles, require `accepts_commands` for Relay and SmartPlug and reject it for EnvironmentalSensor, BinarySensor and Repeater. A repeater must also leave `reports_power_state` false. Set `reports_power_state` on a terminal that can report its active power source, even without a battery gauge. Switching supplies or losing a reading never changes the capability byte. Any change to these framing flags requires a new enrollment.

#### Key derivation and confirmation

In all byte formulas, `+` concatenates bytes. Quoted labels are ASCII without a trailing NUL. The [RFC 9382 transcript and confirmation rules](https://www.rfc-editor.org/rfc/rfc9382.html#section-3.3) use the identities, points and proofs from the table above.

| Stage | Exact inputs and operation | Result |
| --- | --- | --- |
| Password derivation | PBKDF2-HMAC-SHA-256 with the exact advertised number of ASCII PIN digits, salt `"roo_comms/v1/pin" + pin_profile + device MAC`, 10,000 iterations | 48 bytes |
| Password scalar | Interpret those bytes as an unsigned big-endian integer modulo the P-256 subgroup order | RFC scalar w. Reject zero. |
| Share exchange | Encode both shares as uncompressed SEC1 points. Validate each received point before use. | 65 bytes per share |
| Pairing context | SHA-256 of `"roo_comms/v1/pair" + Discover + Invite + Request` using each complete packet once, including its header | 32 bytes, called C |
| Mutual confirmation | Supply C as [RFC key-confirmation AAD](https://www.rfc-editor.org/rfc/rfc9382.html#section-4). Verify cA before sending cB. Verify cB before committing enrollment. | Proofs of 32 bytes each and a 16-byte shared secret Ke |
| Enrollment key | HKDF-SHA-256 with input Ke, salt C and info `"roo_comms/v1/enroll"` | 16 bytes, for this exchange only |

The password input contains only the digits, including leading zeros. Exclude separators, padding and terminators. After the fixed label, the salt uses only the single binary profile byte and the six raw MAC bytes. Capabilities do not enter the password derivation. The device uses its stored profile and original Discover. The hub uses the profile and exact Discover approved by the operator. [SPAKE2 confirmation](https://www.rfc-editor.org/rfc/rfc9382.html#section-4) binds that profile, the capability byte, the descriptor and both MACs through C. A disagreement fails confirmation. Never send the PIN, its hash or a MAC keyed directly by it.

For a reproducible example, use the public test PIN `004271`, profile `0x06` and device MAC `02 00 00 00 00 01`. The password bytes are `30 30 34 32 37 31`. PBKDF2 produces the following 48 bytes before scalar reduction.

```text
ec2b3d98b70f96ab1e949624c126f4cb
925b0eb3e2f14568ab7d3098451f83ff
203a06fab8bd70f51bbc6b4e798bff44
```

#### Encrypted credentials

After verifying the device proof, the hub seals the following 104 bytes once with AES-128-GCM under the enrollment key. Use a 12-byte all-zero nonce and the clear Enroll bytes 0–43 as associated data. Retransmit cached bytes on loss.

| Plaintext offset | Bytes | Field |
| --- | ---: | --- |
| 0–7 | 8 | Fresh pairing ID |
| 8–39 | 32 | Fresh device root |
| 40–71 | 32 | Group forwarding key |
| 72–103 | 32 | Hub Ed25519 public key |

A fresh enrollment starts generation 0 and initializes the two independent sender counters and all receive cursors locally. The initial `ack_id` is always zero. Enroll needs no initial sequence or acknowledgment field. See [sequence allocation and replay](#sequence-allocation-and-replay).

### Failures, retries and replacement

Allow one distinct PAKE exchange per device button press and one per explicit hub approval. Only identical retransmissions can reuse a live exchange. Close on failed confirmation, cancellation or expiry and discard ephemeral secrets. Each distinct exchange gives the peer another opportunity to test a guess. Starting another exchange requires a new press, fresh nonces and shares, and new hub approval. Rate limits apply across claimed MACs so changing addresses cannot multiply guesses within an approval window. The [PIN profile](#pairing-key-length-and-shorter-pins) determines the odds per guess. Keep derived password material out of logs.

If the enrollment reply is lost, the device retries its proof while the hub already has a committed pairing.

```mermaid
sequenceDiagram
    participant D as Pairing device
    participant H as Hub
    D->>H: 5 Device proof
    Note over H: Commit pairing and cache encrypted reply
    H--xD: 6 Enroll lost
    D->>H: 5 Same device proof
    H-->>D: 6 Cached Enroll reply
    Note over D: Verify and install credentials
```

**Waiting for human approval (step 1).** On the selected hub's channel, the device repeats the identical unicast Discover once per second until it receives Invite or its two-minute pairing window closes. The hub keeps one candidate per requester MAC. No Discover extends either window.

| Event at the hub | Action |
| --- | --- |
| Identical Discover while waiting for approval | Keep the candidate and any masked digits. |
| Only device nonce D changes before approval, with the same MAC, profile, capability byte and exact descriptor | Replace the pending Discover and preserve the operator's input. Approval binds to the displayed candidate's current transaction. |
| PIN profile, capability byte or descriptor changes for the pending MAC, or the operator selects a different candidate | Clear all digits and invalidate the selection before accepting input again. Recheck the profile, capabilities and descriptor before presenting a replacement. Never carry over a prefix. An unrelated advertisement leaves the current selection alone. |
| Approval starts an exchange | Freeze the approved Discover, consume the approval once and clear the digits. While waiting for Request, answer an identical Discover with the saved Invite. Ignore competing Discover packets for this MAC while the exchange is active. |
| Exchange ends and the hub window is still open | Ignore repeats of the finished Discover. Present a fresh Discover with a different D immediately for new approval. Never transfer an earlier approval to it. |

Local device cancellation sends no authenticated notice to the hub. If the device starts again during an active exchange, its repeated Discover can become a candidate once the hub's exchange ends or times out. The operator can also cancel and reopen the hub window. Preserving partially entered digits before approval never authorizes a proof exchange.

**Waiting for a radio reply (steps 2–5).** The hub starts its first ten-second reply timer when it sends the post-approval Invite. The device starts its first reply timer when it receives Invite and sends Request. Each side resends its outstanding packet once per second while waiting. Advancing to the next outbound step starts a fresh ten-second timer for that reply. A duplicate elicits the saved response and does not extend the timer. Stop waiting at the earlier of the reply deadline and the local pairing-window deadline. Retries reuse identical bytes and never repeat encryption.

**Recovering the final reply (step 6).** During the two-minute transaction lifetime the hub can return cached step 6 for the identical verified step 5 and a live, unrevoked enrollment, including after a restart **only if** the original expiry was recorded against trustworthy UTC and current trustworthy UTC is still within that window. A clockless hub retries the cached final reply during the original boot using its monotonic timer. Reboot after commit closes its recovery window. The membership remains committed. An incomplete replacement leaves the device with its previous credentials. Start pairing again on the device and explicitly approve replacement at the hub. Reopen the hub window if it has closed. Restarting a timer on boot would extend authorization indefinitely. Expire unfinished approval on cancellation, timeout or loss of trustworthy expiry state. Cap discovery entries at 16 and active approvals at four.

For an already registered MAC, show the existing device and require explicit replacement approval before retiring its pairing. A MAC collision, discovery or failed proof cannot evict a member. The hub retires the selected previous entry atomically with successful enrollment. The device retains its previous credentials until it verifies step 6. If all copies of that reply are lost, the previous local record can receive UnknownPairing. Reopen pairing to recover.

## Enrolled traffic

### Enrolled frame format

Each transmission is one ESP-NOW Long Range broadcast. Within the 250-byte payload limit the frame contains exactly four consecutive regions. Offsets start at zero and include both ends. The network ID, nonce and membership check digest are computed locally and occupy no wire bytes.

| Region | Location | Contents |
| --- | --- | --- |
| Header | 0–15 | Public fields and a masked sequence ID. Integers use big-endian order |
| Body | Starts at 16 | Ciphertext of the kind-specific body below, or zero bytes |
| Endpoint authenticator | Immediately after body | 16-byte AES-GCM tag, or 64-byte Ed25519 signature for kind 5 |
| Forwarding tag | Last 8 bytes | Truncated HMAC over the network ID and all preceding wire bytes |

#### Header bytes

| Byte offset | Bytes | Field |
| --- | ---: | --- |
| 0–1 | 2 | High 12 bits are the enrolled magic `0x52C`. Low four bits are version 1. Send `52 C1` in big-endian order. |
| 2 | 1 | Packed counters. Bits 3–0 hold the hop count. Bits 7–4 hold the attempt. |
| 3 | 1 | [Packed kind and flags](#message-kinds). Bits 5–0 select the kind. Bits 7–6 are specific to that kind. |
| 4–11 | 8 | Pairing ID. The hub generates a cryptographically random ID at enrollment and redraws on collision with an active ID. |
| 12–15 | 4 | [Masked sequence ID](#sequence-number-protection) for kinds 1–4. Kind 5 copies these four bytes from the check verbatim. Any wire value is possible, including zero. |

| Byte 2 | Decode | Allowed |
| --- | --- | --- |
| Bits 7–4 | `attempt = byte >> 4` | 0 for State. 0–2 for Command and MembershipProbe. Membership replies echo the checked attempt. |
| Bits 3–0 | `hop = byte & 0x0F` | 0 at origin, 1–3 after forwarding. Never forward hop 3. |

Pack byte 2 as `(attempt << 4) | hop`. For example, the first retry starts at `0x10` and reaches `0x13` after three repeaters. Validate both full nibbles before normalizing the hop. The example applies to a Command, a MembershipProbe or a reply to that probe.

The 16-byte header aligns the body relative to the frame start. Read and write byte sequences explicitly because the radio buffer itself can start at any address. Reject a wrong magic or version. Commissioning keeps the separate [`ROOP` format](#commissioning-frame-layout).

#### Message kinds

Read `kind = byte[3] & 0x3F`. The two high bits are public and authenticated. A hub that no longer has the root needs to recognize a membership check. A hub changing keys needs to select the right root before decrypting a device packet.

| Kind | Direction | Bit 7 (`0x80`) | Bit 6 (`0x40`) | Valid byte 3 values |
| --- | --- | --- | --- | --- |
| 1 Command | Hub → terminal | Zero | Zero | `0x01` |
| 2 State | Terminal → hub | `key_phase` | `check_membership` | `0x02`, `0x42`, `0x82`, `0xC2` |
| 3 MembershipProbe | Device → hub | `key_phase` | Zero | `0x03`, `0x83` |
| 4 Recognized | Hub → device | Zero | Zero | `0x04` |
| 5 UnknownPairing | Hub → device | Zero | Zero | `0x05` |

For State and MembershipProbe set `key_phase` to the low bit of the sender's generation. Only the hub can have a [staged successor](#automatic-root-rotation). The phase selects a candidate root. Only successful authentication and validation can promote it. Repeaters forward either phase unchanged, independently of their own generation.

For example, a State requesting a check in generation 1 has byte 3 equal to `0xC2`. A standalone probe in that generation uses `0x83` because a probe always requests a reply. Neither reply echoes the flags. Its [check digest](#authentication-inputs) already covers the entire request byte.

| Kind | Body | Effect |
| --- | --- | --- |
| 1 Command | Padded `Command` | Process the instruction and publish current State. |
| 2 State | Optional State header + padded `State` | Report a snapshot. Only a State with bit 6 set requests a membership reply. |
| 3 MembershipProbe | Empty | Request a membership reply. |
| 4 Recognized | Encrypted `utc_ms` and optional `rotation_secret` | Confirm a checked State or probe, supply [wall time](#wall-time-in-recognized) and optionally [renew the root](#automatic-root-rotation). The authenticated body length distinguishes the two forms. |
| 5 UnknownPairing | Empty, signed | Report authoritative absence for a checked State or probe. |

Every State originates at attempt 0, including one prompted by a retried Command. A hub can authenticate and use it without a pending Command. A repeater's own pairing permits probes only. Accept commissioning frames only in the [pairing states](#on-air-pairing).

The six-bit kind has 64 possible values. Assign a new value when framing, direction or authentication changes. Extend a protobuf selection within an existing kind when its size and behavior still fit. Endpoints and repeaters accept only the nine listed values of byte 3. Check this byte, the attempt, the hop and the [length](#frame-sizes-and-padding) before allocating body buffers. An endpoint rejects wrong directions, selections that differ from the enrolled role and unsupported operations. For an enrolled but unfamiliar role the hub processes only [common State data](#power-from-unfamiliar-terminals). Unsupported traffic never establishes absence. Older repeaters can carry new encrypted selections within known kinds. They cannot carry new kinds.

#### State header

The [enrolled capability byte](#discover-capabilities) fixes the header length H for every snapshot of this pairing. Start at offset 16. Include `power_state` first when advertised, then `ack_id` for terminals that accept Commands. Omit absent fields entirely. There is no per-packet presence byte. Encrypt the header, State protobuf and [zero padding](#frame-sizes-and-padding) together.

| `reports_power_state` | `accepts_commands` | H | Power offsets | `ack_id` offsets | State protobuf starts at |
| --- | --- | ---: | --- | --- | ---: |
| No | No | 0 | — | — | 16 |
| Yes | No | 3 | 16–18 | — | 19 |
| No | Yes | 4 | — | 16–19 | 20 |
| Yes | Yes | 7 | 16–18 | 19–22 | 23 |

**Command acknowledgment.** Encode `ack_id` as an unsigned big-endian 32-bit integer, [zero until the first Command is processed](#sequence-allocation-and-replay). A terminal that accepts Commands uses one durable Command cursor per generation, shared across all operations. A sensor omits this field even when requesting a membership check.

**Power reporting.** Bytes 16–17 contain `power_state.battery_mv` as unsigned big-endian millivolts or `0xFFFF` when unavailable. In byte 18 bit 7 is `on_battery` and bits 6–0 encode `battery_percent`. If the source is unknown, send the complete **no report** marker `FF FF 7E`. Test for it before interpreting the source bit. A reporting device always includes these three bytes. A device without the capability sends none.

| Byte 18 | Active supply | Remaining battery charge |
| --- | --- | --- |
| `0x00`–`0x64` | External | 0–100% |
| `0x7F` | External | Unavailable |
| `0x80`–`0xE4` | Battery | 0–100% |
| `0xFF` | Battery | Unavailable |
| `0x7E` | Unknown | No report, valid only with `battery_mv = 0xFFFF` |

For a known source, set bit 7 when the battery is supplying the device and clear it when external power is supplying it. The low seven bits hold a whole percentage or `0x7F` for unavailable. Zero percent means empty. Reject all other encodings. Never infer the header layout from the byte values.

Battery voltage and charge are independent and describe the battery even while the device runs on external power. The terminal estimates the percentage. For example, a device with a 3000 mV backup battery at 80% sends `0B B8 50` on external power and `0B B8 D0` after switching to battery. With no battery readings, send `FF FF 7F` on external power or `FF FF FF` on battery. Show older readings only with their age. Power reporting never schedules an extra wake, packet or membership check.

Only State carries `ack_id`. The hub has no need to acknowledge every snapshot. When a terminal needs confirmation that the hub still recognizes its pairing, it uses a [membership check](#membership-checks-and-reset-behavior).

### Protobuf bodies

The [capability byte](#discover-capabilities) determines the common State fields. `PairingDescriptor` contains only the role selection. Use the same field number for that role in the descriptor, Command and State wherever it appears.

```proto
syntax = "proto3";

package roo.comms;

// Role and hardware advertised from Discover offset 30. Exactly one role is required.
message PairingDescriptor {
  message EnvironmentalSensor {
    // Includes temperature and relative humidity from one AHT20.
    bool has_aht20 = 1;
    // Includes temperature and pressure from one BMP280.
    bool has_bmp280 = 2;
    // Number of independent temperature sensors, 0 through 6. Excludes
    // both chip temperatures above. Probe indices stay fixed after pairing.
    uint32 temperature_probe_count = 3;
  }

  message Relay {
    // Number of independently switchable outputs, 1 through 8.
    uint32 port_count = 1;
  }

  // Infrastructure only. No Command or State payload.
  message Repeater {}

  message BinarySensor {
    // Meaning of an active input.
    enum Type {
      kGeneric = 0;      // Input asserted.
      kContact = 1;      // Contact open.
      kMotion = 2;       // Motion within the hold interval.
      kOccupancy = 3;    // Occupied.
      kWaterLeak = 4;    // Water detected.
      kLiquidLevel = 5;  // Level at or above the configured threshold.
      kVibration = 6;    // Vibration within the hold interval.
    }

    // One condition per terminal.
    Type type = 1;
    // Milliseconds to stay active after the latest detection. Use 1–60000
    // for motion or vibration and zero for other types.
    uint32 hold_ms = 2;
  }

  // One switched outlet. Each flag enables an independent meter reading.
  message SmartPlug {
    bool measures_voltage = 1;  // RMS voltage.
    bool measures_current = 2;  // RMS current.
    bool measures_power = 3;    // Active power consumed.
    bool measures_energy = 4;   // Cumulative energy consumed.
  }

  // The field number identifies the role across all three messages.
  oneof role {
    EnvironmentalSensor sensor = 2;
    Relay relay = 3;
    Repeater repeater = 4;
    BinarySensor binary_sensor = 5;
    SmartPlug smart_plug = 6;
  }
}

// Select the operation for the enrolled actuator.
message Command {
  oneof contents {
    RelayCommand relay = 3;
    SmartPlugCommand smart_plug = 6;
  }
}

// One complete snapshot. Any common fields precede this protobuf.
message State {
  oneof contents {
    EnvironmentalSensorState sensor = 2;
    RelayState relay = 3;
    BinarySensorState binary_sensor = 5;
    SmartPlugState smart_plug = 6;
  }
}

message RelayCommand {
  // Required. Bit 0 selects port 1. Zero requests a snapshot.
  optional uint32 mask = 1;
  // Required. Desired logical values on selected ports. Send zero on reads.
  optional uint32 outputs = 2;
}

message SmartPlugCommand {
  // Absent reads the outlet. Explicit false turns it off and true turns it on.
  optional bool on = 1;
}

message EnvironmentalSensorState {
  // One Celsius reading per independent probe in installation order.
  // Length equals temperature_probe_count. NaN marks a missing reading.
  repeated float probe_temperatures_celsius = 1 [packed = true];
  // Omit unavailable chip readings. Keep the two temperatures distinct.
  optional float aht20_temperature_celsius = 2;
  optional float aht20_humidity_percent = 3;  // Relative humidity.
  optional float bmp280_temperature_celsius = 4;
  optional float bmp280_pressure_pa = 5;  // Absolute pressure in pascals.
}

message RelayState {
  // Required. Bit 0 is port 1. A set bit means the logical output is on.
  optional fixed32 outputs = 1;
}

message BinarySensorState {
  // Required even when false. The descriptor defines the condition.
  optional bool active = 1;
}

message SmartPlugState {
  // Required logical switch position, independent of the measured load.
  optional bool on = 1;
  // Report only advertised and currently available measurements.
  optional float voltage_volts = 2;  // RMS volts.
  optional float current_amps = 3;   // RMS amperes.
  optional float power_watts = 4;    // Active power in watts.
  optional fixed64 energy_wh = 5;    // Whole watt-hours since meter reset.
}
```

### Frame sizes and padding

All sizes below count the complete ESP-NOW payload. Offsets start at zero and include both ends. The membership layouts below have fixed sizes. Recognized has exactly two allowed lengths. Verify the GCM tag over the complete body and the check binding before processing either form. Even an empty encrypted body has a GCM tag.

| Kind | Body bytes | Ciphertext range | Endpoint authenticator | Forwarding tag | Total bytes |
| --- | ---: | --- | --- | --- | ---: |
| 3 MembershipProbe | 0 | — | GCM 16–31 | 32–39 | 40 |
| 4 Recognized, time only | 8 | 16–23 | GCM 24–39 | 40–47 | 48 |
| 4 Recognized, time and rotation secret | 40 | 16–55 | GCM 56–71 | 72–79 | 80 |
| 5 UnknownPairing | 0 | — | Signature 16–79 | 80–87 | 88 |

For Command and State, let P be the serialized protobuf length including the outer selection tag and its length. H is zero for Command and comes from the [enrolled capabilities](#state-header) for State. The outer header, GCM tag and forwarding tag occupy 16 + 16 + 8 = **40 bytes**.

| Application layout | H | Bytes before padding | Maximum P |
| --- | ---: | ---: | ---: |
| Command or State without common fields | 0 | 40 + P | 208 |
| State with power only | 3 | 43 + P | 205 |
| State with acknowledgment only | 4 | 44 + P | 204 |
| State with both fields | 7 | 47 + P | 201 |

Append the fewest zero bytes needed to make the frame a multiple of four. The padding length is `(4 - ((H + P) % 4)) % 4`, from zero to three. Encrypt the padded body as one unit. Reject oversize messages locally. Never truncate or split a snapshot. All multiples of four from **44 through 248 bytes** are legal application frame lengths. The largest uses 208 ciphertext bytes and leaves two bytes of the 250-byte ESP-NOW limit unused.

| Region for a frame of F bytes | Inclusive offsets |
| --- | --- |
| Outer header | 0–15 |
| Ciphertext | 16 through F − 25 |
| GCM tag | F − 24 through F − 9 |
| Forwarding tag | F − 8 through F − 1 |

A weather station with both chips and no independent probes uses 22 protobuf bytes. Without power reporting it sends 62 bytes plus two padding bytes, or **64 bytes**. With power it sends 65 bytes plus three padding bytes, or **68 bytes**. A routine membership reply adds 48 bytes and an offer adds 80 instead.

**What an observer learns.** The pairing ID links transmissions across rotations. An observer can count frames in range and see their kind, length, timing, uplink phase and rotation offers. Masked sequence fields hide the number of allocations between captures. Discovery advertises the capabilities and descriptor in clear.

Four-byte rounding can reveal which optional readings are present. To keep the position of port 8 private, `RelayState.outputs` uses a fixed-width bitmap. With the fields defined here, all 256 output combinations of an eight-port relay produce a 52-byte State without power reporting or a 56-byte State with it.

#### Plaintext payload layout

The Command protobuf starts at frame offset 16. The State protobuf starts at 16 + [H](#state-header). Each selection is one [length-delimited protobuf field](https://protobuf.dev/programming-guides/encoding/#length-delimited). For today's roles, one tag byte and one length byte precede the N submessage bytes, so P = 2 + N. Use [explicit presence](https://protobuf.dev/programming-guides/field_presence/) where a zero or false value differs from absence. Protobuf [`fixed32`, `fixed64` and `float` values](https://protobuf.dev/programming-guides/encoding/#non-varint-numbers) are little-endian. Encode the two `RelayCommand` bitmaps as minimal unsigned varints. A value of 0–127 takes one value byte and 128–255 takes two.

The last two columns give total frame sizes or their bounds. Power reporting affects State only.

| Selection | Tag | N | Selected submessage | Without power | With power |
| --- | --- | ---: | --- | ---: | ---: |
| RelayCommand | `0x1A` | 4–6 | Required `mask` and `outputs` | 48 | 48 |
| SmartPlugCommand | `0x32` | 0 or 2 | Absent `on` reads, present writes | 44 | 44 |
| EnvironmentalSensorState | `0x12` | 0–46 | Packed temperature probes and optional chip readings | 44–88 | 48–92 |
| RelayState | `0x1A` | 5 | Required `fixed32 outputs` | 52 | 56 |
| BinarySensorState | `0x2A` | 2 | Required `active` | 44 | 48 |
| SmartPlugState | `0x32` | 2–26 | Required `on` and optional readings | 48–72 | 52–76 |

| Example | State header in hex | Serialized protobuf in hex | Append before encryption |
| --- | --- | --- | --- |
| Command, read outputs | — | `1A 04 08 00 10 00` | 2 zero bytes |
| Command, turn port 1 OFF | — | `1A 04 08 01 10 00` | 2 zero bytes |
| Command, turn port 1 ON | — | `1A 04 08 01 10 01` | 2 zero bytes |
| Command, turn port 8 ON | — | `1A 06 08 80 01 10 80 01` | Nothing |
| Command, read plug | — | `32 00` | 2 zero bytes |
| Command, turn plug OFF | — | `32 02 08 00` | Nothing |
| State, relay OFF before the first Command | `00 00 00 00` | `1A 05 0D 00 00 00 00` | 1 zero byte |
| State, port 2 ON, `ack_id = 41` | `00 00 00 29` | `1A 05 0D 02 00 00 00` | 1 zero byte |
| State, port 8 ON, `ack_id = 42` | `00 00 00 2A` | `1A 05 0D 80 00 00 00` | 1 zero byte |
| Same relay State with external power and no battery readings | `FF FF 7F 00 00 00 2A` | `1A 05 0D 80 00 00 00` | 2 zero bytes |
| State, one probe at 20 °C, on battery at 3000 mV and 80% | `0B B8 D0` | `12 06 0A 04 00 00 A0 41` | 1 zero byte |
| State, closed contact without power reporting | — | `2A 02 08 00` | Nothing |
| State, closed contact, on battery at 2800 mV | `0A F0 FF` | `2A 02 08 00` | 1 zero byte |
| State, plug ON, external power, `ack_id = 42` | `FF FF 7F 00 00 00 2A` | `32 02 08 01` | 1 zero byte |

The authenticated kind chooses the outer schema, so both relay selections can use tag `0x1A`. For relays, bit 0 is port 1. Reject masks or reported outputs outside the declared port count. For a relay read, send both Command fields as zero. A zero mask always reads the outputs. Ignore desired bits outside the mask.

#### Decoding and future extensions

1. **Check the frame length.** Endpoints and repeaters accept the entire [application length range](#frame-sizes-and-padding) in four-byte increments. Membership lengths are specific to their kind. A repeater verifies the forwarding tag and forwards opaque bytes. It never needs a role decoder.
2. **Authenticate before parsing.** Verify GCM over the full ciphertext including padding. Compute H from the authenticated enrollment, require room for H and a selection, and validate the present common fields. Decode the outer tag and length as minimal protobuf varints from offset 16 + H. Compute P from both varint widths and N. Never scan for the last nonzero byte. Zero can be a real field value.
3. **Check the envelope.** Require exactly one length-delimited selection with the enrolled role number. Check bounds before adding lengths. Require exactly the prescribed zero padding. Validate the selected message's protobuf wire structure within N bytes. Reject truncated fields, illegal tags and lengths, invalid common fields or an unexpected role before publishing anything.
4. **Decode supported roles.** Pass exactly P bytes to the typed decoder. Reject malformed or duplicate singular fields, missing required values, nonminimal `RelayCommand` varints and readings outside the advertised capabilities. Encode booleans as 0 or 1. Never fall back to partial reporting after a known message fails validation. Apply [State ordering](#state-ordering-and-command-acknowledgments) before advancing any cursor or publishing an observation.

For example, a future State role numbered 16 with a 130-byte submessage has tag `82 01` and length `82 01`. P is 134 bytes. With both common fields the unpadded frame needs 181 bytes, so it travels in 184 bytes with three zero bytes. There is no new message kind or version.

For known roles, skip unknown optional State fields only when the original snapshot remains complete and meaningful. The current submessage sizes above describe today's encoders. Apply the full frame limits when skipping extensions. Never ignore an unknown operation in a Command. Use a [new role](#descriptor-extensions) for incompatible semantics.

#### Power from unfamiliar terminals

A hub can report the battery of a paired device even if its firmware predates that device type. Only the authenticated enrollment determines whether a role is unfamiliar. An unknown sender or an unexpected selection on a known pairing cannot use this path.

1. For a registered unsupported role, perform the same authentication, header, envelope and wire checks above. Skip the bounded role submessage without interpreting its fields. A recognized binary sensor with an unknown classification still requires a valid `BinarySensorState`.
2. Apply the same generation, replay, acknowledgment (when present) and [State ordering](#state-ordering-and-command-acknowledgments) rules. Commit the new State cursor before publishing. A duplicate or delayed State may qualify for a [membership reply](#membership-checks-and-reset-behavior) but cannot replace the last power sample.
3. If advertised, expose only the common `power_state` with its device, generation and State ID. Report an unavailable sample for `FF FF 7E`. Without the capability, publish no power event. Continue membership checks and [rotation](#automatic-root-rotation). Never dispatch role data, issue Commands, resolve application goals or grant repeater privileges on this basis.

**Example.** Discover ends with `06 03 82 01 00`. The PIN profile is `06`, the capability byte `03` advertises power and Command support, and descriptor `82 01 00` selects unfamiliar role 16. Its decrypted State body `0B B8 D0 00 00 00 00 82 01 02 08 01` occupies 12 bytes with no padding. The hub reads 3000 mV, 80% and battery operation, validates acknowledgment zero and skips the two role bytes `08 01`. The complete frame is 52 bytes. The device remains labeled unsupported.

### Header integrity and replay protection

A repeater changes the hop count. The endpoints authenticate everything else, including the attempt number and the entire packed kind byte. The forwarding tag protects the hop count on each radio link. In the tables below, `+` concatenates bytes and `first(n, value)` takes the first n bytes.

#### Authentication inputs

| Value | Bytes | Construction |
| --- | ---: | --- |
| `network` | 8 | Local network ID |
| `wire` | 16 | Bytes 0–15 exactly as transmitted, including the masked sequence |
| `plain` | 16 | For kinds 1–4, the same header with the logical unsigned big-endian ID at 12–15 |
| `prefix(h)` | 24 | `network + h`, with byte 2 of the header alone replaced by `h[2] & 0xF0` to clear the mutable hop count |
| `ciphertext` | By kind | All encrypted bytes, including any State header, padding, timestamp and rotation secret |
| `checkDigest` | 16 | `first(16, SHA256(prefix(check.wire) + check.ciphertext + check.GCMtag))` for the exact checked State or probe attempt |
| `keyContext` | 9 | Pairing ID at 4–11 followed by the decoded six-bit kind encoded as one byte (`wire[3] & 0x3F`) |
| GCM key | 16 | HKDF-SHA-256 of the selected generation root with salt `network` and info `"roo_comms/v1/aead" + keyContext` |
| Sequence protection key | 16 | Same derivation with info `"roo_comms/v1/sn" + keyContext` |
| GCM nonce | 12 | Seven zero bytes + one decoded attempt byte + `plain[12..15]` |

Use [HKDF](https://www.rfc-editor.org/rfc/rfc5869.html) Extract then Expand and the [ASCII label convention](#key-derivation-and-confirmation). Each kind has a single direction. Derive separate keys for every pairing, generation, kind and purpose. Use the decoded kind for dispatch and key derivation. Preserve both high bits in the GCM associated data, check digest, forwarding fingerprint and forwarding tag.

| Kinds | Endpoint protection | Exact associated data or signed bytes |
| --- | --- | --- |
| 1 Command, 2 State, 3 MembershipProbe | AES-128-GCM | `prefix(plain)` |
| 4 Recognized | AES-128-GCM | `prefix(plain) + checkDigest` |
| 5 UnknownPairing | Ed25519 with the hub identity key | `"roo_comms/v1/unknown" + prefix(wire) + checkDigest` |

#### Sequence number protection

A fixed offset would expose the difference between two IDs. Use a fresh mask for each protected attempt, following the [DTLS record number construction](https://www.rfc-editor.org/rfc/rfc9147.html#section-4.2.3). The receiver can calculate it before learning the ID it needs for the nonce.

1. For kinds 1–4, seal with the **logical** ID in both the nonce and associated data. Take `sample = first(16, ciphertext + GCMtag)`. For an empty probe this is the entire tag. An ordinary Recognized uses its eight ciphertext bytes and the first eight tag bytes.
2. Encrypt that one block with AES-128 under the sequence protection key. XOR the first four output bytes with `plain[12..15]` in byte order to produce `wire[12..15]`. All other bytes stay unchanged.
3. For kind 5 the hub can lack the root. Set byte 3 to `0x05`, copy the checked attempt and **masked** ID, compute the digest on the received wire representation, then sign. Never unmask or encrypt this echo.
4. For every kind append `first(8, HMAC-SHA-256(forwardingKey, network + wire + ciphertext + endpointAuthenticator))` using the actual hop count. The authenticator is the GCM tag or signature.

Check public framing and the forwarding tag before cache admission. For State and MembershipProbe the hub selects the active root or its single [staged successor](#automatic-root-rotation) by phase. Drop the frame if neither matches. A device opens Commands and Recognized replies with its installed root. The hub seals a reply under the generation that authenticated the check, promoting a staged successor before replying. Apply the same XOR, reconstruct the nonce and associated data, then verify GCM. Reject a logical ID of zero. Never use an unauthenticated ID for ordering, allocation or side effects. For kind 5 verify the [signature](https://www.rfc-editor.org/rfc/rfc8032.html) and exact pending attempt under the [membership rules](#membership-checks-and-reset-behavior). Forwarders need only the wire form. See the [complete wire example](#rotation-wire-example).

#### Sequence allocation and replay

| Event | Sequence ID | Attempt |
| --- | --- | --- |
| New Command (1), State (2) or MembershipProbe (3) | Next ID from the originating endpoint | 0 |
| Recognized (4) | Next hub ID | Copy the checked attempt |
| UnknownPairing (5) | Echo the masked ID of the checked attempt without allocating an ID | Copy the checked attempt |
| Retry Command or MembershipProbe | Keep original ID and plaintext | Increment and seal once with the new nonce |
| Repeat the same attempt | Copy saved protected bytes | Unchanged |
| Forward | Preserve original ID | Preserve original attempt. Change only hop and forwarding tag |

Each endpoint has its own unsigned 32-bit send counter per pairing and generation, shared across its kinds. Initialize the send and receive cursors to zero when installing a fresh root. The first new message in each direction uses ID 1. Allocate serially and follow the [durable reservation rules](#sequence-reservations-and-hard-resets). Gaps are valid. Compare IDs as ordinary unsigned integers within the same generation. [Rotate the root](#automatic-root-rotation) before exhausting the range. Never wrap under the same root.

**Why zero works.** A terminal that accepts Commands starts with no processed Command. Its `ack_id = 0` is unambiguous because zero is never a message ID. The hub might first send Recognized with ID 1. Until the terminal processes Command 2 it still reports zero, then it reports 2. Sending an initial acknowledgment in Enroll would add no information. The same rule applies on rotation. A restart under existing keys restores the durable cursor.

**Why the first ID is predictable.** Only the endpoints need the logical ID. [GCM requires unique nonces under a key](https://www.rfc-editor.org/rfc/rfc5116.html#section-3.2). Fresh generation roots, separate keys by kind, durable sequence allocation and distinct attempts provide that uniqueness. A random starting point would reduce the usable range and could never make a lost journal safe. Never seal new data with a previously used key, sequence and attempt. Order snapshots by State ID and compare `ack_id` only with Command IDs for the same pairing and generation.

| Receiver decision | Rule |
| --- | --- |
| Process Command | Compare the hub sequence with the terminal's durable last Command ID. Follow the [relay](#relay-state-ordering) or [smart plug](#smart-plugs) rules for retries and stale Commands. |
| Accept State | Apply the [State ordering rules](#state-ordering-and-command-acknowledgments). Evaluate any [membership check](#membership-checks-and-reset-behavior) separately, even on a delayed State. |
| Accept MembershipProbe | Track probe IDs separately from State IDs. Accept a new ID or a retry of the latest probe. |
| Match Recognized or UnknownPairing | Require a live membership check, matching pairing and transmitted attempt in the live generation. Verify against the saved digest for that attempt before the deadline. Close once. |
| Accept UnknownPairing | Additionally match the four echoed wire bytes and verify the signature with the pinned hub key. A hub without the root can compute the digest from the received check. |

Before sending a membership check, save the four masked ID bytes, `checkDigest` and the monotonic start of each transmitted attempt. The digest never goes on air. The echo and digest cost 20 bytes for a checked State and at most 60 for a three-attempt probe. A delayed answer to any sent attempt can still complete the check. Reset abandons pending checks but keeps committed rotation state. Command senders need no digest history. Each State authenticates any common fields and the snapshot together.

## Delivery and membership

### Bounded multi-hop forwarding

Use a maximum of **three repeater transmissions per direction**. An origin sends hop 0. After outer authentication, a repeater receiving hop 0, 1 or 2 can rebroadcast with hop incremented by one and an updated forwarding tag. A destination accepts hops 0 through 3. A hop-3 copy is never eligible for forwarding and must not occupy a forwarding cache entry. Each State and membership reply originates at hop 0. No node needs a parent or a reverse route.

To bound loops and duplicates, each repeater forwards a given protected attempt at most once while its cache entry lives. Identify it by `first(16, SHA256(prefix(wire) + ciphertext + endpointAuthenticator))` using the [authentication inputs](#authentication-inputs). This keeps altered immutable bytes from reserving the genuine attempt's cache slot by identity alone. Cache before scheduling, jitter by 3–15 ms, and keep the lowest eligible hop heard before transmission. Discard later copies after sending. A longer path arriving first can reduce reach for that attempt. A fresh attempt gives forwarding another opportunity.

Use 64 entries with a two-second lifetime, eight queued transmissions and a rolling maximum of 32 forwards per second per repeater. Drop new work when full. Application and membership traffic share these budgets. For R reachable repeaters a single protected attempt costs at most 1 + R broadcasts while caches remain live, even in a diamond topology. Three serial repeaters add up to 45 ms of forwarding jitter per direction before radio, scheduling and storage delays. Measure a return path across three repeaters before selecting wake budgets.

### Membership checks and reset behavior

The device chooses the routine check interval locally. The default is **five minutes** (300,000 ms). When enabled, request a check on the first reporting wake, then on the first eligible State at or after the interval since the last attempt. A check can ride on that State or use a standalone probe. A sleeping terminal never wakes solely to meet this schedule. Powered terminals and repeaters can issue a probe when due.

An explicit check or probe starts a new interval. A missed reply leaves the schedule running from the attempt. Zero disables routine checks. Explicit checks and [mandatory renewal](#automatic-root-rotation) still work. Retain the configured interval alongside the remaining time. If the interval changes between wakes, keep the validated sequence cursor and start the new schedule on the next eligible State. Interval selection needs no packet field or hub negotiation.

Permit one pending check per pairing. A checked State has a single attempt. Keep the pending digest until completion or expiry. While a check is pending and [ordinary IDs remain](#sequence-exhaustion), publish fresh State immediately with new IDs, attempt 0 and `check_membership` clear. This includes State prompted by a Command. These sends leave the pending check and deadline intact.

Check framing and the forwarding tag before deciding membership. Use the [check digest](#authentication-inputs) to bind each membership reply to the triggering packet. An eligible positive reply follows the [rotation policy](#automatic-root-rotation) and [sender limits](#sequence-exhaustion).

| Hub's authoritative view | Decision |
| --- | --- |
| Active pairing, checked State | Verify endpoint authentication, role, body and sequence. For an [unfamiliar enrolled role](#power-from-unfamiliar-terminals), apply the common validation rules. Send Recognized when the ID is at least the durable checked State cursor and no more than 31 sender positions behind the latest accepted State. Newer IDs qualify. |
| Active pairing, standalone probe | Authenticate the probe and accept a new ID or a retry of the latest probe. This works even for an [unsupported role](#descriptor-extensions). |
| Absent pairing, including deliberate removal | Require a structurally valid check or probe and valid forwarding tag. The hub lacks the root and can only verify public fields, lengths and outer authentication. Echo the masked bytes and attempt and sign UnknownPairing. |
| Invalid check or uncertain registry | Stay silent. Authentication failure, unsupported data, incomplete boot, stale replicas and storage errors never authorize UnknownPairing. |

Advance the State and checked State cursors monotonically within each generation. Count gaps in the 31-position window. Probes never advance either cursor. A delayed State eligible for Recognized still cannot overwrite a newer snapshot or change any Command outcome. Suppress duplicate membership replies for the same attempt for two seconds.

The arrows show logical endpoints. The same outcomes apply when a State carries the check or repeaters carry the frames.

```mermaid
sequenceDiagram
    participant T as Terminal
    participant H as Hub
    T->>H: 3 MembershipProbe or 2 State with check
    alt Hub authenticates a check for an active pairing
        H-->>T: 4 Recognized, encrypted utc_ms or zero, optional rotation offer
        Note over T: Verify reply and record time of recognition
    else Hub confirms pairing absent from its registry
        H-->>T: 5 UnknownPairing, signed empty-body reply
        Note over T: Verify pinned hub signature and signal pairing lost
    else Deadline expires without a valid matching reply
        Note over T: Mark unconfirmed, retain pairing and check later
    end
```

Accept a reply only before the deadline after authenticating it against a saved attempt of the current check. Match the pairing and attempt. The saved digest binds the phase of the original check. For a signed NACK also compare the four echoed wire bytes with that exact attempt. Close the pending exchange once. Consecutive misses can be displayed as loss of contact.

On a verified UnknownPairing for the device's own live check, immediately stop application traffic, membership checks and rotation under that pairing. A repeater must also stop accepting frames for forwarding and discard all queued forwards, including those waiting for jitter timers. Persist pairing-lost status before reporting it. Keep these functions disabled across restarts until a new user-approved enrollment succeeds. A timeout, an invalid reply or a rejection addressed to another device leaves forwarding enabled.

#### Wall time in Recognized

A device can learn approximate wall time during an existing membership check. The hub places one unsigned 64-bit big-endian value in the encrypted body at offsets 16–23. `utc_ms` is Unix time in milliseconds, sampled while processing the checked packet and before sealing the reply. Send zero when the hub lacks trustworthy UTC. Never wait for a clock update to answer. Neither MembershipProbe nor UnknownPairing carries a timestamp.

Verify the forwarding tag, live check, attempt, GCM tag with the saved check digest and original deadline before exposing any time. A valid reply with zero or an unusable time still confirms membership. Discard values outside the application's supported time range before clock arithmetic. An expired, duplicate or unmatched reply supplies neither a new membership result nor a clock sample. A retransmission of the same protected reply keeps its original timestamp.

For a nonzero sample, expose the hub value, local monotonic receipt time and elapsed milliseconds since the **matching attempt** began. For example, a reply to attempt 0 arriving after 190 ms has a possible transit delay of up to 190 ms even if attempt 1 went out 30 ms ago. The elapsed time bounds the network and processing delay, subject to local timer error. It says nothing about the accuracy of the hub clock. Use the sample for display or approximate logging.

The protocol never sets the system clock. Keep retries, membership scheduling, hold times and pairing windows on monotonic time. Never use a received sample to justify an enrollment recovery, accept stale traffic, reset a sequence or authorize a time-sensitive action. A device without a running clock across sleep can wait for its next ordinary check.

#### Automatic root rotation

A hub can renew a member's keys during a check even through repeaters. This also works for a repeater's own membership and for an unsupported terminal using a checked State or standalone probe. Keep the pairing ID, PIN, role, network, forwarding key and pinned signing identity. No PIN exchange or operator approval occurs. A retired pairing cannot be renewed.

**When to rotate.** The hub offers renewal on the next eligible check when its configured interval elapses (default **90 days** since enrollment or last promotion). Zero disables only this timer. Use trusted hub UTC when available, otherwise count elapsed uptime. Losing an age estimate can defer calendar rotation. The [counter thresholds](#sequence-exhaustion) always apply independently.

Also offer renewal if the authenticated check ID or the hub's next reply ID is at least `0xC0000000`, or if the hub already has a staged successor for the generation that authenticated this check. A device approaching exhaustion simply sends a check. Its ID supplies the trigger. The hub never pushes an unsolicited Recognized.

**Key derivation.** For one successor, draw a fresh, cryptographically random 32-byte `rotation_secret` at the hub. An offer is an 80-byte Recognized, encrypted under the **current** generation and bound to the check. Keep `utc_ms` at 16–23 and append the secret at 24–55 before encryption. Use [HKDF-SHA-256](https://www.rfc-editor.org/rfc/rfc5869.html#section-2) exactly as follows.

| Input | Value |
| --- | --- |
| Input key material | Current 32-byte pairing root |
| Salt | All 32 bytes of `rotation_secret`, kept confidential |
| Info | ASCII `roo_comms/v1/rotate` without a terminator |
| Output | Next 32-byte pairing root |

Never reuse the same secret for two transitions. Both peers derive the successor's traffic and sequence protection keys from this new root. Never send the new root directly, log the secret or retain a permanent copy of the original root.

**Example transition.** The device can be a sleeping sensor. Each arrow uses the indicated generation. The first pair of messages replaces one routine membership exchange.

| Step | Sender → receiver | Generation | What the receiver commits |
| --- | --- | --- | --- |
| 1 | Device → hub, checked State or MembershipProbe | G | Hub accepts the check. When due, it stores one pending secret alongside G **before** sending step 2. |
| 2 | Hub → device, 80-byte Recognized with secret | G | Device verifies the live reply, installs G+1 and records that confirmation is due. |
| 3 | Device → hub, fresh MembershipProbe | G+1 | Hub authenticates under the staged successor, promotes G+1 and records probe acceptance **before** replying. |
| 4 | Hub → device, ordinary 48-byte Recognized | G+1 | Device verifies the new check and clears confirmation due. |

**Changing generation.** Serialize the transition with packet processing. Each endpoint atomically commits the new root, incremented local generation, fresh sender reservation state and reset receive cursors, including `ack_id = 0`. Preserve the output target, current physical settings and meter totals. Invalidate old checkpoints and retire in-flight work. The next new ID in either direction starts at 1 under its own new keys, subject to [durable reservations](#sequence-reservations-and-hard-resets). Record the first accepted incoming ID as part of promotion. Never let a crash expose a new cursor with an old root or reset a live generation twice.

An unresolved old Command finishes unconfirmed. Keep the previous observation as historical. Publish fresh actuator State under G+1 and compare it with any still-desired goal before issuing a corrective Command with a fresh ID. Neither an old acknowledgment nor a delayed old Command applies to G+1. A phase bit repeats after two rotations. Always verify with the actual generation key.

**Loss and restart.** As in [DTLS key updates](https://www.rfc-editor.org/rfc/rfc9147.html#section-8), the hub needs evidence that its peer changed keys before it can retire the old generation.

| Interruption | Recovery |
| --- | --- |
| Lost offer or device reset before installation | Keep G active at the hub and continue accepting eligible G traffic. Repeat the **same staged secret** on later valid G checks, each bound to its own digest with a fresh reply ID. Never replace a pending secret on timeout, reboot or another request. |
| Device installed G+1, proof lost | Device uses only G+1, including after a restart. Send the confirmation probe at the first opportunity. A fully valid G+1 State can also trigger promotion ahead of the probe. Validate against fresh cursors before committing or delivering it. |
| Lost final reply or reboot after promotion | Hub answers subsequent valid G+1 checks normally. A fresh authenticated Recognized under G+1 confirms installation. Never reset cursors again when retrying. |
| Late G traffic after promotion | Discard it. A phase mismatch, unavailable root or failed authentication for an active pairing never authorizes UnknownPairing. |
| Removal or replacement | Retire the entire old pairing, including staged material. A later check for an authoritatively absent pairing follows the signed absence rules. |

Keep at most one candidate successor. Erase superseded roots, secrets and cached keys once their transition is durably complete. A failed commit leaves the previous committed state authoritative. Stay silent if it cannot be identified. Old traffic can never roll a device back.

A confirmation probe starts a **new** check with its own [deadline](#transmission-deadlines). Send it in the same wake if the budget allows, otherwise on the next normal wake. While confirmation is due, continue publishing under the installed root and retry the check on the [maintenance schedule](#sequence-exhaustion). Reboots discard old radio attempts. They preserve the obligation to confirm.

#### Rotation wire example

Use consecutive byte values in each inclusive hex range. Network `00–07`, pairing ID `08–0F`, root `10–2F`, forwarding key `30–4F`, rotation secret `50–6F`. Start in generation 0. Hop, attempt and both timestamps are zero. The first probe's emergency ID triggers the offer. Only step 3 sets the phase bit, even though steps 3 and 4 both use generation 1. The [check digest](#authentication-inputs) is `712837f248ece7e31c97a8a303eb3204`. The resulting root is `cd30ad42ab6ec632c14d7126417462013908fc001662f97eaf55721f006806fd`. These values are for testing only.

| Step | Logical ID | Byte 3 | Complete frame in hex |
| --- | --- | --- | --- |
| 1 Probe | `0xFFFF0000` | `0x03` | `52c1000308090a0b0c0d0e0f97a2689664ddb2344f372337e9b88f709caef58d64a590483fda119f` |
| 2 Offer | 42 | `0x04` | `52c1000408090a0b0c0d0e0f79a84d221fe376e1be1fe4f4fd12c6c4fef32f0c232116b5524e60da7d92a1748ac00682b974ffc45790d87a7608ba84510aad0f9574050320a2bcc7c6efb40468cde0ba` |
| 3 Probe | 1 | `0x83` | `52c1008308090a0b0c0d0e0fa3bb8eeadaea2a5cd1dc023489724b2f09c348d8cc8ce46af2bc3c86` |
| 4 Recognized | 1 | `0x04` | `52c1000408090a0b0c0d0e0f481c2e89077a50e1d978d3b79096b968a9c8986035b2c72c8e25597461f98b73e81a94f1` |

#### Hub registry reset and recovery

While initializing or recovering from accidental database corruption the hub stays silent about absence. Treating a failed read as an empty registry would let a storage fault unpair an entire installation. A normal hub restart restores registry, keys and counters. A **registry reset** atomically retires all terminal memberships, including unsupported roles and their pending rotations. It preserves repeater memberships and their journals so a sleeping terminal can receive signed absence over its original path. Remove a repeater individually to retire it. The reset preserves the network ID, channel, forwarding key and signing identity in a separate recovery record. Only after reset completion can the hub sign absence. A total wipe, replacement hub, unavailable forwarding key or changed channel can leave the terminal with silence. A different signing identity cannot establish that the original hub forgot the device. Recover through user-approved pairing in that case. Protect the recovery record against rollback and copying to concurrently active hubs.

#### Forwarding key compromise

**Ordinary removal** retires one pairing at the hub. Other pairings remain valid, although removing a repeater can interrupt coverage. A repeater that verifies [its own signed rejection](#membership-checks-and-reset-behavior) stops forwarding. Removal cannot invalidate a copy of the network forwarding key. Every member receives that key, including sensors that never forward traffic. Both [root rotation](#automatic-root-rotation) and a [registry reset](#hub-registry-reset-and-recovery) preserve it.

A valid [group tag](https://www.rfc-editor.org/rfc/rfc3740.html#section-5.3) shows that someone with the key authenticated the frame. It cannot identify which member did so. A radio within range of even one repeater can use a copied key to consume forwarding capacity and delay or displace legitimate traffic. The transmitter can be a compromised device already on site. The forwarding key alone cannot decrypt readings, authorize Commands, forge State or sign a rejection.

**To retire an exposed forwarding key**, v1 requires re-enrollment of every device that will remain in service. There is no online group key update.

1. Isolate the compromised device. Leave it out of the new network until it can be trusted again. Replace any exposed device PIN and its printed copy before re-enrollment.
2. Retire the old installation and provision a fresh network ID and random forwarding key on the trusted hub. Start with an empty registry and stop accepting the old key.
3. Bring each trusted repeater and terminal into direct range of the hub and complete [pairing](#on-air-pairing) again. Return repeaters to service and verify a membership check from each device at its installed location.

Plan for an interruption until devices and their paths are restored. The new hub cannot answer membership checks authenticated with the old forwarding key. Start pairing locally without waiting for a signed rejection. Replacing the key restores the forwarding filter. Radio interference remains possible without credentials.

### Application delivery and sleep

Serialize processing per pairing and generation. Maintain separate durable receive cursors for Command, State and MembershipProbe. A higher authenticated ID for that kind is new, an equal ID is a duplicate and a lower ID is stale. Verify authentication before responding to duplicates. Limit each Command or probe attempt to one triggered transmission per two seconds. Under resource pressure suppress excess transmissions. Limit UnknownPairing signatures separately to four per second per hub and one per check digest per two seconds.

A membership ACK proves recognition and authenticated receipt at the protocol endpoint. Persist the receive cursor before application side effects. Applications needing durable telemetry can atomically store the reading or inbox entry with the State sequence, then publish once.

#### Environmental and binary sensors

Both types publish complete snapshots without `ack_id`. Neither accepts Commands. Both can request membership on an ordinary report.

**Environmental sensors.** AHT20 provides temperature and relative humidity. BMP280 provides temperature and pressure. Keep the two temperatures distinct. Include only available readings from advertised chips, using Celsius, percent and pascals. Report finite values. An absent chip field means unavailable for this sample.

A **temperature probe** is an additional independent temperature sensor, for example a wired sensor in a water tank. The descriptor's `temperature_probe_count` is 0–6 regardless of which chips are installed. Neither chip temperature counts toward the six. With no chips, at least one probe is required. The table assumes all advertised readings are present.

| Installed chips | Probes | Sensor submessage | State protobuf P | Frame without power | Frame with power |
| --- | ---: | ---: | ---: | ---: | ---: |
| Neither | 6 | 26 bytes | 28 bytes | 68 bytes | 72 bytes |
| Either one | 6 | 36 bytes | 38 bytes | 80 bytes | 84 bytes |
| Both | 6 | 46 bytes | 48 bytes | 88 bytes | 92 bytes |

Set `temperature_probe_count` at pairing. Use one packed `probe_temperatures_celsius` field with exactly that many floats in stable probe order, omitting it for zero probes. A failed probe occupies its slot with a quiet NaN (send bits `0x7FC00000`). Treat NaN as missing only in this array. Reject infinities. Never move a later probe into a missing slot. For example, two probes with the first disconnected report [NaN, 20 °C]. The second reading still belongs to probe 2.

**Binary sensors.** Publish an explicit boolean at startup, on each change and on a periodic refresh (default five minutes) so a lost change can be repaired. For a sleeping sensor schedule the refresh as a reporting wake. Combine simultaneous triggers into a single State.

| Type | Meaning of `active = true` |
| --- | --- |
| `kGeneric` | Input asserted |
| `kContact` | Contact open |
| `kMotion`, `kVibration` | Detection within the hold interval |
| `kOccupancy` | Occupied |
| `kWaterLeak` | Water detected |
| `kLiquidLevel` | Level at or above the configured threshold |

Motion and vibration require `hold_ms` from 1 through 60,000. Each detection restarts the interval. Report true on entry and false on expiry. Keep a monotonic timer running or schedule a wake for expiry. All other types require zero. For an unknown classification, apply the [common reporting rules for unfamiliar terminals](#power-from-unfamiliar-terminals). These snapshots describe current conditions. A missed true/false cycle cannot be reconstructed or used to count events.

#### State ordering and Command acknowledgments

For a terminal that accepts Commands, set `ack_id = 0` at enrollment and at each generation change. Only a valid Command with a higher ID can advance the terminal's durable Command cursor. Within a generation, membership traffic and local changes leave it unchanged. Capture the cursor and the complete snapshot together with a fresh terminal sequence ID. This includes periodic updates, local changes and State triggered by retries.

The hub accepts a newer authenticated State even without an outstanding Command. If `ack_id` is present, reject an advancing State whose acknowledgment is below the last accepted one or above the hub's working send cursor. On restart that cursor starts at the end of the previous [reservation](#sequence-reservations-and-hard-resets). Persist the State ID and any acknowledgment together before publishing power, reporting role data or evaluating Commands. A delayed or invalid snapshot cannot update these values.

A State **covers** a Command in the same pairing and generation when `ack_id >= command_id`, where `command_id` is the Command's header sequence ID. Stop retrying every covered Command. The role determines how to evaluate its effect. Future Commands must tolerate gaps and provide enough information in State to evaluate the current result. Operations requiring proof of every intermediate action need a separate delivery contract.

#### Relay State ordering

The relay terminal owns the complete logical output state. Use its durable Command cursor for the [State header](#state-header) and its current outputs for `RelayState`.

| Received Command ID | Terminal action |
| --- | --- |
| Greater than `ack_id` | Merge the selected output bits with the terminal's current target. Atomically persist the complete target and the new Command ID, even for a read or a write that changes no bits. Apply any changed outputs, then publish State. |
| Equal to `ack_id` | Leave the target untouched. Publish fresh State with the current outputs, subject to duplicate suppression. This recovers from a lost State without repeating the write. |
| Less than `ack_id` | Discard it. A later Command has already advanced the stream. |

Finish applying a committed target before publishing it. On commit failure, stop processing and recover the journal. If application fails after commit, reconcile the target before processing another Command or publishing State. Persist local output changes with the retained Command ID and publish fresh State. Physical contact feedback requires a sensor.

| After a power outage with intact [durable records](#sequence-reservations-and-hard-resets) | Required behavior |
| --- | --- |
| Relay terminal restarts | Restore the last committed output bits and `ack_id`. Reapply the target locally before accepting Commands or publishing State, even when the hub is offline. |
| Hub restarts | Abandon pending Commands and resume above the reserved sequence range. Treat restored snapshots as last known observations. With ordinary IDs available the hub can immediately issue a masked set or clear without polling any terminal first. |

For example, the hub last saw both ports OFF. While the hub is down, a local switch turns port 2 ON. After restart the hub sends `mask = 01`, `outputs = 01` in binary to turn port 1 ON. The terminal merges that change into `10` and reports `11`. Port 2 stays ON.

#### Evaluating acknowledged State

On the hub, commit `RelayState.outputs` with the State sequence ID and `ack_id`. Evaluate only a [newly accepted snapshot](#state-ordering-and-command-acknowledgments).

A hub can issue another Command while waiting. A newer write supersedes earlier goals only on overlapping bits. Retire a fully superseded write without reporting success. A zero-mask **read** replaces any pending read and leaves write goals intact.

For a live write, compare only the bits still wanted from it, shown as `mask` below.

| Newest accepted State from a relay | Decision for a live Command |
| --- | --- |
| `ack_id < command_id` | Keep waiting even if the current outputs already match. The Command could still arrive. |
| `ack_id >= command_id`, read | The snapshot satisfies the read. |
| `ack_id >= command_id`, write and `(state.outputs & mask) == (command.outputs & mask)` | The remaining goal is satisfied at this snapshot. |
| `ack_id >= command_id`, write with differing selected bits | Stop retrying this ID. Report which bits differ. If the goal still applies, issue a fresh Command for those bits. |

The comparison works across gaps. In this example the rightmost bit controls port 1. Command 40 is lost, yet State 103 lets the hub resolve both outstanding goals.

```mermaid
sequenceDiagram
    participant H as Hub
    participant R as Relay terminal
    H--xR: Command 40, mask 01, outputs 01
    H->>R: Command 41, mask 10, outputs 10
    R-->>H: State 103, ack_id 41, outputs 10
    Note over H: Port 2 satisfied, port 1 still OFF
    H->>R: Command 42, mask 01, outputs 01
    R-->>H: State 104, ack_id 42, outputs 11
    Note over H: Both ports ON
```

The snapshot establishes which outputs match now. It cannot prove that each intervening Command ran. A controller that permits local overrides can accept the new value. Continuous enforcement requires an explicit application policy and bounded corrections.

#### Retries and local changes

A transport retry preserves the entire original Command and ID. Stop retrying a Command when any of its bits have been superseded. The hub can still evaluate its remaining bits against later State. A corrective write always uses a new ID, a new attempt counter starting at zero and the still-desired differing bits only. Never let a delayed snapshot reopen a completed, expired or superseded operation.

For example, Command 43 turns port 1 OFF. The hub misses the resulting State. Someone switches port 1 back ON locally, and the hub misses that State too. When the hub retries Command 43 at attempt 1, the terminal leaves port 1 ON and publishes a new State at attempt 0 with `ack_id = 43`. The hub reports a mismatch. Turning the port OFF again requires a new Command.

#### Smart plugs

A smart plug controls one outlet. An empty `SmartPlugCommand` reads it. An explicit `on = false` turns it off and `on = true` turns it on. Send absolute values. Follow the [relay ordering and persistence rules](#relay-state-ordering) for one output, including reads, local changes, duplicate attempts and startup restoration. A new write supersedes the previous write. A [covering State](#state-ordering-and-command-acknowledgments) satisfies a read. For a write, compare `SmartPlugState.on` with the desired value. Meter readings never determine Command success.

Publish the current logical `on` value even when false or when metering fails. Include available advertised measurements in the same snapshot at the configured reporting interval and when publishing after a Command or local change. Voltage and current are nonnegative RMS volts and amperes. Power is active watts consumed. Energy is the cumulative integer watt-hours consumed by this outlet. Use finite, nonnegative readings. Omit unavailable measurements. An energy meter must retain its total across ordinary restarts. Begin a new history after meter replacement or reset and never interpret a decrease as consumption.

#### Transmission deadlines

| Operation | Originating device behavior |
| --- | --- |
| State | Send each fresh snapshot once at attempt 0 with a new ID. Keep publishing while a check is pending and ordinary IDs remain. The 550 ms default bounds the wait for a membership reply. On expiry mark the check unconfirmed and retain the pairing. |
| Command or MembershipProbe | Send at 0, 160 and 340 ms while still eligible, with a default deadline of 550 ms. Skip attempts outside a shorter caller budget. Keep the same ID across retries. An expired Command has an unknown outcome. Later State still updates the hub's latest observation. |

Enable reception before initiating a Command or membership check and service callbacks while waiting. Process each fresh State against all still-live Command goals before their deadlines. Unrelated traffic, older snapshots and retries never extend those deadlines.

For a sleeping sensor, stop the radio after local transmit completion on an unchecked wake. Enqueueing alone does not establish completion. On a checked wake, wait for both transmit completion and a verified answer, or stop at expiry. A rotation offer can start one separate confirmation check within the wake budget. Unrelated frames and duplicates never extend the deadline. Bound startup and transmit completion so a missing callback cannot keep the sensor awake indefinitely. On local failure, abandon the consumed sequence and try a fresh sample at the next scheduled wake. Observe the [button wake rules](#discovery-and-approval) before sleeping.

## Persistent state and deep sleep

Deep sleep ends the running application and any pending exchange. The next reporting wake needs enough state to keep the membership schedule and avoid reusing a nonce. Settings can be reused across wakes. A sequence checkpoint is single-use.

| State | Lifetime | When to commit |
| --- | --- | --- |
| [Sampling and membership-check intervals](#membership-checks-and-reset-behavior) | Durable settings with optional retained copies | On a configuration change or clear |
| [PIN profile and pairing key](#pairing-key-generation-and-storage) | Private durable record with an optional retained copy | First generation or explicit local replacement |
| Identity, channel, forwarding key, member credentials, capability byte, descriptor and enrollment receipt | Private durable records | Create, enroll, replace, revoke or reset |
| Active generation and root, hub's pending rotation secret and rotation age, device's confirmation or renewal due state | Private durable record tied to that generation's journals | [Stage before offering and install before use](#automatic-root-rotation). Preserve through sleep and reboot. |
| Sender sequence high-water mark, one per local endpoint, pairing and generation | Durable journal | Reserve [up to 256 IDs or four emergency IDs](#sequence-exhaustion) **before** first encryption. Persist the hub’s last check answered from the reserve. |
| Sensor's shared send cursor and time to next check | Working RAM while awake, retained memory for a scheduled deep sleep | Seal the checkpoint immediately before sleep, after the last send |
| Binary sensor refresh deadline and remaining motion or vibration hold | Timer state retained during scheduled sleep | Account for elapsed sleep before reporting. On cold boot sample the input anew. |
| In-flight Commands, membership checks, deadlines and repeater caches | Working RAM | Discard on restart |
| Relay or smart plug target and last processed Command ID (`ack_id`) | Durable journal | Commit together before changing outputs or announcing State. Preserve the ID on local changes. |
| Cumulative energy on a metered plug | Persistent meter or durable counter | Preserve the total independently of switching and membership. |
| Hub State, checked State and probe cursors, latest applicable `ack_id` and actuator outputs, device pairing-lost status | Durable journal | Commit acceptance before side effects, persist authoritative loss before reporting it |

### Sequence reservations and hard resets

Each sender persists the inclusive end of its reserved block before using it. The working cursor records the last ID allocated, including any consumed by a failed send. Compute the next reservation in wider arithmetic and clamp it to the end of the current [range](#sequence-exhaustion). Never wrap to zero.

**Hard reset with intact durable storage.** Discard the working cursor, retained checkpoint and pending radio attempts. Restore the active generation and any durable rotation state. Load the durable high-water mark and skip the unused tail. For example, a terminal that sent through 103 with 1–256 reserved must commit a high-water mark of 512 before sending 257. Its hub accepts the gap. A hub restart follows the same rule for its own sends and restores its receive cursors and latest RelayState. Neither restart requires pairing again.

**Lost or untrustworthy journal.** Suspend traffic under the affected credentials. Never reconstruct a counter from the last packet the peer remembers, since later transmissions may have been lost. Remain silent about membership during a storage error. If the current journal cannot be recovered, require explicit enrollment with a fresh pairing ID and root before resuming traffic. A full erase also requires a new pairing. If it erased the device's pairing key, update the enclosure label after generating its replacement. The hub must authoritatively retire an unsafe pairing before signing absence for it.

#### Sequence exhaustion

Apply these limits to each sender independently, using **logical** IDs after accounting for skipped reservations. A skipped tail after reboot can put a sender directly into recovery. Stop each block at the last ID in its range.

| Next ID, inclusive | Reserve at most | Allowed use |
| --- | ---: | --- |
| `0x00000001`–`0xBFFFFFFF` | 256 | Normal traffic and periodic renewal |
| `0xC0000000`–`0xFFFEFFFF` | 256 | Continue normal traffic. A check triggers a [rotation offer](#automatic-root-rotation) when either sender is in this range. |
| `0xFFFF0000`–`0xFFFFFFFF` | 4 | Emergency reserve of 65,536 IDs. Only MembershipProbe and the 80-byte Recognized rotation offer may allocate here. |

**Maintenance schedule.** When the device's next ID reaches the renewal threshold or it accepts a Command at or above that threshold, initiate a membership check at the next opportunity. Remember that renewal is due until installation. The hub can detect the threshold from the checked ID or its own send counter. Use a standalone probe for the first mandatory check and for recovery when a checked State goes unanswered, so renewal can proceed independently of the snapshot contents. While renewal or confirmation remains due, use a five-minute maintenance interval or a shorter configured nonzero check interval. A sleeping member checks on the first normal wake at or after the interval. Explicit or more frequent scheduled checks also qualify. Allow one outstanding check. This safety schedule overrides a zero or longer routine interval and never requires a sleeping sensor to wake solely to check.

A hub approaching exhaustion offers rotation on its next valid check, including a routine check with a low device ID. A disconnected device cannot receive an offer. When routine checks are disabled and the device has seen no high-ID Command, hub-initiated rotation can wait for an explicit check or the device's own threshold.

**Using the reserve.** Signal recovery locally. Refuse new Commands and ordinary State transmissions using reserved IDs. A device without an ordinary State ID rejects a new remote write before changing its outputs. Retain the output target and the latest local state. A hub in the reserve can still accept incoming application data and answer eligible checks with an offer. A device in the reserve sends only ordinary standalone probes, identified as emergency traffic by their authenticated IDs. Validate these restrictions on authenticated input against the **sender's** range. Already sealed attempts can finish within their deadlines without allocating new IDs.

An old check must not drain the hub's reserve. Before sealing a reserve reply, durably advance the greatest answered pair `(check ID, attempt)` in this generation, ordered by ID first. Before processing the first check in the reserve, initialize this limit to the greatest previously accepted State or probe ID with attempt 2. Clear the limit on promotion. For an equal or older pair send at most an eligible cached reply, never allocate again. If a crash loses the reply, a later attempt or a fresh probe can advance the pair. Keep the usual duplicate limits.

**Absolute exhaustion.** A sender can allocate `0xFFFFFFFF` only once. A cold boot with that durable high-water mark skips any unused tail. Stop new encrypted sends under that root. Still accept an authenticated, matching in-flight offer or, at a hub with a staged secret, proof under the successor. A hub unable to reply stays silent and preserves membership. Never sign absence because a counter ran out. If rotation can no longer complete, require [user-approved replacement](#failures-retries-and-replacement). Lost or untrusted journals likewise require recovery before any transmission. A reserve cannot make nonce reuse safe.

### Restoring a checkpoint

On a scheduled timer wake, verify the deep-sleep reset reason and timer wake source, then consume the single-use checkpoint before any transmission. Bind it to the pairing ID, full generation and durable reserved high-water mark, validate the cursor range and checksum, and subtract elapsed sleep from the remaining check interval. Capture a new checkpoint only after the final transmission before sleep. An application must never restore a saved copy of retained state. On any other reset, ambiguous wake, changed credentials or damaged checkpoint, discard the checkpoint and follow the hard-reset rules for the active pairing. After discarding the checkpoint, request a check on the first reporting wake if automatic checks are enabled. Light sleep retains the running endpoint.

### Storage freshness and restores

Before enabling radio traffic, verify that the installation identity, membership registry and active journals are current and exclusive to this installation. Stay offline when their freshness is unknown. A stale registry can produce a false signed absence. A stale sender journal can cause [GCM nonce reuse](https://www.rfc-editor.org/rfc/rfc5116.html#section-5.1.1).

A restored payload requires an independently retained current record against which to validate it. Never authorize a negative receipt or resume an old pairing from an unverified snapshot. Exclude protocol storage from full-image restores or provision a new installation identity and pair again. Transparent restore requires an independently current, exclusive witness outside the restored image.

## Security boundaries

| Actor or failure | Damage and boundary |
| --- | --- |
| Observer without credentials | Sees radio addresses, timing, message kinds, device key phases, rotation offer lengths and clear identifiers. Logical sequence IDs are masked. Frame size reveals a [range of payload lengths](#frame-sizes-and-padding) and can suggest a role. Discovery discloses the role. Header or ciphertext alterations fail outer verification. Recorded intact frames can still consume airtime and be forwarded again after caches expire. Endpoint sequence checks suppress stale operations, and verifying the saved check digest suppresses stale membership replies. |
| Rogue enrolled device or compromised repeater | Knows the forwarding key and can produce an outer tag. Changing an end-to-end field or protected payload still fails at the endpoint. Hop count expresses a limit on honest forwarding. A dishonest forwarder can misstate it, drop or delay traffic, exhaust queue or signature budgets, or disrupt coverage. Local rate limits bound honest work, not the radio medium. |
| Delayed genuine Command | A duplicate never reapplies a write with intact replay state. A previously unseen Command can still act after the hub's deadline until the terminal processes a newer Command. Applications needing actuator-side expiry require a separate freshness policy. |
| Bogus membership rejection | A group member can solicit limited signed statements about absent IDs. It cannot turn one into a rejection of a different pairing or fresh check. A terminal never forgets a pairing on the strength of the forwarding MAC or silence. The active/absent distinction can disclose membership to an enrolled observer. |
| Compromised terminal or exposed pairing key | A terminal root permits impersonation within that pairing but gives no authority to sign UnknownPairing. Revoke a compromised enrollment and pair again with fresh credentials. A pairing key copied from an enclosure or a captured Serial session permits impersonation in future pairing windows. Replace the exposed key and any printed copy. Existing traffic roots remain independent. If the shared forwarding key was exposed, follow [network recovery](#forwarding-key-compromise). |
| Disclosed generation root | Someone who knows the root and records any offer for its successor can derive that successor. Missing every copy of the fresh secret breaks this chain for a passive observer with only the old root. Rotation cannot evict an active impersonator or protect old secrets still present in backups or flash. Revoke a suspected compromise and enroll again. |
| Compromised hub identity or stale registry | The signing key can authorize a false UnknownPairing. A rolled-back membership database can misreport absence even with valid signatures. Keep one authoritative hub, isolate the signing identity, and suspend status replies until recovery finishes. Loss of the identity requires trusted re-pairing. |
