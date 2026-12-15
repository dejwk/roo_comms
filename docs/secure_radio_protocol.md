# Secure radio protocol and architecture

**Proposed wire version 1**

This specification defines how roo_comms devices enroll, exchange authenticated messages over ESP-NOW and resume communication after sleep or reset. It defines the behavior required for interoperability. See the [project README](../README.md) for available features and examples.

- [Architecture](#architecture) introduces the [four terminal types](#terminal-types) and two streams and traces a [checked State across two repeaters](#one-exchange-across-two-repeaters).
- [On-air pairing](#on-air-pairing) covers [PIN profiles and shorter PINs](#pairing-key-length-and-shorter-pins), key recovery, approval, [commissioning frames](#commissioning-frame-layout), [descriptor extensions](#descriptor-extensions) and retries.
- [Enrolled traffic](#enrolled-traffic) gives the [State header and power source](#state-header), [frame sizes and padding](#frame-sizes-and-padding), [plaintext examples](#plaintext-payload-layout) and [authentication inputs](#authentication-inputs).
- [Delivery and membership](#delivery-and-membership) covers [acknowledged relay State](#relay-state-ordering), retries, membership, [wall time](#wall-time-in-recognized) and reset behavior.
- [Persistent state and deep sleep](#persistent-state-and-deep-sleep) covers [sequence exhaustion](#sequence-exhaustion) and defines what survives a restart and when to discard retained state.
- [Security boundaries](#security-boundaries) describes the effects of disclosure, compromise and delayed traffic.

## Architecture

### Roles and identity

One **hub** owns the membership registry. A **terminal** is a sensor or actuator. A **repeater** rebroadcasts a frame so the next receiver can hear it. The **hop count** counts repeater transmissions already made. A frame forwarded by three repeaters has crossed four radio links. Each leg of an exchange starts at zero.

Version 1 defines four [terminal types](#terminal-types). An environmental sensor reports measurements. A binary sensor reports a condition such as an open window. A relay controls up to eight outputs. A smart plug controls one outlet and can report electrical measurements for that outlet. Repeating is a separate infrastructure role.

Each terminal and repeater generates its own **pairing key** on first startup. This is a random decimal PIN with [4 to 10 digits](#pairing-key-length-and-shorter-pins), **six by default**. The PIN is normally printed on the enclosure. The owner can also [retrieve it over USB-C Serial](#local-recovery-over-serial). The device keeps it across enrollments. The hub needs it only while approving a pairing.

**Pairing** starts when the operator opens pairing mode on the intended hub, then holds the pairing button on the powered device for two seconds. The same press wakes a sleeping sensor. The device presents its Wi-Fi station MAC, a public **PIN profile** specifying the entry format and a **descriptor** describing its role and capabilities. The operator selects that candidate, enters its pairing key on the hub and approves it. A password-authenticated exchange proves both sides know the key without transmitting it.

Each successful enrollment creates a fresh **pairing ID** and **root key** shared by the device and hub. The hub uses the ID to look up that enrollment. The root protects ordinary traffic. Repeaters enroll in their own role and receive the shared network forwarding key. Adding one leaves terminals paired to the same hub. Terminals also pin the hub's long-lived public signing key so they can recognize it even after it has forgotten their individual secrets.

#### Which keys go over the air?

Both sides use the **same device PIN** during [pairing](#pairing-exchange). The device already has it. The operator supplies a copy to the hub for this candidate. There is no hub PIN.

| Value | Size | What goes over the air |
| --- | --- | --- |
| Device PIN | 4–10 decimal digits, default 6 | Discover reveals the length. [SPAKE2](https://www.rfc-editor.org/rfc/rfc9382.html) proves knowledge of the PIN without transmitting its digits. |
| Network ID | 8 bytes | In clear in Ready and Invite. Identifies the hub's network. |
| Pairing ID | 8 random bytes | Inside encrypted Enroll, then in clear at bytes 8–15 of every enrolled frame for this pairing. Knowing it gives no authority. |
| Pairing root | 32 random bytes per enrollment | Inside encrypted Enroll. The two endpoints derive traffic keys locally. |
| Forwarding key | 32 bytes per network | Inside encrypted Enroll for every member, including repeaters. |
| Hub signing identity | 32-byte Ed25519 public key | Enroll carries the public key. The private key stays on the hub and signs UnknownPairing replies. |

See the [commissioning frames](#commissioning-frame-layout) and [encrypted credentials](#encrypted-credentials) for the exact fields.

### Command, State and membership

Each pairing carries two asynchronous application streams. Broadcasts can be lost, duplicated or reordered. Each sender assigns a four-byte **sequence ID** to each new message on its stream. A terminal publishes a complete snapshot of its logical state, whether a Command, a local change or a sampling timer triggered it.

| Stream | Direction | Meaning of the header sequence ID |
| --- | --- | --- |
| `Command` | Hub → terminal | Identifies a new instruction. Retries keep this ID. |
| `State` | Terminal → hub | Orders snapshots. Every fresh snapshot gets a new ID, even when the values are unchanged. |

Every State carries two IDs. Its sequence ID orders the terminal's snapshots. Its [encrypted State header](#state-header) carries `ack_id`, the highest Command ID the terminal has durably processed. A State with sequence 103 and `ack_id = 41` tells the hub that Commands through 41 can no longer change the outputs if they arrive late. Packets may have been skipped.

A `RelayState` contains all logical output bits. To check a write, compare both the acknowledgment and the selected output bits. See the [lost Command example](#evaluating-acknowledged-state).

Every State includes space for the [current power source and battery readings](#state-header). Each snapshot stands on its own. A missing reading is unavailable in that sample. Send each fresh snapshot once, even when requesting a membership check.

**Membership** is independent of the Command stream. A terminal can request a check on a State or send a standalone probe. The hub binds its answer to the [exact checked packet](#authentication-inputs).

- **Recognized (ACK).** The hub authenticated this State or probe under the active pairing and received it. This answers the device's membership question independently of telemetry storage or onward delivery. The same reply carries the [hub's wall time](#wall-time-in-recognized) when available.
- **UnknownPairing (NACK).** The same hub attests that the specified pairing is absent from its authoritative registry. The hub signs this answer with its long-lived identity key because the terminal's root may already be gone.

Only a membership check can solicit Recognized or UnknownPairing. Neither message advances a terminal's `ack_id`.

### Sleeping sensors

A battery sensor takes its temperature reading while the board is still cool, starts the radio on the enrolled channel for a single report, then returns to deep sleep. Only a scheduled check keeps the receiver listening for a reply. A retained checkpoint lets the next wake continue the sequence and the configured check schedule. Powered hubs and repeaters stay available while sensors sleep.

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
| Already paired | Resume normal operation with the same hub, pairing ID, traffic keys and durable counter reservations. Apply the usual cold-boot rule for unused sequence numbers. |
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
| Exactly one after a complete sweep | Return to its channel and repeat Discover by unicast. Only this hub presents the candidate's MAC, PIN profile and [descriptor](#descriptor-extensions) for approval. |
| Two at any point before installing credentials | Abort locally and ask the operator to close the other window. If the hub already committed, follow [lost-confirmation recovery](#failures-retries-and-replacement). |

The operator matches the MAC and PIN length to the device, enters the full PIN on the hub and approves that candidate. Show the role, MAC and required length together. Only enable approval after the input matches the [accepted profile](#pairing-key-length-and-shorter-pins). Steps 2–6 use unicast between the two station MACs. The hub needs no preloaded device secrets or online registry. Enrolled repeaters ignore commissioning frames.

**What the operator verifies.** Direct reception and the MAC help locate the device. Discovery is unauthenticated. A matching MAC, PIN profile, descriptor or nonce cannot establish that two requests came from the same physical device. Only after verifying the device proof in step 5 does the hub know that its peer knows the pairing key for this exchange. See [pairing key length and shorter PINs](#pairing-key-length-and-shorter-pins) for the limits of proximity checks and online guessing.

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
    D->>H: 1 Discover (broadcast MAC, nonce D, PIN profile, descriptor)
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
| 1 Discover | Device | 28 `pin_profile`, 29 descriptor length, 30 onward serialized descriptor | 30 + length, at most 94 |
| 2 Invite | Hub | 28–43 hub nonce H, 44–49 hub MAC, 50–57 network ID, 58 channel, 59–123 hub share pA | 124 |
| 3 Request | Device | 28–43 H, 44–108 device share pB | 109 |
| 4 Hub proof | Hub | 28–43 H, 44–75 cA | 76 |
| 5 Device proof | Device | 28–43 H, 44–75 cB | 76 |
| 6 Enroll | Hub | 28–43 H, 44–147 encrypted credentials, 148–163 AES-GCM tag | 164 |

Match device-originated packets to the radio source MAC. For Ready, check the hub MAC against the source and the channel against the receive channel. Require the selected hub as source thereafter. Match Invite to the selected hub MAC, network and legal channel. Reject inconsistent nonces, PIN profiles or descriptors. Use the same Discover bytes for broadcast and unicast.

For example, after the common header, `06 06 12 04 08 01 10 01` requests six decimal digits and carries a six-byte environmental sensor descriptor with both chips. Only the first byte describes the PIN. The second counts descriptor bytes.

#### Descriptor extensions

Allow **up to 64 bytes for the serialized `PairingDescriptor`**, including protobuf tags and lengths. This protocol limit bounds the storage each hub reserves per member. Discover carries only the 28-byte commissioning header, one profile byte, one length byte and the descriptor. Shares, proofs and encrypted credentials travel in separate packets.

| Descriptor | Descriptor bytes | Discover bytes | Unused bytes in the 250-byte payload budget |
| --- | ---: | ---: | ---: |
| Environmental sensor with both chips | 6 | 36 | 214 |
| Same sensor with power reporting | 8 | 38 | 212 |
| Maximum allowed | 64 | 94 | 156 |

Encode exactly one length-delimited role field. The only other top-level field is `reports_power_state` (field 1, one-byte varint value 0 or 1, default false). Allow it at most once in either order. Senders omit it when false. With a one-byte role tag and length, the nested role has at most 62 bytes, or 60 with the power reporting flag. Reject an empty descriptor, more than 64 bytes or a mismatch with the remaining packet length.

New roles can use new field numbers in the [descriptor oneof](#protobuf-bodies) without changing the wire version. Keep existing numbers and meanings stable. Add optional capabilities inside the role only when older hubs can safely ignore them. If a new capability is essential to interpreting a snapshot, assign a new role so an older hub can still enroll it as unsupported.

| What the hub receives | Required behavior |
| --- | --- |
| Known role | Enforce the [role constraints](#terminal-types). Reject invalid known values such as a relay with zero ports. |
| Well-formed unknown role | Show the MAC and role number as unsupported. Allow explicit enrollment and standalone membership probes. Keep application operations disabled until the role is supported. As with all enrollments, approval grants access to the shared forwarding key. |
| Missing or multiple roles, duplicate metadata, invalid wire type or malformed descriptor | Reject discovery. Never interpret a decode error as a new role. |

Preserve the exact descriptor bytes for approval, transcript authentication and durable storage. An unsupported role remains an active member after restart. Never treat it as a repeater or issue a signed absence because its application schema is unknown. A terminal with a new role can use a standalone probe to check membership with an older hub.

#### Terminal types

The descriptor identifies the installed hardware. State reports what the terminal can observe now. One typed role groups related inputs, measurements and controls, so the hub knows, for example, which outlet a power reading describes.

| Field | Role | Descriptor and behavior |
| ---: | --- | --- |
| 2 | `EnvironmentalSensor` | Advertise each installed chip and 0–6 independent temperature probes. At least one chip or probe is required. Publish one [sample](#environmental-and-binary-sensors) per reporting interval. |
| 3 | `Relay` | Declare 1–8 ports. Support masked writes and reads of the complete output bitmap. |
| 4 | `Repeater` | Empty role. No application State, power reporting or Commands. Use standalone membership probes. |
| 5 | `BinarySensor` | Declare one condition and, for motion or vibration, the [hold time](#environmental-and-binary-sensors). Report changes and refresh periodically. |
| 6 | `SmartPlug` | One switched outlet. Advertise voltage, current, active power and cumulative energy independently. Support [absolute writes and reads](#smart-plugs). |

Only roles 3 and 6 accept Commands. Set `reports_power_state` when a terminal can report its active power source, even if it has no battery gauge. Switching supplies or losing a reading never changes the descriptor.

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

The password input contains only the digits, including leading zeros. Exclude separators, padding and terminators. The salt uses the single binary profile byte and the six raw MAC bytes. The device uses its stored profile and original Discover. The hub uses the profile and exact Discover approved by the operator. [SPAKE2 confirmation](https://www.rfc-editor.org/rfc/rfc9382.html#section-4) binds that profile, the descriptor and both MACs through C. A disagreement fails confirmation. Never send the PIN, its hash or a MAC keyed directly by it.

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

A fresh enrollment initializes the two independent sender counters and all receive cursors locally. The initial `ack_id` is always zero. Enroll needs no initial sequence or acknowledgment field. See [sequence allocation and replay](#sequence-allocation-and-replay).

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
| Only device nonce D changes before approval, with the same MAC, profile and exact descriptor | Replace the pending Discover and preserve the operator's input. Approval binds to the displayed candidate's current transaction. |
| PIN profile or descriptor changes for the pending MAC, or the operator selects a different candidate | Clear all digits and invalidate the selection before accepting input again. Check the new profile against local policy and display the new candidate only if allowed. Never carry over a prefix. An unrelated advertisement leaves the current selection alone. |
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
| Header | 0–19 | Clear fields below, unsigned integers in big-endian order |
| Body | Starts at 20 | Ciphertext of the kind-specific body below, or zero bytes |
| Endpoint authenticator | Immediately after body | 16-byte AES-GCM tag, or 64-byte Ed25519 signature for kind 5 |
| Forwarding tag | Last 8 bytes | Truncated HMAC over the network ID and all preceding wire bytes |

#### Header bytes

| Byte offset | Bytes | Field |
| --- | ---: | --- |
| 0–3 | 4 | ASCII `ROOC` |
| 4 | 1 | Version, 1 |
| 5 | 1 | Packed counters. Bits 3–0 hold the hop count. Bits 7–4 hold the attempt. |
| 6 | 1 | Message kind below |
| 7 | 1 | Flags. Bit 0 requests a membership check on a State. All other bits zero. |
| 8–15 | 8 | Pairing ID. The hub generates a cryptographically random ID at enrollment and redraws on collision with an active ID. |
| 16–19 | 4 | Nonzero sequence ID. Kinds 1–4 use the sender's counter for this pairing. Kind 5 echoes the checked packet's ID. |

| Byte 5 | Decode | Allowed |
| --- | --- | --- |
| Bits 7–4 | `attempt = byte >> 4` | 0 for State. 0–2 for Command and MembershipProbe. Membership replies echo the checked attempt. |
| Bits 3–0 | `hop = byte & 0x0F` | 0 at origin, 1–3 after forwarding. Never forward hop 3. |

Pack byte 5 as `(attempt << 4) | hop`. For example, the first retry starts at `0x10` and reaches `0x13` after three repeaters. Validate both full nibbles before normalizing the hop. The example applies to a Command, a MembershipProbe or a reply to that probe.

#### Message kinds

| Kind | Direction | Body | Effect |
| --- | --- | --- | --- |
| 1 Command | Hub → terminal | Padded `Command` | Process the instruction and publish current State. |
| 2 State | Terminal → hub | State header + padded `State` | Report a snapshot. Only flag bit 0 requests a membership reply. |
| 3 MembershipProbe | Device → hub | Empty | Request a membership reply. |
| 4 Recognized | Hub → device | Encrypted `utc_ms` | Confirm membership for a checked State or probe and supply [wall time](#wall-time-in-recognized) when available. |
| 5 UnknownPairing | Hub → device | Empty, signed | Report authoritative absence for a checked State or probe. |

Only State permits flag bit 0. Every State originates at attempt 0, including one prompted by a retried Command. A hub can authenticate and use it without a pending Command. A repeater's own pairing permits probes only. Accept commissioning frames only in the [pairing states](#on-air-pairing).

The kind byte is extensible. Assign a new value when framing, direction or authentication changes. Extend a protobuf selection within an existing kind when its size and behavior still fit. Endpoints and repeaters drop unknown kinds and frames with invalid flags, counters or [lengths](#frame-sizes-and-padding) before allocating body buffers. An endpoint also rejects unsupported selections, wrong directions and operations outside the enrolled role. Unsupported traffic never establishes absence. Older repeaters can carry new encrypted selections within known kinds. They cannot carry new kinds.

#### State header

Every kind 2 frame starts its encrypted body with the same seven-byte header. The clear header remains 20 bytes for every kind. Encrypt the State header, protobuf and padding together in a single GCM operation.

| Frame offsets | Bytes | Contents before encryption |
| --- | ---: | --- |
| 20–23 | 4 | `ack_id`, unsigned big-endian, [zero until the first Command is processed](#sequence-allocation-and-replay) |
| 24–25 | 2 | `power_state.battery_mv`, unsigned big-endian battery voltage in millivolts. `0xFFFF` means unavailable. |
| 26 | 1 | `power_state` source and charge. Bit 7 is `on_battery`. Bits 6–0 encode `battery_percent`. See the encodings below. |
| 27 through the last ciphertext byte | 5–199 | `State` protobuf followed by zero padding to the selected [frame size](#frame-sizes-and-padding) |

A terminal that accepts no Commands must send zero for `ack_id`. Reject a nonzero sensor acknowledgment. A terminal that accepts Commands uses one durable Command cursor for its pairing, shared across all operations. Every new role uses the same header. Only the snapshot contents and the test for whether a goal is satisfied depend on the role.

**Power reporting.** Bytes 24–26 form `power_state`. Check for the **no report** marker `FF FF 7E` before interpreting the source bit. A terminal without `reports_power_state` must send this marker. A reporting terminal also sends it when it cannot determine its source. In both cases the hub displays the source as unknown.

| Byte 26 | Active supply | Remaining battery charge |
| --- | --- | --- |
| `0x00`–`0x64` | External | 0–100% |
| `0x7F` | External | Unavailable |
| `0x80`–`0xE4` | Battery | 0–100% |
| `0xFF` | Battery | Unavailable |
| `0x7E` | Unknown | No report, valid only with `battery_mv = 0xFFFF` |

For a known source, set bit 7 when the battery is supplying the device and clear it when external power is supplying it. The low seven bits hold a whole percentage or `0x7F` for unavailable. Zero percent means empty. Reject all other encodings and any report without the advertised capability.

Battery voltage and charge are independent and describe the battery even while the device runs on external power. The terminal estimates the percentage. For example, a device with a 3000 mV backup battery at 80% sends `0B B8 50` on external power and `0B B8 D0` after switching to battery. With no battery readings, send `FF FF 7F` on external power or `FF FF FF` on battery. Show older readings only with their age. Power reporting never schedules an extra wake, packet or membership check.

Only State carries `ack_id`. The hub has no need to acknowledge every snapshot. When a terminal needs confirmation that the hub still recognizes its pairing, it uses a [membership check](#membership-checks-and-reset-behavior).

### Protobuf bodies

The descriptor declares `reports_power_state` directly as field 1. Its value describes a capability. The current source and optional battery readings travel in the [encrypted State header](#state-header). Each application protobuf contains exactly one role selection. Use the same field number for that role in the descriptor, Command and State wherever it appears. Protobuf field numbers are local to each message. A descriptor-only field needs no reservation in either of the other messages.

```proto
syntax = "proto3";

package roo.comms;

// Static capabilities advertised during pairing. Exactly one role is required.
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

  // Can report the active power source and, optionally, battery readings.
  bool reports_power_state = 1;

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

// One complete snapshot. The common header precedes this protobuf.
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
  optional fixed32 mask = 1;
  // Required. Desired logical values on selected ports. Send zero on reads.
  optional fixed32 outputs = 2;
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

All sizes below count the complete ESP-NOW payload. Offsets start at zero and include both ends. The three membership messages have fixed sizes. Even an empty encrypted body has a GCM tag.

| Kind | Body bytes | Ciphertext range | Endpoint authenticator | Forwarding tag | Total bytes |
| --- | ---: | --- | --- | --- | ---: |
| 3 MembershipProbe | 0 | — | GCM 20–35 | 36–43 | 44 |
| 4 Recognized | 8 | 20–27 | GCM 28–43 | 44–51 | 52 |
| 5 UnknownPairing | 0 | — | Signature 20–83 | 84–91 | 92 |

For Command and State, first serialize the protobuf. Let P be its actual byte count, including the outer selection tag and its length. The 20-byte clear header, 16-byte GCM tag and 8-byte forwarding tag cost 44 bytes. State also has its seven-byte encrypted header.

| Kind | Bytes before padding | Maximum P |
| --- | ---: | ---: |
| 1 Command | 44 + P | 206 |
| 2 State | 51 + P | 199 |

Choose the **smallest** frame in the next table that fits. Append zero bytes after the protobuf to reach that frame size, then encrypt the entire body. Reject oversize messages locally. A snapshot travels in one frame. Never truncate or split it.

| Frame bytes | Command P | State P | Ciphertext | GCM tag | Forwarding tag |
| ---: | ---: | ---: | --- | --- | --- |
| 56 | 2–12 | 2–5 | 20–31 | 32–47 | 48–55 |
| 64 | 13–20 | 6–13 | 20–39 | 40–55 | 56–63 |
| 80 | 21–36 | 14–29 | 20–55 | 56–71 | 72–79 |
| 112 | 37–68 | 30–61 | 20–87 | 88–103 | 104–111 |
| 160 | 69–116 | 62–109 | 20–135 | 136–151 | 152–159 |
| 208 | 117–164 | 110–157 | 20–183 | 184–199 | 200–207 |
| 250 | 165–206 | 158–199 | 20–225 | 226–241 | 242–249 |

A 12-byte relay Command occupies 56 bytes. Its seven-byte relay State protobuf gives 58 bytes before padding and 64 on air. A weather station with both chips and one temperature probe uses 28 protobuf bytes, or 79 before padding and 80 on air. With a membership check, that State and Recognized total 132 bytes.

**What an observer learns.** Padding hides the exact number of bytes within each size. The kind, length, timing and clear identifiers can still suggest a device type or a change in its readings. Discovery already advertises the descriptor in clear. Version 1 accepts that disclosure to keep small reports short.

#### Plaintext payload layout

The Command protobuf starts at frame offset 20. The State protobuf starts at offset 27, after the [State header](#state-header). Each selection is one [length-delimited protobuf field](https://protobuf.dev/programming-guides/encoding/#length-delimited). For today's roles, one tag byte and one length byte precede the N submessage bytes, so P = 2 + N. Use [explicit presence](https://protobuf.dev/programming-guides/field_presence/) where a zero or false value differs from absence. Protobuf `fixed32`, `fixed64` and `float` values are little-endian.

| Kind and selection | Tag | N | Selected submessage | Frame bytes |
| --- | --- | --- | --- | --- |
| 1 Command, RelayCommand | `0x1A` | 10 | Required `mask` and `outputs` | 56 |
| 1 Command, SmartPlugCommand | `0x32` | 0 or 2 | Absent `on` reads, present writes | 56 |
| 2 State, EnvironmentalSensorState | `0x12` | 0–46 | Packed temperature probes and optional chip readings | 56, 64, 80 or 112 |
| 2 State, RelayState | `0x1A` | 5 | Required `outputs` | 64 |
| 2 State, BinarySensorState | `0x2A` | 2 | Required `active` | 56 |
| 2 State, SmartPlugState | `0x32` | 2–26 | Required `on` and optional readings | 56, 64 or 80 |

| Example | State header in hex | Serialized protobuf in hex | Append before encryption |
| --- | --- | --- | --- |
| Command, read outputs | — | `1A 0A 0D 00 00 00 00 15 00 00 00 00` | Nothing |
| Command, turn port 1 OFF | — | `1A 0A 0D 01 00 00 00 15 00 00 00 00` | Nothing |
| Command, turn port 1 ON | — | `1A 0A 0D 01 00 00 00 15 01 00 00 00` | Nothing |
| Command, read plug | — | `32 00` | 10 zero bytes |
| Command, turn plug OFF | — | `32 02 08 00` | 8 zero bytes |
| State, relay OFF before the first Command | `00 00 00 00 FF FF 7E` | `1A 05 0D 00 00 00 00` | 6 zero bytes |
| State, port 2 ON, `ack_id = 41` | `00 00 00 29 FF FF 7E` | `1A 05 0D 02 00 00 00` | 6 zero bytes |
| State, one probe at 20 °C, on battery at 3000 mV and 80% | `00 00 00 00 0B B8 D0` | `12 06 0A 04 00 00 A0 41` | 5 zero bytes |
| State, closed contact, on battery at 2800 mV | `00 00 00 00 0A F0 FF` | `2A 02 08 00` | 1 zero byte |
| State, plug ON, external power, `ack_id = 42` | `00 00 00 2A FF FF 7F` | `32 02 08 01` | 1 zero byte |

The authenticated kind chooses the outer schema, so both relay selections can use tag `0x1A`. For relays, bit 0 is port 1. Reject masks or reported outputs outside the declared port count. For a relay read, send both Command fields as zero. A zero mask always reads the outputs. Ignore desired bits outside the mask.

#### Decoding and future extensions

1. **Check the frame length.** Endpoints and repeaters accept every listed application size for both kinds, even if all locally known roles use shorter frames. Reject other lengths. A repeater verifies the forwarding tag and forwards opaque bytes. It never needs a role decoder.
2. **Authenticate before parsing.** The endpoint authenticates the full ciphertext, including any padding, and validates the State header if present. Decode the outer tag and length as minimally encoded protobuf varints. Bound both by the bytes remaining. Compute P from the encoded tag width, encoded length width and N. Never scan for the last nonzero byte. Zero can be a real field value.
3. **Check the size and contents.** Reject a length overrun, a larger frame than necessary or any nonzero byte after the selection. Pass exactly P bytes to the protobuf decoder. Require a single selection matching the enrolled role. Reject malformed or duplicate fields, missing required values and readings outside the advertised capabilities. Encode booleans as 0 or 1. Complete validation before advancing any cursor or acting on `ack_id`.

For example, a future State role numbered 16 with a 130-byte submessage has tag `82 01` and length `82 01`. P is 134 bytes. The unpadded frame needs 185 bytes, so it travels in 208 bytes with 23 zero bytes. There is no new message kind or version.

For known roles, skip unknown optional State fields only when the original snapshot remains complete and meaningful. The current submessage sizes above describe today's encoders. Apply the full frame limits when skipping extensions. Never ignore an unknown operation in a Command. Use a [new role](#descriptor-extensions) for incompatible semantics. An older hub can retain an unknown descriptor and handle standalone membership probes. It must leave an unsupported State or Command undispatched and cannot infer loss of pairing from it.

### Header integrity and replay protection

A repeater changes the hop count. The endpoints authenticate everything else, including the attempt number. The forwarding tag protects the hop count on each radio link. In the tables below, `+` concatenates bytes and `first(n, value)` takes the first n bytes.

#### Authentication inputs

| Value | Bytes | Construction |
| --- | ---: | --- |
| `network` | 8 | Local network ID |
| `header` | 20 | Bytes 0–19 exactly as transmitted |
| `normalized` | 20 | Copy of `header` with byte 5 replaced by `byte[5] & 0xF0` |
| `prefix` | 28 | `network + normalized` for the packet being authenticated |
| `ciphertext` | By kind | All encrypted bytes, including any State header, padding or Recognized timestamp |
| `checkDigest` | 16 | `first(16, SHA256(check.prefix + check.ciphertext + check.GCMtag))` for a checked State or MembershipProbe |
| AES key | 16 | [HKDF-SHA-256](https://www.rfc-editor.org/rfc/rfc5869.html) with the pairing root as input, `network` as salt and `"roo_comms/v1/aead" + header[8..15] + header[6]` as info |
| GCM nonce | 12 | Seven zero bytes + one decoded attempt byte + `header[16..19]` |

Use the ASCII label convention from [pairing](#key-derivation-and-confirmation). A forwarded copy has the same `prefix` and, for a membership check, the same `checkDigest` as the original. Even an empty probe contributes its GCM tag.

| Kinds | Endpoint protection | Exact associated data or signed bytes |
| --- | --- | --- |
| 1 Command, 2 State, 3 MembershipProbe | AES-128-GCM | `prefix` |
| 4 Recognized | AES-128-GCM | `prefix + checkDigest` |
| 5 UnknownPairing | Ed25519 with the hub identity key | `"roo_comms/v1/unknown" + prefix + checkDigest` |

For every kind, append `first(8, HMAC-SHA-256(forwardingKey, network + header + ciphertext + endpointAuthenticator))`. Use the actual hop count here. The endpoint authenticator is the GCM tag or signature. Verify the forwarding tag before cache admission. Authenticate the endpoint before changing application or pairing state. [Authenticated encryption](https://www.rfc-editor.org/rfc/rfc5116.html) · [Ed25519](https://www.rfc-editor.org/rfc/rfc8032.html)

#### Sequence allocation and replay

| Event | Sequence ID | Attempt |
| --- | --- | --- |
| New Command (1), State (2) or MembershipProbe (3) | Next ID from the originating endpoint | 0 |
| Recognized (4) | Next hub ID | Copy the checked attempt |
| UnknownPairing (5) | Copy the checked ID | Copy the checked attempt |
| Retry Command or MembershipProbe | Keep original ID and plaintext | Increment and seal once with the new nonce |
| Repeat the same attempt | Copy saved protected bytes | Unchanged |
| Forward | Preserve original ID | Preserve original attempt. Change only hop and forwarding tag |

Each endpoint has its own unsigned 32-bit send counter per pairing, shared across its kinds. Initialize the send and receive cursors to zero when installing a fresh pairing. The first new message in each direction uses ID 1. Allocate serially and follow the [durable reservation rules](#sequence-reservations-and-hard-resets). Gaps are valid. Compare IDs as ordinary unsigned integers within a single pairing, with [no rollover](#sequence-exhaustion).

**Why zero works.** The terminal starts with no processed Command. Its `ack_id = 0` is unambiguous because zero is never a message ID. The hub might first send Recognized with ID 1. Until the terminal processes Command 2 it still reports zero, then it reports 2. Sending an initial acknowledgment in Enroll would add no information. A restart under existing keys restores the durable cursor.

**Why the first ID is predictable.** IDs are visible on air. [GCM requires unique nonces under a key](https://www.rfc-editor.org/rfc/rfc5116.html#section-3.2). Fresh pairing roots, separate keys by kind, durable sequence allocation and distinct attempts provide that uniqueness. A random starting point would reduce the usable range and could never make a lost journal safe. Never seal new data with a previously used key, sequence and attempt. Order snapshots by State ID and compare `ack_id` only with Command IDs for the same pairing.

| Receiver decision | Rule |
| --- | --- |
| Process Command | Compare the hub sequence with the terminal's durable last Command ID. Follow the [relay](#relay-state-ordering) or [smart plug](#smart-plugs) rules for retries and stale Commands. |
| Accept State | Apply the [State ordering rules](#state-ordering-and-command-acknowledgments). Evaluate any [membership check](#membership-checks-and-reset-behavior) separately, even on a delayed State. |
| Accept MembershipProbe | Track probe IDs separately from State IDs. Accept a new ID or a retry of the latest probe. |
| Match Recognized or UnknownPairing | Require a live membership check and transmitted attempt. Verify against the saved digest for that attempt before the deadline. Close once. |
| Accept UnknownPairing | Additionally match the echoed sequence and verify the signature with the pinned hub key. A hub without the root can compute the digest from the received check. |

Before sending a membership check, save `checkDigest` and the monotonic start of each transmitted attempt. The digest never goes on air. Digest storage is 16 bytes for a checked State and at most 48 for a three-attempt probe. A delayed answer to any sent attempt can still complete the check. Reset abandons pending checks. Command senders need no digest history. Each State authenticates its `ack_id` and snapshot together.

## Delivery and membership

### Bounded multi-hop forwarding

Use a maximum of **three repeater transmissions per direction**. An origin sends hop 0. After outer authentication, a repeater receiving hop 0, 1 or 2 can rebroadcast with hop incremented by one and an updated forwarding tag. A destination accepts hops 0 through 3. A hop-3 copy is never eligible for forwarding and must not occupy a forwarding cache entry. Each State and membership reply originates at hop 0. No node needs a parent or a reverse route.

To bound loops and duplicates, each repeater forwards a given protected attempt at most once while its cache entry lives. Identify it by `first(16, SHA256(prefix + ciphertext + endpointAuthenticator))` using the [authentication inputs](#authentication-inputs). This keeps altered immutable bytes from reserving the genuine attempt's cache slot by identity alone. Cache before scheduling, jitter by 3–15 ms, and keep the lowest eligible hop heard before transmission. Discard later copies after sending. A longer path arriving first can reduce reach for that attempt. A fresh attempt gives forwarding another opportunity.

Use 64 entries with a two-second lifetime, eight queued transmissions and a rolling maximum of 32 forwards per second per repeater. Drop new work when full. Application and membership traffic share these budgets. For R reachable repeaters a single protected attempt costs at most 1 + R broadcasts while caches remain live, even in a diamond topology. Three serial repeaters add up to 45 ms of forwarding jitter per direction before radio, scheduling and storage delays. Measure a return path across three repeaters before selecting wake budgets.

### Membership checks and reset behavior

The device chooses the check interval locally. The default is **five minutes** (300,000 ms). Request a check on the first reporting wake, then on the first eligible State at or after the interval since the last attempt. A check can ride on that State or use a standalone probe. A sleeping terminal never wakes solely to meet this schedule. Powered terminals and repeaters can issue a probe when due.

An explicit check or probe starts a new interval. A missed reply leaves the schedule running from the attempt. Zero disables automatic checks while allowing explicit ones. Retain the configured interval alongside the remaining time. If the interval changes between wakes, keep the validated sequence cursor and start the new schedule on the next eligible State. Interval selection needs no packet field or hub negotiation.

Permit one pending check per pairing. A checked State has a single attempt. Keep the pending digest until completion or expiry. While a check is pending, publish fresh State immediately with new IDs, attempt 0 and the check flag clear. This includes State prompted by a Command. These sends leave the pending check and deadline intact.

Check framing and the forwarding tag before deciding membership. Use the [check digest](#authentication-inputs) to bind each membership reply to the triggering packet.

| Hub's authoritative view | Decision |
| --- | --- |
| Active pairing, checked State | Verify endpoint authentication, role, body and sequence. Send Recognized when the ID is at least the durable checked State cursor and no more than 31 sender positions behind the latest accepted State. Newer IDs qualify. |
| Active pairing, standalone probe | Authenticate the probe and accept a new ID or a retry of the latest probe. This works even for an [unsupported role](#descriptor-extensions). |
| Absent pairing, including deliberate removal | Require a structurally valid check or probe and valid forwarding tag. The hub lacks the root and can only verify public fields, lengths and outer authentication. Sign UnknownPairing. |
| Invalid check or uncertain registry | Stay silent. Authentication failure, unsupported data, incomplete boot, stale replicas and storage errors never authorize UnknownPairing. |

Advance the State and checked State cursors monotonically. Count gaps in the 31-position window. Probes never advance either cursor. A delayed State eligible for Recognized still cannot overwrite a newer snapshot or change any Command outcome. Suppress duplicate membership replies for the same attempt for two seconds.

The arrows show logical endpoints. The same outcomes apply when a State carries the check or repeaters carry the frames.

```mermaid
sequenceDiagram
    participant T as Terminal
    participant H as Hub
    T->>H: 3 MembershipProbe or 2 State with check
    alt Hub authenticates a check for an active pairing
        H-->>T: 4 Recognized, encrypted utc_ms or zero
        Note over T: Verify reply and record time of recognition
    else Hub confirms pairing absent from its registry
        H-->>T: 5 UnknownPairing, signed empty-body reply
        Note over T: Verify pinned hub signature and signal pairing lost
    else Deadline expires without a valid matching reply
        Note over T: Mark unconfirmed, retain pairing and check later
    end
```

Accept a reply only before the deadline after authenticating it against a saved attempt of the current check. For a signed NACK also require its header sequence ID to match the pending check. Close the pending exchange once. On a verified UnknownPairing, persist pairing-lost status, disable ordinary application traffic under that pairing and require explicit user action to pair again. Consecutive misses can be displayed as loss of contact.

#### Wall time in Recognized

A device can learn approximate wall time during an existing membership check. The hub places one unsigned 64-bit big-endian value in the encrypted body at offsets 20–27. `utc_ms` is Unix time in milliseconds, sampled while processing the checked packet and before sealing the reply. Send zero when the hub lacks trustworthy UTC. Never wait for a clock update to answer. Neither MembershipProbe nor UnknownPairing carries a timestamp.

Verify the forwarding tag, live check, attempt, GCM tag with the saved check digest and original deadline before exposing any time. A valid reply with zero or an unusable time still confirms membership. Discard values outside the application's supported time range before clock arithmetic. An expired, duplicate or unmatched reply supplies neither a new membership result nor a clock sample. A retransmission of the same protected reply keeps its original timestamp.

For a nonzero sample, expose the hub value, local monotonic receipt time and elapsed milliseconds since the **matching attempt** began. For example, a reply to attempt 0 arriving after 190 ms has a possible transit delay of up to 190 ms even if attempt 1 went out 30 ms ago. The elapsed time bounds the network and processing delay, subject to local timer error. It says nothing about the accuracy of the hub clock. Use the sample for display or approximate logging.

The protocol never sets the system clock. Keep retries, membership scheduling, hold times and pairing windows on monotonic time. Never use a received sample to justify an enrollment recovery, accept stale traffic, reset a sequence or authorize a time-sensitive action. A device without a running clock across sleep can wait for its next ordinary check.

#### Hub registry reset and recovery

While initializing or recovering from accidental database corruption the hub stays silent about absence. Treating a failed read as an empty registry would let a storage fault unpair an entire installation. A normal hub restart restores registry, keys and counters. A **registry reset** atomically retires all terminal memberships, including unsupported roles. It preserves repeater memberships and their journals so a sleeping terminal can receive signed absence over its original path. Remove a repeater individually to retire it. The reset preserves the network ID, channel, forwarding key and signing identity in a separate recovery record. Only after reset completion can the hub sign absence. A total wipe, replacement hub, unavailable forwarding key or changed channel can leave the terminal with silence. A different signing identity cannot establish that the original hub forgot the device. Recover through user-approved pairing in that case. Protect the recovery record against rollback and copying to concurrently active hubs.

### Application delivery and sleep

Serialize processing per pairing. Maintain separate durable receive cursors for Command, State and MembershipProbe. A higher authenticated ID for that kind is new, an equal ID is a duplicate and a lower ID is stale. Verify authentication before responding to duplicates. Limit each Command or probe attempt to one triggered transmission per two seconds. Under resource pressure suppress excess transmissions. Limit UnknownPairing signatures separately to four per second per hub and one per check digest per two seconds.

A membership ACK proves recognition and authenticated receipt at the protocol endpoint. Persist the receive cursor before application side effects. Applications needing durable telemetry can atomically store the reading or inbox entry with the State sequence, then publish once.

#### Environmental and binary sensors

Both types publish complete snapshots with `ack_id = 0`. Neither accepts Commands. Both can request membership on an ordinary report.

**Environmental sensors.** AHT20 provides temperature and relative humidity. BMP280 provides temperature and pressure. Keep the two temperatures distinct. Include only available readings from advertised chips, using Celsius, percent and pascals. Report finite values. An absent chip field means unavailable for this sample.

A **temperature probe** is an additional independent temperature sensor, for example a wired sensor in a water tank. The descriptor's `temperature_probe_count` is 0–6 regardless of which chips are installed. Neither chip temperature counts toward the six. With no chips, at least one probe is required. The table assumes all advertised readings are present.

| Installed chips | Probes | Sensor submessage | State protobuf P | Frame |
| --- | ---: | ---: | ---: | ---: |
| Neither | 6 | 26 bytes | 28 bytes | 80 bytes |
| Either one | 6 | 36 bytes | 38 bytes | 112 bytes |
| Both | 6 | 46 bytes | 48 bytes | 112 bytes |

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

Motion and vibration require `hold_ms` from 1 through 60,000. Each detection restarts the interval. Report true on entry and false on expiry. Keep a monotonic timer running or schedule a wake for expiry. All other types require zero. For an unknown classification, apply the [unsupported role rules](#descriptor-extensions) and permit standalone probes only. These snapshots describe current conditions. A missed true/false cycle cannot be reconstructed or used to count events.

#### State ordering and Command acknowledgments

Set `ack_id = 0` for a new pairing. Only a valid Command with a higher ID can advance the terminal's durable Command cursor. Membership traffic and local changes leave it unchanged. Capture the cursor and the complete snapshot together with a fresh terminal sequence ID. This includes periodic updates, local changes and State triggered by retries.

The hub accepts a newer authenticated State even without an outstanding Command. Reject an advancing State whose `ack_id` is below the last accepted acknowledgment or above the hub's working send cursor. On restart that cursor starts at the end of the previous [reservation](#sequence-reservations-and-hard-resets). Persist the State ID and `ack_id` together before publishing or evaluating pending Commands. A delayed or invalid snapshot cannot advance either value.

A State **covers** a Command when `ack_id >= command_id`, where `command_id` is the Command's header sequence ID. Stop retrying every covered Command. The role determines how to evaluate its effect. Future Commands must tolerate gaps and provide enough information in State to evaluate the current result. Operations requiring proof of every intermediate action need a separate delivery contract.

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
| Hub restarts | Abandon pending Commands and resume above the reserved sequence range. Treat restored snapshots as last known observations. The hub can immediately issue a masked set or clear without polling any terminal first. |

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
| State | Send each fresh snapshot once at attempt 0 with a new ID. Keep publishing while a membership check is pending. The 550 ms default bounds the wait for a membership reply. On expiry mark the check unconfirmed and retain the pairing. |
| Command or MembershipProbe | Send at 0, 160 and 340 ms while still eligible, with a default deadline of 550 ms. Skip attempts outside a shorter caller budget. Keep the same ID across retries. An expired Command has an unknown outcome. Later State still updates the hub's latest observation. |

Enable reception before initiating a Command or membership check and service callbacks while waiting. Process each fresh State against all still-live Command goals before their deadlines. Unrelated traffic, older snapshots and retries never extend those deadlines.

For a sleeping sensor, stop the radio after local transmit completion on an unchecked wake. Enqueueing alone does not establish completion. On a checked wake, wait for both transmit completion and a verified answer, or stop at expiry. Unrelated frames and duplicates never extend the deadline. Bound startup and transmit completion so a missing callback cannot keep the sensor awake indefinitely. On local failure, abandon the consumed sequence and try a fresh sample at the next scheduled wake. Observe the [button wake rules](#discovery-and-approval) before sleeping.

## Persistent state and deep sleep

Deep sleep ends the running application and any pending exchange. The next reporting wake needs enough state to keep the membership schedule and avoid reusing a nonce. Settings can be reused across wakes. A sequence checkpoint is single-use.

| State | Lifetime | When to commit |
| --- | --- | --- |
| [Sampling and membership-check intervals](#membership-checks-and-reset-behavior) | Durable settings with optional retained copies | On a configuration change or clear |
| [PIN profile and pairing key](#pairing-key-generation-and-storage) | Private durable record with an optional retained copy | First generation or explicit local replacement |
| Identity, channel, forwarding key, member credentials, descriptor and enrollment receipt | Private durable records | Create, enroll, replace, revoke or reset |
| Sender sequence high-water mark, one per local endpoint and pairing | Durable journal | Reserve the next block of 256 **before** its first encryption |
| Sensor's shared send cursor and time to next check | Working RAM while awake, retained memory for a scheduled deep sleep | Seal the checkpoint immediately before sleep, after the last send |
| Binary sensor refresh deadline and remaining motion or vibration hold | Timer state retained during scheduled sleep | Account for elapsed sleep before reporting. On cold boot sample the input anew. |
| In-flight Commands, membership checks, deadlines and repeater caches | Working RAM | Discard on restart |
| Relay or smart plug target and last processed Command ID (`ack_id`) | Durable journal | Commit together before changing outputs or announcing State. Preserve the ID on local changes. |
| Cumulative energy on a metered plug | Persistent meter or durable counter | Preserve the total independently of switching and membership. |
| Hub State, checked State and probe cursors, latest `ack_id` and actuator outputs, device pairing-lost status | Durable journal | Commit acceptance before side effects, persist authoritative loss before reporting it |

### Sequence reservations and hard resets

Each sender persists the inclusive end of its reserved block before using it. The working cursor records the last ID allocated, including any consumed by a failed send. Compute the next reservation in wider arithmetic and clamp it to `0xFFFFFFFF`. Never authorize a wrap to zero.

**Hard reset with intact durable storage.** Discard the working cursor, retained checkpoint and pending exchanges. Load the durable high-water mark and skip the unused tail. For example, a terminal that sent through 103 with 1–256 reserved must commit a high-water mark of 512 before sending 257. Its hub accepts the gap. A hub restart follows the same rule for its own sends and restores its receive cursors and latest RelayState. Neither restart requires pairing again.

**Lost or untrustworthy journal.** Suspend traffic under the affected credentials. Never reconstruct a counter from the last packet the peer remembers, since later transmissions may have been lost. Remain silent about membership during a storage error. If the current journal cannot be recovered, require explicit enrollment with a fresh pairing ID and root before resuming traffic. A full erase also requires a new pairing. If it erased the device's pairing key, update the enclosure label after generating its replacement. The hub must authoritatively retire an unsafe pairing before signing absence for it.

#### Sequence exhaustion

IDs run from 1 through 4,294,967,295. For example, a high-water mark of `0xFFFFFF00` leaves 255 IDs. Commit the shorter final block through `0xFFFFFFFF`. A live sender can allocate that last ID once. A cold restart with that high-water mark skips the entire unused tail and has no IDs left.

Request user-approved replacement pairing when reserving the final block. Once no new ID can be allocated, signal exhaustion locally and stop originating new encrypted messages for that pairing. A terminal unable to allocate a State ID must reject a new remote write before changing its outputs. The hub must remain silent on checks it cannot answer, preserving the active membership. Exhaustion never justifies a signed absence. A pending attempt can still complete within its original deadline under the [retry rules](#sequence-allocation-and-replay).

Resume with a fresh pairing ID and root through [replacement enrollment](#failures-retries-and-replacement). Discard old pending work and reset the stream cursors and `ack_id` together under the new keys. Preserve the actuator target. Reject old frames under the new enrollment. Never reset a counter in place.

### Restoring a checkpoint

On a scheduled timer wake, verify the deep-sleep reset reason and timer wake source, then consume the single-use checkpoint before any transmission. Bind it to the pairing ID and durable reserved high-water mark, validate the cursor range and checksum, and subtract elapsed sleep from the remaining check interval. Capture a new checkpoint only after the final transmission before sleep. An application must never restore a saved copy of retained state. On any other reset, ambiguous wake, changed credentials or damaged checkpoint, discard the checkpoint and follow the hard-reset rules for the active pairing. After discarding the checkpoint, request a check on the first reporting wake if automatic checks are enabled. Light sleep retains the running endpoint.

### Storage freshness and restores

Before enabling radio traffic, verify that the installation identity, membership registry and active journals are current and exclusive to this installation. Stay offline when their freshness is unknown. A stale registry can produce a false signed absence. A stale sender journal can cause [GCM nonce reuse](https://www.rfc-editor.org/rfc/rfc5116.html#section-5.1.1).

A restored payload requires an independently retained current record against which to validate it. Never authorize a negative receipt or resume an old pairing from an unverified snapshot. Exclude protocol storage from full-image restores or provision a new installation identity and pair again. Transparent restore requires an independently current, exclusive witness outside the restored image.

## Security boundaries

| Actor or failure | Damage and boundary |
| --- | --- |
| Observer without credentials | Sees radio addresses, timing, message kinds and clear identifiers. Frame size reveals a [range of payload lengths](#frame-sizes-and-padding) and can suggest a role. Discovery discloses the role. Header or ciphertext alterations fail outer verification. Recorded intact frames can still consume airtime and be forwarded again after caches expire. Endpoint sequence checks suppress stale operations, and verifying the saved check digest suppresses stale membership replies. |
| Rogue enrolled device or compromised repeater | Knows the forwarding key and can produce an outer tag. Changing an end-to-end field or protected payload still fails at the endpoint. Hop count expresses a limit on honest forwarding. A dishonest forwarder can misstate it, drop or delay traffic, exhaust queue or signature budgets, or disrupt coverage. Local rate limits bound honest work, not the radio medium. |
| Delayed genuine Command | A duplicate never reapplies a write with intact replay state. A previously unseen Command can still act after the hub's deadline until the terminal processes a newer Command. Applications needing actuator-side expiry require a separate freshness policy. |
| Bogus membership rejection | A group member can solicit limited signed statements about absent IDs. It cannot turn one into a rejection of a different pairing or fresh check. A terminal never forgets a pairing on the strength of the forwarding MAC or silence. The active/absent distinction can disclose membership to an enrolled observer. |
| Compromised terminal or exposed pairing key | A terminal root permits impersonation within that pairing but gives no authority to sign UnknownPairing. Revoke a compromised enrollment and pair again with fresh credentials. A pairing key copied from an enclosure or a captured Serial session permits impersonation in future pairing windows. Replace the exposed key and any printed copy. Existing traffic roots remain independent. Rotate the group key to revoke forwarding access. |
| Compromised hub identity or stale registry | The signing key can authorize a false UnknownPairing. A rolled-back membership database can misreport absence even with valid signatures. Keep one authoritative hub, isolate the signing identity, and suspend status replies until recovery finishes. Loss of the identity requires trusted re-pairing. |
