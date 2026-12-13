# Secure radio protocol and architecture

**Wire version 1**

This specification defines how roo_comms devices enroll, exchange authenticated messages over ESP-NOW and resume communication after sleep or reset. It defines the behavior required for interoperability. See the [project README](../README.md) for available features and examples.

- [Architecture](#architecture) introduces the roles and traces a checked report through two repeaters.
- [On-air pairing](#on-air-pairing) covers key recovery, approval, commissioning packets and retries.
- [Enrolled traffic](#enrolled-traffic) defines the header, protobuf bodies, exact sizes, authentication and replay rules.
- [Delivery and membership](#delivery-and-membership) covers forwarding, deadlines, relay operations and reset behavior.
- [Persistent state and deep sleep](#persistent-state-and-deep-sleep) defines what survives a restart and when to discard retained state.
- [Security boundaries](#security-boundaries) describes the effects of disclosure, compromise and delayed traffic.

## Architecture

### Roles and identity

One **hub** owns the membership registry. A **terminal** is a sensor or actuator. A **repeater** rebroadcasts a frame so the next receiver can hear it. The **hop count** counts repeater transmissions already made. A frame forwarded by three repeaters has crossed four radio links. Each leg of an exchange starts at zero.

Each terminal and repeater generates its own **pairing key** on first startup. Its ten decimal digits are normally printed on the enclosure. The owner can also [retrieve them over USB-C Serial](#local-recovery-over-serial). The device keeps the key across enrollments. The hub needs it only while approving a pairing.

**Pairing** starts when the operator opens pairing mode on the intended hub, then holds the pairing button on the powered device for two seconds. The same press wakes a sleeping sensor. The device presents its Wi-Fi station MAC and a **descriptor** describing its role and capabilities. The operator selects that candidate, enters its pairing key on the hub and approves it. A password-authenticated exchange proves both sides know the key without transmitting it.

Each successful enrollment creates a fresh **pairing ID** and **root key** shared by the device and hub. The ID identifies the enrollment on air. The root protects ordinary traffic. Repeaters enroll in their own role and receive the shared network forwarding key. Adding one leaves terminals paired to the same hub. Terminals also pin the hub's long-lived public signing key so they can recognize it even after it has forgotten their individual secrets.

### Reports, checks and replies

A **notification** carries a reading or unsolicited output-state report. An environmental notification is a snapshot. Send each fresh measurement once, even when requesting a membership check. Most notifications need no reply. A terminal can attach a **membership check** to a report or send a check on its own. Every enrolled frame carries a four-byte **sequence ID** in its header. A reading keeps its ID along every path, so the hub can recognize multiple copies. When a request needs a reply, both endpoints can compute a short fingerprint of the protected request. The reply authenticates that fingerprint without sending it over the radio. The terminal listens briefly for one of two answers.

- **Recognized (ACK).** The hub authenticated this request under the active pairing and received it. This answers the sensor's membership question independently of telemetry storage or onward delivery.
- **UnknownPairing (NACK).** The same hub attests that the specified pairing is absent from its authoritative registry. The hub signs this answer with its long-lived identity key because the terminal's root may already be gone.

A **relay request** asks an actuator to read or set outputs. Its **relay result** reports the current logical state. The hub [orders these snapshots](#relay-state-ordering) together with unsolicited output reports. A membership ACK and a relay result answer different questions. Each enrolled message kind has a [fixed length](#fixed-body-and-frame-sizes) so that the size of an encrypted packet cannot reveal whether a relay is on or off.

### Sleeping sensors

A battery sensor takes its temperature reading while the board is still cool, starts the radio on the enrolled channel for a single report, then returns to deep sleep. Only a scheduled check keeps the receiver listening for a reply. A retained checkpoint lets the next wake continue the sequence and the configured check schedule. Powered hubs and repeaters stay available while sensors sleep.

### One exchange across two repeaters

Reading 81 requests a membership check. Reading 82 becomes available while the ACK is outstanding and goes out immediately. The delayed ACK can still confirm membership for the check attached to 81. Each arrow traces one path taken by the broadcasts.

```mermaid
sequenceDiagram
    participant T as Sensor
    participant A as Repeater A
    participant B as Repeater B
    participant H as Hub
    T->>A: Reading 81, check requested, attempt 0
    A->>B: Forward, hop 1
    B->>H: Forward, hop 2
    H-->>B: Recognized for 81
    T->>A: Fresh reading 82, attempt 0
    A->>B: Forward, hop 1
    B->>H: Forward, hop 2
    Note over H: Update latest reading to 82
    B-->>A: Forward ACK for 81
    A-->>T: Forward ACK for 81
    Note over T: Verify ACK against saved reading 81 before deadline
```

## On-air pairing

### Pairing key generation and storage

Each terminal and repeater needs a device-specific pairing key before commissioning. Bind the stored key to the station MAC. Generate a key only after confirming that the record is absent. Draw four uniformly random bytes from a cryptographically secure source and redraw if the [SPAKE2 scalar](#pairing-exchange) is zero. Never derive the key from the MAC, boot time or a fleet-wide constant.

Commit the key durably before use or display. On commit failure, discard the candidate and reread the record before retrying. On a read error, malformed record or MAC mismatch, report a local fault and block commissioning and key display. Preserve any valid enrollment. Routine reports use the enrollment root and need no pairing key lookup.

Interpret the four bytes as an unsigned big-endian integer. Display ten decimal digits with leading zeros, grouped three, three and four for readability. For example, `01 23 45 67` displays as **001 908 8743**. The keypad accepts exactly ten ASCII digits from `0000000000` through `4294967295` inclusive and supplies the spacing. Zero is a valid key value. The device's MAC and the authenticated transcript distinguish devices whose random keys happen to coincide.

Pairing, unpairing, a hub registry reset and a lost acknowledgment all preserve the device's pairing key. A deliberate local key replacement or a full device erase requires updating any printed copy. Changing this key affects future admission. Revoking an existing enrollment is a separate operation.

### Local recovery over Serial

Physical access to the device is sufficient to obtain its pairing key. Treat the local USB port and the connected computer as trusted. The recovery gesture prevents accidental printing. A USB bridge can drive the button input on some boards, so the gesture provides no proof of a human press. Never offer readout over a remote console or forward the recovery output to one.

Pairing and cancellation use the exposed button alone. Key recovery requires a full power cycle and a USB-C data cable. A sleeping sensor's [native USB Serial port](https://docs.espressif.com/projects/esp-idf/en/stable/esp32c3/api-guides/usb-serial-jtag-console.html#sleep-mode-considerations) can disappear from the computer, so the owner starts with the device powered off.

1. Disconnect USB and any other supply. Remove or disconnect the batteries.
2. Hold the pairing button and connect USB-C to a trusted computer to power the device.
3. Open the serial console at 115200 baud within 15 seconds of power-on. On a board that cannot detect an open console, press Enter within that window to confirm readiness.
4. Read the station MAC and pairing key, then release the button.

Prefer a button GPIO that allows normal startup while held and supports [deep-sleep wakeup on either level](https://docs.espressif.com/projects/esp-idf/en/stable/esp32c3/api-reference/system/sleep_modes.html).

At power-on, sample the button as soon as the input is configured, before loading or generating the key. If released, continue immediately with no prompt or delay. If pressed, latch the readout request even if the owner releases the button before the key is ready. Allow up to 15 seconds from power-on for console readiness. On timeout, discard the request without printing.

Once the console is ready and the key is committed, print the MAC and key once and finish transmitting the line before sleeping. Connecting USB to an already powered device, opening Serial during normal operation and waking from sleep never authorize disclosure.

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

Both devices show a pairing indicator while their windows are open. During one complete sweep of the locally permitted channels (one-second dwell per channel), the device broadcasts discovery and collects readiness replies. Zero candidates starts another sweep while the window is open. Two distinct candidates abort the session and prompt the operator to close the other window. After observing exactly one, the device returns to its channel and repeats discovery by unicast. Only this selected hub offers the candidate's MAC and descriptor for approval. Steps 2–6 are unicast between these station MACs. If the terminal hears another distinct ready candidate before accepting credentials, cancel locally and require a new pairing window. If the hub already committed, apply the lost-confirmation recovery rules below. This helps avoid accidental enrollment with neighboring equipment. The operator matches the MAC to the device, enters its pairing key on the numeric keypad and explicitly approves that candidate. The hub needs no preloaded device secrets or online registry. Long-lived traffic keys are generated during enrollment. Enrolled repeaters ignore commissioning frames.

**What the operator verifies.** Direct reception and the MAC help locate the device. Discovery is unauthenticated. A matching MAC, descriptor or nonce cannot establish that two requests came from the same physical device. Only after verifying the device proof in step 5 does the hub know that its peer knows the pairing key for this exchange. A recorded exchange supplies no offline check for guesses under the PAKE's assumptions. Someone with access to the pairing key can use it while pairing is open. Radio range, source MAC matching and signal strength cannot establish a distance bound.

### Pairing exchange

Use SPAKE2 with explicit mutual key confirmation, RFC 9382 P-256/SHA-256/HKDF/HMAC. The hub is party A and the device is party B. The hub creates its network ID, group forwarding key and Ed25519 signing identity locally and stores them separately from membership records. [RFC 9382](https://www.rfc-editor.org/rfc/rfc9382.html)

Time runs downward. The numbers on the radio messages are their wire step values. This example follows the successful path with one ready hub.

```mermaid
sequenceDiagram
    actor O as Operator
    participant D as Pairing device
    participant H as Hub
    O->>H: Open pairing window
    O->>D: Long-press pairing button
    Note over D: Generate fresh device nonce D
    D->>H: 1 Discover (broadcast MAC, nonce D, descriptor)
    H-->>D: 0 Ready (hub MAC, network, channel)
    Note over D: Finish channel sweep and select sole ready hub
    D->>H: 1 Discover (same bytes, unicast)
    Note over D,H: Repeat Discover every second pending approval
    H-->>O: Show requester MAC and capabilities
    O->>H: Enter pairing key and approve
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

During discovery, closed hubs stay silent and repeated Ready messages from the same hub MAC and network ID count once. During key confirmation, both peers bind the approved descriptor and station MACs to this session. A subsequent membership check reports completion to the hub.

**Wire profile.** Each step starts with ASCII `ROOP`, version byte 1, step byte (0 for Ready, 1–6 for the numbered steps), requester station MAC (six octets in display order) and D, in that order. In every device-originated step require the claimed MAC to equal the link source. After selection, hub-originated steps must come from the selected hub MAC. Check the network and channel in step 2 against the selection. Append these fields in order:

| Step | Fields after common header |
| --- | --- |
| 0 (Ready) | Hub station MAC (6 bytes), network ID (8), operating channel (1). Echo D and the requester MAC in the common header. Check the hub MAC against the radio source and the channel against the receive channel. |
| 1 | Descriptor length (1 byte), then 1–64 bytes of serialized `PairingDescriptor`. The unicast repeat uses the same bytes as discovery. |
| 2 | H (16 bytes), hub station MAC (6), network ID (8), legal channel (1), pA (65). |
| 3 | H, pB (65). |
| 4 | H, cA (32). |
| 5 | H, cB (32). |
| 6 | H, encrypted credentials (104), AES-GCM tag (16). |

The common header is 28 bytes. The maximum ESP-NOW payloads for steps 0–6 are respectively **43, 93, 124, 109, 76, 76 and 164 bytes**. Step 1 is 35 bytes with the largest descriptor emitted by the defined schema and 93 with the full 64-byte descriptor allowance. Step 6 is the largest commissioning packet. It carries 28 bytes of common header, 16 of H, 104 of encrypted credentials and a 16-byte tag.

Use uncompressed SEC1 points and the RFC's P-256 M and N. Reject invalid points and inconsistent session IDs, radio source, descriptor, role, channel or length. Bind party identity A to the six hub MAC octets and B to the six requester MAC octets. Define context C as SHA-256 of ASCII `roo_comms/v1/pair` followed by the exact packets for steps 1, 2 and 3 in order. Supply C as the RFC key-confirmation AAD. For the password scalar, use PBKDF2-HMAC-SHA-256 with the four pairing key bytes as the password, ASCII `roo_comms/v1/pin` followed by the requester MAC as salt, 10,000 iterations and a 48-byte output. Interpret the output as an unsigned big-endian integer modulo the P-256 subgroup order. Reject a zero scalar. No packet contains the pairing key, its hash or a MAC keyed directly by it. [SPAKE2 setup and key schedule](https://www.rfc-editor.org/rfc/rfc9382.html#section-3.2)

After verifying cB, derive the 16-byte enrollment key with HKDF-SHA-256 using SPAKE2 Ke as input, C as salt and ASCII `roo_comms/v1/enroll` as info. Use this fresh session key exactly once for AES-128-GCM with a 12-byte all-zero nonce. Authenticate the step 6 clear prefix through H as associated data. Encrypt, in order, pairing ID (8 bytes), device root (32), forwarding key (32) and hub signing public key (32). The membership signing and data keys stay independent of the pairing key.

### Failures, retries and replacement

Allow one distinct PAKE exchange per device button press and one per explicit hub approval. Only identical retransmissions can reuse a live exchange. Close on failed confirmation, cancellation or expiry and discard ephemeral secrets. Each distinct exchange gives the peer another opportunity to test a guess. Starting another exchange requires a new press, fresh nonces and shares, and new hub approval. Rate limits apply across claimed MACs so changing addresses cannot multiply guesses within an approval window. With a uniformly random 32-bit pairing key, one independent online guess succeeds with probability 1 in 4,294,967,296. Keep derived password material out of logs.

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
| New device nonce D before approval, same MAC and byte-identical descriptor | Replace the pending Discover and preserve the operator's input. Approval binds to the displayed candidate's current transaction. |
| Descriptor changes for the pending MAC, or the operator selects a different candidate | Clear the entered digits and show the new MAC and capabilities for review. An unrelated advertisement leaves the current selection alone. |
| Approval starts an exchange | Consume the approval once and clear the digits. While waiting for Request, answer an identical Discover with the saved Invite. Ignore competing Discover packets for this MAC while the exchange is active. |
| Exchange ends and the hub window is still open | Ignore repeats of the finished Discover. Present a fresh Discover with a different D immediately for new approval. Never transfer an earlier approval to it. |

Local device cancellation sends no authenticated notice to the hub. If the device starts again during an active exchange, its repeated Discover can become a candidate once the hub's exchange ends or times out. The operator can also cancel and reopen the hub window. Preserving partially entered digits before approval never authorizes a proof exchange.

**Waiting for a radio reply (steps 2–5).** The hub starts its first ten-second reply timer when it sends the post-approval Invite. The device starts its first reply timer when it receives Invite and sends Request. Each side resends its outstanding packet once per second while waiting. Advancing to the next outbound step starts a fresh ten-second timer for that reply. A duplicate elicits the saved response and does not extend the timer. Stop waiting at the earlier of the reply deadline and the local pairing-window deadline. Retries reuse identical bytes and never repeat encryption.

**Recovering the final reply (step 6).** During the two-minute transaction lifetime the hub can return cached step 6 for the identical verified step 5 and a live, unrevoked enrollment, including after a restart **only if** the original expiry was recorded against trustworthy UTC and current trustworthy UTC is still within that window. A clockless hub retries the cached final reply during the original boot using its monotonic timer. Reboot after commit closes its recovery window. The membership remains committed. An incomplete replacement leaves the device with its previous credentials. Start pairing again on the device and explicitly approve replacement at the hub. Reopen the hub window if it has closed. Restarting a timer on boot would extend authorization indefinitely. Expire unfinished approval on cancellation, timeout or loss of trustworthy expiry state. Cap discovery entries at 16 and active approvals at four.

For an already registered MAC, show the existing device and require explicit replacement approval before retiring its pairing. A MAC collision, discovery or failed proof cannot evict a member. The hub retires the selected previous entry atomically with successful enrollment. The device retains its previous credentials until it verifies step 6. If all copies of that reply are lost, the previous local record can receive UnknownPairing. Reopen pairing to recover.

## Enrolled traffic

### Enrolled frame format

Use one ESP-NOW Long Range broadcast per transmission, within the 250-byte transport limit. Header integers use unsigned big-endian encoding. Every enrolled frame uses the same 20-byte header. On every enrollment the hub generates a cryptographically random eight-byte pairing ID and redraws on collision with an active ID. The radio frame carries this ID. Each participant supplies its eight-byte network ID from local configuration when authenticating the frame. A repeater filters foreign traffic by verifying the forwarding tag.

| Byte offset | Bytes | Field |
| --- | ---: | --- |
| 0 | 4 | ASCII `ROOC` |
| 4 | 1 | Version, 1 |
| 5 | 1 | Packed counters. Bits 3–0 hold the hop count. Bits 7–4 hold the attempt. |
| 6 | 1 | Message kind below |
| 7 | 1 | Flags, bit 0 requests a membership check on a notification. All other bits zero. |
| 8 | 8 | Pairing ID |
| 16 | 4 | Sequence ID. Kinds 1–5 use the originating endpoint's shared counter for this pairing. Kind 6 echoes the triggering request's ID. |
| Following header | Fixed by kind | Protected body, endpoint authenticator, then 8-byte forwarding tag |

Encode byte 5 as `(attempt << 4) | hop`, with bit 0 the least significant bit. Each counter occupies one nibble so a future version can raise either limit without moving existing values. Decode the full nibbles as `hop = byte & 0x0F` and `attempt = byte >> 4`. Version 1 accepts hops 0–3 and attempts 0–2, so only bits 1–0 and 5–4 can be nonzero. Endpoints and repeaters discard out-of-range values before processing. The first retry originates at `0x10` and reaches `0x13` after three repeater transmissions. Forwarding stops at hop 3.

For kinds 1–5 the body is ciphertext followed by a 16-byte AES-GCM tag, even for an empty body. Kind 6 has an empty body and a 64-byte Ed25519 signature. Endpoints and repeaters reject any frame whose length differs from the [exact size for its kind](#fixed-body-and-frame-sizes) before allocating buffers or parsing the body.

| Kind | Direction | Body | Reply |
| --- | --- | --- | --- |
| 1 Notification | Terminal → hub | Serialized `DataMessage` selecting environmental readings or relay response | Kind 2 or 6 when bit 0 is set |
| 2 Recognized | Hub → device | Empty | None |
| 3 Relay request | Hub → terminal | `DataMessage` selecting relay request | Kind 4 |
| 4 Relay result | Terminal → hub | `DataMessage` selecting relay response | None |
| 5 Membership probe | Device → hub | Empty | Kind 2 or 6 |
| 6 UnknownPairing | Hub → device | Empty | None |

Only kind 1 permits flag bit 0. Reject inconsistent flags, lengths, kinds, directions, descriptor permissions and body selections. Kinds 2, 4 and 6 authenticate the triggering request as specified under [Header integrity and replay protection](#header-integrity-and-replay-protection). A repeater's pairing permits membership probes. It conveys no authority over another pairing's telemetry or actuators. Pairing frames are accepted only in the commissioning states above.

### Protobuf bodies

```proto
syntax = "proto3";
package roo.comms;

message PairingDescriptor {
  message EnvironmentalSensor {
    bool has_aht20 = 1;
    bool has_bmp280 = 2;
  }
  message Relay { uint32 port_count = 1; }  // 1 through 8
  message Repeater {}
  oneof role {
    EnvironmentalSensor sensor = 1;
    Relay relay = 2;
    Repeater repeater = 3;
  }
}

message DataMessage {
  message EnvironmentalSensorReadings {
    message AHT20 {
      optional float temperature_celsius = 1;
      optional float humidity_percent = 2;
    }
    message BMP280 {
      optional float temperature_celsius = 1;
      optional float pressure_pa = 2;
    }
    optional float generic_temperature_celsius = 1;
    AHT20 aht20 = 2;
    BMP280 bmp280 = 3;
  }
  message RelayRequest {
    optional fixed32 mask = 1;   // Bit 0 selects the first port. Zero reads state.
    optional fixed32 write = 2;  // Desired output bits for the selected ports.
  }
  message RelayResponse {
    optional fixed32 state = 1;  // Logical output bits.
  }
  oneof contents {
    EnvironmentalSensorReadings environmental_sensor_readings = 5;
    RelayRequest relay_request = 6;
    RelayResponse relay_response = 7;
  }
}
```

### Fixed body and frame sizes

With [implicit proto3 field presence](https://protobuf.dev/programming-guides/proto3/#default), zero values disappear from the wire. For a one-port relay that would give read, write OFF and write ON three distinct packet lengths even after encryption. Version 1 fixes the length for each public message kind. The same rule covers unsolicited relay state and partial sensor readings.

| Enrolled message | Plaintext including padding (bytes) | ESP-NOW payload (bytes) |
| --- | ---: | ---: |
| Notification (sensor or relay, checked or unchecked) | 31 | 75 |
| Recognized | 0 | 44 |
| Relay request | 12 | 56 |
| Relay result | 7 | 51 |
| Membership probe | 0 | 44 |
| UnknownPairing | 0 | 92 |

The totals include the 20-byte header, endpoint authenticator and eight-byte forwarding tag. ESP-NOW and 802.11 overhead is additional. A membership check uses an existing flag bit. A checked reading and its ACK use 75 + 44 = 119 bytes across the two originating transmissions.

**Relay fields.** The `optional` qualifiers give the codec explicit presence. Version 1 requires senders to set both `mask` and `write` on every request (set both to zero when issuing a read) and `state` on every result or unsolicited state report, including zero. Each field takes one tag byte and four value bytes. With the two-byte outer wrapper, requests take 12 bytes and responses take seven. Reject missing fields. A zero mask always reads state and ignores the write bits.

**Notifications.** Five optional floats take 25 bytes including tags. The two sensor wrappers add four bytes and the outer selection adds two, giving a 31-byte maximum. Serialize the selected message, then append zero bytes to reach 31 bytes **before encryption**. A four-float report with both sensors needs five padding bytes. An unsolicited seven-byte relay response needs 24. A kind 4 relay result uses its seven bytes directly.

**Decoding.** Authenticate each body before decoding. For kinds 1, 3 and 4 require exactly one length-delimited `DataMessage` selection with a one-byte tag and a one-byte length N. Use the first 2 + N bytes as the protobuf input. Reject a length beyond the body. For kind 1 require every remaining byte to be zero. For kinds 3 and 4 require the selection to fill the body. Reject oversized messages at the sender. For checked notifications, compute the [request fingerprint](#header-integrity-and-replay-protection) over the complete protected request, including encrypted padding.

### Header integrity and replay protection

Each pairing has **two independent sequence spaces**, one for each direction. The device allocates from one counter for notifications, relay results and probes (kinds 1, 4 and 5). The hub allocates from another for ACKs and relay requests (kinds 2 and 3). A signed UnknownPairing echoes the request sequence and consumes no counter. Repeaters preserve the original sequence when forwarding.

Start each sender at 1 under fresh credentials. Serialize allocation across kinds. Every new logical message receives the next ID, including each newly generated positive reply. Copies share the ID and attempt. A retry of a probe or command keeps its ID and increments its attempt. Gaps are valid. Never compare IDs across directions or pairings.

Let I be the eight local network ID bytes followed by the exact 20-byte header with the validated hop count set to zero (`byte[5] & 0xF0`). Every header field except hop count is end-to-end authenticated. For request kinds 1, 3 and 5, use I as AES-GCM associated data.

For each request expecting a reply, define R as the first 16 bytes of SHA-256 over the concatenation of the request’s I, ciphertext and 16-byte GCM tag, in that order. Both endpoints already have those bytes. The digest includes the request kind, sequence and attempt, survives forwarding, and binds even an empty probe to a protected request. A hub that has lost the device key can still compute R from the received frame.

| Reply | Endpoint authentication |
| --- | --- |
| 2 Recognized, 4 Relay result | Use the reply’s I followed by R as AES-GCM associated data. Allocate a fresh sequence ID from the reply sender’s shared counter for this pairing. |
| 6 UnknownPairing | Put the request sequence ID in the reply’s header slot. Sign ASCII `roo_comms/v1/unknown` followed by the reply’s I and R with the hub identity key. Verify with the public key pinned during pairing. |

All three replies use the triggering request’s attempt in the packed header byte. Before sending a request, the origin saves R in the pending exchange indexed by attempt. A reply is eligible only for a live exchange of the appropriate kind and a transmitted attempt. Use the saved R to verify the reply. A membership check on a reading needs 16 bytes of digest storage. A three-attempt probe or command needs at most 48 bytes and can accept a delayed reply to any transmitted attempt until its deadline. R is never a wire field.

The outer tag on every enrolled frame is the first eight bytes of HMAC-SHA-256 under the forwarding key. Its input is the locally stored network ID followed by all preceding wire bytes, including the actual hop count and endpoint authenticator. Repeaters can verify and forward replies using the frame alone. Verify the outer tag before cache admission and endpoint authentication before updating application or pairing state. [Authenticated encryption](https://www.rfc-editor.org/rfc/rfc5116.html) · [Ed25519](https://www.rfc-editor.org/rfc/rfc8032.html)

Derive one AES-128-GCM key per pairing and kind using HKDF-SHA-256 with the terminal root as input, eight-byte network ID as salt and ASCII `roo_comms/v1/aead` followed by the eight pairing ID bytes and the kind byte as info. Use a 12-byte nonce of seven zero bytes, one byte containing the decoded attempt value (0, 1 or 2), and the four sequence bytes. The keys remain separate by kind even though sequence allocation is shared. Follow the [reservation and reset rules](#sequence-reservations-and-hard-resets) before encrypting. [HKDF](https://www.rfc-editor.org/rfc/rfc5869.html)

For a probe or command, a retry keeps the sequence ID and plaintext, advances the attempt and seals once under its new nonce. Retransmitting the same attempt copies its saved protected bytes. Losing a pending exchange on reset abandons it. Never reuse a sequence/attempt under the same key for a new encryption.

## Delivery and membership

### Bounded multi-hop forwarding

Use a maximum of **three repeater transmissions per direction**. An origin sends hop 0. After outer authentication, a repeater receiving hop 0, 1 or 2 can rebroadcast with hop incremented by one and an updated forwarding tag. A destination accepts hops 0 through 3. A hop-3 copy is never eligible for forwarding and must not occupy a forwarding cache entry. Replies originate at hop 0. No node needs a parent or a reverse route.

To bound loops and duplicates, each repeater forwards a given protected attempt at most once while its cache entry lives. Identify it by a 128-bit digest (first 16 bytes of SHA-256) of I, the body and the endpoint authenticator. This keeps altered immutable bytes from reserving the genuine attempt's cache slot by identity alone. Cache before scheduling, jitter by 3–15 ms, and keep the lowest eligible hop heard before transmission. Discard later copies after sending. A longer path arriving first can reduce reach for that attempt. A fresh attempt gives forwarding another opportunity.

Use 64 entries with a two-second lifetime, eight queued transmissions and a rolling maximum of 32 forwards per second per repeater. Drop new work when full. Replies and probes share these budgets. For R reachable repeaters a single protected attempt costs at most 1 + R broadcasts while caches remain live, even in a diamond topology. Three serial repeaters add up to 45 ms of forwarding jitter per direction before radio, scheduling and storage delays. Measure a return path across three repeaters before selecting wake budgets.

### Membership checks and reset behavior

The device chooses the check interval locally. The default is **five minutes** (300,000 ms). Request a check on the first reporting wake, then on the first eligible report at or after the interval since the last attempt. A check can ride on that report or use a standalone probe. A sleeping terminal never wakes solely to meet this schedule. Powered relay terminals and repeaters can issue a probe when due.

An explicit check or probe starts a new interval. A missed reply leaves the schedule running from the attempt. Zero disables automatic checks while allowing explicit ones. Retain the configured interval alongside the remaining time. If the interval changes between wakes, keep the validated sequence cursor and start the new schedule on the next eligible report. Interval selection needs no packet field or hub negotiation.

Permit one pending check per pairing. A check attached to an environmental reading has a single transmit attempt. Keep the pending request fingerprint until completion or expiry. While it is pending, send fresh readings as soon as available with new counters, attempt 0 and the check flag clear. These sends leave the pending check and its deadline intact.

The hub first checks network framing and the forwarding tag. For a known active pairing, verify end-to-end authentication, role, request body and sequence before acknowledging. For checked notifications, keep a separate durable checked-sequence cursor. ACK an authenticated check at or above the checked cursor unless it trails the latest accepted notification by more than 31 sender sequence positions. Count gaps in that distance. A probe or relay result never advances the notification cursor. Advance each cursor monotonically. An older sample never updates telemetry. Suppress duplicate ACKs for the same attempt for two seconds. For a probe or relay request, accept a fresh request or a retry of the latest one. Sign a NACK only for a well-formed check naming a pairing absent from the authoritative active registry, including a deliberately removed pairing. Bind the signed reply to the received protected request as specified in [Header integrity and replay protection](#header-integrity-and-replay-protection). For an absent pairing the hub can check outer authentication, flags and wire lengths only. Never translate authentication failure, storage error, incomplete boot, stale replica or temporarily inaccessible registry into UnknownPairing. Suppress replies when the hub cannot determine membership.

The arrows below show logical endpoints. The same outcomes apply when a notification carries the check or repeaters carry the frames.

```mermaid
sequenceDiagram
    participant T as Terminal
    participant H as Hub
    T->>H: 5 Membership probe, or 1 Notification with check
    alt Hub authenticates a request for an active pairing
        H-->>T: 2 Recognized, empty body
        Note over T: Verify reply and record time of recognition
    else Hub confirms pairing absent from its registry
        H-->>T: 6 UnknownPairing, signed empty-body reply
        Note over T: Verify pinned hub signature and signal pairing lost
    else Deadline expires without a valid matching reply
        Note over T: Mark unconfirmed, retain pairing and check later
    end
```

Accept a reply only before the deadline after authenticating it against a saved attempt of the current check. For a signed NACK also require its header sequence ID to match the pending request. Close the pending exchange once. On a verified UnknownPairing, persist pairing-lost status, disable ordinary application traffic under that pairing and require explicit user action to pair again. Consecutive misses can be displayed as loss of contact.

While initializing or recovering from accidental database corruption the hub stays silent about absence. Treating a failed read as an empty registry would let a storage fault unpair an entire installation. A normal hub restart restores registry, keys and counters. A **registry reset** atomically retires all sensor and actuator memberships. It preserves repeater memberships and their journals so a sleeping terminal can receive signed absence over its original path. Remove a repeater individually to retire it. The reset preserves the network ID, channel, forwarding key and signing identity in a separate recovery record. Only after reset completion can the hub sign absence. A total wipe, replacement hub, unavailable forwarding key or changed channel can leave the terminal with silence. A different signing identity cannot establish that the original hub forgot the device. Recover through user-approved pairing in that case. Protect the recovery record against rollback and copying to concurrently active hubs.

### Application delivery and sleep

Serialize processing per pairing. Keep a separate durable receive cursor for each request kind so a later probe cannot suppress an in-flight notification. A higher authenticated sequence is new, an equal sequence is a duplicate, and an older one is stale. Serialize outstanding relay commands per pairing. Environmental notifications can be sent back to back while a membership check is pending. Authenticate retries before replying. Bound duplicate replies to one per received request attempt during a two-second cache interval. Under resource pressure suppress excess replies. Rate-limit unknown-pairing signatures separately to four per second per hub, with at most one per protected request fingerprint during that interval.

A membership ACK proves recognition and authenticated receipt at the protocol endpoint. Applications needing durable telemetry can atomically store the reading or inbox entry with its accepted sequence, then publish once. Keep the replay cursor durable across restart and persist it before application side effects.

#### Relay state ordering

For a fresh relay write, commit the request sequence and target state atomically. Apply the target before replying and reconcile it on boot. Persist local output changes as the new target without changing the last accepted request sequence. A retry of the latest request never repeats the write. Finish any outstanding reconciliation, then answer with the **current logical state**, even if another local action has changed it since the first reply. Physical contact feedback requires a sensor.

Serialize each snapshot with allocation of its sequence ID. Both unsolicited notifications (kind 1) and newly generated relay results (kind 4) carry the state at that point. Retransmitting saved bytes preserves the original snapshot and ID.

At the hub, keep one durable latest relay state and sequence per pairing. Only an authenticated, eligible snapshot with a higher ID can replace that state. Commit both together before publishing. A matching result completes the pending command once, even when a newer notification has already updated the state. An unsolicited notification can never complete a command. Process any membership check on a notification independently of its eligibility to update the displayed state.

For relay control the hub initiates the exchange, and the actuator returns its logical output state. The diagram shows the endpoints of a write to one port.

```mermaid
sequenceDiagram
    participant H as Hub
    participant R as Relay terminal
    H->>R: 3 Relay request, set selected port on
    Note over R: Commit request sequence and target, then apply target
    R-->>H: 4 Relay result, output bits
    Note over H: Match result to pending write and complete it
```

For example, the relay sends result 101 (ON), then a local switch changes the output and the relay sends notification 102 (OFF). If 102 arrives first, a valid 101 still completes the command before its deadline. The hub continues to show OFF. If the relay answers a retry after the switch changed, its fresh result reports OFF.

#### Transmission deadlines

| Operation | Originating device behavior |
| --- | --- |
| Environmental reading | Send each fresh sample once at attempt 0 with a new counter, as soon as the radio can transmit. For a checked sample, process the answer asynchronously while continuing to sample and transmit. The 550 ms default bounds how long the check accepts a reply. On expiry mark the check unconfirmed and retain the pairing. |
| Standalone membership probe or relay request | While pending, send at 0, 160 and 340 ms with a default deadline of 550 ms. Skip attempts outside a shorter caller budget. Keep the same request counter across retries. An expired relay operation has an unknown outcome. |

Enable reception before initiating an exchange that expects a reply and continue servicing callbacks while waiting. A forwarded copy of an earlier sample can still arrive after a newer one. Apply only the newer authenticated notification counter to the hub's latest-reading state.

For a sleeping sensor, stop the radio after local transmit completion on an unchecked wake. Enqueueing alone does not establish completion. On a checked wake, wait for both transmit completion and a verified answer, or stop at expiry. Unrelated frames and duplicates never extend the deadline. Bound startup and transmit completion so a missing callback cannot keep the sensor awake indefinitely. On local failure, abandon the consumed sequence and try a fresh sample at the next scheduled wake. Observe the [button wake rules](#discovery-and-approval) before sleeping.

## Persistent state and deep sleep

Deep sleep ends the running application and any pending exchange. The next reporting wake needs enough state to keep the membership schedule and avoid reusing a nonce. Settings can be reused across wakes. A sequence checkpoint is single-use.

| State | Lifetime | When to commit |
| --- | --- | --- |
| [Sampling and membership-check intervals](#membership-checks-and-reset-behavior) | Durable settings with optional retained copies | On a configuration change or clear |
| [Pairing key](#pairing-key-generation-and-storage) | Private durable record with an optional retained copy | First generation or explicit local replacement |
| Identity, channel, forwarding key, member credentials, descriptor and enrollment receipt | Private durable records | Create, enroll, replace, revoke or reset |
| Sender sequence high-water mark, one per local endpoint and pairing | Durable journal | Reserve the next block of 256 **before** its first encryption |
| Sensor's shared send cursor and time to next check | Working RAM while awake, retained memory for a scheduled deep sleep | Seal the checkpoint immediately before sleep, after the last send |
| In-flight requests, deadlines and repeater caches | Working RAM | Discard on restart |
| Per-kind request cursors, checked-notification cursor, latest relay snapshot and sequence, actuator target and pairing-lost state | Durable journal | Commit acceptance before side effects, persist authoritative loss before reporting it |

### Sequence reservations and hard resets

Each sender persists the inclusive end of its reserved block before using it. The working cursor records the last ID allocated, including any consumed by a failed send. Never wrap the counter. Limit the final block to the remaining IDs and renew the pairing before exhaustion.

**Hard reset with intact durable storage.** Discard the working cursor, retained checkpoint and pending exchanges. Load the durable high-water mark and skip the unused tail. For example, a terminal that sent through 103 with 1–256 reserved must commit a high-water mark of 512 before sending 257. Its hub accepts the gap. A hub restart follows the same rule for its own sends and restores its receive cursors and latest relay state. Neither restart requires pairing again.

**Lost or untrustworthy journal.** Suspend traffic under the affected credentials. Never reconstruct a counter from the last packet the peer remembers, since later transmissions may have been lost. Remain silent about membership during a storage error. If the current journal cannot be recovered, require explicit enrollment with a fresh pairing ID and root before resuming traffic. A full erase also requires a new pairing. If it erased the device's pairing key, update the enclosure label after generating its replacement. The hub must authoritatively retire an unsafe pairing before signing absence for it.

### Restoring a checkpoint

On a scheduled timer wake, verify the deep-sleep reset reason and timer wake source, then consume the single-use checkpoint before any transmission. Bind it to the pairing ID and durable reserved high-water mark, validate the cursor range and checksum, and subtract elapsed sleep from the remaining check interval. Capture a new checkpoint only after the final transmission before sleep. An application must never restore a saved copy of retained state. On any other reset, ambiguous wake, changed credentials or damaged checkpoint, discard the checkpoint and follow the hard-reset rules for the active pairing. After discarding the checkpoint, request a check on the first reporting wake if automatic checks are enabled. Light sleep retains the running endpoint.

### Storage freshness and restores

Before enabling radio traffic, verify that the installation identity, membership registry and active journals are current and exclusive to this installation. Stay offline when their freshness is unknown. A stale registry can produce a false signed absence. A stale sender journal can cause [GCM nonce reuse](https://www.rfc-editor.org/rfc/rfc5116.html#section-5.1.1).

A restored payload requires an independently retained current record against which to validate it. Never authorize a negative receipt or resume an old pairing from an unverified snapshot. Exclude protocol storage from full-image restores or provision a new installation identity and pair again. Transparent restore requires an independently current, exclusive witness outside the restored image.

## Security boundaries

| Actor or failure | Damage and boundary |
| --- | --- |
| Observer without credentials | Sees radio addresses, timing, message kinds and clear identifiers. Packet length is constant across relay values for each kind. Header or ciphertext alterations fail outer verification. Recorded intact frames can still consume airtime and be forwarded again after caches expire. Endpoint sequence checks suppress stale operations, and verifying the saved request fingerprint suppresses stale membership replies. |
| Rogue enrolled device or compromised repeater | Knows the forwarding key and can produce an outer tag. Changing an end-to-end field or protected payload still fails at the endpoint. Hop count expresses a limit on honest forwarding. A dishonest forwarder can misstate it, drop or delay traffic, exhaust queue or signature budgets, or disrupt coverage. Local rate limits bound honest work, not the radio medium. |
| Delayed genuine command | A previously accepted request cannot apply twice with intact replay state. A genuine command delayed before first acceptance can still apply after its sender times out. Applications needing an actuator-side expiry require a separate freshness policy. |
| Bogus membership rejection | A group member can solicit limited signed statements about absent IDs. It cannot turn one into a rejection of a different pairing or fresh check. A terminal never forgets a pairing on the strength of the forwarding MAC or silence. The active/absent distinction can disclose membership to an enrolled observer. |
| Compromised terminal or exposed pairing key | A terminal root permits impersonation within that pairing but gives no authority to sign UnknownPairing. Revoke a compromised enrollment and pair again with fresh credentials. A pairing key copied from an enclosure or a captured Serial session permits impersonation in future pairing windows. Replace the exposed key and any printed copy. Existing traffic roots remain independent. Rotate the group key to revoke forwarding access. |
| Compromised hub identity or stale registry | The signing key can authorize a false UnknownPairing. A rolled-back membership database can misreport absence even with valid signatures. Keep one authoritative hub, isolate the signing identity, and suspend status replies until recovery finishes. Loss of the identity requires trusted re-pairing. |
