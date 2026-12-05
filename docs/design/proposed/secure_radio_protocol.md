# Proposed roo_comms radio protocol

**Draft for review · wire version 1 · 2026-12-05**

## Objective

Let a home automation terminal communicate with its hub across up to three repeaters and periodically verify that the hub still recognizes its pairing. A user can enroll a terminal or add a repeater with a button press and approval at the hub.

## Motivation

A greenhouse sensor might wake every five seconds to send a reading, while its owner needs to know within a few minutes when the hub has forgotten it. A useful protocol lets the sensor spend most wakes transmitting briefly, then occasionally listen for an answer it can trust.

## Background

- **Routine monitoring.** A battery-powered greenhouse sensor sends temperature and humidity. About once a minute it stays awake after sending so the hub can confirm that the sensor still belongs to the installation.
- **Recovery.** After a normal controller restart the sensor should hear a positive acknowledgment. After an intentional pairing-table reset it needs a distinct answer that tells the user to pair again. A flat repeater battery or a lost radio packet can also cause silence.
- **Coverage and control.** A controller in a house can reach a greenhouse via powered repeaters in a shed and at the greenhouse door. It asks an electrical relay to turn on ventilation and report its output state. The result can return via a different set of repeaters.

ESP-NOW broadcasts reach listening devices on the same radio channel within range. A radio transmit callback describes local transmission or link-layer delivery. Knowledge of a pairing belongs to the hub. [ESP-NOW delivery semantics](https://docs.espressif.com/projects/esp-idf/en/stable/esp32/api-reference/network/esp_now.html)

## Requirements

- Authenticate the terminal, the hub and their application messages. Keep readings, commands and terminal credentials confidential from repeaters.
- Allow direct communication and paths through one, two or three repeaters in each direction without changing terminal pairings. Bound forwarding and time awake.
- Pair devices within direct radio range. Show the requester’s MAC address, require human approval at the hub, and support cancellation and recovery from a lost confirmation.
- Distinguish a live hub recognizing the terminal, a live hub reporting that it has forgotten the pairing, and an exchange with no trustworthy answer.

## Design Overview

### Roles and identity

One **hub** owns the membership registry. A **terminal** is a sensor or actuator. A **repeater** rebroadcasts a frame so the next receiver can hear it. The **hop count** counts repeater transmissions already made. A frame forwarded by three repeaters has crossed four radio links. Each leg of an exchange starts at zero.

**Pairing** starts when the operator opens pairing mode on the intended hub, then presses the button on the nearby device. Its request identifies its Wi-Fi station MAC and capabilities. The operator selects that candidate at the hub, types the ten-digit code printed on the case, and approves it. A password-authenticated key exchange proves that the selected device and the approving hub know the same code. Each enrollment creates a fresh **pairing ID** and secret root key shared only by that device and the hub. A **descriptor** identifies the device role and capabilities shown for approval. Repeaters pair in their own role and receive the shared network forwarding key. Adding one leaves terminals paired to the same hub. Terminals also pin the hub's long-lived public signing key during pairing. This gives them a way to recognize the hub even after it has forgotten their individual secrets.

### Reports, checks and replies

A **notification** carries a reading or unsolicited output-state report. An environmental notification is a snapshot. Send each fresh measurement once, even when requesting a membership check. Most notifications need no reply. A terminal can attach a **membership check** to a report or send a check on its own. Every enrolled frame carries a four-byte **sequence ID** in its header. A reading keeps its ID along every path, so the hub can recognize multiple copies. When a request needs a reply, both endpoints can compute a short fingerprint of the protected request. The reply authenticates that fingerprint without sending it over the radio. The terminal listens briefly for one of two answers:

- **Recognized (ACK).** The hub authenticated this request under the active pairing and received it. This answers the sensor's membership question independently of telemetry storage or onward delivery.
- **UnknownPairing (NACK).** The same hub attests that the specified pairing is absent from its authoritative registry. The hub signs this answer with its long-lived identity key because the terminal's root may already be gone.

A **relay request** asks an actuator to read or set outputs. Its **relay result** reports the resulting logical state. A membership ACK and a relay result answer different questions.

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

## Design Details

### On-air pairing

#### Case label and approval

Print the terminal's six-octet Wi-Fi station MAC and a ten-digit decimal pairing code on its case. Generate four cryptographically random bytes per device, interpret them as an unsigned big-endian integer and print its decimal value padded on the left with zeros to ten digits. This preserves 32 bits of entropy. Group the label as three, three and four digits for readability. For example, bytes `01 23 45 67` print as **001 908 8743**.

The operator types all ten digits on the hub's numeric keypad. The hub inserts the visual grouping automatically and preserves leading zeros. Before approval, require exactly ten ASCII digits with a value from `0000000000` through `4294967295` inclusive. Reject out-of-range values before conversion to four bytes. Random codes can coincide across devices. The MAC and authenticated pairing transcript identify the selected candidate.

The operator first opens a two-minute pairing window on the intended hub, then long-presses the nearby device to open its own two-minute window. Both show a pairing indicator. During one complete sweep of the locally permitted channels (one-second dwell per channel), the device broadcasts discovery and collects readiness replies. Zero candidates starts another sweep while the window is open. Two distinct candidates abort the session and prompt the operator to close the other window. After observing exactly one, the device returns to its channel and repeats discovery by unicast. Only this selected hub offers the candidate's MAC and descriptor for approval. Steps 2–6 are unicast between these station MACs. If the terminal hears another distinct ready candidate before accepting credentials, cancel locally and require a new pairing window. If the hub already committed, apply the lost-confirmation recovery rules below. This helps avoid accidental enrollment with neighboring equipment. The operator matches the MAC to the case, types the case code on the numeric keypad, and explicitly approves that candidate. The hub needs no preloaded device secrets or online registry. It discards the entered code after this attempt. Long-lived traffic keys are generated during enrollment. A second device button press cancels. Enrolled repeaters ignore commissioning frames.

**What the operator verifies.** Direct reception and the MAC help locate the device. Plaintext MACs and printed codes sent in advertisements can be observed and copied. To authenticate the selected device, the pairing request carries a proof derived from the printed code. A recorded exchange supplies no offline check for guesses under the PAKE's assumptions. Someone with access to the label can use the code while pairing is open. Physical proximity is an installation procedure. Radio range, source MAC matching and signal strength cannot establish a distance bound.

#### Pairing exchange

Use SPAKE2 with explicit mutual key confirmation, RFC 9382 P-256/SHA-256/HKDF/HMAC. The hub is party A and the device is party B. Hardware receives a short case code at labeling. The hub creates its network ID, group forwarding key and Ed25519 signing identity locally and stores them separately from membership records. [RFC 9382](https://www.rfc-editor.org/rfc/rfc9382.html)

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
    O->>H: Enter printed code and approve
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

Use uncompressed SEC1 points and the RFC's P-256 M and N. Reject invalid points and inconsistent session IDs, radio source, descriptor, role, channel or length. Bind party identity A to the six hub MAC octets and B to the six requester MAC octets. Define context C as SHA-256 of ASCII `roo_comms/v1/pair` followed by the exact packets for steps 1, 2 and 3 in order. Supply C as the RFC key-confirmation AAD. For the password scalar, use PBKDF2-HMAC-SHA-256 with the entered decimal value encoded as four unsigned big-endian bytes as the password, ASCII `roo_comms/v1/pin` followed by the requester MAC as salt, 10,000 iterations and a 48-byte output. Interpret the output as an unsigned big-endian integer modulo the P-256 subgroup order. Regenerate the printed code at labeling in the negligible zero-scalar case. No packet contains the code, a code hash or a MAC keyed directly by the code. [SPAKE2 setup and key schedule](https://www.rfc-editor.org/rfc/rfc9382.html#section-3.2)

After verifying cB, derive the 16-byte enrollment key with HKDF-SHA-256 using SPAKE2 Ke as input, C as salt and ASCII `roo_comms/v1/enroll` as info. Use this fresh session key exactly once for AES-128-GCM with a 12-byte all-zero nonce. Authenticate the step 6 clear prefix through H as associated data. Encrypt, in order, pairing ID (8 bytes), device root (32), forwarding key (32) and hub signing public key (32). The membership signing and data keys stay independent of the case code.

#### Failures, retries and replacement

Allow one distinct PAKE exchange per device button press and one per explicit hub approval. Only identical retransmissions can reuse a live exchange. Close on failed confirmation, cancellation or expiry and discard ephemeral secrets. A fresh attempt requires another press, fresh nonces and shares, and new hub approval. Rate limits apply across claimed MACs so changing addresses cannot multiply guesses within an approval window. With a uniformly random 32-bit code, one independent online guess succeeds with probability 1 in 4,294,967,296. Keep codes and derived password material out of logs.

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

**Waiting for human approval (step 1).** On the selected hub's channel, the device repeats the identical unicast Discover once per second until it receives Invite or its two-minute pairing window closes. The hub keeps one pending approval for that candidate while its own window is open. Repeated Discover messages preserve any digits the operator has entered. They do not restart either window. After approval, a duplicate Discover elicits the saved Invite.

**Waiting for a radio reply (steps 2–5).** The hub starts its first ten-second reply timer when it sends the post-approval Invite. The device starts its first reply timer when it receives Invite and sends Request. Each side resends its outstanding packet once per second while waiting. Advancing to the next outbound step starts a fresh ten-second timer for that reply. A duplicate elicits the saved response and does not extend the timer. Stop waiting at the earlier of the reply deadline and the local pairing-window deadline. Retries reuse identical bytes and never repeat encryption.

**Recovering the final reply (step 6).** During the two-minute transaction lifetime the hub can return cached step 6 for the identical verified step 5 and a live, unrevoked enrollment, including after a restart **only if** the original expiry was recorded against trustworthy UTC and current trustworthy UTC is still within that window. A clockless hub retries the cached final reply during the original boot using its monotonic timer. Reboot after commit closes its recovery window. The membership remains committed; an incomplete replacement leaves the device with its previous credentials. Reopen pairing on both devices and explicitly approve replacement at the hub. Restarting a timer on boot would extend authorization indefinitely. Expire unfinished approval on cancellation, timeout or loss of trustworthy expiry state. Cap discovery entries at 16 and active approvals at four.

For an already registered MAC, show the existing device and require explicit replacement approval before retiring its pairing. A MAC collision, discovery or failed proof cannot evict a member. The hub retires the selected previous entry atomically with successful enrollment. The device retains its previous credentials until it verifies step 6. If all copies of that reply are lost, the previous local record can receive UnknownPairing. Reopen pairing to recover.

### Enrolled frame format

Use one ESP-NOW Long Range broadcast per transmission, up to 250 bytes. Header integers use unsigned big-endian encoding. Every enrolled frame uses the same 20-byte header. On every enrollment the hub generates a cryptographically random eight-byte pairing ID and redraws on collision with an active ID. The radio frame carries this ID. Each participant supplies its eight-byte network ID from local configuration when authenticating the frame. A repeater filters foreign traffic by verifying the forwarding tag.

| Byte offset | Bytes | Field |
| --- | ---: | --- |
| 0 | 4 | ASCII `ROOC` |
| 4 | 1 | Version, 1 |
| 5 | 1 | Packed counters. Bits 3–0 hold the hop count. Bits 7–4 hold the attempt. |
| 6 | 1 | Message kind below |
| 7 | 1 | Flags, bit 0 requests a membership check on a notification. All other bits zero. |
| 8 | 8 | Pairing ID |
| 16 | 4 | Sequence ID for this pairing and kind. Kinds 1–5 use the sender’s counter. Kind 6 uses the triggering request’s ID. |
| Following header | Variable | Protected body, endpoint authenticator, then 8-byte forwarding tag |

Encode byte 5 as `(attempt << 4) | hop`, with bit 0 the least significant bit. Each counter occupies one nibble so a future version can raise either limit without moving existing values. Decode the full nibbles as `hop = byte & 0x0F` and `attempt = byte >> 4`. Version 1 accepts hops 0–3 and attempts 0–2, so only bits 1–0 and 5–4 can be nonzero. Endpoints and repeaters discard out-of-range values before processing. The first retry originates at `0x10` and reaches `0x13` after three repeater transmissions. Forwarding stops at hop 3.

For kinds 1–5 the body is ciphertext followed by a 16-byte AES-GCM tag, even for an empty body. The plaintext limit is 206 bytes. Kind 6 has an empty body and a 64-byte Ed25519 signature. Check exact lengths before parsing or allocating.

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
    fixed32 mask = 1;   // Bit 0 selects the first port. Zero reads state.
    fixed32 write = 2;  // Desired output bits for the selected ports.
  }
  message RelayResponse {
    fixed32 state = 1;  // Logical output bits.
  }
  oneof contents {
    EnvironmentalSensorReadings environmental_sensor_readings = 5;
    RelayRequest relay_request = 6;
    RelayResponse relay_response = 7;
  }
}
```

### Maximum body and frame sizes

The largest protobuf emitted by this schema is **31 bytes**. An environmental report can carry five optional floats. Each occupies five bytes including its tag. Each of the two sensor submessages adds a two-byte wrapper, and the outer readings selection adds two more. An environmental pairing descriptor with both capability flags set is six bytes. These maxima describe canonical encodings of the defined fields. Unknown fields, repeated occurrences and future schema additions can consume the larger framing allowance. Apply the wire limits before decoding.

| Enrolled message | Largest defined body (bytes) | Maximum ESP-NOW payload with this body (bytes) |
| --- | ---: | ---: |
| Notification, with or without a membership check | 31 | 75 |
| Recognized | 0 | 44 |
| Relay request | 12 | 56 |
| Relay result | 7 | 51 |
| Membership probe | 0 | 44 |
| UnknownPairing | 0 | 92 |

These totals include the 20-byte header, body, endpoint authenticator and eight-byte forwarding tag. ESP-NOW and 802.11 overhead is additional. Every encrypted frame has **206 bytes** available for plaintext within the **250-byte ESP-NOW payload**. Requesting a membership check uses an existing flag bit, adding zero bytes to a report. A checked maximum-size reading and its ACK use 75 + 44 = 119 bytes across the two originating transmissions. The largest enrolled frame using the defined bodies is the 92-byte signed NACK.

### Header integrity and replay protection

The four-byte **sequence ID** identifies a logical message within its pairing and kind. Two copies of reading 81 received by different paths have the same ID and attempt. The hub processes that reading once. A retry of a relay command keeps its ID and increments its attempt so repeaters can forward it again. A new measurement gets a new ID immediately. The sequence ID appears once on the wire, at header offset 16.

Let I be the eight local network ID bytes followed by the exact 20-byte header with the validated hop count set to zero (`byte[5] & 0xF0`). Every header field except hop count is end-to-end authenticated. For request kinds 1, 3 and 5, use I as AES-GCM associated data.

For each request expecting a reply, define R as the first 16 bytes of SHA-256 over the concatenation of the request’s I, ciphertext and 16-byte GCM tag, in that order. Both endpoints already have those bytes. The digest includes the request kind, sequence and attempt, survives forwarding, and binds even an empty probe to a protected request. A hub that has lost the device key can still compute R from the received frame.

| Reply | Endpoint authentication |
| --- | --- |
| 2 Recognized, 4 Relay result | Use the reply’s I followed by R as AES-GCM associated data. Allocate a fresh sequence ID from the reply sender’s counter for its kind. |
| 6 UnknownPairing | Put the request sequence ID in the reply’s header slot. Sign ASCII `roo_comms/v1/unknown` followed by the reply’s I and R with the hub identity key. Verify with the public key pinned during pairing. |

All three replies use the triggering request’s attempt in the packed header byte. Before sending a request, the origin saves R in the pending exchange indexed by attempt. A reply is eligible only for a live exchange of the appropriate kind and a transmitted attempt. Use the saved R to verify the reply. A membership check on a reading needs 16 bytes of digest storage. A three-attempt probe or command needs at most 48 bytes and can accept a delayed reply to any transmitted attempt until its deadline. R is never a wire field.

The outer tag on every enrolled frame is the first eight bytes of HMAC-SHA-256 under the forwarding key. Its input is the locally stored network ID followed by all preceding wire bytes, including the actual hop count and endpoint authenticator. Repeaters can verify and forward replies using the frame alone. Verify the outer tag before cache admission and endpoint authentication before updating application or pairing state. [Authenticated encryption](https://www.rfc-editor.org/rfc/rfc5116.html) · [Ed25519](https://www.rfc-editor.org/rfc/rfc8032.html)

Derive one AES-128-GCM key per pairing and kind using HKDF-SHA-256 with the terminal root as input, eight-byte network ID as salt and ASCII `roo_comms/v1/aead` followed by the eight pairing ID bytes and the kind byte as info. Use a 12-byte nonce of seven zero bytes, one byte containing the decoded attempt value (0, 1 or 2), and the four sequence bytes. Each kind has a single originating endpoint. Start new logical messages at sequence 1. Persist a reserved sequence high-water mark before using any number in that range. After losing retained state skip the remaining range. Renew the pairing before wrap or after loss or rollback of counter state. For a registered device with unsafe counters, retire the affected pairing in the authoritative registry before issuing a NACK. [HKDF](https://www.rfc-editor.org/rfc/rfc5869.html)

For a probe or command, a retry keeps the sequence ID and plaintext, advances the attempt and seals once under its new nonce. Retransmitting the same attempt copies its saved protected bytes. A newly generated positive reply always allocates a fresh sequence. Losing a pending exchange on reset abandons it. Never reuse a sequence/attempt under the same key for a new encryption.

### ESP32 cryptography and SDK responsibilities

| When | Operations and ESP32 support |
| --- | --- |
| Each report, ACK or command | AES-128-GCM protects a small body. HMAC-SHA-256 covers the complete packet for forwarding. ESP-IDF provides these primitives through Mbed TLS. Hardware AES and SHA acceleration are configurable on ESP32, C3 and S3. Acceleration of an entire GCM or HMAC operation depends on the target, backend and message length. Cache the HKDF-derived traffic key while its pairing is active. |
| Each forwarded attempt | A repeater verifies one HMAC, hashes the immutable bytes for duplicate suppression, and produces one HMAC when forwarding. It uses no terminal root or public-key operation on this path. |
| Enrollment only | P-256 arithmetic and PBKDF2-HMAC-SHA-256 are available through Mbed TLS. The proposed RFC 9382 SPAKE2 exchange needs a vetted compatible implementation and its test vectors. Matter's SPAKE2+ is a different wire protocol. The 10,000-iteration password derivation costs time and energy at enrollment only. |
| Pairing lost | The hub signs an UnknownPairing reply with Ed25519. The device verifies one for a matching pending check. Espressif distributes an ESP-IDF libsodium port providing signing and verification. Positive minute checks use symmetric authentication. Filter unrelated replies before signature verification and bound verification work per pending check. |

The expected small cost for routine reports is an engineering estimate. Measure incremental firmware size, peak heap and stack, and seal/verify time on the smallest supported terminal. Measure energy from wake through confirmation on the actual radio profile. Record pairing and signed rejection separately so their public-key costs do not distort the periodic-report figure. [ESP-IDF Mbed TLS](https://docs.espressif.com/projects/esp-idf/en/stable/esp32c3/api-reference/protocols/mbedtls.html) · [Espressif libsodium](https://components.espressif.com/components/espressif/libsodium) · [Matter cryptography configuration](https://github.com/project-chip/connectedhomeip/blob/master/config/common/cmake/Kconfig)

**ESP-NOW provides the radio transport.** Native ESP-NOW offers CCMP for unicast when peers share a local master key (LMK). Initial discovery has no such shared key, and native ESP-NOW does not encrypt broadcasts. After pairing, encrypted unicast would protect a known immediate neighbor. This network broadcasts so a terminal can reach any nearby repeater, while only its hub can read a report or authorize a command. The wire profile therefore uses application-layer security on every path. The optional higher-level Espressif ESP-NOW component also offers group security, forwarding and ACKs. Its group credential and transport ACK do not establish which hub accepted a particular terminal's membership check. [ESP-IDF ESP-NOW security](https://docs.espressif.com/projects/esp-idf/en/stable/esp32/api-reference/network/esp_now.html#security) · [Espressif ESP-NOW component](https://docs.espressif.com/projects/esp-now/en/latest/esp32/api-reference/espnow/espnow.html)

### Persistent state and deep sleep

A five-second battery sensor can enter ESP32 deep sleep after every transmission. On an unchecked wake, allow the radio to finish transmitting before sleeping. On a checked wake, listen until a verified reply or the chosen wake budget expires. A pending exchange ends at sleep. At five-second intervals a one-minute check normally opens one receive window per twelve reports.

| State | Where it lives | When to commit |
| --- | --- | --- |
| Identity, channel, forwarding key, member credentials, descriptor and enrollment receipt | Private durable records | Create, enroll, replace, revoke or reset |
| Sender sequence high-water mark, separately for each message kind | Durable journal | Reserve the next block of 256 **before** its first encryption |
| Sensor's current notification sequence and time to next check | Working RAM while awake, RTC retention for a scheduled deep sleep | Seal the checkpoint immediately before sleep, after the last send |
| In-flight requests, deadlines and repeater caches | Working RAM | Discard on restart |
| Hub receive cursors, checked-notification cursor, actuator target and pairing-lost state | Durable journal | Commit acceptance before side effects, persist authoritative loss before reporting it |

The terminal increments its notification counter in RAM. At five-second intervals a full 256-number block lasts 21 minutes 20 seconds. A thousand consecutive reports take four sender reservations from a fresh pairing. With two-bank witnessed records each reservation commits two blobs, one payload and one head. A terminal receiving a positive membership reply needs no extra durable write. The hub's durable incoming replay cursor has a different write load. At one accepted reading every five seconds, the hub makes 17,280 logical receive commits per terminal per day, in addition to its outgoing reservations. The two-bank backend writes two blobs per commit. Size the hub journal for the aggregate rate, wear leveling and garbage collection. A higher-endurance journal such as FRAM, or a transactional database on a gateway, can implement the same persistence interface. Physical sector erases and logical commits are different measurements.

On a scheduled timer wake, verify the deep-sleep reset reason and timer wake source, then consume the single-use RTC checkpoint before any transmission. Bind it to the pairing ID and durable reserved high-water mark, validate the cursor range and checksum, and subtract elapsed sleep from the remaining check interval. Capture a new checkpoint only after the final transmission before sleep. An application must never restore a saved copy of RTC state. On power loss, watchdog, software reset, ambiguous wake, changed credentials or damaged checkpoint, discard the checkpoint, start above the durable reservation and request a check on the first reporting wake. Light sleep retains the running endpoint. ESP32 boot-relative microseconds restart after deep sleep. [ESP-IDF timer](https://docs.espressif.com/projects/esp-idf/en/stable/esp32/api-reference/system/esp_timer.html#obtaining-current-time)

**Using roo_prefs on ESP32.** roo_prefs uses ESP-IDF NVS and is suitable for infrequent operator preferences such as the reporting interval or chosen radio channel. A storage adapter for protocol records must distinguish missing keys from read errors and report a successful durable commit before the reserved counter can be used. Keep coupled fields in a single atomic record. Lazy writes and independent preference setters are unsuitable for committing a nonce reservation or an actuator transaction. Use a roo_prefs Transaction with checked blob operations for each durable record. Its ESP32 NVS backend commits the individual blob synchronously. A transaction scopes access to the collection and does not provide multi-key atomicity. Neither NVS nor a preference checksum provides freshness after a flash image restore. [roo_prefs programming guide](https://github.com/dejwk/roo_prefs/blob/main/doc/programming_guide.md)

**Freshness and supported restores.** A normal boot trusts only the current installation's in-place, exclusive durable head records. Each head selects one of two payload slots and contains its SHA-256 digest. Commit the new payload to the inactive slot first, then atomically replace the head. Validate the selected identity, catalog and each active journal before enabling the radio station. Restoring an older payload backup is supported only against independently retained current heads; a mismatch suspends service. Treat an unreadable head as an error. When supplying a snapshot of unknown freshness, explicitly select restored/unknown mode and remain offline. The stock ESP32 profile offers no monotonic anchor outside flash. Rolling back or cloning the entire flash, heads included, is unsupported and cannot be detected from those bytes. A restore tool must exclude protocol storage or provision an entirely new installation identity and pair again before enabling radio. Snapshot import must never resume an old pairing or authorize a negative receipt. Deployments requiring transparent full-image restore need an independently current, exclusive witness outside the restored image. [GCM nonce reuse](https://www.rfc-editor.org/rfc/rfc5116.html#section-5.1.1)

### Membership checks and reset behavior

By default, request a check on the first reporting wake and the first scheduled wake at or after 60 seconds since the last check attempt. Attach it to the next notification during that wake or send a standalone probe. A terminal sleeping longer checks on its next wake. Applications can request an earlier check. Permit one pending check per pairing. A check attached to an environmental reading has a single transmit attempt. Keep the pending request fingerprint until completion or expiry. While it is pending, send fresh readings as soon as available with new counters, attempt 0 and the check flag clear. These sends leave the pending check and its deadline intact.

The hub first checks network framing and the forwarding tag. For a known active pairing, verify end-to-end authentication, role, request body and sequence before acknowledging. For checked notifications, keep a separate durable checked-sequence cursor. ACK an authenticated check within 31 sequence positions of the latest telemetry and at or above the checked cursor. Advance each cursor monotonically. An older sample never updates telemetry. Suppress duplicate ACKs for the same attempt for two seconds. For a probe or relay request, accept a fresh request or a retry of the latest one. Sign a NACK only for a well-formed check naming a pairing absent from the authoritative active registry, including a deliberately removed pairing. Bind the signed reply to the received protected request as specified above. For an absent pairing the hub can check outer authentication, flags and wire lengths only. Never translate authentication failure, storage error, incomplete boot, stale replica or temporarily inaccessible registry into UnknownPairing. Suppress replies when the hub cannot determine membership.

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

### Bounded multi-hop forwarding

Use a maximum of **three repeater transmissions per direction**. An origin sends hop 0. After outer authentication, a repeater receiving hop 0, 1 or 2 can rebroadcast with hop incremented by one and an updated forwarding tag. A destination accepts hops 0 through 3. A hop-3 copy is never eligible for forwarding and must not occupy a forwarding cache entry. Replies originate at hop 0. No node needs a parent or a reverse route.

To bound loops and duplicates, each repeater forwards a given protected attempt at most once while its cache entry lives. Identify it by a 128-bit digest (first 16 bytes of SHA-256) of I, the body and the endpoint authenticator. This keeps altered immutable bytes from reserving the genuine attempt's cache slot by identity alone. Cache before scheduling, jitter by 3–15 ms, and keep the lowest eligible hop heard before transmission. Discard later copies after sending. A longer path arriving first can reduce reach for that attempt. A fresh attempt gives forwarding another opportunity.

Use 64 entries with a two-second lifetime, eight queued transmissions and a rolling maximum of 32 forwards per second per repeater. Drop new work when full. Replies and probes share these budgets. For R reachable repeaters a single protected attempt costs at most 1 + R broadcasts while caches remain live, even in a diamond topology. Three serial repeaters add up to 45 ms of forwarding jitter per direction before radio, scheduling and storage delays. Measure a return path across three repeaters before selecting wake budgets.

### Application delivery and sleep

For each pairing and request kind, serialize processing and maintain the last accepted security counter. A higher authenticated sequence is new, an equal sequence is a duplicate, and an older one is stale. Serialize outstanding relay commands per pairing. Environmental notifications can be sent back to back while a membership check is pending. Authenticate retries before replying. Bound duplicate replies to one per received request attempt during a two-second cache interval. Under resource pressure suppress excess replies. Rate-limit unknown-pairing signatures separately to four per second per hub, with at most one per protected request fingerprint during that interval.

A membership ACK proves recognition and authenticated receipt at the protocol endpoint. Applications needing durable telemetry can atomically store the reading or inbox entry with its accepted sequence, then publish once. Keep the replay cursor durable across restart and persist it before application side effects. Keep probe state separate from notification state so checking membership cannot supersede a reading. For relay writes, commit the request sequence, target state and result atomically, reconcile outputs to that state on boot, and apply it before replying. A duplicate returns the stored logical state. A matching relay result completes the request once. Physical contact feedback requires a sensor.

For relay control the hub initiates the exchange, and the actuator returns its logical output state. The diagram shows the endpoints of a write to one port.

```mermaid
sequenceDiagram
    participant H as Hub
    participant R as Relay terminal
    H->>R: 3 Relay request, set selected port on
    Note over R: Commit target and result, then apply target
    R-->>H: 4 Relay result, output bits
    Note over H: Match result to pending write and complete it
```

| Operation | Originating device behavior |
| --- | --- |
| Environmental reading | Send each fresh sample once at attempt 0 with a new counter, as soon as the radio can transmit. For a checked sample, process the answer asynchronously while continuing to sample and transmit. The 550 ms default bounds how long the check accepts a reply. On expiry mark the check unconfirmed and retain the pairing. |
| Standalone membership probe or relay request | While pending, send at 0, 160 and 340 ms with a default deadline of 550 ms. Skip attempts outside a shorter caller budget. Keep the same request counter across retries. An expired relay operation has an unknown outcome. |

Enable reception before initiating an exchange that expects a reply and continue servicing callbacks while waiting. A forwarded copy of an earlier sample can still arrive after a newer one. Apply only the newer authenticated notification counter to the hub's latest-reading state.

### Adversarial analysis

| Actor or failure | Damage and boundary |
| --- | --- |
| Observer without credentials | Sees radio addresses, timing, sizes and clear identifiers. Header or ciphertext alterations fail outer verification. Recorded intact frames can still consume airtime and be forwarded again after caches expire. Endpoint sequence checks suppress stale operations, and verifying the saved request fingerprint suppresses stale membership replies. |
| Rogue enrolled device or compromised repeater | Knows the forwarding key and can produce an outer tag. Changing an end-to-end field or protected payload still fails at the endpoint. Hop count expresses a limit on honest forwarding. A dishonest forwarder can misstate it, drop or delay traffic, exhaust queue or signature budgets, or disrupt coverage. Local rate limits bound honest work, not the radio medium. |
| Delayed genuine command | A previously accepted request cannot apply twice with intact replay state. A genuine command delayed before first acceptance can still apply after its sender times out. Applications needing an actuator-side expiry require a separate freshness policy. |
| Bogus membership rejection | A group member can solicit limited signed statements about absent IDs. It cannot turn one into a rejection of a different pairing or fresh check. A terminal never forgets a pairing on the strength of the forwarding MAC or silence. The active/absent distinction can disclose membership to an enrolled observer. |
| Compromised terminal or exposed case code | A terminal root permits impersonation within that pairing. It gives no authority to sign UnknownPairing. Remove the entry and re-pair with fresh credentials. An exposed printed code compromises authentication in future open pairing windows. Change the device code and its label before re-enrolling. Disclosure of the code alone does not disclose an established traffic root. Remove forwarding access by rotating the group key on the remaining nodes. |
| Compromised hub identity or stale registry | The signing key can authorize a false UnknownPairing. A rolled-back membership database can misreport absence even with valid signatures. Keep one authoritative hub, isolate the signing identity, and suspend status replies until recovery finishes. Loss of the identity requires trusted re-pairing. |

## Proposed API

Expose best-effort reporting, a report with a membership check, and a standalone check. Publishing a fresh reading remains available during an outstanding check. A completed check returns `Recognized`, `PairingLost`, `Unconfirmed` or `LocalError`. Expose the last recognition time independently of local send completion. A relay write completes with its matching logical output result or a timeout. All waits leave the scheduler available for radio callbacks.

## Implementation Plan

Follow the [C++ authoring guidance](../../../.github/instructions/general-cpp-code-authoring-instructions.md). Each row describes a proposed commit and its acceptance check.

| Proposed commit | Deliverable and validation |
| --- | --- |
| Encode protected radio frames | Add independent wire fixtures for every kind, protobuf bodies, immutable-header authentication, signed status and bounded parsing. |
| Implement discovery and approved pairing | Add device button and hub approval examples, SPAKE2 test vectors, decimal-code fixtures covering leading zeros, both endpoints and out-of-range input, MAC substitution and failed-confirmation tests, direct channel discovery, cancellation, lost-confirmation retries and reset-safe storage. |
| Add periodic membership checks | Exercise piggybacked and standalone probes, a lost return packet, reset classes, invalid replies and signing limits. Document sleep outcomes. |
| Forward through three repeaters | Deliver the repeater example and topology tests covering chains, loops, diamonds and different return paths. |
| Add application delivery and measure wake time | Verify durable replay handling and relay recovery. Publish measured timing and power for the profiles below. |

## Testing Plan

Check interoperable byte fixtures for pairing steps and all six enrolled message kinds. Exercise discovery with zero, one and two ready hubs, missed advertisements and an unexpected responder. Withhold the ACK for a checked environmental report and supply a new measurement before its deadline. Verify immediate transmission with a fresh counter and attempt 0. A delayed ACK for the first report completes its pending check only before expiry. Dropping that ACK entirely yields unconfirmed without delaying telemetry. Deliver the older frame late and verify that it cannot overwrite the newer reading. Check a delayed reply to attempt 0 after attempt 1 has been sent. Exercise a probe and a checked notification with the same numeric sequence ID and verify that a reply for one cannot complete the other. Verify that a repeated relay command produces a matched protobuf result with one application of the target state, and that a result for a previous command cannot complete the next one. Exercise a 30-second pause during keypad entry followed by a lost first Invite. Verify that approval remains usable, the hub resends the same Invite and duplicates cannot extend a deadline. Verify that even the sole visible candidate must complete key confirmation before enrollment. Compile the proto3 definitions and verify both directions with independent codecs. Check all 12 valid hop/attempt combinations and reject the other 244 byte values. For each attempt, verify that forwarding preserves the nonce and the endpoint-authenticated header. Verify rejection under a different local network ID, check the eight-byte forwarding-tag truncation, and exercise an active pairing-ID collision during enrollment. Verify failure of endpoint authentication when immutable fields change even with a valid group tag. Cover valid forwarding changes, replay after cache expiry, replies bound to expired requests, old enrollments, repeated or lost final confirmation, full queues and restart at each persistence boundary. Verify that only an authoritative, freshly authenticated absence transitions a terminal to pairing lost.

Measure at least 1,000 checked reports each over a direct link and chains of one, two and three repeaters with direct shortcuts unavailable. Include branching paths, an asymmetric return path and a lost first ACK. Record completion rate, transmissions, latency percentiles and awake energy. Retain the proposed 550 ms budget only if at least 99% of nominal checks complete on each profile. Otherwise measure 750 ms and return its energy and delivery tradeoff for review. Measure flash writes at the intended reporting cadence, including sequence reservation, durable acceptance and minute probes, and qualify storage endurance for the deployment lifetime.

The three-radio bench and emulator results include measured percentiles, transmit counts and terminal journal commits. [Validation report](../../validation/secure_radio/README.md)

## Caveats

Initial enrollment requires a local button press, direct radio range, access to the printed case code and approval at the hub. Adding repeaters after enrollment requires no terminal visits. Group rekeying after compromise has a larger operational cost. Membership checks have no availability guarantee in the presence of radio interference or persistent resource exhaustion. The reset-recovery promise depends on retaining the hub recovery record separately from membership data.

### Rejected alternatives

#### Sending the case code by encrypted unicast to the sole visible hub

In this workflow the operator opens the hub first. The terminal scans, observes one ready hub and encrypts the printed code for its advertised public key. The hub displays the decrypted code for comparison before the operator accepts. Encryption protects the code in transit from passive listeners. The recipient holding the corresponding private key can already read the reusable code before anyone compares it.

A scan establishes which advertisements arrived within a finite window. Packet loss and asymmetric radio range can leave only an unintended hub visible even while the intended hub is ready. Direct unicast, a matching MAC, strong signal and a self-signed public key give the terminal no independent evidence that its chosen recipient is the operator's hub. Aborting on two visible hubs is useful for accidental conflicts. It cannot authorize release of the code. Later exposure of a printed code affects future commissioning for that device.

A compare-only UI can preserve confidentiality if the terminal first authenticates the hub key through an independent physical channel, for example an NFC tap transferring a trusted hub-key fingerprint, and verifies possession of the matching private key in the live session. Another option for a terminal with a display is an established numeric-comparison protocol using a fresh session value shown at both ends. For a terminal with only a button, LED and printed label, manual case-code entry at the hub provides the independent input using the available hardware.

#### Native encrypted ESP-NOW unicast

Pairwise unicast protects a direct radio link. It introduces next-hop peer configuration and gives a radio-level delivery indication. This design instead supports endpoint recognition across independently repeated outbound and return paths. [ESP-NOW](https://docs.espressif.com/projects/esp-idf/en/stable/esp32/api-reference/network/esp_now.html)

#### Group-authenticated NACK or automatic unpair on timeout

Every repeater knows the network forwarding key, and ordinary radio loss can suppress a reply. Neither observation establishes that the hub removed a pairing. A pinned hub identity and a signature bound to the live request allow the terminal to act on an explicit rejection.

#### Shared repeaters without enrollment

Consider two neighboring buildings. Each has its own hub, signing identity, forwarding key and enrolled sensors. A powered repeater in the corridor can extend coverage for both buildings on one common Wi-Fi channel. No routing table or clear network ID is needed. The repeater can broadcast one eligible copy without knowing which hub will accept it. Commissioning stays direct, with the case code entered at the intended hub. The hub's receipt is still end-to-end.

The authenticated-hop profile above requires a repeater to hold the forwarding key of every network it serves. An administrator could provision several network credentials into a single repeater, at the cost of managing admission and testing incoming tags against multiple keys. A separate **keyless forwarding profile** can dispense with repeater credentials altogether:

1. The source emits hop zero. Compute the eight-byte network tag over the locally stored network ID and the frame with hop bits cleared. The hub and terminals can verify this tag after any number of honest forwards. Keep end-to-end AEAD, request binding, signed absence, and the 250-byte budget. Allocate a distinct wire discriminator and authentication domain for this profile.
2. A repeater listens on the common channel, validates public frame structure and bounds, and fingerprints the complete opaque packet with the hop bits cleared. The fingerprint includes the network tag, ciphertext and endpoint authenticator. This deduplicates paths without conflating equal sequence IDs used on different networks. Skip commissioning traffic. Delay briefly, increment only the hop bits, broadcast once, and stop at three forwards. Use a single bounded queue, duplicate cache and aggregate transmission limit across all networks.
3. Each hub verifies the network tag under its own key before looking up the pairing or considering an absence reply. Other hubs silently discard the frame. Only the enrolled hub can return a valid positive receipt or a signed rejection bound to the terminal's outstanding check. Resetting one hub's terminal registry has no effect on a keyless repeater.
4. Any nearby sender can consume some forwarding capacity with plausible frames. Cache and transmit ceilings bound each honest repeater's work. They cannot promise availability or enforce per-network quotas against an unauthenticated sender. The mutable hop is a limit observed by cooperative repeaters. A shared radio channel also shares congestion. For hubs on different fixed channels, provide a listening radio on each channel; scanning can miss a sleeping terminal's entire exchange.

This choice trades authenticated repeater admission for plug-in coverage and costs zero additional bytes per frame. Qualify it with two independent hub identities, overlapping device sequence numbers, a shared repeater, isolated membership resets, duplicate paths and a busy channel before recommending a receive-window budget for it.

#### Routed mesh

Learned routes reduce duplicate airtime in larger networks but require route selection and repair. Bounded broadcast forwarding targets short chains of powered repeaters and sleeping terminals.
