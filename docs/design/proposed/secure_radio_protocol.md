# Secure radio implementation design

**Proposed implementation for wire version 1 · 2026-12-13**

The [secure radio protocol and architecture](../../secure_radio_protocol.md) defines the device behavior and wire format. This design maps those requirements to the ESP32 implementation, explains the tradeoffs and gives a [commit plan](#implementation-plan) and [validation criteria](#testing-plan).

## Objective

Let a home automation terminal communicate with its hub across up to three repeaters and periodically verify that the hub still recognizes its pairing. A user can enroll a terminal or add a repeater with a button press and approval at the hub.

## Motivation

A greenhouse sensor might wake every five seconds to send a reading, while its owner needs to know within a few minutes when the hub has forgotten it. A useful protocol lets the sensor spend most wakes transmitting briefly, then occasionally listen for an answer it can trust.

## Background

- **Routine monitoring.** A battery-powered greenhouse sensor sends temperature and humidity. Heat from the processor and radio can bias the temperature reading inside a small enclosure. By default, once every five minutes it stays awake after sending so the hub can confirm that the sensor still belongs to the installation.
- **Recovery.** After a normal controller restart the sensor should hear a positive acknowledgment. After an intentional pairing-table reset it needs a distinct answer that tells the user to pair again. A flat repeater battery or a lost radio packet can also cause silence.
- **Coverage and control.** A controller in a house can reach a greenhouse via powered repeaters in a shed and at the greenhouse door. It asks an electrical relay to turn on ventilation and report its output state. The result can return via a different set of repeaters.

ESP-NOW broadcasts reach listening devices on the same radio channel within range. A radio transmit callback describes local transmission or link-layer delivery. Knowledge of a pairing belongs to the hub. [ESP-NOW delivery semantics](https://docs.espressif.com/projects/esp-idf/en/stable/esp32/api-reference/network/esp_now.html)

The [radio library](../../../src/roo_comms/radio) already implements commissioning, authenticated exchanges, durable journals and forwarding. The [bench results](../../validation/secure_radio/README.md) cover direct delivery and one physical repeater. The [frame parser](../../../src/roo_comms/radio/frame.cpp) still accepts variable data lengths and the [schema](../../../proto/comms.proto) uses implicit presence for relay fields. The [endpoint](../../../src/roo_comms/radio/endpoint.cpp) currently allocates sequences per kind, so the hub cannot order a relay result against an unsolicited report. The [examples](../../../examples) take build-time pairing keys, and the [sleeping sensor](../../../examples/sleeping_sensor/sleeping_sensor.ino) starts the radio before preparing its synthetic reading.

## Requirements

- Authenticate the terminal, the hub and their application messages. Keep readings, commands and terminal credentials confidential from repeaters.
- Allow direct communication and paths through one, two or three repeaters in each direction without changing terminal pairings. Bound forwarding and time awake.
- Pair devices within direct radio range. Show the requester’s MAC address, require human approval at the hub, and support cancellation and recovery from a lost confirmation.
- Minimize sensor wake time, radio use and temperature bias from board heating, including when a hub is unreachable.
- Support enrollment and cancellation with one exposed pairing button. Allow the owner to recover a lost pairing key locally over USB-C after disconnecting all power, including batteries. Assume anyone with physical access can read the enclosure label or use the local USB port. Prevent accidental disclosure and keep the key out of remote consoles, logs and radio traffic.
- Distinguish a live hub recognizing the terminal, a live hub reporting that it has forgotten the pairing, and an exchange with no trustworthy answer.
- Keep the hub's view of relay outputs current when command results and unsolicited reports arrive out of order. Resume safely after a power cycle without routine re-enrollment.

## Design Overview

A battery sensor can send a new reading while the hub's reply to the previous one is still in flight. Its application needs to know when to turn the radio off, which reading the hub acknowledged and whether a timeout changes the pairing. The [two-repeater example](../../secure_radio_protocol.md#one-exchange-across-two-repeaters) shows how the exchanges overlap.

Keep radio events on one application task. Separate the state that expires with an exchange from the state that must survive a reboot.

| Responsibility | Implementation | Protocol contract |
| --- | --- | --- |
| Local admission and recovery | The sketch owns the button, indicator, local console and pairing key. [Station](../../../src/roo_comms/radio/station.h) drives discovery and proof exchange after local authorization. | [On-air pairing](../../secure_radio_protocol.md#on-air-pairing) |
| Confidentiality and forwarding | Use the [frame codec](../../../src/roo_comms/radio/frame.cpp) to seal a fixed-size body. A [repeater](../../../src/roo_comms/radio/repeater.h) verifies the group tag and bounds duplicate work without access to the reading. | [Enrolled traffic](../../secure_radio_protocol.md#enrolled-traffic) and [forwarding](../../secure_radio_protocol.md#bounded-multi-hop-forwarding) |
| Independent reports and checks | Each [Endpoint](../../../src/roo_comms/radio/endpoint.h) keeps a pending request and deadline separate from the latest reading. Only an authenticated response can change membership status. | [Membership checks and reset](../../secure_radio_protocol.md#membership-checks-and-reset-behavior) |
| Relay state | Each sender shares one counter across message kinds for a pairing. The hub orders output snapshots separately from command completion. | [Relay state ordering](../../secure_radio_protocol.md#relay-state-ordering) |
| Restart and sleep | The [registry](../../../src/roo_comms/radio/registry.h) and journals protect credentials, replay state and relay targets. Retained memory reduces flash traffic on scheduled wakes. | [Persistence](../../secure_radio_protocol.md#persistent-state-and-deep-sleep) and [application delivery](../../secure_radio_protocol.md#application-delivery-and-sleep) |

## Design Details

### Pairing key generation and storage

Use the [pairing key format and lifecycle](../../secure_radio_protocol.md#pairing-key-generation-and-storage) for both terminals and repeaters. Latch a [local recovery request](../../secure_radio_protocol.md#local-recovery-over-serial) before storage or radio initialization. Track a consumed button press separately from the pairing window so a timeout cannot turn a held press into a new request. On boards with BOOT wired to a USB bridge, accept the documented short press on the trusted local port. Keep the readout path separate from logging and remote consoles. For a held-at-power-on request, use the console's open indication or wait for Enter on UART bridges that only report driver initialization.

A batch can share one firmware image. Resolve the device key according to the wake reason and the result of the storage read.

1. **Scheduled wake.** A routine report uses the enrollment root. Skip the pairing key lookup entirely, even when its RTC cache is empty. If a local action requests pairing during that wake, reuse the four key bytes in retained RTC RAM only after confirming a deep-sleep timer wake and validating the record version, station MAC and checksum. A cache miss defers the NVS read until the key is needed.
2. **Cold boot or requested key missing from cache.** Read one versioned record containing the station MAC and four key bytes from a private `roo_prefs` collection in NVS. A valid record repopulates the RTC cache. Discard retained state on reset causes other than the expected timer wake. On a read error, malformed record or MAC mismatch, report a local fault and block commissioning and key display. Preserve any valid enrollment.
3. **First startup.** Only a confirmed missing record permits generation. Draw four uniformly random bytes with `esp_fill_random()` while a hardware entropy source is active. On ESP32 use the first Wi-Fi startup for this draw, then turn the radio off before local readout. Check the [SPAKE2 scalar](../../secure_radio_protocol.md#pairing-exchange) once and redraw in the negligible zero-scalar case. Commit the entire record synchronously, then cache and expose the key. If the commit fails, discard the candidate and reread NVS before retrying. Never derive a key from the MAC, boot time or a fleet-wide constant. [ESP-IDF random number generation](https://docs.espressif.com/projects/esp-idf/en/stable/esp32/api-reference/system/random.html)

### Candidate lifetime and approval

A device can restart while the operator is entering its key. In [Station](../../../src/roo_comms/radio/station.cpp), separate the pending Discover from the approved exchange. The UI owns the masked input for the selected MAC and exact descriptor. Replace an unapproved request in place when only the device nonce D changes. Bind approval to the current request on the station task and clear the input. Preserve the active transaction until it finishes, times out or the operator cancels it.

When the exchange ends, release its approval slot and retain the finished D on the candidate until a fresh Discover replaces it or the window closes. Ignore repeats of that finished Discover. Keep the committed step 6 recovery record separate. Verify the device proof against the approved transcript before installing credentials. Follow the [candidate transition table](../../secure_radio_protocol.md#failures-retries-and-replacement) for changes of selection and retries.

### Encoding and relay state

Align the schema with the [version 1 protobuf definitions](../../secure_radio_protocol.md#protobuf-bodies). Set the relay fields explicitly, including zero, and pad notifications before sealing. Validate the [length for each kind](../../secure_radio_protocol.md#fixed-body-and-frame-sizes) in the shared parser so endpoints and repeaters agree on admission. Decode the authenticated selection separately from its padding.

For each pairing, route new outbound messages of kinds 1–5 through one allocator in [Endpoint](../../../src/roo_comms/radio/endpoint.cpp). Preserve per-kind keys and request replay cursors. The shared header sequence orders both forms of `RelayResponse` without adding a field or changing frame sizes.

Serialize local output changes, command application and snapshot creation on the station task. Allocate the sequence when capturing the current logical state, before queueing the packet. For a retry, skip the write and generate a fresh snapshot after reconciliation. No historical result needs storage.

On the hub, use a single path to commit a newer relay snapshot from either kind. For a notification, include any changed notification and check cursors in the same journal write. For a result, verify the live request binding first. Complete a matching command even when its snapshot is older than the stored state. Publish only newer snapshots through `StationEvents::data()`.

### ESP32 cryptography and SDK responsibilities

| When | Operations and ESP32 support |
| --- | --- |
| Each report, ACK or command | AES-128-GCM protects a small body. HMAC-SHA-256 covers the complete packet for forwarding. ESP-IDF provides these primitives through Mbed TLS. Hardware AES and SHA acceleration are configurable on ESP32, C3 and S3. Acceleration of an entire GCM or HMAC operation depends on the target, backend and message length. Cache the HKDF-derived traffic key while its pairing is active. |
| Each forwarded attempt | A repeater verifies one HMAC, hashes the immutable bytes for duplicate suppression, and produces one HMAC when forwarding. It uses no terminal root or public-key operation on this path. |
| Key generation and enrollment | P-256 arithmetic and PBKDF2-HMAC-SHA-256 are available through Mbed TLS. Check the [SPAKE2 implementation](../../../src/roo_comms/radio/spake.cpp) against RFC 9382 test vectors. Matter's SPAKE2+ is a different wire protocol. The 10,000-iteration password derivation runs at key generation and enrollment, outside routine reporting. |
| Pairing lost | The hub signs an UnknownPairing reply with Ed25519. The device verifies one for a matching pending check. Espressif distributes an ESP-IDF libsodium port providing signing and verification. Positive membership checks use symmetric authentication. Filter unrelated replies before signature verification and bound verification work per pending check. |

The expected small cost for routine reports is an engineering estimate. Measure incremental firmware size, peak heap and stack, and seal/verify time on the smallest supported terminal. Measure energy from wake through confirmation on the actual radio profile. Record pairing and signed rejection separately so their public-key costs do not distort the periodic-report figure. [ESP-IDF Mbed TLS](https://docs.espressif.com/projects/esp-idf/en/stable/esp32c3/api-reference/protocols/mbedtls.html) · [Espressif libsodium](https://components.espressif.com/components/espressif/libsodium) · [Matter cryptography configuration](https://github.com/project-chip/connectedhomeip/blob/master/config/common/cmake/Kconfig)

**ESP-NOW provides the radio transport.** Native ESP-NOW offers CCMP for unicast when peers share a local master key (LMK). Initial discovery has no such shared key, and native ESP-NOW does not encrypt broadcasts. After pairing, encrypted unicast would protect a known immediate neighbor. This network broadcasts so a terminal can reach any nearby repeater, while only its hub can read a report or authorize a command. The wire profile therefore uses application-layer security on every path. The optional higher-level Espressif ESP-NOW component also offers group security, forwarding and ACKs. Its group credential and transport ACK do not establish which hub accepted a particular terminal's membership check. [ESP-IDF ESP-NOW security](https://docs.espressif.com/projects/esp-idf/en/stable/esp32/api-reference/network/esp_now.html#security) · [Espressif ESP-NOW component](https://docs.espressif.com/projects/esp-now/en/latest/esp32/api-reference/espnow/espnow.html)

### Persistent state and deep sleep

The [persistence rules](../../secure_radio_protocol.md#persistent-state-and-deep-sleep) distinguish reusable settings, a single-use checkpoint and authoritative durable records. On ESP32 use RTC RAM for retained copies and NVS for durable data. ESP32 boot-relative microseconds restart after deep sleep. [ESP-IDF timer](https://docs.espressif.com/projects/esp-idf/en/stable/esp32/api-reference/system/esp_timer.html#obtaining-current-time) Record elapsed sleep separately so the check schedule can resume on the new boot clock.

Replace the per-kind sender reservations in [Journal](../../../src/roo_comms/radio/endpoint.h) with one 32-bit high-water mark per local pairing. Use one working cursor in `Endpoint` and checkpoint it in `SleepSchedule` after the last send of any kind. Bind the checkpoint to the active pairing and the validated journal reservation. On a hard reset, start the working cursor at the durable high-water mark. The next allocation commits a new block before encryption. A missing or invalid journal for an existing pairing must never initialize an empty counter. Follow the [hard-reset rules](../../secure_radio_protocol.md#sequence-reservations-and-hard-resets).

For a sensor sending only notifications at five-second intervals, a full 256-number block lasts 21 minutes 20 seconds. A thousand such reports take four sender reservations from a fresh pairing. With two-bank witnessed records each reservation commits two blobs, one payload and one head. A terminal receiving a positive membership reply needs no extra durable write. The hub's durable incoming replay cursor has a different write load. At one accepted reading every five seconds, the hub makes 17,280 logical receive commits per terminal per day, in addition to its outgoing reservations. The two-bank backend writes two blobs per commit. Size the hub journal for the aggregate rate, wear leveling and garbage collection. A higher-endurance journal such as FRAM, or a transactional database on a gateway, can implement the same persistence interface. Physical sector erases and logical commits are different measurements.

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

Pairing and replay decisions require explicit storage status. A retained preference trusts its cached value and `isSet()` returns false for both absence and read failure. Use checked blob operations in a [`roo_prefs::Transaction`](https://github.com/dejwk/roo_prefs/blob/main/doc/programming_guide.md#transactions) for the pairing key, registry and journals. Distinguish a missing key from an error. The ESP32 NVS backend commits each blob synchronously. Keep coupled fields in one atomic record and confirm the commit before using a reserved counter or applying an actuator target. Store the hub's latest relay sequence and logical output bits together. Restore both before accepting traffic and discard both when replacing the pairing. On the actuator, persist local target changes alongside the latest accepted command sequence so reboot reconciliation uses the current target.

**Pairing key.** The [pairing key record](#pairing-key-generation-and-storage) needs device-specific validation. Its packed RTC copy uses 15 bytes for the version (1), station MAC (6), key (4) and checksum (4). Invalidate it before key replacement or erase. Refill it only from a validated durable record or after a successful commit. Protect retained secrets from dumps and diagnostics.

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

- **Commissioning.** Pass the validated digits to `openDevice()`. On the hub use `openHub()` and `approve()` for the displayed candidate. Refresh the selection when its descriptor changes. Only the operator's approval starts a new exchange. Route cancellation to `cancel()`.
- **Reporting.** Pass the check interval in milliseconds to the station constructor. Use `report()` with `Check::None`, `Check::IfDue` or `Check::Now`, or `probe()` for a standalone check. The per-call receive budget is independent of the interval. Keep servicing the station while a check is pending so fresh readings can still go out.
- **Completion.** Inspect `endpoint(device)->status()` on an active endpoint for `Recognized`, `PairingLost`, `Unconfirmed` or `LocalError`. Use `recognizedAt()` for the last positive check in this boot. A successful local send alone cannot update that time. A `command()` completes with a matching relay result (`RelayCompleted`) or expires with the outcome unknown. For relay outputs, use `StationEvents::data()` to update the display and `status()` to observe command completion independently. A completion can occur without a new display update.
- **Sleep.** Save `Endpoint::sleepSchedule()` after the final transmission. On a trusted timer wake, call `Station::resumeChecks()` once after `begin()` and before sending.

## Implementation Plan

Follow the [C++ authoring guidance](../../../.github/instructions/general-cpp-code-authoring-instructions.md). Each row is one proposed commit. Include its tests and any affected example or usage documentation in the same commit. For behavior already covered, extend the existing tests where coverage is missing.

| Proposed commit | Deliverable and validation |
| --- | --- |
| Enforce fixed lengths and explicit relay fields | Update the schema, codecs and example relay messages together. Add independent wire fixtures for every kind, immutable-header authentication, signed status and bounded parsing. Check equal lengths for read, OFF and ON requests and for both result states. Cover unsolicited state, sparse and full readings, missing relay fields, invalid inner lengths, nonzero padding and wrong frame sizes. |
| Share one sender sequence across kinds | Update the journal, allocator and sleep checkpoint together. Interleave message kinds across a reservation boundary, reboot each endpoint independently, and check that no allocated ID is reused. Test interrupted reservations, missing journals, exhaustion and fresh enrollment. |
| Persist a per-device pairing key | Add the checked NVS record and RTC copy to the device startup path. Exercise first boot, interrupted commits, read errors, cache damage, explicit key replacement and timer wakes with zero pairing key reads using emulated NVS. |
| Add local pairing key recovery | Wire readout into the terminal and repeater examples and document the procedure in the README. Test USB-C power-on with batteries removed in paired, unpaired and lost states, plus the development-board BOOT fallback. Check early release, one readout across a held press and timer wake, UART readiness via Enter, console timeout and immediate startup with the button released. Check that normal boots, USB attachment during operation, sleep wakes, pairing, cancellation, remote consoles and hub logs never emit the key. |
| Handle pairing presses across sleep and cancellation | Update the button handling and hub approval examples. Test short release, a press spanning a scheduled sleep, pairing at two seconds and cancellation on a fresh press. Hold through timeout, wake on release and pair again before the next timer wake. Verify no wake loop. |
| Allow a fresh discovery in the same hub window | Separate pending selection from active approval. Restart the device during entry and verify preservation only for the same MAC and descriptor. Test changed selection, a competing nonce during approval, failure followed by fresh approval, hub cancellation and expiry. Verify one distinct exchange per approval and no automatic replacement. |
| Verify discovery and approval recovery | Exercise discovery with zero, one and two ready hubs, missed advertisements and an unexpected responder. Cover SPAKE2 vectors, leading zeros, both key range endpoints and out-of-range input, MAC substitution, failed confirmation, channel discovery, lost-confirmation retries and reset-safe storage. Exercise a 30-second pause during keypad entry followed by a lost first Invite. Verify that approval remains usable, the hub resends the same Invite and duplicates cannot extend a deadline. Verify that even the sole visible candidate must complete key confirmation before enrollment. |
| Verify membership checks across sleep and reset | Verify five-minute, custom and manual-only schedules across deep sleep. Exercise piggybacked and standalone probes, a lost return packet, reset classes, invalid replies and signing limits. Document sleep outcomes. |
| Verify forwarding through three repeaters | Exercise the repeater example and extend topology tests for chains, loops, diamonds and different return paths. |
| Order relay snapshots across notifications and results | Commit the latest hub snapshot and separate command completion from publication. Interrupt journal commits and actuator transitions. Deliver a matching result after a newer report, then reboot the hub and verify the restored state rejects a delayed older report. Change outputs locally before a retry and verify current state without repeating the write. Check that a late result cannot complete the next command. |
| Cache sensor settings across deep sleep | Update the [sleeping sensor](../../../examples/sleeping_sensor/sleeping_sensor.ino) to use both caches. Raise the roo_prefs minimum in [Bazel](../../../MODULE.bazel) and [PlatformIO](../../../library.json) from 2.0.4 to a release containing [RetainedPref](https://github.com/dejwk/roo_prefs/commit/086d69bcf4c6653461e59b46a892cb567562251c). Verify zero NVS lookups for warm settings and a fresh lookup on first use after cold boot, button wake or failed update. Change the check interval and verify that the validated sequence cursor survives. |
| Minimize sensor radio-on time and self-heating | Update the sleeping sensor example and test sample-before-radio ordering, immediate shutdown after completion, a missing callback and an offline hub. Check the wake sequence with radio and sensor traces. |
| Qualify delivery, power and storage endurance | Run the [physical measurements](#physical-qualification) and [thermal tests](#energy-efficiency-and-temperature-accuracy). Publish results and the exact device and radio configuration alongside the existing bench data. |

## Testing Plan

### Interoperability and fault injection

Use the [host radio tests](../../../test) to compare implementations against the specification and exercise failures at the boundaries between components.

- **Wire compatibility.** Check interoperable byte fixtures for pairing steps and all six enrolled message kinds. Compile the proto3 definitions and verify both directions with independent codecs. Check all 12 valid hop/attempt combinations and reject the other 244 byte values. For each attempt, verify that forwarding preserves the nonce and the endpoint-authenticated header. Verify rejection under a different local network ID, check the eight-byte forwarding-tag truncation, and exercise an active pairing-ID collision during enrollment. Verify failure of endpoint authentication when immutable fields change even with a valid group tag.
- **Overlapping requests.** Withhold the ACK for a checked environmental report and supply a new measurement before its deadline. Verify immediate transmission with a fresh counter and attempt 0. A delayed ACK for the first report completes its pending check only before expiry. Dropping that ACK entirely yields unconfirmed without delaying telemetry. Deliver the older frame late and verify that it cannot overwrite the newer reading. Check a delayed reply to attempt 0 after attempt 1 has been sent. Deliver a probe before an earlier notification and verify independent replay handling. Exercise equal numeric IDs in opposite directions and verify that a reply can complete only the request it authenticates.
- **Recovery.** Cover valid forwarding changes, replay after cache expiry, replies bound to expired requests, old enrollments, repeated or lost final confirmation, full queues and restart at each persistence boundary. Verify that only an authoritative, freshly authenticated absence transitions a terminal to pairing lost. Exercise the [hard-reset example](../../secure_radio_protocol.md#sequence-reservations-and-hard-resets) with intact NVS, then with the active journal missing. Check that the first case skips the reservation tail and the second blocks use of the old credentials.

### Physical qualification

The [three-radio bench](../../validation/secure_radio/README.md) measured delivery times, transmission counts and terminal journal commits with full 75-byte synthetic reports and 44-byte ACKs. Repeat the measurements with padded partial reports. Battery charge and thermal bias require a physical sensor and power instrumentation.

Measure at least 1,000 checked reports each over a direct link and chains of one, two and three repeaters with direct shortcuts unavailable. Include branching paths, an asymmetric return path and a lost first ACK. Record completion rate, transmissions, latency percentiles and awake energy. Retain the proposed 550 ms budget only if at least 99% of nominal checks complete on each profile. Otherwise measure 750 ms and return its energy and delivery tradeoff for review. Measure flash writes at the intended reporting cadence, including sequence reservation, durable acceptance and scheduled probes, and qualify storage endurance for the deployment lifetime.

Compare full-cycle charge with ordinary and retained preferences at the same sample and check cadence. Count interval lookups separately from checked registry and journal reads. Record how much storage work runs with Wi-Fi active. Verify that a warm preference cache cannot bypass checkpoint validation or a durable counter reservation.

## Caveats

Initial enrollment requires a local button press, direct radio range, access to the device’s pairing key and approval at the hub. Adding repeaters after enrollment requires no terminal visits. Group rekeying after compromise has a larger operational cost. Membership checks have no availability guarantee in the presence of radio interference or persistent resource exhaustion. The reset-recovery promise depends on retaining the hub recovery record separately from membership data.

### Rejected Alternatives

#### Padding every enrolled frame to 250 bytes

Uniform 250-byte packets would simplify buffer sizing. The header already reveals the kind, and [fixed sizes by kind](../../secure_radio_protocol.md#fixed-body-and-frame-sizes) hide variation within each kind. Padding a 75-byte notification to 250 adds 175 bytes on every reporting wake. Padding its 44-byte ACK adds another 206 bytes on checked wakes.

| Extra payload airtime | 500 kbps | 250 kbps |
| --- | ---: | ---: |
| One notification transmission | 2.80 ms | 5.60 ms |
| Checked notification and ACK, direct | 6.10 ms | 12.19 ms |
| Checked notification and ACK, three repeaters each way | 24.38 ms | 48.77 ms |

These estimates use the [Long Range PHY rates](https://docs.espressif.com/projects/esp-idf/en/latest/esp32c3/api-guides/wifi-driver/overview.html#lr-throughput) and exclude contention, processing and losses. At one report every five seconds, the extra 175 bytes on each of 17,280 reports cost the sensor 48–97 seconds of transmission per day. At an illustrative 250 mA during transmission that adds 3.36–6.72 mAh per day before receive time and power conversion losses.

#### Printing the pairing key on every startup

Unconditional printing makes recovery convenient but copies a reusable secret into any attached log collector. A sensor waking every five seconds would expose it 17,280 times per day and spend time driving the UART. [Local recovery over Serial](../../secure_radio_protocol.md#local-recovery-over-serial) limits output to an explicit physical action.

#### Sending the pairing key by encrypted unicast to the sole visible hub

In this workflow the operator opens the hub first. The terminal scans, observes one ready hub and encrypts the pairing key for its advertised public key. The hub displays the decrypted key for comparison before the operator accepts. Encryption protects the key in transit from passive listeners. The recipient holding the corresponding private key can already read the reusable key before anyone compares it.

A scan establishes which advertisements arrived within a finite window. Packet loss and asymmetric radio range can leave only an unintended hub visible even while the intended hub is ready. Direct unicast, a matching MAC, strong signal and a self-signed public key give the terminal no independent evidence that its chosen recipient is the operator's hub. Aborting on two visible hubs is useful for accidental conflicts. It cannot authorize release of the pairing key. Later exposure of the pairing key affects future commissioning for that device.

A compare-only UI can preserve confidentiality if the terminal first authenticates the hub key through an independent physical channel, for example an NFC tap transferring a trusted hub-key fingerprint, and verifies possession of the matching private key in the live session. Another option for a terminal with a display is an established numeric-comparison protocol using a fresh session value shown at both ends. For a terminal with a button and LED, [manual entry of the pairing key](../../secure_radio_protocol.md#discovery-and-approval) at the hub provides the independent input using the available hardware.

#### Native encrypted ESP-NOW unicast

Pairwise unicast protects a direct radio link. It introduces next-hop peer configuration and gives a radio-level delivery indication. [Application-layer authentication](../../secure_radio_protocol.md#header-integrity-and-replay-protection) supports endpoint recognition across independently repeated outbound and return paths. [ESP-NOW](https://docs.espressif.com/projects/esp-idf/en/stable/esp32/api-reference/network/esp_now.html)

#### Group-authenticated NACK or automatic unpair on timeout

Every repeater knows the network forwarding key, and ordinary radio loss can suppress a reply. Neither observation establishes that the hub removed a pairing. A [pinned hub identity](../../secure_radio_protocol.md#membership-checks-and-reset-behavior) and a signature bound to the live request allow the terminal to act on an explicit rejection.

#### Shared repeaters without enrollment

Consider two neighboring buildings. Each has its own hub, signing identity, forwarding key and enrolled sensors. A powered repeater in the corridor can extend coverage for both buildings on one common Wi-Fi channel. No routing table or clear network ID is needed. The repeater can broadcast one eligible copy without knowing which hub will accept it. Commissioning stays direct, with the pairing key entered at the intended hub. The hub's receipt is still end-to-end.

The [authenticated forwarding profile](../../secure_radio_protocol.md#bounded-multi-hop-forwarding) requires a repeater to hold the forwarding key of every network it serves. An administrator could provision several network credentials into a single repeater, at the cost of managing admission and testing incoming tags against multiple keys. A separate **keyless forwarding profile** would work without repeater credentials.

1. The source emits hop zero. Compute the eight-byte network tag over the locally stored network ID and the frame with hop bits cleared. The hub and terminals can verify this tag after any number of honest forwards. Keep end-to-end AEAD, request binding, signed absence, and the 250-byte budget. Allocate a distinct wire discriminator and authentication domain for this profile.
2. A repeater listens on the common channel, validates public frame structure and bounds, and fingerprints the complete opaque packet with the hop bits cleared. The fingerprint includes the network tag, ciphertext and endpoint authenticator. This deduplicates paths without conflating equal sequence IDs used on different networks. Skip commissioning traffic. Delay briefly, increment only the hop bits, broadcast once, and stop at three forwards. Use a single bounded queue, duplicate cache and aggregate transmission limit across all networks.
3. Each hub verifies the network tag under its own key before looking up the pairing or considering an absence reply. Other hubs silently discard the frame. Only the enrolled hub can return a valid positive receipt or a signed rejection bound to the terminal's outstanding check. Resetting one hub's terminal registry has no effect on a keyless repeater.
4. Any nearby sender can consume some forwarding capacity with plausible frames. Cache and transmit ceilings bound each honest repeater's work. They cannot promise availability or enforce per-network quotas against an unauthenticated sender. The mutable hop is a limit observed by cooperative repeaters. A shared radio channel also shares congestion. For hubs on different fixed channels, provide a listening radio on each channel. Scanning can miss a sleeping terminal's entire exchange.

This choice trades authenticated repeater admission for plug-in coverage and costs zero additional bytes per frame. Qualify it with two independent hub identities, overlapping device sequence numbers, a shared repeater, isolated membership resets, duplicate paths and a busy channel before recommending a receive-window budget for it.

#### Routed mesh

Learned routes reduce duplicate airtime in larger networks but require route selection and repair. [Bounded broadcast forwarding](../../secure_radio_protocol.md#bounded-multi-hop-forwarding) targets short chains of powered repeaters and sleeping terminals.
