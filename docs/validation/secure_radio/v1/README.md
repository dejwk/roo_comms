# Secure radio v1 hardware results

On December 15, 2026 the [bench sketch](../../../../test/hardware/radio_bench.ino) ran on three nearby ESP32 boards in ESP-NOW long-range mode on channel 3. The S3 was the hub, the classic ESP32 was the sleeping sensor and the C3 was the paired repeater. The S3 used serial I/O. The display was unused.

The PlatformIO build used pioarduino 55.03.37, Arduino-ESP32 3.3.7, `min_spiffs.csv`, the `esp32dev`, `esp32-s3-devkitc-1` and `seeed_xiao_esp32c3` board definitions and native USB CDC on the S3 and C3. Libraries came from sibling checkouts, including `roo_pb`, `roo_collections`, `roo_prefs` and `roo_transceivers`. Each device enrolled over the air using an ephemeral six-digit test PIN and the earlier 10,000-iteration setting. The follow-up at 100 iterations covered derivation and a local exchange on the C3. The [driver](../../../../test/hardware/run_bench.py) ran the direct profile before commissioning the repeater.

Use a disposable PlatformIO Core environment, package directory and Python virtual environment for this SDK. Its installer can change the active Core and esptool versions even with a separate package directory. The bench uses a test network. Back up the devices first and keep flash images private.

## Delivery within 550 ms

Each 68-byte checked State carried one independent temperature and all four chip readings. The hub returned a 48-byte Recognized. The sensor started a report every 120 ms. Latency runs from starting the publish call through processing the authenticated reply. Percentiles use nearest ranks.

| Path | Recognized | Hub deliveries | Sensor / repeater / hub transmissions | Median | p95 | p99 | Maximum |
| --- | ---: | ---: | ---: | ---: | ---: | ---: | ---: |
| [Direct](direct.csv) | 1000/1000 | 1000 | 1000 / 0 / 1000 | 16 ms | 55 ms | 57 ms | 58 ms |
| [C3 repeater](one-repeater.csv) | 1000/1000 | 1000 | 1000 / 2000 / 1000 | 39 ms | 77 ms | 85 ms | 90 ms |

In the second run both endpoints discarded direct copies using the hop nibble. This exercised the return path through the C3 on the bench. It provides no measurement of the RF range limit.

## Sleep and recovery

The [14-wake run](sleep.csv) used five-second timer sleeps and a 60-second membership interval. Reconstructing the terminal skipped the unused tail of the reservation through 1024. The sensor used IDs 1025–1038, requested checks on wakes 1 and 13, and received both replies. The first row includes earlier journal commits in the same boot. All 13 warm wakes recorded zero journal commits.

Advancing synthetic hub UTC by 91 days triggered a rotation through the repeater. The sensor reached generation 1 and returned to idle. After the hub reset its terminal registry, the repeater remained recognized and the sensor accepted signed absence via the repeater.

## Pairing cost and limits

The ESP32-C3 timed 100 PBKDF2 calls per setting with the [public six-digit fixture](../../../secure_radio_protocol.md#key-derivation-and-confirmation) and a 48-byte output. Each row links to the raw measurements. Timing excludes SPAKE2 point operations, console output and radio exchanges.

| PBKDF2 iterations | Median | p95 | Maximum |
| --- | ---: | ---: | ---: |
| [100, current](derivations-100.csv) | 10.080 ms | 10.080 ms | 10.190 ms |
| [10,000, earlier bench](derivations.csv) | 1009.507 ms | 1009.665 ms | 1009.733 ms |

The earlier measurement used the full bench sketch. The follow-up used its `Derivations()` function in a standalone sketch on the same C3 at 160 MHz with Arduino-ESP32 3.3.7. Every call matched all 48 expected bytes. A separate local check ran both SPAKE2 roles on the C3, verified the reduced password scalar and compared the resulting keys and proofs. Concurrent delivery during approval remains unqualified.

The host suite covers chains up to three repeaters. The physical run did not measure two- or three-repeater paths, the 1,000-sweep discovery matrix, busy-channel behavior, supply current, thermal bias or flash endurance. Button recovery, real meters and relay power interruption still need fixture testing. The delivery run preceded the final fixes to approval input, PIN caching on timer wakes, relay width checks and recovery of unapplied outputs. Host tests cover those changes.
