# Secure radio validation

See the [December 15 v1 bench](v1/README.md) for the current wire format. The original measurements below cover the earlier prototype.

## Prototype bench

The physical bench used one ESP32-S3 Makerfabs board as the hub, one ESP32 as a synthetic environmental sensor and one ESP32 as a paired repeater. All three were close together, on channel 3 in ESP-NOW long-range mode. The terminal first enrolled directly. The repeater enrolled later, with its own pairing key. The sensor kept its original pairing. Measurements were taken December 5–6, 2026 with Arduino-ESP32 3.3.7 and the ESP-IDF 5.5 SDK libraries.

## Delivery within the 550 ms receive window

| Physical path | Recognized | Hub delivered | Sender / repeater / hub transmissions | Median | p95 | p99 | Maximum |
| --- | ---: | ---: | ---: | ---: | ---: | ---: | ---: |
| Direct | 1,000 / 1,000 | 1,000 | 1,000 / 0 / 1,000 | 17 ms | 41 ms | 45 ms | 47 ms |
| One paired repeater | 1,000 / 1,000 | 1,000 | 1,000 / 2,000 / 1,000 | 41 ms | 63 ms | 71 ms | 80 ms |

Each observation started with a fresh 75-byte report and ended on receipt of its matching 44-byte authenticated ACK. The sender initiated a report every 120 ms when idle. Percentiles use nearest ranks. Transmissions count successful protocol enqueues. For the one-repeater measurement each endpoint discarded hop-zero enrolled packets before protocol dispatch. Every successful exchange therefore used a real repeated packet in each direction. These measurements establish delivery and timing on the bench. Range in buildings, interference, two- and three-repeater RF paths, awake energy and long-term flash endurance still require physical measurements. No power monitor was connected. [Direct observations](direct.csv) · [One-repeater observations](one-repeater.csv)

## Deep sleep, counters and reset

After the first 1,000 reports the terminal was reconstructed with its NVS records intact. It skipped the unused tail through 1024 and started at 1025. It then entered actual five-second ESP32 timer sleep between reports. Across 14 reporting wakes it used sequences 1025 through 1038. The bench explicitly uses a one-minute check interval to fit two checks in 14 wakes. The application default is now five minutes. Reports 1 and 13 requested membership confirmation and both succeeded. All 13 scheduled wakes logged zero terminal journal commits. The first row’s six commits are cumulative since the original boot, including enrollment and the direct run. This trace counts logical journal commits. It does not instrument physical sector erases. [Wake observations](sleep.csv)

After the hub reset its terminal registry, the repeater checked its own membership first and received a positive receipt. The sensor subsequently checked via that repeater and accepted the original hub's signed absence. No re-enrollment or direct radio shortcut was used.

## Reproducing the bench

Build the UART fixture for one board per role. It uses no display, relay outputs or physical sensor peripherals. The run used UART0 at 115200 baud and an isolated 64 KiB NVS partition. Use a fresh test installation to reproduce the direct baseline. The Python driver opens the hub window, supplies fresh pairing keys to the simulated devices and enters the matching keys over the hub's local UART. Production commissioning requires operator approval. [Firmware fixture](../../../test/hardware/radio_bench.ino) · [Serial driver](../../../test/hardware/run_bench.py)

```sh
python3 test/hardware/run_bench.py HUB_SERIAL SENSOR_SERIAL REPEATER_SERIAL NEW_OUTPUT_DIRECTORY
```

All five application sketches linked with the S3 SDK. The combined three-role fixture used approximately 1.36 MB of flash and 53–54 kB of statically allocated RAM per board. Those figures include the SDK, application and instrumentation. Peak heap and stack were not measured.

## Emulator and reference codecs

`bazel test //...` and `bazel test //... --config=asan` exercise host-built firmware logic with roo_testing. Deterministic topology tests cover 1,000 full-size reports per depth from zero through three repeaters and independently constructed return paths. Separate tests exercise queue limits, packet loss at each commissioning flight, restart after replacement with and without trusted time, exact wire encodings, reordered notifications, known-stale storage, signed absence, and 270 reconstructed sensor wakes. The storage tests reopen real roo_prefs collections using the emulated ESP32 NVS backend. Radio timing and ESP32 deep-sleep reset behavior come from the physical runs above.

The documented protobuf schema and the repository schema were both compiled with Google's reference compiler. The firmware test suite checks the resulting maximum-size environmental fixture in both encoding directions.
