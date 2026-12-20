# Randomized background polling for hub actuators

**Implemented, hardware validation pending · 2026-12-20 · Secure radio v1**

## Objective

Keep the hub's view of idle actuators fresh by spreading background reads
over time. Keep interactive refresh immediate and independent.

## Motivation

A relay can run a fan for hours without changing state. The age on the
touchscreen keeps increasing even when the relay is reachable. Polling all
relays on the minute would concentrate requests, replies and retries into
the same short window. One relay bank needs just one read for all its ports.

## Background

- [Powered terminals](../../../src/roo_comms/radio/terminal_station.cpp)
  check membership every five minutes by default. A probe carries no outputs.
- [`Hub::requestUpdate()`](../../../src/roo_comms/hub/hub.cpp) walks the
  device list immediately. It skips busy endpoints and asks each
  [adapter](../../../src/roo_comms/hub/hub_device.h) to build a read.
  The caller returns without waiting for replies.
- A [v1 read](../../secure_radio_protocol.md#relay-state-ordering) is an
  ordinary Command that changes zero outputs. An authenticated State reports
  the terminal's applied output mask. This gives no independent measurement
  of mechanical contacts.
- [`HubStation`](../../../src/roo_comms/radio/hub_station.cpp) owns one peer
  per enrollment. Its radio [link](../../../src/roo_comms/radio/station.h)
  provides monotonic time and one alarm for the next protocol deadline.

## Requirements

1. Let the application choose an average interval for eligible devices.
   Spread the first reads after startup. Break up repeated coincidences.
2. Keep manual refreshes and writes responsive. Never have background work
   supersede an outstanding command or change an output.
3. Leave sleeping sensors, repeaters and hidden devices alone. Preserve
   membership checks and existing firmware and wire compatibility.
4. Keep current traffic unchanged until the application opts in. Bound
   work after delays and discard scheduled reads for retired enrollments.

## Design Overview

Use one interval setting for the hub. Each actuator draws its own **initial
delay** when attached and fresh **jitter** (a random adjustment to the
interval) after each polling opportunity. A **polling opportunity** is the
time to try one read, even when the attempt must be skipped. This keeps
unrelated devices independent of replies, user activity and catalog changes.

Store the next opportunity on the peer. Include it in the existing alarm so
production and simulated links use the same clock. The station decides
*when* to poll. The hub's adapter decides *what* it can read. Interactive
requests continue through their current path.

### Example with a 60-second interval and 20% jitter

Times are seconds since startup. Each row shows one possible set of draws.

| Device | First read | Next delay | Second opportunity | Third opportunity |
| --- | ---: | ---: | ---: | ---: |
| Fan relay | 7 | 54 | 61 | 129 |
| Heater relay | 29 | 68 | 97 | 150 |
| Pump relay | 51 | 49 | 100 | 162 |

At second 40 the user taps Refresh. The hub immediately requests readings
from all idle devices. The pump remains due at 51. A heater write still
pending at 97 skips that read. The heater gets its next opportunity at 150.
Neither event changes the fan's schedule.

## Design Details

### Timing

Use integer milliseconds. Let **T** be the nominal interval, **P** the
jitter percentage and **J** the integer part of `T × P / 100`. The
settings are hub-wide. Draw independently for every peer and every attempt.

| Event | Delay distribution | Example |
| --- | --- | --- |
| Attach or restore | Uniform from 0 through T − 1 ms | 0–59,999 ms |
| Send, skip or local failure | Uniform from T − J through T + J, inclusive | 48–72 s |

Zero jitter retains the random first delay. The expected repeat delay is T.
A late scheduler, a busy endpoint or a lost reply can extend the time between
fresh readings beyond the upper bound.

Use a pure delay helper with a supplied 32-bit draw for deterministic tests.
In production use the existing [random source](../../../src/roo_comms/internal/spake.cpp).
Map a draw to a range of width W by taking the upper 32 bits of the
64-bit product `draw × W`. This approximates a uniform draw within one
input value per bucket and takes one draw. On random source failure, skip
this opportunity and retry scheduling after T. Use 64-bit arithmetic for
the bounds and [saturating deadlines](../../../src/roo_comms/internal/protocol_time.h).

### Dispatch and lifecycle

A new peer starts with its deadline disabled (`Uptime::Max()`). At attachment,
assign a first deadline only for a supported actuator with polling enabled.
Wait until dispatch to consult the adapter because the hub builds its device
list after the station attaches peers. The link never fires the timer inline.

1. Fold each deadline into the existing peer scan in `deadline()`. An
   inactive station has no alarm.
2. In `onTimer()`, handle admission, retries and command expiry first.
   Select the earliest due peer, breaking ties in peer order. Process at
   most one background opportunity per invocation so other work can run.
3. Schedule that peer's next opportunity from the current link time before
   sending. Discard missed periods. Skip the send while pairing, when the
   endpoint has pending commands, or when drawing the next delay failed.
4. Ask the hub for a fresh read command. A missing adapter or a declined
   read disables polling for this enrollment until reattachment. Reject
   writes even from custom adapters and disable that peer's polling on
   rejection. Accept only zero mask and zero outputs
   for relay/custom commands or an absent `on` for plugs. Retain the codec's
   normal role and field validation.
5. Submit via the existing asynchronous station command path. The link
   recomputes the alarm after dispatch. Other overdue peers stay due.
   Never call the all-device `requestUpdate()` from the timer.

Removing or replacing a peer discards its deadline with the peer. A new
pairing at the same MAC gets a fresh draw. Reset removes terminal deadlines.
A successful restart redraws all initial delays. Key rotation and unrelated
catalog changes preserve the deadlines of surviving peers. No timer retains
a pointer into the hub's movable device vector.

### Interaction and results

An interactive refresh never waits for a scheduled opportunity. The current
pending-command check already skips a device with an in-flight read or write.
A user write can proceed during a background read under the existing
[command ordering rules](../../secure_radio_protocol.md#state-ordering-and-command-acknowledgments).
Neither manual reads nor incoming reports reset the periodic clock. This
avoids synchronizing devices after a manual refresh of the whole installation.

Use the [normal command budget and retries](../../../src/roo_comms/internal/endpoint.cpp).
There is no second retry loop. Forward ordinary State and command completion
events. Applications match their own operations by full `CommandId` and
can see completions for reads they did not initiate. A timeout leaves the
previous reading and its timestamp intact. Only an accepted snapshot
refreshes them. Polling makes no online/offline classification.

### Resource and traffic estimates

Let **N** be the number of attached peers and **A** the number that accept
background reads. For an interval of T milliseconds, expect about
`1000 × A / T` opportunities per second in steady operation. The following
estimates assume direct delivery, no retries, no skips and one State per read.

| Relays | Interval | Reads per minute | Frames per minute | Hub journal updates per day from fresh replies |
| ---: | ---: | ---: | ---: | ---: |
| 1 | 60 s | 1 | 2 | 1,440 |
| 20 | 60 s | 20 | 40 | 28,800 |
| 20 | 300 s | 4 | 8 | 5,760 |

A [relay exchange](../../secure_radio_protocol.md#frame-sizes-and-padding)
uses 48 + 52 bytes without power data, or about 2,000 application bytes per
minute for 20 relays at 60 seconds. Radio headers, forwarding and retries
add traffic. Each new read also advances the terminal's durable command
cursor, even when outputs stay unchanged. These are logical journal updates,
not physical erase counts. The write cost is why polling defaults to off.

One 64-bit uptime costs about 8 bytes per live peer even when disabled,
or 160 bytes for 20 peers, before padding. The options add one duration
and one byte plus alignment per station. There are no additional task
objects, queued callbacks or per-poll heap allocations for scheduling.
The existing deadline and timer scans remain O(N). Choosing a device and
finding its adapter and endpoint cost O(N) per dispatch. In the worst case
all A deadlines coincide, costing O(A × N) across A successive dispatches.
A delayed scheduler can therefore still produce a short burst.

## API

The following fields extend [`HubOptions`](../../../src/roo_comms/hub/hub_events.h).
Existing aggregate initializers keep their meaning.

```cpp
roo_time::Duration poll_interval = {};
uint8_t poll_jitter_percent = 20;
```

Zero interval disables polling and ignores jitter. Otherwise require a whole
number of milliseconds from 2 seconds through 24 hours and jitter from 0
through 50 percent. Reject invalid settings in `HubStation::begin()` before
activating the station. These limits keep the shortest repeat delay at one
second, above the default 550 ms command budget, and cover daily reads
while keeping all draw widths within 32 bits.

A controller opting into a one-minute average uses the existing constructor.

```cpp
roo_comms::HubOptions PollingOptions() {
  roo_comms::HubOptions options;
  options.poll_interval = roo_time::Minutes(1);
  return options;
}

roo_comms::Hub hub(scheduler, events, PollingOptions());

void setup() {
  if (!hub.begin()) return;
  hub.requestUpdate();  // Optional immediate startup read.
}
```

Keep the hub alive while the scheduler runs. No new call is needed in the
loop. Both hub constructors use the same policy.

The station knows the enrollment, but only the hub knows which adapters
the application exposes. A synchronous query on
[`HubEvents`](../../../src/roo_comms/hub/hub_events.h) connects the two.

```cpp
virtual bool makePollCommand(const Address& device, Command& out) const {
  return false;
}
```

[`Hub`](../../../src/roo_comms/hub/hub.h) overrides the query privately,
looks up the device by MAC and delegates to `HubDevice::makeUpdate()`.
It does not forward the query to application events. Direct users of
`HubStation` supply their own override to participate. Return false to
opt out for the enrollment. Build the command without reentering the
station. Existing event handlers retain their defaults. Rebuild consumers
because the options layout and virtual interface change.

[`HubStation::Peer`](../../../src/roo_comms/radio/hub_station.cpp) stores one deadline.

```cpp
roo_time::Uptime next_poll = roo_time::Uptime::Max();
```

## Implementation Plan

Follow the repository's [C++ authoring instructions](../../../.github/instructions/general-cpp-code-authoring-instructions.md).

### 1. Implement and test delay selection

Proposed commit — `Calculate independent initial and recurring poll delays`

Add internal option validation and draw-to-delay helpers beside the protocol
time helpers. Document the integer rounding rules in the header. Check both
endpoints, odd intervals, zero jitter, invalid values and saturating addition
with fixed draws. Keep this commit internal.

### 2. Integrate polling with the hub alarm

Proposed commit — `Schedule optional actuator reads on the hub station alarm`

Land the options, query, adapter delegation, read validation and peer timer
changes together. Extend [hub tests](../../../test/radio_hub_test.cpp) with a
controllable link clock and recorded alarm. Verify that a single enabled
relay produces a read, disabled polling stays silent, and manual refresh
works before the first deadline. Document opt-in usage and write cost in
the [README](../../../README.md). Build the
[relay controller](../../../examples/relay_controller/relay_controller.ino)
with its current defaults.

### 3. Exercise multiple peers and lifecycle changes

Proposed commit — `Cover independent refresh schedules across hub events`

Extend the fixture to install multiple addresses. Drive the recorded alarm
without sleeping. Skip two overdue reads during pairing to produce equal
deadlines. Cover late dispatch, a busy relay alongside an idle one, pairing,
local send failure, timeout, hidden and custom adapters, rejected writes,
replacement at the same MAC, removal, reset and restart.
Assert the destination enrollment and decoded read fields. Verify that a
reply with unchanged outputs advances the observation time and an unanswered
read leaves it unchanged.

## Testing Plan

Run `bazel test //:radio_frame_test` in the normal and ASan configurations
and `bazel build //examples/relay_controller:relay_controller`. Use fixed
draws for exact timing checks and the simulated radio for protocol behavior.
Never require two independent draws to differ.

For hardware validation, run a hub and three powered relays for 30 minutes
at 60 seconds and 20% jitter. Record scheduled deadlines, actual command
starts, retries, State callbacks and journal saves separately. Check the
drawn intervals against the timing table. Trigger manual refresh between
deadlines and disconnect one relay for five minutes. Verify that manual
reads start in the calling turn for idle devices, other peers retain their
deadlines and the disconnected peer's reading stays stale until a new
report arrives.

## Caveats

Random timing gives no minimum separation between devices. The startup
refresh and user-triggered refresh can still generate bursts. An offline
relay consumes its regular opportunities and the standard retry budget.
The 60-second example is an application choice. Measure radio load and
storage writes before enabling it across a large installation.

### Rejected Alternatives

#### Periodically call requestUpdate()

This needs only one application timer, but repeats an all-device burst.
[Independent deadlines](#design-overview) avoid that synchronization.

#### Fixed slots or a random initial delay only

Even slots give predictable spacing for a stable roster. Changing the
roster requires reassignment or unused slots. A random start alone is
simpler but close neighbors can stay close indefinitely. Redrawing
[jitter](#timing) breaks that pattern without moving other devices.

#### One scheduler task per device

A self-rescheduling task expresses the timing naturally. It also introduces
one callback and scheduler entry per device, plus cancellation on removal.
The [existing alarm](#dispatch-and-lifecycle) already covers both real
and injected links and needs only a deadline per peer.
