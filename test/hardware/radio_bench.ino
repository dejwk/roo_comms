#include <Arduino.h>
#include <esp_sleep.h>
#include <esp_system.h>
#include <esp_timer.h>

#include "roo_comms/internal/spake.h"
#include "roo_comms/radio/esp_now_link.h"
#include "roo_comms/radio/hub_station.h"
#include "roo_comms/radio/repeater_station.h"
#include "roo_comms/radio/sleep.h"

using namespace roo_comms;
using namespace roo_comms::radio;
namespace {

roo_scheduler::SchedulingService scheduler;
bool via = false;
roo_time::WallTime utc = roo_time::WallTime::SinceEpoch(roo_time::Millis(1));
struct BenchLink : EspNowLink {
  using EspNowLink::EspNowLink;
  void onFrame(roo_time::Uptime now, const Received& r) override {
    // Ignore the direct copy at the two endpoints on a forced relay path.
    if (via && r.packet.bytes[1] == 0xc1 && (r.packet.bytes[2] & 15) == 0) {
      return;
    }
    received(now, utc, r.source, r.dest, r.channel, r.packet);
  }

  unsigned transmissions = 0;

  bool last_checked = false;
  bool send(const Address& target, const Packet& p) override {
    bool ok = EspNowLink::send(target, p);
    if (ok && p.bytes[1] == 0xc1) {
      ++transmissions;
      if ((p.bytes[3] & 63) == unsigned(Kind::State)) {
        last_checked = (p.bytes[3] & 64) != 0;
      }
    }
    return ok;
  }
} bench_link(scheduler);
struct Events : HubEvents, DeviceEvents {
  Address pending{};
  PairingSelection selection;
  unsigned delivered = 0;
  void candidate(const PairingSelection& displayed, const Profile&) override {
    selection = displayed;
    pending = displayed.device;
    Serial.println("CANDIDATE");
  }
  void state(const Address&, uint32_t, const Snapshot&) override {
    ++delivered;
  }
  void enrolled(const Address&) override { Serial.println("ENROLLED"); }
} events;
PreferenceBlobs primary("radio-bench");
PreferenceBlobs alternate("radio-bench-b");
PreferenceBlobs heads("radio-bench-h");
WitnessedBlobs storage(primary, alternate, heads);
struct CountingStore : Blobs {
  unsigned saves = 0;
  Read read(const char* key, std::vector<uint8_t>& out) override {
    return storage.read(key, out);
  }
  bool put(const char* key, const void* bytes, size_t size) override {
    bool ok = storage.put(key, bytes, size);
    if (ok && (key[0] == 'a' || key[0] == 'b')) ++saves;
    return ok;
  }
  void erase(const char* key) override { storage.erase(key); }
} counters;
Registry members(counters);
PairingStore store(counters);
// Only the physical bench retains these between deep-sleep boots.
struct Retained {
  SleepSchedule schedule{};
  int64_t sleep_start_us = 0;
  unsigned wakes_left = 0;
};

#ifndef ROO_TESTING
RTC_DATA_ATTR
#endif
Retained memory{};

bool sleep_run = false;
bool sleep_sent = false;
roo_time::Uptime sent_at;

std::unique_ptr<HubStation> controller;
std::unique_ptr<TerminalStation> terminal;
Station* station = nullptr;
Descriptor role;

bool measuring = false;
unsigned remaining = 0;
roo_time::Uptime started_at;
roo_time::Uptime next_at;
char line[64];
unsigned pos = 0;

State Sample() {
  State d;
  auto* s = d.mutable_sensor();
  s->add_probe_temperatures_celsius(20);
  s->set_aht20_temperature_celsius(21);
  s->set_aht20_humidity_percent(50);
  s->set_bmp280_temperature_celsius(22);
  s->set_bmp280_pressure_pa(100000);
  return d;
}

// Isolate the 48-byte PIN derivation from SPAKE2 point arithmetic and radio
// I/O. Use the public six-digit test vector and never the device key.
bool Derivations() {
  Pin pin;
  if (!ParseCode("004271", 6, pin)) return false;
  constexpr Address device{2, 0, 0, 0, 0, 1};
  constexpr Bytes<48> expected = {
      0x53, 0xd9, 0x7e, 0x30, 0x9f, 0xa1, 0x18, 0xb9, 0xb3, 0x00, 0x4b, 0xfc,
      0x1d, 0x4e, 0x2c, 0x74, 0xeb, 0xd7, 0x2f, 0xc6, 0xbf, 0x91, 0x5a, 0xc6,
      0x7a, 0xf8, 0xb5, 0x5e, 0x10, 0x14, 0x2d, 0x98, 0x51, 0xaf, 0x8b, 0x70,
      0xa4, 0x1d, 0x0e, 0x57, 0xe2, 0x43, 0x8e, 0x80, 0xe0, 0x7d, 0xf1, 0x3c,
  };
  for (unsigned i = 0; i < 100; ++i) {
    Bytes<48> output;
    int64_t start = esp_timer_get_time();
    bool ok = detail::DerivePin(pin, device, output);
    int64_t elapsed = esp_timer_get_time() - start;
    if (!ok || output != expected) {
      return false;
    }
    Serial.printf("KDF,%u,%lu\n", i + 1, static_cast<unsigned long>(elapsed));
    delay(1);
  }
  return true;
}

bool RunCommand(char* cmd, roo_time::Uptime now) {
  if (strcmp(cmd, "derive") == 0) return Derivations();
  if (strcmp(cmd, "hub") == 0 || strcmp(cmd, "sensor") == 0 ||
      strcmp(cmd, "repeater") == 0) {
    bool hub = strcmp(cmd, "hub") == 0;
    auto r = hub ? members.load(StorageSource::CurrentInstallation)
                 : store.load(StorageSource::CurrentInstallation);
    if (r != Read::Ok && !(hub && r == Read::Missing && members.createHub(3))) {
      return false;
    }
    role = {};
    if (strcmp(cmd, "repeater") == 0) {
      role.mutable_repeater();
    } else {
      role.mutable_sensor()->set_temperature_probe_count(1);
      role.mutable_sensor()->set_has_aht20(true);
      role.mutable_sensor()->set_has_bmp280(true);
    }
    // Fit two checks into the 14-wake bench run.
    constexpr TerminalOptions kBenchOptions{roo_time::Minutes(1)};
    controller.reset();
    terminal.reset();
    if (hub) {
      controller = std::make_unique<HubStation>(members, bench_link, events);
      station = controller.get();
    } else {
      if (role.has_repeater()) {
        terminal = std::make_unique<RepeaterStation>(store, bench_link, events,
                                                     kBenchOptions);
      } else {
        terminal = std::make_unique<TerminalStation>(store, bench_link, events,
                                                     kBenchOptions);
      }
      station = terminal.get();
    }
    return hub ? controller->begin() : terminal->begin(role);
  }
  if (station == nullptr) return false;
  if (strcmp(cmd, "sleep-run") == 0) {
    if (terminal == nullptr || terminal->endpoint() == nullptr) return false;
    memory.wakes_left = 14;
    sleep_run = true;
    sleep_sent = false;
    return true;
  }
  if (strcmp(cmd, "open") == 0) {
    return controller != nullptr && controller->openPairing();
  }
  if (strncmp(cmd, "join ", 5) == 0) {
    return terminal != nullptr &&
           terminal->openPairing(role, cmd + 5, strlen(cmd + 5));
  }
  if (strncmp(cmd, "approve ", 8) == 0) {
    return controller != nullptr &&
           controller->approve(events.selection, cmd + 8, strlen(cmd + 8),
                               true);
  }
  if (strcmp(cmd, "via") == 0 || strcmp(cmd, "direct") == 0) {
    via = strcmp(cmd, "via") == 0;
    return true;
  }
  if (strcmp(cmd, "stats") == 0) {
    Serial.printf("STATS,%u,%u\n", events.delivered, bench_link.transmissions);
    return true;
  }
  if (strcmp(cmd, "advance") == 0) {
    utc += roo_time::Hours(91 * 24);
    return true;
  }
  if (strcmp(cmd, "generation") == 0) {
    auto* ep = terminal == nullptr ? nullptr : terminal->endpoint();
    if (ep == nullptr) return false;
    Serial.printf("GEN,%lu,%u\n", static_cast<unsigned long>(ep->generation()),
                  unsigned(ep->rotationStatus()));
    return true;
  }
  if (strcmp(cmd, "reset") == 0) {
    return controller != nullptr && controller->reset();
  }
  if (strcmp(cmd, "probe") == 0)
    return terminal != nullptr && terminal->probe();
  if (strcmp(cmd, "state") == 0) {
    auto* ep = terminal == nullptr ? nullptr : terminal->endpoint();
    if (ep == nullptr) return false;
    Serial.printf("STATE,%u\n", unsigned(ep->status()));
    return true;
  }
  if (strncmp(cmd, "run ", 4) == 0 && remaining == 0 && !measuring) {
    remaining = strtoul(cmd + 4, nullptr, 10);
    next_at = now;
    return remaining > 0;
  }
  return false;
}

}  // namespace
void setup() {
  Serial.begin(115200);
  if (!bench_link.begin()) {
    Serial.println("RADIO_ERROR");
    return;
  }
  if (IsTimerWake() && memory.wakes_left > 0) {
    char name[] = "sensor";
    const auto now = bench_link.now();
    if (RunCommand(name, now)) {
      const auto wall = roo_time::SystemClock().now();
      const auto start = roo_time::WallTime::SinceEpoch(
          roo_time::Micros(memory.sleep_start_us));
      if (wall.isSet() && wall >= start) {
        terminal->resumeChecks(wall - start, memory.schedule);
      }
      sleep_run = true;
    }
  } else {
    memory.schedule = {};
    memory.wakes_left = 0;
  }
  Serial.println("READY");
}

void loop() {
  const auto now = bench_link.now();
  while (Serial.available() > 0) {
    char c = Serial.read();
    if (c == '\n') {
      line[pos] = 0;
      Serial.println(RunCommand(line, now) ? "OK" : "ERR");
      memset(line, 0, sizeof(line));
      pos = 0;
    } else if (pos + 1 < sizeof(line) && c != '\r') {
      line[pos++] = c;
    }
  }
  if (station != nullptr) {
    scheduler.executeEligibleTasks();
    auto* ep = terminal == nullptr ? nullptr : terminal->endpoint();
    if (sleep_run && ep != nullptr) {
      if (!sleep_sent) {
        sent_at = now;
        sleep_sent =
            terminal != nullptr &&
            terminal->publishState(
                Sample(), memory.wakes_left == 14 ? Check::Now : Check::IfDue);
        if (!sleep_sent) {
          Serial.println("SLEEP_ERROR");
          sleep_run = false;
        }
      } else if (now - sent_at >= roo_time::Millis(50) &&
                 ep->status() != RadioStatus::Pending) {
        Serial.printf("WAKE,%u,%lu,%u,%u,%u\n", memory.wakes_left,
                      (unsigned long)ep->sleepSchedule(now).cursor,
                      bench_link.last_checked, counters.saves,
                      unsigned(ep->status()));
        if (--memory.wakes_left == 0) {
          sleep_run = false;
          Serial.println("SLEEP_DONE");
        } else {
          memory.schedule = ep->sleepSchedule(now);
          Serial.flush();
          const auto wall = roo_time::SystemClock().now();
          if (!wall.isSet()) {
            Serial.println("SLEEP_ERROR");
            sleep_run = false;
            return;
          }
          memory.sleep_start_us = wall.sinceEpoch().inMicros();
          esp_sleep_enable_timer_wakeup(5000000);
          esp_deep_sleep_start();
        }
      }
    }
    if (measuring && ep != nullptr && ep->status() != RadioStatus::Pending) {
      Serial.printf("ROW,%u,%lu\n", unsigned(ep->status()),
                    static_cast<unsigned long>((now - started_at).inMillis()));
      measuring = false;
      if (remaining == 0) Serial.println("DONE");
    }
    if (remaining != 0 && !measuring && now >= next_at) {
      --remaining;
      started_at = now;
      next_at = now + roo_time::Millis(120);
      measuring =
          terminal != nullptr && terminal->publishState(Sample(), Check::Now);
      if (!measuring) {
        Serial.println("ROW,5,0");
        if (remaining == 0) Serial.println("DONE");
      }
    }
  }
  delay(1);
}
