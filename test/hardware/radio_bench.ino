#include <Arduino.h>
#include <esp_sleep.h>
#include <esp_timer.h>

#include "roo_comms/radio/esp_now_link.h"

using namespace roo_comms::radio;
namespace {
EspNowLink radio;
struct BenchLink : Link {
  unsigned transmissions = 0;
  Address address() const override { return radio.address(); }
  bool tune(uint8_t ch) override { return radio.tune(ch); }
  bool send(const Address& target, const Packet& p) override {
    bool ok = radio.send(target, p);
    if (ok && p.bytes[3] == 'C') ++transmissions;
    return ok;
  }
} bench_link;
struct Events : StationEvents {
  Address pending{};
  unsigned delivered = 0;
  void candidate(const Address& mac, const Descriptor&, bool) override {
    pending = mac;
    Serial.println("CANDIDATE");
  }
  void data(const Address&, const Data&) override { ++delivered; }
  void enrolled(const Address&) override { Serial.println("ENROLLED"); }
} events;
PreferenceBlobs primary("radio-bench"), alternate("radio-bench-b"),
    heads("radio-bench-h");
WitnessedBlobs storage(primary, alternate, heads);
Registry members(storage);
std::unique_ptr<Station> station;
Descriptor role;
bool via = false, measuring = false;
unsigned remaining = 0;
uint64_t start_ms = 0, next_ms = 0;
char line[64];
unsigned pos = 0;
Data sample() {
  Data d;
  auto* s = d.mutable_environmental_sensor_readings();
  s->set_generic_temperature_celsius(20);
  s->mutable_aht20()->set_temperature_celsius(21);
  s->mutable_aht20()->set_humidity_percent(50);
  s->mutable_bmp280()->set_temperature_celsius(22);
  s->mutable_bmp280()->set_pressure_pa(100000);
  return d;
}
bool command(char* cmd, uint64_t now) {
  if (!strcmp(cmd, "hub") || !strcmp(cmd, "sensor") ||
      !strcmp(cmd, "repeater")) {
    bool hub = !strcmp(cmd, "hub");
    auto r = members.load(hub);
    if (r != Read::Ok && !(hub && r == Read::Missing && members.createHub(3)))
      return false;
    role = {};
    if (!strcmp(cmd, "repeater"))
      role.mutable_repeater();
    else {
      role.mutable_sensor()->set_has_aht20(true);
      role.mutable_sensor()->set_has_bmp280(true);
    }
    station = std::make_unique<Station>(hub, members, bench_link, events,
                                        radio.first(), radio.count());
    return station->begin();
  }
  if (!station) return false;
  if (!strcmp(cmd, "open")) return station->openHub(now);
  if (!strncmp(cmd, "join ", 5))
    return station->openDevice(now, role, cmd + 5, strlen(cmd + 5));
  if (!strncmp(cmd, "approve ", 8))
    return station->approve(now, events.pending, cmd + 8, strlen(cmd + 8),
                            true);
  if (!strcmp(cmd, "via") || !strcmp(cmd, "direct")) {
    via = !strcmp(cmd, "via");
    return true;
  }
  if (!strcmp(cmd, "stats")) {
    Serial.printf("STATS,%u,%u\n", events.delivered, bench_link.transmissions);
    return true;
  }
  if (!strcmp(cmd, "reset")) return station->reset();
  if (!strcmp(cmd, "probe")) return station->probe(now);
  if (!strcmp(cmd, "state")) {
    auto* ep = station->endpoint(radio.address());
    if (!ep) return false;
    Serial.printf("STATE,%u\n", unsigned(ep->status()));
    return true;
  }
  if (!strncmp(cmd, "run ", 4) && !remaining && !measuring) {
    remaining = strtoul(cmd + 4, nullptr, 10);
    next_ms = now;
    return remaining > 0;
  }
  return false;
}
}  // namespace
void setup() {
  Serial.begin(115200);
  Serial.println(radio.begin() ? "READY" : "RADIO_ERROR");
}
void loop() {
  uint64_t now = esp_timer_get_time() / 1000;
  while (Serial.available()) {
    char c = Serial.read();
    if (c == '\n') {
      line[pos] = 0;
      Serial.println(command(line, now) ? "OK" : "ERR");
      memset(line, 0, sizeof(line));
      pos = 0;
    } else if (pos + 1 < sizeof(line) && c != '\r')
      line[pos++] = c;
  }
  if (station) {
    EspNowLink::Received r;
    for (unsigned i = 0; i < 8 && radio.receive(r); ++i) {
      // Ignore the direct copy at the two endpoints on a forced relay path.
      if (via && r.packet.bytes[3] == 'C' && (r.packet.bytes[5] & 15) == 0)
        continue;
      station->receive(now, 0, r.source, r.dest, r.channel, r.packet);
    }
    station->poll(now);
    auto* ep = station->endpoint(radio.address());
    if (measuring && ep && ep->status() != Status::Pending) {
      Serial.printf("ROW,%u,%lu\n", unsigned(ep->status()),
                    (unsigned long)(now - start_ms));
      measuring = false;
      if (!remaining) Serial.println("DONE");
    }
    if (remaining && !measuring && now >= next_ms) {
      --remaining;
      start_ms = now;
      next_ms = now + 120;
      measuring = station->report(now, sample(), Check::Now);
      if (!measuring) {
        Serial.println("ROW,5,0");
        if (!remaining) Serial.println("DONE");
      }
    }
  }
  delay(1);
}
