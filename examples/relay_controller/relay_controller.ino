#include <Arduino.h>
#include <esp_timer.h>

#include <cstring>
#include <memory>

#include "roo_comms/radio/esp_now_link.h"
#include "roo_io/net/mac_address.h"

using namespace roo_comms::radio;
namespace {
EspNowLink radio_link;
PreferenceBlobs primary("roo-v1-hub"), alternate("roo-v1-hub-b"),
    heads("roo-v1-hub-h");
WitnessedBlobs blobs(primary, alternate, heads);
Registry registry(blobs);
class Events : public StationEvents {
 public:
  Selection displayed;
  Address shown{};
  void candidate(const Address& mac, const Profile& profile,
                 const Selection& selection, bool replacement) override {
    displayed = selection;
    shown = mac;
    Serial.printf(
        "%s role %lu%s at %s, flags %u. Verify %u digits, then enter %s MAC "
        "PAIRING_KEY.\n",
        replacement ? "Registered" : "New",
        static_cast<unsigned long>(profile.role),
        profile.supported() ? "" : " (unsupported)",
        roo_io::MacAddress(mac.data()).asString().c_str(),
        unsigned(selection.capabilities), unsigned(selection.pin_profile),
        replacement ? "replace" : "pair");
  }
  void enrolled(const Address& mac) override {
    Serial.printf("Enrolled %s\n",
                  roo_io::MacAddress(mac.data()).asString().c_str());
  }
  void state(const Address& mac, uint32_t, const uint32_t*, const PowerState&,
             const State& msg) override {
    if (msg.has_relay())
      Serial.printf("%s outputs = %lu\n",
                    roo_io::MacAddress(mac.data()).asString().c_str(),
                    static_cast<unsigned long>(msg.relay().outputs()));
    else
      Serial.printf("Reading from %s\n",
                    roo_io::MacAddress(mac.data()).asString().c_str());
  }
} events;
std::unique_ptr<Station> hub;
void command(char* line, uint64_t now) {
  char* state = nullptr;
  char* verb = strtok_r(line, " ", &state);
  if (verb == nullptr) return;
  if (strcmp(verb, "open") == 0) {
    hub->openHub(now);
    Serial.println("Pairing open for two minutes.");
    return;
  }
  if (strcmp(verb, "cancel") == 0) {
    hub->cancel();
    return;
  }
  if (strcmp(verb, "reset-members") == 0) {
    Serial.println(hub->reset() ? "Registry reset." : "Storage error.");
    return;
  }
  char* arg = strtok_r(nullptr, " ", &state);
  roo_io::MacAddress mac;
  if (arg == nullptr || !mac.parseFrom(arg)) return;
  Address addr;
  mac.writeTo(addr.data());
  if (strcmp(verb, "pair") == 0 || strcmp(verb, "replace") == 0) {
    char* digits = strtok_r(nullptr, " ", &state);
    if (digits != nullptr)
      Serial.println(events.shown == addr &&
                             hub->approve(now, addr, events.displayed, digits,
                                          strlen(digits),
                                          strcmp(verb, "replace") == 0)
                         ? "Approved."
                         : "Approval rejected.");
    return;
  }
  Command msg;
  auto* req = msg.mutable_relay();
  req->set_mask(0);
  req->set_outputs(0);
  if (strcmp(verb, "on") == 0 || strcmp(verb, "off") == 0) {
    req->set_mask(1);
    req->set_outputs(strcmp(verb, "on") == 0 ? 1 : 0);
  } else if (strcmp(verb, "read") != 0)
    return;
  Serial.println(hub->command(now, addr, msg) != 0 ? "Request sent."
                                                   : "Cannot send request.");
}
}  // namespace
void setup() {
  Serial.begin(115200);
  if (!radio_link.begin()) return;
  Read loaded = registry.load(true, Registry::Source::CurrentInstallation);
  if (loaded == Read::Missing && registry.createHub(radio_link.first()))
    loaded = Read::Ok;
  if (loaded != Read::Ok) {
    Serial.println("Cannot load hub registry.");
    return;
  }
  hub = std::make_unique<Station>(true, registry, radio_link, events,
                                  radio_link.first(), radio_link.count());
  if (!hub->begin()) {
    hub.reset();
    return;
  }
  Serial.println(
      "Commands: open, cancel, pair MAC PAIRING_KEY, replace MAC PAIRING_KEY, "
      "read MAC, on MAC, off MAC, reset-members");
}
void loop() {
  if (hub == nullptr) {
    delay(10);
    return;
  }
  uint64_t now = esp_timer_get_time() / 1000;
  // This standalone hub has no trusted UTC source. A restart during final
  // enrollment delivery requires opening a new replacement pairing.
  radio_link.service(*hub, now);
  static char line[80];
  static size_t used = 0;
  static bool overflow = false;
  while (Serial.available() > 0) {
    char c = Serial.read();
    if (c == '\r') continue;
    if (c == '\n') {
      line[used] = 0;
      if (!overflow) command(line, now);
      crypto::Wipe(line, sizeof(line));
      used = 0;
      overflow = false;
    } else if (used + 1 < sizeof(line))
      line[used++] = c;
    else
      overflow = true;
  }
  delay(1);
}
