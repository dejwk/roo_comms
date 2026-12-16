#include <Arduino.h>

#include <cstring>
#include <map>

#include "roo_comms/radio/esp_now_link.h"
#include "roo_comms/radio/hub_station.h"
#include "roo_io/net/mac_address.h"

using namespace roo_comms;
using namespace roo_comms::radio;
namespace {
roo_scheduler::SchedulingService scheduler;
EspNowLink radio_link(scheduler);
PreferenceBlobs primary("roo-v1-hub");
PreferenceBlobs alternate("roo-v1-hub-b");
PreferenceBlobs heads("roo-v1-hub-h");
WitnessedBlobs blobs(primary, alternate, heads);
Registry registry(blobs);
class Events : public HubEvents {
 public:
  char line[80]{};
  size_t used = 0;
  bool overflow = false;
  void clearInput() {
    crypto::Wipe(line, sizeof(line));
    used = 0;
    overflow = false;
  }
  std::map<Address, PairingSelection> displayed;

  void selectionCleared(const Address& mac) override {
    displayed.erase(mac);
    // Drop any partially entered PIN for this device.
    if (used == 0) return;
    line[used] = 0;
    char address[18]{};
    roo_io::MacAddress typed;
    if (sscanf(line, "%*s %17s", address) == 1 && typed.parseFrom(address) &&
        typed == roo_io::MacAddress(mac.data())) {
      clearInput();
      overflow = true;
    }
  }

  void candidate(const PairingSelection& selection,
                 const Profile& profile) override {
    const Address& mac = selection.device;
    const bool replacement = selection.replacement;
    displayed[mac] = selection;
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
  void commandFinished(const Address& mac, CommandId id, Outcome result,
                       uint32_t remaining, uint32_t different) override {
    const char* names[] = {"satisfied", "mismatch", "superseded", "unconfirmed",
                           "local error"};
    Serial.printf("%s command %lu/%lu %s, remaining %lu, different %lu\n",
                  roo_io::MacAddress(mac.data()).asString().c_str(),
                  static_cast<unsigned long>(id.generation),
                  static_cast<unsigned long>(id.sequence),
                  names[static_cast<unsigned>(result)],
                  static_cast<unsigned long>(remaining),
                  static_cast<unsigned long>(different));
  }
  void powerStateReceived(const Address& mac, uint32_t, uint32_t,
                          const PowerState& power) override {
    Serial.printf("%s supply %s\n",
                  roo_io::MacAddress(mac.data()).asString().c_str(),
                  !power.present     ? "unknown"
                  : power.on_battery ? "battery"
                                     : "external");
  }
  void state(const Address& mac, uint32_t, const Snapshot& sample) override {
    const State& msg = sample.state;
    if (msg.has_smart_plug()) {
      const auto& plug = msg.smart_plug();
      Serial.printf("Outlet %s", plug.on() ? "on" : "off");
      if (plug.has_power_watts()) Serial.printf(" %.2f W", plug.power_watts());
      if (plug.has_energy_wh()) {
        Serial.printf(" %llu Wh",
                      static_cast<unsigned long long>(plug.energy_wh()));
      }
      Serial.println();
    } else if (msg.has_binary_sensor()) {
      Serial.println(msg.binary_sensor().active() ? "Active" : "Inactive");
    } else if (msg.has_relay()) {
      Serial.printf("%s outputs = %lu\n",
                    roo_io::MacAddress(mac.data()).asString().c_str(),
                    static_cast<unsigned long>(msg.relay().outputs()));
    } else {
      Serial.printf("Reading from %s\n",
                    roo_io::MacAddress(mac.data()).asString().c_str());
    }
  }
} events;
// This standalone hub has no trusted UTC source. A restart during final
// enrollment delivery requires opening a new replacement pairing.
HubStation hub(registry, radio_link, events);

void CommandLine(char* line) {
  char* state = nullptr;
  char* verb = strtok_r(line, " ", &state);
  if (verb == nullptr) return;
  if (strcmp(verb, "open") == 0) {
    Serial.println(hub.openPairing() ? "Pairing open for two minutes."
                                     : "Cannot open pairing.");
    return;
  }
  if (strcmp(verb, "cancel") == 0) {
    hub.cancel();
    return;
  }
  if (strcmp(verb, "reset-members") == 0) {
    Serial.println(hub.reset() ? "Registry reset." : "Storage error.");
    return;
  }
  char* arg = strtok_r(nullptr, " ", &state);
  roo_io::MacAddress mac;
  if (arg == nullptr || !mac.parseFrom(arg)) return;
  Address addr;
  mac.writeTo(addr.data());
  if (strcmp(verb, "pair") == 0 || strcmp(verb, "replace") == 0) {
    char* digits = strtok_r(nullptr, " ", &state);
    const auto it = events.displayed.find(addr);
    const bool approved = it != events.displayed.end() && digits != nullptr &&
                          strtok_r(nullptr, " ", &state) == nullptr &&
                          hub.approve(it->second, digits, strlen(digits),
                                      strcmp(verb, "replace") == 0);
    Serial.println(approved ? "Approved." : "Approval rejected.");
    return;
  }
  const Entry* entry = registry.device(addr);
  Profile profile;
  if (entry == nullptr || !entry->profile(profile)) return;
  bool on = strcmp(verb, "on") == 0;
  bool read = strcmp(verb, "read") == 0;
  if (!read && !on && strcmp(verb, "off") != 0) return;
  Command msg;
  if (profile.descriptor.has_smart_plug()) {
    auto* plug = msg.mutable_smart_plug();
    if (!read) plug->set_on(on);
  } else if (profile.descriptor.has_relay()) {
    msg.mutable_relay()->set_mask(read ? 0 : 1);
    msg.mutable_relay()->set_outputs(on ? 1 : 0);
  } else {
    return;
  }
  Serial.println(hub.command(addr, msg).valid() ? "Request sent."
                                                : "Cannot send request.");
}

void ReadConsole() {
  auto& line = events.line;
  auto& used = events.used;
  auto& overflow = events.overflow;
  while (Serial.available() > 0) {
    char c = Serial.read();
    if (c == '\r') continue;
    if (c == '\n') {
      line[used] = 0;
      if (!overflow) CommandLine(line);
      crypto::Wipe(line, sizeof(line));
      used = 0;
      overflow = false;
    } else if (used + 1 < sizeof(line)) {
      line[used++] = c;
    } else {
      overflow = true;
    }
  }
}

roo_scheduler::RepetitiveTask console(scheduler, roo_time::Millis(20),
                                      ReadConsole);
}  // namespace
void setup() {
  Serial.begin(115200);
  if (!radio_link.begin()) return;
  Read loaded = registry.load(StorageSource::CurrentInstallation);
  if (loaded == Read::Missing && registry.createHub(radio_link.first())) {
    loaded = Read::Ok;
  }
  if (loaded != Read::Ok) {
    Serial.println("Cannot load hub registry.");
    return;
  }
  if (!hub.begin()) return;
  console.start();
  Serial.println(
      "Commands: open, cancel, pair MAC PAIRING_KEY, replace MAC PAIRING_KEY, "
      "read MAC, on MAC, off MAC, reset-members");
}

void loop() { scheduler.run(); }
