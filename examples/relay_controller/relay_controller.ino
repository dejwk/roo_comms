#include <Arduino.h>

#include <cstring>

#include "roo_comms/hub/hub.h"
#include "roo_comms/hub/pairing_input.h"
#include "roo_io/net/mac_address.h"

using namespace roo_comms;
namespace {

roo_scheduler::SchedulingService scheduler;

void CommandLine(char* line);
PairingInput input(CommandLine);

class Events : public HubEvents {
 public:
  void selectionCleared(const Address& mac) override { input.discard(mac); }

  void candidate(const PairingSelection& selection,
                 const Profile& profile) override {
    const Address& mac = selection.device;
    const bool replacement = selection.replacement;
    input.remember(selection);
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
Hub hub(scheduler, events);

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
    hub.cancelPairing();
    return;
  }
  if (strcmp(verb, "reset-members") == 0) {
    Serial.println(hub.reset() ? "Registry reset." : "Storage error.");
    return;
  }
  char* arg = strtok_r(nullptr, " ", &state);
  roo_io::MacAddress mac;
  if (arg == nullptr || strlen(arg) != 17 || !mac.parseFrom(arg)) return;
  Address addr;
  mac.writeTo(addr.data());
  if (strcmp(verb, "pair") == 0 || strcmp(verb, "replace") == 0) {
    char* digits = strtok_r(nullptr, " ", &state);
    const PairingSelection* selection = input.find(addr);
    const bool approved = selection != nullptr && digits != nullptr &&
                          strtok_r(nullptr, " ", &state) == nullptr &&
                          hub.approve(*selection, digits, strlen(digits),
                                      strcmp(verb, "replace") == 0);
    Serial.println(approved ? "Approved." : "Approval rejected.");
    return;
  }
  Profile profile;
  if (!hub.getProfile(addr, profile)) return;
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
  while (Serial.available() > 0) input.push(Serial.read());
}

roo_scheduler::RepetitiveTask console(scheduler, roo_time::Millis(20),
                                      ReadConsole);
}  // namespace
void setup() {
  Serial.begin(115200);
  if (!hub.begin()) {
    Serial.println("Cannot start hub.");
    return;
  }
  console.start();
  Serial.println(
      "Commands: open, cancel, pair MAC PAIRING_KEY, replace MAC PAIRING_KEY, "
      "read MAC, on MAC, off MAC, reset-members");
}

void loop() { scheduler.run(); }
