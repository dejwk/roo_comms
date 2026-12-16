#include <gtest/gtest.h>

#include <algorithm>
#include <cstring>

#include "radio_test_blobs.h"
#include "roo_comms/radio/pairing_store.h"

namespace roo_comms {
namespace radio {

namespace {

using testing::MemoryBlobs;

constexpr StorageSource kLocal = StorageSource::CurrentInstallation;

Pairing Sensor(uint8_t id) {
  Pairing p;
  p.device = {2, 0xab, 0xcd, 0xef, 0, 1};
  p.hub[0] = 4;
  p.channel = 3;
  p.credentials.member.id[0] = id;
  p.credentials.member.root[0] = id + 1;
  Descriptor role;
  role.mutable_sensor()->set_temperature_probe_count(1);
  size_t size = 0;
  EXPECT_EQ(
      roo_pb::Serialize(role, p.descriptor.data(), p.descriptor.size(), size),
      roo_pb::Status::kOk);
  p.descriptor_size = size;
  return p;
}

// Verifies the original v1 bytes and journal survive an upgrade.
TEST(PairingStore, ReopensV1DeviceRecordAndPreservesWireLayout) {
  // Offsets from the original 396-byte catalog record, after the version.
  MemoryBlobs blobs;
  const Pairing p = Sensor(17);
  auto& book = blobs.values["members1"];
  book.resize(397);
  book[0] = 1;
  std::copy(p.device.begin(), p.device.end(), book.begin() + 1);
  book[7] = 4;
  book[13] = 3;
  // The v1 record includes all 64 bytes, even serializer scratch past size.
  std::copy(p.descriptor.begin(), p.descriptor.end(), book.begin() + 15);
  book[79] = p.descriptor_size;
  book[120] = 17;
  book[192] = 1;
  Journal journal;
  journal.root[0] = 18;
  journal.initialized = 1;
  journal.reserved = 512;
  journal.lost = 1;
  auto& record = blobs.values["b02abcdef0001"];
  record.resize(8 + sizeof(Journal));
  record[0] = 17;
  memcpy(record.data() + 8, &journal, sizeof(journal));

  PairingStore store(blobs);
  ASSERT_EQ(store.load(kLocal), Read::Ok);
  ASSERT_NE(store.current(), nullptr);
  EXPECT_EQ(store.current()->credentials.member.id, p.credentials.member.id);
  EXPECT_EQ(store.current()->hub, p.hub);
  EXPECT_EQ(store.journal().root, p.credentials.member.root);
  EXPECT_EQ(store.journal().reserved, 512u);
  EXPECT_EQ(store.journal().lost, 1);

  auto expected = book;
  expected[120] = 19;
  expected[192] = 0;
  ASSERT_TRUE(store.install(Sensor(19)));
  ASSERT_EQ(book.size(), expected.size());
  for (size_t i = 0; i < expected.size(); ++i) {
    EXPECT_EQ(book[i], expected[i]) << "Offset " << i;
  }
  ASSERT_EQ(store.load(kLocal), Read::Ok);
  ASSERT_NE(store.current(), nullptr);
  EXPECT_EQ(store.journal().root[0], 20);
  EXPECT_EQ(store.journal().reserved, 0u);
  EXPECT_EQ(store.journal().lost, 0);
}

// Verifies a failed replacement keeps the old enrollment intact.
TEST(PairingStore, ReplacementPreservesOldCountersUntilCatalogCommit) {
  MemoryBlobs blobs;
  PairingStore store(blobs);
  const Pairing old = Sensor(1);
  const Pairing next = Sensor(2);
  EXPECT_FALSE(store.install(old));
  ASSERT_EQ(store.load(kLocal), Read::Ok);
  EXPECT_EQ(store.current(), nullptr);
  ASSERT_TRUE(store.install(old));
  Journal journal = store.journal();
  journal.reserved = 256;
  ASSERT_TRUE(store.save(old.credentials.member.id, journal));
  EXPECT_EQ(store.journal().reserved, 256u);
  EXPECT_FALSE(store.install(old));
  Pairing foreign = next;
  foreign.device[0] = 4;
  EXPECT_FALSE(store.install(foreign));

  for (const char* key : {"b02abcdef0001", "members1"}) {
    blobs.fail = key;
    EXPECT_FALSE(store.install(next));
    EXPECT_FALSE(store.ready());
    EXPECT_EQ(store.current(), nullptr);
    blobs.fail.clear();
    ASSERT_EQ(store.load(kLocal), Read::Ok);
    ASSERT_NE(store.current(), nullptr);
    EXPECT_EQ(store.current()->credentials.member.id,
              old.credentials.member.id);
    EXPECT_EQ(store.journal().reserved, 256u);
  }

  ASSERT_TRUE(store.install(next));
  EXPECT_FALSE(store.save(old.credentials.member.id, journal));
  EXPECT_EQ(store.journal().reserved, 0u);
  blobs.fail = "b02abcdef0001";
  EXPECT_FALSE(store.save(next.credentials.member.id, store.journal()));
  EXPECT_FALSE(store.ready());
}

// Verifies a failed removal preserves the active journal and a successful
// removal retires both slots without changing the PIN.
TEST(PairingStore, ForgetCommitsBeforeCleanupAndKeepsDevicePin) {
  MemoryBlobs first;
  MemoryBlobs second;
  MemoryBlobs heads;
  WitnessedBlobs blobs(first, second, heads);
  const std::vector<uint8_t> pin{1, 2, 3};
  ASSERT_TRUE(blobs.put("device-pin", pin.data(), pin.size()));
  PairingStore store(blobs);
  EXPECT_FALSE(store.forget());
  ASSERT_EQ(store.load(kLocal), Read::Ok);
  ASSERT_TRUE(store.install(Sensor(1)));
  const Pairing active = Sensor(2);
  ASSERT_TRUE(store.install(active));
  Journal journal = store.journal();
  journal.reserved = 512;
  ASSERT_TRUE(store.save(active.credentials.member.id, journal));

  heads.fail = "members1";
  EXPECT_FALSE(store.forget());
  EXPECT_FALSE(store.ready());
  heads.fail.clear();
  ASSERT_EQ(store.load(kLocal), Read::Ok);
  ASSERT_NE(store.current(), nullptr);
  EXPECT_EQ(store.current()->credentials.member.id,
            active.credentials.member.id);
  EXPECT_EQ(store.journal().reserved, 512u);

  ASSERT_TRUE(store.forget());
  EXPECT_TRUE(store.ready());
  EXPECT_EQ(store.current(), nullptr);
  EXPECT_FALSE(store.save(active.credentials.member.id, journal));
  for (const char* key : {"a02abcdef0001", "b02abcdef0001"}) {
    EXPECT_EQ(heads.values.count(key), 0u);
    EXPECT_EQ(first.values.count(key), 0u);
    EXPECT_EQ(second.values.count(key), 0u);
  }
  std::vector<uint8_t> data;
  ASSERT_EQ(blobs.read("device-pin", data), Read::Ok);
  EXPECT_EQ(data, pin);
  ASSERT_EQ(blobs.read("members1", data), Read::Ok);
  EXPECT_EQ(data, std::vector<uint8_t>{1});
  ASSERT_EQ(store.load(kLocal), Read::Ok);
  EXPECT_EQ(store.current(), nullptr);
  heads.fail = "members1";
  EXPECT_TRUE(store.forget());
}

// Verifies a power loss after catalog commit cannot revive an old pairing.
TEST(PairingStore, StaleJournalCannotReviveForgottenPairing) {
  struct InterruptedCleanup : MemoryBlobs {
    void erase(const char*) override {}
  } blobs;
  PairingStore store(blobs);
  ASSERT_EQ(store.load(kLocal), Read::Ok);
  ASSERT_TRUE(store.install(Sensor(1)));
  ASSERT_TRUE(store.forget());
  ASSERT_EQ(blobs.values.count("a02abcdef0001"), 1u);
  PairingStore boot(blobs);
  ASSERT_EQ(boot.load(kLocal), Read::Ok);
  EXPECT_EQ(boot.current(), nullptr);
  ASSERT_TRUE(boot.install(Sensor(2)));
  EXPECT_EQ(boot.journal().root, Sensor(2).credentials.member.root);
}

// Verifies a damaged or untrusted pairing cannot be used.
TEST(PairingStore, RejectsUntrustedOrInconsistentRecords) {
  MemoryBlobs blobs;
  PairingStore store(blobs);
  blobs.values["members1"] = {1};
  ASSERT_EQ(store.load(kLocal), Read::Ok);
  EXPECT_EQ(store.current(), nullptr);
  ASSERT_TRUE(store.install(Sensor(5)));
  EXPECT_EQ(store.load(StorageSource::RestoredOrUnknown), Read::Error);
  EXPECT_FALSE(store.ready());
  EXPECT_EQ(store.current(), nullptr);

  auto& book = blobs.values["members1"];
  const auto original = book;
  book.insert(book.end(), original.begin() + 1, original.end());
  EXPECT_EQ(store.load(kLocal), Read::Error);
  book = original;
  book[79] = 65;
  EXPECT_EQ(store.load(kLocal), Read::Error);
  book = original;
  auto& journal = blobs.values["a02abcdef0001"];
  journal[0] = 9;
  EXPECT_EQ(store.load(kLocal), Read::Error);
  journal[0] = 5;
  journal[8 + offsetof(Journal, staged)] = 1;
  EXPECT_EQ(store.load(kLocal), Read::Error);
  blobs.values.erase("a02abcdef0001");
  EXPECT_EQ(store.load(kLocal), Read::Error);
  EXPECT_FALSE(store.ready());
  EXPECT_EQ(store.current(), nullptr);
}

}  // namespace
}  // namespace radio
}  // namespace roo_comms
