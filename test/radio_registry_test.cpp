#include <gtest/gtest.h>
#include <nvs_flash.h>

#include <string>

#include "radio_test_blobs.h"
#include "roo_comms/radio/registry.h"

namespace roo_comms {
namespace radio {

namespace {

using testing::MemoryBlobs;
// Verifies transactional replacement, restart recovery, explicit reset, and
// silence on a damaged registry.
TEST(Registry, RebootAndAtomicReplacement) {
  MemoryBlobs blobs;
  Registry r(blobs);
  ASSERT_EQ(r.load(StorageSource::CurrentInstallation), Read::Missing);
  ASSERT_TRUE(r.createHub(3));
  Entry e{};
  e.channel = 3;
  e.device[0] = 2;
  e.credentials.network = r.identity().network;
  e.descriptor_size = 2;
  Descriptor role;
  role.mutable_sensor()->set_temperature_probe_count(1);
  size_t encoded;
  ASSERT_EQ(roo_pb::Serialize(role, e.descriptor.data(), 64, encoded),
            roo_pb::Status::kOk);
  e.descriptor_size = encoded;
  Packet proof;
  Packet final;
  Commission p{Step::DeviceProof, e.device, {}};
  p.size = 48;
  ASSERT_TRUE(Encode(p, proof));
  p.step = Step::Enroll;
  p.size = 136;
  ASSERT_TRUE(Encode(p, final));
  ASSERT_TRUE(Registry::Cache(
      e, proof, final,
      roo_time::WallTime::SinceEpoch(roo_time::Millis(120001))));
  ASSERT_TRUE(r.install(e, false));
  Journal j;
  j.initialized = 1;
  j.reserved = 256;
  ASSERT_TRUE(r.save(e.credentials.member.id, j));
  Registry boot(blobs);
  ASSERT_EQ(boot.load(StorageSource::CurrentInstallation), Read::Ok);
  Packet out;
  EXPECT_TRUE(boot.recover(
      e.device, proof, roo_time::WallTime::SinceEpoch(roo_time::Millis(120000)),
      out));
  EXPECT_FALSE(boot.recover(
      e.device, proof, roo_time::WallTime::SinceEpoch(roo_time::Millis(120001)),
      out));
  EXPECT_FALSE(boot.recover(e.device, proof, roo_time::WallTime::Unset(), out));
  EXPECT_EQ(out.bytes, final.bytes);
  e.credentials.member.id[0] = 17;
  EXPECT_FALSE(boot.install(e, false));
  blobs.fail = "members1";
  EXPECT_FALSE(boot.install(e, true));
  EXPECT_FALSE(boot.ready());
  blobs.fail.clear();
  ASSERT_EQ(boot.load(StorageSource::CurrentInstallation), Read::Ok);
  ASSERT_NE(boot.find(Bytes<8>{}), nullptr);
  ASSERT_TRUE(boot.restore(Bytes<8>{}, j));
  EXPECT_EQ(j.reserved, 256u);
  ASSERT_TRUE(boot.install(e, true));
  EXPECT_EQ(boot.find(Bytes<8>{}), nullptr);
  ASSERT_TRUE(boot.reset());
  ASSERT_EQ(boot.load(StorageSource::CurrentInstallation), Read::Ok);
  EXPECT_TRUE(boot.entries().empty());
  EXPECT_EQ(boot.identity().seed, r.identity().seed);
  blobs.values.erase("members1");
  EXPECT_EQ(boot.load(StorageSource::CurrentInstallation), Read::Error);
  EXPECT_FALSE(boot.ready());
  EXPECT_FALSE(boot.createHub(3));
}

// Verifies older valid payloads cannot replace the current registry.
TEST(Registry, WellFormedRollbackFailsClosed) {
  MemoryBlobs first;
  MemoryBlobs second;
  MemoryBlobs heads;
  WitnessedBlobs records(first, second, heads);
  Registry hub(records);
  ASSERT_TRUE(hub.createHub(3));
  auto initial_first = first.values;
  auto initial_second = second.values;
  auto initial_heads = heads.values;
  Entry e{};
  e.channel = 3;
  e.device[0] = 1;
  e.credentials.network = hub.identity().network;
  Descriptor d;
  d.mutable_sensor()->set_temperature_probe_count(1);
  size_t size;
  ASSERT_EQ(roo_pb::Serialize(d, e.descriptor.data(), 64, size),
            roo_pb::Status::kOk);
  e.descriptor_size = size;
  ASSERT_TRUE(hub.install(e, false));
  auto enrolled_first = first.values;
  auto enrolled_second = second.values;
  Journal j;
  j.initialized = 1;
  j.reserved = 256;
  ASSERT_TRUE(hub.save(e.credentials.member.id, j));
  j.reserved = 512;
  ASSERT_TRUE(hub.save(e.credentials.member.id, j));
  auto current_first = first.values;
  auto current_second = second.values;
  first.values = enrolled_first;
  second.values = enrolled_second;
  EXPECT_EQ(hub.load(StorageSource::CurrentInstallation), Read::Error);
  EXPECT_FALSE(hub.ready());
  // Two catalog changes place an older but structurally valid catalog in
  // the same bank selected by the current head.
  first.values = current_first;
  second.values = current_second;
  Registry fresh(records);
  ASSERT_EQ(fresh.load(StorageSource::CurrentInstallation), Read::Ok);
  e.device[0] = 2;
  e.credentials.member.id[0] = 2;
  ASSERT_TRUE(fresh.install(e, false));
  first.values = initial_first;
  second.values = initial_second;
  EXPECT_EQ(hub.load(StorageSource::CurrentInstallation), Read::Error);
  EXPECT_FALSE(hub.ready());
  // A full flash restore also rolls back the heads. Its origin must be
  // supplied independently by the restore tool before enabling any radio.
  heads.values = initial_heads;
  EXPECT_EQ(hub.load(StorageSource::RestoredOrUnknown), Read::Error);
  EXPECT_FALSE(hub.ready());
}

// Verifies a failed head commit preserves the last durable reservation.
TEST(Registry, FailedHeadCommitKeepsPreviousNonceReservation) {
  MemoryBlobs first;
  MemoryBlobs second;
  MemoryBlobs heads;
  WitnessedBlobs records(first, second, heads);
  const uint8_t prior[] = {7}, proposed[] = {9};
  ASSERT_TRUE(records.put("journal", prior, sizeof(prior)));
  heads.fail = "journal";
  EXPECT_FALSE(records.put("journal", proposed, sizeof(proposed)));
  std::vector<uint8_t> v;
  ASSERT_EQ(records.read("journal", v), Read::Ok);
  EXPECT_EQ(v, std::vector<uint8_t>{7});
  heads.fail.clear();
  ASSERT_TRUE(records.put("journal", proposed, sizeof(proposed)));
  ASSERT_EQ(records.read("journal", v), Read::Ok);
  EXPECT_EQ(v, std::vector<uint8_t>{9});
}

// Verifies a new registry instance can reopen committed roo_prefs data.
TEST(Registry, ReopensDurableRooPrefsRecordsOnEmulatedEsp32) {
  ASSERT_EQ(nvs_flash_init(), ESP_OK);
  PreferenceBlobs a("v1-test-a");
  PreferenceBlobs b("v1-test-b");
  PreferenceBlobs h("v1-test-head");
  WitnessedBlobs records(a, b, h);
  Registry hub(records);
  ASSERT_TRUE(hub.createHub(3));
  Registry restarted(records);
  ASSERT_EQ(restarted.load(StorageSource::CurrentInstallation), Read::Ok);
  EXPECT_EQ(restarted.identity().seed, hub.identity().seed);
  std::vector<uint8_t> v;
  ASSERT_EQ(records.read("identity1", v), Read::Ok);
  v.front() ^= 1;
  ASSERT_TRUE(a.put("identity1", v.data(), v.size()));
  EXPECT_EQ(restarted.load(StorageSource::CurrentInstallation), Read::Error);
  EXPECT_FALSE(restarted.ready());
}

}  // namespace
}  // namespace radio
}  // namespace roo_comms
