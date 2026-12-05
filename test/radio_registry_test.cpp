#include <gtest/gtest.h>

#include <map>
#include <string>

#include "roo_comms/radio/registry.h"
namespace roo_comms {
namespace radio {
namespace {
struct MemoryBlobs : Blobs {
  std::map<std::string, std::vector<uint8_t>> values;
  std::string fail;
  Read read(const char* key, std::vector<uint8_t>& out) override {
    auto it = values.find(key);
    if (it == values.end()) return Read::Missing;
    out = it->second;
    return Read::Ok;
  }
  bool put(const char* key, const void* bytes, size_t size) override {
    if (key == fail) return false;
    const uint8_t* p = static_cast<const uint8_t*>(bytes);
    values[key] = {p, p + size};
    return true;
  }
  void erase(const char* key) override { values.erase(key); }
};
// Verifies transactional replacement, restart recovery, explicit reset, and
// silence on a damaged registry.
TEST(Registry, RebootAndAtomicReplacement) {
  MemoryBlobs blobs;
  Registry r(blobs);
  ASSERT_EQ(r.load(true), Read::Missing);
  ASSERT_TRUE(r.createHub(3));
  Entry e{};
  e.channel = 3;
  e.device[0] = 2;
  e.credentials.network = r.identity().network;
  e.descriptor_size = 2;
  e.descriptor[0] = 0x1a;
  Packet proof, final;
  Commission p{Step::DeviceProof, e.device, {}};
  p.size = 48;
  ASSERT_TRUE(Encode(p, proof));
  p.step = Step::Enroll;
  p.size = 136;
  ASSERT_TRUE(Encode(p, final));
  ASSERT_TRUE(Registry::Cache(e, proof, final, 120001));
  ASSERT_TRUE(r.install(e, false));
  Journal j;
  j.reserved[1] = 256;
  ASSERT_TRUE(r.save(e.credentials.member.id, j));
  Registry boot(blobs);
  ASSERT_EQ(boot.load(true), Read::Ok);
  Packet out;
  EXPECT_TRUE(boot.recover(e.device, proof, 120000, out));
  EXPECT_FALSE(boot.recover(e.device, proof, 120001, out));
  EXPECT_FALSE(boot.recover(e.device, proof, 0, out));
  EXPECT_EQ(out.bytes, final.bytes);
  e.credentials.member.id[0] = 17;
  EXPECT_FALSE(boot.install(e, false));
  blobs.fail = "members1";
  EXPECT_FALSE(boot.install(e, true));
  EXPECT_FALSE(boot.ready());
  blobs.fail.clear();
  ASSERT_EQ(boot.load(true), Read::Ok);
  ASSERT_NE(boot.find(Bytes<8>{}), nullptr);
  ASSERT_TRUE(boot.restore(Bytes<8>{}, j));
  EXPECT_EQ(j.reserved[1], 256u);
  ASSERT_TRUE(boot.install(e, true));
  EXPECT_EQ(boot.find(Bytes<8>{}), nullptr);
  ASSERT_TRUE(boot.reset());
  ASSERT_EQ(boot.load(true), Read::Ok);
  EXPECT_TRUE(boot.entries().empty());
  EXPECT_EQ(boot.identity().seed, r.identity().seed);
  blobs.values.erase("members1");
  EXPECT_EQ(boot.load(true), Read::Error);
  EXPECT_FALSE(boot.ready());
  EXPECT_FALSE(boot.createHub(3));
}
}  // namespace
}  // namespace radio
}  // namespace roo_comms
