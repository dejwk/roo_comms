#pragma once
#include <vector>

#include "endpoint.h"
#include "roo_prefs.h"
namespace roo_comms {
namespace radio {
enum class Read { Ok, Missing, Error };

/// Atomic local blob operations. Each instance owns a private protocol
/// namespace.
class Blobs {
 public:
  virtual ~Blobs() = default;

  /// Distinguishes an absent key from a storage error.
  virtual Read read(const char* key, std::vector<uint8_t>& out) = 0;

  /// Returns true only after durable replacement of the key.
  virtual bool put(const char* key, const void* bytes, size_t size) = 0;

  /// Releases an inactive journal key.
  virtual void erase(const char* key) = 0;
};

/// Hub recovery record, persisted independently from the membership catalog.
struct Identity {
  Network network{};
  Bytes<32> seed{};
  uint8_t channel = 0;
};

/// Active enrollment and exact receipt for recovery of a lost final pairing
/// message.
struct Entry {
  Address device{};
  Address hub{};
  uint8_t channel = 0;
  uint8_t capabilities = 0;
  Bytes<64> descriptor{};
  uint8_t descriptor_size = 0;
  Credentials credentials{};
  uint8_t bank = 0;
  Bytes<32> proof_hash{};
  Bytes<164> final{};
  Bytes<8> expires{};
};

/// Owns the authoritative membership catalog. Serialize all access on one task.
class Registry {
 public:
  /// Binds to a private namespace in @p blobs.
  explicit Registry(Blobs& blobs) : blobs_(blobs) {}

  /// A raw image carries no evidence that its head records are current.
  enum class Source { CurrentInstallation, RestoredOrUnknown };

  /// Loads and checks every active record. Specify the externally known origin
  /// of the head records. A raw restore or unknown origin disables the
  /// registry.
  Read load(bool hub, Source source);

  /// Creates a new installation in empty storage. Requires a legal radio
  /// channel.
  bool createHub(uint8_t channel);

  /// True only when an authoritative catalog was successfully loaded or
  /// committed.
  bool ready() const { return ready_; }

  /// Returns the separately stored hub recovery identity.
  const Identity& identity() const { return identity_; }

  /// Returns the current catalog. Reacquire references after catalog mutations.
  const std::vector<Entry>& entries() const { return entries_; }

  /// Finds the current member by pairing ID.
  const Entry* find(const Bytes<8>& id) const;

  /// Finds the current enrollment at a station MAC.
  const Entry* device(const Address& mac) const;

  /// Atomically installs an approved replacement and a fresh counter journal.
  bool install(Entry entry, bool replace, uint64_t utc = 0);

  /// Retires a pairing. It can subsequently receive signed absence.
  bool remove(const Address& mac);

  /// Atomically retires terminal memberships while keeping enrolled repeaters.
  bool reset();

  /// Loads a member journal, suspending the registry on an inconsistent record.
  bool restore(const Bytes<8>& id, Journal& out);

  /// Commits journal state only while its pairing is still active.
  bool save(const Bytes<8>& id, const Journal& state);

  /// Stores a final enrollment and the verified proof fingerprint with trusted
  /// UTC expiry.
  static bool Cache(Entry& entry, const Packet& proof, const Packet& final,
                    uint64_t expires);

  /// Replays a cached enrollment only for an active member, matching proof and
  /// trustworthy UTC.
  bool recover(const Address& from, const Packet& proof, uint64_t utc,
               Packet& final) const;

 private:
  bool publish(const std::vector<Entry>& entries);
  bool updateJournal(const Entry& e, const Journal& state);
  Blobs& blobs_;
  Identity identity_{};
  std::vector<Entry> entries_;
  bool ready_ = false;
  bool hub_ = false;
};

/// Checked, immediately committed blob records in one roo_prefs collection.
class PreferenceBlobs final : public Blobs {
 public:
  explicit PreferenceBlobs(const char* name) : collection_(name) {}
  Read read(const char* key, std::vector<uint8_t>& out) override;
  bool put(const char* key, const void* data, size_t size) override;
  void erase(const char* key) override;

 private:
  roo_prefs::Collection collection_;
};

/// Each authoritative head selects and hashes one of two payload banks.
/// Keep heads on current in-place storage when restoring payload data.
class WitnessedBlobs final : public Blobs {
 public:
  WitnessedBlobs(Blobs& first, Blobs& second, Blobs& heads)
      : banks_{&first, &second}, heads_(heads) {}
  Read read(const char* key, std::vector<uint8_t>& out) override;
  bool put(const char* key, const void* data, size_t size) override;
  void erase(const char* key) override;

 private:
  Blobs* banks_[2];
  Blobs& heads_;
};
}  // namespace radio
}  // namespace roo_comms
