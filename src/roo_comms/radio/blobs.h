#pragma once

#include <cstddef>
#include <cstdint>
#include <vector>

#include "roo_prefs.h"

namespace roo_comms {
namespace radio {

/// A raw image carries no evidence that its head records are current.
enum class StorageSource { CurrentInstallation, RestoredOrUnknown };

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

/// Checked, immediately committed blob records in one roo_prefs collection.
class PreferenceBlobs final : public Blobs {
 public:
  /// Opens the private collection identified by @p name.
  explicit PreferenceBlobs(const char* name) : collection_(name) {}

  /// Reads a committed value, distinguishing missing data from errors.
  Read read(const char* key, std::vector<uint8_t>& out) override;

  /// Commits @p size bytes under @p key before returning success.
  bool put(const char* key, const void* data, size_t size) override;

  /// Releases data for an inactive @p key.
  void erase(const char* key) override;

 private:
  roo_prefs::Collection collection_;
};

/// Each authoritative head selects and hashes one of two payload banks.
/// Keep heads on current in-place storage when restoring payload data.
class WitnessedBlobs final : public Blobs {
 public:
  /// Selects committed data in @p first and @p second using @p heads.
  /// All three stores must remain distinct and outlive this adapter.
  WitnessedBlobs(Blobs& first, Blobs& second, Blobs& heads)
      : banks_{&first, &second}, heads_(heads) {}

  /// Reads a committed value, distinguishing missing data from errors.
  Read read(const char* key, std::vector<uint8_t>& out) override;

  /// Commits @p size bytes under @p key before returning success.
  bool put(const char* key, const void* data, size_t size) override;

  /// Releases data for an inactive @p key.
  void erase(const char* key) override;

 private:
  Blobs* banks_[2];
  Blobs& heads_;
};

/// Returns the current installation's default witnessed terminal storage.
/// Use it for exactly one terminal or repeater per board.
Blobs& DefaultDeviceStorage();

}  // namespace radio
}  // namespace roo_comms
