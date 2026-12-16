#pragma once

#include "roo_comms/internal/endpoint.h"
#include "roo_comms/internal/pairing.h"
#include "roo_comms/radio/blobs.h"
#include "roo_time.h"

namespace roo_comms {
namespace radio {

namespace detail {

// V1 stores a pairing followed by a fixed-size recovery receipt. Local
// pairings reserve the same space so either firmware can reopen them.
constexpr char kBook[] = "members1";
constexpr uint8_t kBookVersion = 1;
constexpr size_t kEntrySize = 396;

bool ValidPairing(const Pairing& pairing);

// Select the inactive journal slot and move the root out of the catalog.
Journal PrepareJournal(Pairing& pairing, const Pairing* previous,
                       roo_time::WallTime utc);
bool ReadJournal(Blobs& blobs, const Pairing& pairing, Journal& state);
bool WriteJournal(Blobs& blobs, const Pairing& pairing, const Journal& state);
void EraseJournals(Blobs& blobs, const Address& device);

}  // namespace detail
}  // namespace radio
}  // namespace roo_comms
