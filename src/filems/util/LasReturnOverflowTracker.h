#pragma once

#include <logger_core.hpp>

#include <cstddef>
#include <cstdint>
#include <mutex>
#include <sstream>
#include <unordered_set>

namespace helios {
namespace filems {

/**
 * @brief Thread-safe tracker for pulses whose return counts exceed the LAS
 *  format limit, used to emit a single summary warning per run.
 */
class LasReturnOverflowTracker
{
private:
  struct PulseKey
  {
    std::size_t devIdx;
    int fullwaveIndex;
    std::uint16_t legIndex;

    bool operator==(PulseKey const& other) const noexcept
    {
      return devIdx == other.devIdx && fullwaveIndex == other.fullwaveIndex &&
             legIndex == other.legIndex;
    }
  };

  struct PulseKeyHash
  {
    std::size_t operator()(PulseKey const& k) const noexcept
    {
      std::size_t h = std::hash<std::size_t>{}(k.devIdx);
      h ^= std::hash<int>{}(k.fullwaveIndex) + 0x9e3779b9 + (h << 6) + (h >> 2);
      h ^= std::hash<std::uint16_t>{}(k.legIndex) + 0x9e3779b9 + (h << 6) +
           (h >> 2);
      return h;
    }
  };

  mutable std::mutex mutex;
  std::unordered_set<PulseKey, PulseKeyHash> affectedPulses;
  int maxReturnLimit = 15;

public:
  /**
   * @brief Record a measurement from a pulse whose return number or number of
   *  returns exceeded the LAS format limit.
   * @param devIdx Device/channel index of the pulse
   * @param fullwaveIndex Pulse sequence index
   * @param legIndex Leg index of the pulse
   * @param maxReturn Maximum representable return value for the LAS format
   */
  void record(std::size_t const devIdx,
              int const fullwaveIndex,
              std::uint16_t const legIndex,
              int const maxReturn)
  {
    std::lock_guard<std::mutex> lock(mutex);
    affectedPulses.insert(PulseKey{ devIdx, fullwaveIndex, legIndex });
    maxReturnLimit = maxReturn;
  }

  /**
   * @brief Return the number of distinct affected pulses recorded so far.
   */
  std::size_t affectedPulseCount() const
  {
    std::lock_guard<std::mutex> lock(mutex);
    return affectedPulses.size();
  }

  /**
   * @brief Emit a single warning if any pulses exceeded the LAS return limit,
   *  then clear the recorded state so repeated calls are idempotent.
   */
  void flushAndWarn()
  {
    std::size_t count = 0;
    int limit = 15;
    {
      std::lock_guard<std::mutex> lock(mutex);
      count = affectedPulses.size();
      limit = maxReturnLimit;
      affectedPulses.clear();
    }
    if (count > 0) {
      std::stringstream ss;
      ss << count << (count == 1 ? " pulse" : " pulses")
         << " exceeded the maximum LAS return limit of " << limit
         << ". Return numbers and number of returns above " << limit
         << " were clamped to " << limit
         << ". NPY and XYZ outputs keep the original values.";
      LOG_WARN(ss.str());
    }
  }
};

}
}
