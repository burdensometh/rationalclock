#pragma once

#include "rationalclock/types.hpp"

#include <cstddef>
#include <vector>

namespace rationalclock {

// Ordered, duplicate-free plan of output-rate generations, keyed by the
// delivered-output ordinal at which each new generation starts.
//
// The container keeps entries sorted by `at_output` and enforces that
// ordinals are unique. It is a pure plan: adding or cancelling an entry
// never touches the timeline position or the active rate, so cancelling a
// not-yet-effective switch cannot move the current position.
class RateSchedule {
public:
  RateSchedule() = default;
  explicit RateSchedule(std::vector<RateScheduleEntry> entries);

  // Validates the entry and inserts it in ordinal order. Throws Error when
  // the rate is invalid or an entry with the same ordinal already exists.
  void add(RateScheduleEntry entry);

  // Replaces the plan with `entries`; validates every entry and requires
  // strictly increasing ordinals after sorting.
  void adopt(std::vector<RateScheduleEntry> entries);

  // Removes the pending entry at `at_output`. Returns true when an entry was
  // removed; never throws and never affects stream state.
  bool cancel(std::uint64_t at_output);
  void clear();

  bool empty() const;
  std::size_t size() const;
  const std::vector<RateScheduleEntry>& entries() const { return entries_; }
  bool contains(std::uint64_t at_output) const;

  // Returns the entry whose boundary is exactly `output_count` (the number
  // of output frames already delivered), or nullptr when no boundary is due
  // at this ordinal.
  const RateScheduleEntry* due_at(std::uint64_t output_count) const;

  // Removes the entry at `at_output`; no-op when absent.
  void erase_at(std::uint64_t at_output);

private:
  std::vector<RateScheduleEntry> entries_;
};

} // namespace rationalclock
