#include "rationalclock/timeline.hpp"
#include <algorithm>
#include <limits>
#include <numeric>
#include <sstream>
#include <utility>

namespace rationalclock {

void Rate::validate() const {
  if (input_hz == 0 || output_hz == 0) throw Error("sample rates must be positive");
  if (input_hz > 768000 || output_hz > 768000) throw Error("sample rate exceeds 768 kHz safety bound");
}

std::string Rate::text() const {
  return std::to_string(input_hz) + "->" + std::to_string(output_hz);
}

void RateScheduleEntry::validate() const {
  if (output_hz == 0 || output_hz > 768000)
    throw Error("scheduled output rate must be within 1..768000 Hz");
}

RateSchedule::RateSchedule(std::vector<RateScheduleEntry> entries) {
  adopt(std::move(entries));
}

void RateSchedule::add(RateScheduleEntry entry) {
  entry.validate();
  auto it = std::lower_bound(entries_.begin(), entries_.end(), entry.at_output,
                             [](const RateScheduleEntry& e, std::uint64_t ordinal) {
                               return e.at_output < ordinal;
                             });
  if (it != entries_.end() && it->at_output == entry.at_output)
    throw Error("a rate change is already scheduled at output ordinal " +
                std::to_string(entry.at_output));
  entries_.insert(it, entry);
}

void RateSchedule::adopt(std::vector<RateScheduleEntry> entries) {
  for (const auto& e : entries) e.validate();
  std::sort(entries.begin(), entries.end(),
            [](const RateScheduleEntry& a, const RateScheduleEntry& b) {
              return a.at_output < b.at_output;
            });
  for (std::size_t i = 1; i < entries.size(); ++i)
    if (entries[i - 1].at_output == entries[i].at_output)
      throw Error("rate schedule contains duplicate output ordinal");
  entries_ = std::move(entries);
}

bool RateSchedule::cancel(std::uint64_t at_output) {
  auto it = std::find_if(entries_.begin(), entries_.end(),
                         [at_output](const RateScheduleEntry& e) {
                           return e.at_output == at_output;
                         });
  if (it == entries_.end()) return false;
  entries_.erase(it);
  return true;
}

void RateSchedule::clear() { entries_.clear(); }

bool RateSchedule::empty() const { return entries_.empty(); }

std::size_t RateSchedule::size() const { return entries_.size(); }

bool RateSchedule::contains(std::uint64_t at_output) const {
  return std::any_of(entries_.begin(), entries_.end(),
                     [at_output](const RateScheduleEntry& e) {
                       return e.at_output == at_output;
                     });
}

const RateScheduleEntry* RateSchedule::due_at(std::uint64_t output_count) const {
  auto it = std::lower_bound(entries_.begin(), entries_.end(), output_count,
                             [](const RateScheduleEntry& e, std::uint64_t ordinal) {
                               return e.at_output < ordinal;
                             });
  if (it != entries_.end() && it->at_output == output_count) return &*it;
  return nullptr;
}

void RateSchedule::erase_at(std::uint64_t at_output) {
  auto it = std::find_if(entries_.begin(), entries_.end(),
                         [at_output](const RateScheduleEntry& e) {
                           return e.at_output == at_output;
                         });
  if (it != entries_.end()) entries_.erase(it);
}

double Position::fraction() const {
  return static_cast<double>(fraction_num) / static_cast<double>(fraction_den);
}

Timeline::Timeline(Rate rate) : rate_(rate) { rate_.validate(); }

Timeline::Timeline(const TimelineState& state)
    : rate_(state.rate), position_num_(state.position_num),
      position_den_(state.position_den), output_count_(state.output_count) {
  rate_.validate();
  if (position_den_ == 0) throw Error("timeline state has zero denominator");
  normalize();
}

void Timeline::normalize() {
  auto g = std::gcd(position_num_, position_den_);
  if (g > 1) { position_num_ /= g; position_den_ /= g; }
}

Position Timeline::position() const {
  Position p;
  p.frame = static_cast<std::int64_t>(position_num_ / position_den_);
  p.fraction_num = position_num_ % position_den_;
  p.fraction_den = position_den_;
  return p;
}

void Timeline::advance() {
  const auto g = std::gcd<std::uint64_t>(position_den_, rate_.output_hz);
  const auto left_mul = static_cast<std::uint64_t>(rate_.output_hz) / g;
  const auto right_mul = position_den_ / g;
  using Wide = unsigned __int128;
  Wide n = static_cast<Wide>(position_num_) * left_mul +
           static_cast<Wide>(rate_.input_hz) * right_mul;
  Wide d = static_cast<Wide>(position_den_) * left_mul;
  if (n > std::numeric_limits<std::uint64_t>::max() ||
      d > std::numeric_limits<std::uint64_t>::max()) {
    throw Error("timeline position overflow");
  }
  position_num_ = static_cast<std::uint64_t>(n);
  position_den_ = static_cast<std::uint64_t>(d);
  ++output_count_;
  normalize();
}

void Timeline::switch_output_rate(std::uint32_t output_hz) {
  Rate candidate{rate_.input_hz, output_hz};
  candidate.validate();
  rate_ = candidate;
}

TimelineState Timeline::snapshot() const {
  return TimelineState{rate_, position_num_, position_den_, output_count_};
}

std::uint64_t expected_centers(std::uint64_t input_frames, Rate rate) {
  rate.validate();
  using Wide = unsigned __int128;
  Wide n = static_cast<Wide>(input_frames) * rate.output_hz;
  return static_cast<std::uint64_t>((n + rate.input_hz - 1) / rate.input_hz);
}

} // namespace rationalclock

