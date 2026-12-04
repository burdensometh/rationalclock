#pragma once

#include "rationalclock/schedule.hpp"
#include "rationalclock/types.hpp"
#include <cstdint>

namespace rationalclock {

struct Position {
  std::int64_t frame{0};
  std::uint64_t fraction_num{0};
  std::uint64_t fraction_den{1};
  double fraction() const;
};

class Timeline {
public:
  explicit Timeline(Rate rate);
  explicit Timeline(const TimelineState& state);

  Position position() const;
  void advance();
  void switch_output_rate(std::uint32_t output_hz);
  const Rate& rate() const { return rate_; }
  std::uint64_t output_count() const { return output_count_; }
  TimelineState snapshot() const;

private:
  Rate rate_;
  std::uint64_t position_num_{0};
  std::uint64_t position_den_{1};
  std::uint64_t output_count_{0};
  void normalize();
};

std::uint64_t expected_centers(std::uint64_t input_frames, Rate rate);

} // namespace rationalclock

