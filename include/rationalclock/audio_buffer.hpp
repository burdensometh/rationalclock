#pragma once

#include "rationalclock/types.hpp"
#include <cstdint>
#include <deque>
#include <vector>

namespace rationalclock {

class AudioBuffer {
public:
  explicit AudioBuffer(std::uint32_t channels);
  explicit AudioBuffer(const BufferState& state);

  void append(const AudioBlock& block);
  float sample(std::int64_t frame, std::uint32_t channel) const;
  // Copies `length` samples starting at `start_frame` for one channel into
  // `out` (contiguous). Frames outside the committed range are written as
  // zero, matching sample() exactly; no data structure is copied otherwise.
  void gather_window(std::int64_t start_frame, std::size_t length,
                     std::uint32_t channel, float* out) const;
  void discard_before(std::int64_t frame);
  std::uint32_t channels() const { return channels_; }
  std::int64_t base_frame() const { return base_frame_; }
  std::int64_t end_frame() const;
  std::uint64_t committed_frames() const { return committed_frames_; }
  std::uint64_t resident_frames() const;
  BufferState snapshot() const;

private:
  std::uint32_t channels_;
  std::int64_t base_frame_{0};
  std::uint64_t committed_frames_{0};
  std::vector<std::deque<float>> planes_;
};

} // namespace rationalclock

