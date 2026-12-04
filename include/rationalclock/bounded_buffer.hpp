#pragma once

#include "rationalclock/audio_buffer.hpp"
#include <cstdint>

namespace rationalclock {

// Frame-metered bounded input buffer with whole-frame partial admission.
//
// This is the buffer-level building block used by Resampler. The capacity is
// a hard cap on resident frames; `support_reserve_frames` additionally keeps
// headroom for the non-releasable convolution support windows (current kernel
// plus the kernel of a pending switch). Every admission unit is one frame and
// carries all channels together.
class BoundedInputBuffer {
public:
  BoundedInputBuffer(std::uint32_t channels, std::uint64_t capacity_frames,
                     std::uint64_t support_reserve_frames = 0)
      : buffer_(channels, capacity_frames, support_reserve_frames) {}

  explicit BoundedInputBuffer(const BufferState& state) : buffer_(state) {}

  // Admits a prefix of whole frames; returns the number admitted.
  std::uint64_t push(const AudioBlock& block) { return buffer_.append(block); }
  std::uint64_t append(const AudioBlock& block) { return buffer_.append(block); }
  std::uint64_t push_range(const AudioBlock& block, std::uint64_t offset,
                          std::uint64_t frames) {
    return buffer_.append_range(block, offset, frames, buffer_.default_reserved_frames());
  }

  void discard_before(std::int64_t frame) { buffer_.discard_before(frame); }

  std::uint32_t channels() const { return buffer_.channels(); }
  std::uint64_t capacity_frames() const { return buffer_.capacity_frames(); }
  std::uint64_t support_reserve_frames() const { return buffer_.default_reserved_frames(); }
  std::uint64_t resident_frames() const { return buffer_.resident_frames(); }
  std::uint64_t committed_frames() const { return buffer_.committed_frames(); }
  std::int64_t base_frame() const { return buffer_.base_frame(); }
  std::int64_t end_frame() const { return buffer_.end_frame(); }
  std::uint64_t free_frames() const { return buffer_.free_frames(); }
  float sample(std::int64_t frame, std::uint32_t channel) const {
    return buffer_.sample(frame, channel);
  }
  BufferState snapshot() const { return buffer_.snapshot(); }
  AudioBuffer& audio_buffer() { return buffer_; }
  const AudioBuffer& audio_buffer() const { return buffer_; }

private:
  AudioBuffer buffer_;
};

// Alternate naming for the same frame-bounded queue.
using FrameBoundedAudioBuffer = BoundedInputBuffer;

} // namespace rationalclock
