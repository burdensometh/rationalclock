#pragma once

#include "rationalclock/types.hpp"
#include <cstdint>
#include <deque>
#include <vector>

namespace rationalclock {

// Frame-metered input buffer.
//
// Frames are the admission unit: every frame is stored for every channel
// together (the planes always have equal length), so partial admission never
// splits a frame across channels. A capacity of 0 means unbounded (the
// historical behaviour). When a positive capacity is configured, append
// calls admit only whole frames that fit and return the number admitted;
// the rejected suffix stays with the caller and can be retried after the
// consumer releases history via discard_before().
class AudioBuffer {
public:
  // `capacity_frames` is the hard resident-frame cap (0 == unbounded).
  // `default_reserved_frames` is a support-window reservation subtracted by
  // the single-argument append() overload; append_reserving() and
  // append_range() allow an explicit per-call reservation.
  explicit AudioBuffer(std::uint32_t channels, std::uint64_t capacity_frames = 0,
                       std::uint64_t default_reserved_frames = 0);
  explicit AudioBuffer(const BufferState& state);

  // Appends as many whole frames of block as the capacity allows.
  // Returns the number of frames actually admitted (0..block.frames).
  std::uint64_t append(const AudioBlock& block);

  // Appends at most `max_frames` whole frames (the prefix of block), still
  // subject to the configured capacity and default support reservation.
  // Returns the number of frames admitted.
  std::uint64_t append(const AudioBlock& block, std::uint64_t max_frames);

  // Appends the whole block while keeping `reserved_frames` additional frames
  // of headroom free for non-releasable kernel support windows.
  std::uint64_t append_reserving(const AudioBlock& block, std::uint64_t reserved_frames);

  // Alias for append() for callers that think of the buffer as a push queue.
  std::uint64_t push(const AudioBlock& block) { return append(block); }

  // Appends at most `max_frames` frames starting at `offset_frame` of block,
  // subject to the frame capacity and an optional support-window reservation.
  // Returns the number of frames admitted.
  std::uint64_t append_range(const AudioBlock& block, std::uint64_t offset_frame,
                             std::uint64_t max_frames,
                             std::uint64_t reserved_frames = 0);

  float sample(std::int64_t frame, std::uint32_t channel) const;
  void discard_before(std::int64_t frame);
  std::uint32_t channels() const { return channels_; }
  std::int64_t base_frame() const { return base_frame_; }
  std::int64_t end_frame() const;
  std::uint64_t committed_frames() const { return committed_frames_; }
  std::uint64_t resident_frames() const;

  // Configured hard frame capacity (0 == unbounded).
  std::uint64_t capacity_frames() const { return capacity_frames_; }
  std::uint64_t capacity() const { return capacity_frames_; }
  void set_capacity_frames(std::uint64_t capacity_frames);
  void set_capacity(std::uint64_t capacity_frames) { set_capacity_frames(capacity_frames); }

  std::uint64_t default_reserved_frames() const { return default_reserved_; }
  void set_default_reserved_frames(std::uint64_t reserved) { default_reserved_ = reserved; }

  // Whole frames that may still be appended right now, optionally after
  // reserving `reserved_frames` pinned support frames.
  std::uint64_t free_frames(std::uint64_t reserved_frames = 0) const;
  std::uint64_t available_frames(std::uint64_t reserved_frames = 0) const {
    return free_frames(reserved_frames);
  }

  BufferState snapshot() const;

private:
  std::uint32_t channels_;
  std::int64_t base_frame_{0};
  std::uint64_t committed_frames_{0};
  std::uint64_t capacity_frames_{0};
  std::uint64_t default_reserved_{0};
  std::vector<std::deque<float>> planes_;
};

} // namespace rationalclock
