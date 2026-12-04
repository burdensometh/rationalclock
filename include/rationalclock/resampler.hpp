#pragma once

#include "rationalclock/audio_buffer.hpp"
#include "rationalclock/kernel.hpp"
#include "rationalclock/timeline.hpp"
#include "rationalclock/types.hpp"
#include <cstddef>
#include <cstdint>

namespace rationalclock {

class Resampler {
public:
  // `input_capacity_frames` bounds the resident input suffix in whole frames
  // (0 = unbounded, the historical behaviour). Admission additionally keeps
  // the non-releasable support windows of the current kernel and of the
  // kernel installed by a pending output-rate switch in reserve.
  Resampler(std::uint32_t channels, Rate rate, KernelSpec kernel = {},
            std::uint64_t input_capacity_frames = 0,
            std::uint64_t explicit_support_reserve = 0);
  explicit Resampler(const StreamState& state);

  // Admits as many whole frames of `block` as the bounded capacity allows.
  // Returns the number of frames admitted this call (always <= block.frames).
  // The rejected suffix is never counted as input and can be retried with
  // push_range()/push() after pull() releases history. Throws on invalid
  // blocks and after flushing begins (the whole block is rejected).
  std::uint64_t push(const AudioBlock& block);

  // Same bounded admission but never admits more than `max_frames` frames
  // (the prefix of block); returns the number admitted.
  std::uint64_t push(const AudioBlock& block, std::uint64_t max_frames);

  // Admits an explicit frame range [offset_frame, offset_frame + frame_count)
  // of `block` through the same bounded policy. Used to retry the rejected
  // suffix of an earlier block. Returns frames actually admitted.
  std::uint64_t push_range(const AudioBlock& block, std::uint64_t offset_frame,
                           std::uint64_t frame_count);

  // Non-throwing admission entry point: like push(), but a full-block rejection
  // (e.g. after flush or zero room) is reported as 0 admitted frames instead
  // of throwing. Malformed blocks still throw.
  std::uint64_t try_push(const AudioBlock& block);

  // Name aliases for the same partial-admission contract.
  std::uint64_t push_admitted(const AudioBlock& block) { return push(block); }
  std::uint64_t push_bounded(const AudioBlock& block) { return try_push(block); }
  std::uint64_t push_partial(const AudioBlock& block) { return try_push(block); }
  std::uint64_t admit_frames(const AudioBlock& block) { return push(block); }

  // Full admission report for the call.
  PushAdmission admit(const AudioBlock& block);

  AudioBlock pull(std::size_t max_frames);
  void change_output_rate(std::uint32_t output_hz);
  void begin_flush();
  bool finished() const { return phase_ == StreamPhase::Finished; }
  StreamPhase phase() const { return phase_; }
  StreamState snapshot() const;
  const Metrics& metrics() const { return metrics_; }
  const Timeline& timeline() const { return timeline_; }
  const PolyphaseKernel& kernel() const { return kernel_; }

  // Frame-metered input capacity configuration (0 == unbounded).
  std::uint64_t input_capacity_frames() const { return buffer_.capacity_frames(); }
  std::uint64_t capacity_frames() const { return buffer_.capacity_frames(); }
  std::uint64_t input_capacity() const { return buffer_.capacity_frames(); }
  std::uint64_t max_input_frames() const { return buffer_.capacity_frames(); }
  void set_input_capacity_frames(std::uint64_t capacity);
  void set_capacity_frames(std::uint64_t capacity) { set_input_capacity_frames(capacity); }
  void set_input_capacity(std::uint64_t capacity) { set_input_capacity_frames(capacity); }
  void set_max_input_frames(std::uint64_t capacity) { set_input_capacity_frames(capacity); }
  void set_bounded_capacity(std::uint64_t capacity) { set_input_capacity_frames(capacity); }

  // Number of resident whole frames currently held by the input buffer.
  std::uint64_t resident_input_frames() const { return buffer_.resident_frames(); }
  std::uint64_t pending_input_frames() const { return buffer_.resident_frames(); }
  std::uint64_t buffered_frames() const { return buffer_.resident_frames(); }

  // Reserved non-releasable support frames: one full tap window for the
  // current kernel plus one for the kernel of the pending rate switch.
  std::uint64_t support_reserve_frames() const;
  void set_support_reserve_frames(std::uint64_t frames) { explicit_reserve_ = frames; }

  // Whole frames that could be admitted right now for a block of the given
  // size under the current capacity and support reservation.
  std::uint64_t admission_room(std::uint64_t block_frames) const;

private:
  Timeline timeline_;
  PolyphaseKernel kernel_;
  AudioBuffer buffer_;
  StreamPhase phase_{StreamPhase::Accepting};
  std::uint64_t emitted_frames_{0};
  std::uint64_t rate_generation_{0};
  std::uint64_t explicit_reserve_{0};
  Metrics metrics_;

  std::uint64_t admit_accepted(const AudioBlock& block, std::uint64_t offset,
                              std::uint64_t count);
  bool can_emit() const;
  float convolve(const Position& position, std::uint32_t channel);
  void release_history();
};

} // namespace rationalclock
