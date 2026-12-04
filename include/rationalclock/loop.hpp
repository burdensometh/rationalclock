#pragma once

#include "rationalclock/resampler.hpp"
#include "rationalclock/types.hpp"
#include <cstddef>
#include <cstdint>
#include <vector>

namespace rationalclock {

// Virtual, allocation-light view over the whole-frame interval
// [first_frame, first_frame + frame_count) of an input block, repeated
// `rounds` times. Source samples are never copied up front: read_chunk maps
// every virtual frame back to a real frame of the input, so a filter window
// that straddles a round boundary always sees real samples from both sides
// and can never observe out-of-interval data or synthetic zeros.
class LoopSource {
public:
  LoopSource(const AudioBlock& input, std::uint64_t first_frame,
             std::uint64_t frame_count, std::uint32_t rounds);

  // Reads up to max_frames virtual frames beginning at offset (a frame count
  // relative to the start of the repeated interval) and returns them as an
  // interleaved block. Reading offset == total_frames() yields an empty block.
  AudioBlock read_chunk(std::uint64_t offset, std::uint64_t max_frames) const;

  const AudioBlock& input() const { return *input_; }
  std::uint64_t first_frame() const { return first_; }
  std::uint64_t frame_count() const { return frame_count_; }
  std::uint32_t rounds() const { return rounds_; }
  std::uint32_t channels() const { return input_->channels; }
  std::uint64_t total_frames() const { return total_; }

private:
  const AudioBlock* input_;
  std::uint64_t first_;
  std::uint64_t frame_count_;
  std::uint32_t rounds_;
  std::uint64_t total_;
};

// Serializable cursor of a LoopTranscoder: how many virtual frames have been
// delivered, whether the single flush has begun, and the embedded stream state.
struct LoopState {
  std::uint64_t delivered_frames{0};
  bool flushed{false};
  StreamState stream;
};

// Stateful streaming driver around a Resampler. It feeds the virtual loop
// samples on demand, keeps the timeline rational position untouched across
// round boundaries, and flushes exactly once after the final round. Any
// sharding of process() calls produces the same samples as transcoding the
// fully concatenated interval in one pass.
class LoopTranscoder {
public:
  LoopTranscoder(const LoopSource& source, std::uint32_t channels, Rate rate,
                 KernelSpec kernel = {}, std::uint64_t feed_hint = 256);
  LoopTranscoder(const LoopSource& source, const LoopState& state,
                 std::uint64_t feed_hint = 256);

  // Produces up to max_frames output frames, feeding more loop rounds or
  // starting the single flush only when the resampler stalls.
  AudioBlock process(std::size_t max_frames);

  // Allowed only while every round is still being delivered; the resampler
  // position is preserved by the underlying timeline.
  void change_output_rate(std::uint32_t output_hz);

  // Rejected until the whole repeated interval has been delivered, so a loop
  // can never lose rounds. Idempotent afterwards.
  void begin_flush();

  bool finished() const { return resampler_.finished(); }
  StreamPhase phase() const { return resampler_.phase(); }
  LoopState snapshot() const;

  const LoopSource& source() const { return source_; }
  const Resampler& resampler() const { return resampler_; }
  std::uint64_t delivered_frames() const { return delivered_; }
  const Metrics& metrics() const { return resampler_.metrics(); }

private:
  const LoopSource& source_;
  Resampler resampler_;
  std::uint64_t delivered_{0};
  bool flushed_{false};
  std::uint64_t feed_hint_;

  void feed_chunk();
};

// One-shot loop transcode. push_sizes / pull_sizes cycle through uneven slice
// sizes; empty vectors select built-in defaults. The result is bit-identical
// to materializing the concatenated interval and transcoding it directly.
AudioBlock transcode_loop(const LoopSource& source, Rate rate,
                          KernelSpec kernel = {},
                          const std::vector<std::uint64_t>& push_sizes = {},
                          const std::vector<std::size_t>& pull_sizes = {});

// Text serialization of a loop cursor; the embedded stream uses the v2
// RATIONALCLOCK_STATE format.
std::string encode_loop_state(const LoopState& state);
LoopState decode_loop_state(const std::string& text);

} // namespace rationalclock
