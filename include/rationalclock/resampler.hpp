#pragma once

#include "rationalclock/audio_buffer.hpp"
#include "rationalclock/kernel.hpp"
#include "rationalclock/timeline.hpp"
#include <cstddef>

namespace rationalclock {

class Resampler {
public:
  Resampler(std::uint32_t channels, Rate rate, KernelSpec kernel = {});
  explicit Resampler(const StreamState& state);

  void push(const AudioBlock& block);
  AudioBlock pull(std::size_t max_frames);
  void change_output_rate(std::uint32_t output_hz);
  void begin_flush();
  bool finished() const { return phase_ == StreamPhase::Finished; }
  StreamPhase phase() const { return phase_; }
  StreamState snapshot() const;
  const Metrics& metrics() const { return metrics_; }
  const Timeline& timeline() const { return timeline_; }
  const PolyphaseKernel& kernel() const { return kernel_; }

private:
  Timeline timeline_;
  PolyphaseKernel kernel_;
  AudioBuffer buffer_;
  StreamPhase phase_{StreamPhase::Accepting};
  std::uint64_t emitted_frames_{0};
  std::uint64_t rate_generation_{0};
  Metrics metrics_;

  bool can_emit() const;
  bool position_emittable(const Position& position) const;
  float convolve(const Position& position, std::uint32_t channel);
  // Batched polyphase fast path. Schedules each output frame's phase and
  // input window exactly once, reusing that schedule across every channel
  // while keeping per-channel sample storage separate. Returns false without
  // mutating any stream state when the runtime selection criteria are not
  // met, so pull() can fall back to the scalar path with the same output
  // count. batch_window_ holds at most taps*channels floats.
  bool pull_fast_path(std::size_t max_frames, std::vector<float>& out);
  void release_history();

  std::vector<float> batch_window_; // taps*channels, lazily allocated
};

} // namespace rationalclock

