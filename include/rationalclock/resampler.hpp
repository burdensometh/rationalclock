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
  // Queue a rate switch that applies at the next output boundary.
  void change_output_rate(std::uint32_t output_hz);
  // Queue a switch that applies at the boundary once exactly target_emitted
  // outputs have been produced. The target must be strictly in the future and
  // not earlier than any switch already queued.
  void change_output_rate(std::uint32_t output_hz, std::uint64_t target_emitted);
  void begin_flush();
  bool finished() const { return phase_ == StreamPhase::Finished; }
  StreamPhase phase() const { return phase_; }

  // Number of committed input frames the producer is allowed to release:
  // frames [0, release_watermark()) will never be read again by this stream.
  // The boundary is a whole input frame shared by every channel and never
  // moves backwards within a session or jumps forwards across a snapshot.
  std::int64_t release_watermark() const { return release_watermark_; }
  const std::vector<PendingRate>& pending_rates() const { return pending_rates_; }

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
  std::int64_t release_watermark_{0};
  std::vector<PendingRate> pending_rates_;
  Metrics metrics_;

  bool can_emit() const;
  float convolve(const Position& position, std::uint32_t channel);
  std::int64_t compute_watermark() const;
  void refresh_watermark();
  void release_history();
};

} // namespace rationalclock

