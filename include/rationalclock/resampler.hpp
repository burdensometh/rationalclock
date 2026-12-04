#pragma once

#include "rationalclock/audio_buffer.hpp"
#include "rationalclock/kernel.hpp"
#include "rationalclock/output_ledger.hpp"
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
  const OutputLedger& ledger() const { return ledger_; }

private:
  Timeline timeline_;
  PolyphaseKernel kernel_;
  AudioBuffer buffer_;
  StreamPhase phase_{StreamPhase::Accepting};
  std::uint64_t emitted_frames_{0};
  std::uint64_t rate_generation_{0};
  OutputLedger ledger_;
  Metrics metrics_;

  bool can_emit() const;
  bool frame_uses_real_input(const Position& position) const;
  float convolve(const Position& position, std::uint32_t channel);
  void release_history();
};

} // namespace rationalclock

