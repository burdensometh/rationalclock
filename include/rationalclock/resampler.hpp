#pragma once

#include "rationalclock/types.hpp"
#include "rationalclock/kernel.hpp"
#include "rationalclock/timeline.hpp"
#include "rationalclock/audio_buffer.hpp"
#include <cstddef>
#include <memory>
#include <vector>

namespace rationalclock {

// One immutable kernel generation: a validated quality spec plus the exact Rate
// whose anti-alias factor shaped its cutoff. Both endpoints of a transition
// evaluate the shared timeline position and the shared channel buffer.
struct KernelGeneration {
  std::uint64_t id{0};
  KernelSpec spec;
  Rate rate;
  PolyphaseKernel kernel;

  KernelGeneration(std::uint64_t id_, KernelSpec spec_, Rate rate_)
      : id(id_), spec(std::move(spec_)), rate(rate_), kernel(spec, rate) {}
};

class Resampler {
public:
  Resampler(std::uint32_t channels, Rate rate, KernelSpec kernel = {},
            std::uint64_t history_reserve_frames = kDefaultHistoryReserveFrames);
  explicit Resampler(const StreamState& state);

  void push(const AudioBlock& block);
  AudioBlock pull(std::size_t max_frames);
  void change_output_rate(std::uint32_t output_hz);

  // Bounded kernel-generation transition (runtime quality-tier switch).
  // The switch takes effect at the next published output frame: for the next
  // transition_frames emitted frames the legacy and target generations are
  // evaluated at the identical position/history and linearly blended, with
  // the target weight equal to already-published transition frames / length.
  // The ramp is counted in output frames, so pull chunk sizes, snapshots and
  // restore never restart or stretch it.
  void change_kernel(const KernelSpec& next,
                     std::uint64_t transition_frames = kDefaultKernelTransitionFrames);
  void switch_kernel(const KernelSpec& next,
                     std::uint64_t transition_frames = kDefaultKernelTransitionFrames);
  void change_quality(const KernelSpec& tier,
                      std::uint64_t transition_frames = kDefaultKernelTransitionFrames);
  void change_quality(QualityTier tier,
                      std::uint64_t transition_frames = kDefaultKernelTransitionFrames);
  void switch_quality(QualityTier tier,
                      std::uint64_t transition_frames = kDefaultKernelTransitionFrames);
  // Further conventional aliases for the same bounded transition entry point.
  void set_kernel(const KernelSpec& next,
                  std::uint64_t transition_frames = kDefaultKernelTransitionFrames) {
    change_kernel(next, transition_frames);
  }
  void set_quality(QualityTier tier,
                   std::uint64_t transition_frames = kDefaultKernelTransitionFrames) {
    change_quality(tier, transition_frames);
  }

  // Atomic quality + output-rate reconfiguration at one generation boundary.
  // The legacy generation keeps its own rate/cutoff; the new generation is
  // built with the requested output rate, so simultaneous switches interpret
  // cutoff per generation.
  void reconfigure(const KernelSpec& next_spec, std::uint32_t output_hz,
                   std::uint64_t transition_frames = kDefaultKernelTransitionFrames);

  void begin_flush();
  bool finished() const { return phase_ == StreamPhase::Finished; }
  StreamPhase phase() const { return phase_; }
  StreamState snapshot() const;
  const Metrics& metrics() const { return metrics_; }
  const Timeline& timeline() const { return timeline_; }
  // The current (target) generation's kernel; keeps the historical accessor.
  const PolyphaseKernel& kernel() const { return current_->kernel; }
  const KernelSpec& kernel_spec() const { return current_->spec; }

  // Transition introspection (also mirrored in StreamState for persistence).
  bool kernel_transition_active() const { return transition_.length != 0; }
  std::uint64_t kernel_transition_progress() const { return transition_.progress; }
  std::uint64_t kernel_transition_length() const { return transition_.length; }
  std::uint64_t kernel_generation_id() const { return current_->id; }
  KernelTransitionState kernel_transition_state() const { return transition_; }
  std::vector<KernelGenerationState> kernel_generations() const;
  const PolyphaseKernel* legacy_kernel() const;
  const PolyphaseKernel* target_kernel() const;

private:
  Timeline timeline_;
  AudioBuffer buffer_;
  std::unique_ptr<KernelGeneration> current_;
  std::unique_ptr<KernelGeneration> legacy_;
  KernelTransitionState transition_;
  std::uint64_t next_generation_id_{1};
  std::uint64_t history_reserve_frames_{kDefaultHistoryReserveFrames};
  StreamPhase phase_{StreamPhase::Accepting};
  std::uint64_t emitted_frames_{0};
  std::uint64_t rate_generation_{0};
  Metrics metrics_;

  bool can_emit() const;
  std::int64_t support_half() const; // widest live generation support
  std::int64_t retention_depth() const;
  float convolve(const KernelGeneration& generation, const Position& position,
                 std::uint32_t channel);
  void start_transition(std::unique_ptr<KernelGeneration> target,
                        std::uint64_t transition_frames);
  void rebuild_current_with_rate(std::uint32_t output_hz);
  void release_history();
};

} // namespace rationalclock
