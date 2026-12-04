#include "rationalclock/resampler.hpp"
#include <algorithm>
#include <map>
#include <utility>

namespace rationalclock {

namespace {
std::uint64_t check_transition_length(std::uint64_t frames) {
  if (frames == 0) throw Error("kernel transition length must be positive");
  if (frames > kMaxKernelTransitionFrames)
    throw Error("kernel transition length exceeds bounded limit");
  return frames;
}
} // namespace

Resampler::Resampler(std::uint32_t channels, Rate rate, KernelSpec spec,
                     std::uint64_t history_reserve_frames)
    : timeline_(rate), buffer_(channels) {
  spec.validate();
  rate.validate();
  if (history_reserve_frames > kMaxHistoryReserveFrames)
    throw Error("history reserve exceeds bounded memory limit");
  history_reserve_frames_ =
      history_reserve_frames == 0 ? kDefaultHistoryReserveFrames
                                  : history_reserve_frames;
  current_ = std::make_unique<KernelGeneration>(0, spec, rate);
  next_generation_id_ = 1;
}

Resampler::Resampler(const StreamState& state)
    : timeline_(state.timeline), buffer_(state.buffer),
      transition_(state.transition), phase_(state.phase),
      emitted_frames_(state.emitted_frames), rate_generation_(state.rate_generation) {
  if (state.version != 2 && state.version != 3)
    throw Error("resampler requires migrated state version 2 or 3");
  if (emitted_frames_ != timeline_.output_count()) throw Error("state output counters disagree");
  if (state.history_reserve_frames > kMaxHistoryReserveFrames)
    throw Error("state history reserve exceeds bounded memory limit");
  history_reserve_frames_ = state.history_reserve_frames == 0
                                ? kDefaultHistoryReserveFrames
                                : state.history_reserve_frames;

  // Rebuild every persisted generation. Kernel tables are deterministic from
  // (spec, rate), so only descriptors are stored.
  std::map<std::uint64_t, std::unique_ptr<KernelGeneration>> generations;
  for (const auto& gd : state.generations) {
    gd.spec.validate();
    gd.rate.validate();
    if (!generations.emplace(gd.id,
                             std::make_unique<KernelGeneration>(gd.id, gd.spec, gd.rate))
             .second)
      throw Error("duplicate kernel generation id in state");
    next_generation_id_ = std::max(next_generation_id_, gd.id + 1);
  }

  if (transition_.length != 0) {
    check_transition_length(transition_.length);
    if (transition_.progress > transition_.length)
      throw Error("transition progress exceeds its bounded length");
    auto legacy_it = generations.find(transition_.legacy_generation);
    auto target_it = generations.find(transition_.target_generation);
    if (legacy_it == generations.end() || target_it == generations.end())
      throw Error("transition state references a missing kernel generation");
    if (legacy_it->second->id == target_it->second->id)
      throw Error("transition must reference two distinct kernel generations");
    legacy_ = std::move(legacy_it->second);
    current_ = std::move(target_it->second);
  } else if (!generations.empty()) {
    // The highest-id generation is the current target.
    current_ = std::move(generations.rbegin()->second);
  } else {
    // State written before generation tracking: the single kernel descriptor is
    // the only generation (v1 migration supplies the explicit v1 spec).
    state.kernel.validate();
    current_ = std::make_unique<KernelGeneration>(0, state.kernel, state.timeline.rate);
    next_generation_id_ = 1;
  }

  metrics_.accepted_input_frames = buffer_.committed_frames();
  metrics_.emitted_output_frames = emitted_frames_;
  metrics_.kernel_transitions = state.kernel_transitions;
  metrics_.flushed = phase_ != StreamPhase::Accepting;
}

void Resampler::push(const AudioBlock& block) {
  if (phase_ != StreamPhase::Accepting) throw Error("cannot push after flushing begins");
  buffer_.append(block);
  metrics_.accepted_input_frames += block.frames;
}

std::int64_t Resampler::support_half() const {
  auto half = static_cast<std::int64_t>(current_->spec.taps / 2);
  if (transition_.length != 0 && legacy_)
    half = std::max(half, static_cast<std::int64_t>(legacy_->spec.taps / 2));
  return half;
}

std::int64_t Resampler::retention_depth() const {
  return std::max(support_half(),
                  static_cast<std::int64_t>(history_reserve_frames_));
}

bool Resampler::can_emit() const {
  if (phase_ == StreamPhase::Finished) return false;
  const auto p = timeline_.position();
  const auto half = support_half();
  if (phase_ == StreamPhase::Accepting)
    return p.frame + half < buffer_.end_frame();
  // Flushing: emit while the widest live support window still intersects
  // committed input. Both generations' tails must run to completion.
  return p.frame - half < static_cast<std::int64_t>(buffer_.committed_frames());
}

float Resampler::convolve(const KernelGeneration& generation, const Position& p,
                          std::uint32_t channel) {
  const auto phase_index =
      generation.kernel.nearest_phase(p.fraction_num, p.fraction_den);
  const auto& coefficients = generation.kernel.phase(phase_index);
  const auto half = static_cast<std::int64_t>(coefficients.size() / 2);
  double sum = 0.0;
  for (std::size_t i = 0; i < coefficients.size(); ++i) {
    const auto frame = p.frame + static_cast<std::int64_t>(i) - half;
    sum += static_cast<double>(buffer_.sample(frame, channel)) * coefficients[i];
  }
  metrics_.convolution_samples += coefficients.size();
  return static_cast<float>(sum);
}

void Resampler::release_history() {
  const auto p = timeline_.position(); // position of the NEXT output center
  const auto keep_from =
      std::max<std::int64_t>(0, p.frame - retention_depth() - 1);
  const auto old_base = buffer_.base_frame();
  buffer_.discard_before(keep_from);
  metrics_.discarded_input_frames +=
      static_cast<std::uint64_t>(buffer_.base_frame() - old_base);
}

AudioBlock Resampler::pull(std::size_t max_frames) {
  if (max_frames == 0) return AudioBlock::interleaved(buffer_.channels(), {});
  std::vector<float> out;
  out.reserve(max_frames * buffer_.channels());
  std::size_t made = 0;
  while (made < max_frames && can_emit()) {
    const auto p = timeline_.position();
    const bool blending = transition_.length != 0;
    // Weight is derived solely from output frames already published in this
    // transition; it never depends on pull chunking or wall time.
    const double new_weight =
        blending ? static_cast<double>(transition_.progress) /
                       static_cast<double>(transition_.length)
                 : 0.0;
    for (std::uint32_t c = 0; c < buffer_.channels(); ++c) {
      float value;
      if (!blending) {
        value = convolve(*current_, p, c);
      } else {
        // Both generations evaluate the exact same position and history.
        const float old_value = convolve(*legacy_, p, c);
        const float new_value = convolve(*current_, p, c);
        value = static_cast<float>((1.0 - new_weight) *
                                       static_cast<double>(old_value) +
                                   new_weight * static_cast<double>(new_value));
      }
      out.push_back(value);
    }
    timeline_.advance();
    ++emitted_frames_;
    ++made;
    if (blending) {
      ++transition_.progress;
      if (transition_.progress >= transition_.length) {
        // Ramp complete: the target is now the sole generation. The legacy
        // support window is no longer needed for output.
        transition_ = KernelTransitionState{};
        legacy_.reset();
      }
    }
    release_history();
  }
  if (phase_ == StreamPhase::Flushing && !can_emit()) phase_ = StreamPhase::Finished;
  metrics_.emitted_output_frames = emitted_frames_;
  return AudioBlock::interleaved(buffer_.channels(), std::move(out));
}

void Resampler::start_transition(std::unique_ptr<KernelGeneration> target,
                                 std::uint64_t transition_frames) {
  check_transition_length(transition_frames);
  if (phase_ != StreamPhase::Accepting)
    throw Error("cannot change kernel after flushing begins");
  if (!target) throw Error("missing target kernel generation");
  // A new switch while a ramp is in flight retargets the transition from the
  // current target generation; the stream never runs with three kernels.
  legacy_ = std::move(current_);
  current_ = std::move(target);
  transition_ = KernelTransitionState{transition_frames, 0, legacy_->id, current_->id};
  ++metrics_.kernel_transitions;
}

void Resampler::change_kernel(const KernelSpec& next,
                               std::uint64_t transition_frames) {
  if (phase_ != StreamPhase::Accepting)
    throw Error("cannot change kernel after flushing begins");
  next.validate();
  if (current_ && next == current_->spec) return; // identical quality: no jump needed
  auto target =
      std::make_unique<KernelGeneration>(next_generation_id_++, next, timeline_.rate());
  start_transition(std::move(target), transition_frames);
}

void Resampler::switch_kernel(const KernelSpec& next,
                              std::uint64_t transition_frames) {
  change_kernel(next, transition_frames);
}

void Resampler::change_quality(const KernelSpec& tier,
                               std::uint64_t transition_frames) {
  change_kernel(tier, transition_frames);
}

void Resampler::change_quality(QualityTier tier,
                               std::uint64_t transition_frames) {
  change_kernel(quality_tier_spec(tier), transition_frames);
}

void Resampler::switch_quality(QualityTier tier,
                              std::uint64_t transition_frames) {
  change_quality(tier, transition_frames);
}

void Resampler::reconfigure(const KernelSpec& next_spec, std::uint32_t output_hz,
                            std::uint64_t transition_frames) {
  if (phase_ != StreamPhase::Accepting)
    throw Error("cannot reconfigure after flushing begins");
  next_spec.validate();
  Rate next_rate{timeline_.rate().input_hz, output_hz};
  next_rate.validate();
  const bool rate_changing = output_hz != timeline_.rate().output_hz;
  if (rate_changing) {
    // Preserves the exact rational input position.
    timeline_.switch_output_rate(output_hz);
    ++rate_generation_;
    ++metrics_.rate_changes;
  }
  // The legacy generation keeps the rate (and therefore cutoff) it was built
  // with; the new generation is interpreted under the new rate.
  auto target =
      std::make_unique<KernelGeneration>(next_generation_id_++, next_spec, next_rate);
  start_transition(std::move(target), transition_frames);
}

void Resampler::rebuild_current_with_rate(std::uint32_t output_hz) {
  Rate rate{timeline_.rate().input_hz, output_hz};
  rate.validate();
  current_ = std::make_unique<KernelGeneration>(current_->id, current_->spec, rate);
}

void Resampler::change_output_rate(std::uint32_t output_hz) {
  if (phase_ != StreamPhase::Accepting) throw Error("cannot change rate after flushing begins");
  if (output_hz == timeline_.rate().output_hz) return;
  Rate candidate{timeline_.rate().input_hz, output_hz};
  candidate.validate();
  timeline_.switch_output_rate(output_hz);
  ++rate_generation_;
  ++metrics_.rate_changes;

  if (transition_.length != 0 && transition_.progress == 0) {
    // The quality switch and rate switch were requested before any output was
    // published under the new generation: the pending target's cutoff is
    // interpreted with the new rate, while the legacy generation is untouched.
    rebuild_current_with_rate(output_hz);
    transition_.target_generation = current_->id;
  } else if (transition_.length == 0) {
    // No transition in flight: preserve the historical immediate rate-switch
    // behavior by re-deriving the current generation's tables at the new rate.
    rebuild_current_with_rate(output_hz);
  }
  // Mid-ramp (progress > 0): both generations are immutable. The shared
  // timeline advances at the new rate; each generation keeps its own cutoff.
}

void Resampler::begin_flush() {
  if (phase_ == StreamPhase::Finished) return;
  if (phase_ == StreamPhase::Accepting) phase_ = StreamPhase::Flushing;
  metrics_.flushed = true;
}

std::vector<KernelGenerationState> Resampler::kernel_generations() const {
  std::vector<KernelGenerationState> out;
  if (transition_.length != 0 && legacy_)
    out.push_back(KernelGenerationState{legacy_->id, legacy_->spec, legacy_->rate});
  if (current_)
    out.push_back(KernelGenerationState{current_->id, current_->spec, current_->rate});
  return out;
}

const PolyphaseKernel* Resampler::legacy_kernel() const {
  return legacy_ ? &legacy_->kernel : nullptr;
}

const PolyphaseKernel* Resampler::target_kernel() const {
  return current_ ? &current_->kernel : nullptr;
}

StreamState Resampler::snapshot() const {
  StreamState s;
  s.version = 2;
  s.timeline = timeline_.snapshot();
  s.kernel = current_->spec;
  s.buffer = buffer_.snapshot();
  s.phase = phase_;
  s.emitted_frames = emitted_frames_;
  s.rate_generation = rate_generation_;
  s.kernel_transitions = metrics_.kernel_transitions;
  s.history_reserve_frames = history_reserve_frames_;
  s.transition = transition_;
  s.generations = kernel_generations();
  return s;
}

} // namespace rationalclock
