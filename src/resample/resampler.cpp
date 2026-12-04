#include "rationalclock/resampler.hpp"
#include <algorithm>

namespace rationalclock {

Resampler::Resampler(std::uint32_t channels, Rate rate, KernelSpec spec)
    : timeline_(rate), kernel_(spec, rate), buffer_(channels) {}

Resampler::Resampler(const StreamState& state)
    : timeline_(state.timeline), kernel_(state.kernel, state.timeline.rate),
      buffer_(state.buffer), schedule_(state.rate_schedule), phase_(state.phase),
      emitted_frames_(state.emitted_frames), rate_generation_(state.rate_generation) {
  if (state.version != 2) throw Error("resampler requires migrated state version 2");
  if (emitted_frames_ != timeline_.output_count()) throw Error("state output counters disagree");
  // The plan is validated while adopting it (unique, ordered ordinals and
  // positive rates); a boundary already behind the delivered count would
  // have fired and must not survive in the pending plan.
  for (const auto& e : state.rate_schedule) {
    if (e.at_output < emitted_frames_)
      throw Error("state schedule contains an already delivered boundary");
  }
  metrics_.accepted_input_frames = buffer_.committed_frames();
  metrics_.emitted_output_frames = emitted_frames_;
  metrics_.rate_changes = rate_generation_;
  metrics_.flushed = phase_ != StreamPhase::Accepting;
}

void Resampler::push(const AudioBlock& block) {
  if (phase_ != StreamPhase::Accepting) throw Error("cannot push after flushing begins");
  buffer_.append(block);
  metrics_.accepted_input_frames += block.frames;
}

bool Resampler::can_emit() const {
  if (phase_ == StreamPhase::Finished) return false;
  const auto p = timeline_.position();
  const auto half = static_cast<std::int64_t>(kernel_.spec().taps / 2);
  if (phase_ == StreamPhase::Accepting) return p.frame + half < buffer_.end_frame();
  return p.frame - half < static_cast<std::int64_t>(buffer_.committed_frames());
}

float Resampler::convolve(const Position& p, std::uint32_t channel) {
  const auto phase_index = kernel_.nearest_phase(p.fraction_num, p.fraction_den);
  const auto& coefficients = kernel_.phase(phase_index);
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
  const auto p = timeline_.position();
  const auto half = static_cast<std::int64_t>(kernel_.spec().taps / 2);
  const auto keep_from = std::max<std::int64_t>(0, p.frame - half - 1);
  const auto old_base = buffer_.base_frame();
  buffer_.discard_before(keep_from);
  metrics_.discarded_input_frames += static_cast<std::uint64_t>(buffer_.base_frame() - old_base);
}

AudioBlock Resampler::pull(std::size_t max_frames) {
  if (max_frames == 0) return AudioBlock::interleaved(buffer_.channels(), {});
  std::vector<float> out;
  out.reserve(max_frames * buffer_.channels());
  std::size_t made = 0;
  while (made < max_frames && can_emit()) {
    // The ordinal of the frame about to be produced equals the number of
    // frames already delivered. A boundary at this ordinal is applied before
    // convolution, so the boundary sample is the first sample of the new
    // generation; the position itself was reached with the old step.
    fire_due_schedule();
    const auto p = timeline_.position();
    for (std::uint32_t c = 0; c < buffer_.channels(); ++c) out.push_back(convolve(p, c));
    timeline_.advance();
    ++emitted_frames_; ++made;
    release_history();
  }
  if (phase_ == StreamPhase::Flushing && !can_emit()) phase_ = StreamPhase::Finished;
  metrics_.emitted_output_frames = emitted_frames_;
  return AudioBlock::interleaved(buffer_.channels(), std::move(out));
}

void Resampler::fire_due_schedule() {
  const auto* entry = schedule_.due_at(emitted_frames_);
  if (entry == nullptr) return;
  const std::uint32_t target_hz = entry->output_hz;
  // Remove first: the boundary must never be processed again, including
  // across snapshot/restore cycles (only pending entries are serialized).
  schedule_.erase_at(entry->at_output);
  timeline_.switch_output_rate(target_hz);
  kernel_ = PolyphaseKernel(kernel_.spec(), timeline_.rate());
  ++rate_generation_;
  ++metrics_.rate_changes;
}

void Resampler::schedule_rate_change(std::uint64_t at_output, std::uint32_t output_hz) {
  if (phase_ != StreamPhase::Accepting)
    throw Error("cannot schedule rate changes after flushing begins");
  RateScheduleEntry entry{at_output, output_hz};
  entry.validate();
  if (at_output < emitted_frames_)
    throw Error("cannot schedule a rate change at an output ordinal already delivered");
  schedule_.add(entry);
}

void Resampler::schedule_rate_changes(const std::vector<RateScheduleEntry>& entries) {
  for (const auto& entry : entries)
    schedule_rate_change(entry.at_output, entry.output_hz);
}

bool Resampler::cancel_rate_change(std::uint64_t at_output) {
  // Pure plan mutation: the active timeline position/rate/kernel and the
  // applied generation are deliberately left untouched.
  return schedule_.cancel(at_output);
}

void Resampler::cancel_all_rate_changes() { schedule_.clear(); }

void Resampler::change_output_rate(std::uint32_t output_hz) {
  if (phase_ != StreamPhase::Accepting) throw Error("cannot change rate after flushing begins");
  if (output_hz == timeline_.rate().output_hz) return;
  timeline_.switch_output_rate(output_hz);
  kernel_ = PolyphaseKernel(kernel_.spec(), timeline_.rate());
  ++rate_generation_; ++metrics_.rate_changes;
}

void Resampler::begin_flush() {
  if (phase_ == StreamPhase::Finished) return;
  if (phase_ == StreamPhase::Accepting) phase_ = StreamPhase::Flushing;
  metrics_.flushed = true;
}

StreamState Resampler::snapshot() const {
  StreamState state;
  state.version = 2;
  state.timeline = timeline_.snapshot();
  state.kernel = kernel_.spec();
  state.buffer = buffer_.snapshot();
  state.phase = phase_;
  state.emitted_frames = emitted_frames_;
  state.rate_generation = rate_generation_;
  state.rate_schedule = schedule_.entries();
  return state;
}

} // namespace rationalclock

