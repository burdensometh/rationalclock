#include "rationalclock/resampler.hpp"
#include <algorithm>

namespace rationalclock {

Resampler::Resampler(std::uint32_t channels, Rate rate, KernelSpec spec)
    : timeline_(rate), kernel_(spec, rate), buffer_(channels) {
  refresh_watermark();
}

Resampler::Resampler(const StreamState& state)
    : timeline_(state.timeline), kernel_(state.kernel, state.timeline.rate),
      buffer_(state.buffer), phase_(state.phase), emitted_frames_(state.emitted_frames),
      rate_generation_(state.rate_generation),
      release_watermark_(state.release_watermark),
      pending_rates_(state.pending_rates) {
  if (state.version != 2) throw Error("resampler requires migrated state version 2");
  if (emitted_frames_ != timeline_.output_count()) throw Error("state output counters disagree");
  if (release_watermark_ < buffer_.base_frame())
    throw Error("release watermark cannot precede resident buffer base");
  const auto half = static_cast<std::uint32_t>(kernel_.spec().taps / 2);
  std::uint64_t last_target = emitted_frames_;
  for (const auto& pending : pending_rates_) {
    Rate candidate{timeline_.rate().input_hz, pending.output_hz};
    candidate.validate();
    if (pending.support_half != half) throw Error("queued rate change has inconsistent support window");
    if (pending.target_emitted <= last_target) throw Error("queued rate targets must be ordered and future");
    last_target = pending.target_emitted;
  }
  metrics_.accepted_input_frames = buffer_.committed_frames();
  metrics_.emitted_output_frames = emitted_frames_;
  metrics_.flushed = phase_ != StreamPhase::Accepting;
  // rate_generation is the persisted cumulative switch counter and advances in
  // lockstep with the metric, so reconstruct the metric across the snapshot.
  metrics_.rate_changes = rate_generation_;
  // Snapshot recovery must never jump the watermark forwards: the recomputed
  // bound is a fresh, conservative view of the restored stream.
  release_watermark_ = std::min(release_watermark_, compute_watermark());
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
  if (phase_ == StreamPhase::Accepting) {
    // Only the immediate next output is gated here: input for a window under a
    // far-future queued rate may simply not have been pushed yet, and must not
    // stall output that is already fully supported. The queued window is
    // re-examined once that output becomes the next one.
    return p.frame + half < buffer_.end_frame();
  }
  // Flushing: no further input can arrive, so zero padding fills the future.
  // Keep emitting while the widest support window still in scope intersects
  // committed real input. This also keeps a queued switch (and the outputs it
  // owns) from being abandoned before it is reached.
  std::int64_t max_half = half;
  for (const auto& pending : pending_rates_)
    max_half = std::max(max_half, static_cast<std::int64_t>(pending.support_half));
  return p.frame - max_half < static_cast<std::int64_t>(buffer_.committed_frames());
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

std::int64_t Resampler::compute_watermark() const {
  if (phase_ == StreamPhase::Finished)
    return static_cast<std::int64_t>(buffer_.committed_frames());
  // Widest FIR half-width among the current rate and every switch still in the
  // queue. The kernel taps are fixed for the stream, so all entries share this
  // value today; taking the max keeps the bound sound if a queued entry ever
  // carries a wider window.
  std::int64_t max_half = static_cast<std::int64_t>(kernel_.spec().taps / 2);
  for (const auto& pending : pending_rates_)
    max_half = std::max(max_half, static_cast<std::int64_t>(pending.support_half));
  // Output centers advance strictly forward, so the earliest input frame any
  // future convolution can read — the next output and the first output under
  // every queued switch included — is the current center minus the widest
  // window in scope. Frames below that boundary can never be touched again.
  const auto bound = timeline_.position().frame - max_half;
  // The watermark is an exclusive count of committed frames, so it can never
  // pass the end of the real input the producer has supplied.
  return std::max<std::int64_t>(
      0, std::min<std::int64_t>(bound, static_cast<std::int64_t>(buffer_.committed_frames())));
}

void Resampler::refresh_watermark() {
  release_watermark_ = std::max(release_watermark_, compute_watermark());
}

void Resampler::release_history() {
  // The watermark is a whole-frame boundary shared by every channel.
  const auto old_base = buffer_.base_frame();
  buffer_.discard_before(release_watermark_);
  metrics_.discarded_input_frames += static_cast<std::uint64_t>(buffer_.base_frame() - old_base);
}

AudioBlock Resampler::pull(std::size_t max_frames) {
  if (max_frames == 0) return AudioBlock::interleaved(buffer_.channels(), {});
  std::vector<float> out;
  out.reserve(max_frames * buffer_.channels());
  std::size_t made = 0;
  while (made < max_frames && can_emit()) {
    const auto p = timeline_.position();
    for (std::uint32_t c = 0; c < buffer_.channels(); ++c) out.push_back(convolve(p, c));
    timeline_.advance();
    ++emitted_frames_;
    ++made;
    // Apply every switch whose boundary has now been reached; the next output
    // is the owning output of the earliest still-pending entry.
    while (!pending_rates_.empty() &&
           pending_rates_.front().target_emitted <= emitted_frames_) {
      const auto next = pending_rates_.front();
      timeline_.switch_output_rate(next.output_hz);
      kernel_ = PolyphaseKernel(kernel_.spec(), timeline_.rate());
      pending_rates_.erase(pending_rates_.begin());
      ++rate_generation_;
      ++metrics_.rate_changes;
    }
    refresh_watermark();
    release_history();
  }
  if (phase_ == StreamPhase::Flushing && !can_emit()) {
    phase_ = StreamPhase::Finished;
    pending_rates_.clear();
    // Flushing is over: every real input frame is now expendable.
    refresh_watermark();
    release_history();
  }
  metrics_.emitted_output_frames = emitted_frames_;
  return AudioBlock::interleaved(buffer_.channels(), std::move(out));
}

void Resampler::change_output_rate(std::uint32_t output_hz) {
  // Default boundary: the very next output.
  change_output_rate(output_hz, emitted_frames_ + 1);
}

void Resampler::change_output_rate(std::uint32_t output_hz, std::uint64_t target_emitted) {
  if (phase_ != StreamPhase::Accepting) throw Error("cannot change rate after flushing begins");
  if (target_emitted <= emitted_frames_)
    throw Error("queued rate target must be a future output boundary");
  if (!pending_rates_.empty() && target_emitted < pending_rates_.back().target_emitted)
    throw Error("queued rate targets must be ordered");
  // Validate before the change is accepted; the switch itself is queued and
  // takes effect at the requested output boundary.
  Rate candidate{timeline_.rate().input_hz, output_hz};
  candidate.validate();
  pending_rates_.push_back(PendingRate{target_emitted, output_hz,
                                       static_cast<std::uint32_t>(kernel_.spec().taps / 2)});
  refresh_watermark();
}

void Resampler::begin_flush() {
  if (phase_ == StreamPhase::Finished) return;
  if (phase_ == StreamPhase::Accepting) phase_ = StreamPhase::Flushing;
  metrics_.flushed = true;
  refresh_watermark();
}

StreamState Resampler::snapshot() const {
  return StreamState{2, timeline_.snapshot(), kernel_.spec(), buffer_.snapshot(),
                     phase_, emitted_frames_, rate_generation_, release_watermark_,
                     pending_rates_};
}

} // namespace rationalclock
