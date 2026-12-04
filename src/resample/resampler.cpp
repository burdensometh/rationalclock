#include "rationalclock/resampler.hpp"
#include <algorithm>

namespace rationalclock {

namespace {
// One convolution support window spans exactly `taps` input frames
// (center - half .. center + half, taps == 2*half + 1).
std::uint64_t support_window_frames(const KernelSpec& spec) {
  return static_cast<std::uint64_t>(spec.taps);
}
} // namespace

Resampler::Resampler(std::uint32_t channels, Rate rate, KernelSpec spec,
                     std::uint64_t input_capacity_frames,
                     std::uint64_t explicit_support_reserve)
    : timeline_(rate), kernel_(spec, rate), buffer_(channels, input_capacity_frames),
      explicit_reserve_(explicit_support_reserve) {}

Resampler::Resampler(const StreamState& state)
    : timeline_(state.timeline), kernel_(state.kernel, state.timeline.rate),
      buffer_(state.buffer), phase_(state.phase), emitted_frames_(state.emitted_frames),
      rate_generation_(state.rate_generation) {
  if (state.version != 2) throw Error("resampler requires migrated state version 2");
  if (emitted_frames_ != timeline_.output_count()) throw Error("state output counters disagree");
  metrics_.accepted_input_frames = buffer_.committed_frames();
  metrics_.emitted_output_frames = emitted_frames_;
  metrics_.flushed = phase_ != StreamPhase::Accepting;
}

std::uint64_t Resampler::support_reserve_frames() const {
  if (explicit_reserve_ != 0) return explicit_reserve_;
  // The bounded capacity must keep non-releasable support windows for the
  // kernel currently in use and for the kernel a pending output-rate switch
  // installs. Rate switches rebuild the table from the same KernelSpec (only
  // the anti-alias cutoff changes), so both windows have the same span.
  const std::uint64_t current = support_window_frames(kernel_.spec());
  const std::uint64_t pending = current;
  return current + pending;
}

std::uint64_t Resampler::admission_room(std::uint64_t block_frames) const {
  const std::uint64_t capacity = buffer_.capacity_frames();
  if (capacity == 0) return block_frames; // unbounded input buffer
  const std::uint64_t used = buffer_.resident_frames();
  std::uint64_t headroom = capacity > used ? capacity - used : 0;
  const std::uint64_t reserve = support_reserve_frames();
  if (headroom > reserve) headroom -= reserve;
  else headroom = 0;
  return std::min<std::uint64_t>(block_frames, headroom);
}

void Resampler::set_input_capacity_frames(std::uint64_t capacity) {
  buffer_.set_capacity_frames(capacity);
}

std::uint64_t Resampler::admit_accepted(const AudioBlock& block, std::uint64_t offset,
                                         std::uint64_t count) {
  block.validate();
  if (block.channels != buffer_.channels()) throw Error("audio block channel mismatch");
  if (offset > block.frames || count > block.frames - offset)
    throw Error("audio block admission range out of range");

  const std::uint64_t wanted = count;
  // Frame-metered partial admission: only whole frames that fit under the
  // capacity and the reserved support windows are taken.
  const std::uint64_t admitted = admission_room(wanted);
  if (admitted != 0) {
    // The buffer's own hard capacity gate is a backstop; the reserve-aware
    // limit above is always no larger.
    buffer_.append_range(block, offset, admitted, 0);
  }
  // Only admitted frames advance the input count; the rejected suffix is
  // neither stored nor counted and remains available for retry.
  metrics_.accepted_input_frames += admitted;
  metrics_.rejected_input_frames += wanted - admitted;
  return admitted;
}

std::uint64_t Resampler::push(const AudioBlock& block) {
  if (phase_ != StreamPhase::Accepting) throw Error("cannot push after flushing begins");
  return admit_accepted(block, 0, block.frames);
}

std::uint64_t Resampler::push(const AudioBlock& block, std::uint64_t max_frames) {
  if (phase_ != StreamPhase::Accepting) throw Error("cannot push after flushing begins");
  return admit_accepted(block, 0, std::min<std::uint64_t>(max_frames, block.frames));
}

std::uint64_t Resampler::push_range(const AudioBlock& block, std::uint64_t offset_frame,
                                   std::uint64_t frame_count) {
  if (phase_ != StreamPhase::Accepting) throw Error("cannot push after flushing begins");
  return admit_accepted(block, offset_frame, frame_count);
}

std::uint64_t Resampler::try_push(const AudioBlock& block) {
  block.validate();
  if (phase_ != StreamPhase::Accepting) return 0; // whole block rejected
  return admit_accepted(block, 0, block.frames);
}

PushAdmission Resampler::admit(const AudioBlock& block) {
  block.validate();
  if (block.channels != buffer_.channels()) throw Error("audio block channel mismatch");
  if (phase_ != StreamPhase::Accepting)
    return PushAdmission{0, block.frames};
  const std::uint64_t admitted = admit_accepted(block, 0, block.frames);
  return PushAdmission{admitted, block.frames - admitted};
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
  return StreamState{2, timeline_.snapshot(), kernel_.spec(), buffer_.snapshot(),
                     phase_, emitted_frames_, rate_generation_};
}

} // namespace rationalclock
