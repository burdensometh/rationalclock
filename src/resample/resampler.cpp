#include "rationalclock/resampler.hpp"
#include <algorithm>

namespace rationalclock {
namespace {
std::int64_t half_support(const KernelSpec& spec) {
  return static_cast<std::int64_t>(spec.taps / 2);
}
}

Resampler::Resampler(std::uint32_t channels, Rate rate, KernelSpec spec)
    : timeline_(rate), kernel_(spec, rate), buffer_(channels) {}

Resampler::Resampler(const StreamState& state)
    : timeline_(state.timeline), kernel_(state.kernel, state.timeline.rate),
      buffer_(state.buffer), phase_(state.phase), emitted_frames_(state.emitted_frames),
      rate_generation_(state.rate_generation), ledger_(state.ledger) {
  if (state.version != 2) throw Error("resampler requires migrated state version 2");
  if (emitted_frames_ != timeline_.output_count()) throw Error("state output counters disagree");
  ledger_.validate();
  if (ledger_.total_frames() != emitted_frames_) {
    throw Error("state output ledger disagrees with emitted frames");
  }
  metrics_.accepted_input_frames = buffer_.committed_frames();
  metrics_.emitted_output_frames = emitted_frames_;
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
  const auto half = half_support(kernel_.spec());
  if (phase_ == StreamPhase::Accepting) return p.frame + half < buffer_.end_frame();
  return p.frame - half < static_cast<std::int64_t>(buffer_.committed_frames());
}

bool Resampler::frame_uses_real_input(const Position& p) const {
  // The right-hand half of the FIR support must stay inside committed input.
  // Once flushing walks beyond that boundary the kernel reads zero padding,
  // so the frame is a tail sample rather than a real-input sample.
  return p.frame + half_support(kernel_.spec()) <
         static_cast<std::int64_t>(buffer_.committed_frames());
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
  const auto half = half_support(kernel_.spec());
  const auto keep_from = std::max<std::int64_t>(0, p.frame - half - 1);
  const auto old_base = buffer_.base_frame();
  buffer_.discard_before(keep_from);
  metrics_.discarded_input_frames += static_cast<std::uint64_t>(buffer_.base_frame() - old_base);
}

AudioBlock Resampler::pull(std::size_t max_frames) {
  if (max_frames == 0) return AudioBlock::interleaved(buffer_.channels(), {});

  // Work on a copy of the timeline so that a failed convolution cannot leave
  // the stream position ahead of the published ledger.
  Timeline work = timeline_;
  std::vector<float> out;
  out.reserve(max_frames * buffer_.channels());

  struct Pending {
    Position begin;
    bool real_input{true};
    std::uint64_t frames{0};
  };
  std::vector<Pending> pending;
  std::uint64_t made = 0;

  while (made < max_frames) {
    if (phase_ == StreamPhase::Finished) break;
    const auto p = work.position();
    const auto half = half_support(kernel_.spec());
    const bool available =
        phase_ == StreamPhase::Accepting
            ? p.frame + half < buffer_.end_frame()
            : p.frame - half < static_cast<std::int64_t>(buffer_.committed_frames());
    if (!available) break;

    const bool real_input = frame_uses_real_input(p);
    if (pending.empty() || pending.back().real_input != real_input) {
      pending.push_back(Pending{p, real_input, 0});
    }
    for (std::uint32_t c = 0; c < buffer_.channels(); ++c) out.push_back(convolve(p, c));
    work.advance();
    ++pending.back().frames;
    ++made;
  }

  AudioBlock block = AudioBlock::interleaved(buffer_.channels(), std::move(out));

  // Build every segment first, then commit them together.  Booking validates as
  // it appends, so a malformed segment would otherwise leave the ledger half
  // advanced; constructing the complete list first keeps publication atomic.
  // Segments are numbered from ledger_.total_frames(), so a snapshot resumed
  // before this pull continues where publication stopped and never re-books old
  // segments.
  std::uint64_t output_index = ledger_.total_frames();
  const auto kernel_identity = kernel_.identity();
  std::vector<OutputSegment> segments;
  segments.reserve(pending.size());
  for (const auto& part : pending) {
    OutputSegment segment;
    segment.output_begin = output_index;
    segment.output_end = output_index + part.frames;
    segment.input_frame = part.begin.frame;
    segment.input_fraction_num = part.begin.fraction_num;
    segment.input_fraction_den = part.begin.fraction_den;
    segment.rate_generation = rate_generation_;
    segment.kernel_identity = kernel_identity;
    segment.real_input = part.real_input;
    output_index += part.frames;
    segments.push_back(segment);
  }
  for (const auto& segment : segments) ledger_.book(segment);

  timeline_ = work;
  if (phase_ == StreamPhase::Flushing) {
    const auto p = timeline_.position();
    const auto half = half_support(kernel_.spec());
    if (!(p.frame - half < static_cast<std::int64_t>(buffer_.committed_frames())))
      phase_ = StreamPhase::Finished;
  }
  emitted_frames_ = ledger_.total_frames();
  release_history();
  metrics_.emitted_output_frames = emitted_frames_;
  return block;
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
                     phase_, emitted_frames_, rate_generation_, ledger_};
}

} // namespace rationalclock
