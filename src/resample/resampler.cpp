#include "rationalclock/resampler.hpp"
#include <algorithm>
#include <cstdlib>
#include <exception>

namespace rationalclock {
namespace {
// Batches below this length cannot amortize the window-gather setup and stay
// on the scalar path, so small blocks never pay copy/selection overhead.
constexpr std::size_t kMinBatchFrames = 4;

// Operational kill switch for diagnostics/benchmarking: when set, fast-path
// selection always declines and every pull runs the scalar fallback with the
// same emit predicate, hence the same output frame count.
bool fast_path_disabled() {
  static const bool disabled = std::getenv("RATIONALCLOCK_DISABLE_FAST_PATH") != nullptr;
  return disabled;
}
} // namespace

Resampler::Resampler(std::uint32_t channels, Rate rate, KernelSpec spec)
    : timeline_(rate), kernel_(spec, rate), buffer_(channels) {}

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

void Resampler::push(const AudioBlock& block) {
  if (phase_ != StreamPhase::Accepting) throw Error("cannot push after flushing begins");
  buffer_.append(block);
  metrics_.accepted_input_frames += block.frames;
}

bool Resampler::position_emittable(const Position& p) const {
  if (phase_ == StreamPhase::Finished) return false;
  const auto half = static_cast<std::int64_t>(kernel_.spec().taps / 2);
  if (phase_ == StreamPhase::Accepting) return p.frame + half < buffer_.end_frame();
  return p.frame - half < static_cast<std::int64_t>(buffer_.committed_frames());
}

bool Resampler::can_emit() const { return position_emittable(timeline_.position()); }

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
  // Try the batched path first; any failed runtime selection falls through to
  // the unchanged scalar loop, which uses the identical emit predicate and
  // therefore produces the same number of output frames.
  if (!pull_fast_path(max_frames, out)) {
    std::size_t made = 0;
    while (made < max_frames && can_emit()) {
      const auto p = timeline_.position();
      for (std::uint32_t c = 0; c < buffer_.channels(); ++c) out.push_back(convolve(p, c));
      timeline_.advance();
      ++emitted_frames_; ++made;
      release_history();
    }
  }
  if (phase_ == StreamPhase::Flushing && !can_emit()) phase_ = StreamPhase::Finished;
  metrics_.emitted_output_frames = emitted_frames_;
  return AudioBlock::interleaved(buffer_.channels(), std::move(out));
}

bool Resampler::pull_fast_path(std::size_t max_frames, std::vector<float>& out) {
  if (fast_path_disabled()) return false;
  // --- Selection stage: no stream state is mutated before every check passes.
  std::size_t available = 0;
  try {
    Timeline probe = timeline_;
    while (available < max_frames && position_emittable(probe.position())) {
      probe.advance();
      ++available;
    }
  } catch (const std::exception&) {
    return false; // timeline overflow or similar: let the scalar path report it
  }
  if (available < kMinBatchFrames) return false; // small blocks stay scalar

  const auto taps = kernel_.spec().taps;
  const auto channels = buffer_.channels();
  const auto window_size = static_cast<std::size_t>(taps) * channels;
  try {
    if (batch_window_.size() != window_size) batch_window_.assign(window_size, 0.0f);
    out.reserve(out.size() + available * channels);
  } catch (const std::exception&) {
    batch_window_.clear(); // never retain a half-grown allocation
    return false;
  }

  // --- Emission stage: no allocation or validation can fail here.
  const auto half = static_cast<std::int64_t>(taps / 2);
  for (std::size_t made = 0; made < available; ++made) {
    const Position p = timeline_.position();
    // One schedule per output frame: phase index and input window base are
    // shared by every channel; sample values never cross channel boundaries.
    const auto phase_index = kernel_.nearest_phase(p.fraction_num, p.fraction_den);
    const auto& coefficients = kernel_.phase(phase_index);
    const auto* coeff = coefficients.data();
    const auto window_start = p.frame - half;
    for (std::uint32_t c = 0; c < channels; ++c) {
      float* window = batch_window_.data() + static_cast<std::size_t>(c) * taps;
      // Honors arbitrary alignment and tail/head zero padding exactly as
      // AudioBuffer::sample() would produce point by point.
      buffer_.gather_window(window_start, taps, c, window);
      double sum = 0.0; // same accumulation order and width as convolve()
      for (std::uint32_t i = 0; i < taps; ++i)
        sum += static_cast<double>(window[i]) * coeff[i];
      out.push_back(static_cast<float>(sum));
    }
    metrics_.convolution_samples += static_cast<std::uint64_t>(taps) * channels;
    timeline_.advance();
    ++emitted_frames_;
  }
  // History release is equivalent to the per-frame scalar releases because
  // discard_before is monotonic and the final position dominates all earlier
  // keep-from boundaries.
  release_history();
  return true;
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

