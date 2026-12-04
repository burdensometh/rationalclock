#include "rationalclock/loop.hpp"
#include "rationalclock/state_codec.hpp"
#include <limits>
#include <sstream>

namespace rationalclock {
namespace {
constexpr const char* loop_magic = "RATIONALCLOCK_LOOP";
}

LoopSource::LoopSource(const AudioBlock& input, std::uint64_t first_frame,
                       std::uint64_t frame_count, std::uint32_t rounds)
    : input_(&input), first_(first_frame), frame_count_(frame_count),
      rounds_(rounds) {
  input_->validate();
  if (frame_count == 0) throw Error("loop interval must contain at least one frame");
  if (rounds == 0) throw Error("loop rounds must be at least one");
  if (first_ >= input_->frames ||
      frame_count_ > input_->frames - first_) {
    throw Error("loop interval is outside the input block");
  }
  using Wide = unsigned __int128;
  const Wide total = static_cast<Wide>(frame_count_) * static_cast<Wide>(rounds_);
  if (total > std::numeric_limits<std::uint64_t>::max())
    throw Error("loop length overflow");
  total_ = static_cast<std::uint64_t>(total);
}

AudioBlock LoopSource::read_chunk(std::uint64_t offset,
                                  std::uint64_t max_frames) const {
  if (offset > total_) throw Error("loop read offset past end");
  const std::uint64_t available = total_ - offset;
  const std::uint64_t count = max_frames < available ? max_frames : available;
  const std::uint32_t channels = input_->channels;
  std::vector<float> samples;
  samples.reserve(static_cast<std::size_t>(count) * channels);
  for (std::uint64_t i = 0; i < count; ++i) {
    const std::uint64_t virtual_frame = offset + i;
    const std::uint64_t within = virtual_frame % frame_count_;
    const std::uint64_t real_frame = first_ + within;
    for (std::uint32_t c = 0; c < channels; ++c)
      samples.push_back(input_->at(real_frame, c));
  }
  return AudioBlock::interleaved(channels, std::move(samples));
}

LoopTranscoder::LoopTranscoder(const LoopSource& source, std::uint32_t channels,
                               Rate rate, KernelSpec kernel,
                               std::uint64_t feed_hint)
    : source_(source), resampler_(channels, rate, kernel),
      feed_hint_(feed_hint == 0 ? 256 : feed_hint) {
  if (channels != source_.channels()) throw Error("loop channel count mismatch");
}

LoopTranscoder::LoopTranscoder(const LoopSource& source,
                               const LoopState& state, std::uint64_t feed_hint)
    : source_(source), resampler_(state.stream),
      delivered_(state.delivered_frames), flushed_(state.flushed),
      feed_hint_(feed_hint == 0 ? 256 : feed_hint) {
  if (state.stream.buffer.channels != source_.channels())
    throw Error("loop state channel count mismatch");
  if (delivered_ > source_.total_frames())
    throw Error("loop state cursor past loop length");
  const bool all_delivered = delivered_ == source_.total_frames();
  if (flushed_ && !all_delivered)
    throw Error("loop state flushed before every round was delivered");
  if (!flushed_ && state.stream.phase != StreamPhase::Accepting)
    throw Error("loop state phase disagrees with flush flag");
  if (flushed_ && state.stream.phase == StreamPhase::Accepting)
    throw Error("loop state phase disagrees with flush flag");
  // committed input must match the recorded cursor exactly
  if (state.stream.buffer.committed_frames != delivered_)
    throw Error("loop state committed input disagrees with cursor");
}

void LoopTranscoder::feed_chunk() {
  const std::uint64_t remaining = source_.total_frames() - delivered_;
  if (remaining == 0) return;
  const std::uint64_t step = feed_hint_ < remaining ? feed_hint_ : remaining;
  resampler_.push(source_.read_chunk(delivered_, step));
  delivered_ += step;
}

AudioBlock LoopTranscoder::process(std::size_t max_frames) {
  if (max_frames == 0)
    return AudioBlock::interleaved(source_.channels(), {});
  std::vector<float> out;
  out.reserve(max_frames * source_.channels());
  std::size_t made = 0;
  while (made < max_frames) {
    if (resampler_.finished()) break;
    auto block = resampler_.pull(max_frames - made);
    out.insert(out.end(), block.samples.begin(), block.samples.end());
    made += block.frames;
    if (block.frames != 0) continue;
    // The resampler stalled: either more real input exists, or every round
    // has been delivered and the single flush can now begin.
    if (delivered_ < source_.total_frames()) {
      feed_chunk();
    } else if (!flushed_) {
      flushed_ = true;
      resampler_.begin_flush();
    } else {
      // Flushing with nothing emitted means the FIR tail is exhausted.
      break;
    }
  }
  return AudioBlock::interleaved(source_.channels(), std::move(out));
}

void LoopTranscoder::change_output_rate(std::uint32_t output_hz) {
  if (flushed_) throw Error("cannot change loop rate after flushing begins");
  resampler_.change_output_rate(output_hz);
}

void LoopTranscoder::begin_flush() {
  if (flushed_) {
    resampler_.begin_flush(); // idempotent
    return;
  }
  if (delivered_ < source_.total_frames())
    throw Error("cannot flush a loop before every round is delivered");
  flushed_ = true;
  resampler_.begin_flush();
}

LoopState LoopTranscoder::snapshot() const {
  return LoopState{delivered_, flushed_, resampler_.snapshot()};
}

AudioBlock transcode_loop(const LoopSource& source, Rate rate,
                          KernelSpec kernel,
                          const std::vector<std::uint64_t>& push_sizes,
                          const std::vector<std::size_t>& pull_sizes) {
  Resampler resampler(source.channels(), rate, kernel);
  std::uint64_t delivered = 0;
  std::size_t push_index = 0;
  std::size_t pull_index = 0;
  std::vector<float> out;

  const auto next_push = [&]() -> std::uint64_t {
    if (push_sizes.empty()) return 251;
    const std::uint64_t value = push_sizes[push_index++ % push_sizes.size()];
    if (value == 0) throw Error("loop push slice sizes must be positive");
    return value;
  };
  const auto next_pull = [&]() -> std::size_t {
    if (pull_sizes.empty()) return 97;
    const std::size_t value = pull_sizes[pull_index++ % pull_sizes.size()];
    if (value == 0) throw Error("loop pull slice sizes must be positive");
    return value;
  };

  // Deliver the virtual loop in arbitrary slices, draining whatever the
  // resampler can emit after each push.
  while (delivered < source.total_frames()) {
    const std::uint64_t remaining = source.total_frames() - delivered;
    const std::uint64_t step = std::min(remaining, next_push());
    resampler.push(source.read_chunk(delivered, step));
    delivered += step;
    while (true) {
      auto block = resampler.pull(next_pull());
      out.insert(out.end(), block.samples.begin(), block.samples.end());
      if (block.frames == 0) break;
    }
  }

  // Exactly one flush, then drain the FIR tail in arbitrary slices.
  resampler.begin_flush();
  while (!resampler.finished()) {
    auto block = resampler.pull(next_pull());
    out.insert(out.end(), block.samples.begin(), block.samples.end());
    if (block.frames == 0 && !resampler.finished())
      throw Error("loop transcode made no progress while flushing");
  }
  return AudioBlock::interleaved(source.channels(), std::move(out));
}

std::string encode_loop_state(const LoopState& state) {
  std::ostringstream out;
  out << loop_magic << '\n';
  out << "delivered_frames=" << state.delivered_frames << '\n';
  out << "flushed=" << (state.flushed ? 1 : 0) << '\n';
  out << encode_state_v2(state.stream);
  return out.str();
}

LoopState decode_loop_state(const std::string& text) {
  std::istringstream in(text);
  std::string magic;
  if (!std::getline(in, magic) || magic != loop_magic)
    throw Error("loop state magic mismatch");
  std::string delivered_line;
  std::string flushed_line;
  if (!std::getline(in, delivered_line) ||
      delivered_line.rfind("delivered_frames=", 0) != 0)
    throw Error("loop state missing delivered_frames");
  if (!std::getline(in, flushed_line) ||
      flushed_line.rfind("flushed=", 0) != 0)
    throw Error("loop state missing flushed flag");
  LoopState state;
  try {
    state.delivered_frames =
        static_cast<std::uint64_t>(std::stoull(delivered_line.substr(17)));
  } catch (const std::exception&) {
    throw Error("loop state invalid delivered_frames");
  }
  const std::string flag = flushed_line.substr(8);
  if (flag == "1") state.flushed = true;
  else if (flag == "0") state.flushed = false;
  else throw Error("loop state invalid flushed flag");
  std::ostringstream rest;
  rest << in.rdbuf();
  state.stream = decode_state(rest.str());
  return state;
}

} // namespace rationalclock
