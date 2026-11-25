#include "rationalclock/audio_buffer.hpp"
#include <algorithm>
#include <cmath>

namespace rationalclock {

AudioBlock AudioBlock::interleaved(std::uint32_t channels, std::vector<float> samples) {
  if (channels == 0 || samples.size() % channels != 0) throw Error("invalid interleaved block size");
  AudioBlock b{channels, samples.size() / channels, Layout::Interleaved, std::move(samples)};
  b.validate();
  return b;
}

AudioBlock AudioBlock::planar(std::uint32_t channels, std::uint64_t frames,
                              std::vector<float> samples) {
  AudioBlock b{channels, frames, Layout::Planar, std::move(samples)};
  b.validate();
  return b;
}

void AudioBlock::validate() const {
  if (channels == 0 || channels > 64) throw Error("audio block channel count outside supported range");
  if (frames > static_cast<std::uint64_t>(samples.max_size() / channels)) throw Error("audio block size overflow");
  if (samples.size() != static_cast<std::size_t>(frames * channels)) throw Error("audio block sample count mismatch");
  for (float v : samples) if (!std::isfinite(v)) throw Error("audio block contains non-finite sample");
}

float AudioBlock::at(std::uint64_t frame, std::uint32_t channel) const {
  if (frame >= frames || channel >= channels) throw Error("audio sample index out of range");
  if (layout == Layout::Interleaved) return samples[frame * channels + channel];
  return samples[static_cast<std::uint64_t>(channel) * frames + frame];
}

AudioBuffer::AudioBuffer(std::uint32_t channels) : channels_(channels), planes_(channels) {
  if (channels == 0 || channels > 64) throw Error("buffer channel count outside supported range");
}

AudioBuffer::AudioBuffer(const BufferState& state)
    : channels_(state.channels), base_frame_(state.base_frame),
      committed_frames_(state.committed_frames), planes_(state.channels) {
  if (channels_ == 0 || state.planes.size() != channels_) throw Error("invalid buffer state");
  std::size_t size = state.planes.empty() ? 0 : state.planes.front().size();
  for (std::uint32_t c = 0; c < channels_; ++c) {
    if (state.planes[c].size() != size) throw Error("buffer planes have unequal sizes");
    planes_[c] = std::deque<float>(state.planes[c].begin(), state.planes[c].end());
  }
  if (base_frame_ < 0 || static_cast<std::uint64_t>(base_frame_) + size != committed_frames_)
    throw Error("buffer state range is inconsistent");
}

void AudioBuffer::append(const AudioBlock& block) {
  block.validate();
  if (block.channels != channels_) throw Error("audio block channel mismatch");
  for (std::uint64_t f = 0; f < block.frames; ++f)
    for (std::uint32_t c = 0; c < channels_; ++c) planes_[c].push_back(block.at(f, c));
  committed_frames_ += block.frames;
}

float AudioBuffer::sample(std::int64_t frame, std::uint32_t channel) const {
  if (channel >= channels_) throw Error("buffer channel index out of range");
  if (frame < base_frame_ || frame >= end_frame()) return 0.0f;
  return planes_[channel][static_cast<std::size_t>(frame - base_frame_)];
}

void AudioBuffer::discard_before(std::int64_t frame) {
  if (frame <= base_frame_) return;
  const auto count = std::min<std::uint64_t>(static_cast<std::uint64_t>(frame - base_frame_), resident_frames());
  for (auto& plane : planes_) for (std::uint64_t i = 0; i < count; ++i) plane.pop_front();
  base_frame_ += static_cast<std::int64_t>(count);
}

std::int64_t AudioBuffer::end_frame() const { return base_frame_ + static_cast<std::int64_t>(resident_frames()); }
std::uint64_t AudioBuffer::resident_frames() const { return planes_.empty() ? 0 : planes_[0].size(); }

BufferState AudioBuffer::snapshot() const {
  BufferState out;
  out.channels = channels_; out.base_frame = base_frame_; out.committed_frames = committed_frames_;
  out.planes.resize(channels_);
  for (std::uint32_t c = 0; c < channels_; ++c)
    out.planes[c].assign(planes_[c].begin(), planes_[c].end());
  return out;
}

} // namespace rationalclock

