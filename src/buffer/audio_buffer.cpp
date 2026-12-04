#include "rationalclock/audio_buffer.hpp"
#include <algorithm>
#include <cmath>
#include <limits>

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

AudioBuffer::AudioBuffer(std::uint32_t channels, std::uint64_t capacity_frames,
                         std::uint64_t default_reserved_frames)
    : channels_(channels), capacity_frames_(capacity_frames),
      default_reserved_(default_reserved_frames), planes_(channels) {
  if (channels == 0 || channels > 64) throw Error("buffer channel count outside supported range");
}

AudioBuffer::AudioBuffer(const BufferState& state)
    : channels_(state.channels), base_frame_(state.base_frame),
      committed_frames_(state.committed_frames),
      capacity_frames_(state.capacity_frames != 0
                           ? state.capacity_frames
                           : (state.input_capacity_frames != 0
                                  ? state.input_capacity_frames
                                  : state.buffer_capacity)),
      planes_(state.channels) {
  if (channels_ == 0 || state.planes.size() != channels_) throw Error("invalid buffer state");
  std::size_t size = state.planes.empty() ? 0 : state.planes.front().size();
  for (std::uint32_t c = 0; c < channels_; ++c) {
    if (state.planes[c].size() != size) throw Error("buffer planes have unequal sizes");
    planes_[c] = std::deque<float>(state.planes[c].begin(), state.planes[c].end());
  }
  if (base_frame_ < 0 || static_cast<std::uint64_t>(base_frame_) + size != committed_frames_)
    throw Error("buffer state range is inconsistent");
  if (capacity_frames_ != 0 && static_cast<std::uint64_t>(size) > capacity_frames_)
    throw Error("buffer state resident suffix exceeds its frame capacity");
}

std::uint64_t AudioBuffer::free_frames(std::uint64_t reserved_frames) const {
  if (capacity_frames_ == 0) return std::numeric_limits<std::uint64_t>::max();
  const std::uint64_t used = resident_frames();
  if (used >= capacity_frames_) return 0;
  const std::uint64_t hard_free = capacity_frames_ - used;
  return hard_free > reserved_frames ? hard_free - reserved_frames : 0;
}

void AudioBuffer::set_capacity_frames(std::uint64_t capacity_frames) {
  // Shrinking below the resident suffix is rejected rather than silently
  // dropping committed audio; the caller must release history first.
  if (capacity_frames != 0 && resident_frames() > capacity_frames)
    throw Error("cannot shrink buffer capacity below resident frames");
  capacity_frames_ = capacity_frames;
}

std::uint64_t AudioBuffer::append_range(const AudioBlock& block, std::uint64_t offset_frame,
                                        std::uint64_t max_frames,
                                        std::uint64_t reserved_frames) {
  block.validate();
  if (block.channels != channels_) throw Error("audio block channel mismatch");
  if (offset_frame > block.frames || max_frames > block.frames - offset_frame)
    throw Error("audio block append range out of range");

  const std::uint64_t room = free_frames(reserved_frames);
  const std::uint64_t available = block.frames - offset_frame;
  const std::uint64_t count = std::min<std::uint64_t>(max_frames, std::min(available, room));
  if (count == 0) return 0;

  // Whole frames only: every channel plane receives exactly `count` samples
  // for the same frame range, so channels can never be admitted separately.
  for (std::uint64_t f = 0; f < count; ++f) {
    const std::uint64_t frame = offset_frame + f;
    for (std::uint32_t c = 0; c < channels_; ++c) planes_[c].push_back(block.at(frame, c));
  }
  committed_frames_ += count;
  return count;
}

std::uint64_t AudioBuffer::append(const AudioBlock& block) {
  return append_range(block, 0, block.frames, default_reserved_);
}

std::uint64_t AudioBuffer::append(const AudioBlock& block, std::uint64_t max_frames) {
  return append_range(block, 0, std::min<std::uint64_t>(max_frames, block.frames),
                      default_reserved_);
}

std::uint64_t AudioBuffer::append_reserving(const AudioBlock& block,
                                            std::uint64_t reserved_frames) {
  return append_range(block, 0, block.frames, reserved_frames);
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
  out.capacity_frames = capacity_frames_;
  out.input_capacity_frames = capacity_frames_;
  out.buffer_capacity = capacity_frames_;
  out.planes.resize(channels_);
  for (std::uint32_t c = 0; c < channels_; ++c)
    out.planes[c].assign(planes_[c].begin(), planes_[c].end());
  return out;
}

} // namespace rationalclock
