#pragma once

#include "rationalclock/types.hpp"
#include <cstdint>
#include <string>

namespace rationalclock {

// WAVE format tags used by this boundary.
constexpr std::uint16_t kWaveFormatPcm = 0x0001;
constexpr std::uint16_t kWaveFormatExtensible = 0xFFFE;

// Metadata returned by read_wav. `audio` is always interleaved and keeps the
// channel order exactly as stored in the file (no mask-based reordering).
struct WavData {
  std::uint32_t sample_rate{0};
  AudioBlock audio;
  // Extensible channel mask. Zero means "unspecified"; plain PCM has no mask
  // field and therefore reports zero.
  std::uint32_t channel_mask{0};
  std::uint16_t valid_bits{16};
  std::uint16_t container_bits{16};
  bool extensible{false};
};

// Canonical WAVEFORMATEXTENSIBLE mask for a given channel count. Returns zero
// for counts without a conventional speaker layout.
std::uint32_t default_channel_mask(std::uint32_t channels);

// Legacy writer. For mono/stereo it emits the historical plain PCM16 byte
// layout unchanged. For three or more channels it emits
// WAVE_FORMAT_EXTENSIBLE with a canonical channel mask.
void write_wav_pcm16(const std::string& path, std::uint32_t sample_rate,
                     const AudioBlock& interleaved);

// Explicit-mask legacy entry point. Supplying a mask always selects
// WAVE_FORMAT_EXTENSIBLE.
void write_wav_pcm16(const std::string& path, std::uint32_t sample_rate,
                     std::uint32_t channel_mask,
                     const AudioBlock& interleaved);

// Always writes WAVE_FORMAT_EXTENSIBLE 16-bit PCM. The overload without a mask
// derives a canonical mask from the channel count.
void write_wav_extensible(const std::string& path, std::uint32_t sample_rate,
                          const AudioBlock& interleaved);
void write_wav_extensible(const std::string& path, std::uint32_t sample_rate,
                          std::uint32_t channel_mask,
                          const AudioBlock& interleaved);

// Generic extensible writer (alias for write_wav_extensible).
void write_wav(const std::string& path, std::uint32_t sample_rate,
               const AudioBlock& interleaved);
void write_wav(const std::string& path, std::uint32_t sample_rate,
               std::uint32_t channel_mask, const AudioBlock& interleaved);

// Reads plain PCM16 or WAVE_FORMAT_EXTENSIBLE PCM16. All chunks are validated
// and every data chunk is fully read before any samples are produced, so a
// truncated or non-PCM file fails atomically.
WavData read_wav(const std::string& path);
std::int16_t quantize_pcm16(float value);

} // namespace rationalclock
