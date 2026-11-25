#pragma once

#include "rationalclock/types.hpp"
#include <cstdint>
#include <string>

namespace rationalclock {

struct WavData {
  std::uint32_t sample_rate{0};
  AudioBlock audio;
};

void write_wav_pcm16(const std::string& path, std::uint32_t sample_rate,
                     const AudioBlock& interleaved);
WavData read_wav(const std::string& path);
std::int16_t quantize_pcm16(float value);

} // namespace rationalclock

