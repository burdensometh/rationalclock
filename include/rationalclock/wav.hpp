#pragma once

#include "rationalclock/output_ledger.hpp"
#include "rationalclock/types.hpp"
#include <cstdint>
#include <string>
#include <vector>

namespace rationalclock {

struct WavData {
  std::uint32_t sample_rate{0};
  AudioBlock audio;
};

// Header values computed from a single authoritative source.  Frame and byte
// counts are taken verbatim from the ledger, never re-derived from the buffer.
struct WavHeader {
  std::uint32_t sample_rate{0};
  std::uint32_t data_bytes{0};
  std::uint32_t riff_bytes{0};
  std::uint64_t frames{0};
};

// Derives a header from the ledger total.  Throws when the ledger is invalid,
// when the frame total does not match the supplied sample count, or when the
// payload would exceed the RIFF size limit.
WavHeader wav_header_for(const OutputLedger& ledger, std::uint32_t sample_rate,
                         std::uint32_t channels);

void write_wav_pcm16(const std::string& path, std::uint32_t sample_rate,
                     const AudioBlock& interleaved);

// Writes a PCM16 WAV from already-published output frames.  The frame count is
// checked against the ledger before anything is written; the header is then
// produced by wav_header_for and the payload must contain exactly that many
// frames.  This is the only entry point external splices should use so that a
// header and its samples cannot disagree.
void write_wav_pcm16_ledgered(const std::string& path, std::uint32_t sample_rate,
                              const AudioBlock& interleaved, const OutputLedger& ledger);

// Concatenates a sequence of published blocks into one interleaved block while
// checking that each block starts at the ledger's next expected frame.  Returns
// the joined audio; the caller writes it with write_wav_pcm16_ledgered.
AudioBlock concatenate_published(std::uint32_t channels,
                                 const std::vector<AudioBlock>& published,
                                 const OutputLedger& ledger);

WavData read_wav(const std::string& path);
std::int16_t quantize_pcm16(float value);

} // namespace rationalclock
