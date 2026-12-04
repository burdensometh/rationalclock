#include "rationalclock/wav.hpp"
#include <algorithm>
#include <cmath>
#include <cstring>
#include <fstream>
#include <limits>

namespace rationalclock {
namespace {
void put_u16(std::ostream& out, std::uint16_t v) {
  char b[2]{static_cast<char>(v & 0xff), static_cast<char>((v >> 8) & 0xff)}; out.write(b, 2);
}
void put_u32(std::ostream& out, std::uint32_t v) {
  char b[4]{static_cast<char>(v & 0xff), static_cast<char>((v >> 8) & 0xff),
            static_cast<char>((v >> 16) & 0xff), static_cast<char>((v >> 24) & 0xff)}; out.write(b, 4);
}
std::uint16_t get_u16(std::istream& in) {
  unsigned char b[2]; if (!in.read(reinterpret_cast<char*>(b), 2)) throw Error("truncated WAV u16");
  return static_cast<std::uint16_t>(b[0] | (b[1] << 8));
}
std::uint32_t get_u32(std::istream& in) {
  unsigned char b[4]; if (!in.read(reinterpret_cast<char*>(b), 4)) throw Error("truncated WAV u32");
  return static_cast<std::uint32_t>(b[0] | (b[1] << 8) | (b[2] << 16) | (b[3] << 24));
}
std::string fourcc(std::istream& in) { char b[4]; if (!in.read(b, 4)) throw Error("truncated WAV tag"); return {b, 4}; }
}

std::int16_t quantize_pcm16(float value) {
  if (!std::isfinite(value)) throw Error("cannot quantize non-finite sample");
  const double clipped = std::max(-1.0, std::min(1.0, static_cast<double>(value)));
  if (clipped <= -1.0) return std::numeric_limits<std::int16_t>::min();
  return static_cast<std::int16_t>(std::lrint(clipped * 32767.0));
}

void write_wav_pcm16(const std::string& path, std::uint32_t sample_rate,
                     const AudioBlock& audio) {
  audio.validate();
  if (audio.layout != Layout::Interleaved) throw Error("WAV writer requires interleaved audio");
  if (sample_rate == 0) throw Error("WAV sample rate must be positive");
  const std::uint64_t bytes64 = audio.frames * audio.channels * 2;
  if (bytes64 > std::numeric_limits<std::uint32_t>::max() - 36) throw Error("WAV exceeds RIFF size limit");
  const auto bytes = static_cast<std::uint32_t>(bytes64);
  std::ofstream out(path, std::ios::binary | std::ios::trunc);
  if (!out) throw Error("cannot open WAV for writing: " + path);
  out.write("RIFF", 4); put_u32(out, 36 + bytes); out.write("WAVE", 4);
  out.write("fmt ", 4); put_u32(out, 16); put_u16(out, 1);
  put_u16(out, static_cast<std::uint16_t>(audio.channels)); put_u32(out, sample_rate);
  put_u32(out, sample_rate * audio.channels * 2); put_u16(out, static_cast<std::uint16_t>(audio.channels * 2));
  put_u16(out, 16); out.write("data", 4); put_u32(out, bytes);
  for (float v : audio.samples) put_u16(out, static_cast<std::uint16_t>(quantize_pcm16(v)));
  if (!out) throw Error("WAV write failed: " + path);
}

WavHeader wav_header_for(const OutputLedger& ledger, std::uint32_t sample_rate,
                         std::uint32_t channels) {
  ledger.validate();
  if (sample_rate == 0) throw Error("WAV sample rate must be positive");
  if (channels == 0) throw Error("WAV channel count must be positive");
  const std::uint64_t frames = ledger.total_frames();
  const std::uint64_t bytes64 = frames * channels * 2;
  if (bytes64 > std::numeric_limits<std::uint32_t>::max() - 36)
    throw Error("WAV exceeds RIFF size limit");
  WavHeader header;
  header.sample_rate = sample_rate;
  header.frames = frames;
  header.data_bytes = static_cast<std::uint32_t>(bytes64);
  header.riff_bytes = 36 + header.data_bytes;
  return header;
}

void write_wav_pcm16_ledgered(const std::string& path, std::uint32_t sample_rate,
                              const AudioBlock& audio, const OutputLedger& ledger) {
  audio.validate();
  if (audio.layout != Layout::Interleaved) throw Error("WAV writer requires interleaved audio");
  const WavHeader header = wav_header_for(ledger, sample_rate, audio.channels);
  if (audio.frames != header.frames)
    throw Error("WAV payload frame count disagrees with the output ledger");
  std::ofstream out(path, std::ios::binary | std::ios::trunc);
  if (!out) throw Error("cannot open WAV for writing: " + path);
  out.write("RIFF", 4); put_u32(out, header.riff_bytes); out.write("WAVE", 4);
  out.write("fmt ", 4); put_u32(out, 16); put_u16(out, 1);
  put_u16(out, static_cast<std::uint16_t>(audio.channels)); put_u32(out, sample_rate);
  put_u32(out, sample_rate * audio.channels * 2); put_u16(out, static_cast<std::uint16_t>(audio.channels * 2));
  put_u16(out, 16); out.write("data", 4); put_u32(out, header.data_bytes);
  for (float v : audio.samples) put_u16(out, static_cast<std::uint16_t>(quantize_pcm16(v)));
  if (!out) throw Error("WAV write failed: " + path);
}

AudioBlock concatenate_published(std::uint32_t channels,
                                 const std::vector<AudioBlock>& published,
                                 const OutputLedger& ledger) {
  ledger.validate();
  if (channels == 0) throw Error("published concatenation requires channels");
  std::vector<float> samples;
  std::uint64_t expected = 0;
  for (const auto& block : published) {
    block.validate();
    if (block.channels != channels) throw Error("published blocks have mismatched channels");
    if (block.frames != 0 && expected + block.frames > ledger.total_frames())
      throw Error("published blocks exceed the output ledger");
    samples.insert(samples.end(), block.samples.begin(), block.samples.end());
    expected += block.frames;
  }
  if (expected != ledger.total_frames())
    throw Error("published blocks do not cover the output ledger exactly");
  return AudioBlock::interleaved(channels, std::move(samples));
}

WavData read_wav(const std::string& path) {
  std::ifstream in(path, std::ios::binary); if (!in) throw Error("cannot open WAV: " + path);
  if (fourcc(in) != "RIFF") throw Error("WAV must be little-endian RIFF");
  (void)get_u32(in); if (fourcc(in) != "WAVE") throw Error("RIFF form is not WAVE");
  std::uint16_t format = 0, channels = 0, bits = 0; std::uint32_t rate = 0;
  std::vector<char> data;
  while (in.peek() != EOF) {
    const auto tag = fourcc(in); const auto size = get_u32(in);
    if (tag == "fmt ") {
      if (size < 16) throw Error("WAV fmt chunk too small");
      format = get_u16(in); channels = get_u16(in); rate = get_u32(in);
      (void)get_u32(in); (void)get_u16(in); bits = get_u16(in);
      if (size > 16) in.seekg(size - 16, std::ios::cur);
    } else if (tag == "data") {
      data.resize(size); if (!in.read(data.data(), size)) throw Error("truncated WAV data chunk");
    } else in.seekg(size, std::ios::cur);
    if (size & 1) in.seekg(1, std::ios::cur);
  }
  if (format != 1 || bits != 16 || channels == 0 || rate == 0) throw Error("only PCM16 WAV is supported");
  if (data.size() % (channels * 2) != 0) throw Error("WAV data does not contain complete frames");
  std::vector<float> samples; samples.reserve(data.size() / 2);
  for (std::size_t i = 0; i < data.size(); i += 2) {
    auto lo = static_cast<unsigned char>(data[i]); auto hi = static_cast<unsigned char>(data[i + 1]);
    auto raw = static_cast<std::int16_t>(lo | (hi << 8));
    samples.push_back(raw == std::numeric_limits<std::int16_t>::min() ? -1.0f : raw / 32767.0f);
  }
  return WavData{rate, AudioBlock::interleaved(channels, std::move(samples))};
}

} // namespace rationalclock

