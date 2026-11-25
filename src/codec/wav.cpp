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

