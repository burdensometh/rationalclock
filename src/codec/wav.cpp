#include "rationalclock/wav.hpp"
#include <algorithm>
#include <array>
#include <cmath>
#include <cstring>
#include <fstream>
#include <limits>
#include <sstream>
#include <vector>

namespace rationalclock {
namespace {

void put_u16(std::ostream& out, std::uint16_t v) {
  char b[2]{static_cast<char>(v & 0xff), static_cast<char>((v >> 8) & 0xff)};
  out.write(b, 2);
}
void put_u32(std::ostream& out, std::uint32_t v) {
  char b[4]{static_cast<char>(v & 0xff), static_cast<char>((v >> 8) & 0xff),
            static_cast<char>((v >> 16) & 0xff), static_cast<char>((v >> 24) & 0xff)};
  out.write(b, 4);
}
std::uint16_t get_u16(std::istream& in) {
  unsigned char b[2];
  if (!in.read(reinterpret_cast<char*>(b), 2)) throw Error("truncated WAV u16");
  return static_cast<std::uint16_t>(b[0] | (b[1] << 8));
}
std::uint32_t get_u32(std::istream& in) {
  unsigned char b[4];
  if (!in.read(reinterpret_cast<char*>(b), 4)) throw Error("truncated WAV u32");
  return static_cast<std::uint32_t>(b[0] | (b[1] << 8) | (b[2] << 16) | (b[3] << 24));
}
std::string fourcc(std::istream& in) {
  char b[4];
  if (!in.read(b, 4)) throw Error("truncated WAV tag");
  return {b, 4};
}

// Portable population count for the channel-mask consistency check.
unsigned popcount(std::uint32_t v) {
  unsigned n = 0;
  while (v) { v &= v - 1; ++n; }
  return n;
}

// Sanity guard: a corrupt header must not trigger an unbounded allocation.
constexpr std::uint64_t kMaxDataBytes = 1ull << 32; // 4 GiB

// Standard KSDATAFORMAT_SUBTYPE_PCM GUID (16 bytes).
constexpr unsigned char kPcmGuid[16] = {0x01, 0x00, 0x00, 0x00, 0x00, 0x00,
                                        0x10, 0x00, 0x80, 0x00, 0x00, 0xAA,
                                        0x00, 0x38, 0x9B, 0x71};

struct FormatInfo {
  std::uint16_t format{0};
  std::uint16_t channels{0};
  std::uint32_t rate{0};
  std::uint16_t block_align{0};
  std::uint16_t valid_bits{0};
  std::uint16_t container_bits{0};
  std::uint32_t channel_mask{0};
  bool extensible{false};
};

// Parses a full `fmt ` payload held in `payload` and enforces that the
// declared format is 16-bit PCM, either plain or WAVE_FORMAT_EXTENSIBLE.
// Valid bits, container bits, channel mask and PCM subformat are all cross
// checked so an inconsistent header fails before any sample is decoded.
FormatInfo parse_format(const std::vector<char>& payload) {
  std::istringstream region(std::string(payload.begin(), payload.end()));
  if (payload.size() < 16) throw Error("WAV fmt chunk too small");

  FormatInfo info;
  info.format = get_u16(region);
  info.channels = get_u16(region);
  info.rate = get_u32(region);
  (void)get_u32(region); // average bytes per second; recomputed, not trusted
  info.block_align = get_u16(region);
  info.container_bits = get_u16(region);
  info.valid_bits = info.container_bits;

  if (info.format == kWaveFormatExtensible) {
    // WAVE_FORMAT_EXTENSIBLE requires the full 22-byte extension.
    if (payload.size() < 40) throw Error("WAVE_FORMAT_EXTENSIBLE fmt chunk too small");
    const std::uint16_t cb_size = get_u16(region);
    if (cb_size < 22) throw Error("WAVE_FORMAT_EXTENSIBLE fmt extension too small");
    if (payload.size() < static_cast<std::size_t>(18) + cb_size)
      throw Error("WAVE_FORMAT_EXTENSIBLE fmt extension overruns chunk");
    info.valid_bits = get_u16(region);
    info.channel_mask = get_u32(region);
    std::array<unsigned char, 16> guid{};
    if (!region.read(reinterpret_cast<char*>(guid.data()), 16))
      throw Error("truncated WAVE_FORMAT_EXTENSIBLE subformat");
    if (std::memcmp(guid.data(), kPcmGuid, 16) != 0)
      throw Error("WAVE_FORMAT_EXTENSIBLE subformat is not PCM");
  } else if (payload.size() >= 18 && info.format == kWaveFormatPcm) {
    // Plain PCM may carry a zero cbSize; a non-zero extension is unexpected
    // for plain PCM and indicates a malformed header.
    const std::uint16_t cb_size = get_u16(region);
    if (cb_size != 0) throw Error("WAV fmt extension on non-extensible format");
    if (payload.size() < static_cast<std::size_t>(18) + cb_size)
      throw Error("WAV fmt extension overruns chunk");
  }

  if (!(info.format == kWaveFormatPcm || info.format == kWaveFormatExtensible))
    throw Error("WAV is not PCM");
  info.extensible = info.format == kWaveFormatExtensible;
  if (!info.extensible) {
    info.valid_bits = info.container_bits;
    info.channel_mask = 0;
  }
  if (info.channels == 0) throw Error("WAV channel count must be positive");
  if (info.rate == 0) throw Error("WAV sample rate must be positive");
  if (info.container_bits != 16)
    throw Error("only 16-bit WAV containers are supported");
  if (info.valid_bits != 16)
    throw Error("only 16 valid bits are supported");
  if (info.block_align != info.channels * 2)
    throw Error("WAV block alignment does not match 16-bit channels");
  if (info.extensible && info.channel_mask != 0 &&
      popcount(info.channel_mask) != info.channels)
    throw Error("WAV channel mask does not match channel count");
  return info;
}

} // namespace

std::uint32_t default_channel_mask(std::uint32_t channels) {
  switch (channels) {
  case 1: return 0x4;   // FC
  case 2: return 0x3;   // FL FR
  case 3: return 0x7;   // FL FR FC
  case 4: return 0x33;  // FL FR BL BR
  case 5: return 0x37;  // FL FR FC BL BR
  case 6: return 0x3F;  // 5.1
  case 7: return 0x13F; // 6.1
  case 8: return 0x63F; // 7.1
  default: return 0;
  }
}

std::int16_t quantize_pcm16(float value) {
  if (!std::isfinite(value)) throw Error("cannot quantize non-finite sample");
  const double clipped = std::max(-1.0, std::min(1.0, static_cast<double>(value)));
  if (clipped <= -1.0) return std::numeric_limits<std::int16_t>::min();
  return static_cast<std::int16_t>(std::lrint(clipped * 32767.0));
}

namespace {
void write_wav_impl(const std::string& path, std::uint32_t sample_rate,
                    std::uint32_t channel_mask, const AudioBlock& audio,
                    bool force_extensible) {
  audio.validate();
  if (audio.layout != Layout::Interleaved)
    throw Error("WAV writer requires interleaved audio");
  if (sample_rate == 0) throw Error("WAV sample rate must be positive");
  if (audio.channels == 0) throw Error("WAV channel count must be positive");

  const bool extensible = force_extensible || audio.channels > 2;
  const std::uint32_t mask = extensible ? channel_mask : 0;
  if (extensible && mask != 0) {
    const auto declared = static_cast<unsigned>(popcount(mask));
    if (declared != audio.channels)
      throw Error("WAV channel mask does not match channel count");
  }

  const std::uint32_t block_align = audio.channels * 2;
  const std::uint64_t byte_rate =
      static_cast<std::uint64_t>(sample_rate) * block_align;
  if (byte_rate > std::numeric_limits<std::uint32_t>::max())
    throw Error("WAV byte rate overflows 32 bits");
  const std::uint64_t bytes64 = audio.frames * block_align;
  const std::uint32_t fmt_size = extensible ? 40u : 16u;
  // RIFF payload after the form tag: fmt header+payload, data header+payload.
  const std::uint64_t header_extra = 4 + (8 + fmt_size) + (8);
  if (bytes64 > std::numeric_limits<std::uint32_t>::max() - header_extra)
    throw Error("WAV exceeds RIFF size limit");

  std::ofstream out(path, std::ios::binary | std::ios::trunc);
  if (!out) throw Error("cannot open WAV for writing: " + path);
  out.write("RIFF", 4);
  put_u32(out, static_cast<std::uint32_t>(header_extra + bytes64));
  out.write("WAVE", 4);
  out.write("fmt ", 4);
  put_u32(out, fmt_size);
  put_u16(out, extensible ? kWaveFormatExtensible : kWaveFormatPcm);
  put_u16(out, static_cast<std::uint16_t>(audio.channels));
  put_u32(out, sample_rate);
  put_u32(out, static_cast<std::uint32_t>(byte_rate));
  put_u16(out, static_cast<std::uint16_t>(block_align));
  put_u16(out, 16); // container bits
  if (extensible) {
    put_u16(out, 22); // cbSize
    put_u16(out, 16); // valid bits
    put_u32(out, mask);
    out.write(reinterpret_cast<const char*>(kPcmGuid), 16);
  }
  out.write("data", 4);
  put_u32(out, static_cast<std::uint32_t>(bytes64));
  for (float v : audio.samples)
    put_u16(out, static_cast<std::uint16_t>(quantize_pcm16(v)));
  if (!out) throw Error("WAV write failed: " + path);
}

// Reads a chunk payload of `size` bytes into `out`, insisting the file is
// large enough for it.
void read_payload(std::istream& in, std::uint64_t size, std::vector<char>& out) {
  out.resize(static_cast<std::size_t>(size));
  if (size == 0) return;
  if (!in.read(out.data(), static_cast<std::streamsize>(size)))
    throw Error("truncated WAV chunk");
}
} // namespace

void write_wav_pcm16(const std::string& path, std::uint32_t sample_rate,
                     const AudioBlock& audio) {
  // Legacy byte contract: mono and stereo keep the plain PCM16 layout. Wider
  // blocks gain a WAVE_FORMAT_EXTENSIBLE header with a canonical mask.
  const std::uint32_t mask =
      audio.channels > 2 ? default_channel_mask(audio.channels) : 0;
  write_wav_impl(path, sample_rate, mask, audio, /*force_extensible=*/false);
}

void write_wav_pcm16(const std::string& path, std::uint32_t sample_rate,
                     std::uint32_t channel_mask, const AudioBlock& audio) {
  write_wav_impl(path, sample_rate, channel_mask, audio, /*force_extensible=*/true);
}

void write_wav_extensible(const std::string& path, std::uint32_t sample_rate,
                          const AudioBlock& audio) {
  write_wav_impl(path, sample_rate, default_channel_mask(audio.channels), audio,
                 /*force_extensible=*/true);
}

void write_wav_extensible(const std::string& path, std::uint32_t sample_rate,
                          std::uint32_t channel_mask, const AudioBlock& audio) {
  write_wav_impl(path, sample_rate, channel_mask, audio, /*force_extensible=*/true);
}

void write_wav(const std::string& path, std::uint32_t sample_rate,
               const AudioBlock& audio) {
  write_wav_extensible(path, sample_rate, audio);
}

void write_wav(const std::string& path, std::uint32_t sample_rate,
               std::uint32_t channel_mask, const AudioBlock& audio) {
  write_wav_extensible(path, sample_rate, channel_mask, audio);
}

WavData read_wav(const std::string& path) {
  std::ifstream in(path, std::ios::binary);
  if (!in) throw Error("cannot open WAV: " + path);

  // Establish the file bounds so every chunk can be bounds-checked.
  in.seekg(0, std::ios::end);
  const auto end_pos = in.tellg();
  if (end_pos < 0) throw Error("cannot determine WAV size: " + path);
  const auto file_size = static_cast<std::uint64_t>(end_pos);
  in.seekg(0, std::ios::beg);
  if (!in) throw Error("cannot seek WAV: " + path);

  if (fourcc(in) != "RIFF") throw Error("WAV must be little-endian RIFF");
  const auto riff_size = get_u32(in);
  if (fourcc(in) != "WAVE") throw Error("RIFF form is not WAVE");

  // Honour the RIFF size when it is a sane lower bound inside the file;
  // otherwise fall back to the physical file size. A zero RIFF size is the
  // common streaming convention and means "use the file size".
  std::uint64_t limit = file_size;
  if (riff_size != 0) {
    const std::uint64_t declared_end = 8ull + riff_size;
    if (declared_end <= file_size) limit = declared_end;
  }
  const std::uint64_t body_start = 12; // past "RIFF" + size + "WAVE"

  FormatInfo fmt;
  bool have_fmt = false;
  std::vector<char> data;
  std::uint64_t offset = body_start;

  while (offset + 8 <= limit) {
    in.seekg(static_cast<std::streamoff>(offset), std::ios::beg);
    const auto tag = fourcc(in);
    const auto size = get_u32(in);
    const std::uint64_t payload_at = offset + 8;
    if (payload_at + size > limit)
      throw Error("truncated WAV chunk: " + tag);

    if (tag == "fmt ") {
      if (have_fmt) throw Error("WAV has multiple fmt chunks");
      std::vector<char> payload;
      read_payload(in, size, payload);
      fmt = parse_format(payload);
      have_fmt = true;
    } else if (tag == "data") {
      if (!have_fmt) throw Error("WAV data chunk precedes fmt chunk");
      if (data.size() > kMaxDataBytes - size)
        throw Error("WAV data exceeds supported size");
      std::vector<char> chunk;
      read_payload(in, size, chunk);
      // Payloads are slices of one continuous interleaved stream: appending
      // their bytes in order is exactly frame-wise concatenation, even if a
      // chunk boundary falls mid-frame. Whole-frame validity is enforced on
      // the accumulated buffer below, before any sample is produced.
      data.insert(data.end(), chunk.begin(), chunk.end());
    }
    // Any other tag is an unknown-but-skippable RIFF chunk. It is simply not
    // consumed, which must never prevent a later data chunk from being read.

    offset = payload_at + size;
    if (size & 1) {
      // Consume the pad byte when it is present. A final odd chunk that ends
      // exactly at the file limit is tolerated without a pad byte.
      if (offset < limit) ++offset;
    }
  }

  // Leftover bytes that cannot form another chunk mean the file ended mid
  // header or contains trailing garbage; truncation is an error.
  if (offset < limit) throw Error("truncated WAV chunk header");

  if (!have_fmt) throw Error("WAV is missing fmt chunk");
  // A fmt-only file (no data chunk) is legal and yields an empty stream.
  if (data.size() % fmt.block_align != 0)
    throw Error("WAV data does not contain complete frames");

  const std::uint32_t channels = fmt.channels;
  std::vector<float> samples;
  samples.reserve(data.size() / 2);
  for (std::size_t i = 0; i + 1 < data.size(); i += 2) {
    const auto lo = static_cast<unsigned char>(data[i]);
    const auto hi = static_cast<unsigned char>(data[i + 1]);
    const auto raw = static_cast<std::int16_t>(lo | (hi << 8));
    samples.push_back(raw == std::numeric_limits<std::int16_t>::min()
                          ? -1.0f
                          : raw / 32767.0f);
  }

  WavData out;
  out.sample_rate = fmt.rate;
  out.audio = AudioBlock::interleaved(channels, std::move(samples));
  out.channel_mask = fmt.channel_mask;
  out.valid_bits = fmt.valid_bits;
  out.container_bits = fmt.container_bits;
  out.extensible = fmt.extensible;
  return out;
}

} // namespace rationalclock
