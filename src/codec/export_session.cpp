#include "rationalclock/export_session.hpp"

#include "rationalclock/state_codec.hpp"
#include "rationalclock/wav.hpp"

#include <algorithm>
#include <array>
#include <cstring>
#include <filesystem>
#include <fstream>
#include <iomanip>
#include <limits>
#include <sstream>
#include <utility>
#include <vector>

#if defined(__unix__)
#include <fcntl.h>
#include <unistd.h>
#endif

namespace rationalclock {
namespace {

// ---------------------------------------------------------------------------
// SHA-256 (FIPS 180-4), self-contained.
// ---------------------------------------------------------------------------
class Sha256 {
public:
  Sha256() { reset(); }

  void update(const unsigned char* data, std::size_t size) {
    for (std::size_t i = 0; i < size; ++i) {
      buffer_[buffer_len_++] = data[i];
      if (buffer_len_ == 64) {
        process(buffer_.data());
        bit_len_ += 512;
        buffer_len_ = 0;
      }
    }
  }

  std::string hex() const {
    Sha256 copy = *this;
    copy.finalize();
    static const char digits[] = "0123456789abcdef";
    std::string out;
    out.resize(64);
    for (int i = 0; i < 8; ++i) {
      for (int b = 0; b < 4; ++b) {
        const auto byte = static_cast<unsigned char>(copy.hash_[i] >> (24 - 8 * b));
        out[(i * 4 + b) * 2] = digits[byte >> 4];
        out[(i * 4 + b) * 2 + 1] = digits[byte & 0x0f];
      }
    }
    return out;
  }

private:
  std::array<std::uint32_t, 8> hash_{};
  std::array<unsigned char, 64> buffer_{};
  std::size_t buffer_len_{0};
  std::uint64_t bit_len_{0};

  void reset() {
    hash_ = {0x6a09e667u, 0xbb67ae85u, 0x3c6ef372u, 0xa54ff53au,
             0x510e527fu, 0x9b05688cu, 0x1f83d9abu, 0x5be0cd19u};
    buffer_len_ = 0;
    bit_len_ = 0;
  }

  static std::uint32_t rotr(std::uint32_t x, unsigned n) {
    return (x >> n) | (x << (32 - n));
  }

  void process(const unsigned char* p) {
    static const std::array<std::uint32_t, 64> k = {
        0x428a2f98u, 0x71374491u, 0xb5c0fbcfu, 0xe9b5dba5u,
        0x3956c25bu, 0x59f111f1u, 0x923f82a4u, 0xab1c5ed5u,
        0xd807aa98u, 0x12835b01u, 0x243185beu, 0x550c7dc3u,
        0x72be5d74u, 0x80deb1feu, 0x9bdc06a7u, 0xc19bf174u,
        0xe49b69c1u, 0xefbe4786u, 0x0fc19dc6u, 0x240ca1ccu,
        0x2de92c6fu, 0x4a7484aau, 0x5cb0a9dcu, 0x76f988dau,
        0x983e5152u, 0xa831c66du, 0xb00327c8u, 0xbf597fc7u,
        0xc6e00bf3u, 0xd5a79147u, 0x06ca6351u, 0x14292967u,
        0x27b70a85u, 0x2e1b2138u, 0x4d2c6dfcu, 0x53380d13u,
        0x650a7354u, 0x766a0abbu, 0x81c2c92eu, 0x92722c85u,
        0xa2bfe8a1u, 0xa81a664bu, 0xc24b8b70u, 0xc76c51a3u,
        0xd192e819u, 0xd6990624u, 0xf40e3585u, 0x106aa070u,
        0x19a4c116u, 0x1e376c08u, 0x2748774cu, 0x34b0bcb5u,
        0x391c0cb3u, 0x4ed8aa4au, 0x5b9cca4fu, 0x682e6ff3u,
        0x748f82eeu, 0x78a5636fu, 0x84c87814u, 0x8cc70208u,
        0x90befffau, 0xa4506cebu, 0xbef9a3f7u, 0xc67178f2u};
    std::array<std::uint32_t, 64> w{};
    for (int i = 0; i < 16; ++i) {
      w[i] = (static_cast<std::uint32_t>(p[i * 4]) << 24) |
             (static_cast<std::uint32_t>(p[i * 4 + 1]) << 16) |
             (static_cast<std::uint32_t>(p[i * 4 + 2]) << 8) |
             static_cast<std::uint32_t>(p[i * 4 + 3]);
    }
    for (int i = 16; i < 64; ++i) {
      const std::uint32_t s0 = rotr(w[i - 15], 7) ^ rotr(w[i - 15], 18) ^ (w[i - 15] >> 3);
      const std::uint32_t s1 = rotr(w[i - 2], 17) ^ rotr(w[i - 2], 19) ^ (w[i - 2] >> 10);
      w[i] = w[i - 16] + s0 + w[i - 7] + s1;
    }
    auto a = hash_[0], b = hash_[1], c = hash_[2], d = hash_[3];
    auto e = hash_[4], f = hash_[5], g = hash_[6], h = hash_[7];
    for (int i = 0; i < 64; ++i) {
      const std::uint32_t s1 = rotr(e, 6) ^ rotr(e, 11) ^ rotr(e, 25);
      const std::uint32_t ch = (e & f) ^ ((~e) & g);
      const std::uint32_t t1 = h + s1 + ch + k[i] + w[i];
      const std::uint32_t s0 = rotr(a, 2) ^ rotr(a, 13) ^ rotr(a, 22);
      const std::uint32_t maj = (a & b) ^ (a & c) ^ (b & c);
      const std::uint32_t t2 = s0 + maj;
      h = g; g = f; f = e; e = d + t1;
      d = c; c = b; b = a; a = t1 + t2;
    }
    hash_[0] += a; hash_[1] += b; hash_[2] += c; hash_[3] += d;
    hash_[4] += e; hash_[5] += f; hash_[6] += g; hash_[7] += h;
  }

  void finalize() {
    const std::uint64_t total_bits = bit_len_ + static_cast<std::uint64_t>(buffer_len_) * 8;
    buffer_[buffer_len_] = 0x80;
    for (std::size_t i = buffer_len_ + 1; i < 64; ++i) buffer_[i] = 0;
    if (buffer_len_ >= 56) {
      process(buffer_.data());
      buffer_.fill(0);
    }
    for (int i = 0; i < 8; ++i)
      buffer_[63 - i] = static_cast<unsigned char>((total_bits >> (8 * i)) & 0xffu);
    process(buffer_.data());
  }
};

// ---------------------------------------------------------------------------
// Base64 (used to embed the multi-line source state text in one checkpoint line)
// ---------------------------------------------------------------------------
std::string base64_encode(const unsigned char* data, std::size_t size) {
  static const char alphabet[] =
      "ABCDEFGHIJKLMNOPQRSTUVWXYZabcdefghijklmnopqrstuvwxyz0123456789+/";
  std::string out;
  out.reserve(((size + 2) / 3) * 4);
  for (std::size_t i = 0; i < size; i += 3) {
    const std::uint32_t v = static_cast<std::uint32_t>(data[i]) << 16 |
                             (i + 1 < size ? static_cast<std::uint32_t>(data[i + 1]) << 8 : 0) |
                             (i + 2 < size ? static_cast<std::uint32_t>(data[i + 2]) : 0);
    out.push_back(alphabet[(v >> 18) & 63]);
    out.push_back(alphabet[(v >> 12) & 63]);
    out.push_back(i + 1 < size ? alphabet[(v >> 6) & 63] : '=');
    out.push_back(i + 2 < size ? alphabet[v & 63] : '=');
  }
  return out;
}

std::string base64_decode(const std::string& text) {
  static int table[256];
  static const bool initialized = [] {
    for (auto& x : table) x = -1;
    const std::string alphabet =
        "ABCDEFGHIJKLMNOPQRSTUVWXYZabcdefghijklmnopqrstuvwxyz0123456789+/";
    for (int i = 0; i < 64; ++i) table[static_cast<unsigned char>(alphabet[i])] = i;
    return true;
  }();
  (void)initialized;
  std::string out;
  std::uint32_t accum = 0;
  int bits = 0;
  for (char ch : text) {
    if (ch == '=') break;
    const int v = table[static_cast<unsigned char>(ch)];
    if (v < 0) throw Error("checkpoint base64 contains invalid character");
    accum = (accum << 6) | static_cast<std::uint32_t>(v);
    bits += 6;
    if (bits >= 8) {
      bits -= 8;
      out.push_back(static_cast<char>((accum >> bits) & 0xffu));
    }
  }
  return out;
}

// ---------------------------------------------------------------------------
// File / byte helpers
// ---------------------------------------------------------------------------
void put_u32_le(std::ostream& out, std::uint32_t v) {
  char b[4]{static_cast<char>(v & 0xffu), static_cast<char>((v >> 8) & 0xffu),
            static_cast<char>((v >> 16) & 0xffu), static_cast<char>((v >> 24) & 0xffu)};
  out.write(b, 4);
}

std::string make_wav_header(const ExportSessionConfig& c, std::uint32_t riff_size,
                            std::uint32_t data_size) {
  std::string h;
  h.reserve(44);
  auto append_tag = [&](const char tag[4]) { h.append(tag, 4); };
  append_tag("RIFF");
  {
    char b[4]{static_cast<char>(riff_size & 0xffu), static_cast<char>((riff_size >> 8) & 0xffu),
              static_cast<char>((riff_size >> 16) & 0xffu),
              static_cast<char>((riff_size >> 24) & 0xffu)};
    h.append(b, 4);
  }
  append_tag("WAVE");
  append_tag("fmt ");
  {
    const std::uint32_t fmt_size = 16;
    char b[4]{static_cast<char>(fmt_size & 0xffu), static_cast<char>((fmt_size >> 8) & 0xffu),
              static_cast<char>((fmt_size >> 16) & 0xffu),
              static_cast<char>((fmt_size >> 24) & 0xffu)};
    h.append(b, 4);
  }
  h.push_back(static_cast<char>(1)); h.push_back(static_cast<char>(0));           // PCM format
  h.push_back(static_cast<char>(c.channels & 0xffu));                              // channels
  h.push_back(static_cast<char>((c.channels >> 8) & 0xffu));
  {
    const std::uint32_t rate = c.sample_rate;
    char b[4]{static_cast<char>(rate & 0xffu), static_cast<char>((rate >> 8) & 0xffu),
              static_cast<char>((rate >> 16) & 0xffu),
              static_cast<char>((rate >> 24) & 0xffu)};
    h.append(b, 4);
  }
  {
    const std::uint32_t byte_rate = c.sample_rate * c.channels * 2u;
    char b[4]{static_cast<char>(byte_rate & 0xffu), static_cast<char>((byte_rate >> 8) & 0xffu),
              static_cast<char>((byte_rate >> 16) & 0xffu),
              static_cast<char>((byte_rate >> 24) & 0xffu)};
    h.append(b, 4);
  }
  h.push_back(static_cast<char>(c.channels * 2u & 0xffu));                         // block align
  h.push_back(static_cast<char>((c.channels * 2u >> 8) & 0xffu));
  h.push_back(static_cast<char>(16)); h.push_back(static_cast<char>(0));           // bits per sample
  append_tag("data");
  {
    char b[4]{static_cast<char>(data_size & 0xffu), static_cast<char>((data_size >> 8) & 0xffu),
              static_cast<char>((data_size >> 16) & 0xffu),
              static_cast<char>((data_size >> 24) & 0xffu)};
    h.append(b, 4);
  }
  if (h.size() != 44) throw Error("internal WAV header size mismatch");
  return h;
}

std::string read_file_bytes(const std::string& path) {
  std::ifstream in(path, std::ios::binary);
  if (!in) throw Error("cannot open file: " + path);
  std::ostringstream buffer;
  buffer << in.rdbuf();
  if (in.bad()) throw Error("failed reading file: " + path);
  return buffer.str();
}

std::string hash_file_range_hex(const std::string& path, std::uint64_t offset,
                                std::uint64_t length) {
  std::ifstream in(path, std::ios::binary);
  if (!in) throw Error("cannot open file for hashing: " + path);
  in.seekg(static_cast<std::streamoff>(offset));
  if (!in) throw Error("cannot seek file for hashing: " + path);
  Sha256 hash;
  std::vector<char> chunk(1 << 16);
  std::uint64_t remaining = length;
  while (remaining > 0) {
    const auto want = static_cast<std::streamsize>(std::min<std::uint64_t>(chunk.size(), remaining));
    in.read(chunk.data(), want);
    const auto got = static_cast<std::uint64_t>(in.gcount());
    if (got == 0) throw Error("unexpected end while hashing: " + path);
    hash.update(reinterpret_cast<const unsigned char*>(chunk.data()), static_cast<std::size_t>(got));
    remaining -= got;
    if (got < static_cast<std::uint64_t>(want)) break;
  }
  if (in.bad()) throw Error("hash read failed: " + path);
  return hash.hex();
}

#if defined(__unix__)
void best_effort_sync_path(const std::string& path) {
  const int fd = ::open(path.c_str(), O_RDONLY);
  if (fd >= 0) {
    (void)::fsync(fd);
    ::close(fd);
  }
}
void best_effort_sync_directory(const std::string& directory) {
  const std::string dir = directory.empty() ? "." : directory;
  const int fd = ::open(dir.c_str(), O_RDONLY | O_DIRECTORY);
  if (fd >= 0) {
    (void)::fsync(fd);
    ::close(fd);
  }
}
#else
void best_effort_sync_path(const std::string&) {}
void best_effort_sync_directory(const std::string&) {}
#endif

void write_checkpoint_atomic(const std::string& checkpoint_path, const std::string& content) {
  const std::string tmp_path = checkpoint_path + ".tmp";
  {
    std::ofstream out(tmp_path, std::ios::binary | std::ios::trunc);
    if (!out) throw Error("cannot create checkpoint temporary file: " + tmp_path);
    out.write(content.data(), static_cast<std::streamsize>(content.size()));
    out.flush();
    if (!out) throw Error("checkpoint write failed: " + checkpoint_path);
  }
  best_effort_sync_path(tmp_path);
  std::error_code ec;
  std::filesystem::rename(tmp_path, checkpoint_path, ec);
  if (ec) {
    std::error_code remove_ec;
    std::filesystem::remove(tmp_path, remove_ec);
    throw Error("cannot atomically replace checkpoint " + checkpoint_path + ": " + ec.message());
  }
  best_effort_sync_directory(std::filesystem::path(checkpoint_path).parent_path().string());
}

// ---------------------------------------------------------------------------
// Checkpoint text codec
// ---------------------------------------------------------------------------
constexpr const char* CKPT_MAGIC = "RATIONALCLOCK_EXPORT_CKPT";
constexpr const char* CKPT_CHECKSUM_KEY = "ckpt_sha256=";

std::string serialize_checkpoint(const ExportCheckpoint& c) {
  std::ostringstream out;
  out << CKPT_MAGIC << "\nversion=" << c.version << '\n';
  out << "wav=" << c.wav_path << '\n';
  const ExportSessionConfig& q = c.config;
  out << "channels=" << q.channels << '\n';
  out << "sample_rate=" << q.sample_rate << '\n';
  out << "input_hz=" << q.source_rate.input_hz << '\n';
  out << "output_hz=" << q.source_rate.output_hz << '\n';
  out << "taps=" << q.kernel.taps << '\n';
  out << "phases=" << q.kernel.phases << '\n';
  out << std::setprecision(17) << "cutoff=" << q.kernel.cutoff << '\n';
  out << "window=" << (q.kernel.window == WindowKind::Hann ? "hann" : "blackman") << '\n';
  out << "source_identity=" << q.source_identity << '\n';
  const std::string state_b64 = base64_encode(
      reinterpret_cast<const unsigned char*>(c.source_state_text.data()), c.source_state_text.size());
  out << "source_state_b64=" << state_b64 << '\n';
  out << "source_state_sha256=" << c.source_state_sha256 << '\n';
  out << "committed_frames=" << c.committed_frames << '\n';
  out << "committed_pcm_bytes=" << c.committed_pcm_bytes << '\n';
  out << "prefix_sha256=" << c.prefix_sha256 << '\n';
  out << "segments=" << c.ledger.size() << '\n';
  for (const ExportSegment& s : c.ledger) {
    out << "seg=" << s.index << ',' << s.first_frame << ',' << s.frame_count << ','
        << s.pcm_offset << ',' << s.pcm_bytes << ',' << s.pcm_sha256 << '\n';
  }
  out << "sealed=" << (c.sealed ? 1 : 0) << '\n';
  const std::string body = out.str();
  const std::string digest = sha256_hex(body.data(), body.size());
  return body + CKPT_CHECKSUM_KEY + digest + '\n';
}

std::uint64_t parse_u64_strict(const std::string& value, const std::string& key) {
  std::istringstream in(value);
  std::uint64_t out = 0;
  in >> out;
  if (!in || in.peek() != EOF) throw Error("invalid checkpoint number for key " + key + ": " + value);
  return out;
}

double parse_double_strict(const std::string& value, const std::string& key) {
  std::istringstream in(value);
  double out = 0.0;
  in >> out;
  if (!in || in.peek() != EOF) throw Error("invalid checkpoint number for key " + key + ": " + value);
  return out;
}

std::vector<std::string> split_csv(const std::string& text) {
  std::vector<std::string> parts;
  std::string part;
  for (char ch : text) {
    if (ch == ',') { parts.push_back(part); part.clear(); }
    else part.push_back(ch);
  }
  parts.push_back(part);
  return parts;
}

ExportCheckpoint parse_checkpoint_text(const std::string& text) {
  const std::string checksum_key = CKPT_CHECKSUM_KEY;
  const std::size_t checksum_pos = text.rfind(checksum_key);
  if (checksum_pos == std::string::npos) throw Error("export checkpoint is missing its checksum line");
  std::string stored = text.substr(checksum_pos + checksum_key.size());
  while (!stored.empty() && (stored.back() == '\n' || stored.back() == '\r' || stored.back() == ' '))
    stored.pop_back();
  if (stored.size() != 64) throw Error("export checkpoint checksum is malformed");
  const std::string payload = text.substr(0, checksum_pos);
  if (sha256_hex(payload.data(), payload.size()) != stored)
    throw Error("export checkpoint checksum mismatch: checkpoint is corrupted or a write was torn");

  std::istringstream in(text);
  std::string line;
  if (!std::getline(in, line) || line != CKPT_MAGIC)
    throw Error("export checkpoint magic mismatch");

  ExportCheckpoint c;
  std::vector<ExportSegment> segments;
  std::uint64_t declared_segments = std::numeric_limits<std::uint64_t>::max();
  bool seen_version = false, seen_wav = false, seen_channels = false, seen_rate = false;
  bool seen_in = false, seen_out = false, seen_taps = false, seen_phases = false;
  bool seen_cutoff = false, seen_window = false, seen_identity = false;
  bool seen_state_b64 = false, seen_state_fp = false, seen_frames = false;
  bool seen_bytes = false, seen_prefix = false, seen_segments = false, seen_sealed = false;

  while (std::getline(in, line)) {
    if (line.empty()) continue;
    if (line.rfind(checksum_key, 0) == 0) break;
    const std::size_t eq = line.find('=');
    if (eq == std::string::npos) throw Error("export checkpoint line lacks '=': " + line);
    const std::string key = line.substr(0, eq);
    const std::string value = line.substr(eq + 1);
    if (key == "version") {
      c.version = static_cast<std::uint32_t>(parse_u64_strict(value, key));
      seen_version = true;
    } else if (key == "wav") { c.wav_path = value; seen_wav = true; }
    else if (key == "channels") { c.config.channels = static_cast<std::uint32_t>(parse_u64_strict(value, key)); seen_channels = true; }
    else if (key == "sample_rate") { c.config.sample_rate = static_cast<std::uint32_t>(parse_u64_strict(value, key)); seen_rate = true; }
    else if (key == "input_hz") { c.config.source_rate.input_hz = static_cast<std::uint32_t>(parse_u64_strict(value, key)); seen_in = true; }
    else if (key == "output_hz") { c.config.source_rate.output_hz = static_cast<std::uint32_t>(parse_u64_strict(value, key)); seen_out = true; }
    else if (key == "taps") { c.config.kernel.taps = static_cast<std::uint32_t>(parse_u64_strict(value, key)); seen_taps = true; }
    else if (key == "phases") { c.config.kernel.phases = static_cast<std::uint32_t>(parse_u64_strict(value, key)); seen_phases = true; }
    else if (key == "cutoff") { c.config.kernel.cutoff = parse_double_strict(value, key); seen_cutoff = true; }
    else if (key == "window") {
      if (value == "hann") c.config.kernel.window = WindowKind::Hann;
      else if (value == "blackman") c.config.kernel.window = WindowKind::Blackman;
      else throw Error("unknown kernel window in checkpoint: " + value);
      seen_window = true;
    } else if (key == "source_identity") { c.config.source_identity = value; seen_identity = true; }
    else if (key == "source_state_b64") { c.source_state_text = base64_decode(value); seen_state_b64 = true; }
    else if (key == "source_state_sha256") { c.source_state_sha256 = value; seen_state_fp = true; }
    else if (key == "committed_frames") { c.committed_frames = parse_u64_strict(value, key); seen_frames = true; }
    else if (key == "committed_pcm_bytes") { c.committed_pcm_bytes = parse_u64_strict(value, key); seen_bytes = true; }
    else if (key == "prefix_sha256") { c.prefix_sha256 = value; seen_prefix = true; }
    else if (key == "segments") { declared_segments = parse_u64_strict(value, key); seen_segments = true; }
    else if (key == "sealed") {
      if (value == "0") c.sealed = false;
      else if (value == "1") c.sealed = true;
      else throw Error("invalid sealed flag in checkpoint: " + value);
      seen_sealed = true;
    } else if (key == "seg") {
      const auto parts = split_csv(value);
      if (parts.size() != 6) throw Error("malformed ledger segment line: " + line);
      ExportSegment seg;
      seg.index = parse_u64_strict(parts[0], "seg.index");
      seg.first_frame = parse_u64_strict(parts[1], "seg.first_frame");
      seg.frame_count = parse_u64_strict(parts[2], "seg.frame_count");
      seg.pcm_offset = parse_u64_strict(parts[3], "seg.pcm_offset");
      seg.pcm_bytes = parse_u64_strict(parts[4], "seg.pcm_bytes");
      seg.pcm_sha256 = parts[5];
      segments.push_back(seg);
    }
    // Unknown keys are tolerated so newer writers can add annotations.
  }

  const bool all_seen = seen_version && seen_wav && seen_channels && seen_rate && seen_in &&
                        seen_out && seen_taps && seen_phases && seen_cutoff && seen_window &&
                        seen_identity && seen_state_b64 && seen_state_fp && seen_frames &&
                        seen_bytes && seen_prefix && seen_segments && seen_sealed;
  if (!all_seen) throw Error("export checkpoint is missing required fields");
  if (c.version != 1) throw Error("unsupported export checkpoint version: " + std::to_string(c.version));
  if (declared_segments != segments.size())
    throw Error("checkpoint segment count does not match ledger entries");
  if (c.source_state_sha256.size() != 64 || c.prefix_sha256.size() != 64)
    throw Error("checkpoint digest field malformed");
  if (sha256_hex(c.source_state_text) != c.source_state_sha256)
    throw Error("checkpoint source state identity mismatch");

  c.config.validate();
  const std::uint64_t frame_bytes = static_cast<std::uint64_t>(c.config.channels) * 2u;
  if (c.committed_frames > std::numeric_limits<std::uint64_t>::max() / frame_bytes)
    throw Error("checkpoint committed frame count overflow");
  if (c.committed_pcm_bytes != c.committed_frames * frame_bytes)
    throw Error("checkpoint committed PCM bytes are not frame aligned");

  std::uint64_t expect_frame = 0;
  std::uint64_t expect_bytes = 0;
  for (std::size_t i = 0; i < segments.size(); ++i) {
    const ExportSegment& s = segments[i];
    if (s.index != i) throw Error("ledger segment index out of order");
    if (s.first_frame != expect_frame) throw Error("ledger frame range is not contiguous");
    if (s.pcm_offset != expect_bytes) throw Error("ledger byte range is not contiguous");
    if (s.frame_count == 0) throw Error("ledger contains an empty segment");
    if (s.pcm_bytes != s.frame_count * frame_bytes) throw Error("ledger segment not frame aligned");
    if (s.pcm_sha256.size() != 64) throw Error("ledger segment digest malformed");
    expect_frame += s.frame_count;
    expect_bytes += s.pcm_bytes;
  }
  if (expect_frame != c.committed_frames || expect_bytes != c.committed_pcm_bytes)
    throw Error("ledger totals do not match committed counts");

  c.ledger = std::move(segments);
  return c;
}

void verify_wav_header(const char header[44], const ExportSessionConfig& config, bool sealed,
                        std::uint64_t committed_bytes) {
  auto tag = [&](std::size_t off) -> std::string { return {header + off, 4}; };
  auto u16 = [&](std::size_t off) -> std::uint16_t {
    return static_cast<std::uint16_t>(static_cast<unsigned char>(header[off]) |
                                      (static_cast<unsigned char>(header[off + 1]) << 8));
  };
  auto u32 = [&](std::size_t off) -> std::uint32_t {
    return static_cast<std::uint32_t>(static_cast<unsigned char>(header[off])) |
           (static_cast<std::uint32_t>(static_cast<unsigned char>(header[off + 1])) << 8) |
           (static_cast<std::uint32_t>(static_cast<unsigned char>(header[off + 2])) << 16) |
           (static_cast<std::uint32_t>(static_cast<unsigned char>(header[off + 3])) << 24);
  };
  if (tag(0) != "RIFF" || tag(8) != "WAVE" || tag(12) != "fmt " || tag(36) != "data")
    throw Error("WAV prefix is not a RIFF/WAVE PCM file");
  if (u32(16) < 16 || u16(20) != 1) throw Error("WAV prefix is not PCM format");
  if (u16(22) != config.channels) throw Error("WAV header channel count does not match checkpoint");
  if (u32(24) != config.sample_rate) throw Error("WAV header sample rate does not match checkpoint");
  if (u16(34) != 16) throw Error("WAV header is not PCM16");
  if (sealed) {
    if (u32(40) != committed_bytes) throw Error("sealed WAV data length does not match ledger");
    if (u32(4) != 36u + static_cast<std::uint32_t>(committed_bytes))
      throw Error("sealed WAV RIFF length does not match ledger");
  }
}

} // namespace

// ---------------------------------------------------------------------------
// ExportSessionConfig
// ---------------------------------------------------------------------------
void ExportSessionConfig::validate() const {
  if (channels == 0 || channels > 64) throw Error("export channels must be in 1..64");
  if (sample_rate == 0 || sample_rate > 768000) throw Error("export sample rate must be in 1..768000");
  source_rate.validate();
  kernel.validate();
  if (source_identity.find('\n') != std::string::npos ||
      source_identity.find('\r') != std::string::npos)
    throw Error("source identity must be a single line");
}

bool ExportSessionConfig::matches(const ExportSessionConfig& other, std::string* mismatch) const {
  bool ok = true;
  auto check = [&](bool equal, const char* name) {
    if (!equal) {
      ok = false;
      if (mismatch) {
        *mismatch += name;
        *mismatch += ' ';
      }
    }
  };
  check(channels == other.channels, "channels");
  check(sample_rate == other.sample_rate, "sample_rate");
  check(source_rate.input_hz == other.source_rate.input_hz, "input_hz");
  check(source_rate.output_hz == other.source_rate.output_hz, "output_hz");
  check(kernel.taps == other.kernel.taps, "kernel_taps");
  check(kernel.phases == other.kernel.phases, "kernel_phases");
  check(kernel.cutoff == other.kernel.cutoff, "kernel_cutoff");
  check(kernel.window == other.kernel.window, "kernel_window");
  check(source_identity == other.source_identity, "source_identity");
  return ok;
}

// ---------------------------------------------------------------------------
// Public digest helpers
// ---------------------------------------------------------------------------
std::string sha256_hex(const void* data, std::size_t size) {
  Sha256 hash;
  hash.update(static_cast<const unsigned char*>(data), size);
  return hash.hex();
}

std::string sha256_hex(const std::string& bytes) {
  return sha256_hex(static_cast<const void*>(bytes.data()), bytes.size());
}

std::string sha256_file_hex(const std::string& path) {
  std::ifstream in(path, std::ios::binary);
  if (!in) throw Error("cannot open file for hashing: " + path);
  Sha256 hash;
  std::vector<char> chunk(1 << 16);
  while (in) {
    in.read(chunk.data(), static_cast<std::streamsize>(chunk.size()));
    const auto got = static_cast<std::size_t>(in.gcount());
    if (got != 0) hash.update(reinterpret_cast<const unsigned char*>(chunk.data()), got);
  }
  if (in.bad()) throw Error("hash read failed: " + path);
  return hash.hex();
}

// ---------------------------------------------------------------------------
// WavExportSession (PImpl)
// ---------------------------------------------------------------------------
struct WavExportSession::Impl {
  std::string wav_path;
  std::string checkpoint_path;
  ExportCheckpoint checkpoint;
  std::fstream wav;
  Sha256 prefix_hash;
  std::string pending_pcm;
  std::uint64_t pending_frames{0};

  std::uint32_t frame_bytes() const { return checkpoint.config.channels * 2u; }
};

WavExportSession::WavExportSession() = default;
WavExportSession::~WavExportSession() { delete impl_; }
WavExportSession::WavExportSession(WavExportSession&& other) noexcept : impl_(other.impl_) {
  other.impl_ = nullptr;
}
WavExportSession& WavExportSession::operator=(WavExportSession&& other) noexcept {
  if (this != &other) {
    delete impl_;
    impl_ = other.impl_;
    other.impl_ = nullptr;
  }
  return *this;
}

WavExportSession WavExportSession::create(const std::string& wav_path,
                                           const std::string& checkpoint_path,
                                           const ExportSessionConfig& config,
                                           const StreamState& initial_source_state) {
  config.validate();
  if (initial_source_state.version != 2)
    throw Error("export session requires a version-2 source state");
  const std::string state_text = encode_state_v2(initial_source_state);

  std::error_code ec;
  if (std::filesystem::exists(checkpoint_path, ec))
    throw Error("export checkpoint already exists: " + checkpoint_path +
                " (refusing to overwrite; use WavExportSession::resume)");

  WavExportSession session;
  session.impl_ = new Impl;
  Impl& d = *session.impl_;
  d.wav_path = wav_path;
  d.checkpoint_path = checkpoint_path;
  d.checkpoint.wav_path = wav_path;
  d.checkpoint.config = config;
  d.checkpoint.version = 1;
  d.checkpoint.sealed = false;
  d.checkpoint.source_state_text = state_text;
  d.checkpoint.source_state_sha256 = sha256_hex(state_text);
  d.checkpoint.committed_frames = 0;
  d.checkpoint.committed_pcm_bytes = 0;

  const std::string header = make_wav_header(config, 0, 0);
  d.wav.open(wav_path, std::ios::binary | std::ios::in | std::ios::out | std::ios::trunc);
  if (!d.wav) throw Error("cannot open WAV for export: " + wav_path);
  d.wav.write(header.data(), static_cast<std::streamsize>(header.size()));
  d.wav.flush();
  if (!d.wav) throw Error("cannot write WAV header: " + wav_path);

  d.prefix_hash.update(reinterpret_cast<const unsigned char*>(header.data()), header.size());
  d.checkpoint.prefix_sha256 = d.prefix_hash.hex();
  write_checkpoint_atomic(checkpoint_path, serialize_checkpoint(d.checkpoint));
  best_effort_sync_path(wav_path);
  return session;
}

WavExportSession WavExportSession::resume(const std::string& wav_path,
                                         const std::string& checkpoint_path,
                                         const ExportSessionConfig& expected_config) {
  expected_config.validate();
  const std::string checkpoint_text = read_file_bytes(checkpoint_path);
  ExportCheckpoint cp = parse_checkpoint_text(checkpoint_text);

  std::string mismatch;
  if (!cp.config.matches(expected_config, &mismatch))
    throw Error("export session source/config mismatch; refusing to resume without touching files:\n  " +
                mismatch);

  // Cross-bind the embedded source state to the checkpoint's committed counts
  // and configuration.
  StreamState bound_state;
  try {
    bound_state = decode_state(cp.source_state_text);
  } catch (const std::exception& e) {
    throw Error(std::string("checkpoint embedded source state is invalid: ") + e.what());
  }
  if (bound_state.version != 2) throw Error("checkpoint source state is not version 2");
  if (bound_state.emitted_frames != cp.committed_frames)
    throw Error("checkpoint source emitted count " + std::to_string(bound_state.emitted_frames) +
                " != committed frames " + std::to_string(cp.committed_frames));
  if (bound_state.buffer.channels != cp.config.channels ||
      bound_state.timeline.rate.input_hz != cp.config.source_rate.input_hz ||
      bound_state.timeline.rate.output_hz != cp.config.source_rate.output_hz ||
      bound_state.kernel.taps != cp.config.kernel.taps ||
      bound_state.kernel.phases != cp.config.kernel.phases ||
      bound_state.kernel.window != cp.config.kernel.window ||
      bound_state.kernel.cutoff != cp.config.kernel.cutoff)
    throw Error("checkpoint embedded source state does not match bound configuration");

  std::error_code ec;
  const std::uint64_t file_size = std::filesystem::file_size(wav_path, ec);
  if (ec) throw Error("cannot stat WAV " + wav_path + ": " + ec.message());
  const std::uint64_t committed_prefix = 44 + cp.committed_pcm_bytes;
  if (file_size < committed_prefix)
    throw Error("WAV file is shorter than the checkpoint committed prefix; refusing to resume");

  // Read-only verification: structural header + whole committed prefix digest.
  std::ifstream in(wav_path, std::ios::binary);
  if (!in) throw Error("cannot open WAV for verification: " + wav_path);
  char header[44];
  in.read(header, sizeof(header));
  if (!in) throw Error("truncated WAV header: " + wav_path);
  verify_wav_header(header, cp.config, cp.sealed, cp.committed_pcm_bytes);

  Sha256 verify_hash;
  Sha256 prefix_hash;
  verify_hash.update(reinterpret_cast<const unsigned char*>(header), sizeof(header));
  prefix_hash.update(reinterpret_cast<const unsigned char*>(header), sizeof(header));

  std::vector<char> chunk(1 << 16);
  std::uint64_t remaining = cp.committed_pcm_bytes;
  while (remaining > 0) {
    const auto want = static_cast<std::streamsize>(std::min<std::uint64_t>(chunk.size(), remaining));
    in.read(chunk.data(), want);
    const auto got = static_cast<std::uint64_t>(in.gcount());
    if (got == 0) throw Error("truncated committed WAV data prefix");
    verify_hash.update(reinterpret_cast<const unsigned char*>(chunk.data()), static_cast<std::size_t>(got));
    prefix_hash.update(reinterpret_cast<const unsigned char*>(chunk.data()), static_cast<std::size_t>(got));
    remaining -= got;
    if (got < static_cast<std::uint64_t>(want)) break;
  }
  if (verify_hash.hex() != cp.prefix_sha256)
    throw Error("WAV file prefix checksum does not match checkpoint; file was modified or corrupted; "
                "refusing to resume");

  // Verify every ledger segment against its exact file region.
  for (const ExportSegment& seg : cp.ledger) {
    const std::uint64_t region_start = 44 + seg.pcm_offset;
    if (region_start + seg.pcm_bytes > file_size)
      throw Error("ledger segment " + std::to_string(seg.index) + " extends beyond WAV file");
    in.clear();
    in.seekg(static_cast<std::streamoff>(region_start));
    std::string region(static_cast<std::size_t>(seg.pcm_bytes), '\0');
    in.read(&region[0], static_cast<std::streamsize>(seg.pcm_bytes));
    if (!in) throw Error("cannot read ledger segment " + std::to_string(seg.index));
    if (sha256_hex(region) != seg.pcm_sha256)
      throw Error("ledger segment " + std::to_string(seg.index) + " checksum mismatch; refusing to resume");
  }
  in.close();

  // Every binding verified. Only now mutate the file: drop the uncommitted tail
  // so the write position is exactly a committed complete-frame boundary.
  std::filesystem::resize_file(wav_path, static_cast<std::uintmax_t>(committed_prefix), ec);
  if (ec) throw Error("cannot truncate uncommitted WAV tail: " + ec.message());

  WavExportSession session;
  session.impl_ = new Impl;
  Impl& d = *session.impl_;
  d.wav_path = wav_path;
  d.checkpoint_path = checkpoint_path;
  d.checkpoint = std::move(cp);
  d.prefix_hash = prefix_hash;
  d.wav.open(wav_path, std::ios::binary | std::ios::in | std::ios::out);
  if (!d.wav) throw Error("cannot reopen WAV for resume: " + wav_path);
  d.wav.seekp(static_cast<std::streamoff>(committed_prefix));
  if (!d.wav) throw Error("cannot seek WAV to committed frame boundary");
  return session;
}

std::uint64_t WavExportSession::write(const AudioBlock& block) {
  Impl& d = *impl_;
  if (d.checkpoint.sealed) throw Error("cannot write PCM to a sealed export session");
  block.validate();
  if (block.layout != Layout::Interleaved) throw Error("WAV export session requires interleaved audio");
  if (block.channels != d.checkpoint.config.channels)
    throw Error("export block channel count does not match session configuration");
  if (block.samples.size() > std::numeric_limits<std::size_t>::max() / 2)
    throw Error("PCM byte buffer overflow");

  const std::uint64_t first_frame = d.checkpoint.committed_frames + d.pending_frames;
  std::string bytes;
  bytes.resize(block.samples.size() * 2);
  std::size_t pos = 0;
  for (std::uint64_t f = 0; f < block.frames; ++f) {
    for (std::uint32_t c = 0; c < block.channels; ++c) {
      const std::int16_t sample = quantize_pcm16(block.at(f, c));
      bytes[pos++] = static_cast<char>(static_cast<std::uint16_t>(sample) & 0xffu);
      bytes[pos++] = static_cast<char>((static_cast<std::uint16_t>(sample) >> 8) & 0xffu);
    }
  }
  d.wav.write(bytes.data(), static_cast<std::streamsize>(bytes.size()));
  if (!d.wav) throw Error("WAV PCM write failed: " + d.wav_path);
  d.pending_pcm.append(bytes);
  d.pending_frames += block.frames;
  return first_frame;
}

void WavExportSession::commit(const StreamState& source_state) {
  Impl& d = *impl_;
  if (d.checkpoint.sealed) throw Error("cannot commit a sealed export session");

  const std::string state_text = encode_state_v2(source_state);
  const std::uint64_t frames_after = d.checkpoint.committed_frames + d.pending_frames;
  if (source_state.emitted_frames != frames_after)
    throw Error("export checkpoint binding refused: source emitted_frames=" +
                std::to_string(source_state.emitted_frames) + " but committed+pending frames=" +
                std::to_string(frames_after));

  d.wav.flush();
  if (!d.wav) throw Error("WAV flush failed: " + d.wav_path);

  if (!d.pending_pcm.empty()) {
    ExportSegment segment;
    segment.index = d.checkpoint.ledger.size();
    segment.first_frame = d.checkpoint.committed_frames;
    segment.frame_count = d.pending_frames;
    segment.pcm_offset = d.checkpoint.committed_pcm_bytes;
    segment.pcm_bytes = d.pending_pcm.size();
    segment.pcm_sha256 = sha256_hex(d.pending_pcm);
    d.checkpoint.ledger.push_back(segment);

    d.prefix_hash.update(reinterpret_cast<const unsigned char*>(d.pending_pcm.data()),
                         d.pending_pcm.size());
    d.checkpoint.committed_frames += d.pending_frames;
    d.checkpoint.committed_pcm_bytes += d.pending_pcm.size();
    d.pending_pcm.clear();
    d.pending_frames = 0;
  }

  d.checkpoint.source_state_text = state_text;
  d.checkpoint.source_state_sha256 = sha256_hex(state_text);
  d.checkpoint.prefix_sha256 = d.prefix_hash.hex();
  write_checkpoint_atomic(d.checkpoint_path, serialize_checkpoint(d.checkpoint));
  best_effort_sync_path(d.wav_path);
}

ExportResult WavExportSession::finish() {
  Impl& d = *impl_;
  if (d.checkpoint.sealed) {
    ExportResult result;
    result.wav_path = d.wav_path;
    result.checkpoint_path = d.checkpoint_path;
    result.frames = d.checkpoint.committed_frames;
    result.pcm_bytes = d.checkpoint.committed_pcm_bytes;
    result.segments = d.checkpoint.ledger.size();
    result.wav_sha256 = sha256_file_hex(d.wav_path);
    return result;
  }
  if (d.pending_frames != 0 || !d.pending_pcm.empty())
    throw Error("cannot seal WAV with uncommitted PCM; call commit() after the final output block");

  const std::uint64_t data_bytes = d.checkpoint.committed_pcm_bytes;
  if (data_bytes > static_cast<std::uint64_t>(std::numeric_limits<std::uint32_t>::max() - 36))
    throw Error("WAV exceeds RIFF size limit");
  const std::uint32_t riff_size = static_cast<std::uint32_t>(36 + data_bytes);
  const std::uint32_t data_size = static_cast<std::uint32_t>(data_bytes);

  d.wav.seekp(4, std::ios::beg);
  put_u32_le(d.wav, riff_size);
  d.wav.seekp(40, std::ios::beg);
  put_u32_le(d.wav, data_size);
  d.wav.flush();
  if (!d.wav) throw Error("WAV length sealing failed: " + d.wav_path);
  best_effort_sync_path(d.wav_path);

  d.checkpoint.prefix_sha256 = hash_file_range_hex(d.wav_path, 0, 44 + data_bytes);
  d.checkpoint.sealed = true;
  write_checkpoint_atomic(d.checkpoint_path, serialize_checkpoint(d.checkpoint));

  ExportResult result;
  result.wav_path = d.wav_path;
  result.checkpoint_path = d.checkpoint_path;
  result.frames = d.checkpoint.committed_frames;
  result.pcm_bytes = data_bytes;
  result.segments = d.checkpoint.ledger.size();
  result.wav_sha256 = sha256_file_hex(d.wav_path);
  return result;
}

bool WavExportSession::sealed() const { return impl_->checkpoint.sealed; }
std::uint64_t WavExportSession::committed_frames() const { return impl_->checkpoint.committed_frames; }
std::uint64_t WavExportSession::committed_pcm_bytes() const { return impl_->checkpoint.committed_pcm_bytes; }
std::uint64_t WavExportSession::pending_frames() const { return impl_->pending_frames; }
const ExportSessionConfig& WavExportSession::config() const { return impl_->checkpoint.config; }
const std::vector<ExportSegment>& WavExportSession::ledger() const { return impl_->checkpoint.ledger; }
const ExportCheckpoint& WavExportSession::checkpoint() const { return impl_->checkpoint; }
const std::string& WavExportSession::bound_source_state() const {
  return impl_->checkpoint.source_state_text;
}
const std::string& WavExportSession::wav_path() const { return impl_->wav_path; }
const std::string& WavExportSession::checkpoint_path() const { return impl_->checkpoint_path; }

} // namespace rationalclock
