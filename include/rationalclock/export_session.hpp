#pragma once

#include "rationalclock/types.hpp"
#include <cstddef>
#include <cstdint>
#include <string>
#include <vector>

namespace rationalclock {

// Immutable configuration binding of an export session. Every checkpoint
// records this exactly; resume with a different configuration is refused
// before the output file is opened for mutation.
struct ExportSessionConfig {
  std::uint32_t channels{0};       // interleaved PCM channels (1..64)
  std::uint32_t sample_rate{0};     // WAV output sample rate in Hz
  Rate source_rate;                // resampler input -> output rate pair
  KernelSpec kernel;               // resampler kernel specification
  std::string source_identity;      // caller-supplied source identity (digest/path/uri)

  void validate() const;
  // Compares every binding field. When `mismatch` is non-null it receives a
  // human-readable list of differing fields.
  bool matches(const ExportSessionConfig& other, std::string* mismatch = nullptr) const;
};

// One committed output segment. Segments form an append-only ledger: segment i
// starts where segment i-1 ended, both in output frame coordinates and in WAV
// data-chunk byte coordinates.
struct ExportSegment {
  std::uint64_t index{0};
  std::uint64_t first_frame{0};    // global output frame index of the segment start
  std::uint64_t frame_count{0};    // complete frames in this segment
  std::uint64_t pcm_offset{0};     // byte offset relative to the WAV data chunk
  std::uint64_t pcm_bytes{0};       // frame_count * channels * 2
  std::string pcm_sha256;           // digest of the little-endian PCM16 segment bytes
};

// The on-disk checkpoint record. A checkpoint simultaneously binds the source
// stream state identity, the committed PCM byte count, the segment ledger and
// a digest of the exact WAV file prefix covered by the commit.
struct ExportCheckpoint {
  std::uint32_t version{1};
  std::string wav_path;
  ExportSessionConfig config;
  std::string source_state_text;     // canonical encode_state_v2() of the bound state
  std::string source_state_sha256;   // identity digest of source_state_text
  std::uint64_t committed_frames{0};
  std::uint64_t committed_pcm_bytes{0};
  std::string prefix_sha256;         // SHA-256 of WAV[0 .. 44+committed_pcm_bytes)
  std::vector<ExportSegment> ledger;
  bool sealed{false};                // true once RIFF/data lengths have been patched
};

struct ExportResult {
  std::string wav_path;
  std::string checkpoint_path;
  std::uint64_t frames{0};
  std::uint64_t pcm_bytes{0};
  std::uint64_t segments{0};
  std::string wav_sha256;            // digest of the sealed WAV file
};

// SHA-256 helpers (self-contained, no external dependency).
std::string sha256_hex(const void* data, std::size_t size);
std::string sha256_hex(const std::string& bytes);
std::string sha256_file_hex(const std::string& path);

// Recoverable streaming PCM16 WAV export.
//
// Lifecycle:
//   auto session = WavExportSession::create(wav, checkpoint, config, initial_state);
//   session.write(block);          // quantizes + streams bytes (uncommitted)
//   session.commit(state);         // binds state+bytes+ledger+prefix, atomic checkpoint
//   ... repeat ...
//   session.finish();              // patches RIFF/data lengths, writes sealed checkpoint
//
// After an interruption:
//   auto session = WavExportSession::resume(wav, checkpoint, expected_config);
//   Resampler r(decode_state(session.bound_source_state()));
//   ... feed source frames after the bound committed input position ...
//
// resume() performs every validation (checkpoint self-checksum, config and
// source-state binding, ledger contiguity, per-segment and file-prefix
// digests) before truncating the uncommitted tail. Any mismatch throws Error
// and leaves both the WAV and the checkpoint untouched.
class WavExportSession {
public:
  WavExportSession(const WavExportSession&) = delete;
  WavExportSession& operator=(const WavExportSession&) = delete;
  WavExportSession(WavExportSession&&) noexcept;
  WavExportSession& operator=(WavExportSession&&) noexcept;
  ~WavExportSession();

  static WavExportSession create(const std::string& wav_path,
                                  const std::string& checkpoint_path,
                                  const ExportSessionConfig& config,
                                  const StreamState& initial_source_state);
  static WavExportSession resume(const std::string& wav_path,
                                 const std::string& checkpoint_path,
                                 const ExportSessionConfig& expected_config);

  // Quantizes one interleaved float block to little-endian PCM16 exactly once
  // and appends the bytes to the WAV data region. The bytes are not committed
  // until commit(); a crash before commit leaves them as removable tail.
  // Returns the global output frame index of the block's first frame.
  std::uint64_t write(const AudioBlock& interleaved);

  // Durably commits all bytes written since the previous commit, bound to the
  // exact resampler state that produced them. The state's emitted frame count
  // must equal the session's committed frame count after this batch.
  void commit(const StreamState& source_state);

  // Patches the final RIFF and data chunk lengths (only valid after every
  // frame has been committed) and writes the sealed checkpoint. Idempotent:
  // calling it on an already sealed session returns the final result.
  ExportResult finish();

  bool sealed() const;
  std::uint64_t committed_frames() const;
  std::uint64_t committed_pcm_bytes() const;
  std::uint64_t pending_frames() const;
  const ExportSessionConfig& config() const;
  const std::vector<ExportSegment>& ledger() const;
  const ExportCheckpoint& checkpoint() const;
  // Canonical StreamState text bound at the last commit; feed to decode_state.
  const std::string& bound_source_state() const;
  const std::string& wav_path() const;
  const std::string& checkpoint_path() const;

private:
  WavExportSession();

  struct Impl;
  Impl* impl_{nullptr};
};

} // namespace rationalclock
