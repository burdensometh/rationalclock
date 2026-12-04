#pragma once

#include <cstdint>
#include <stdexcept>
#include <string>
#include <vector>

namespace rationalclock {

class Error : public std::runtime_error {
public:
  using std::runtime_error::runtime_error;
};

enum class Layout { Interleaved, Planar };
enum class StreamPhase { Accepting, Flushing, Finished };
enum class WindowKind { Hann, Blackman };

struct Rate {
  std::uint32_t input_hz{0};
  std::uint32_t output_hz{0};
  void validate() const;
  std::string text() const;
};

struct KernelSpec {
  std::uint32_t taps{31};
  std::uint32_t phases{1024};
  double cutoff{0.94};
  WindowKind window{WindowKind::Blackman};
  void validate() const;
  std::string identity() const;
};

// One pre-arranged output-rate generation boundary.
//
// `at_output` is a delivered-output ordinal (0-based frame index): the new
// output rate becomes active for exactly the output frame carrying that
// ordinal. Every advance landing on that coordinate still used the previous
// generation's step, so the boundary sample belongs wholly to the new side
// and no step is ever blended across a boundary. Ordinals are unique within
// a schedule; an entry fires at most once and is removed from the pending
// plan when it fires.
struct RateScheduleEntry {
  std::uint64_t at_output{0};
  std::uint32_t output_hz{0};
  void validate() const;
};

struct AudioBlock {
  std::uint32_t channels{0};
  std::uint64_t frames{0};
  Layout layout{Layout::Interleaved};
  std::vector<float> samples;

  static AudioBlock interleaved(std::uint32_t channels, std::vector<float> samples);
  static AudioBlock planar(std::uint32_t channels, std::uint64_t frames,
                           std::vector<float> samples);
  float at(std::uint64_t frame, std::uint32_t channel) const;
  void validate() const;
};

struct TimelineState {
  Rate rate;
  std::uint64_t position_num{0};
  std::uint64_t position_den{1};
  std::uint64_t output_count{0};
};

struct BufferState {
  std::uint32_t channels{0};
  std::int64_t base_frame{0};
  std::uint64_t committed_frames{0};
  std::vector<std::vector<float>> planes;
};

struct StreamState {
  std::uint32_t version{2};
  TimelineState timeline;
  KernelSpec kernel;
  BufferState buffer;
  StreamPhase phase{StreamPhase::Accepting};
  std::uint64_t emitted_frames{0};
  std::uint64_t rate_generation{0};
  // Pending (not yet effective) ordinal-keyed rate changes, sorted by
  // at_output with strictly unique ordinals. Fired boundaries are no longer
  // listed here; their effect lives in timeline.rate and rate_generation.
  std::vector<RateScheduleEntry> rate_schedule;
};

struct Metrics {
  std::uint64_t accepted_input_frames{0};
  std::uint64_t emitted_output_frames{0};
  std::uint64_t convolution_samples{0};
  std::uint64_t discarded_input_frames{0};
  std::uint64_t rate_changes{0};
  bool flushed{false};
};

struct SpectrumPoint {
  double frequency_hz{0.0};
  double magnitude{0.0};
};

} // namespace rationalclock

