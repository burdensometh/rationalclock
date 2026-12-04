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
enum class QualityTier { Low, Standard, High };

// Bounds for a bounded kernel-generation transition. The ramp length is counted
// in frames that are actually published by pull(); it must stay finite and small
// enough that two generations' tables and support windows stay resident.
constexpr std::uint64_t kDefaultKernelTransitionFrames = 128;
constexpr std::uint64_t kMaxKernelTransitionFrames = 1u << 20;
// Per-channel trailing input frames retained regardless of the active kernel.
// Kernel taps are capped at 4095 (half support 2047), so 2048 frames cover the
// deepest past support of any single generation -- and therefore the union of
// two generations' necessary support windows.
constexpr std::uint64_t kDefaultHistoryReserveFrames = 2048;
constexpr std::uint64_t kMaxHistoryReserveFrames = 1u << 20;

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
  bool operator==(const KernelSpec& other) const {
    return taps == other.taps && phases == other.phases && cutoff == other.cutoff &&
           window == other.window;
  }
  bool operator!=(const KernelSpec& other) const { return !(*this == other); }
};

// One immutable kernel generation: its quality specification together with the
// rate context that defines its anti-alias cutoff. A generation is never
// mutated after creation; a rate change only affects the shared timeline and
// any generation created afterwards (plus a not-yet-published transition
// target that was batched with the switch).
struct KernelGenerationState {
  std::uint64_t id{0};
  KernelSpec spec;
  Rate rate;
};

// Persisted crossfade between two kernel generations. length == 0 means no
// transition is active. progress is the number of output frames published
// since the transition started; the new-generation weight for the next frame
// is progress / length, so weights advance only with published output.
struct KernelTransitionState {
  std::uint64_t length{0};
  std::uint64_t progress{0};
  std::uint64_t legacy_generation{0};
  std::uint64_t target_generation{0};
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
  // Kernel generations currently needed to reproduce the stream: the current
  // target generation always; the legacy generation while a transition runs.
  std::vector<KernelGenerationState> generations;
  KernelTransitionState transition;
  std::uint64_t kernel_transitions{0};
  std::uint64_t history_reserve_frames{0}; // 0 => engine default
};

struct Metrics {
  std::uint64_t accepted_input_frames{0};
  std::uint64_t emitted_output_frames{0};
  std::uint64_t convolution_samples{0};
  std::uint64_t discarded_input_frames{0};
  std::uint64_t rate_changes{0};
  std::uint64_t kernel_transitions{0};
  bool flushed{false};
};

struct SpectrumPoint {
  double frequency_hz{0.0};
  double magnitude{0.0};
};

} // namespace rationalclock

