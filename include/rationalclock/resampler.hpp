#pragma once

#include "rationalclock/audio_buffer.hpp"
#include "rationalclock/kernel.hpp"
#include "rationalclock/schedule.hpp"
#include "rationalclock/timeline.hpp"
#include <cstddef>
#include <vector>

namespace rationalclock {

class Resampler {
public:
  Resampler(std::uint32_t channels, Rate rate, KernelSpec kernel = {});
  explicit Resampler(const StreamState& state);

  void push(const AudioBlock& block);
  AudioBlock pull(std::size_t max_frames);
  void change_output_rate(std::uint32_t output_hz);
  void begin_flush();
  bool finished() const { return phase_ == StreamPhase::Finished; }
  StreamPhase phase() const { return phase_; }
  StreamState snapshot() const;
  const Metrics& metrics() const { return metrics_; }
  const Timeline& timeline() const { return timeline_; }
  const PolyphaseKernel& kernel() const { return kernel_; }

  // ---- Ordinal-keyed scheduled rate changes -------------------------------
  //
  // Schedule a target output rate for the output frame whose delivered
  // ordinal is `at_output` (0-based: after `at_output` frames have been
  // delivered, the frame with that index is the first frame of the new
  // generation). The boundary fires inside pull() exactly once, immediately
  // before that frame is convolved: the coordinate it sits on was reached
  // with the old step, and the boundary sample is filtered entirely by the
  // new generation's kernel.
  //
  // `at_output` must not precede the number of frames already delivered and
  // ordinals must be unique among pending entries; violations throw Error
  // before any stream state changes.
  void schedule_rate_change(std::uint64_t at_output, std::uint32_t output_hz);
  void schedule_rate_change(const RateScheduleEntry& entry) {
    schedule_rate_change(entry.at_output, entry.output_hz);
  }
  void schedule_rate_change_at(std::uint64_t output_sequence,
                               std::uint32_t output_hz) {
    schedule_rate_change(output_sequence, output_hz);
  }
  void schedule_rate_changes(const std::vector<RateScheduleEntry>& entries);

  // Remove a pending (not yet effective) boundary. Pure plan mutation: the
  // timeline position, active rate, kernel and generation are untouched.
  // Returns true when an entry was cancelled.
  bool cancel_rate_change(std::uint64_t at_output);
  bool cancel_rate_schedule(std::uint64_t at_output) {
    return cancel_rate_change(at_output);
  }
  void cancel_all_rate_changes();

  std::size_t rate_schedule_size() const { return schedule_.size(); }
  bool has_rate_schedule_entry(std::uint64_t at_output) const {
    return schedule_.contains(at_output);
  }
  const std::vector<RateScheduleEntry>& rate_schedule() const {
    return schedule_.entries();
  }
  std::uint64_t rate_generation() const { return rate_generation_; }

  // Common naming variants for the same contract.
  void schedule_output_rate_change(std::uint64_t output_sequence,
                                   std::uint32_t output_hz) {
    schedule_rate_change(output_sequence, output_hz);
  }
  void schedule_rate(std::uint64_t output_sequence, std::uint32_t output_hz) {
    schedule_rate_change(output_sequence, output_hz);
  }
  void add_rate_schedule_entry(std::uint64_t output_sequence,
                               std::uint32_t output_hz) {
    schedule_rate_change(output_sequence, output_hz);
  }
  void schedule(std::uint64_t output_sequence, std::uint32_t output_hz) {
    schedule_rate_change(output_sequence, output_hz);
  }
  void schedule(const RateScheduleEntry& entry) {
    schedule_rate_change(entry.at_output, entry.output_hz);
  }
  bool cancel_scheduled_rate_change(std::uint64_t output_sequence) {
    return cancel_rate_change(output_sequence);
  }
  bool remove_rate_schedule_entry(std::uint64_t output_sequence) {
    return cancel_rate_change(output_sequence);
  }
  void clear_rate_schedule() { cancel_all_rate_changes(); }
  const std::vector<RateScheduleEntry>& scheduled_rate_changes() const {
    return schedule_.entries();
  }
  const std::vector<RateScheduleEntry>& pending_rate_changes() const {
    return schedule_.entries();
  }

private:
  Timeline timeline_;
  PolyphaseKernel kernel_;
  AudioBuffer buffer_;
  RateSchedule schedule_;
  StreamPhase phase_{StreamPhase::Accepting};
  std::uint64_t emitted_frames_{0};
  std::uint64_t rate_generation_{0};
  Metrics metrics_;

  bool can_emit() const;
  float convolve(const Position& position, std::uint32_t channel);
  void release_history();
  void fire_due_schedule();
};

} // namespace rationalclock

