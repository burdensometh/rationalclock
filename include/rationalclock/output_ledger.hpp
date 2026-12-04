#pragma once

#include <cstddef>
#include <cstdint>
#include <string>
#include <vector>

namespace rationalclock {

// One published run of output frames.  A segment always describes samples that
// have actually been handed to the caller, never samples that are merely
// planned.  The output interval is half-open: [output_begin, output_end).
struct OutputSegment {
  std::uint64_t output_begin{0};
  std::uint64_t output_end{0};

  // Exact input-frame coordinate of the first output frame in this segment.
  std::int64_t input_frame{0};
  std::uint64_t input_fraction_num{0};
  std::uint64_t input_fraction_den{1};

  // Rate epoch (incremented by change_output_rate) that produced this segment.
  std::uint64_t rate_generation{0};

  // Identity of the polyphase kernel, including the rate pair, that produced
  // this segment.
  std::string kernel_identity;

  // False when part of this segment was evaluated with zero padding beyond the
  // last committed input frame.  Such segments occur only while flushing, and
  // their samples are not backed by real input.
  bool real_input{true};

  std::uint64_t frames() const { return output_end - output_begin; }
  std::uint64_t begin() const { return output_begin; }
  std::uint64_t end() const { return output_end; }
  bool tail() const { return !real_input; }
  double input_fraction() const {
    return static_cast<double>(input_fraction_num) /
           static_cast<double>(input_fraction_den);
  }
};

// Authoritative account of every published output frame.  Segments are
// contiguous and non-overlapping: segment N starts exactly where segment N-1
// ends.  WAV headers and external splices derive their frame counts from this
// ledger rather than recomputing them, and snapshots carry it forward so a
// resumed stream never re-books already published segments.
class OutputLedger {
public:
  // Appends a segment.  Throws unless the interval begins at total_frames(),
  // is non-empty, and carries a valid input fraction and kernel identity.
  void book(const OutputSegment& segment);

  const std::vector<OutputSegment>& segments() const { return segments_; }
  std::size_t size() const { return segments_.size(); }
  bool empty() const { return segments_.empty(); }

  std::uint64_t total_frames() const { return total_frames_; }
  std::uint64_t total_output_frames() const { return total_frames_; }
  std::uint64_t next_output_index() const { return total_frames_; }

  // Verifies contiguity, non-overlap, per-segment field validity and the
  // running total.
  void validate() const;

private:
  std::vector<OutputSegment> segments_;
  std::uint64_t total_frames_{0};
};

} // namespace rationalclock
