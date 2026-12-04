#include "rationalclock/output_ledger.hpp"
#include "rationalclock/types.hpp"

namespace rationalclock {

void OutputLedger::book(const OutputSegment& segment) {
  if (segment.output_begin != total_frames_) {
    throw Error("output ledger segment must begin at the published frame count");
  }
  if (segment.output_end <= segment.output_begin) {
    throw Error("output ledger segment must contain published frames");
  }
  if (segment.input_frame < 0) {
    throw Error("output ledger segment has a negative input position");
  }
  if (segment.input_fraction_den == 0) {
    throw Error("output ledger segment has a zero fraction denominator");
  }
  if (segment.input_fraction_num >= segment.input_fraction_den) {
    throw Error("output ledger segment fraction is outside [0,1)");
  }
  if (segment.kernel_identity.empty()) {
    throw Error("output ledger segment has no kernel identity");
  }
  segments_.push_back(segment);
  total_frames_ = segment.output_end;
}

void OutputLedger::validate() const {
  std::uint64_t expected_begin = 0;
  for (const auto& segment : segments_) {
    if (segment.output_begin != expected_begin) {
      throw Error("output ledger segments are not contiguous");
    }
    if (segment.output_end <= segment.output_begin) {
      throw Error("output ledger segment is empty");
    }
    if (segment.input_frame < 0) {
      throw Error("output ledger segment has a negative input position");
    }
    if (segment.input_fraction_den == 0 ||
        segment.input_fraction_num >= segment.input_fraction_den) {
      throw Error("output ledger segment has an invalid input fraction");
    }
    if (segment.kernel_identity.empty()) {
      throw Error("output ledger segment has no kernel identity");
    }
    expected_begin = segment.output_end;
  }
  if (expected_begin != total_frames_) {
    throw Error("output ledger total disagrees with its segments");
  }
}

} // namespace rationalclock
