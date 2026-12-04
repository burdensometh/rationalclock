// Micro-benchmark for the batched polyphase fast path on the representative
// 8-channel 96 kHz -> 44.1 kHz workload. RATIONALCLOCK_DISABLE_FAST_PATH=1
// forces every batched selection to fail so the scalar fallback is timed with
// the identical driver. Not part of the installed library.
#include "rationalclock/reference.hpp"
#include "rationalclock/resampler.hpp"
#include <chrono>
#include <cstdlib>
#include <iostream>
#include <vector>

using namespace rationalclock;
namespace {

struct RunResult {
  AudioBlock output;
  Metrics metrics;
  double seconds;
};

RunResult run(const AudioBlock& input, std::size_t pull_size, int repeat) {
  const auto channels = input.channels;
  const auto begin = std::chrono::steady_clock::now();
  RunResult result{AudioBlock::interleaved(channels, {}), Metrics{}, 0.0};
  for (int rep = 0; rep < repeat; ++rep) {
    Resampler r(channels, {96000, 44100});
    std::vector<float> out;
    constexpr std::uint64_t kChunk = 512;
    for (std::uint64_t at = 0; at < input.frames;) {
      const auto n = std::min<std::uint64_t>(kChunk, input.frames - at);
      std::vector<float> s;
      for (std::uint64_t f = 0; f < n; ++f)
        for (std::uint32_t c = 0; c < channels; ++c) s.push_back(input.at(at + f, c));
      r.push(AudioBlock::interleaved(channels, std::move(s)));
      auto b = r.pull(pull_size);
      if (rep == repeat - 1)
        out.insert(out.end(), b.samples.begin(), b.samples.end());
      at += n;
    }
    r.begin_flush();
    while (!r.finished()) {
      auto b = r.pull(pull_size);
      if (rep == repeat - 1)
        out.insert(out.end(), b.samples.begin(), b.samples.end());
      if (b.frames == 0 && !r.finished()) throw Error("no progress while draining");
    }
    result.metrics = r.metrics();
    if (rep == repeat - 1) result.output = AudioBlock::interleaved(channels, std::move(out));
  }
  const auto end = std::chrono::steady_clock::now();
  result.seconds = std::chrono::duration<double>(end - begin).count() / repeat;
  return result;
}

} // namespace

int main() {
  const bool force_scalar = std::getenv("RATIONALCLOCK_DISABLE_FAST_PATH") != nullptr;
  const auto input = make_sine(
      8, 48000, 96000, {311, 740, 1203, 2977, 5501, 8803, 13001, 19900});
  // Below the fast-path batch threshold (4 frames) when forcing scalar; the
  // large pull size otherwise keeps the steady state inside batched pulls.
  const std::size_t pull_size = force_scalar ? 2 : 2048;
  auto result = run(input, pull_size, 5);
  auto ref = slow_reference(input, {96000, 44100}, {}, true);
  std::cout << (force_scalar ? "scalar fallback" : "batched fast path")
            << ": input=" << input.frames << " output=" << result.output.frames
            << " reference=" << ref.frames
            << " max_abs_error=" << max_abs_error(result.output, ref)
            << " conv_samples=" << result.metrics.convolution_samples
            << " time=" << result.seconds << "s\n";
  if (result.output.frames != ref.frames) {
    std::cerr << "output count mismatch between paths\n";
    return 1;
  }
  return 0;
}
