// Tests for bounded kernel-generation transitions (quality-tier switching).
// The oracle below is a deliberately slow, full-history reference that mirrors
// the engine's exact position, weight convention and flush-tail termination.
#include "rationalclock/reference.hpp"
#include "rationalclock/resampler.hpp"
#include "rationalclock/state_codec.hpp"
#include <algorithm>
#include <cmath>
#include <cstdio>
#include <functional>
#include <iostream>
#include <string>
#include <utility>
#include <vector>

using namespace rationalclock;
namespace {
int failures = 0;
#define CHECK(x) do { if (!(x)) { std::cerr << "FAIL " << __FILE__ << ":" << __LINE__ << " #x\n"; ++failures; } } while (0)

AudioBlock collect_all(Resampler& r, std::size_t pull_size = 17) {
  std::vector<float> out;
  std::uint32_t ch = r.snapshot().buffer.channels;
  for (int guard = 0; !r.finished() && guard < 1000000; ++guard) {
    auto b = r.pull(pull_size);
    out.insert(out.end(), b.samples.begin(), b.samples.end());
    if (b.frames == 0 && !r.finished()) throw Error("no progress while collecting");
  }
  CHECK(r.finished());
  return AudioBlock::interleaved(ch, std::move(out));
}

// Slow crossfade oracle.
//   K                  : output frames emitted with the prefix generation
//                        before the generation switch
//   ramp               : bounded transition length in published output frames
//   timeline_after     : rate used by the shared timeline after the switch
//   prefix_rate        : rate context of the K pre-switch frames (the stream's
//                        original current generation)
//   legacy_*           : generation evaluated with weight (1-w) during ramp
//   target_*           : generation evaluated with weight w=progress/ramp
// The tail loop uses the widest live support while the ramp is running and the
// target support afterwards, exactly like Resampler::can_emit during flush.
AudioBlock crossfade_oracle(const AudioBlock& in, Rate timeline_before,
                            Rate timeline_after, Rate prefix_rate,
                            KernelSpec legacy_spec, Rate legacy_rate,
                            KernelSpec target_spec, Rate target_rate,
                            std::uint64_t K, std::uint64_t ramp) {
  in.validate();
  PolyphaseKernel k_pre(legacy_spec, prefix_rate);
  PolyphaseKernel k0(legacy_spec, legacy_rate);
  PolyphaseKernel k1(target_spec, target_rate);
  Timeline tl(timeline_before);
  const std::uint32_t ch = in.channels;
  const std::int64_t n = static_cast<std::int64_t>(in.frames);
  const std::int64_t h_legacy = static_cast<std::int64_t>(legacy_spec.taps / 2);
  const std::int64_t h_target = static_cast<std::int64_t>(target_spec.taps / 2);
  const std::int64_t h_wide = std::max(h_legacy, h_target);
  std::vector<float> out;
  out.reserve(static_cast<std::size_t>((K + in.frames * 3) * ch));

  auto emit_one = [&](const PolyphaseKernel& ka, const PolyphaseKernel& kb,
                      const Position& p, bool blend, double w) {
    const auto ia = ka.nearest_phase(p.fraction_num, p.fraction_den);
    const auto& rowa = ka.phase(ia);
    const auto ib = kb.nearest_phase(p.fraction_num, p.fraction_den);
    const auto& rowb = kb.phase(ib);
    const auto halfa = static_cast<std::int64_t>(rowa.size() / 2);
    const auto halfb = static_cast<std::int64_t>(rowb.size() / 2);
    for (std::uint32_t c = 0; c < ch; ++c) {
      double sa = 0.0, sb = 0.0;
      for (std::size_t i = 0; i < rowa.size(); ++i) {
        const auto f = p.frame + static_cast<std::int64_t>(i) - halfa;
        if (f >= 0 && f < n) sa += static_cast<double>(in.at(static_cast<std::uint64_t>(f), c)) * rowa[i];
      }
      for (std::size_t i = 0; i < rowb.size(); ++i) {
        const auto f = p.frame + static_cast<std::int64_t>(i) - halfb;
        if (f >= 0 && f < n) sb += static_cast<double>(in.at(static_cast<std::uint64_t>(f), c)) * rowb[i];
      }
      const float va = static_cast<float>(sa);
      const float vb = static_cast<float>(sb);
      float v;
      if (!blend) v = (w >= 1.0) ? vb : va;
      else v = static_cast<float>((1.0 - w) * static_cast<double>(va) + w * static_cast<double>(vb));
      out.push_back(v);
    }
  };

  for (std::uint64_t k = 0; k < K; ++k) {
    emit_one(k_pre, k_pre, tl.position(), false, 0.0);
    tl.advance();
  }
  if (timeline_after.output_hz != timeline_before.output_hz ||
      timeline_after.input_hz != timeline_before.input_hz)
    tl.switch_output_rate(timeline_after.output_hz);

  std::uint64_t progress = 0;
  for (;;) {
    const auto p = tl.position();
    const std::int64_t h = (progress < ramp) ? h_wide : h_target;
    if (p.frame - h >= n) break;
    if (progress >= ramp) {
      emit_one(k0, k1, p, false, 1.0);
    } else {
      const double w = static_cast<double>(progress) / static_cast<double>(ramp);
      emit_one(k0, k1, p, true, w);
      ++progress;
    }
    tl.advance();
  }
  return AudioBlock::interleaved(ch, std::move(out));
}

void append_block(std::vector<float>& dst, const AudioBlock& b) {
  dst.insert(dst.end(), b.samples.begin(), b.samples.end());
}

// 1. The streamed transition matches the slow dual-generation reference,
//    including frame count and both tails, for a tap-increasing upgrade.
void test_transition_matches_reference() {
  auto in = make_sine(1, 900, 48000, {1234.0});
  Rate R{48000, 44100};
  KernelSpec s0{31, 1024, 0.94, WindowKind::Blackman};
  KernelSpec s1{63, 2048, 0.97, WindowKind::Blackman};
  const std::uint64_t K = 220, L = 48;

  Resampler r(1, R, s0);
  r.push(in);
  auto prefix = r.pull(static_cast<std::size_t>(K));
  CHECK(prefix.frames == K);
  r.change_kernel(s1, L);
  r.begin_flush();
  auto tail = collect_all(r, 37);
  std::vector<float> got = prefix.samples;
  append_block(got, tail);
  auto actual = AudioBlock::interleaved(1, std::move(got));

  auto expected = crossfade_oracle(in, R, R, R, s0, R, s1, R, K, L);
  CHECK(actual.frames == expected.frames);
  CHECK(max_abs_error(actual, expected) < 1e-5);
  CHECK(r.metrics().kernel_transitions == 1);
  CHECK(r.metrics().emitted_output_frames == actual.frames);
}

// 2. The first frame of a ramp uses weight zero: it is exactly the old kernel
//    at the same position, so the switch itself cannot jump.
void test_first_ramp_frame_is_legacy() {
  auto in = make_sine(1, 2000, 48000, {991.0});
  Rate R{48000, 44100};
  KernelSpec s0{31, 1024, 0.94, WindowKind::Blackman};
  KernelSpec s1{63, 2048, 0.97, WindowKind::Blackman};
  Resampler switched(1, R, s0), plain(1, R, s0);
  switched.push(in); plain.push(in);
  auto a = switched.pull(50);
  auto b = plain.pull(50);
  CHECK(max_abs_error(a, b) == 0.0f);
  switched.change_kernel(s1, 16);
  auto first = switched.pull(1);
  auto plain_next = plain.pull(1);
  CHECK(first.frames == 1 && plain_next.frames == 1);
  CHECK(max_abs_error(first, plain_next) == 0.0f);
  CHECK(switched.kernel_transition_progress() == 1);
  // Progress advances exactly once per published output frame, independent of
  // how pull() batches frames.
  for (std::uint64_t i = 1; i < 16; ++i) {
    CHECK(switched.kernel_transition_progress() == i);
    auto f = switched.pull(1);
    CHECK(f.frames == 1);
  }
  CHECK(switched.kernel_transition_progress() == 0); // ramp completed and cleared
  CHECK(!switched.kernel_transition_active());
  CHECK(switched.legacy_kernel() == nullptr);
  CHECK(switched.target_kernel() != nullptr);
}

// 3. Different pull chunk sizes produce bit-identical streams.
void test_chunk_invariance() {
  auto in = make_sine(2, 1500, 48000, {1100.0, 7300.0});
  Rate R{48000, 44100};
  KernelSpec s0{31, 1024, 0.94, WindowKind::Blackman};
  KernelSpec s1{47, 2048, 0.95, WindowKind::Hann};
  auto run = [&](std::size_t chunk) {
    Resampler r(2, R, s0);
    r.push(in);
    auto pre = r.pull(173);
    r.change_kernel(s1, 64);
    r.begin_flush();
    auto tail = collect_all(r, chunk);
    std::vector<float> all = pre.samples;
    all.insert(all.end(), tail.samples.begin(), tail.samples.end());
    return AudioBlock::interleaved(2, std::move(all));
  };
  auto r1 = run(1);
  auto r7 = run(7);
  auto r37 = run(37);
  auto rbig = run(1000);
  CHECK(r1.frames == r7.frames && r7.frames == r37.frames && r37.frames == rbig.frames);
  CHECK(max_abs_error(r1, r7) == 0.0);
  CHECK(max_abs_error(r1, r37) == 0.0);
  CHECK(max_abs_error(r1, rbig) == 0.0);
}

// 4. Snapshot mid-transition, codec round-trip and resume must continue the
//    same ramp (same progress, same weights) and match the slow oracle.
void test_transition_snapshot_resume() {
  auto in = make_sine(1, 1200, 48000, {1500.0});
  Rate R{48000, 44100};
  KernelSpec s0{31, 1024, 0.94, WindowKind::Blackman};
  KernelSpec s1{63, 2048, 0.97, WindowKind::Blackman};
  const std::uint64_t K = 200, L = 64, MID = 30;

  std::vector<float> first_half(in.samples.begin(), in.samples.begin() + 600);
  std::vector<float> second_half(in.samples.begin() + 600, in.samples.end());

  Resampler split(1, R, s0);
  split.push(AudioBlock::interleaved(1, std::move(first_half)));
  auto pre = split.pull(static_cast<std::size_t>(K));
  CHECK(pre.frames == K);
  split.change_kernel(s1, L);
  auto mid = split.pull(static_cast<std::size_t>(MID));
  CHECK(mid.frames == MID);
  CHECK(split.kernel_transition_progress() == MID);

  const std::string encoded = encode_state_v2(split.snapshot());
  StreamState decoded = decode_state(encoded);
  CHECK(decoded.transition.length == L);
  CHECK(decoded.transition.progress == MID);
  CHECK(decoded.generations.size() == 2);
  CHECK(decoded.generations[0].spec == s0);
  CHECK(decoded.generations[1].spec == s1);

  // In-memory restore is exact.
  Resampler restored_mem(split.snapshot());
  CHECK(restored_mem.kernel_transition_active());
  CHECK(restored_mem.kernel_transition_progress() == MID);

  Resampler restored(decoded);
  CHECK(restored.kernel_transition_active());
  CHECK(restored.kernel_transition_progress() == MID);
  CHECK(restored.kernel_generations().size() == 2);
  restored.push(AudioBlock::interleaved(1, std::move(second_half)));
  restored.begin_flush();
  auto suffix = collect_all(restored, 19);

  std::vector<float> joined = pre.samples;
  joined.insert(joined.end(), mid.samples.begin(), mid.samples.end());
  joined.insert(joined.end(), suffix.samples.begin(), suffix.samples.end());
  auto actual = AudioBlock::interleaved(1, std::move(joined));
  auto expected = crossfade_oracle(in, R, R, R, s0, R, s1, R, K, L);
  CHECK(actual.frames == expected.frames);
  CHECK(max_abs_error(actual, expected) < 1e-6);

  // Persistence through save/load and the v3 encoder as well.
  const std::string path = "rationalclock-transition-state.rcs";
  save_state(path, split.snapshot());
  auto loaded = load_state(path);
  CHECK(loaded.transition.progress == MID);
  const std::string v3 = encode_state_v3(split.snapshot());
  CHECK(v3.find("version=3") != std::string::npos);
  StreamState d3 = decode_state(v3);
  CHECK(d3.version == 3);
  CHECK(d3.transition.progress == MID);
  std::remove(path.c_str());
}

// 5. Simultaneous quality + rate switch: each generation's cutoff is interpreted
//    with its own rate context, in both call orders, and audio matches the
//    per-generation oracle.
void test_rate_and_quality_cutoff_per_generation() {
  auto in = make_sine(1, 900, 48000, {1400.0});
  Rate r0{48000, 44100};
  Rate r1{48000, 32000};
  KernelSpec s0{31, 1024, 0.94, WindowKind::Blackman};
  KernelSpec s1{63, 2048, 0.97, WindowKind::Blackman};
  const std::uint64_t K = 220, L = 48;

  // Order A: quality switch first (target built at r0), rate switch second and
  // batched before any published transition frame -> target rebases to r1.
  {
    Resampler r(1, r0, s0);
    r.push(in);
    auto pre = r.pull(static_cast<std::size_t>(K));
    CHECK(pre.frames == K);
    r.change_kernel(s1, L);
    r.change_output_rate(32000);
    auto gens = r.kernel_generations();
    CHECK(gens.size() == 2);
    CHECK(gens[0].id == 0 && gens[0].spec == s0 && gens[0].rate.output_hz == 44100);
    CHECK(gens[1].id == 1 && gens[1].spec == s1 && gens[1].rate.output_hz == 32000);
    // The two cutoffs really differ (per-generation rate interpretation):
    // at 0.4 cycles/input-sample the 44.1k-era legacy still passes while the
    // 32k-era target is already in the stop band.
    CHECK(r.legacy_kernel()->response(0.4) > 0.5);
    CHECK(r.target_kernel()->response(0.4) < 0.01);
    r.begin_flush();
    auto tail = collect_all(r, 23);
    std::vector<float> got = pre.samples;
    append_block(got, tail);
    auto actual = AudioBlock::interleaved(1, std::move(got));
    auto expected = crossfade_oracle(in, r0, r1, r0, s0, r0, s1, r1, K, L);
    CHECK(actual.frames == expected.frames);
    CHECK(max_abs_error(actual, expected) < 1e-5);
    CHECK(r.metrics().rate_changes == 1);
  }

  // Order B: rate switch first (current generation re-derived at r1), then
  // quality switch; the legacy endpoint is the post-rate old quality tier.
  {
    Resampler r(1, r0, s0);
    r.push(in);
    auto pre = r.pull(static_cast<std::size_t>(K));
    CHECK(pre.frames == K);
    r.change_output_rate(32000);
    r.change_kernel(s1, L);
    auto gens = r.kernel_generations();
    CHECK(gens.size() == 2);
    CHECK(gens[0].spec == s0 && gens[0].rate.output_hz == 32000);
    CHECK(gens[1].spec == s1 && gens[1].rate.output_hz == 32000);
    r.begin_flush();
    auto tail = collect_all(r, 23);
    std::vector<float> got = pre.samples;
    append_block(got, tail);
    auto actual = AudioBlock::interleaved(1, std::move(got));
    auto expected = crossfade_oracle(in, r0, r1, r0, s0, r1, s1, r1, K, L);
    CHECK(actual.frames == expected.frames);
    CHECK(max_abs_error(actual, expected) < 1e-5);
  }

  // Atomic reconfigure covers the same combined boundary in one call.
  {
    Resampler r(1, r0, s0);
    r.push(in);
    auto pre = r.pull(static_cast<std::size_t>(K));
    r.reconfigure(s1, 32000, L);
    auto gens = r.kernel_generations();
    CHECK(gens[0].rate.output_hz == 44100);
    CHECK(gens[1].rate.output_hz == 32000);
    r.begin_flush();
    auto tail = collect_all(r, 29);
    std::vector<float> got = pre.samples;
    append_block(got, tail);
    auto actual = AudioBlock::interleaved(1, std::move(got));
    auto expected = crossfade_oracle(in, r0, r1, r0, s0, r0, s1, r1, K, L);
    CHECK(actual.frames == expected.frames);
    CHECK(max_abs_error(actual, expected) < 1e-5);
  }
}

// 6. The OLD kernel may have the wider support. With a long ramp the transition
//    stays active through flush and the wider old tail must run to completion;
//    the stream length must follow the union window, not the new kernel alone.
void test_flush_keeps_wider_legacy_tail() {
  auto in = make_sine(1, 160, 48000, {880.0});
  Rate R{48000, 44100};
  KernelSpec wide_old{127, 512, 0.92, WindowKind::Blackman}; // h=63
  KernelSpec narrow_new{15, 256, 0.90, WindowKind::Hann};   // h=7
  const std::uint64_t K = 30, L = 5000; // ramp outlives the whole flush

  Resampler r(1, R, wide_old);
  r.push(in);
  auto pre = r.pull(static_cast<std::size_t>(K));
  CHECK(pre.frames == K);
  r.change_kernel(narrow_new, L);
  CHECK(r.kernel_transition_active());
  r.begin_flush();
  auto tail = collect_all(r, 13);
  std::vector<float> got = pre.samples;
  append_block(got, tail);
  auto actual = AudioBlock::interleaved(1, std::move(got));

  auto expected = crossfade_oracle(in, R, R, R, wide_old, R, narrow_new, R, K, L);
  CHECK(actual.frames == expected.frames);
  CHECK(max_abs_error(actual, expected) < 1e-5);

  // A new-kernel-only flush would end much earlier than the union tail.
  auto new_only = slow_reference(in, R, narrow_new, true);
  CHECK(actual.frames > new_only.frames + 20);
  CHECK(r.finished());
}

// 7. Switching to a much larger kernel after substantial streaming must still
//    find its full past support in the retained memory window; the output must
//    match the full-history oracle (the memory cap covers both windows).
void test_memory_window_covers_two_supports() {
  auto in = make_sine(1, 6000, 48000, {1000.0});
  Rate R{48000, 48000}; // 1:1 keeps frame coordinate == output count
  KernelSpec small{15, 64, 0.90, WindowKind::Hann};
  KernelSpec huge{4095, 64, 0.90, WindowKind::Blackman}; // h=2047
  const std::uint64_t K = 2500, L = 32;

  Resampler r(1, R, small);
  r.push(in);
  auto pre = r.pull(static_cast<std::size_t>(K));
  CHECK(pre.frames == K);
  r.change_kernel(huge, L);

  auto snap = r.snapshot();
  const auto p = r.timeline().position();
  // Retained base must be at or before the deepest frame the huge kernel needs.
  CHECK(snap.buffer.base_frame <= p.frame - static_cast<std::int64_t>(huge.taps / 2));
  CHECK(snap.buffer.planes[0].size() >= huge.taps / 2);

  r.begin_flush();
  auto tail = collect_all(r, 64);
  std::vector<float> got = pre.samples;
  append_block(got, tail);
  auto actual = AudioBlock::interleaved(1, std::move(got));
  auto expected = crossfade_oracle(in, R, R, R, small, R, huge, R, K, L);
  CHECK(actual.frames == expected.frames);
  CHECK(max_abs_error(actual, expected) < 1e-4);
}

// 8. Error handling and tier aliases.
void test_transition_errors_and_tiers() {
  Resampler r(1, Rate{48000, 44100}, KernelSpec{31, 1024, 0.94, WindowKind::Blackman});
  r.push(make_sine(1, 64, 48000, {1000.0}));
  bool threw = false;
  try { r.change_kernel(KernelSpec{63, 1024, 0.94, WindowKind::Blackman}, 0); }
  catch (const Error&) { threw = true; }
  CHECK(threw);
  threw = false;
  try { r.change_kernel(KernelSpec{63, 1024, 0.94, WindowKind::Blackman}, kMaxKernelTransitionFrames + 1); }
  catch (const Error&) { threw = true; }
  CHECK(threw);
  threw = false;
  try { r.change_kernel(KernelSpec{0, 1024, 0.94, WindowKind::Blackman}, 16); }
  catch (const Error&) { threw = true; }
  CHECK(threw);

  r.change_quality(QualityTier::High, 16);
  CHECK(r.kernel_transition_active());
  CHECK(r.kernel_spec().taps == quality_tier_spec(QualityTier::High).taps);
  // Aliases compile and behave.
  r.switch_kernel(quality_tier_spec(QualityTier::Low), 8);
  r.switch_quality(QualityTier::Standard, 8);
  r.change_quality(quality_tier_spec(QualityTier::Low), 8);

  r.begin_flush();
  threw = false;
  try { r.change_kernel(KernelSpec{31, 1024, 0.94, WindowKind::Blackman}, 8); }
  catch (const Error&) { threw = true; }
  CHECK(threw);
  threw = false;
  try { r.change_output_rate(32000); }
  catch (const Error&) { threw = true; }
  CHECK(threw);
}

// 9. A v2 state document without generation/transition keys still loads as a
//    single-generation stream and keeps working (backward compatibility).
void test_legacy_v2_state_without_transition_keys() {
  const std::string text =
      "RATIONALCLOCK_STATE\nversion=2\ninput_hz=48000\noutput_hz=44100\n"
      "position_num=0\nposition_den=1\noutput_count=0\nchannels=1\n"
      "base_frame=0\ncommitted_frames=3\ntaps=31\nphases=64\ncutoff=0.94\n"
      "window=blackman\nphase=accepting\nemitted_frames=0\nrate_generation=0\n"
      "plane0=0.1,0.2,0.3\n";
  StreamState s = decode_state(text);
  CHECK(s.generations.empty());
  CHECK(s.transition.length == 0);
  Resampler r(s);
  CHECK(!r.kernel_transition_active());
  r.push(AudioBlock::interleaved(1, std::vector<float>{0.4f, 0.5f}));
  r.begin_flush();
  auto out = collect_all(r, 8);
  CHECK(out.frames > 0);
}

// 10. Stereo transition: both channels share one position and the blend is
//     channel-local with identical weights.
void test_stereo_transition() {
  auto in = make_sine(2, 700, 48000, {1100.0, 7300.0});
  Rate R{48000, 44100};
  KernelSpec s0{31, 1024, 0.94, WindowKind::Blackman};
  KernelSpec s1{47, 1024, 0.95, WindowKind::Blackman};
  const std::uint64_t K = 150, L = 40;
  Resampler r(2, R, s0);
  r.push(in);
  auto pre = r.pull(static_cast<std::size_t>(K));
  r.change_kernel(s1, L);
  r.begin_flush();
  auto tail = collect_all(r, 11);
  std::vector<float> got = pre.samples;
  append_block(got, tail);
  auto actual = AudioBlock::interleaved(2, std::move(got));
  auto expected = crossfade_oracle(in, R, R, R, s0, R, s1, R, K, L);
  CHECK(actual.frames == expected.frames);
  CHECK(max_abs_error(actual, expected) < 1e-5);
  // Channel independence: left/right differ as the fixture frequencies differ.
  bool channel_differs = false;
  for (std::uint64_t f = 0; f < actual.frames; ++f)
    if (std::abs(actual.at(f, 0) - actual.at(f, 1)) > 1e-3) channel_differs = true;
  CHECK(channel_differs);
}
// 11. A snapshot taken after flush completion while a long ramp is still active
//     must survive encode/decode/restore as a finished stream with its
//     transition state intact (recovery never restarts or drops the transition).
void test_snapshot_finished_with_active_transition() {
  auto in = make_sine(1, 120, 48000, {660.0});
  Rate R{48000, 44100};
  KernelSpec s0{31, 512, 0.94, WindowKind::Blackman};
  KernelSpec s1{63, 1024, 0.97, WindowKind::Blackman};
  Resampler r(1, R, s0);
  r.push(in);
  r.pull(20);
  r.change_kernel(s1, 100000); // ramp far longer than the whole tail
  r.begin_flush();
  auto out = collect_all(r, 9);
  CHECK(r.finished());
  CHECK(r.kernel_transition_active()); // ramp never reached its end
  CHECK(r.kernel_transition_progress() > 0);

  auto state = r.snapshot();
  CHECK(state.phase == StreamPhase::Finished);
  CHECK(state.transition.length == 100000);
  CHECK(state.generations.size() == 2);
  auto text = encode_state_v2(state);
  StreamState decoded = decode_state(text);
  CHECK(decoded.phase == StreamPhase::Finished);
  CHECK(decoded.transition.progress == state.transition.progress);
  Resampler restored(decoded);
  CHECK(restored.finished());
  CHECK(restored.kernel_transition_active());
  CHECK(restored.kernel_transition_progress() == state.transition.progress);
  // Restoring a finished stream publishes nothing further.
  auto more = restored.pull(64);
  CHECK(more.frames == 0);
  CHECK(out.frames > 0);
}

} // namespace

int main() {
  std::vector<std::pair<std::string, std::function<void()>>> tests = {
      {"transition_matches_reference", test_transition_matches_reference},
      {"first_ramp_frame_is_legacy", test_first_ramp_frame_is_legacy},
      {"chunk_invariance", test_chunk_invariance},
      {"transition_snapshot_resume", test_transition_snapshot_resume},
      {"rate_quality_cutoff_per_generation", test_rate_and_quality_cutoff_per_generation},
      {"flush_keeps_wider_legacy_tail", test_flush_keeps_wider_legacy_tail},
      {"memory_window_covers_two_supports", test_memory_window_covers_two_supports},
      {"transition_errors_and_tiers", test_transition_errors_and_tiers},
      {"legacy_v2_state_without_transition_keys", test_legacy_v2_state_without_transition_keys},
      {"stereo_transition", test_stereo_transition},
      {"snapshot_finished_with_active_transition", test_snapshot_finished_with_active_transition},
  };
  for (auto& t : tests) {
    try { t.second(); std::cout << "ok " << t.first << "\n"; }
    catch (const std::exception& e) {
      std::cerr << "EXCEPTION " << t.first << ": " << e.what() << "\n";
      ++failures;
    }
  }
  if (failures) { std::cerr << failures << " checks failed\n"; return 1; }
  std::cout << tests.size() << " transition tests passed\n";
  return 0;
}
