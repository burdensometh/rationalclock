#include "rationalclock/export_session.hpp"
#include "rationalclock/reference.hpp"
#include "rationalclock/resampler.hpp"
#include "rationalclock/state_codec.hpp"
#include "rationalclock/wav.hpp"

#include <algorithm>
#include <cstdlib>
#include <fstream>
#include <iostream>
#include <string>

using namespace rationalclock;

namespace {

constexpr std::uint32_t kChannels = 2;
constexpr std::uint32_t kInputHz = 48000;
constexpr std::uint32_t kOutputHz = 44100;
constexpr std::uint64_t kInputFrames = 4800;
constexpr std::uint64_t kSliceFrames = 137;
const std::vector<double> kTones{997.0, 3103.0};
constexpr double kAmplitude = 0.7;

ExportSessionConfig demo_config() {
  ExportSessionConfig cfg;
  cfg.channels = kChannels;
  cfg.sample_rate = kOutputHz;
  cfg.source_rate = Rate{kInputHz, kOutputHz};
  cfg.kernel = KernelSpec{};
  cfg.source_identity =
      "rationalclock-demo:sine:stereo:4800frames:48000hz:tones-997,3103:amp0.7:kernel-v2";
  return cfg;
}

AudioBlock demo_input() {
  return make_sine(kChannels, kInputFrames, static_cast<double>(kInputHz), kTones, kAmplitude);
}

void push_slice(Resampler& r, const AudioBlock& input, std::uint64_t at, std::uint64_t frames) {
  std::vector<float> chunk;
  chunk.reserve(static_cast<std::size_t>(frames) * kChannels);
  for (std::uint64_t f = 0; f < frames; ++f)
    for (std::uint32_t c = 0; c < kChannels; ++c) chunk.push_back(input.at(at + f, c));
  r.push(AudioBlock::interleaved(kChannels, std::move(chunk)));
}

// Drain every frame the resampler can emit right now, stream it into the
// session, and checkpoint the exact source state that produced the bytes.
void pump_and_checkpoint(Resampler& r, WavExportSession& session) {
  while (true) {
    AudioBlock block = r.pull(256);
    if (block.frames == 0) break;
    session.write(block);
  }
  session.commit(r.snapshot());
}

void flush_and_checkpoint(Resampler& r, WavExportSession& session) {
  r.begin_flush();
  while (!r.finished()) {
    AudioBlock block = r.pull(113);
    if (block.frames != 0) session.write(block);
    session.commit(r.snapshot());
  }
}

void print_report(const std::string& wav, std::uint64_t output_frames,
                 const std::string& kernel_identity) {
  const AudioBlock input = demo_input();
  const WavData produced = read_wav(wav);
  const AudioBlock reference = slow_reference(input, Rate{kInputHz, kOutputHz}, {}, true);
  std::cout << "input_frames=" << input.frames << " output_frames=" << output_frames
            << " max_reference_error=" << max_abs_error(produced.audio, reference)
            << " kernel=" << kernel_identity << " wav=" << wav << '\n';
}

// Fresh export through the recoverable session. When crash_after > 0, the run
// stops after that many committed checkpoints, processes one more slice whose
// output stays uncommitted, and returns exit code 3 without sealing. The
// session destructor flushes the uncommitted PCM tail.
int run_fresh(const std::string& wav, const std::string& checkpoint,
              unsigned crash_after) {
  const AudioBlock input = demo_input();
  const ExportSessionConfig cfg = demo_config();
  Resampler r(kChannels, Rate{kInputHz, kOutputHz});
  WavExportSession session =
      WavExportSession::create(wav, checkpoint, cfg, r.snapshot());

  std::uint64_t at = 0;
  unsigned commits = 0;
  while (at < input.frames) {
    const std::uint64_t n = std::min<std::uint64_t>(kSliceFrames, input.frames - at);
    push_slice(r, input, at, n);
    at += n;
    pump_and_checkpoint(r, session);
    ++commits;

    if (crash_after != 0 && commits >= crash_after) {
      if (at < input.frames) {
        const std::uint64_t tail_n =
            std::min<std::uint64_t>(kSliceFrames, input.frames - at);
        push_slice(r, input, at, tail_n);
        at += tail_n;
        while (true) {
          AudioBlock block = r.pull(256);
          if (block.frames == 0) break;
          session.write(block); // deliberately not committed
        }
      }
      std::cerr << "rationalclock: simulated interruption after " << commits
                << " committed checkpoint(s); checkpoint=" << checkpoint << '\n';
      return 3; // session destructor flushes the uncommitted tail
    }
  }

  flush_and_checkpoint(r, session);
  const ExportResult result = session.finish();
  print_report(wav, result.frames, r.kernel().identity());
  std::cout << "export_sealed segments=" << result.segments
            << " committed_pcm_bytes=" << result.pcm_bytes
            << " checkpoint=" << checkpoint << " wav_sha256=" << result.wav_sha256 << '\n';
  return 0;
}

// Resume an interrupted (or already sealed) session: validate and truncate the
// tail, rebuild the source resampler from the checkpoint-bound state, re-feed
// only the input frames the bound state has not consumed, and seal.
int run_resume(const std::string& wav, const std::string& checkpoint) {
  const AudioBlock input = demo_input();
  const ExportSessionConfig cfg = demo_config();
  WavExportSession session = WavExportSession::resume(wav, checkpoint, cfg);
  std::cout << "resume checkpoint=" << checkpoint << " committed_frames="
            << session.committed_frames() << " segments=" << session.ledger().size()
            << " sealed=" << (session.sealed() ? "yes" : "no") << '\n';

  if (session.sealed()) {
    const ExportResult result = session.finish();
    print_report(wav, result.frames, "restored");
    return 0;
  }

  Resampler r(decode_state(session.bound_source_state()));
  const std::uint64_t resume_at = r.snapshot().buffer.committed_frames;
  std::cout << "source_input_resume_frame=" << resume_at << '\n';
  if (resume_at > input.frames)
    throw Error("checkpoint source consumed more input frames than the demo source provides");

  std::uint64_t at = resume_at;
  while (at < input.frames) {
    const std::uint64_t n = std::min<std::uint64_t>(kSliceFrames, input.frames - at);
    push_slice(r, input, at, n);
    at += n;
    pump_and_checkpoint(r, session);
  }
  flush_and_checkpoint(r, session);
  const ExportResult result = session.finish();
  print_report(wav, result.frames, r.kernel().identity());
  std::cout << "export_recovered segments=" << result.segments
            << " committed_pcm_bytes=" << result.pcm_bytes
            << " wav_sha256=" << result.wav_sha256 << '\n';
  return 0;
}

void append_torn_bytes(const std::string& wav) {
  // A few bytes that never form a complete PCM frame, mimicking a torn write.
  const char torn[] = {static_cast<char>(0xDE), static_cast<char>(0xAD),
                       static_cast<char>(0xBE), static_cast<char>(0xEF),
                       static_cast<char>(0x01)};
  std::ofstream out(wav, std::ios::binary | std::ios::app);
  if (!out) throw Error("cannot append simulated torn tail: " + wav);
  out.write(torn, sizeof(torn));
  if (!out) throw Error("failed appending torn tail: " + wav);
}

void print_usage(const char* program) {
  std::cout << "Usage: " << program << " [options] [output.wav]\n"
            << "  output.wav               WAV path (default rationalclock-demo.wav)\n"
            << "  --resume                 recover an existing export session\n"
            << "  --checkpoint <path>      checkpoint path (default <output>.wav.rcp)\n"
            << "  --crash-after <n>        simulate interruption after n commits (fresh run)\n"
            << "  -h, --help               show this help\n";
}

} // namespace

int main(int argc, char** argv) {
  try {
    std::string wav = "rationalclock-demo.wav";
    std::string checkpoint;
    bool resume = false;
    unsigned crash_after = 0;

    for (int i = 1; i < argc; ++i) {
      const std::string arg = argv[i];
      if (arg == "-h" || arg == "--help") {
        print_usage(argv[0]);
        return 0;
      } else if (arg == "--resume") {
        resume = true;
      } else if (arg == "--checkpoint") {
        if (i + 1 >= argc) throw Error("--checkpoint requires a path");
        checkpoint = argv[++i];
      } else if (arg == "--crash-after") {
        if (i + 1 >= argc) throw Error("--crash-after requires a number");
        crash_after = static_cast<unsigned>(std::stoul(argv[++i]));
      } else if (arg.rfind("--", 0) == 0) {
        throw Error("unknown option: " + arg);
      } else {
        wav = arg;
      }
    }
    if (checkpoint.empty()) checkpoint = wav + ".rcp";

    if (resume) return run_resume(wav, checkpoint);

    const int rc = run_fresh(wav, checkpoint, crash_after);
    if (rc == 3) {
      append_torn_bytes(wav);
      std::cerr << "rationalclock: torn tail appended; recover with:\n"
                << "  " << argv[0] << " --resume --checkpoint " << checkpoint << ' ' << wav
                << '\n';
    }
    return rc;
  } catch (const std::exception& e) {
    std::cerr << "rationalclock: " << e.what() << '\n';
    return 1;
  }
}
