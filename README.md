# RationalClock

RationalClock is a C++17 streaming sample-rate conversion engine for mono and multichannel audio. It keeps the next output position as an exact rational input-frame coordinate, selects a normalized windowed-sinc polyphase kernel, preserves per-channel history across arbitrary input chunks, and emits a deterministic FIR tail when the caller flushes the stream.

The public API accepts planar or interleaved floating-point blocks. A stream can be snapshotted and resumed without changing its suffix, and its output rate can change without resetting the accumulated input position. The included WAV boundary intentionally supports little-endian PCM16 only; unsupported or malformed formats fail before they can alter stream state. `reference` contains a deliberately slow sample-by-sample path and frequency probes that are separate from the streaming scheduler.

## Build and run

```sh
cmake -S . -B build -DCMAKE_BUILD_TYPE=Release
cmake --build build -j2
ctest --test-dir build --output-on-failure
./build/rationalclock_demo output.wav
```

The demo converts a stereo 48 kHz fixture to 44.1 kHz in uneven chunks, flushes the filter tail, compares every output sample with the slow reference and writes a PCM16 WAV. The first command-line argument selects the output path.

```sh
./build/rationalclock_demo output.wav                      # full export via a recoverable session
./build/rationalclock_demo output.wav --crash-after 3      # simulate an interruption after 3 checkpoints (exit 3)
./build/rationalclock_demo output.wav --resume             # recover the session and seal the WAV
./build/rationalclock_demo --resume --checkpoint out.rcp out.wav
```

A normal run writes `output.wav` plus the sidecar checkpoint `output.wav.rcp`. A simulated crash leaves an unsealed WAV (the RIFF/data length fields are still provisional zeros) and a checkpoint bound to the last commit; the crash simulation also appends a few torn bytes. `--resume` verifies every binding, truncates the uncommitted tail at the committed complete-frame boundary, rebuilds the `Resampler` from the checkpoint's embedded `StreamState`, re-feeds only the unconsumed source frames, and seals the RIFF lengths after the flush. Recovered output is byte-identical to an uninterrupted export (verified by `tests/test_main.cpp` and `cmp`).

## Recoverable export sessions

Long transcodes stream PCM into a WAV whose `data` length is only known once the filter tail has flushed; an interruption mid-write leaves a length that no reader can safely continue from. `rationalclock::WavExportSession` (`include/rationalclock/export_session.hpp`, `src/codec/export_session.cpp`) turns the export into a checkpointed session:

- `WavExportSession::create(wav, checkpoint, config, initial_state)` writes a 44-byte PCM16 header with provisional length fields and checkpoint #0.
- `session.write(AudioBlock)` quantizes interleaved float frames to little-endian PCM16 exactly once and streams the bytes; the bytes stay uncommitted until `session.commit(resampler.snapshot())`.
- Each commit atomically replaces the sidecar checkpoint (temp file + rename, best-effort fsync). The record binds **all four** of:
  1. the **source state identity** — the canonical v2 `StreamState` text plus its SHA-256 (rate, rational position, kernel spec, channel planes/range, phase, emitted count);
  2. the **committed PCM bytes** and frame count, with a hard check that the bound state's `emitted_frames` equals the session's committed-plus-pending frames;
  3. the **output segment ledger** — ordered segments with contiguous frame ranges, data-chunk offsets, byte counts and per-segment SHA-256;
  4. the **file prefix checksum** — SHA-256 of the exact WAV prefix `[0, 44 + committed_pcm_bytes)`, plus structural header verification and per-segment region digests on resume.
- `WavExportSession::resume(...)` parses and self-checksums the checkpoint, matches the full `ExportSessionConfig` (channels, WAV rate, source rate pair, kernel spec, caller `source_identity`), cross-binds the embedded state to the counts, and verifies the WAV prefix and every ledger segment **before any mutation**. Only then does it `resize_file` the WAV to the committed frame boundary, discarding written-but-uncommitted tail bytes (including partial frames). Committed frames are never re-quantized: the restored resampler continues from the bound timeline/history and only source frames after the bound `buffer.committed_frames` are fed again.
- `session.finish()` requires every frame to be committed, patches the final RIFF size (offset 4) and `data` size (offset 40) only after the stream is flushed, recomputes the sealed prefix digest, and writes the `sealed=1` checkpoint. It is idempotent, and resuming a sealed session is a verified no-op.
- Any source/config mismatch, checkpoint corruption/torn write, ledger discontinuity or prefix checksum failure throws `rationalclock::Error` and leaves both the WAV and the checkpoint unchanged.

The checkpoint format is a line-oriented, self-checksummed text record with a base64-embedded state blob (`RATIONALCLOCK_EXPORT_CKPT`, version 1); SHA-256 and Base64 are implemented inside the module with no external dependencies.

## Stream contract

- All channels share one exact timeline position, while sample storage and convolution remain channel-local.
- `pull` emits only frames whose complete real support is available. After `begin_flush`, unavailable future input is zero padding and output continues only while the FIR support still intersects committed input.
- `begin_flush` is idempotent. Input and rate changes are rejected after flushing begins.
- Snapshots store rate, rational position, kernel specification, channel planes, committed range, output count and lifecycle phase. The bundled v1 fixture is migrated by supplying the historical kernel specification explicitly.
- Kernel taps are odd. This keeps the center and tail ownership unambiguous. Rates and allocation-related sizes are validated before state is accepted.

This project is an audio computation engine, not a player. It does not open an audio device, reorder network packets, estimate a wall clock or provide a graphical interface.
