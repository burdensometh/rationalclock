# RationalClock

RationalClock is a C++17 streaming sample-rate conversion engine for mono and multichannel audio. It keeps the next output position as an exact rational input-frame coordinate, selects a normalized windowed-sinc polyphase kernel, preserves per-channel history across arbitrary input chunks, and emits a deterministic FIR tail when the caller flushes the stream.

The public API accepts planar or interleaved floating-point blocks. A stream can be snapshotted and resumed without changing its suffix, and its output rate can change without resetting the accumulated input position. Runtime quality-tier changes use a **bounded kernel-generation transition** instead of replacing the active kernel mid-stream: the old and new generations are evaluated at the same exact rational input position and the same per-channel history, and their outputs are linearly blended over a ramp counted in frames actually published by `pull`. The bundled WAV boundary intentionally supports little-endian PCM16 only; unsupported or malformed formats fail before they can alter stream state. `reference` contains a deliberately slow sample-by-sample path and frequency probes that are separate from the streaming scheduler.

## Build and run

```sh
cmake -S . -B build -DCMAKE_BUILD_TYPE=Release
cmake --build build -j2
ctest --test-dir build --output-on-failure
./build/rationalclock_demo output.wav
```

The demo converts a stereo 48 kHz fixture to 44.1 kHz in uneven chunks, flushes the filter tail, compares every output sample with the slow reference and writes a PCM16 WAV. The first command-line argument selects the output path.

## Stream contract

- All channels share one exact timeline position, while sample storage and convolution remain channel-local.
- `pull` emits only frames whose complete real support is available. After `begin_flush`, unavailable future input is zero padding and output continues only while the FIR support still intersects committed input.
- `begin_flush` is idempotent. Input and rate changes are rejected after flushing begins.
- Snapshots store rate, rational position, kernel specification, channel planes, committed range, output count and lifecycle phase. The bundled v1 fixture is migrated by supplying the historical kernel specification explicitly.
- Kernel taps are odd. This keeps the center and tail ownership unambiguous. Rates and allocation-related sizes are validated before state is accepted.
- `change_kernel(spec, ramp_frames)` (aliases `switch_kernel`, `change_quality`, `set_kernel`; tier presets via `change_quality(QualityTier::Low|Standard|High)`) starts a bounded generation transition. For each of the `ramp_frames` output frames the legacy and target `PolyphaseKernel` are convolved at the same `Timeline::Position` against the same `AudioBuffer`; the target weight is `progress / ramp_frames`, where `progress` counts only frames already published by `pull`. The first ramp frame is therefore exactly the legacy kernel output and the ramp ends exactly at the target kernel.
- Transition progress and both generation descriptors (spec *and* rate) are part of `StreamState` (v2 documents carry optional `generation_*`/`transition_*` keys; `encode_state_v3` emits a version-3 document). Snapshot, text codec round-trip and restore rebuild both kernels and resume the same weight; chunk sizes and `pull` batching never restart the ramp.
- Each generation keeps the `Rate` used for its anti-alias cutoff. A quality switch and an output-rate switch requested before the next published frame are interpreted per generation: the legacy generation keeps its rate while the pending target is re-derived at the new rate. `reconfigure(spec, output_hz, ramp_frames)` performs both atomically.
- History retention covers the widest support window of every live generation (plus a bounded per-channel reserve of 2048 frames, matching the 4095-tap validation cap), so switching to a larger kernel never reads discarded history. During flushing the stream keeps emitting until the widest live tail no longer intersects committed input; neither generation's tail is dropped early.

A minimal transition:

```cpp
Resampler r(2, Rate{48000, 44100});
r.push(block);
auto first = r.pull(256);
r.change_kernel(KernelSpec{63, 4096, 0.97, WindowKind::Blackman}, /*ramp frames=*/128);
// subsequent pull() calls blend the two generations; snapshot()/decode_state()
// preserves the ramp position across save/restore.
```

The transition and persistence behavior is covered by `rationalclock_transition_tests` (`ctest` runs both suites).

This project is an audio computation engine, not a player. It does not open an audio device, reorder network packets, estimate a wall clock or provide a graphical interface.
