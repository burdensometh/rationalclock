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

## Stream contract

- All channels share one exact timeline position, while sample storage and convolution remain channel-local.
- `pull` emits only frames whose complete real support is available. After `begin_flush`, unavailable future input is zero padding and output continues only while the FIR support still intersects committed input.
- `begin_flush` is idempotent. Input and rate changes are rejected after flushing begins.
- Snapshots store rate, rational position, kernel specification, channel planes, committed range, output count and lifecycle phase. The bundled v1 fixture is migrated by supplying the historical kernel specification explicitly.
- Kernel taps are odd. This keeps the center and tail ownership unambiguous. Rates and allocation-related sizes are validated before state is accepted.

## Scheduled rate changes

A stream can pre-arrange several target output rates and anchor each boundary to a **delivered output ordinal** (0-based output frame index):

```cpp
Resampler r(2, {48000, 48000});
r.schedule_rate_change(120, 32000);  // output frame 120 is the first 32 kHz frame
r.schedule_rate_change(300, 22050);  // output frame 300 switches to 22.05 kHz
r.schedule_rate_changes({{520, 48000}});
// ...push chunks and pull with any block sizes...
r.cancel_rate_change(300);           // remove a pending boundary; position untouched
```

Boundary semantics are strict and deterministic:

- The entry at ordinal `K` fires inside `pull` exactly once, immediately before output frame `K` is convolved. The rational coordinate of frame `K` was accumulated with the **old** step (the advance after frame `K-1`), and frame `K` is filtered entirely with the new generation's kernel — the boundary sample belongs to exactly one side; no step or kernel is blended across the boundary.
- Ordinals are unique among pending entries and must not precede the number of frames already delivered; violations throw `Error` before state changes. A fired entry is removed from the pending plan, so the same ordinal can never take effect twice (including across snapshot/restore).
- `cancel_rate_change(K)` is a pure plan mutation: it never moves the timeline position, changes the active rate/kernel, or bumps the generation counter. Cancelling an unknown or already-fired ordinal returns `false`.
- `StreamState::rate_schedule` holds the **pending** entries (sorted, unique) and `StreamState::rate_generation` is the count of effective generations (immediate `change_output_rate` calls plus fired boundaries). The v2 text codec persists `rate_schedule_count` / `rate_schedule_i=ordinal:hz` alongside the existing keys; older v2 states without those keys decode with an empty plan, and the v1 fixture still migrates.
- Because every decision is driven by the per-frame delivered count and exact rational positions, the total length and every segment's first sample are independent of push chunking, `pull` block size, and snapshot/resume (in-memory or via the state codec). `slow_reference_scheduled` is the independent sample-by-sample oracle encoding this contract.

The `Resampler` also accepts the common naming variants `schedule_output_rate_change`, `schedule_rate`, `add_rate_schedule_entry`, `schedule`, `cancel_scheduled_rate_change`, `remove_rate_schedule_entry`, `clear_rate_schedule`, `scheduled_rate_changes()` and `pending_rate_changes()`; the ordered plan itself is the `RateSchedule` class in `rationalclock/schedule.hpp`.

This project is an audio computation engine, not a player. It does not open an audio device, reorder network packets, estimate a wall clock or provide a graphical interface.
