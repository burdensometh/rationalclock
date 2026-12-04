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
- `change_output_rate` no longer mutates the timeline in place. The new rate is validated immediately but queued, and takes effect at an output boundary. The one-argument form schedules the next boundary; the two-argument form `change_output_rate(hz, target_emitted)` pins the switch to the boundary once exactly that many outputs have been produced. Several switches can be pending at once; their target boundaries must be future and non-decreasing, and they apply in order. `pending_rates()` reports the queue (target output, rate and window half-width).
- `release_watermark()` returns the number of committed input frames a producer is allowed to reclaim: frames `[0, release_watermark())` will never be read again. Because output centers advance strictly forward, the bound is the next output's center minus the widest FIR window in scope across the current rate and every queued switch, so it covers the next output and all queued support windows and no shard size or small-batch `pull` can cause a needed sample to be dropped early.
- The watermark is a whole input-frame boundary shared by every channel (all planes discard the same frames), is monotonic, and is clamped to the committed range. A snapshot records it together with the pending rate queue; on restore the watermark is re-derived and never allowed to jump forwards past the recorded value. When the stream reaches `Finished` the watermark advances to the full committed input count, so every real input frame is eventually releasable.
- Snapshots store rate, rational position, kernel specification, channel planes, committed range, output count, lifecycle phase, release watermark and queued rate changes. The bundled v1 fixture is migrated by supplying the historical kernel specification explicitly.
- Kernel taps are odd. This keeps the center and tail ownership unambiguous. Rates and allocation-related sizes are validated before state is accepted.

This project is an audio computation engine, not a player. It does not open an audio device, reorder network packets, estimate a wall clock or provide a graphical interface.
