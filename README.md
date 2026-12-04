# RationalClock

RationalClock is a C++17 streaming sample-rate conversion engine for mono and multichannel audio. It keeps the next output position as an exact rational input-frame coordinate, selects a normalized windowed-sinc polyphase kernel and continuously interpolates it between adjacent phase rows, preserves per-channel history across arbitrary input chunks, and emits a deterministic FIR tail when the caller flushes the stream.

The phase table is never quantized onto a single row: the exact rational fraction picks the two neighboring rows and blends them linearly. When the fraction reaches the last table row the blend wraps onto row 0 of the *next* input center, so fractions approaching 1 reach forward instead of snapping back. Each table row is normalized to unit DC gain, the window edges are exactly zero, and the wrapped blend therefore keeps DC gain at one for every fraction. Selection and weights come from integer rational arithmetic, so chunk and `pull` boundaries cannot change which kernel an output frame uses.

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

This project is an audio computation engine, not a player. It does not open an audio device, reorder network packets, estimate a wall clock or provide a graphical interface.
