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

## Batched polyphase fast path

`pull` first attempts a batched convolution path that amortizes the per-output-frame scheduling work (rational position decode, nearest-phase lookup, input window base, history release) across a whole batch. All channels share one timeline position, so the phase index and window base are computed once per output frame and reused for every channel; each channel still gathers its own window and accumulates its own sum, so sample values never cross channels.

- Windows are gathered into one contiguous scratch of exactly `taps * channels` floats (lazily allocated, the only additional retained memory), including zero-filled head/tail support identical point-for-point to the scalar `sample()` semantics. The dot product then runs over contiguous memory in the same double-precision accumulation order as the scalar path, so results are bit-identical.
- Batches smaller than four frames decline the fast path, so small blocks pay no gather or selection overhead and run the original scalar loop.
- Runtime selection failures — small batches, scratch allocation failure, or any exception during the non-mutating probe — leave stream state untouched and fall back to the scalar loop. Both paths use the same emit predicate, so the fallback always produces the same number of output frames and identical samples.
- Setting `RATIONALCLOCK_DISABLE_FAST_PATH` forces every selection to decline, which the benchmark target uses to time both paths with the same driver.

## Benchmark

```sh
cmake --build build --target rationalclock_bench
./build/rationalclock_bench                              # batched fast path
RATIONALCLOCK_DISABLE_FAST_PATH=1 ./build/rationalclock_bench  # scalar fallback
```

On the representative 8-channel 96 kHz -> 44.1 kHz workload the batched path runs roughly 2x faster than the scalar loop while reporting zero absolute error against it.

This project is an audio computation engine, not a player. It does not open an audio device, reorder network packets, estimate a wall clock or provide a graphical interface.
