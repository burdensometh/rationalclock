# RationalClock

RationalClock is a C++17 streaming sample-rate conversion engine for mono and multichannel audio. It keeps the next output position as an exact rational input-frame coordinate, selects a normalized windowed-sinc polyphase kernel, preserves per-channel history across arbitrary input chunks, and emits a deterministic FIR tail when the caller flushes the stream.

The public API accepts planar or interleaved floating-point blocks. A stream can be snapshotted and resumed without changing its suffix, and its output rate can change without resetting the accumulated input position. The WAV boundary reads and writes little-endian 16-bit PCM: plain `WAVE_FORMAT_PCM` and multichannel `WAVE_FORMAT_EXTENSIBLE` with a PCM subformat. Valid bits, container bits, channel mask and the PCM subformat GUID are cross-checked, unknown RIFF chunks are skipped without losing later `data` chunks, multiple `data` chunks are concatenated frame by frame, and channel order is preserved. Truncated or non-PCM input fails atomically before any sample reaches the resampler. Legacy mono/stereo writes keep the historical plain PCM16 byte layout; wider blocks automatically use an extensible header. `reference` contains a deliberately slow sample-by-sample path and frequency probes that are separate from the streaming scheduler.

## Build and run

```sh
cmake -S . -B build -DCMAKE_BUILD_TYPE=Release
cmake --build build -j2
ctest --test-dir build --output-on-failure
./build/rationalclock_demo output.wav
```

The demo converts a stereo 48 kHz fixture to 44.1 kHz in uneven chunks, flushes the filter tail, compares every output sample with the slow reference and writes a WAV. The first command-line argument selects the output path.

## Stream contract

- All channels share one exact timeline position, while sample storage and convolution remain channel-local.
- `pull` emits only frames whose complete real support is available. After `begin_flush`, unavailable future input is zero padding and output continues only while the FIR support still intersects committed input.
- `begin_flush` is idempotent. Input and rate changes are rejected after flushing begins.
- Snapshots store rate, rational position, kernel specification, channel planes, committed range, output count and lifecycle phase. The bundled v1 fixture is migrated by supplying the historical kernel specification explicitly.
- Kernel taps are odd. This keeps the center and tail ownership unambiguous. Rates and allocation-related sizes are validated before state is accepted.

This project is an audio computation engine, not a player. It does not open an audio device, reorder network packets, estimate a wall clock or provide a graphical interface.
