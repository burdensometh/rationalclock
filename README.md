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

## Finite loop segments

`loop.hpp` repeats a whole-frame interval `[first_frame, first_frame + frame_count)` of an input block for a chosen number of rounds without materializing the concatenation.

- `LoopSource` is a virtual view: every virtual frame maps back to a real input frame through `first_frame + (offset % frame_count)`. A filter window that straddles a round boundary therefore convolves real samples from both adjacent rounds. Out-of-interval samples of the original recording and boundary zero padding can never enter a junction; only the global head and tail use the engine's normal padding.
- `transcode_loop` runs a one-shot conversion over arbitrary cyclic push/pull slice sizes. Its output is bit-identical to concatenating the interval first and transcoding the joined block in a single stream.
- `LoopTranscoder` is the stateful driver. It feeds rounds on demand, permits `change_output_rate` mid-loop without resetting the rational position, snapshots the delivery cursor together with the full stream state (`encode_loop_state` / `decode_loop_state`), and can resume on a new instance without duplicate or missing frames. It flushes exactly once, after the final round; an early flush request is rejected while rounds are still pending.


This project is an audio computation engine, not a player. It does not open an audio device, reorder network packets, estimate a wall clock or provide a graphical interface.
