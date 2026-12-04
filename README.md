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
- Snapshots store rate, rational position, kernel specification, channel planes, committed range, output count, lifecycle phase and the output ledger. The bundled v1 fixture is migrated by supplying the historical kernel specification explicitly.
- Kernel taps are odd. This keeps the center and tail ownership unambiguous. Rates and allocation-related sizes are validated before state is accepted.

## Output ledger

`OutputLedger` is the single authority for how many output frames exist and what produced them. `pull` books segments only for frames it actually returns; the `StreamState` snapshot carries the ledger so a resumed stream continues from its total and never re-books segments that were already published.

Each `OutputSegment` binds four facts to one contiguous half-open output interval `[output_begin, output_end)`:

- the exact input-frame coordinate of its first output frame (`input_frame` + rational fraction),
- the rate generation (`change_output_rate` increments it) that produced it,
- the kernel identity, including the rate pair (`identity()@in->out`),
- whether every sample is backed by real committed input. Segments whose FIR support reaches past the last committed frame are flush-tail samples and are marked `real_input = false`.

Segments are contiguous and non-overlapping: booking rejects any interval that does not start at the running total. `wav_header_for` takes its frame and byte counts from the ledger, and `write_wav_pcm16_ledgered` refuses to write when the payload frame count disagrees with it, so a WAV header can never diverge from its samples. `concatenate_published` performs the same check for external splices.

This project is an audio computation engine, not a player. It does not open an audio device, reorder network packets, estimate a wall clock or provide a graphical interface.
