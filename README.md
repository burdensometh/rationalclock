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

## Bounded input buffer and partial admission

`Resampler` accepts an optional frame-metered capacity (fourth constructor argument, or `set_input_capacity_frames`); `0` means unbounded and preserves the historical push-everything behaviour. The capacity counts resident frames, and admission is frame-atomic: every frame is accepted for **all channels together**, so a block is admitted as a prefix of whole frames and `push` returns the number of frames admitted by that call.

- The admission limit reserves the non-releasable convolution support windows: one full tap window for the kernel currently installed and one for the kernel a pending output-rate switch will install (`2 * taps` by default; override with the fifth constructor argument or `set_support_reserve_frames`). The usable room is `capacity - resident_frames - reserve`, clamped to the block size.
- Only admitted frames advance `accepted_input_frames` and the buffer's committed range; the rejected suffix is neither stored nor counted. `push_range(block, offset, count)` retries exactly that suffix (or the caller slices the original block at the returned admission count) after `pull` has released history; frames are appended at their contiguous absolute coordinates, so retried output is a byte-for-byte continuation with no duplication.
- A snapshot records `capacity_frames` together with the resident suffix planes; restoring reconstructs the same capacity and the same pending suffix, and the admission arithmetic is identical. States written before this field existed decode as unbounded.
- After `begin_flush`, `push`/`push_range` still reject the entire block (they throw `Error`, matching the existing flush contract); the non-throwing `try_push`/`admit` report `0` admitted frames for the whole block without advancing any counter.

```cpp
Resampler r(2, Rate{48000, 44100}, KernelSpec{31, 1024}, /*capacity_frames=*/4096);
std::uint64_t admitted = r.push(large_block); // partial prefix; admitted <= large_block.frames
// ...pull() releases history...
r.push_range(large_block, admitted, large_block.frames - admitted); // retry the tail
```

`AudioBuffer` itself exposes the same accounting directly (`append` returns the admitted frame count, `append_range` for offset/range admission, `capacity_frames`/`free_frames`); `BoundedInputBuffer` in `rationalclock/bounded_buffer.hpp` is a small buffer-level facade.

This project is an audio computation engine, not a player. It does not open an audio device, reorder network packets, estimate a wall clock or provide a graphical interface.
