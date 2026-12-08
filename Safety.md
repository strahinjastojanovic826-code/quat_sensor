# Safety Guidelines (`quat_sensor`)

This document describes the safety model, invariants, and `unsafe` contracts in `quat_sensor` for `#![no_std]`, zero-allocation embedded telemetry workloads.

## 1. Core Design Principles

- **`#![no_std]` and zero heap allocation:** All buffers, iterators, state machines, and framing helpers use fixed-size stack arrays or caller-provided slices (`&[u8]`, `&mut [u8]`).
- **Explicit error handling:** Fallible operations return `Result<_, Error>` rather than panicking in release/embedded paths.
- **Separation of core logic and HAL:** Hardware sampling and wire transport are isolated behind `SensorSamplePort` and `FrameTransportPort` traits.
- **Minimal, audited `unsafe`:** `unsafe` is used only where bypassing bounds checks or performing aligned word writes is justified, with explicit `# Safety` preconditions and inline `// SAFETY:` justifications.

## 2. `unsafe` Functions and Contracts

### 2.1 `SpatialQuatPack::channel_unchecked` (`src/quat.rs`)

Reads a 2-bit `Quat` symbol for a spatial channel `index` without a runtime bounds check on `index`.

- **Preconditions (`# Safety`):**
  - The caller must guarantee `index < 4`.
  - When `index < 4`, the bit shift `(3 - index) * 2` is in `0..=6` (`6`, `4`, `2`, or `0`), which never overflows `u8`.
  - `Quat::from_bits(self.0 >> shift)` masks the result with `0b11` (`0..=3`), mapping every possible 2-bit value to a valid `Quat` variant (`Q00`, `Q01`, `Q10`, `Q11`).
- **Debug check & justification:**
  - `debug_assert!(index < 4)` catches out-of-bounds callers during debug/test runs.
  - Inside the function, shifting `self.0` by `shift` and calling `Quat::from_bits(...)` produces a valid `Quat` without panicking or reading out of bounds.

### 2.2 `AlignedWordBuf::write_word_unchecked` (`src/wire.rs`)

Writes a `u32` value into word slot `word_idx` via a raw pointer after verifying bounds and alignment.

- **Preconditions (`# Safety`):**
  - The caller must guarantee `word_idx < WORDS` and that `self` (and `self.words.as_mut_ptr()`) satisfies `core::mem::align_of::<u32>()`.
  - `AlignedWordBuf<WORDS>` uses `#[repr(C, align(4))]` and stores `words: [u32; WORDS]`, ensuring 4-byte alignment and contiguous storage for `WORDS` elements.
  - Exclusive mutable access (`&mut self`) guarantees no aliasing mutable or immutable references exist to `self.words` during the write.
- **Runtime guard & justification:**
  - Checks `word_idx >= WORDS` (`WireError::BufferTooSmall`) and `(ptr as usize) % core::mem::align_of::<u32>() != 0` (`WireError::MisalignedPointer`) before dereferencing.
  - The inner `unsafe { ptr.add(word_idx).write(value) }` is valid because `word_idx < WORDS` keeps `ptr.add(word_idx)` in-bounds of `[u32; WORDS]`, alignment is checked, and `&mut self` grants exclusive access.

## 3. Non-`unsafe` Invariants & Defensive Practices

- **Monotonic thresholds and finite floats:** `BandThresholds::try_new` and anomaly/hysteresis validators guard against `NaN`, `±inf`, and non-monotonic bounds.
- **Frame and stream integrity:** `FrameHeader` (`HEADER_LEN = 11`) validates magic bytes, sensor kind, payload/quat bounds, and `CRC-16`, while `StreamFramer` isolates byte-stream framing and resynchronization.
- **Verification:** Covered by unit tests, stress benchmarks, `proptest` property tests, and standalone examples under `examples/`.