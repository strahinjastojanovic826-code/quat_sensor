# quat_sensor

A `#![no_std]` Rust library for collecting, classifying, packing, and framing sensor readings (temperature, pressure, vibration) using quaternary logic (`00`, `01`, `10`, `11` — 2 bits per symbol)

## Features

- **`#![no_std]` and zero heap allocation:** Stack-allocated buffers (`QuatBuffer<const N: usize>`, `PreciseSampleRing<const CAP: usize>`) suitable for embedded and resource-constrained targets.
- **Strict separation of logic and precision:** `Quat` (`Q00`, `Q01`, `Q10`, `Q11`) and bit packing stay isolated from `PreciseReading` (`f32`) and threshold configuration.
- **4:1 bit packing and unpacking:** Packs four 2-bit quaternary symbols into a single `u8` byte, with `QuatIter` (`Iterator`, `DoubleEndedIterator`, `ExactSizeIterator`) and `unpack_into`.
- **Configurable thresholds and hysteresis:** `BandThresholds::try_new` validates monotonic bounds, while `HysteresisBand` suppresses state chatter near boundary crossings.
- **Binary framing for transport or logging:** Compact `FRAME_MAGIC` + 4-byte header (`FrameHeader`) with payload validation and exact `quat_count` decoding.
- **Frame integrity, sequence & timestamps:** `FrameHeader` (`HEADER_LEN = 11`) includes `seq`, `timestamp_ms`, and `CRC-16` validation.
- **Stream framing (`stream`):** COBS encoding/decoding and `StreamFramer` for resynchronizing frames over byte streams.
- **Spatial & temporal quaternary codecs (`quat`):** `SpatialQuatPack` (4 channels per byte) and `TemporalDeltaEncoder` for state transitions.
- **Anomaly detection & combined state (`reading`):** `AnomalyDetector` (spikes, rate-of-change trends, stuck sensor, non-finite values) and `CombinedSystemState`.
- **Wire endianness & HAL decoupling (`wire`, `hal`):** Explicit `Little`/`Big` endian helpers, `AlignedWordBuf`, and hardware-agnostic `SensorSamplePort` / `FrameTransportPort` traits.

## Licensing

This project is dual-licensed under:

1. **GNU Affero General Public License v3.0 (AGPL-3.0)** for open-source use.
2. **Commercial License** for proprietary/commercial applications.

### Commercial License
If you wish to use `quat_sensor` in closed-source software, proprietary products, or environments where AGPL-3.0 compliance is not feasible (e.g., embedding DLLs/shared libraries without disclosing host source code), a commercial license is required.

For commercial licensing inquiries, please contact: `strahinjastojanovic826@gmail.com`

## 📊 Benchmark

| Benchmark ID | Benchmark Name | Iterations | Total Elapsed Time | Avg Time per Iter | Status | Notes |
| :--- | :--- | :---: | :---: | :---: | :---: | :--- |
| `bench 01` | `quat bit roundtrip` | 100,000 | `7.306ms` | `~73.06ns` | `ok` | `test_01_quat_bit_roundtrip` passed |
| `bench 02` | `pack/unpack four` | 100,000 | `18.0781ms` | `~180.78ns` | `ok` | `test_02_pack_and_unpack_four` passed |
| `bench 03` | `threshold validation` | 50,000 | `3.0247ms` | `~60.49ns` | `ok` | `test_03_threshold_validation` passed |
| `bench 04` | `reading classification` | 50,000 | `1.5545ms` | `~31.09ns` | `ok` | `test_04_precise_reading_classification` passed |
| `bench 05` | `4:1 buffer compression` | 50,000 | `15.244ms` | `~304.88ns` | `ok` | `test_05_buffer_four_to_one_compression` passed |
| `bench 06` | `partial flush padding` | 50,000 | `6.383ms` | `~127.66ns` | `ok` | `test_06_partial_flush_custom_padding` passed |
| `bench 07` | `double-ended iterator` | 50,000 | `8.9233ms` | `~178.47ns` | `ok` | `test_07_double_ended_quat_iterator` passed |
| `bench 08` | `hysteresis chatter check` | 50,000 | `27.4391ms` | `~548.78ns` | `ok` | `test_08_hysteresis_chatter_suppression` passed |
| `bench 09` | `precise sample ring` | 50,000 | `25.3877ms` | `~507.75ns` | `ok` | `test_09_precise_sample_ring_overwrite` passed |
| `bench 10` | `frame encode/decode` | 50,000 | `63.7393ms` | `~1274.79ns` | `ok` | `test_10_frame_encode_decode_exact_quats` passed |
| `bench 11` | `error paths` | 50,000 | `24.2467ms` | `~484.93ns` | `ok` | `test_11_error_paths_and_bounds` passed |
| `bench 12` | `STRESS 16384 quats x 250 runs = 4096000 quats` | 250 runs | `505.8119ms` | `2.023247ms/run` | `ok` | `test_12_stress_sustained_stream_and_unpack` passed; full suite finished in `0.56s` (`17 passed, 0 failed`) |
| `bench 13` | `frame crc/seq/ts` | 50,000 | `61.438ms` | `~1228.76ns` | `ok` | `test_13_frame_crc_seq_and_timestamp` passed |
| `bench 14` | `cobs stream framer` | 50,000 | `21.5546ms` | `~431.09ns` | `ok` | `test_14_cobs_stream_framer_roundtrip` passed |
| `bench 15` | `spatial & temporal codecs` | 50,000 | `7.493ms` | `~149.86ns` | `ok` | `test_15_spatial_and_temporal_quat_codecs` passed |
| `bench 16` | `anomaly & combined state` | 50,000 | `3.566ms` | `~71.32ns` | `ok` | `test_16_anomalies_and_combined_state` passed |
| `bench 17` | `wire & hal pipeline` | 50,000 | `2.5637ms` | `~51.27ns` | `ok` | `test_17_wire_endianness_and_hal_pipeline` passed |

# With release:

| Benchmark ID | Benchmark Name | Iterations | Total Elapsed Time | Avg Time per Iter | Status | Notes |
| :--- | :--- | :---: | :---: | :---: | :---: | :--- |
| `bench 01` | `quat bit roundtrip` | 100,000 | `47.2µs` | `~0.47ns` | `ok` | Release mode (`target\release\deps\quat_sensor-...exe`); `test_01_quat_bit_roundtrip` passed |
| `bench 02` | `pack/unpack four` | 100,000 | `162.4µs` | `~1.62ns` | `ok` | Release mode; `test_02_pack_and_unpack_four` passed |
| `bench 03` | `threshold validation` | 50,000 | `20.2µs` | `~0.40ns` | `ok` | Release mode; `test_03_threshold_validation` passed |
| `bench 04` | `reading classification` | 50,000 | `26.3µs` | `~0.53ns` | `ok` | Release mode; `test_04_precise_reading_classification` passed |
| `bench 05` | `4:1 buffer compression` | 50,000 | `76.7µs` | `~1.53ns` | `ok` | Release mode; `test_05_buffer_four_to_one_compression` passed |
| `bench 06` | `partial flush padding` | 50,000 | `11.8µs` | `~0.24ns` | `ok` | Release mode; `test_06_partial_flush_custom_padding` passed |
| `bench 07` | `double-ended iterator` | 50,000 | `11.8µs` | `~0.24ns` | `ok` | Release mode; `test_07_double_ended_quat_iterator` passed |
| `bench 08` | `hysteresis chatter check` | 50,000 | `96.5µs` | `~1.93ns` | `ok` | Release mode; `test_08_hysteresis_chatter_suppression` passed |
| `bench 09` | `precise sample ring` | 50,000 | `158.6µs` | `~3.17ns` | `ok` | Release mode; `test_09_precise_sample_ring_overwrite` passed |
| `bench 10` | `frame encode/decode` | 50,000 | `2.4387ms` | `~48.77ns` | `ok` | Release mode; `test_10_frame_encode_decode_exact_quats` passed |
| `bench 11` | `error paths` | 50,000 | `25.4µs` | `~0.51ns` | `ok` | Release mode; `test_11_error_paths_and_bounds` passed |
| `bench 12` | `STRESS 16384 quats x 250 runs = 4096000 quats` | 250 runs | `25.4809ms` | `101.923µs/run` | `ok` | Release mode; `test_12_stress_sustained_stream_and_unpack` passed (`17 passed, 0 failed`) |
| `bench 13` | `frame crc/seq/ts` | 50,000 | `2.5949ms` | `~51.90ns` | `ok` | Release mode; `test_13_frame_crc_seq_and_timestamp` passed |
| `bench 14` | `cobs stream framer` | 50,000 | `2.7594ms` | `~55.19ns` | `ok` | Release mode; `test_14_cobs_stream_framer_roundtrip` passed |
| `bench 15` | `spatial & temporal codecs` | 50,000 | `69.7µs` | `~1.39ns` | `ok` | Release mode; `test_15_spatial_and_temporal_quat_codecs` passed |
| `bench 16` | `anomaly & combined state` | 50,000 | `30.6µs` | `~0.61ns` | `ok` | Release mode; `test_16_anomalies_and_combined_state` passed |
| `bench 17` | `wire & hal pipeline` | 50,000 | `63.1µs` | `~1.26ns` | `ok` | Release mode; `test_17_wire_endianness_and_hal_pipeline` passed |

## Project Structure

```text
quat_sensor/
├── Cargo.toml
├── README.md
├── SAFETY.md
├── src/
│   ├── lib.rs
│   ├── quat.rs
│   ├── reading.rs
│   ├── buffer.rs
│   ├── frame.rs
│   ├── stream.rs
│   ├── wire.rs
│   └── hal.rs
├── examples/
│   ├── quat_packing_and_stream.rs
│   ├── spatial_temporal_and_state.rs
│   └── wire_and_hal_pipeline.rs
└── tests/
    └── prop.rs
```

### File Responsibilities

* **`Cargo.toml`**: Defines package metadata, `no_std`-friendly crate setup, and dev-dependencies such as `proptest` for property-based testing.
* **`README.md`**: Provides project overview, core features, safety summary, usage examples, and benchmark results.
* **`SAFETY.md`**: Documents the zero-allocation `no_std` safety model, invariants, and `# Safety` preconditions for `unsafe` code.
* **`src/lib.rs`**: Crate root that declares core and optional modules, exposes public types, and houses unit tests and stress benchmarks.
* **`src/quat.rs`**: Implements the 2-bit quaternary type (`Quat`), 4-to-1 byte packing/unpacking (`pack_four`, `unpack_four`, `QuatIter`), `SpatialQuatPack`, and `TemporalDeltaEncoder`.
* **`src/reading.rs`**: Handles sensor readings (`PreciseReading`, `SensorKind`), monotonic thresholds (`BandThresholds`, `SensorThresholds`), `HysteresisBand`, `PreciseSampleRing`, `AnomalyDetector`, and `CombinedSystemState`.
* **`src/buffer.rs`**: Provides fixed-capacity stack buffering (`QuatBuffer`) for accumulating quaternary symbols, partial flushing with padding, and unpacking into output slices.
* **`src/frame.rs`**: Defines the binary frame header (`FrameHeader`, `HEADER_LEN = 11`) with magic byte, sensor kind, `quat_count`, `payload_len`, `seq`, `timestamp_ms`, and `CRC-16` validation.
* **`src/stream.rs`**: Implements COBS encoding/decoding and `StreamFramer` for framing and resynchronizing telemetry packets over byte streams.
* **`src/wire.rs`**: Provides fixed-width integer helpers (`u16`, `u32`), explicit `Endianness` (`Little`, `Big`), and `AlignedWordBuf` for aligned word access.
* **`src/hal.rs`**: Decouples hardware sampling and transport from core logic via `SensorSamplePort`, `FrameTransportPort`, and `SensorPipeline`.
* **`examples/quat_packing_and_stream.rs`**: Demonstrates quaternary classification, 4:1 byte packing, frame encoding/CRC checks, and COBS stream framing.
* **`examples/spatial_temporal_and_state.rs`**: Demonstrates spatial channel packing, temporal delta encoding/decoding, anomaly detection, and combined system state updates.
* **`examples/wire_and_hal_pipeline.rs`**: Demonstrates endianness conversion, aligned buffers, and driving `SensorPipeline` through mock HAL sample and transport ports.
* **`tests/prop.rs`**: Contains `proptest` property-based tests verifying roundtrip invariants across packing, buffers, frames, CRC corruption, COBS framing, codecs, and wire encoding.

## Safety & Reliability

`quat_sensor` is built for `#![no_std]`, heap-free embedded systems with explicit `Result` error handling, `CRC-16` / COBS stream framing, and strict separation between core logic and HAL traits (`SensorSamplePort`, `FrameTransportPort`). The few `unsafe` operations (`SpatialQuatPack::channel_unchecked` and `AlignedWordBuf::write_word_unchecked`) enforce bounds and alignment invariants—see [`SAFETY.md`](SAFETY.md) for full safety contracts.

## Practical Examples

This section documents the three standalone examples under `examples/`, what each example does, and the exact outputs observed when running them.

### Note on Compiler Warning

When running the examples in debug mode, `rustc` emits a non-fatal warning on `src\quat.rs:192:9` (`warning: unnecessary unsafe block` for `unsafe { Quat::from_bits(self.0 >> shift) }`), because `Quat::from_bits` is already a safe function.

---

### 1. `examples/quat_packing_and_stream.rs`

#### What It Does

- Classifies four temperature `PreciseReading` values (`12.00`, `45.00`, `82.00`, `-5.00`) into 2-bit `Quat` symbols (`Q01`, `Q10`, `Q11`, `Q00`) and pushes them into `QuatBuffer::<4>`.
- Measures payload size reduction when packing four 2-bit symbols into a single byte (`75%` savings compared to 1 byte per symbol) and verifies `unpack_four`.
- Encodes a framed packet (`HEADER_LEN = 11` header + `1` payload byte = `12` bytes total) with `seq = 17`, `timestamp_ms = 42500`, and `CRC-16`.
- Encodes the frame with COBS plus a `0x00` delimiter (`14` bytes), feeds leading noise bytes (`[0xAA, 0x55, 0x00]`) and the COBS stream into `StreamFramer::<64>`, decodes the frame via `collect_frame_quats`, and verifies that flipping a bit in the payload triggers `FrameError::CrcMismatch`.

#### Observed Execution Output

* **Classification & buffering**
  * `12.00` -> `Q01` (`01`), `pending_len=1`, `packed_bytes_len=0`
  * `45.00` -> `Q10` (`10`), `pending_len=2`, `packed_bytes_len=0`
  * `82.00` -> `Q11` (`11`), `pending_len=3`, `packed_bytes_len=0`
  * `-5.00` -> `Q00` (`00`), `pending_len=0`, `packed_bytes_len=1`
* **Packing & unpacking**
  * `4` quats packed into `1` byte (`0b01101100`) vs `4` raw bytes -> `75%` payload saving
  * `unpack_four` returns `[Q01, Q10, Q11, Q00]`
  * `pack_four(Q00, Q01, Q10, Q11)` returns `0x1B` (`0b00011011`)
* **Framing, COBS stream & CRC check**
  * Encoded frame length: `12` bytes (`11B` header + `1B` payload), `seq=17`, `timestamp_ms=42500`
  * COBS stream (`14` bytes with `0x00` delimiter): `[08, 51, 01, 04, 01, 11, 04, A6, 01, 04, 38, 82, 6C, 00]`
  * `StreamFramer` recovers the `12`-byte raw frame at stream byte index `13`
  * Decoded frame: `kind=Temperature`, `quat_count=4`, `seq=17`, `timestamp_ms=42500`, `crc16=0x8238`, `quats=[Q01, Q10, Q11, Q00]`
  * Tampered frame rejected as expected: `expected_crc=0x8238`, `actual_crc=0x9219`

---

### 2. `examples/spatial_temporal_and_state.rs`

#### What It Does

- Packs four channel states (`Q00`, `Q01`, `Q10`, `Q11`) into a single `SpatialQuatPack` byte and reads back all channels as well as channel `2`.
- Encodes a 5-step `Quat` trajectory (`[Q00, Q01, Q10, Q01, Q01]`) with `TemporalDeltaEncoder`, packs the delta codes into bytes, and reconstructs the state sequence via `TemporalDeltaEncoder::decode_deltas`.
- Feeds six timestamped temperature samples (`1000ms` to `5500ms`) into `AnomalyDetector` to observe rate-of-change calculation and anomaly flags (`StuckSensor`, `SuddenSpike`, `RapidTrend`).
- Updates `CombinedSystemState` with `Temperature`, `Pressure`, and `Vibration` readings to observe alert escalation (`Normal` -> `Warning` -> `Critical`).

#### Observed Execution Output

* **Spatial packing (`SpatialQuatPack`)**
  * Packed byte: `0x1B` (`0b00011011`), `all=[Q00, Q01, Q10, Q11]`, `ch2=Some(Q10)`
* **Temporal delta encoding & decoding (`TemporalDeltaEncoder`)**
  * `step 0`: `Q00 -> Q00` => delta `Q00` (`00`)
  * `step 1`: `Q00 -> Q01` => delta `Q01` (`01`)
  * `step 2`: `Q01 -> Q10` => delta `Q01` (`01`)
  * `step 3`: `Q10 -> Q01` => delta `Q10` (`10`)
  * `step 4`: `Q01 -> Q01` => delta `Q00` (`00`)
  * Reconstructed `5` states: `[Q00, Q01, Q10, Q01, Q01]`
* **Anomaly detection (`AnomalyDetector`)**
  * `sample 1 @ 1000ms` (`25.00C`): `rate=None/s`, `flags_count=0`, `flags=[]`
  * `sample 2 @ 2000ms` (`25.01C`): `rate=Some(0.010000229)/s`, `flags_count=0`, `flags=[]`
  * `sample 3 @ 3000ms` (`25.02C`): `rate=Some(0.010000229)/s`, `flags_count=0`, `flags=[]`
  * `sample 4 @ 4000ms` (`25.00C`): `rate=Some(-0.020000458)/s`, `flags_count=1`, `flags=[StuckSensor]`
  * `sample 5 @ 4500ms` (`55.00C`): `rate=Some(60.0)/s`, `flags_count=2`, `flags=[SuddenSpike, RapidTrend]`
  * `sample 6 @ 5500ms` (`55.00C`): `rate=Some(0.0)/s`, `flags_count=0`, `flags=[]`
* **Combined system state (`CombinedSystemState`)**
  * Initial alert level: `Normal`
  * After `Temperature (38.00)`: `T=Q10, P=Q00, V=Q00`, `alert=Warning`
  * After `Pressure (2.50)`: `T=Q10, P=Q01, V=Q00`, `alert=Warning`
  * After `Vibration (2.80)`: `T=Q10, P=Q01, V=Q10`, `alert=Critical`

---

### 3. `examples/wire_and_hal_pipeline.rs`

#### What It Does

- Encodes and decodes `u16` (`0x1234`) and `u32` (`0xA1B2C3D4`) values in both `Endianness::Little` and `Endianness::Big`.
- Allocates `AlignedWordBuf::<4>` (`16` bytes, `4`-byte aligned) and writes `0xCAFEBABE` into word index `2` via `write_word_unchecked`.
- Drives `SensorPipeline::<4>` (`Endianness::Big`) across three `step_sample` calls using `SimulatedSensorHal` and flushes/transmits through `SimulatedUartTransport` with `flush_and_send`.

#### Observed Execution Output

* **Endianness (`u16` & `u32`)**
  * `0x1234`: `LE=[34, 12]` (decoded `0x1234`), `BE=[12, 34]` (decoded `0x1234`)
  * `0xA1B2C3D4`: `LE=[D4, C3, B2, A1]` (decoded `0xA1B2C3D4`), `BE=[A1, B2, C3, D4]` (decoded `0xA1B2C3D4`)
* **Aligned buffer (`AlignedWordBuf`)**
  * `byte_len=16`, `align_of::<u32>()=4`, `words[2]=0xCAFEBABE`
* **HAL pipeline & transport**
  * `step_sample` updates `total_quats_len` to `1`, then `2`, then `3` (`packed_bytes_len=0` prior to flush)
  * `flush_and_send` transmits `5` bytes (`[00, 00, 2A, F8, 6C]`) with `BigEndian` `u32` timestamp `11000` and clears the buffer (`total_quats_len=0`)

## Usage Example

```rust
use quat_sensor::{
    encode_frame, BandThresholds, ClassifyQuat, HysteresisBand, PreciseReading, PreciseSampleRing,
    Quat, QuatBuffer, SensorKind, SensorThresholds, HEADER_LEN,
};

fn main() {
    let thresholds = SensorThresholds::default();
    let bands = BandThresholds::try_new(0.0, 30.0, 75.0).expect("valid monotonic bands");
    let mut hyst = HysteresisBand::try_new(bands, 1.5, Quat::Q01).expect("valid hysteresis");
    let mut ring = PreciseSampleRing::<8>::new();
    let mut buf = QuatBuffer::<4>::new();

    let readings = [
        PreciseReading::new(SensorKind::Temperature, -3.5),
        PreciseReading::new(SensorKind::Temperature, 18.0),
        PreciseReading::new(SensorKind::Pressure, 6.2),
        PreciseReading::new(SensorKind::Vibration, 1.2),
    ];

    for reading in readings {
        ring.push_overwrite(reading);
        let _direct_quat = reading.classify_with(&thresholds);
        let stable_quat = hyst.update(reading.value);
        buf.push_quat(stable_quat).expect("buffer has capacity");
    }

    let mut wire = [0u8; HEADER_LEN + 4];
    let frame_len = encode_frame(
        SensorKind::Temperature,
        buf.total_quats_len() as u8,
        1,
        1_000,
        buf.as_bytes(),
        &mut wire,
    )
    .expect("frame encodes cleanly");

    let _wire_slice = &wire[..frame_len];
}
```

### Stream Framing, Anomaly Detection & HAL

```rust
use quat_sensor::hal::{FrameTransportPort, HalError, SensorPipeline, SensorSamplePort};
use quat_sensor::reading::{
    AnomalyDetector, AnomalyKind, CombinedSystemState, PreciseReading, SensorKind, SensorThresholds,
};
use quat_sensor::stream::{cobs_encode_with_delimiter, StreamFramer};
use quat_sensor::wire::Endianness;

struct DummyPort {
    done: bool,
}

impl SensorSamplePort for DummyPort {
    fn poll_reading(&mut self) -> Result<Option<PreciseReading>, HalError> {
        if self.done {
            return Ok(None);
        }
        self.done = true;
        Ok(Some(PreciseReading::new(SensorKind::Temperature, 24.0)))
    }

    fn now_ms(&self) -> u32 {
        5_000
    }
}

struct DummyTransport;

impl FrameTransportPort for DummyTransport {
    fn send_bytes(&mut self, bytes: &[u8]) -> Result<usize, HalError> {
        Ok(bytes.len())
    }
}

fn main() {
    let thresholds = SensorThresholds::default();
    let mut detector = AnomalyDetector::new(SensorKind::Temperature, 15.0, 20.0, 0.05, 3);
    let mut flags = [AnomalyKind::NonFiniteValue; 3];
    let _ = detector.observe(
        PreciseReading::new(SensorKind::Temperature, 24.0),
        5_000,
        &mut flags,
    );

    let mut sys_state = CombinedSystemState::new();
    sys_state.update_reading(PreciseReading::new(SensorKind::Temperature, 24.0), &thresholds);

    let mut port = DummyPort { done: false };
    let mut transport = DummyTransport;
    let mut pipeline = SensorPipeline::<4>::new(thresholds, Endianness::Little);
    let _ = pipeline.step_sample(&mut port).unwrap();
    let mut scratch = [0u8; 16];
    let _sent = pipeline
        .flush_and_send(&port, &mut transport, &mut scratch)
        .unwrap();

    let raw = [0x01u8, 0x00, 0x02];
    let mut encoded = [0u8; 16];
    let enc_len = cobs_encode_with_delimiter(&raw, &mut encoded).unwrap();
    let mut framer = StreamFramer::<16>::new();
    let mut out = [0u8; 16];
    for &b in &encoded[..enc_len] {
        let _ = framer.push_byte(b, &mut out).unwrap();
    }
}
```

## Running Tests and Benchmarks

Run the test suite with output enabled to view per-test benchmark timings (`std::time::Instant` + `core::hint::black_box`, no external benchmark crates required):

```bash
cargo test -- --nocapture
```

```bash
cargo test
```