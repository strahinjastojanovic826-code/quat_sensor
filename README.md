# quat_sensor

A `#![no_std]` Rust library for collecting, classifying, packing, and framing sensor readings (temperature, pressure, vibration) using quaternary logic (`00`, `01`, `10`, `11` — 2 bits per symbol)

## Features

- **`#![no_std]` and zero heap allocation:** Stack-allocated buffers (`QuatBuffer<const N: usize>`, `PreciseSampleRing<const CAP: usize>`) suitable for embedded and resource-constrained targets.
- **Strict separation of logic and precision:** `Quat` (`Q00`, `Q01`, `Q10`, `Q11`) and bit packing stay isolated from `PreciseReading` (`f32`) and threshold configuration.
- **4:1 bit packing and unpacking:** Packs four 2-bit quaternary symbols into a single `u8` byte, with `QuatIter` (`Iterator`, `DoubleEndedIterator`, `ExactSizeIterator`) and `unpack_into`.
- **Configurable thresholds and hysteresis:** `BandThresholds::try_new` validates monotonic bounds, while `HysteresisBand` suppresses state chatter near boundary crossings.
- **Binary framing for transport or logging:** Compact `FRAME_MAGIC` + 4-byte header (`FrameHeader`) with payload validation and exact `quat_count` decoding.

## Licensing

This project is dual-licensed under:

1. **GNU Affero General Public License v3.0 (AGPL-3.0)** for open-source use.
2. **Commercial License** for proprietary/commercial applications.

### Commercial License
If you wish to use `quat_sensor` in closed-source software, proprietary products, or environments where AGPL-3.0 compliance is not feasible (e.g., embedding DLLs/shared libraries without disclosing host source code), a commercial license is required.

For commercial licensing inquiries, please contact: `strahinjastojanovic826@gmail.com`

## 📊 Benchmark

| Benchmark ID | Benchmark Name | Iterations | Total Elapsed Time | Avg Time per Iteration | Status | Notes |
| :--- | :--- | :--- | :--- | :--- | :--- | :--- |
| `bench 01` | `quat bit roundtrip` | 100,000 | `3.4698ms` | `~34.70ns` | `ok` | 2-bit `Quat` <-> `u8` bit conversion |
| `bench 02` | `pack/unpack four` | 100,000 | `11.9036ms` | `~119.04ns` | `ok` | Packs 4 `Quat` symbols into 1 byte and unpacks[cite: 1] |
| `bench 03` | `threshold validation` | 50,000 | `2.6051ms` | `~52.10ns` | `ok` | Validates monotonic & finite threshold bands[cite: 1] |
| `bench 04` | `reading classification` | 50,000 | `1.4876ms` | `~29.75ns` | `ok` | Classifies `PreciseReading` into `Quat`[cite: 1] |
| `bench 05` | `4:1 buffer compression` | 50,000 | `7.6647ms` | `~153.29ns` | `ok` | Compresses 4 readings into 1 packed byte[cite: 1] |
| `bench 06` | `partial flush padding` | 50,000 | `3.9864ms` | `~79.73ns` | `ok` | Flushes partial pending quats with custom pad[cite: 1] |
| `bench 07` | `double-ended iterator` | 50,000 | `6.7575ms` | `~135.15ns` | `ok` | Forward (`next`) & reverse (`next_back`) `QuatIter`[cite: 1] |
| `bench 08` | `hysteresis chatter check` | 50,000 | `3.292ms` | `~65.84ns` | `ok` | Suppresses boundary chatter using hysteresis margin[cite: 1] |
| `bench 09` | `precise sample ring` | 50,000 | `10.5913ms` | `~211.83ns` | `ok` | Stack ring buffer push with oldest overwrite[cite: 1] |
| `bench 10` | `frame encode/decode` | 50,000 | `19.7104ms` | `~394.21ns` | `ok` | Encodes header + payload and decodes exact quats[cite: 1] |
| `bench 11` | `error paths` | 50,000 | `8.6443ms` | `~172.89ns` | `ok` | Checks buffer full and small output slice errors[cite: 1] |
| `bench 12` | `STRESS 16384 quats x 250 runs = 4096000 quats` | 250 runs (4,096,000 quats total) | `401.5521ms` | `1.606208ms` / run (`~98.05ns` / quat) | `ok` | High-volume streaming, ring, hysteresis, framing & unpack[cite: 1] |

## Project Structure

```text
quat_sensor/
├── Cargo.toml
└── src/
    ├── lib.rs
    ├── quat.rs
    ├── reading.rs
    ├── buffer.rs
    └── frame.rs
```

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
        buf.as_bytes(),
        &mut wire,
    )
    .expect("frame encodes cleanly");

    let _wire_slice = &wire[..frame_len];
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