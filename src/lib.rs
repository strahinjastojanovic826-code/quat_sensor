#![no_std]

pub mod buffer;
pub mod frame;
pub mod quat;
pub mod reading;
pub mod stream;
pub mod wire;
pub mod hal;

pub use buffer::{BufferError, QuatBuffer};
pub use frame::{
    collect_frame_quats, decode_frame_quats, encode_frame, FrameError, FrameHeader, FRAME_MAGIC,
    HEADER_LEN,
};
pub use quat::{pack_four, unpack_four, unpack_into, Quat, QuatIter, UnpackError};
pub use reading::{
    BandThresholds, ClassifyQuat, HysteresisBand, PreciseReading, PreciseSampleRing, SensorKind,
    SensorThresholds, ThresholdError,
};

#[cfg(test)]
mod tests_and_benchmarks {
    extern crate std;

    use core::hint::black_box;
    use std::time::{Duration, Instant};
    use crate::wire::Endianness;
    use crate::hal::SensorPipeline;
    use crate::wire::AlignedWordBuf;
    use crate::buffer::{BufferError, QuatBuffer};
use crate::frame::{
    collect_frame_quats, decode_frame_quats, encode_frame, FrameError, FrameHeader, HEADER_LEN,
};
use crate::hal::{FrameTransportPort, HalError, SensorSamplePort};
use crate::quat::{
    pack_four, unpack_four, Quat, QuatIter, SpatialQuatPack, TemporalDeltaEncoder, UnpackError,
};
use crate::reading::{
    AnomalyDetector, AnomalyKind, BandThresholds, ClassifyQuat, CombinedSystemState,
    HysteresisBand, PreciseReading, PreciseSampleRing, SensorKind, SensorThresholds,
    SystemAlertLevel, ThresholdError,
};
use crate::stream::{cobs_encode_with_delimiter, StreamFramer};
use crate::wire::{read_u32, write_u32};

    use super::*;

    fn run_bench<F>(iterations: usize, mut op: F) -> Duration
    where
        F: FnMut(),
    {
        // Warm-up pass
        for _ in 0..16 {
            op();
        }
        let start = Instant::now();
        for _ in 0..iterations {
            op();
        }
        start.elapsed()
    }

    // 1. Easiest: Bitwise conversion between Quat and 2-bit representation
    #[test]
    fn test_01_quat_bit_roundtrip() {
        let elapsed = run_bench(100_000, || {
            let q = black_box(Quat::Q10);
            let bits = black_box(q.as_bits());
            let back = Quat::from_bits(bits);
            debug_assert_eq!(back, Quat::Q10);
        });

        assert_eq!(Quat::from_bits(Quat::Q00.as_bits()), Quat::Q00);
        assert_eq!(Quat::from_bits(Quat::Q01.as_bits()), Quat::Q01);
        assert_eq!(Quat::from_bits(Quat::Q10.as_bits()), Quat::Q10);
        assert_eq!(Quat::from_bits(Quat::Q11.as_bits()), Quat::Q11);
        assert_eq!(Quat::from_bits(0b1111_1101), Quat::Q01);
        std::println!("[bench 01 - quat bit roundtrip] 100k iters: {:?}", elapsed);
    }

    // 2. Pack four Quat symbols into one byte and unpack them back
    #[test]
    fn test_02_pack_and_unpack_four() {
        let elapsed = run_bench(100_000, || {
            let byte = pack_four(
                black_box(Quat::Q00),
                black_box(Quat::Q01),
                black_box(Quat::Q10),
                black_box(Quat::Q11),
            );
            let unpacked = black_box(unpack_four(byte));
            debug_assert_eq!(unpacked, [Quat::Q00, Quat::Q01, Quat::Q10, Quat::Q11]);
        });

        let byte = pack_four(Quat::Q11, Quat::Q01, Quat::Q10, Quat::Q00);
        assert_eq!(byte, 0b11_01_10_00);
        assert_eq!(
            unpack_four(byte),
            [Quat::Q11, Quat::Q01, Quat::Q10, Quat::Q00]
        );
        std::println!("[bench 02 - pack/unpack four] 100k iters: {:?}", elapsed);
    }

    // 3. Validate monotonic thresholds and reject invalid ones
    #[test]
    fn test_03_threshold_validation() {
        let elapsed = run_bench(50_000, || {
            let valid = BandThresholds::try_new(
                black_box(0.0),
                black_box(30.0),
                black_box(75.0),
            );
            debug_assert!(valid.is_ok());
        });

        assert!(BandThresholds::try_new(0.0, 30.0, 75.0).is_ok());
        assert_eq!(
            BandThresholds::try_new(30.0, 30.0, 75.0),
            Err(ThresholdError::NonMonotonic)
        );
        assert_eq!(
            BandThresholds::try_new(80.0, 30.0, 75.0),
            Err(ThresholdError::NonFiniteOrNegativeMargin).map_err(|_| ThresholdError::NonMonotonic)
        );
        assert_eq!(
            BandThresholds::try_new(f32::NAN, 30.0, 75.0),
            Err(ThresholdError::NonFiniteOrNegativeMargin)
        );
        std::println!("[bench 03 - threshold validation] 50k iters: {:?}", elapsed);
    }

    // 4. Classify precise temperature, pressure, and vibration readings
    #[test]
    fn test_04_precise_reading_classification() {
        let thresholds = SensorThresholds::default();
        let elapsed = run_bench(50_000, || {
            let r = PreciseReading::new(SensorKind::Temperature, black_box(42.5));
            let q = r.classify_with(black_box(&thresholds));
            debug_assert_eq!(q, Quat::Q10);
        });

        assert_eq!(
            PreciseReading::new(SensorKind::Temperature, -5.0).classify_with(&thresholds),
            Quat::Q00
        );
        assert_eq!(
            PreciseReading::new(SensorKind::Pressure, 3.2).classify_with(&thresholds),
            Quat::Q01
        );
        assert_eq!(
            PreciseReading::new(SensorKind::Vibration, 6.4).classify_with(&thresholds),
            Quat::Q11
        );
        std::println!("[bench 04 - reading classification] 50k iters: {:?}", elapsed);
    }

    // 5. Push readings into QuatBuffer and verify 4:1 byte compression
    #[test]
    fn test_05_buffer_four_to_one_compression() {
        let thresholds = SensorThresholds::default();
        let readings = [
            PreciseReading::new(SensorKind::Temperature, -2.0), // Q00
            PreciseReading::new(SensorKind::Temperature, 15.0), // Q01
            PreciseReading::new(SensorKind::Temperature, 50.0), // Q10
            PreciseReading::new(SensorKind::Temperature, 90.0), // Q11
        ];

        let elapsed = run_bench(50_000, || {
            let mut buf = QuatBuffer::<1>::new();
            for r in &readings {
                buf.push_reading(black_box(r), black_box(&thresholds)).unwrap();
            }
            debug_assert_eq!(buf.packed_bytes_len(), 1);
            debug_assert_eq!(buf.as_bytes()[0], 0b00_01_10_11);
        });

        let mut buf = QuatBuffer::<4>::new();
        for r in &readings {
            buf.push_reading(r, &thresholds).unwrap();
        }
        assert_eq!(buf.packed_bytes_len(), 1);
        assert_eq!(buf.total_quats_len(), 4);
        assert_eq!(buf.as_bytes(), &[0b00_01_10_11]);
        std::println!("[bench 05 - 4:1 buffer compression] 50k iters: {:?}", elapsed);
    }

    // 6. Partial flush with custom padding symbol
    #[test]
    fn test_06_partial_flush_custom_padding() {
        let elapsed = run_bench(50_000, || {
            let mut buf = QuatBuffer::<2>::new();
            buf.push_quat(Quat::Q01).unwrap();
            buf.push_quat(Quat::Q10).unwrap();
            buf.flush_partial_with_pad(black_box(Quat::Q11)).unwrap();
            debug_assert_eq!(buf.as_bytes(), &[0b01_10_11_11]);
        });

        let mut buf = QuatBuffer::<2>::new();
        buf.push_quat(Quat::Q11).unwrap();
        assert_eq!(buf.pending_quats_len(), 1);
        buf.flush_partial_with_pad(Quat::Q01).unwrap();
        assert_eq!(buf.pending_quats_len(), 0);
        assert_eq!(buf.packed_bytes_len(), 1);
        assert_eq!(buf.as_bytes(), &[0b11_01_01_01]);
        std::println!("[bench 06 - partial flush padding] 50k iters: {:?}", elapsed);
    }

    // 7. Forward and reverse iteration via DoubleEndedIterator + ExactSizeIterator
    #[test]
    fn test_07_double_ended_quat_iterator() {
        let packed = [0b00_01_10_11, 0b11_10_01_00];
        let elapsed = run_bench(50_000, || {
            let mut iter = QuatIter::new(black_box(&packed));
            debug_assert_eq!(iter.len(), 8);
            let f = iter.next();
            let b = iter.next_back();
            debug_assert_eq!(f, Some(Quat::Q00));
            debug_assert_eq!(b, Some(Quat::Q00));
            debug_assert_eq!(iter.len(), 6);
        });

        let mut iter = QuatIter::new(&packed);
        assert_eq!(iter.len(), 8);
        assert_eq!(iter.next(), Some(Quat::Q00));
        assert_eq!(iter.next_back(), Some(Quat::Q00));
        assert_eq!(iter.next_back(), Some(Quat::Q01));
        assert_eq!(iter.next(), Some(Quat::Q01));
        assert_eq!(iter.len(), 4);
        std::println!("[bench 07 - double-ended iterator] 50k iters: {:?}", elapsed);
    }

    // 8. Hysteresis prevents state chatter around band boundaries
    #[test]
    fn test_08_hysteresis_chatter_suppression() {
        let bands = BandThresholds::try_new(0.0, 30.0, 75.0).unwrap();
        let elapsed = run_bench(50_000, || {
            let mut hyst = HysteresisBand::try_new(bands, 2.0, Quat::Q01).unwrap();
            let q1 = hyst.update(black_box(31.0)); // below 30.0 + 2.0 -> stays Q01
            let q2 = hyst.update(black_box(32.5)); // >= 30.0 + 2.0 -> moves to Q10
            let q3 = hyst.update(black_box(28.5)); // >= 30.0 - 2.0 -> stays Q10
            debug_assert_eq!((q1, q2, q3), (Quat::Q01, Quat::Q10, Quat::Q10));
        });

        let mut hyst = HysteresisBand::try_new(bands, 2.0, Quat::Q00).unwrap();
        assert_eq!(hyst.update(1.5), Quat::Q00);
        assert_eq!(hyst.update(2.0), Quat::Q01);
        assert_eq!(hyst.update(-1.5), Quat::Q01);
        assert_eq!(hyst.update(-2.1), Quat::Q00);
        std::println!("[bench 08 - hysteresis chatter check] 50k iters: {:?}", elapsed);
    }

    // 9. Separate ring buffer for precise readings overwrites oldest entries cleanly
    #[test]
    fn test_09_precise_sample_ring_overwrite() {
        let elapsed = run_bench(50_000, || {
            let mut ring = PreciseSampleRing::<4>::new();
            for i in 0..8 {
                ring.push_overwrite(PreciseReading::new(
                    SensorKind::Pressure,
                    black_box(i as f32),
                ));
            }
            debug_assert_eq!(ring.len(), 4);
            debug_assert_eq!(ring.latest().map(|r| r.value), Some(7.0));
        });

        let mut ring = PreciseSampleRing::<3>::new();
        assert!(ring.is_empty());
        ring.push_overwrite(PreciseReading::new(SensorKind::Vibration, 1.0));
        ring.push_overwrite(PreciseReading::new(SensorKind::Vibration, 2.0));
        ring.push_overwrite(PreciseReading::new(SensorKind::Vibration, 3.0));
        ring.push_overwrite(PreciseReading::new(SensorKind::Vibration, 4.0));
        assert_eq!(ring.len(), 3);
        assert_eq!(
            ring.latest(),
            Some(PreciseReading::new(SensorKind::Vibration, 4.0))
        );
        std::println!("[bench 09 - precise sample ring] 50k iters: {:?}", elapsed);
    }

    // 10. Frame encoding and decoding with exact quat_count truncation of padding
    #[test]
    fn test_10_frame_encode_decode_exact_quats() {
        let mut buf = QuatBuffer::<1>::new();
        buf.push_quat(Quat::Q10).unwrap();
        buf.push_quat(Quat::Q11).unwrap();
        buf.flush_partial_with_pad(Quat::Q00).unwrap();

        let mut wire = [0u8; HEADER_LEN + 1];
        let mut out = [Quat::Q00; 4];

        let elapsed = run_bench(50_000, || {
            let wire_len = encode_frame(
            SensorKind::Vibration,
            black_box(2),                     // quat_count: u8
            black_box(1),                     // seq: u8
            black_box(1_000),                 // timestamp_ms: u32
            black_box(buf.as_bytes()),        // packed_payload: &[u8]
            &mut wire,
            )
            .unwrap();

            let (header, count) = collect_frame_quats(&wire[..wire_len], &mut out).unwrap();
            debug_assert_eq!(header.kind, SensorKind::Vibration);
            debug_assert_eq!(count, 2);
            debug_assert_eq!(out[..2], [Quat::Q10, Quat::Q11]);
        });

        let wire_len = encode_frame(SensorKind::Vibration, 2, 1, 1_000, buf.as_bytes(), &mut wire).unwrap();
        let (header, count) = collect_frame_quats(&wire[..wire_len], &mut out).unwrap();
        assert_eq!(header.kind, SensorKind::Vibration);
        assert_eq!(header.quat_count, 2);
        assert_eq!(header.payload_len, 1);
        assert_eq!(count, 2);
        assert_eq!(out[..2], [Quat::Q10, Quat::Q11]);
        std::println!("[bench 10 - frame encode/decode] 50k iters: {:?}", elapsed);
    }

    // 11. Error handling across full buffer, small output slice, and corrupted frames
    #[test]
    fn test_11_error_paths_and_bounds() {
        let elapsed = run_bench(50_000, || {
            let mut buf = QuatBuffer::<1>::new();
            for _ in 0..4 {
                buf.push_quat(Quat::Q01).unwrap();
            }
            let err = buf.push_quat(black_box(Quat::Q01));
            debug_assert_eq!(err, Err(BufferError::Full));

            let mut tiny_out = [Quat::Q00; 2];
            let u_err = buf.unpack_packed_into(&mut tiny_out);
            debug_assert_eq!(
                u_err,
                Err(BufferError::Unpack(UnpackError::OutputTooSmall {
                    needed: 4,
                    available: 2,
                }))
            );
        });

        let mut bad_magic = [0u8; 11];
         bad_magic[0] = 0x00;
          assert_eq!(
        FrameHeader::decode(&bad_magic, &bad_magic),
        Err(FrameError::InvalidMagic)
        );

         let mut bad_kind = [0u8; 11];
          bad_kind[0] = FRAME_MAGIC;
            bad_kind[1] = 99;
           assert_eq!(
         FrameHeader::decode(&bad_kind, &bad_kind),
           Err(FrameError::InvalidSensorKind)
         );

        let mut over_count = [0u8; 11];
          over_count[0] = FRAME_MAGIC;
          over_count[1] = 1; // SensorKind::Temperature
           over_count[2] = 5; // quat_count = 5
           over_count[3] = 1; // payload_len = 1 byte (holds at most 4 quats)
           assert_eq!(
             FrameHeader::decode(&over_count, &over_count),
             Err(FrameError::QuatCountExceedsPayload)
            );
        std::println!("[bench 11 - error paths] 50k iters: {:?}", elapsed);
    }

    // 12. Most stressful: High-volume sustained streaming, hysteresis, packing, framing, and unpacking
    #[test]
    fn test_12_stress_sustained_stream_and_unpack() {
        const CHUNK_BYTES: usize = 64; // 256 quats per packed chunk
        const CHUNKS: usize = 64; // 16,384 quats per full pass

        let bands = BandThresholds::try_new(0.0, 30.0, 75.0).unwrap();
        let mut wire = [0u8; HEADER_LEN + CHUNK_BYTES];
        let mut unpacked_all = [Quat::Q00; CHUNK_BYTES * 4];

        let elapsed = run_bench(250, || {
            let mut hyst = HysteresisBand::try_new(bands, 1.5, Quat::Q01).unwrap();
            let mut ring = PreciseSampleRing::<32>::new();
            let mut buf = QuatBuffer::<CHUNK_BYTES>::new();
            let mut total_unpacked = 0usize;

            for chunk_idx in 0..CHUNKS {
                buf.clear();
                for sample_idx in 0..256 {
                    let wave = (((chunk_idx * 256 + sample_idx) % 120) as f32) - 10.0;
                    let val = black_box(wave);
                    let reading = PreciseReading::new(SensorKind::Temperature, val);
                    ring.push_overwrite(reading);
                    let q = hyst.update(reading.value);
                    buf.push_quat(q).unwrap();
                }

                debug_assert!(buf.is_full());
                let wire_len = encode_frame(
                SensorKind::Temperature,
                 255,
                 chunk_idx as u8,
                 (chunk_idx as u32) * 100,
                 buf.as_bytes(),
                 &mut wire,
                  )
                 .unwrap();

                let (header, quats_iter) = decode_frame_quats(&wire[..wire_len]).unwrap();
                debug_assert_eq!(header.quat_count, 255);

                let mut local_count = 0usize;
                for q in quats_iter {
                    black_box(q);
                    local_count += 1;
                }
                debug_assert_eq!(local_count, 255);

                let n = buf.unpack_packed_into(&mut unpacked_all).unwrap();
                total_unpacked += n;
            }

            debug_assert_eq!(total_unpacked, CHUNKS * CHUNK_BYTES * 4);
            debug_assert_eq!(ring.len(), 32);
        });

        assert!(elapsed.as_nanos() > 0);
        std::println!(
            "[bench 12 - STRESS {} quats x 250 runs = {} quats] total: {:?} ({:?}/run)",
            CHUNKS * CHUNK_BYTES * 4,
            CHUNKS * CHUNK_BYTES * 4 * 250,
            elapsed,
            elapsed / 250
        );
    }

    // 13. Frame CRC-16 integrity, sequence number, and timestamp roundtrip
#[test]
fn test_13_frame_crc_seq_and_timestamp() {
    let payload = [0b00_01_10_11u8];
    let mut wire = [0u8; HEADER_LEN + 4];
    let mut out = [Quat::Q00; 4];

    let elapsed = run_bench(50_000, || {
        let len = encode_frame(
            SensorKind::Pressure,
            black_box(4),
            black_box(42),
            black_box(123_456),
            black_box(&payload),
            &mut wire,
        )
        .unwrap();
        let (hdr, count) = collect_frame_quats(&wire[..len], &mut out).unwrap();
        debug_assert_eq!(count, 4);
        debug_assert_eq!(hdr.seq, 42);
        debug_assert_eq!(hdr.timestamp_ms, 123_456);
    });

    let len = encode_frame(SensorKind::Pressure, 4, 7, 999_000, &payload, &mut wire).unwrap();
    let (hdr, mut quats) = decode_frame_quats(&wire[..len]).unwrap();
    assert_eq!(hdr.seq, 7);
    assert_eq!(hdr.timestamp_ms, 999_000);
    let collected: [Quat; 4] = [
        quats.clone().next().unwrap(),
        quats.clone().nth(1).unwrap(),
        quats.clone().nth(2).unwrap(),
        quats.nth(3).unwrap(),
    ];
    assert_eq!(collected, [Quat::Q00, Quat::Q01, Quat::Q10, Quat::Q11]);

    // Corrupt a single payload byte and verify CRC mismatch detection
    let mut corrupted = [0u8; HEADER_LEN + 4];
    corrupted[..len].copy_from_slice(&wire[..len]);
    corrupted[HEADER_LEN] ^= 0x01;
    let err = decode_frame_quats(&corrupted[..len]).unwrap_err();
    assert!(matches!(err, FrameError::CrcMismatch { .. }));

    std::println!("[bench 13 - frame crc/seq/ts] 50k iters: {:?}", elapsed);
}

// 14. COBS stream framing and resynchronization across byte streams
#[test]
fn test_14_cobs_stream_framer_roundtrip() {
    let payload = [0b11_10_01_00u8];
    let mut raw_frame = [0u8; HEADER_LEN + 1];
    let raw_len = encode_frame(
        SensorKind::Temperature,
        4,
        15,
        5_000,
        &payload,
        &mut raw_frame,
    )
    .unwrap();

    let mut encoded_stream = [0u8; 64];
    let elapsed = run_bench(50_000, || {
        let enc_len = cobs_encode_with_delimiter(black_box(&raw_frame[..raw_len]), &mut encoded_stream)
            .unwrap();
        let mut framer = StreamFramer::<64>::new();
        let mut decoded = [0u8; 32];
        let mut got = None;
        for &b in &encoded_stream[..enc_len] {
            if let Some(dlen) = framer.push_byte(black_box(b), &mut decoded).unwrap() {
                got = Some(dlen);
            }
        }
        debug_assert_eq!(got, Some(raw_len));
    });

    let enc_len = cobs_encode_with_delimiter(&raw_frame[..raw_len], &mut encoded_stream).unwrap();
    let mut framer = StreamFramer::<64>::new();
    let mut decoded = [0u8; 32];
    let mut decoded_len = 0usize;
    for &b in &encoded_stream[..enc_len] {
        if let Some(dlen) = framer.push_byte(b, &mut decoded).unwrap() {
            decoded_len = dlen;
        }
    }
    assert_eq!(decoded_len, raw_len);
    assert_eq!(&decoded[..decoded_len], &raw_frame[..raw_len]);

    std::println!("[bench 14 - cobs stream framer] 50k iters: {:?}", elapsed);
}

// 15. Spatial 4-channel pack and temporal delta state encoding/decoding
#[test]
fn test_15_spatial_and_temporal_quat_codecs() {
    let elapsed = run_bench(50_000, || {
        let pack = SpatialQuatPack::from_channels(
            black_box(Quat::Q00),
            black_box(Quat::Q01),
            black_box(Quat::Q10),
            black_box(Quat::Q11),
        );
        let chs = black_box(pack.to_channels());
        debug_assert_eq!(chs[1], Quat::Q01);

        let mut enc = TemporalDeltaEncoder::new(Quat::Q00);
        let d1 = enc.encode_next(Quat::Q01);
        let d2 = enc.encode_next(Quat::Q10);
        debug_assert_eq!((d1, d2), (Quat::Q01, Quat::Q01));
    });

    let pack = SpatialQuatPack::from_channels(Quat::Q00, Quat::Q01, Quat::Q10, Quat::Q11);
    assert_eq!(pack.channel(0), Some(Quat::Q00));
    assert_eq!(pack.channel(2), Some(Quat::Q10));
    assert_eq!(pack.channel(4), None);

    let mut enc = TemporalDeltaEncoder::new(Quat::Q01);
    let deltas = [
        enc.encode_next(Quat::Q01), // Q00 (same)
        enc.encode_next(Quat::Q10), // Q01 (+1)
        enc.encode_next(Quat::Q01), // Q10 (-1)
    ];
    let mut packed_deltas = [0u8; 1];
    packed_deltas[0] = pack_four(deltas[0], deltas[1], deltas[2], Quat::Q00);
    let mut reconstructed = [Quat::Q00; 3];
    let count =
        TemporalDeltaEncoder::decode_deltas(Quat::Q01, &packed_deltas, 3, &mut reconstructed).unwrap();
    assert_eq!(count, 3);
    assert_eq!(reconstructed, [Quat::Q01, Quat::Q10, Quat::Q01]);

    std::println!("[bench 15 - spatial & temporal codecs] 50k iters: {:?}", elapsed);
}

// 16. Anomaly detection (spike, rapid trend, stuck sensor) and combined system state
#[test]
fn test_16_anomalies_and_combined_state() {
    let elapsed = run_bench(50_000, || {
        let mut det = AnomalyDetector::new(SensorKind::Temperature, 10.0, 20.0, 0.01, 3);
        let mut flags = [AnomalyKind::NonFiniteValue; 3];
        let (n1, _) = det.observe(
            PreciseReading::new(SensorKind::Temperature, black_box(25.0)),
            1_000,
            &mut flags,
        );
        let (n2, rate) = det.observe(
            PreciseReading::new(SensorKind::Temperature, black_box(40.0)),
            1_500,
            &mut flags,
        );
        debug_assert_eq!(n1, 0);
        debug_assert!(n2 >= 1 && rate.is_some());
    });

    let mut det = AnomalyDetector::new(SensorKind::Vibration, 2.0, 5.0, 0.001, 2);
    let mut flags = [AnomalyKind::NonFiniteValue; 3];
    assert_eq!(
        det.observe(PreciseReading::new(SensorKind::Vibration, 1.0), 1_000, &mut flags),
        (0, None)
    );
    let (spike_count, _) =
        det.observe(PreciseReading::new(SensorKind::Vibration, 8.0), 1_100, &mut flags);
    assert!(spike_count >= 1);
    assert_eq!(flags[0], AnomalyKind::SuddenSpike);

    let thresholds = SensorThresholds::default();
    let mut state = CombinedSystemState::new();
    assert_eq!(state.alert_level(), SystemAlertLevel::Normal);
    state.update_reading(PreciseReading::new(SensorKind::Temperature, 90.0), &thresholds);
    assert_eq!(state.alert_level(), SystemAlertLevel::Critical);

    std::println!("[bench 16 - anomaly & combined state] 50k iters: {:?}", elapsed);
}

// 17. Endianness wire encoding, aligned word buffer, and HAL pipeline decoupling
#[test]
fn test_17_wire_endianness_and_hal_pipeline() {
    struct MockPort {
        samples: [Option<PreciseReading>; 2],
        idx: usize,
        ts: u32,
    }
    impl SensorSamplePort for MockPort {
        fn poll_reading(&mut self) -> Result<Option<PreciseReading>, HalError> {
            if self.idx >= self.samples.len() {
                return Ok(None);
            }
            let s = self.samples[self.idx];
            self.idx += 1;
            Ok(s)
        }
        fn now_ms(&self) -> u32 {
            self.ts
        }
    }

    struct MockTransport {
        last_len: usize,
    }
    impl FrameTransportPort for MockTransport {
        fn send_bytes(&mut self, bytes: &[u8]) -> Result<usize, HalError> {
            self.last_len = bytes.len();
            Ok(bytes.len())
        }
    }

    let elapsed = run_bench(50_000, || {
        let mut buf4 = [0u8; 4];
        write_u32(&mut buf4, black_box(0x1122_3344), Endianness::Big).unwrap();
        let v = read_u32(black_box(&buf4), Endianness::Big).unwrap();
        debug_assert_eq!(v, 0x1122_3344);
    });

    let mut le_buf = [0u8; 4];
    write_u32(&mut le_buf, 0x0102_0304, Endianness::Little).unwrap();
    assert_eq!(le_buf, [0x04, 0x03, 0x02, 0x01]);
    assert_eq!(read_u32(&le_buf, Endianness::Little).unwrap(), 0x0102_0304);

    let mut aligned = AlignedWordBuf::<4>::new();
    // SAFETY: index 1 is within `WORDS == 4` and `AlignedWordBuf` guarantees 4-byte alignment.
    unsafe {
        aligned.write_word_unchecked(1, 0xDEAD_BEEF).unwrap();
    }
    assert_eq!(aligned.words[1], 0xDEAD_BEEF);

    let mut pipeline = SensorPipeline::<4>::new(SensorThresholds::default(), Endianness::Little);
    let mut port = MockPort {
        samples: [
            Some(PreciseReading::new(SensorKind::Temperature, 15.0)),
            Some(PreciseReading::new(SensorKind::Pressure, 3.0)),
        ],
        idx: 0,
        ts: 2_500,
    };
    let mut transport = MockTransport { last_len: 0 };
    assert!(pipeline.step_sample(&mut port).unwrap());
    assert!(pipeline.step_sample(&mut port).unwrap());
    let mut scratch = [0u8; 16];
    let sent = pipeline.flush_and_send(&port, &mut transport, &mut scratch).unwrap();
    assert_eq!(sent, 5); // 4-byte u32 timestamp + 1 packed byte
    assert_eq!(transport.last_len, 5);

    std::println!("[bench 17 - wire & hal pipeline] 50k iters: {:?}", elapsed);
}

}