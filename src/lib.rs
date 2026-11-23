#![no_std]

pub mod buffer;
pub mod frame;
pub mod quat;
pub mod reading;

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
                black_box(2),
                black_box(buf.as_bytes()),
                &mut wire,
            )
            .unwrap();
            let (header, count) = collect_frame_quats(&wire[..wire_len], &mut out).unwrap();
            debug_assert_eq!(header.kind, SensorKind::Vibration);
            debug_assert_eq!(count, 2);
            debug_assert_eq!(out[..2], [Quat::Q10, Quat::Q11]);
        });

        let wire_len = encode_frame(SensorKind::Vibration, 2, buf.as_bytes(), &mut wire).unwrap();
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

        let bad_magic = [0x00, 1, 0, 0];
        assert_eq!(FrameHeader::decode(&bad_magic), Err(FrameError::InvalidMagic));

        let bad_kind = [FRAME_MAGIC, 99, 0, 0];
        assert_eq!(
            FrameHeader::decode(&bad_kind),
            Err(FrameError::InvalidSensorKind)
        );

        let over_count = [FRAME_MAGIC, 1, 5, 1]; // 1 byte holds at most 4 quats
        assert_eq!(
            FrameHeader::decode(&over_count),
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
}