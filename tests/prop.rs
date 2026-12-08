use proptest::prelude::*;
use quat_sensor::buffer::QuatBuffer;
use quat_sensor::frame::{collect_frame_quats, encode_frame, FrameError, HEADER_LEN};
use quat_sensor::quat::{pack_four, unpack_four, Quat, SpatialQuatPack, TemporalDeltaEncoder};
use quat_sensor::reading::SensorKind;
use quat_sensor::stream::{cobs_encode_with_delimiter, StreamFramer};
use quat_sensor::wire::{read_u32, write_u32, Endianness};

fn arb_quat() -> impl Strategy<Value = Quat> {
    prop_oneof![
        Just(Quat::Q00),
        Just(Quat::Q01),
        Just(Quat::Q10),
        Just(Quat::Q11),
    ]
}

fn arb_sensor_kind() -> impl Strategy<Value = SensorKind> {
    prop_oneof![
        Just(SensorKind::Temperature),
        Just(SensorKind::Pressure),
        Just(SensorKind::Vibration),
    ]
}

fn arb_endianness() -> impl Strategy<Value = Endianness> {
    prop_oneof![Just(Endianness::Little), Just(Endianness::Big),]
}

proptest! {
    #[test]
    fn prop_pack_and_unpack_four_roundtrip(
        q0 in arb_quat(),
        q1 in arb_quat(),
        q2 in arb_quat(),
        q3 in arb_quat(),
    ) {
        let byte = pack_four(q0, q1, q2, q3);
        let unpacked = unpack_four(byte);
        prop_assert_eq!(unpacked, [q0, q1, q2, q3]);
    }

    #[test]
    fn prop_quat_buffer_and_unpack_roundtrip(quats in prop::collection::vec(arb_quat(), 0..=64)) {
        let mut buf = QuatBuffer::<16>::new();
        for &q in &quats {
            buf.push_quat(q).unwrap();
        }
        buf.flush_partial_with_pad(Quat::Q00).unwrap();

        let needed = buf.packed_bytes_len().saturating_mul(4);
        let mut out = [Quat::Q00; 64];
        let written = buf.unpack_packed_into(&mut out[..needed]).unwrap();
        prop_assert_eq!(written, needed);
        prop_assert_eq!(&out[..quats.len()], &quats[..]);
    }

    #[test]
    fn prop_frame_encode_decode_and_crc_corruption(
        kind in arb_sensor_kind(),
        quats in prop::collection::vec(arb_quat(), 1..=32),
        seq in any::<u8>(),
        timestamp_ms in any::<u32>(),
        corrupt_mask in 1u8..=0xFF,
    ) {
        let mut buf = QuatBuffer::<8>::new();
        for &q in &quats {
            buf.push_quat(q).unwrap();
        }
        buf.flush_partial_with_pad(Quat::Q00).unwrap();

        let packed = buf.as_bytes();
        let quat_count = quats.len() as u8;
        let mut wire = [0u8; HEADER_LEN + 8];
        let wire_len = encode_frame(kind, quat_count, seq, timestamp_ms, packed, &mut wire).unwrap();

        let mut decoded_quats = [Quat::Q00; 32];
        let (hdr, count) = collect_frame_quats(&wire[..wire_len], &mut decoded_quats).unwrap();
        prop_assert_eq!(hdr.kind, kind);
        prop_assert_eq!(hdr.seq, seq);
        prop_assert_eq!(hdr.timestamp_ms, timestamp_ms);
        prop_assert_eq!(count, quats.len());
        prop_assert_eq!(&decoded_quats[..count], &quats[..]);

        // Flip bits inside payload and assert CRC-16 catches the modification
        let mut bad_wire = [0u8; HEADER_LEN + 8];
        bad_wire[..wire_len].copy_from_slice(&wire[..wire_len]);
        let payload_idx = HEADER_LEN + (packed.len() - 1);
        bad_wire[payload_idx] ^= corrupt_mask;

        let err = collect_frame_quats(&bad_wire[..wire_len], &mut decoded_quats).unwrap_err();
        let res = collect_frame_quats(&bad_wire[..wire_len], &mut decoded_quats);
        prop_assert!(res.is_err());
        assert!(matches!(res.unwrap_err(), FrameError::CrcMismatch { .. }));
    }

    #[test]
    fn prop_cobs_stream_framer_roundtrip(raw in prop::collection::vec(any::<u8>(), 1..=48)) {
        let mut encoded = [0u8; 128];
        let enc_len = cobs_encode_with_delimiter(&raw, &mut encoded).unwrap();

        let mut framer = StreamFramer::<128>::new();
        let mut decoded = [0u8; 64];
        let mut result: Option<usize> = None;

        for &b in &encoded[..enc_len] {
            if let Some(dlen) = framer.push_byte(b, &mut decoded).unwrap() {
                result = Some(dlen);
            }
        }

        let dlen = result.expect("frame delimiter should complete decoding");
        prop_assert_eq!(dlen, raw.len());
        prop_assert_eq!(&decoded[..dlen], &raw[..]);
    }

    #[test]
    fn prop_spatial_and_step_delta_roundtrip(
        c0 in arb_quat(),
        c1 in arb_quat(),
        c2 in arb_quat(),
        c3 in arb_quat(),
        steps in prop::collection::vec(prop_oneof![Just(Quat::Q01), Just(Quat::Q10)], 1..=16),
    ) {
        let pack = SpatialQuatPack::from_channels(c0, c1, c2, c3);
        prop_assert_eq!(pack.to_channels(), [c0, c1, c2, c3]);

        let mut enc = TemporalDeltaEncoder::new(Quat::Q01);
        let mut expected_states = [Quat::Q00; 16];
        let mut deltas = [Quat::Q00; 16];

        for (i, &delta_cmd) in steps.iter().enumerate() {
            let cur_lvl = (enc.current_state().as_bits() & 0b11) as i8;
            let next_lvl: u8 = match delta_cmd {
                Quat::Q01 => (cur_lvl + 1).clamp(0, 3) as u8,
                Quat::Q10 => (cur_lvl - 1).clamp(0, 3) as u8,
                other => other.as_bits() & 0b11,
            };
            let next_q = Quat::from_bits(next_lvl);
            deltas[i] = enc.encode_next(next_q);
            expected_states[i] = next_q;
        }

        let mut packed_deltas = [0u8; 4];
        let mut idx = 0usize;
        for chunk in deltas[..steps.len()].chunks(4) {
            let d0 = chunk[0];
            let d1 = *chunk.get(1).unwrap_or(&Quat::Q00);
            let d2 = *chunk.get(2).unwrap_or(&Quat::Q00);
            let d3 = *chunk.get(3).unwrap_or(&Quat::Q00);
            packed_deltas[idx] = pack_four(d0, d1, d2, d3);
            idx += 1;
        }

        let mut reconstructed = [Quat::Q00; 16];
        let count = TemporalDeltaEncoder::decode_deltas(
            Quat::Q01,
            &packed_deltas[..idx],
            steps.len(),
            &mut reconstructed,
        )
        .unwrap();

        prop_assert_eq!(count, steps.len());
        prop_assert_eq!(&reconstructed[..count], &expected_states[..steps.len()]);
    }

    #[test]
    fn prop_wire_u32_endianness_roundtrip(val in any::<u32>(), endian in arb_endianness()) {
        let mut bytes = [0u8; 4];
        write_u32(&mut bytes, val, endian).unwrap();
        let back = read_u32(&bytes, endian).unwrap();
        prop_assert_eq!(back, val);
    }
}