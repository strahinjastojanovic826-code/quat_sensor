use quat_sensor::buffer::QuatBuffer;
use quat_sensor::frame::{collect_frame_quats, encode_frame, FrameError, HEADER_LEN};
use quat_sensor::quat::{pack_four, unpack_four, Quat};
use quat_sensor::reading::{PreciseReading, SensorKind, SensorThresholds};
use quat_sensor::stream::{cobs_encode_with_delimiter, StreamFramer};

fn main() {
    println!("=== [EXAMPLE 1] Quaternary Packing, Framed Telemetry & COBS Stream ===");

    let thresholds = SensorThresholds::default();
    let mut buf = QuatBuffer::<4>::new();

    let readings = [
        PreciseReading::new(SensorKind::Temperature, 12.0),  // Q01 (01)
        PreciseReading::new(SensorKind::Temperature, 45.0),  // Q10 (10)
        PreciseReading::new(SensorKind::Temperature, 82.0),  // Q11 (11)
        PreciseReading::new(SensorKind::Temperature, -5.0),  // Q00 (00)
    ];

    for (idx, r) in readings.iter().enumerate() {
        let q = thresholds.temperature.classify(r.value);
        buf.push_quat(q).expect("buffer should accept 4 quats");
        println!(
            "[step {}] kind={:?}, raw_value={:.2} -> quat={:?} (bits={:02b}), pending_len={}, packed_bytes_len={}",
            idx + 1,
            r.kind,
            r.value,
            q,
            q.as_bits(),
            buf.pending_quats_len(),
            buf.packed_bytes_len()
        );
    }

    let raw_unpacked_equiv = readings.len(); // 1 byte per symbol if stored raw in u8
    let packed_bytes = buf.as_bytes();
    println!(
        "[packing] 4 quats packed into {} byte(s) [0b{:08b}] vs {} raw byte(s) -> payload saving: {}%",
        packed_bytes.len(),
        packed_bytes[0],
        raw_unpacked_equiv,
        ((raw_unpacked_equiv - packed_bytes.len()) * 100) / raw_unpacked_equiv
    );

    let unpacked = unpack_four(packed_bytes[0]);
    println!("[unpack_four] unpacked back into 4 quats: {:?}", unpacked);

    let mut wire_frame = [0u8; HEADER_LEN + 8];
    let seq: u8 = 17;
    let timestamp_ms: u32 = 42_500;
    let frame_len = encode_frame(
        SensorKind::Temperature,
        4,
        seq,
        timestamp_ms,
        packed_bytes,
        &mut wire_frame,
    )
    .expect("frame encoding should succeed");

    println!(
        "[frame::encode] total_frame_len={} bytes (header={}B + payload={}B), seq={}, timestamp_ms={}",
        frame_len,
        HEADER_LEN,
        packed_bytes.len(),
        seq,
        timestamp_ms
    );

    let mut cobs_stream = [0u8; 64];
    let cobs_len = cobs_encode_with_delimiter(&wire_frame[..frame_len], &mut cobs_stream)
        .expect("COBS encode should succeed");
    println!(
        "[stream::cobs] encoded stream len={} bytes (with 0x00 delimiter): {:02X?}",
        cobs_len,
        &cobs_stream[..cobs_len]
    );

    // Simulate byte-by-byte reception from a noisy UART/serial stream (plus leading noise byte)
    let mut framer = StreamFramer::<64>::new();
    let mut decoded_frame = [0u8; 32];
    let mut recovered_len: Option<usize> = None;

    let noisy_stream_prefix = [0xAAu8, 0x55u8, 0x00u8]; // stray noise + delimiter sync
    for &b in &noisy_stream_prefix {
        let _ = framer.push_byte(b, &mut decoded_frame);
    }
    for (i, &b) in cobs_stream[..cobs_len].iter().enumerate() {
        if let Some(len) = framer
            .push_byte(b, &mut decoded_frame)
            .expect("stream byte push should succeed")
        {
            println!(
                "[stream::framer] complete frame recovered at stream byte index {} -> raw_len={} bytes",
                i, len
            );
            recovered_len = Some(len);
        }
    }

    let raw_len = recovered_len.expect("frame should be recovered");
    let mut decoded_quats = [Quat::Q00; 4];
    let (header, count) = collect_frame_quats(&decoded_frame[..raw_len], &mut decoded_quats)
        .expect("frame decode & CRC check should pass");
    println!(
        "[frame::decode] OK -> kind={:?}, quat_count={}, seq={}, timestamp_ms={}, crc16=0x{:04X}, quats={:?}",
        header.kind,
        count,
        header.seq,
        header.timestamp_ms,
        header.crc16,
        &decoded_quats[..count]
    );

    // Test CRC corruption detection
    let mut tampered = [0u8; HEADER_LEN + 8];
    tampered[..raw_len].copy_from_slice(&decoded_frame[..raw_len]);
    tampered[raw_len - 1] ^= 0x01; // flip 1 bit in payload
    match collect_frame_quats(&tampered[..raw_len], &mut decoded_quats) {
        Err(FrameError::CrcMismatch { expected, actual }) => {
            println!(
                "[frame::crc_check] Tampered frame rejected as expected! expected_crc=0x{:04X}, actual_crc=0x{:04X}",
                expected, actual
            );
        }
        other => println!("[frame::crc_check] Unexpected result: {:?}", other),
    }

    let manual_byte = pack_four(Quat::Q00, Quat::Q01, Quat::Q10, Quat::Q11);
    println!("[pack_four] manual sample byte = 0x{:02X} (0b{:08b})", manual_byte, manual_byte);
}