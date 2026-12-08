use quat_sensor::hal::{FrameTransportPort, HalError, SensorPipeline, SensorSamplePort};
use quat_sensor::reading::{PreciseReading, SensorKind, SensorThresholds};
use quat_sensor::wire::{read_u16, read_u32, write_u16, write_u32, AlignedWordBuf, Endianness};

struct SimulatedSensorHal {
    readings: [Option<PreciseReading>; 4],
    cursor: usize,
    clock_ms: u32,
}

impl SensorSamplePort for SimulatedSensorHal {
    fn poll_reading(&mut self) -> Result<Option<PreciseReading>, HalError> {
        if self.cursor >= self.readings.len() {
            return Ok(None);
        }
        let sample = self.readings[self.cursor];
        self.cursor += 1;
        self.clock_ms = self.clock_ms.wrapping_add(250);
        Ok(sample)
    }

    fn now_ms(&self) -> u32 {
        self.clock_ms
    }
}

struct SimulatedUartTransport {
    tx_count: usize,
    last_packet_len: usize,
}

impl FrameTransportPort for SimulatedUartTransport {
    fn send_bytes(&mut self, bytes: &[u8]) -> Result<usize, HalError> {
        self.tx_count += 1;
        self.last_packet_len = bytes.len();
        println!(
            "[hal::transport] TX #{} sent {} bytes over wire: {:02X?}",
            self.tx_count,
            bytes.len(),
            bytes
        );
        Ok(bytes.len())
    }
}

fn main() {
    println!("=== [EXAMPLE 3] Endianness, Fixed Widths, Alignment & HAL Decoupling ===");

    // 1. Fixed-width endianness encoding/decoding
    let mut u16_le = [0u8; 2];
    let mut u16_be = [0u8; 2];
    write_u16(&mut u16_le, 0x1234, Endianness::Little).unwrap();
    write_u16(&mut u16_be, 0x1234, Endianness::Big).unwrap();
    println!(
        "[wire::u16] val=0x1234 -> LE={:02X?} (decoded=0x{:04X}), BE={:02X?} (decoded=0x{:04X})",
        u16_le,
        read_u16(&u16_le, Endianness::Little).unwrap(),
        u16_be,
        read_u16(&u16_be, Endianness::Big).unwrap()
    );

    let mut u32_le = [0u8; 4];
    let mut u32_be = [0u8; 4];
    write_u32(&mut u32_le, 0xA1B2_C3D4, Endianness::Little).unwrap();
    write_u32(&mut u32_be, 0xA1B2_C3D4, Endianness::Big).unwrap();
    println!(
        "[wire::u32] val=0xA1B2C3D4 -> LE={:02X?} (decoded=0x{:08X}), BE={:02X?} (decoded=0x{:08X})",
        u32_le,
        read_u32(&u32_le, Endianness::Little).unwrap(),
        u32_be,
        read_u32(&u32_be, Endianness::Big).unwrap()
    );

    // 2. 4-byte aligned buffer and documented unsafe word write
    let mut aligned = AlignedWordBuf::<4>::new();
    // SAFETY: `word_idx = 2` is strictly less than `WORDS = 4`, and `AlignedWordBuf` enforces
    // `#[repr(C, align(4))]` so `words` is 4-byte aligned for `u32` access.
    unsafe {
        aligned
            .write_word_unchecked(2, 0xCAFE_BABE)
            .expect("aligned word write should succeed");
    }
    println!(
        "[wire::aligned] byte_len={}, align_of::<u32>()={}, words[2]=0x{:08X}",
        aligned.byte_len(),
        core::mem::align_of::<u32>(),
        aligned.words[2]
    );

    // 3. Decoupled HAL port + transport driving core SensorPipeline
    let mut hal_port = SimulatedSensorHal {
        readings: [
            Some(PreciseReading::new(SensorKind::Temperature, 18.0)), // Q01
            Some(PreciseReading::new(SensorKind::Pressure, 6.2)),     // Q10
            Some(PreciseReading::new(SensorKind::Vibration, 5.5)),    // Q11
            None,
        ],
        cursor: 0,
        clock_ms: 10_000,
    };
    let mut transport = SimulatedUartTransport {
        tx_count: 0,
        last_packet_len: 0,
    };

    let mut pipeline = SensorPipeline::<4>::new(SensorThresholds::default(), Endianness::Big);
    while pipeline.step_sample(&mut hal_port).unwrap() {
        println!(
            "[pipeline::step] buffered quats so far: total_quats_len={}, packed_bytes_len={}",
            pipeline.buffer.total_quats_len(),
            pipeline.buffer.packed_bytes_len()
        );
    }

    let mut scratch = [0u8; 32];
    let sent_bytes = pipeline
        .flush_and_send(&hal_port, &mut transport, &mut scratch)
        .unwrap();
    println!(
        "[pipeline::flush_and_send] flushed & transmitted {} bytes (with BigEndian u32 timestamp={}) and cleared buffer (total_quats_len={})",
        sent_bytes,
        hal_port.now_ms(),
        pipeline.buffer.total_quats_len()
    );
}