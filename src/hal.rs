use crate::buffer::{BufferError, QuatBuffer};
use crate::quat::Quat;
use crate::reading::{PreciseReading, SensorKind, SensorThresholds};
use crate::wire::{write_u32, Endianness, WireError};

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum HalError {
    NoSample,
    BusFault,
    Buffer(BufferError),
    Wire(WireError),
}

impl From<BufferError> for HalError {
    fn from(err: BufferError) -> Self {
        Self::Buffer(err)
    }
}

impl From<WireError> for HalError {
    fn from(err: WireError) -> Self {
        Self::Wire(err)
    }
}

/// Hardware abstraction boundary for acquiring a sensor reading and a monotonic millisecond clock.
/// Implemented by board/MCU code; kept free of hardware register details in the core crate.
pub trait SensorSamplePort {
    fn poll_reading(&mut self) -> Result<Option<PreciseReading>, HalError>;
    fn now_ms(&self) -> u32;
}

/// Hardware abstraction boundary for transmitting packed quaternary bytes/frames.
pub trait FrameTransportPort {
    fn send_bytes(&mut self, bytes: &[u8]) -> Result<usize, HalError>;
}

/// Core quaternary sensor pipeline (`no_std`, zero heap allocation, architecture-independent).
pub struct SensorPipeline<const PACKED_CAP: usize> {
    pub thresholds: SensorThresholds,
    pub buffer: QuatBuffer<PACKED_CAP>,
    pub endian: Endianness,
}

impl<const PACKED_CAP: usize> SensorPipeline<PACKED_CAP> {
    pub const fn new(thresholds: SensorThresholds, endian: Endianness) -> Self {
        Self {
            thresholds,
            buffer: QuatBuffer::new(),
            endian,
        }
    }

    /// Polls the sensor port once, classifies into a 2-bit `Quat` (`00`, `01`, `10`, `11`),
    /// and pushes into the 4-per-byte `QuatBuffer`[cite: 8, 12].
    pub fn step_sample<P: SensorSamplePort>(&mut self, port: &mut P) -> Result<bool, HalError> {
        let Some(reading) = port.poll_reading()? else {
            return Ok(false);
        };
        let quat = match reading.kind {
            SensorKind::Temperature => self.thresholds.temperature.classify(reading.value),
            SensorKind::Pressure => self.thresholds.pressure.classify(reading.value),
            SensorKind::Vibration => self.thresholds.vibration.classify(reading.value),
        };
        self.buffer.push_quat(quat)?;
        Ok(true)
    }

    /// Flushes partial quaternary items with padding (`Quat::Q00`) and transmits packed bytes
    /// prefixed with a fixed-width `u32` timestamp in configured `Endianness`.
    pub fn flush_and_send<P: SensorSamplePort, T: FrameTransportPort>(
        &mut self,
        clock: &P,
        transport: &mut T,
        scratch: &mut [u8],
    ) -> Result<usize, HalError> {
        self.buffer.flush_partial_with_pad(Quat::Q00)?;
        let packed = self.buffer.as_bytes();
        let needed = 4 + packed.len();
        if scratch.len() < needed {
            return Err(HalError::Wire(WireError::BufferTooSmall));
        }

        write_u32(&mut scratch[..4], clock.now_ms(), self.endian)?;
        scratch[4..needed].copy_from_slice(packed);

        let sent = transport.send_bytes(&scratch[..needed])?;
        self.buffer.clear();
        Ok(sent)
    }
}