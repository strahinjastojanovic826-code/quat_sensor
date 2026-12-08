use crate::quat::{Quat, QuatIter};
use crate::reading::SensorKind;

pub const FRAME_MAGIC: u8 = 0x51; // 'Q'
pub const HEADER_LEN: usize = 11; // magic(1) + kind(1) + quat_count(1) + payload_len(1) + seq(1) + timestamp_ms(4) + crc16(2)
pub const CRC_OFFSET: usize = 9;

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum FrameError {
    BufferTooSmall,
    TruncatedHeader,
    InvalidMagic,
    InvalidSensorKind,
    PayloadLengthMismatch,
    QuatCountExceedsPayload,
    CrcMismatch { expected: u16, actual: u16 },
}

pub const fn crc16_ccitt_false(data: &[u8]) -> u16 {
    let mut crc: u16 = 0xFFFF;
    let mut i = 0;
    while i < data.len() {
        crc ^= (data[i] as u16) << 8;
        let mut bit = 0;
        while bit < 8 {
            if (crc & 0x8000) != 0 {
                crc = (crc << 1) ^ 0x1021;
            } else {
                crc <<= 1;
            }
            bit += 1;
        }
        i += 1;
    }
    crc
}

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct FrameHeader {
    pub kind: SensorKind,
    pub quat_count: u8,
    pub payload_len: u8,
    pub seq: u8,
    pub timestamp_ms: u32,
    pub crc16: u16,
}

impl FrameHeader {
    pub const fn new(
        kind: SensorKind,
        quat_count: u8,
        payload_len: u8,
        seq: u8,
        timestamp_ms: u32,
    ) -> Self {
        Self {
            kind,
            quat_count,
            payload_len,
            seq,
            timestamp_ms,
            crc16: 0,
        }
    }

    pub fn encode(&mut self, out: &mut [u8], packed_payload: &[u8]) -> Result<usize, FrameError> {
        if out.len() < HEADER_LEN {
            return Err(FrameError::BufferTooSmall);
        }
        let max_quats = (self.payload_len as usize).saturating_mul(4);
        if (self.quat_count as usize) > max_quats {
            return Err(FrameError::QuatCountExceedsPayload);
        }

        out[0] = FRAME_MAGIC;
        out[1] = self.kind.as_code();
        out[2] = self.quat_count;
        out[3] = self.payload_len;
        out[4] = self.seq;

        let ts_bytes = self.timestamp_ms.to_le_bytes();
        out[5] = ts_bytes[0];
        out[6] = ts_bytes[1];
        out[7] = ts_bytes[2];
        out[8] = ts_bytes[3];

        let mut crc: u16 = 0xFFFF;
        let mut i = 0;
        while i < CRC_OFFSET {
            crc = step_crc16(crc, out[i]);
            i += 1;
        }
        let mut j = 0;
        while j < packed_payload.len() {
            crc = step_crc16(crc, packed_payload[j]);
            j += 1;
        }

        self.crc16 = crc;
        let crc_bytes = crc.to_le_bytes();
        out[9] = crc_bytes[0];
        out[10] = crc_bytes[1];

        Ok(HEADER_LEN)
    }

    pub fn decode(input: &[u8], full_frame: &[u8]) -> Result<Self, FrameError> {
        if input.len() < HEADER_LEN {
            return Err(FrameError::TruncatedHeader);
        }
        if input[0] != FRAME_MAGIC {
            return Err(FrameError::InvalidMagic);
        }
        let kind = SensorKind::from_code(input[1]).ok_or(FrameError::InvalidSensorKind)?;
        let quat_count = input[2];
        let payload_len = input[3];
        let seq = input[4];
        let timestamp_ms = u32::from_le_bytes([input[5], input[6], input[7], input[8]]);
        let crc16 = u16::from_le_bytes([input[9], input[10]]);

        let max_quats = (payload_len as usize).saturating_mul(4);
        if (quat_count as usize) > max_quats {
            return Err(FrameError::QuatCountExceedsPayload);
        }

        let expected_total = HEADER_LEN + (payload_len as usize);
        if full_frame.len() != expected_total {
            return Err(FrameError::PayloadLengthMismatch);
        }

        let mut actual_crc: u16 = 0xFFFF;
        let mut i = 0;
        while i < CRC_OFFSET {
            actual_crc = step_crc16(actual_crc, full_frame[i]);
            i += 1;
        }
        let mut j = HEADER_LEN;
        while j < full_frame.len() {
            actual_crc = step_crc16(actual_crc, full_frame[j]);
            j += 1;
        }

        if actual_crc != crc16 {
            return Err(FrameError::CrcMismatch {
                expected: crc16,
                actual: actual_crc,
            });
        }

        Ok(Self {
            kind,
            quat_count,
            payload_len,
            seq,
            timestamp_ms,
            crc16,
        })
    }
}

const fn step_crc16(mut crc: u16, byte: u8) -> u16 {
    crc ^= (byte as u16) << 8;
    let mut bit = 0;
    while bit < 8 {
        if (crc & 0x8000) != 0 {
            crc = (crc << 1) ^ 0x1021;
        } else {
            crc <<= 1;
        }
        bit += 1;
    }
    crc
}

pub fn encode_frame(
    kind: SensorKind,
    quat_count: u8,
    seq: u8,
    timestamp_ms: u32,
    packed_payload: &[u8],
    out: &mut [u8],
) -> Result<usize, FrameError> {
    let payload_len = u8::try_from(packed_payload.len()).map_err(|_| FrameError::BufferTooSmall)?;
    let total_len = HEADER_LEN + packed_payload.len();
    if out.len() < total_len {
        return Err(FrameError::BufferTooSmall);
    }

    let mut header = FrameHeader::new(kind, quat_count, payload_len, seq, timestamp_ms);
    header.encode(out, packed_payload)?;
    out[HEADER_LEN..total_len].copy_from_slice(packed_payload);
    Ok(total_len)
}

pub fn decode_frame_quats<'a>(
    frame: &'a [u8],
) -> Result<(FrameHeader, core::iter::Take<QuatIter<'a>>), FrameError> {
    if frame.len() < HEADER_LEN {
        return Err(FrameError::TruncatedHeader);
    }
    let header = FrameHeader::decode(&frame[..HEADER_LEN], frame)?;
    let body = &frame[HEADER_LEN..];
    if body.len() != header.payload_len as usize {
        return Err(FrameError::PayloadLengthMismatch);
    }
    let quats = QuatIter::new(body).take(header.quat_count as usize);
    Ok((header, quats))
}

pub fn collect_frame_quats(
    frame: &[u8],
    out: &mut [Quat],
) -> Result<(FrameHeader, usize), FrameError> {
    let (header, quats) = decode_frame_quats(frame)?;
    let count = header.quat_count as usize;
    if out.len() < count {
        return Err(FrameError::BufferTooSmall);
    }
    let mut written = 0;
    for q in quats {
        out[written] = q;
        written += 1;
    }
    Ok((header, written))
}