use crate::quat::{Quat, QuatIter};
use crate::reading::SensorKind;

pub const FRAME_MAGIC: u8 = 0x51; // 'Q'
pub const HEADER_LEN: usize = 4;

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum FrameError {
    BufferTooSmall,
    TruncatedHeader,
    InvalidMagic,
    InvalidSensorKind,
    PayloadLengthMismatch,
    QuatCountExceedsPayload,
}

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct FrameHeader {
    pub kind: SensorKind,
    pub quat_count: u8,
    pub payload_len: u8,
}

impl FrameHeader {
    pub const fn new(kind: SensorKind, quat_count: u8, payload_len: u8) -> Self {
        Self {
            kind,
            quat_count,
            payload_len,
        }
    }

    pub fn encode(&self, out: &mut [u8]) -> Result<usize, FrameError> {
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
        Ok(HEADER_LEN)
    }

    pub fn decode(input: &[u8]) -> Result<Self, FrameError> {
        if input.len() < HEADER_LEN {
            return Err(FrameError::TruncatedHeader);
        }
        if input[0] != FRAME_MAGIC {
            return Err(FrameError::InvalidMagic);
        }
        let kind = SensorKind::from_code(input[1]).ok_or(FrameError::InvalidSensorKind)?;
        let quat_count = input[2];
        let payload_len = input[3];

        let max_quats = (payload_len as usize).saturating_mul(4);
        if (quat_count as usize) > max_quats {
            return Err(FrameError::QuatCountExceedsPayload);
        }

        Ok(Self {
            kind,
            quat_count,
            payload_len,
        })
    }
}

pub fn encode_frame(
    kind: SensorKind,
    quat_count: u8,
    packed_payload: &[u8],
    out: &mut [u8],
) -> Result<usize, FrameError> {
    let payload_len = u8::try_from(packed_payload.len()).map_err(|_| FrameError::BufferTooSmall)?;
    let header = FrameHeader::new(kind, quat_count, payload_len);
    header.encode(out)?;

    let total_len = HEADER_LEN + packed_payload.len();
    if out.len() < total_len {
        return Err(FrameError::BufferTooSmall);
    }

    out[HEADER_LEN..total_len].copy_from_slice(packed_payload);
    Ok(total_len)
}

pub fn decode_frame_quats<'a>(
    frame: &'a [u8],
) -> Result<(FrameHeader, core::iter::Take<QuatIter<'a>>), FrameError> {
    let header = FrameHeader::decode(frame)?;
    let body = &frame[HEADER_LEN..];
    if body.len() != header.payload_len as usize {
        return Err(FrameError::PayloadLengthMismatch);
    }

    let quats = QuatIter::new(body).take(header.quat_count as usize);
    Ok((header, quats))
}

pub fn collect_frame_quats(frame: &[u8], out: &mut [Quat]) -> Result<(FrameHeader, usize), FrameError> {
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