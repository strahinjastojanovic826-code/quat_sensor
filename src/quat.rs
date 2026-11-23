#[derive(Debug, Clone, Copy, PartialEq, Eq)]
#[repr(u8)]
pub enum Quat {
    Q00 = 0b00,
    Q01 = 0b01,
    Q10 = 0b10,
    Q11 = 0b11,
}

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum UnpackError {
    OutputTooSmall { needed: usize, available: usize },
}

impl Quat {
    pub const fn from_bits(bits: u8) -> Self {
        match bits & 0b11 {
            0b00 => Quat::Q00,
            0b01 => Quat::Q01,
            0b10 => Quat::Q10,
            _ => Quat::Q11,
        }
    }

    pub const fn as_bits(self) -> u8 {
        self as u8
    }
}

pub const fn pack_four(q0: Quat, q1: Quat, q2: Quat, q3: Quat) -> u8 {
    (q0.as_bits() << 6)
        | (q1.as_bits() << 4)
        | (q2.as_bits() << 2)
        | q3.as_bits()
}

pub const fn unpack_four(byte: u8) -> [Quat; 4] {
    [
        Quat::from_bits(byte >> 6),
        Quat::from_bits(byte >> 4),
        Quat::from_bits(byte >> 2),
        Quat::from_bits(byte),
    ]
}

#[derive(Debug, Clone)]
pub struct QuatIter<'a> {
    bytes: &'a [u8],
    front_byte: usize,
    front_slot: usize,
    back_byte: usize,
    back_slot: usize,
    remaining: usize,
}

impl<'a> QuatIter<'a> {
    pub const fn new(bytes: &'a [u8]) -> Self {
        Self {
            bytes,
            front_byte: 0,
            front_slot: 0,
            back_byte: bytes.len(),
            back_slot: 0,
            remaining: bytes.len().saturating_mul(4),
        }
    }
}

impl<'a> Iterator for QuatIter<'a> {
    type Item = Quat;

    fn next(&mut self) -> Option<Self::Item> {
        if self.remaining == 0 {
            return None;
        }

        let byte = *self.bytes.get(self.front_byte)?;
        let quat = unpack_four(byte)[self.front_slot];

        self.front_slot += 1;
        if self.front_slot == 4 {
            self.front_slot = 0;
            self.front_byte += 1;
        }
        self.remaining -= 1;

        Some(quat)
    }

    fn size_hint(&self) -> (usize, Option<usize>) {
        (self.remaining, Some(self.remaining))
    }
}

impl<'a> DoubleEndedIterator for QuatIter<'a> {
    fn next_back(&mut self) -> Option<Self::Item> {
        if self.remaining == 0 {
            return None;
        }

        if self.back_slot == 0 {
            self.back_byte = self.back_byte.checked_sub(1)?;
            self.back_slot = 3;
        } else {
            self.back_slot -= 1;
        }

        let byte = *self.bytes.get(self.back_byte)?;
        let quat = unpack_four(byte)[self.back_slot];
        self.remaining -= 1;

        Some(quat)
    }
}

impl<'a> ExactSizeIterator for QuatIter<'a> {
    fn len(&self) -> usize {
        self.remaining
    }
}

pub fn unpack_into(packed: &[u8], out: &mut [Quat]) -> Result<usize, UnpackError> {
    let needed = packed.len().saturating_mul(4);
    if out.len() < needed {
        return Err(UnpackError::OutputTooSmall {
            needed,
            available: out.len(),
        });
    }

    let mut written = 0;
    for &byte in packed {
        let four = unpack_four(byte);
        out[written..written + 4].copy_from_slice(&four);
        written += 4;
    }

    Ok(written)
}