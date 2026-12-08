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

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum QuatCodecError {
    BufferTooSmall,
    InvalidDeltaCode,
}

/// Spatial quaternary packet: packs up to 4 sensor channels (ch0..ch3) into 1 byte (`u8`).
/// Bit layout (MSB -> LSB): `[ch0: 2b][ch1: 2b][ch2: 2b][ch3: 2b]`.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct SpatialQuatPack(pub u8);

impl SpatialQuatPack {
    pub const fn from_channels(ch0: Quat, ch1: Quat, ch2: Quat, ch3: Quat) -> Self {
        let byte = ((ch0.as_bits() & 0b11) << 6)
            | ((ch1.as_bits() & 0b11) << 4)
            | ((ch2.as_bits() & 0b11) << 2)
            | (ch3.as_bits() & 0b11);
        Self(byte)
    }

    pub const fn channel(self, index: usize) -> Option<Quat> {
        match index {
            0 => Some(Quat::from_bits(self.0 >> 6)),
            1 => Some(Quat::from_bits(self.0 >> 4)),
            2 => Some(Quat::from_bits(self.0 >> 2)),
            3 => Some(Quat::from_bits(self.0)),
            _ => None,
        }
    }

    pub const fn to_channels(self) -> [Quat; 4] {
        [
            Quat::from_bits(self.0 >> 6),
            Quat::from_bits(self.0 >> 4),
            Quat::from_bits(self.0 >> 2),
            Quat::from_bits(self.0),
        ]
    }

    /// Reads a channel `Quat` from a 4-channel spatial byte without bounds branch on `index`,
    /// requiring `index < 4`.
    ///
    /// # Safety
    /// Caller must guarantee `index < 4`. When `index < 4`, the shift `(3 - index) * 2`
    /// is in `0..=6` (never overflows `u8`), and `Quat::from_bits(...)` masks with `0b11`
    /// and maps every 2-bit pattern (`0..=3`) to a valid `Quat` variant.
    pub unsafe fn channel_unchecked(self, index: usize) -> Quat {
        debug_assert!(index < 4, "SpatialQuatPack channel index out of bounds");
        let shift = ((3 - index) * 2) as u8;
        // SAFETY: `index < 4` guarantees `shift` is 6, 4, 2, or 0, and `from_bits`
        // masks to 2 bits and returns a valid `Quat` for all 4 possible values.
        unsafe { Quat::from_bits(self.0 >> shift) }
    }
}

/// Temporal quaternary state delta encoder:
/// Encodes step-to-step quaternary state transitions (`prev -> next`) into 2-bit codes:
/// - `Quat::Q00` (`00`): unchanged (`next == prev`)
/// - `Quat::Q01` (`01`): step up (`+1` level, saturated at `Q11`)
/// - `Quat::Q10` (`10`): step down (`-1` level, saturated at `Q00`)
/// - `Quat::Q11` (`11`): large jump / non-adjacent jump (`|next - prev| >= 2`)
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct TemporalDeltaEncoder {
    last_state: Quat,
}

impl TemporalDeltaEncoder {
    pub const fn new(initial: Quat) -> Self {
        Self {
            last_state: initial,
        }
    }

    pub const fn current_state(&self) -> Quat {
        self.last_state
    }

    pub fn encode_next(&mut self, next: Quat) -> Quat {
        let prev_val = self.last_state.as_bits() & 0b11;
        let next_val = next.as_bits() & 0b11;

        let code = if next_val == prev_val {
            Quat::Q00
        } else if next_val > prev_val && (next_val - prev_val) == 1 {
            Quat::Q01
        } else if prev_val > next_val && (prev_val - next_val) == 1 {
            Quat::Q10
        } else {
            Quat::Q11
        };

        self.last_state = next;
        code
    }

    /// Reconstructs `Quat` states from a slice of 2-bit delta codes (packed 4 per byte via `QuatIter`)
    /// starting from `initial_state`, writing into `out`.
    pub fn decode_deltas(
        initial_state: Quat,
        packed_deltas: &[u8],
        quat_count: usize,
        out: &mut [Quat],
    ) -> Result<usize, QuatCodecError> {
        if out.len() < quat_count {
            return Err(QuatCodecError::BufferTooSmall);
        }

        let mut state = initial_state;
        let mut written = 0usize;

        for delta in crate::quat::QuatIter::new(packed_deltas).take(quat_count) {
            let cur = (state.as_bits() & 0b11) as i8;
            let next_val: u8 = match delta {
                Quat::Q00 => cur as u8,
                Quat::Q01 => (cur + 1).clamp(0, 3) as u8,
                Quat::Q10 => (cur - 1).clamp(0, 3) as u8,
                Quat::Q11 => {
                    // Jump wraps modulo 4 when jumping across non-adjacent bands
                    ((cur + 2) & 0b11) as u8
                }
            };
            state = Quat::from_bits(next_val);
            out[written] = state;
            written += 1;
        }

        Ok(written)
    }
}