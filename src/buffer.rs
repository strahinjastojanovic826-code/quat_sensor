use crate::quat::{pack_four, unpack_into, Quat, QuatIter, UnpackError};
use crate::reading::{ClassifyQuat, SensorThresholds};

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum BufferError {
    Full,
    Unpack(UnpackError),
}

impl From<UnpackError> for BufferError {
    fn from(err: UnpackError) -> Self {
        Self::Unpack(err)
    }
}

#[derive(Debug, Clone, Copy)]
pub struct QuatBuffer<const N: usize> {
    pending: [Quat; 4],
    pending_len: usize,
    packed: [u8; N],
    packed_len: usize,
}

impl<const N: usize> Default for QuatBuffer<N> {
    fn default() -> Self {
        Self::new()
    }
}

impl<const N: usize> QuatBuffer<N> {
    pub const fn new() -> Self {
        Self {
            pending: [Quat::Q00; 4],
            pending_len: 0,
            packed: [0; N],
            packed_len: 0,
        }
    }

    pub const fn capacity_bytes(&self) -> usize {
        N
    }

    pub const fn capacity_quats(&self) -> usize {
        N.saturating_mul(4)
    }

    pub const fn packed_bytes_len(&self) -> usize {
        self.packed_len
    }

    pub const fn pending_quats_len(&self) -> usize {
        self.pending_len
    }

    pub const fn total_quats_len(&self) -> usize {
        self.packed_len.saturating_mul(4) + self.pending_len
    }

    pub const fn is_full(&self) -> bool {
        self.packed_len >= N
    }

    pub const fn peek_pending(&self) -> &[Quat] {
        self.pending.split_at(self.pending_len).0
    }

    pub fn push_quat(&mut self, q: Quat) -> Result<(), BufferError> {
        if self.packed_len >= N {
            return Err(BufferError::Full);
        }

        self.pending[self.pending_len] = q;
        self.pending_len += 1;

        if self.pending_len == 4 {
            self.packed[self.packed_len] = pack_four(
                self.pending[0],
                self.pending[1],
                self.pending[2],
                self.pending[3],
            );
            self.packed_len += 1;
            self.pending_len = 0;
        }

        Ok(())
    }

    pub fn push_quats_slice(&mut self, quats: &[Quat]) -> Result<usize, BufferError> {
        let mut pushed = 0;
        for &q in quats {
            self.push_quat(q)?;
            pushed += 1;
        }
        Ok(pushed)
    }

    pub fn push_reading<R: ClassifyQuat>(
        &mut self,
        reading: &R,
        thresholds: &SensorThresholds,
    ) -> Result<(), BufferError> {
        self.push_quat(reading.classify_with(thresholds))
    }

    pub fn flush_partial(&mut self) -> Result<(), BufferError> {
        self.flush_partial_with_pad(Quat::Q00)
    }

    pub fn flush_partial_with_pad(&mut self, pad: Quat) -> Result<(), BufferError> {
        if self.pending_len == 0 {
            return Ok(());
        }
        if self.packed_len >= N {
            return Err(BufferError::Full);
        }

        let q0 = self.pending[0];
        let q1 = if self.pending_len > 1 { self.pending[1] } else { pad };
        let q2 = if self.pending_len > 2 { self.pending[2] } else { pad };
        let q3 = if self.pending_len > 3 { self.pending[3] } else { pad };

        self.packed[self.packed_len] = pack_four(q0, q1, q2, q3);
        self.packed_len += 1;
        self.pending_len = 0;

        Ok(())
    }

    pub fn as_bytes(&self) -> &[u8] {
        &self.packed[..self.packed_len]
    }

    pub fn unpack_packed_into(&self, out: &mut [Quat]) -> Result<usize, BufferError> {
        unpack_into(self.as_bytes(), out).map_err(BufferError::from)
    }

    pub fn iter_packed_quats(&self) -> QuatIter<'_> {
        QuatIter::new(self.as_bytes())
    }

    pub fn clear(&mut self) {
        self.pending_len = 0;
        self.packed_len = 0;
    }
}