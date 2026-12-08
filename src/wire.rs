#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Endianness {
    Little,
    Big,
}

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum WireError {
    BufferTooSmall,
    MisalignedPointer,
    LengthExceedsFixedWidth,
}

/// Fixed-width wire primitives with explicit endianness (`u16` and `u32`).
pub const fn write_u16(out: &mut [u8], val: u16, endian: Endianness) -> Result<(), WireError> {
    if out.len() < 2 {
        return Err(WireError::BufferTooSmall);
    }
    let bytes = match endian {
        Endianness::Little => val.to_le_bytes(),
        Endianness::Big => val.to_be_bytes(),
    };
    out[0] = bytes[0];
    out[1] = bytes[1];
    Ok(())
}

pub const fn read_u16(input: &[u8], endian: Endianness) -> Result<u16, WireError> {
    if input.len() < 2 {
        return Err(WireError::BufferTooSmall);
    }
    let raw = [input[0], input[1]];
    Ok(match endian {
        Endianness::Little => u16::from_le_bytes(raw),
        Endianness::Big => u16::from_be_bytes(raw),
    })
}

pub const fn write_u32(out: &mut [u8], val: u32, endian: Endianness) -> Result<(), WireError> {
    if out.len() < 4 {
        return Err(WireError::BufferTooSmall);
    }
    let bytes = match endian {
        Endianness::Little => val.to_le_bytes(),
        Endianness::Big => val.to_be_bytes(),
    };
    out[0] = bytes[0];
    out[1] = bytes[1];
    out[2] = bytes[2];
    out[3] = bytes[3];
    Ok(())
}

pub const fn read_u32(input: &[u8], endian: Endianness) -> Result<u32, WireError> {
    if input.len() < 4 {
        return Err(WireError::BufferTooSmall);
    }
    let raw = [input[0], input[1], input[2], input[3]];
    Ok(match endian {
        Endianness::Little => u32::from_le_bytes(raw),
        Endianness::Big => u32::from_be_bytes(raw),
    })
}

/// Converts a host `usize` length/count into fixed-width `u16` for wire headers,
/// preventing silent truncation on 32-bit/64-bit targets.
pub fn usize_to_u16(value: usize) -> Result<u16, WireError> {
    u16::try_from(value).map_err(|_| WireError::LengthExceedsFixedWidth)
}

/// Aligned 4-byte (`u32`) wrapper for DMA / word-aligned buffers (`align_of::<u32>() == 4`).
#[repr(C, align(4))]
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct AlignedWordBuf<const WORDS: usize> {
    pub words: [u32; WORDS],
}

impl<const WORDS: usize> AlignedWordBuf<WORDS> {
    pub const fn new() -> Self {
        Self { words: [0; WORDS] }
    }

    pub const fn byte_len(&self) -> usize {
        WORDS * core::mem::size_of::<u32>()
    }

    /// Writes a `u32` into word slot `word_idx` using an aligned pointer after checking
    /// alignment and bounds.
    ///
    /// # Safety
    /// Caller must ensure `word_idx < WORDS` and that `self` is properly aligned to
    /// `core::mem::align_of::<u32>()`. Because `words` is `[u32; WORDS]` and
    /// `AlignedWordBuf` has `#[repr(C, align(4))]`, `base.add(word_idx)` stays within
    /// the allocated `[u32; WORDS]` array, is naturally aligned for `u32`, and has no
    /// overlapping mutable aliases while `&mut self` is exclusively borrowed.
    pub unsafe fn write_word_unchecked(&mut self, word_idx: usize, value: u32) -> Result<(), WireError> {
        if word_idx >= WORDS {
            return Err(WireError::BufferTooSmall);
        }
        let ptr = self.words.as_mut_ptr();
        if (ptr as usize) % core::mem::align_of::<u32>() != 0 {
            return Err(WireError::MisalignedPointer);
        }
        // SAFETY: Bounds (`word_idx < WORDS`) and `u32` alignment were verified above,
        // and `&mut self` guarantees exclusive mutable access to `self.words`.
        unsafe {
            ptr.add(word_idx).write(value);
        }
        Ok(())
    }
}

impl<const WORDS: usize> Default for AlignedWordBuf<WORDS> {
    fn default() -> Self {
        Self::new()
    }
}