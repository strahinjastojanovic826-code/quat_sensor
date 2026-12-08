#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum StreamError {
    OutputTooSmall,
    InvalidCobsEncoding,
    EmptyFrame,
}

/// Encodes `raw` frame bytes into COBS format followed by a `0x00` frame delimiter.
pub fn cobs_encode_with_delimiter(raw: &[u8], out: &mut [u8]) -> Result<usize, StreamError> {
    if out.is_empty() {
        return Err(StreamError::OutputTooSmall);
    }

    let mut read_idx = 0usize;
    let mut write_idx = 1usize; // reserve slot 0 for first code byte
    let mut code_idx = 0usize;
    let mut code: u8 = 1;

    while read_idx < raw.len() {
        let b = raw[read_idx];
        read_idx += 1;

        if b == 0 {
            if write_idx >= out.len() {
                return Err(StreamError::OutputTooSmall);
            }
            out[code_idx] = code;
            code_idx = write_idx;
            write_idx += 1;
            code = 1;
        } else {
            if write_idx >= out.len() {
                return Err(StreamError::OutputTooSmall);
            }
            out[write_idx] = b;
            write_idx += 1;
            code += 1;

            if code == 0xFF {
                out[code_idx] = code;
                code_idx = write_idx;
                if read_idx < raw.len() || true {
                    if write_idx >= out.len() {
                        return Err(StreamError::OutputTooSmall);
                    }
                    write_idx += 1;
                    code = 1;
                }
            }
        }
    }

    if code_idx >= out.len() {
        return Err(StreamError::OutputTooSmall);
    }
    out[code_idx] = code;

    // Append 0x00 frame delimiter
    if write_idx >= out.len() {
        return Err(StreamError::OutputTooSmall);
    }
    out[write_idx] = 0x00;
    write_idx += 1;

    Ok(write_idx)
}

/// Decodes a single COBS packet (without the trailing `0x00` delimiter) into `out`.
pub fn cobs_decode(encoded: &[u8], out: &mut [u8]) -> Result<usize, StreamError> {
    if encoded.is_empty() {
        return Err(StreamError::EmptyFrame);
    }

    let mut read_idx = 0usize;
    let mut write_idx = 0usize;

    while read_idx < encoded.len() {
        let code = encoded[read_idx];
        read_idx += 1;

        if code == 0 {
            return Err(StreamError::InvalidCobsEncoding);
        }

        let copy_len = (code - 1) as usize;
        if read_idx + copy_len > encoded.len() {
            return Err(StreamError::InvalidCobsEncoding);
        }
        if write_idx + copy_len > out.len() {
            return Err(StreamError::OutputTooSmall);
        }

        let mut i = 0usize;
        while i < copy_len {
            out[write_idx] = encoded[read_idx + i];
            write_idx += 1;
            i += 1;
        }
        read_idx += copy_len;

        if code < 0xFF && read_idx < encoded.len() {
            if write_idx >= out.len() {
                return Err(StreamError::OutputTooSmall);
            }
            out[write_idx] = 0x00;
            write_idx += 1;
        }
    }

    Ok(write_idx)
}

/// Fixed-capacity `no_std` stream framer that accumulates incoming bytes until `0x00` delimiter.
#[derive(Debug, Clone, Copy)]
pub struct StreamFramer<const MAX_ENCODED: usize> {
    buf: [u8; MAX_ENCODED],
    len: usize,
    overflow: bool,
}

impl<const MAX_ENCODED: usize> Default for StreamFramer<MAX_ENCODED> {
    fn default() -> Self {
        Self::new()
    }
}

impl<const MAX_ENCODED: usize> StreamFramer<MAX_ENCODED> {
    pub const fn new() -> Self {
        Self {
            buf: [0; MAX_ENCODED],
            len: 0,
            overflow: false,
        }
    }

    pub fn reset(&mut self) {
        self.len = 0;
        self.overflow = false;
    }

    /// Feeds a single byte from a stream and decodes a complete frame into `decoded_out`
    /// when the `0x00` delimiter is reached.
    pub fn push_byte(
        &mut self,
        byte: u8,
        decoded_out: &mut [u8],
    ) -> Result<Option<usize>, StreamError> {
        if byte == 0x00 {
            let was_overflow = self.overflow;
            let frame_len = self.len;
            self.len = 0;
            self.overflow = false;

            if was_overflow {
                return Err(StreamError::OutputTooSmall);
            }
            if frame_len == 0 {
                return Ok(None);
            }

            let decoded_len = cobs_decode(&self.buf[..frame_len], decoded_out)?;
            return Ok(Some(decoded_len));
        }

        if self.overflow {
            return Ok(None);
        }

        if self.len >= MAX_ENCODED {
            self.overflow = true;
            return Ok(None);
        }

        self.buf[self.len] = byte;
        self.len += 1;
        Ok(None)
    }
}