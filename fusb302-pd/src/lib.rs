#![no_std]
#![forbid(unsafe_code)]
#![doc = include_str!("../README.md")]

use crc::{CRC_32_ISO_HDLC, Crc, NoTable};
use embedded_hal_async::i2c::I2c;
pub use fusb302_driver::Sop;
use fusb302_driver::{Fusb302, register::status1};
use thiserror::Error;

// DS Table 42: a single SOP* token precedes the PD header.
const TOKEN_BYTES: usize = 1;
// PD Table 6.2 and §6.2.2: 16-bit header, 3-bit count of 32-bit objects.
const HEADER_BYTES: usize = 2;
const OBJECT_BYTES: usize = 4;
const MAX_OBJECTS: usize = 7;
const PREFIX_BYTES: usize = TOKEN_BYTES + HEADER_BYTES;
// DS p. 11, BMC Power Delivery: the FIFO retains the received CRC.
// PD §5.3.1.1.4: reflected CRC-32, polynomial 0x04C11DB7, initial and
// final XOR all ones. Use a table-free implementation for small targets.
const CRC_BYTES: usize = 4;
const CRC: Crc<u32, NoTable> = Crc::<u32, NoTable>::new(&CRC_32_ISO_HDLC);

/// Largest ordinary packet in the RX FIFO, including its token and CRC.
pub const MAX_FRAME_BYTES: usize = PREFIX_BYTES + MAX_OBJECTS * OBJECT_BYTES + CRC_BYTES;

#[derive(Debug, Clone, Copy, PartialEq, Eq, Error)]
pub enum FrameError {
    #[error("incomplete FIFO packet")]
    Truncated,
    #[error("reserved RX FIFO token")]
    InvalidToken,
    #[error("extended messages require extended framing")]
    UnsupportedExtended,
    #[error("reserved PD specification revision")]
    ReservedRevision,
    #[error("PD packet CRC mismatch")]
    Crc,
}

#[derive(Debug, Error)]
pub enum ReadError<E> {
    #[error("I2C read failed: {0:?}")]
    Bus(E),
    #[error(transparent)]
    Frame(#[from] FrameError),
}

/// A borrowed, CRC-checked ordinary message. This does not validate message
/// semantics, identify the sender, or authorize a response.
#[derive(Debug, PartialEq, Eq)]
pub struct Frame<'a> {
    sop: Sop,
    header: u16,
    data: &'a [u8],
}

impl<'a> Frame<'a> {
    pub fn sop(&self) -> Sop {
        self.sop
    }

    pub fn header(&self) -> u16 {
        self.header
    }

    /// Data objects in wire order without the token, header or CRC.
    pub fn data(&self) -> &'a [u8] {
        self.data
    }
}

struct Prefix {
    sop: Sop,
    header: u16,
    len: usize,
}

impl Prefix {
    fn parse(bytes: &[u8]) -> Result<Self, FrameError> {
        let &[token, lo, hi] = bytes.first_chunk().ok_or(FrameError::Truncated)?;
        let sop = Sop::from_token(token).ok_or(FrameError::InvalidToken)?;
        let header = u16::from_le_bytes([lo, hi]);
        // PD Tables 6.2–6.3: bit 15 selects extended framing, where the
        // ordinary count in bits 14:12 may not describe the packet length.
        const EXTENDED: u16 = 1 << 15;
        if header & EXTENDED != 0 {
            return Err(FrameError::UnsupportedExtended);
        }
        let count = usize::from(header >> 12);
        // PD Table 6.2: revision 11b is reserved. PD §6.1.3 and Table 6.4:
        // ignore revision for GoodCRC (control type 1, no data objects).
        const REVISION: u16 = 0b11 << 6;
        const MESSAGE_TYPE: u16 = 0x1f;
        const GOOD_CRC: u16 = 1;
        let good_crc = count == 0 && header & MESSAGE_TYPE == GOOD_CRC;
        if !good_crc && header & REVISION == REVISION {
            return Err(FrameError::ReservedRevision);
        }
        Ok(Self {
            sop,
            header,
            len: PREFIX_BYTES + count * OBJECT_BYTES + CRC_BYTES,
        })
    }

    fn check(self, bytes: &[u8]) -> Result<Frame<'_>, FrameError> {
        let packet = bytes.get(..self.len).ok_or(FrameError::Truncated)?;
        let end = self.len - CRC_BYTES;
        // PD §5.3.1.1.4: CRC protects header + data, not the SOP* token.
        if CRC.checksum(&packet[TOKEN_BYTES..end]).to_le_bytes() != packet[end..] {
            return Err(FrameError::Crc);
        }
        Ok(Frame {
            sop: self.sop,
            header: self.header,
            data: &packet[PREFIX_BYTES..end],
        })
    }
}

/// Decode one captured FIFO packet and return its byte count. On failure,
/// do not search arbitrary payload bytes for another SOP* token.
pub fn decode(bytes: &[u8]) -> Result<(Frame<'_>, usize), FrameError> {
    let prefix = Prefix::parse(bytes)?;
    let len = prefix.len;
    Ok((prefix.check(bytes)?, len))
}

/// Read one ordinary packet at a known FIFO boundary, or `None` if RX_EMPTY
/// (DS Table 38). The caller must ensure reception has completed: a nonempty
/// FIFO alone does not give a byte count. Never interleave other FIFO readers.
///
/// After an error or cancellation, treat alignment as unknown. In particular,
/// an unsupported header leaves the body unread. No implicit flush or retry.
pub async fn read_frame<'a, B: I2c>(
    device: &mut Fusb302<B>,
    buffer: &'a mut [u8; MAX_FRAME_BYTES],
) -> Result<Option<Frame<'a>>, ReadError<B::Error>> {
    let status = device.status().await.map_err(ReadError::Bus)?;
    if status.status1 & status1::RX_EMPTY != 0 {
        return Ok(None);
    }
    // DS Tables 40, 42: read the token and header first, then consume
    // exactly the declared data and CRC, leaving any next token in place.
    let (head, tail) = buffer.split_at_mut(PREFIX_BYTES);
    device.read_fifo(head).await.map_err(ReadError::Bus)?;
    let prefix = Prefix::parse(head)?;
    device
        .read_fifo(&mut tail[..prefix.len - PREFIX_BYTES])
        .await
        .map_err(ReadError::Bus)?;
    Ok(Some(prefix.check(buffer)?))
}
