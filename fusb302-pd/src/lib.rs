#![no_std]
#![cfg_attr(not(test), deny(clippy::unwrap_used))]
#![forbid(unsafe_code)]
#![doc = include_str!("../README.md")]

use crc::{CRC_32_ISO_HDLC, Crc, NoTable};
use embedded_hal_async::i2c::I2c;
pub use fusb302_driver::Sop;
use fusb302_driver::{Fusb302, register::status1};
use thiserror::Error;

pub mod arbitration;
pub mod attach;
pub mod cable;
mod extended;
pub mod sniffer;
pub mod transport;
pub use extended::{Extended, ExtendedKind};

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

/// Largest supported FIFO packet, including its token and CRC.
pub const MAX_FRAME_BYTES: usize = PREFIX_BYTES + MAX_OBJECTS * OBJECT_BYTES + CRC_BYTES;

#[derive(Debug, Clone, Copy, PartialEq, Eq, Error)]
pub enum FrameError {
    #[error("incomplete FIFO packet")]
    Truncated,
    #[error("reserved RX FIFO token")]
    InvalidToken,
    #[error("unchunked extended message exceeds 26 data bytes")]
    UnsupportedExtended,
    #[error("invalid extended message header")]
    InvalidExtended,
    /// PD Table 6.57: chunk number 10..15. On RX, the complete packet
    /// was consumed and its CRC verified before reporting this error.
    #[error("out-of-range extended message chunk number")]
    InvalidChunkNumber,
    #[error("message length disagrees with header")]
    InvalidLength,
    #[error("extended messages require PD 3.x")]
    ExtendedRevision,
    #[error("deprecated PD specification revision on transmit")]
    DeprecatedRevision,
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

/// A borrowed, CRC-checked message. This does not validate message
/// semantics, identify the sender, or authorize a response.
#[derive(Debug, PartialEq, Eq)]
pub struct Frame<'a> {
    sop: Sop,
    header: u16,
    data: &'a [u8],
    layout: Option<extended::Layout>,
}

impl<'a> Frame<'a> {
    /// Number of bytes consumed from the FIFO, including the token and CRC.
    pub fn fifo_len(&self) -> usize {
        PREFIX_BYTES + self.data.len() + CRC_BYTES
    }

    pub fn sop(&self) -> Sop {
        self.sop
    }

    pub fn header(&self) -> u16 {
        self.header
    }

    /// Wire bytes after the PD header and before the CRC, including any
    /// extended header and padding.
    pub fn data(&self) -> &'a [u8] {
        self.data
    }

    /// View this packet's extended payload, if present. Does not reassemble chunks.
    pub fn extended(&self) -> Option<Extended<'a>> {
        self.layout.map(|layout| layout.view(self.data))
    }
}

// PD R3.3 V1.0 Tables 6.2–6.4: GoodCRC is a control message (not
// extended, zero objects), type 1. Ignore role, revision and MessageID.
const EXTENDED: u16 = 1 << 15;
const OBJECT_COUNT: u16 = 0x7000;
const REVISION: u16 = 0b11 << 6;

pub(crate) fn is_good_crc(header: u16) -> bool {
    header & (EXTENDED | OBJECT_COUNT | 0x1f) == 1
}

fn parse_header(message: &[u8]) -> Result<u16, FrameError> {
    let header = u16::from_le_bytes(*message.first_chunk().ok_or(FrameError::Truncated)?);
    // PD §6.1.3, Table 6.2: ignore GoodCRC revision; receive 00b as 2.0.
    if header & REVISION == REVISION && !is_good_crc(header) {
        return Err(FrameError::ReservedRevision);
    }
    // PD §6.1.4: extended framing was introduced in Revision 3.0.
    if header & EXTENDED != 0 && header & REVISION != 0b10 << 6 {
        return Err(FrameError::ExtendedRevision);
    }
    Ok(header)
}

struct Body {
    len: usize,
    // Only defer errors that leave a trustworthy wire length.
    layout: Result<Option<extended::Layout>, FrameError>,
}

impl Body {
    fn parse(header: u16, data: &[u8]) -> Result<Self, FrameError> {
        let object_bytes = usize::from((header & OBJECT_COUNT) >> 12) * OBJECT_BYTES;
        if header & EXTENDED == 0 {
            return Ok(Self {
                len: object_bytes,
                layout: Ok(None),
            });
        }
        match extended::Layout::parse(data, object_bytes) {
            Ok(layout) => Ok(Self {
                len: layout.wire_len(object_bytes)?,
                layout: Ok(Some(layout)),
            }),
            // PD §6.5.1.1: chunked NDO includes the extended header and
            // padding. Consume it and check CRC before permitting a skip.
            Err(e @ FrameError::InvalidChunkNumber) => Ok(Self {
                len: object_bytes,
                layout: Err(e),
            }),
            Err(e) => Err(e),
        }
    }
}

/// Validate exactly one PD message without FIFO tokens or CRC.
fn validate_message(message: &[u8]) -> Result<u16, FrameError> {
    let header = parse_header(message)?;
    // PD §6.1.3 and Table 6.2: the receive exceptions for GoodCRC and
    // deprecated Revision 1.0 do not apply when sending a message.
    match header & REVISION {
        0 => return Err(FrameError::DeprecatedRevision),
        REVISION => return Err(FrameError::ReservedRevision),
        _ => {}
    }
    let data = &message[HEADER_BYTES..];
    let body = Body::parse(header, data)?;
    if body.len != data.len() {
        return Err(FrameError::InvalidLength);
    }
    // PD Table 6.57, Figure 6.1: transmit zero padding only.
    if let Some(layout) = body.layout? {
        // Reserved fields are ignored on RX, but the sender must clear
        // them (PD glossary, Tables 6.3 and 6.57: NDO and extended bit 9).
        const RESERVED: u8 = 1 << 1;
        let view = layout.view(data);
        if data[1] & RESERVED != 0
            || (view.kind == ExtendedKind::Unchunked && header & OBJECT_COUNT != 0)
        {
            return Err(FrameError::InvalidExtended);
        }
        let end = extended::HEADER_BYTES + view.payload.len();
        if data[end..].iter().any(|&byte| byte != 0) {
            return Err(FrameError::InvalidExtended);
        }
    }
    Ok(header)
}

struct Prefix {
    sop: Sop,
    header: u16,
}

impl Prefix {
    fn parse(bytes: &[u8]) -> Result<Self, FrameError> {
        let (&token, message) = bytes.split_first().ok_or(FrameError::Truncated)?;
        let sop = Sop::from_token(token).ok_or(FrameError::InvalidToken)?;
        let header = parse_header(message)?;
        Ok(Self { sop, header })
    }

    fn check(self, body: Body, bytes: &[u8]) -> Result<Frame<'_>, FrameError> {
        let end = PREFIX_BYTES + body.len;
        let packet = bytes.get(..end + CRC_BYTES).ok_or(FrameError::Truncated)?;
        // PD §5.3.1.1.4: CRC protects header + data, not the SOP* token.
        if CRC.checksum(&packet[TOKEN_BYTES..end]).to_le_bytes() != packet[end..] {
            return Err(FrameError::Crc);
        }
        Ok(Frame {
            sop: self.sop,
            header: self.header,
            data: &packet[PREFIX_BYTES..end],
            layout: body.layout?,
        })
    }
}

/// Decode one captured FIFO packet and return its byte count. On failure,
/// do not search arbitrary payload bytes for another SOP* token.
pub fn decode(bytes: &[u8]) -> Result<(Frame<'_>, usize), FrameError> {
    let prefix = Prefix::parse(bytes)?;
    let body = Body::parse(prefix.header, &bytes[PREFIX_BYTES..])?;
    let len = PREFIX_BYTES + body.len + CRC_BYTES;
    Ok((prefix.check(body, bytes)?, len))
}

/// Read one packet at a known FIFO boundary, or `None` if RX_EMPTY
/// (DS Table 38). The caller must ensure reception has completed: a nonempty
/// FIFO alone does not give a byte count. Never interleave other FIFO readers.
///
/// [`FrameError::InvalidChunkNumber`] reports a fully consumed, CRC-checked
/// packet. After any other error or cancellation, treat alignment as unknown.
/// An unsupported header leaves the body unread. No implicit flush or retry.
pub async fn read_frame<'a, B: I2c>(
    device: &mut Fusb302<B>,
    buffer: &'a mut [u8; MAX_FRAME_BYTES],
) -> Result<Option<Frame<'a>>, ReadError<B::Error>> {
    let status = device.status().await.map_err(ReadError::Bus)?;
    if status.status1 & status1::RX_EMPTY != 0 {
        return Ok(None);
    }
    read_nonempty(device, buffer).await.map(Some)
}

/// Read a completed packet after the caller has sampled a nonempty RX FIFO.
/// As with [`read_frame`], require exclusive FIFO ownership and a known
/// packet boundary. This skips the STATUS read; never call on RX_EMPTY.
/// Treat cancellation or an error as loss of alignment as in [`read_frame`].
pub fn read_nonempty<'a, B: I2c>(
    device: &mut Fusb302<B>,
    buffer: &'a mut [u8; MAX_FRAME_BYTES],
) -> impl Future<Output = Result<Frame<'a>, ReadError<B::Error>>> {
    read_packet(device, buffer, true)
}

/// Like [`read_nonempty`], but reject extended messages after the token and
/// PD header, without reading their extended header or body. The caller must
/// discard the remaining FIFO contents before attempting another packet.
pub async fn read_standard_nonempty<'a, B: I2c>(
    device: &mut Fusb302<B>,
    buffer: &'a mut [u8; MAX_FRAME_BYTES],
) -> Result<Frame<'a>, ReadError<B::Error>> {
    read_packet(device, buffer, false).await
}

async fn read_packet<'a, B: I2c>(
    device: &mut Fusb302<B>,
    buffer: &'a mut [u8; MAX_FRAME_BYTES],
    extended: bool,
) -> Result<Frame<'a>, ReadError<B::Error>> {
    // DS Tables 40, 42: read the token and header first, then consume
    // exactly the declared data and CRC, leaving any next token in place.
    let (head, tail) = buffer.split_at_mut(PREFIX_BYTES);
    device.read_fifo(head).await.map_err(ReadError::Bus)?;
    let prefix = Prefix::parse(head)?;
    // PD Table 6.3: NDO alone cannot size an extended packet. Stop after
    // its second header unless we have a supported, bounded wire length.
    let mut read = 0;
    if prefix.header & EXTENDED != 0 {
        if !extended {
            return Err(FrameError::UnsupportedExtended.into());
        }
        read = extended::HEADER_BYTES;
        device
            .read_fifo(&mut tail[..read])
            .await
            .map_err(ReadError::Bus)?;
    }
    let body = Body::parse(prefix.header, &tail[..read])?;
    device
        .read_fifo(&mut tail[read..body.len + CRC_BYTES])
        .await
        .map_err(ReadError::Bus)?;
    Ok(prefix.check(body, buffer)?)
}
