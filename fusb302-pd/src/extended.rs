use crate::{FrameError, OBJECT_BYTES};

// PD R3.2 V1.2 §§6.1.4, 6.5.1 and MaxExtendedMsg{Chunk,}Len.
pub(super) const HEADER_BYTES: usize = 2;
const CHUNK_BYTES: usize = 26;
const MAX_DATA_SIZE: usize = 260;

/// Format of a single Extended Message, without reassembly.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum ExtendedKind {
    Unchunked,
    /// Zero-based number of the chunk carried in this packet.
    Chunk(u8),
    /// Zero-based number of the chunk requested from the peer.
    Request(u8),
}

/// A view into one CRC-checked Extended Message.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Extended<'a> {
    pub kind: ExtendedKind,
    /// Size of the entire data block, or zero for a chunk request.
    pub data_size: usize,
    /// This packet's data only, excluding both headers and any padding.
    pub payload: &'a [u8],
}

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub(super) struct Layout {
    kind: ExtendedKind,
    size: u16,
    payload_len: u8,
}

impl Layout {
    pub(super) fn parse(data: &[u8]) -> Result<Self, FrameError> {
        // PD Table 6.48: bit 9 is reserved and ignored by receivers.
        let bits = u16::from_le_bytes(*data.first_chunk().ok_or(FrameError::Truncated)?);
        let chunked = bits & 0x8000 != 0;
        let number = ((bits >> 11) & 0xf) as u8;
        let request = bits & 0x0400 != 0;
        let size = bits & 0x01ff;
        let total = usize::from(size);
        let offset = usize::from(number) * CHUNK_BYTES;
        if total > MAX_DATA_SIZE || offset >= MAX_DATA_SIZE {
            return Err(FrameError::InvalidExtended);
        }
        let (kind, payload_len) = if !chunked {
            if number != 0 || request || total == 0 {
                return Err(FrameError::InvalidExtended);
            }
            // DS Tables 40–42: bound RX to the same 30-byte PD message
            // as TX PACKSYM. Do not try to stream a long unchunked block.
            if total > CHUNK_BYTES {
                return Err(FrameError::UnsupportedExtended);
            }
            (ExtendedKind::Unchunked, total)
        } else if request {
            if total != 0 {
                return Err(FrameError::InvalidExtended);
            }
            (ExtendedKind::Request(number), 0)
        } else {
            // PD §§6.1.1, 6.5.1.1: only the last chunk may be short.
            if offset >= total {
                return Err(FrameError::InvalidExtended);
            }
            (
                ExtendedKind::Chunk(number),
                (total - offset).min(CHUNK_BYTES),
            )
        };
        Ok(Self {
            kind,
            size,
            payload_len: payload_len as u8,
        })
    }

    pub(super) fn wire_len(self, object_bytes: usize) -> Result<usize, FrameError> {
        let len = HEADER_BYTES + usize::from(self.payload_len);
        // PD Table 6.3 and Figure 6.1: ignore NDO for unchunked messages;
        // chunks and requests include the extended header and zero padding.
        if self.kind == ExtendedKind::Unchunked {
            Ok(len)
        } else if len.next_multiple_of(OBJECT_BYTES) == object_bytes {
            Ok(object_bytes)
        } else {
            Err(FrameError::InvalidLength)
        }
    }

    pub(super) fn view(self, data: &[u8]) -> Extended<'_> {
        Extended {
            kind: self.kind,
            data_size: usize::from(self.size),
            payload: &data[HEADER_BYTES..][..usize::from(self.payload_len)],
        }
    }
}
