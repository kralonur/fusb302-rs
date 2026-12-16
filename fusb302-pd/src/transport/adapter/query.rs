//! Cable follow-ups. PD: USB PD R3.2 V1.2; PD2: R2.0 V1.3.

use crate::{ExtendedKind, Frame};

/// One request, not a discovery loop. Only `SecondStatus` addresses SOP″
/// (PD Table 7.5, §8.7.1.2). The caller chooses whether to continue or retry.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum CableQuery {
    Svids,
    /// Discover Modes for a nonzero SVID advertised by this cable.
    Modes(u16),
    Status,
    SecondStatus,
    Manufacturer,
    Revision,
}

/// Result of one cable query. Counts and lengths exclude terminators and padding.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum CableReply {
    /// `more` means a full page without a terminator, not a promise of more IDs.
    Svids {
        ids: [u16; 12],
        count: u8,
        more: bool,
    },
    Modes {
        vdos: [u32; 6],
        count: u8,
    },
    /// Cable SDB (PD Table 6.52), not the seven-byte SOP status.
    Status {
        /// 0 = unsupported, 1 = below 2 °C, otherwise degrees Celsius.
        temperature: u8,
        /// Latched until Hard Reset or loss of power, not Cable Reset.
        thermal_shutdown: bool,
    },
    /// Vendor-defined bytes, not necessarily UTF-8.
    Manufacturer {
        vid: u16,
        pid: u16,
        name: [u8; 21],
        len: u8,
    },
    /// Raw Revision Message Data Object (PD Table 6.31).
    Revision(u32),
    Nak,
    Busy,
    NotSupported,
    Deferred,
    Timeout,
}

// PD Table 6.33, §§6.4.12.4–5; PD2 Table 6-19, §§6.4.4.3.2–3.
const DISCOVER_SVIDS: u32 = 0xff00_8002;
fn discover_modes(svid: u16) -> u32 {
    (u32::from(svid) << 16) | 0x8003
}

impl CableQuery {
    pub(super) fn timeout_ms(self) -> u64 {
        match self {
            // tVDMSenderResponse: PD Table 7.9 (24–50 ms). The transport
            // applies a shorter timeout for PD2 (Table 6-32, 24–30 ms).
            Self::Svids | Self::Modes(_) => usbpd_traits::VDM_RESPONSE_MS,
            // tSenderResponse, PD Table 7.9.
            _ => usbpd_traits::SENDER_RESPONSE_MS,
        }
    }

    pub(super) fn request(self, revision: u8, id: u8, svdm: u32) -> ([u8; 6], usize) {
        debug_assert!(id < 8 && matches!(revision, 1 | 2));
        debug_assert!(revision == 2 || (matches!(self, Self::Svids | Self::Modes(_)) && svdm == 0));
        // PD Tables 6.2, 6.4–5, 6.47–48, 6.56. Manufacturer targets the plug
        // (target/ref = 0/0), chunk zero, Data Size 2. Port sender bit = 0.
        let (kind, data, len) = match self {
            Self::Status | Self::SecondStatus => (0x12, 0, 2),
            Self::Manufacturer => (0x9006, 0x8002, 6),
            Self::Revision => (0x18, 0, 2),
            Self::Svids => (0x100f, DISCOVER_SVIDS | svdm, 6),
            Self::Modes(svid) => (0x100f, discover_modes(svid) | svdm, 6),
        };
        let header = kind | (u16::from(revision) << 6) | (u16::from(id) << 9);
        let mut bytes = [0; 6];
        bytes[..2].copy_from_slice(&header.to_le_bytes());
        bytes[2..].copy_from_slice(&data.to_le_bytes());
        (bytes, len)
    }

    /// The transport checks SOP*, plug sender and duplicate MessageIDs.
    pub(super) fn parse(self, frame: Frame<'_>, revision: u8, svdm: u32) -> Option<CableReply> {
        let header = frame.header();
        // PD §6.1.3, Table 6.2: receive 00b as PD2; ignore reserved bit 5.
        let received = ((header & crate::REVISION) >> 6) as u8;
        if received.max(1) != revision || revision > 2 {
            return None;
        }
        let kind = header & (crate::EXTENDED | 0x1f);
        if revision == 1 && svdm != 0 {
            return None;
        }
        match (self, kind) {
            // PD §§8.5–6: cable discovery responses are VDMs, not the
            // Not_Supported control message used for unsupported port AMSs.
            (Self::Svids, 15) => discovery_reply(frame.data(), DISCOVER_SVIDS, svdm),
            (Self::Modes(svid), 15) => discovery_reply(frame.data(), discover_modes(svid), svdm),
            (Self::Svids | Self::Modes(_), _) => None,
            _ if revision != 2 => None,
            (_, 16) if frame.data().is_empty() => Some(CableReply::NotSupported),
            (Self::Revision, 12) => Some(CableReply::Revision(u32::from_le_bytes(
                frame.data().try_into().ok()?,
            ))),
            (Self::Status | Self::SecondStatus, 0x8002) => {
                // PD Table 6.52, NOT Table 6.51. Ignore additional fields
                // per Table 6.48, even when the sender supplies a larger SDB.
                let [temperature, flags, ..] = block(&frame)? else {
                    return None;
                };
                Some(CableReply::Status {
                    temperature: *temperature,
                    thermal_shutdown: flags & 1 != 0,
                })
            }
            (Self::Manufacturer, 0x8007) => {
                // PD Table 6.57: VID, PID, 0–21 characters and a required NUL.
                let [a, b, c, d, string @ ..] = block(&frame)? else {
                    return None;
                };
                let len = string.iter().position(|&byte| byte == 0)?;
                let mut name = [0; 21];
                name.get_mut(..len)?.copy_from_slice(&string[..len]);
                Some(CableReply::Manufacturer {
                    vid: u16::from_le_bytes([*a, *b]),
                    pid: u16::from_le_bytes([*c, *d]),
                    name,
                    len: len as u8,
                })
            }
            _ => None,
        }
    }
}

// PD §6.5.1.1: cable messages are always chunked. Accept only a complete
// block in chunk 0; Frame has already removed padding and checked NDO.
fn block<'a>(frame: &Frame<'a>) -> Option<&'a [u8]> {
    let ext = frame.extended()?;
    (ext.kind == ExtendedKind::Chunk(0) && ext.data_size == ext.payload.len())
        .then_some(ext.payload)
}

fn discovery_reply(data: &[u8], command: u32, svdm: u32) -> Option<CableReply> {
    let (header, objects) = data.split_first_chunk::<4>()?;
    let vdm = u32::from_le_bytes(*header);
    // PD Table 6.33, §8.5.1; PD2 Table 6-19. Ignore object position and
    // bit 5, normalize major 10b/11b to 2.x. Minor is reserved for 1.0.
    let version = if vdm & 0x6000 == 0 {
        0
    } else {
        0x2000 | (vdm & 0x1800)
    };
    if vdm & 0xffff_801f != command || version != svdm {
        return None;
    }
    // PD Table 8.1, §§6.4.12.4–5: only ACK carries VDOs (one to six).
    match (vdm >> 6) & 3 {
        2 if objects.is_empty() => return Some(CableReply::Nak),
        3 if objects.is_empty() => return Some(CableReply::Busy),
        1 if !objects.is_empty() => {}
        _ => return None,
    }
    let words = objects.as_chunks::<4>().0;
    let mut vdos = [0; 6];
    for (slot, word) in vdos.iter_mut().zip(words) {
        *slot = u32::from_le_bytes(*word);
    }
    if command != DISCOVER_SVIDS {
        return Some(CableReply::Modes {
            vdos,
            count: words.len() as u8,
        });
    }
    // PD Table 6.46, §8.6.2; PD2 Fig. 6-9: high SVID first. Only a full
    // page may omit termination. An exact multiple of 12 ends in a zero VDO
    // on its own page; only the caller knows whether this is a continuation.
    let mut ids = [0; 12];
    for (pair, vdo) in ids.as_chunks_mut::<2>().0.iter_mut().zip(vdos) {
        *pair = [(vdo >> 16) as u16, vdo as u16];
    }
    let count = ids.iter().take_while(|&&id| id != 0).count();
    let more = count == ids.len();
    if !more && (words.len() != count / 2 + 1 || ids[count..].iter().any(|&id| id != 0)) {
        return None;
    }
    Some(CableReply::Svids {
        ids,
        count: count as u8,
        more,
    })
}

#[cfg(test)]
mod tests {
    use super::*;
    use CableQuery::*;

    fn frame(header: u16, data: &[u8]) -> Frame<'_> {
        let body = crate::Body::parse(header, data).unwrap();
        assert_eq!(body.len, data.len());
        Frame {
            sop: crate::Sop::Cable,
            header,
            data,
            layout: body.layout.unwrap(),
        }
    }

    fn vdm(query: CableQuery, words: &[u32]) -> Option<CableReply> {
        let mut data = [0; 28];
        for (slot, word) in data.as_chunks_mut::<4>().0.iter_mut().zip(words) {
            *slot = word.to_le_bytes();
        }
        let header = 0x0b8f | ((words.len() as u16) << 12);
        query.parse(frame(header, &data[..words.len() * 4]), 2, 0x2800)
    }

    #[test]
    fn port_requests_use_the_selected_message_id_and_versions() {
        assert_eq!(Svids.request(1, 0, 0), ([0x4f, 0x10, 2, 0x80, 0, 0xff], 6));
        assert_eq!(
            Svids.request(2, 7, 0x2000),
            ([0x8f, 0x1e, 2, 0xa0, 0, 0xff], 6)
        );
        assert_eq!(
            Modes(0x1234).request(2, 2, 0x2800),
            ([0x8f, 0x14, 3, 0xa8, 0x34, 0x12], 6)
        );
        for query in [Status, SecondStatus] {
            assert_eq!(query.request(2, 1, 0), ([0x92, 2, 0, 0, 0, 0], 2));
        }
        assert_eq!(
            Manufacturer.request(2, 3, 0),
            ([0x86, 0x96, 2, 0x80, 0, 0], 6)
        );
        assert_eq!(Revision.request(2, 4, 0), ([0x98, 8, 0, 0, 0, 0], 2));
    }

    #[test]
    fn discovery_matches_command_svid_and_version_even_for_negative_replies() {
        let query = Modes(0x1234);
        assert_eq!(vdm(query, &[0x1234_a883]), Some(CableReply::Nak));
        assert_eq!(vdm(query, &[0x1234_afe3]), Some(CableReply::Busy));
        for invalid in [
            0x1234_a803,
            0x1234_a843,
            0x1234_a882,
            0x1235_a883,
            0x1234_2883,
            0x1234_a083,
            0x1234_b083,
        ] {
            assert_eq!(vdm(query, &[invalid]), None);
        }
        assert_eq!(vdm(query, &[0x1234_a883, 0]), None);
        assert_eq!(
            vdm(query, &[0x1234_e843, 0, 2, 3, 4, 5, u32::MAX]),
            Some(CableReply::Modes {
                vdos: [0, 2, 3, 4, 5, u32::MAX],
                count: 6
            })
        );
        assert_eq!(query.parse(frame(0x0190, &[]), 2, 0x2800), None);
    }

    #[test]
    fn pd2_requires_legacy_discovery_and_no_pd3_responses() {
        let nak = [0x82, 0x98, 0, 0xff]; // Reserved minor bits ignored.
        for header in [0x110f, 0x114f] {
            assert_eq!(
                Svids.parse(frame(header, &nak), 1, 0),
                Some(CableReply::Nak)
            );
            assert_eq!(Svids.parse(frame(header, &nak), 2, 0), None);
            assert_eq!(
                Svids.parse(frame(header, &[0x82, 0xa0, 0, 0xff]), 1, 0),
                None
            );
        }
        assert_eq!(Revision.parse(frame(0x114c, &[0; 4]), 1, 0), None);
        assert_eq!(Status.parse(frame(0x0150, &[]), 1, 0), None);
    }

    #[test]
    fn svid_pages_require_high_half_first_and_exact_termination() {
        let ack = 0xff00_a842;
        let pair = 0x1234_abcd;
        let mut ids = [0; 12];
        ids[..2].copy_from_slice(&[0x1234, 0xabcd]);
        assert_eq!(
            vdm(Svids, &[ack, pair, 0]),
            Some(CableReply::Svids {
                ids,
                count: 2,
                more: false
            })
        );
        assert!(matches!(
            vdm(Svids, &[ack, pair, 0xff01_0000]),
            Some(CableReply::Svids {
                count: 3,
                more: false,
                ..
            })
        ));
        assert!(matches!(
            vdm(Svids, &[ack, pair, pair, pair, pair, pair, pair]),
            Some(CableReply::Svids {
                count: 12,
                more: true,
                ..
            })
        ));
        assert!(matches!(
            vdm(Svids, &[ack, 0]),
            Some(CableReply::Svids {
                count: 0,
                more: false,
                ..
            })
        ));
        assert_eq!(vdm(Svids, &[ack, pair]), None);
        assert_eq!(vdm(Svids, &[ack, 1]), None);
        assert_eq!(vdm(Svids, &[ack, 0, pair]), None);
        assert_eq!(vdm(Svids, &[ack, 0xff01_0000, 0]), None);
    }

    #[test]
    fn cable_status_requires_complete_chunk_zero_and_ignores_future_fields() {
        let status = Some(CableReply::Status {
            temperature: 42,
            thermal_shutdown: true,
        });
        for query in [Status, SecondStatus] {
            assert_eq!(query.parse(frame(0x9182, &[2, 0x80, 42, 1]), 2, 0), status);
            assert_eq!(
                query.parse(frame(0xa182, &[3, 0x82, 42, 1, 99, 0, 0, 0]), 2, 0),
                status
            );
            for data in [
                [1, 0x80, 42, 0],
                [2, 0, 42, 1],
                [0, 0x84, 0, 0],
                [28, 0x88, 42, 1],
            ] {
                assert_eq!(query.parse(frame(0x9182, &data), 2, 0), None);
            }
            let mut partial = [0; 28];
            partial[..2].copy_from_slice(&[27, 0x80]);
            assert_eq!(query.parse(frame(0xf182, &partial), 2, 0), None);
        }
    }

    #[test]
    fn manufacturer_nul_must_be_in_the_block_not_padding() {
        let mut data = [5, 0x80, 0x34, 0x12, 0x78, 0x56, 0, 0];
        assert_eq!(
            Manufacturer.parse(frame(0xa187, &data), 2, 0),
            Some(CableReply::Manufacturer {
                vid: 0x1234,
                pid: 0x5678,
                name: [0; 21],
                len: 0
            })
        );
        data[6] = b'x';
        assert_eq!(Manufacturer.parse(frame(0xa187, &data), 2, 0), None);
        let mut full = [0xff; 28];
        full[..6].copy_from_slice(&[26, 0x80, 1, 0, 2, 0]);
        full[27] = 0;
        assert_eq!(
            Manufacturer.parse(frame(0xf187, &full), 2, 0),
            Some(CableReply::Manufacturer {
                vid: 1,
                pid: 2,
                name: [0xff; 21],
                len: 21
            })
        );
        assert_eq!(Status.parse(frame(0xf187, &full), 2, 0), None);
    }

    #[test]
    fn revision_is_one_data_object_and_not_supported_is_control_only() {
        assert_eq!(
            Revision.parse(frame(0x118c, &[0, 0, 0x12, 0x32]), 2, 0),
            Some(CableReply::Revision(0x3212_0000))
        );
        assert_eq!(Revision.parse(frame(0x218c, &[0; 8]), 2, 0), None);
        assert_eq!(Revision.parse(frame(0x018c, &[]), 2, 0), None);
        for query in [Revision, Manufacturer, Status, SecondStatus] {
            assert_eq!(
                query.parse(frame(0x0190, &[]), 2, 0),
                Some(CableReply::NotSupported)
            );
            assert_eq!(query.parse(frame(0x1190, &[0; 4]), 2, 0), None);
            assert_eq!(query.parse(frame(0x0150, &[]), 2, 0), None);
        }
    }
}
