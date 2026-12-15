//! SOP′ Discover Identity wire format. PD: USB PD R3.2 V1.2; PD2: R2.0 V1.3.

use crate::{Frame, Sop};
use usbpd_traits::{CableReport, CableStatus};

// PD Tables 6.2, 6.5; PD2 Tables 6-1, 6-3. On SOP′ bit 8 identifies
// the sender, not its power role. Bit 5 is reserved even for a DFP.
const VENDOR_DEFINED: u16 = 0x0f;
const CABLE_PLUG: u16 = 1 << 8;

// PD Table 6.33, §6.4.12.2.1; PD2 Table 6-19. USB-IF SID, structured,
// Discover Identity REQ. SVDM 1.0 has zero version bits; 2.1 sets both fields.
const DISCOVER_IDENTITY: u32 = 0xff00_8001;
const SVDM_2_1: u32 = (1 << 13) | (1 << 11);

/// `revision` is the PD header code (1 or 2); `id` is the SOP′ MessageID.
pub(super) fn request(revision: u8, id: u8) -> [u8; 6] {
    debug_assert!(matches!(revision, 1 | 2) && id < 8);
    let header = (1 << 12) | (u16::from(id) << 9) | (u16::from(revision) << 6) | VENDOR_DEFINED;
    let vdm = DISCOVER_IDENTITY | if revision == 2 { SVDM_2_1 } else { 0 };
    let mut bytes = [0; 6];
    bytes[..2].copy_from_slice(&header.to_le_bytes());
    bytes[2..].copy_from_slice(&vdm.to_le_bytes());
    bytes
}

pub(super) fn response(
    frame: Frame<'_>,
    next_tx_id: u8,
    last_rx_id: Option<u8>,
) -> Option<CableReport> {
    let header = frame.header();
    // PD Table 6.2: ignore reserved bit 5; Frame already checked the byte
    // count against NDO and rejected revision 11b for data messages.
    if frame.sop() != Sop::Cable
        || header & (crate::EXTENDED | CABLE_PLUG | 0x1f) != CABLE_PLUG | VENDOR_DEFINED
    {
        return None;
    }
    let revision = match (header & crate::REVISION) >> 6 {
        0 | 1 => 1,
        2 => 2,
        _ => return None,
    };
    let count = ((header & crate::OBJECT_COUNT) >> 12) as u8;
    let mut objects = [0; 7];
    for (slot, bytes) in objects.iter_mut().zip(frame.data().as_chunks::<4>().0) {
        *slot = u32::from_le_bytes(*bytes);
    }
    let status = classify(&objects[..usize::from(count)], revision)?;
    Some(CableReport {
        status,
        objects,
        count,
        revision,
        next_tx_id,
        last_rx_id,
    })
}

fn classify(objects: &[u32], revision: u8) -> Option<CableStatus> {
    let vdm = *objects.first()?;
    // PD Table 6.33: compare SID, structured bit and command. Ignore object
    // position and bit 5. Major 10b/11b is received as 2.x. Only SVDM 2.x
    // defines minor bits; PD2 Table 6-19 reserves them and requires 1.0.
    let svdm2 = (vdm >> 13) & 3 != 0;
    if vdm & 0xffff_801f != DISCOVER_IDENTITY || (svdm2 && (revision == 1 || (vdm >> 11) & 3 > 1)) {
        return None;
    }
    // PD Table 8.1 and Fig. 6.5: negative responses are header-only;
    // ACK carries ID Header, Cert Stat, Product, then product-specific VDOs.
    match (vdm >> 6) & 3 {
        2 if objects.len() == 1 => return Some(CableStatus::Nak),
        3 if objects.len() == 1 => return Some(CableStatus::Busy),
        1 if objects.len() >= 5 => {}
        _ => return None,
    }
    // PD Tables 6.34, 6.36, 6.42–6.44; PD2 Tables 6-23, 6-28, 6-29.
    // Exclude VPD. Active v1.3 needs VDO2; don't apply modern version bits
    // to legacy layouts. Preserve extra VDOs without interpreting them
    // (§8.6.1.2.3). An identity is not authorization to draw cable current.
    match (objects[1] >> 27) & 7 {
        3 => Some(CableStatus::Identity),
        4 if svdm2 && (objects[4] >> 21) & 7 == 3 && objects.len() < 6 => None,
        4 => Some(CableStatus::Identity),
        _ => None,
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    const ACK: u32 = 0xff00_a841;
    const PASSIVE: u32 = (3 << 27) | 0x1234;
    const ACTIVE: u32 = (4 << 27) | 0x1234;

    fn parse(sop: Sop, header: u16, objects: &[u32]) -> Option<CableReport> {
        let mut data = [0; 28];
        for (bytes, object) in data.as_chunks_mut::<4>().0.iter_mut().zip(objects) {
            bytes.copy_from_slice(&object.to_le_bytes());
        }
        let frame = Frame {
            sop,
            header: header | ((objects.len() as u16) << 12),
            data: &data[..objects.len() * 4],
            layout: None,
        };
        response(frame, 6, Some(2))
    }

    #[test]
    fn request_uses_port_header_and_revision_specific_svdm() {
        assert_eq!(request(1, 0), [0x4f, 0x10, 1, 0x80, 0, 0xff]);
        assert_eq!(request(2, 7), [0x8f, 0x1e, 1, 0xa8, 0, 0xff]);
    }

    #[test]
    fn preserves_wire_objects_and_partner_ids_not_cable_id() {
        let objects = [ACK, PASSIVE, 0x76543210, 0x12340100, 0x82040];
        let report = parse(Sop::Cable, 0x0b8f, &objects).unwrap();
        assert_eq!(report.status, CableStatus::Identity);
        assert_eq!((report.revision, report.count), (2, 5));
        assert_eq!(&report.objects[..5], &objects);
        assert_eq!(&report.objects[5..], &[0, 0]);
        assert_eq!((report.next_tx_id, report.last_rx_id), (6, Some(2)));
    }

    #[test]
    fn only_plug_vendor_data_on_sop_prime() {
        let nak = [0xff00_a881];
        for sop in [Sop::Partner, Sop::CableDoublePrime, Sop::Debug] {
            assert!(parse(sop, 0x18f, &nak).is_none());
        }
        for header in [0x08f, 0x18e, 0x818f, 0x1cf] {
            assert!(parse(Sop::Cable, header, &nak).is_none());
        }
        assert!(parse(Sop::Cable, 0x18f, &[]).is_none());
        assert_eq!(
            parse(Sop::Cable, 0x1af, &nak).unwrap().status,
            CableStatus::Nak
        );
    }

    #[test]
    fn checks_command_version_and_negative_response_length() {
        for vdm in [
            0xff01_a881,
            0xff00_2881,
            0xff00_a882,
            0xff00_a801,
            0xff00_b081,
        ] {
            assert!(classify(&[vdm], 2).is_none());
        }
        assert!(classify(&[0xff00_a881], 1).is_none());
        assert!(classify(&[0xff00_a881, 0], 2).is_none());
        assert!(classify(&[0xff00_a8c1, 0], 2).is_none());
        assert_eq!(classify(&[0xff00_efe1], 2), Some(CableStatus::Busy));
        let report = parse(Sop::Cable, 0x10f, &[0xff00_8081]).unwrap();
        assert_eq!((report.revision, report.status), (1, CableStatus::Nak));
    }

    #[test]
    fn cable_type_and_active_layout_control_ack_length() {
        assert!(classify(&[ACK, PASSIVE, 0, 0], 2).is_none());
        assert!(classify(&[ACK, 6 << 27, 0, 0, 0], 2).is_none());
        let active = [ACK, ACTIVE, 0, 0, 3 << 21, 0, 0];
        assert!(classify(&active[..5], 2).is_none());
        for count in [6, 7] {
            assert_eq!(classify(&active[..count], 2), Some(CableStatus::Identity));
        }
        for revision in [1, 2] {
            let legacy = [0xff00_8041, ACTIVE, 0, 0, 3 << 21];
            assert_eq!(classify(&legacy, revision), Some(CableStatus::Identity));
        }
    }
}
