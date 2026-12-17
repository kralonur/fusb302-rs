//! Cable inspection settings for an existing, supervised session. No I/O,
//! role negotiation or VCONN authorization. DS = onsemi FUSB302B/D Rev. 5.

use fusb302_driver::{
    cc::{Cc, Termination},
    control::Control1,
};

/// DS Table 18: check a caller-authorized, unterminated diagnostic route.
/// Measure the active CC and supply only the opposite pin. Return the
/// dual-Rd SWITCHES0 value to verify before inspection and restore afterward.
/// This diagnostic is not the normal attached Sink termination policy.
pub const fn inspection_baseline(active: Cc, inspection: u8) -> Option<u8> {
    let other = match active {
        Cc::Cc1 => Cc::Cc2,
        Cc::Cc2 => Cc::Cc1,
    };
    if inspection != active.measurement_bit() | other.vconn_bit() {
        return None;
    }
    Some(Termination::Rd.bits(Cc::Cc1) | Termination::Rd.bits(Cc::Cc2) | active.measurement_bit())
}

/// DS Table 23: listen to the partner only, without debug filters or BIST.
pub const PARTNER: Control1 = Control1::from_bits(0);
/// Add only SOP′ for the first cable plug.
pub const FIRST_PLUG: Control1 = Control1 {
    sop_prime: true,
    ..PARTNER
};
/// Add only SOP″ for the second cable plug.
pub const SECOND_PLUG: Control1 = Control1 {
    sop_double_prime: true,
    ..PARTNER
};
