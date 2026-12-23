//! Sink transmit arbitration for ordinary SOP* messages (PD §§7.2–7.3).
//!
//! The caller must power, select and settle the active CC measurement with
//! the comparator set to detect an open line (DS Tables 18, 20, 27, 37).
//! It owns timing, pending interrupts, in-flight TX and exclusive bus access
//! from the live sample through submission. A sample cannot reserve the line.

use fusb302_driver::{
    Status,
    cc::Dac,
    register::{status0, status1},
};

/// SinkTxOK classifier shared by the advisory check and the final bus gate.
/// A nonstandard board may opt into a measured CC threshold, and separately
/// into accepting persistent SinkTxNG after 100 ms of observed quiet.
#[derive(Default)]
pub struct SinkTx {
    pub(crate) mdac: Option<Dac>,
    stale: bool,
    since: Option<u64>,
    overridden: bool,
}

impl SinkTx {
    /// Standard BC_LVL and open-line comparator. Leave the override off
    /// for compliant operation.
    pub fn standard(stale_override: bool) -> Self {
        Self {
            stale: stale_override,
            ..Self::default()
        }
    }

    /// COMP high means above the board's chosen SinkTxNG/OK midpoint.
    /// Program and settle MEASURE before sampling (see [crate::transport::Sink::configure_sink_tx]).
    pub fn comparator(mdac: Dac, stale_override: bool) -> Self {
        Self {
            mdac: Some(mdac),
            ..Self::standard(stale_override)
        }
    }

    /// Invalidate history on activity, a lost supply or a route change.
    pub fn forget(&mut self) {
        self.since = None;
        self.overridden = false;
    }

    pub fn overridden(&self) -> bool {
        self.overridden
    }

    /// Observe a settled live status using controller VBUSOK. Observe all
    /// samples, not just the last two, and call [Self::forget] on IRQ evidence
    /// of intervening activity or a change of attachment.
    pub fn observe(&mut self, status: Status, now_ms: u64) -> bool {
        self.qualify(status, status.status0 & status0::VBUSOK != 0, now_ms)
    }

    // A standard default-current advertisement is not PD3 SinkTxNG.
    // With nonstandard Rd, use the comparator and require evidence of Rp.
    pub(crate) fn ng(&self, status: Status) -> bool {
        let level = status.status0 & status0::BC_LVL;
        status.status0 & status0::COMP == 0
            && if self.mdac.is_some() {
                level != 0
            } else {
                level == 2
            }
    }

    /// Like [Self::observe], with the caller's own VBUS evidence: a PPS contract
    /// can be below the 4 V that VBUSOK needs.
    pub fn qualify(&mut self, status: Status, present: bool, now_ms: u64) -> bool {
        let level = status.status0 & status0::BC_LVL;
        let high = status.status0 & status0::COMP != 0;
        if !Access::ResponseOrContinuation.allowed_with_vbus(status, present)
            || level == 0
            || (self.mdac.is_none() && high)
        {
            self.forget();
            return false;
        }
        let permitted = if self.mdac.is_some() {
            high
        } else {
            level == 3
        };
        if !self.stale || !self.ng(status) {
            self.forget();
            return permitted;
        }
        let since = self.since.get_or_insert(now_ms);
        self.overridden = now_ms.saturating_sub(*since) >= 100;
        self.overridden
    }
}

/// Latest start of a reply, in ms after the observed GoodCRC of the message it
/// answers. A reply is due within tReceiverResponse (15 ms), but a late one
/// still beats the reset that follows none. The peer waits at least 24 ms
/// (tSenderResponse, PD Table 7.10): leave 4 ms for polling and 2 ms on the wire.
pub const REPLY_LIMIT_MS: u64 = 18;

/// How long an ordinary message may wait for a busy line, in ms. A message and
/// its GoodCRC take less than 3 ms.
pub const LINE_BUSY_MS: u64 = 10;

/// Does this fixed sink's normal TX answer the last RX ([REPLY_LIMIT_MS])?
/// TxMode::Normal also covers independent PD2 commands and Soft_Reset.
/// Match the outgoing packet, not just the last message received: even a
/// data packet can be the final reply to a query (PD Tables 6.4–6.6).
pub fn is_response_to(received: u16, tx: &[u8]) -> bool {
    let [kind, flags, body @ ..] = tx else {
        return false;
    };
    let kind = kind & 0x1f;
    if flags & 0x80 != 0 {
        // Extended initiations use StartAms; normal chunks are continuations.
        return true;
    }
    if flags & 0x70 == 0 {
        // Accept, Reject, Wait, Not_Supported. PS_RDY has its own timer.
        return matches!(kind, 3 | 4 | 12 | 16);
    }
    match kind {
        // A new PD2 Request may also be initiated while Ready.
        2 | 9 => {
            let offer = received & (crate::EXTENDED | 0x1f);
            received & crate::OBJECT_COUNT != 0 && matches!(offer, 1 | 0x8011)
        }
        4 | 5 | 12 => true, // Sink_Capabilities, Battery_Status, Revision
        // Structured VDM with ACK, NAK or BUSY command type (Table 6.33).
        15 => matches!(body, [lo, hi, ..] if hi & 0x80 != 0 && lo & 0xc0 != 0),
        _ => false,
    }
}

/// What the Sink intends to transmit.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Access {
    /// First message of a Sink-initiated AMS under a PD3 explicit contract.
    StartPd3Contract,
    /// First message of a Sink-initiated AMS using PD2 or without a contract.
    StartPd2OrNoContract,
    /// Response or continuation within an existing AMS.
    ResponseOrContinuation,
}

impl Access {
    /// Check live levels only (DS Tables 37–38). For a PD3 contract start,
    /// only the 3 A band with COMP clear indicates SinkTxOK (PD Table 5.1).
    /// Waiting longer never converts SinkTxNG into permission (PD §7.2).
    #[must_use]
    pub fn allowed(self, status: Status) -> bool {
        self.allowed_with_vbus(status, status.status0 & status0::VBUSOK != 0)
    }

    pub(crate) fn allowed_with_vbus(self, status: Status, present: bool) -> bool {
        present && self.line_ready(status)
    }

    /// Check only the bus and CC sample, not VBUS. A session with an independent
    /// supply monitor must qualify power separately before submitting a packet.
    #[must_use]
    pub fn line_ready(self, status: Status) -> bool {
        let empty = status1::RX_EMPTY | status1::TX_EMPTY;
        let blocked = status1::RX_FULL | status1::TX_FULL | status1::OCP | status1::OVRTEMP;
        if status.status1 & (empty | blocked) != empty
            || status.status0 & (status0::ACTIVITY | status0::ALERT) != 0
        {
            return false;
        }
        match self {
            Self::StartPd3Contract => status.status0 & (status0::COMP | status0::BC_LVL) == 3,
            Self::StartPd2OrNoContract | Self::ResponseOrContinuation => true,
        }
    }
}

#[cfg(test)]
mod tests {
    use super::{Access::*, *};

    const READY: Status = Status {
        status0: status0::VBUSOK | 3,
        status1: status1::RX_EMPTY | status1::TX_EMPTY,
    };

    #[test]
    fn normal_mode_distinguishes_answers_from_new_pd2_commands() {
        let request = [0x42, 0x10, 0xc8, 0x20, 3, 0x10];
        assert!(is_response_to(0x1161, &request)); // Source_Capabilities
        for completed in [0x1164, 0x0165, 0x0566, 0x116f] {
            // Sink_Capabilities, Ping, PS_RDY or a VDM reply.
            assert!(!is_response_to(completed, &request));
            assert!(!is_response_to(completed, &[0x48, 0])); // Get_Sink_Cap
            assert!(!is_response_to(completed, &[0x4d, 0])); // Soft_Reset
        }
        assert!(is_response_to(0x0168, &[0x44, 0])); // Reject
        assert!(is_response_to(0x0168, &[0x44, 0x10, 0x2c, 0x91, 1, 0]));
        for cmd in [1, 0x41, 0x81, 0xc1] {
            let vdm = [0x4f, 0x10, cmd, 0x80, 0, 0xff];
            assert_eq!(is_response_to(0x116f, &vdm), cmd != 1);
        }
    }

    #[test]
    fn only_pd3_contract_start_needs_sink_tx_ok() {
        for band in 0..=3 {
            let sample = Status {
                status0: status0::VBUSOK | band,
                ..READY
            };
            assert_eq!(StartPd3Contract.allowed(sample), band == 3);
            assert!(StartPd2OrNoContract.allowed(sample));
            assert!(ResponseOrContinuation.allowed(sample));
        }
        assert!(!StartPd3Contract.allowed(Status {
            status0: READY.status0 | status0::COMP,
            ..READY
        }));
    }

    #[test]
    fn override_requires_uninterrupted_ng_and_never_opens_an_unsafe_gate() {
        let ng = Status {
            status0: status0::VBUSOK | 2,
            ..READY
        };
        let mut strict = SinkTx::default();
        assert!(!strict.observe(ng, 0));
        assert!(!strict.observe(ng, 200));
        let mut opt_in = SinkTx::standard(true);
        let default_current = Status {
            status0: status0::VBUSOK | 1,
            ..READY
        };
        assert!(!opt_in.observe(default_current, 0));
        assert!(!opt_in.observe(default_current, 200));
        for mut rule in [
            SinkTx::standard(true),
            SinkTx::comparator(Dac::new(26).unwrap(), true),
        ] {
            for interruption in [
                Status { status0: 2, ..ng },
                Status {
                    status0: status0::VBUSOK,
                    ..ng
                },
                Status {
                    status0: ng.status0 | status0::ACTIVITY,
                    ..ng
                },
                Status {
                    status0: ng.status0 | status0::ALERT,
                    ..ng
                },
                Status {
                    status1: status1::TX_EMPTY,
                    ..ng
                },
                Status {
                    status1: status1::RX_EMPTY,
                    ..ng
                },
                Status {
                    status1: ng.status1 | status1::OCP,
                    ..ng
                },
                Status {
                    status1: ng.status1 | status1::OVRTEMP,
                    ..ng
                },
            ] {
                rule.forget();
                assert!(!rule.observe(ng, 1));
                assert!(!rule.observe(ng, 100));
                assert!(rule.observe(ng, 101) && rule.overridden());
                assert!(!rule.observe(interruption, 102) && !rule.overridden());
                assert!(!rule.observe(ng, 103));
                assert!(!rule.observe(ng, 202));
            }
        }
    }

    #[test]
    fn every_access_requires_idle_powered_and_fault_free() {
        for access in [
            StartPd3Contract,
            StartPd2OrNoContract,
            ResponseOrContinuation,
        ] {
            assert!(access.allowed(READY));
            for bit in [status0::VBUSOK, status0::ACTIVITY, status0::ALERT] {
                assert!(!access.allowed(Status {
                    status0: READY.status0 ^ bit,
                    ..READY
                }));
            }
            for bit in [
                status1::RX_EMPTY,
                status1::TX_EMPTY,
                status1::RX_FULL,
                status1::TX_FULL,
                status1::OCP,
                status1::OVRTEMP,
            ] {
                assert!(!access.allowed(Status {
                    status1: READY.status1 ^ bit,
                    ..READY
                }));
            }
        }
    }
}
