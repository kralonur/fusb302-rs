//! Sink transmit arbitration for ordinary SOP* messages (PD §§7.2–7.3).
//!
//! The caller must power, select and settle the active CC measurement with
//! the comparator set to detect an open line (DS Tables 18, 20, 27, 37).
//! It owns timing, pending interrupts, in-flight TX and exclusive bus access
//! from the live sample through submission. A sample cannot reserve the line.

use fusb302_driver::{
    Status,
    register::{status0, status1},
};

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
