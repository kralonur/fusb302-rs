//! One exclusive SOP′ handoff. Never negotiate roles or switch VCONN here.

use super::{
    Access, Error, GatedBus, MAX_FRAME_BYTES, Platform, Sink, Sop, Start, Tx, fault, identity, tx,
};
use crate::transport::{ID, State};
use fusb302_driver::{
    Power, Snapshot,
    control::{Control1, Control3, Retries},
    register::status0,
};
use usbpd_traits::{
    CableReport, CableStatus,
    DriverRxError::{self, Discarded},
    SENDER_RESPONSE_MS, VDM_RESPONSE_MS,
};

/// Known SOP′ state at the start of an authorized, single discovery attempt.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum CableStart {
    /// Fresh cable protocol state, no prior exchanges or VCONN swap.
    Fresh,
    /// Newly acquired VCONN: synchronize SOP′ with Soft_Reset first (PD §7.1.1).
    AfterVconnSwap,
}

// DS Table 25, PD Table 7.11: require the normal PD3 SOP retry setting
// before handoff. A PD2 cable request temporarily selects three retries.
const NORMAL: Control3 = Control3 {
    auto_retry: true,
    retries: Retries::Two,
    auto_soft_reset: false,
    auto_hard_reset: false,
    bist_tmode: false,
};

fn configured(snapshot: &Snapshot) -> bool {
    // DS Tables 18–19: Rd and MEAS on the active pin, VCONN opposite,
    // TX on the same CC, AUTO_CRC, SPECREV=01, sink/DFP. Never change
    // SOP roles when acknowledging SOP′ (DS p. 11).
    const CC1: [u8; 2] = [0x25, 0x35];
    const CC2: [u8; 2] = [0x1a, 0x36];
    // DS Tables 22–25: no TX_START/AUTO_PRE, SOP only, no toggle.
    let [c0, c1, c2, c3] = snapshot.control;
    matches!(snapshot.switches, CC1 | CC2)
        && c0 & 3 == 0
        && c1 == 0
        && c2 & 1 == 0
        && c3 == NORMAL.bits()
        && snapshot.power & Power::Measure as u8 == Power::Measure as u8
        && !fault(snapshot.status)
        && snapshot.status.status0 & status0::VBUSOK != 0
}

fn rx_error<E>(e: Error<E>) -> DriverRxError {
    match e {
        Error::HardReset => DriverRxError::HardReset,
        _ => Discarded,
    }
}

impl<B: GatedBus, P: Platform> Sink<B, P> {
    pub(super) async fn discover(
        &mut self,
        next_tx_id: u8,
        last_rx_id: Option<u8>,
    ) -> Result<CableReport, DriverRxError> {
        let mut report = CableReport {
            status: CableStatus::Deferred,
            objects: [0; 7],
            count: 0,
            revision: 0,
            next_tx_id,
            last_rx_id,
        };
        // PD Table 6.2: SOP MessageIDs are three bits, never SOP′ IDs.
        if next_tx_id > 7 || last_rx_id.is_some_and(|id| id > 7) || self.cable_sent {
            return Err(Discarded);
        }
        if self.inbox[0].is_some() {
            return Ok(report);
        }
        let start = self.platform.cable_ready().ok_or(Discarded)?;
        // Covers cancellation even while Transport itself is idle (e.g.
        // between an acknowledged request and the response).
        self.cable_active = true;
        if let Err(error) = self.inspect(start, &mut report).await {
            self.stop();
            return Err(error);
        }
        self.cable_active = false;
        Ok(report)
    }

    async fn inspect(
        &mut self,
        start: CableStart,
        report: &mut CableReport,
    ) -> Result<(), DriverRxError> {
        let snapshot = self
            .transport
            .device
            .snapshot()
            .await
            .map_err(|_| Discarded)?;
        if !configured(&snapshot) {
            return Err(Discarded);
        }
        if !Access::StartPd3Contract.allowed(snapshot.status) {
            return Ok(());
        }
        self.filter(true).await?;
        // PD §§6.1.3.2, 7.7, 7.32: start at PD3 ID 0. After Soft_Reset
        // and Accept both cable counters advance to 1, independently of SOP.
        let mut revision = 2;
        if start == CableStart::AfterVconnSwap {
            // PD Tables 6.2, 6.4: port, PD3, Soft_Reset, no objects.
            const RESET: [u8; 2] = [0x8d, 0];
            if let Some(rev) = self
                .exchange(start, &RESET, SENDER_RESPONSE_MS, |frame| {
                    // Accept, ID 0, from the plug. Ignore reserved bit 5.
                    let h = frame.header();
                    (h & 0xff1f == 0x0103).then_some(((h >> 6) as u8 & 3).max(1))
                })
                .await?
            {
                revision = rev;
            } else if self.cable_sent {
                // Failure to synchronize requires policy recovery, not a
                // speculative Discover Identity (PD §9.2.26.2.3).
                return Err(Discarded);
            }
        }
        if start == CableStart::Fresh || self.cable_sent {
            let id = u8::from(start == CableStart::AfterVconnSwap);
            let message = identity::request(revision, id);
            let answer = self
                .exchange(start, &message, VDM_RESPONSE_MS, |frame| {
                    identity::response(frame, report.next_tx_id, report.last_rx_id)
                        .filter(|r| r.revision <= revision)
                })
                .await?;
            if let Some(reply) = answer {
                *report = reply;
            } else if self.cable_sent {
                // No identity obtained. A partner interruption is NOT proof
                // that nothing went on the wire. Never automatically retry.
                report.status = CableStatus::Timeout;
            }
        }
        self.filter(false).await?;
        if revision == 1 {
            self.transport
                .device
                .set_control3(NORMAL)
                .await
                .map_err(|_| Discarded)?;
        }
        if !self
            .transport
            .device
            .control3_matches(NORMAL)
            .await
            .map_err(|_| Discarded)?
            || self.platform.cable_ready() != Some(start)
        {
            return Err(Discarded);
        }
        Ok(())
    }

    async fn filter(&mut self, enabled: bool) -> Result<(), DriverRxError> {
        let settings = Control1 {
            sop_prime: enabled,
            ..Control1::default()
        };
        let device = &mut self.transport.device;
        device.set_control1(settings).await.map_err(|_| Discarded)?;
        if !device
            .control1_matches(settings)
            .await
            .map_err(|_| Discarded)?
        {
            return Err(Discarded);
        }
        Ok(())
    }

    async fn exchange<T>(
        &mut self,
        start: CableStart,
        message: &[u8],
        timeout_ms: u64,
        parse: impl Fn(crate::Frame<'_>) -> Option<T>,
    ) -> Result<Option<T>, DriverRxError> {
        if self.platform.cable_ready() != Some(start) {
            return Err(Discarded);
        }
        // PD §§7.2, 7.13: *both* AMS starts require live SinkTxOK, even
        // when the cable negotiated PD2 under the PD3 partner contract.
        let sent = self
            .transport
            .start(tx::Sop::Cable, message, Access::StartPd3Contract, || {
                self.platform.now_ms()
            })
            .await
            .map_err(rx_error)?;
        if sent == Start::Deferred {
            return Ok(None);
        }
        self.cable_sent = true;
        // The only query with a nonzero TX ID follows the plug's ID 0
        // Accept. Ignore a retransmission of that Accept (PD §7.32.3).
        let after_accept = message[1] & (ID >> 8) as u8 != 0;
        // PD §§7.31.2, 7.31.11.1: time from the matching GoodCRC,
        // not the potentially later I_TXSENT confirmation.
        let mut ack = None;
        let mut reply = None;
        loop {
            if self.platform.cable_ready() != Some(start) {
                return Err(Discarded);
            }
            let mut buffer = [0; MAX_FRAME_BYTES];
            let event = self
                .transport
                .poll(&mut buffer, || self.platform.now_ms())
                .await
                .map_err(rx_error)?;
            let now = self.platform.now_ms();
            if let Tx::Acknowledged { at_ms } = event.tx {
                ack = Some(at_ms);
            }
            if let Some(frame) = event.received {
                if frame.sop() == Sop::Partner {
                    // PD §7.3: queue SOP untouched. Resolve any already
                    // submitted TX before returning ownership to policy.
                    self.enqueue(frame)?;
                } else if frame.sop() != Sop::Cable || frame.header() & (1 << 8) == 0 {
                    return Err(Discarded);
                } else if reply.is_none() && !(after_accept && frame.header() & ID == 0) {
                    // The ACK must precede a response in the FIFO even if
                    // I_TXSENT is late. Never accept a stale pre-ACK reply.
                    if ack.is_none()
                        && !matches!(&self.transport.state,
                        State::Waiting(tx) if tx.good_crc_ms.is_some())
                    {
                        return Err(Discarded);
                    }
                    reply = Some(parse(frame).ok_or(Discarded)?);
                }
            }
            match event.tx {
                Tx::Waiting => {}
                // After successful synchronization a lost transmission
                // requires policy recovery (PD §9.2.26.2.3), unlike an
                // unacknowledged first identity probe (§8.6.1.2.1).
                Tx::NotAcknowledged if after_accept => return Err(Discarded),
                Tx::NotAcknowledged => return Ok(None),
                _ if self.inbox[0].is_some() => return Ok(None),
                Tx::Interrupted => return Err(Discarded),
                _ => {
                    let elapsed = now.saturating_sub(ack.ok_or(Discarded)?);
                    if elapsed > timeout_ms {
                        return Ok(None);
                    }
                    if reply.is_some() || elapsed == timeout_ms {
                        return Ok(reply);
                    }
                }
            }
            self.platform.wait().await;
        }
    }
}
