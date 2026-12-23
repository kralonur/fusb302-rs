//! Fixed-sink PHY for pd-stack-rs.

mod bist;
mod cable;
mod identity;
mod query;
mod session;
mod vconn;

pub use cable::{CableError, CableReport, CableStart, CableStatus};
pub use query::{CableQuery, CableReply};
pub use session::Session;

use super::{Error, Start, State, Transport, Tx, fault};
use crate::{
    Frame, HEADER_BYTES, MAX_FRAME_BYTES, MAX_OBJECTS, OBJECT_BYTES, Sop,
    arbitration::{self, Access},
};
use core::future::Future;
use fusb302_driver::{
    Fusb302,
    register::{interrupta, status0, status1},
    tx::{self, GatedBus},
};
use pd_phy::{Instant, TxError, TxMode};

/// Application timing, power supervision and explicit test permissions.
pub trait Platform {
    /// Use the policy engine's Embassy time domain, including time spent in I²C.
    fn now(&self) -> Instant {
        Instant::now()
    }

    /// Yield until a controller event or a short timer, whichever comes first.
    /// Must wake without an IRQ too (e.g. after 1 ms for the 5 ms reset timer).
    fn wait(&mut self) -> impl Future<Output = ()>;

    /// Confirm measured vSafe5V when `present`, or below the disconnect
    /// threshold otherwise. Neither follows from VBUSOK alone. Return false
    /// for missing, stale or intermediate measurements.
    fn vbus_matches(&self, status: fusb302_driver::Status, present: bool) -> bool;

    /// Check VBUS inside the final SOP transmit gate.
    /// The default requires controller VBUSOK (DS Tables 10, 37, 39). For
    /// independent sensing or low PPS, use a current, contract-qualified
    /// measurement (TC Table 4-3). Fail closed on stale or missing evidence;
    /// never substitute a constant or block the bus lease with sensor I/O.
    /// Does not replace continuous detach or fault supervision.
    fn vbus_present(&self, status: fusb302_driver::Status) -> bool {
        status.status0 & status0::VBUSOK != 0
    }

    /// Opt in only with an independent cutoff on detach, fault, Hard Reset,
    /// task cancellation and error recovery. Meet the pd-phy VCONN timing
    /// contract including ADC latency and bus time. No data-role swap.
    const VCONN_SWAP: bool = false;

    /// Authorize taking/retaining VCONN as a PD3 fixed-5V sink after
    /// handoff. Supply the verified active CC and board-approved trip.
    /// Must be live and non-blocking even inside the final bus gate.
    fn vconn_route(&self) -> Option<(fusb302_driver::cc::Cc, fusb302_driver::cc::OverCurrent)> {
        None
    }

    /// Fresh measured rail evidence, not a register echo. Off must be
    /// below vRaReconnect and vVconnDischarge. Never accept a stale sample.
    fn vconn_matches(&self, _enabled: bool) -> bool {
        false
    }

    /// Authorize SOP″ only after the protocol has identified a second
    /// controller on this active cable during this VCONN tenure.
    fn second_plug(&self) -> bool {
        false
    }

    /// Authorize cable access only while Ready as the DFP and VCONN
    /// Source under an explicit PD3 fixed 5 V contract. Check measured
    /// vSafe5V, stable VCONN and cable state (PD §§6.1.3, 7.13, 8.6.1.2.1).
    /// Must remain valid throughout each handoff. This and
    /// [Self::allow_cable_query] run inside the bus gate too; never block.
    fn cable_ready(&self) -> Option<CableStart> {
        None
    }

    /// Separately authorize a follow-up on the same attachment and uninterrupted
    /// VCONN tenure as discovery. Rechecked alongside [Self::cable_ready].
    /// Revoke permanently on a role, power or cable change (PD §§6.1.3, 7.13).
    fn allow_cable_query(&self, _query: CableQuery) -> bool {
        false
    }

    /// Confirm Ready, fixed PDO 1 and measured vSafe5V, and arm an
    /// independent carrier cutoff that survives cancellation or I²C
    /// failure. Only grant if entry within 300 ms of the request GoodCRC
    /// and a 30–60 ms carrier are guaranteed (PD §7.31.6, Table 7.10).
    fn arm_bist_cutoff(&mut self) -> bool {
        false
    }

    /// Release the independent cutoff after verified carrier shutdown.
    fn disarm_bist_cutoff(&mut self) {}

    /// Authorize the just-delivered, nonduplicate SOP request while
    /// PE_SNK_Ready under an explicit fixed 5 V contract at measured vSafe5V.
    /// Confirm its GoodCRC and timely handoff (before test traffic), and arm
    /// independent supervision surviving cancellation, stalled I²C or loss of
    /// this task. On failure reclaim and quiesce the port, clear and verify
    /// BIST_TMODE before reuse; PD_RESET alone is not specified to clear it
    /// (DS p. 12, Tables 25, 28). `observed_ms` is software observation,
    /// not wire time.
    fn arm_bist_test_data(&mut self, _observed_ms: u64) -> bool {
        false
    }

    /// Continuously supervise attachment, measured vSafe5V and PD connection.
    /// Latch any loss until recovery. This poll supplements, never replaces,
    /// independent detach and Hard Reset handling. Meet tSinkDisconnect
    /// (40 ms max where applicable; USB-C §4.5.2.2.5.2, Table 4-3).
    fn bist_test_data_valid(&self) -> bool {
        false
    }

    /// Release Test Data supervision only after received Hard Reset and
    /// verified BIST_TMODE clear. Policy still owes Transition_to_default.
    fn disarm_bist_test_data(&mut self) {}

    /// Notify the supervisor to stop this session and reclaim the controller.
    /// Must be idempotent. Also called on reuse after cancelled in-flight I/O.
    fn on_halt(&mut self);
}

// PD Table 6.2: PHY sees header and data, never the FIFO token or CRC.
struct Message {
    sop: pd_phy::Sop,
    bytes: [u8; HEADER_BYTES + MAX_OBJECTS * OBJECT_BYTES],
    len: u8,
    acknowledged_at: Instant,
}

enum BistRequest {
    Carrier(u64),
    TestData(u64),
}

impl Message {
    fn bist_request(&self) -> Option<BistRequest> {
        // PD Tables 6.2, 6.5, 6.23: non-extended SOP BIST, one BDO.
        // B27:0 are reserved and SHALL be ignored by the receiver.
        let header = u16::from_le_bytes([self.bytes[0], self.bytes[1]]);
        if self.sop != pd_phy::Sop::Sop
            || header & 0xf01f != 0x1003
            || usize::from(self.len) != HEADER_BYTES + OBJECT_BYTES
        {
            return None;
        }
        match self.bytes[5] >> 4 {
            0b0101 => Some(BistRequest::Carrier(self.acknowledged_at.as_millis())),
            0b1000 => Some(BistRequest::TestData(self.acknowledged_at.as_millis())),
            _ => None,
        }
    }

    fn from_frame(frame: Frame<'_>, acknowledged_at: Instant) -> Self {
        let len = HEADER_BYTES + frame.data().len();
        let mut message = Self {
            sop: match frame.sop() {
                Sop::Cable => pd_phy::Sop::SopPrime,
                Sop::CableDoublePrime => pd_phy::Sop::SopDoublePrime,
                _ => pd_phy::Sop::Sop,
            },
            bytes: [0; HEADER_BYTES + MAX_OBJECTS * OBJECT_BYTES],
            len: len as u8,
            acknowledged_at,
        };
        message.bytes[..HEADER_BYTES].copy_from_slice(&frame.header().to_le_bytes());
        message.bytes[HEADER_BYTES..len].copy_from_slice(frame.data());
        message
    }
}

/// One attached sink session. Hardware handles GoodCRC and retry; the
/// protocol layer owns SOP MessageIDs. Cable discovery and BIST need opt-in.
///
/// Pin the [Self::phy] session for use with a policy engine.
pub struct Sink<B, P> {
    transport: Transport<B>,
    platform: P,
    // Two crossing SOP messages, matching the firmware's bounded queue.
    // Never overwrite an unconsumed frame.
    inbox: [Option<Message>; 2],
    bist_request: Option<BistRequest>,
    terminal: bool,
    pending_reset: bool,
    response_to: Option<(pd_phy::Sop, u16, Instant)>,
    vconn: Option<(fusb302_driver::cc::Cc, fusb302_driver::cc::OverCurrent)>,
    far_filter: bool,
    cable_active: bool,
    cable: cable::Discovery,
}

impl<B, P: Platform> Sink<B, P> {
    /// Same prerequisites as [Transport::new]. Configure SOP only, sink
    /// AUTO_CRC with AUTO_PRE clear (DS p. 11, Tables 19, 22), and a
    /// matching active CC/TX pin. The owner must authorize any on-wire
    /// Hard Reset requested by the policy engine.
    pub fn new(device: Fusb302<B>, platform: P) -> Self {
        Self {
            transport: Transport::new(device),
            platform,
            inbox: [None, None],
            bist_request: None,
            terminal: false,
            pending_reset: false,
            response_to: None,
            vconn: None,
            far_filter: false,
            cable_active: false,
            cable: cable::Discovery::New,
        }
    }

    /// A pending TX outside a driver call means the caller cancelled it.
    pub fn halted(&self) -> bool {
        self.cable_active || !matches!(self.transport.state, State::Ready)
    }

    /// Take interrupt evidence accumulated by the transport, even after a halt.
    pub fn take_flags(&mut self) -> [u8; 3] {
        self.transport.take_flags()
    }

    /// Reclaim the controller without resetting or draining it.
    pub fn into_parts(self) -> (Fusb302<B>, P) {
        (self.transport.into_device(), self.platform)
    }

    fn stop(&mut self) {
        self.terminal = true;
        self.transport.state = State::Halted;
        self.platform.on_halt();
    }
}

impl<B: GatedBus, P: Platform> Sink<B, P> {
    /// Configure once before starting the PHY. Default is the standard CC
    /// band and open-line check. Allow a millisecond for MDAC to settle.
    pub async fn configure_sink_tx(
        &mut self,
        mut rule: arbitration::SinkTx,
    ) -> Result<(), Error<B::Error>> {
        self.require_ready()?;
        if let Some(mdac) = rule.mdac {
            // A cancelled change must never use the old classifier with
            // a possibly new hardware threshold.
            self.terminal = true;
            self.transport.state = State::Halted;
            if let Err(error) = self.transport.device.set_cc_threshold(mdac).await {
                self.stop();
                return Err(match error {
                    fusb302_driver::cc::RouteError::Bus(e) => Error::Bus(e),
                    _ => Error::RecoveryIncomplete,
                });
            }
            let at = self.platform.now();
            while self
                .platform
                .now()
                .saturating_duration_since(at)
                .as_millis()
                < 1
            {
                self.platform.wait().await;
            }
            self.terminal = false;
            self.transport.state = State::Ready;
        } else if self.transport.sink_tx.mdac.is_some() {
            // The previous open-line threshold is not known here.
            return Err(Error::NotQuiescent);
        }
        rule.forget();
        self.transport.sink_tx = rule;
        Ok(())
    }

    fn require_ready(&mut self) -> Result<(), Error<B::Error>> {
        if self.halted() {
            self.stop();
            return Err(Error::Halted);
        }
        Ok(())
    }

    fn enqueue(&mut self, frame: Frame<'_>, at: Instant) -> Result<(), Error<B::Error>> {
        if self.inbox[1].is_some()
            || (frame.sop() == Sop::CableDoublePrime && !self.far_filter)
            || (frame.sop() != Sop::Partner
                && (!self.plug_ready(frame.sop()) || frame.header() & 0x120 != 0x100))
        {
            return Err(Error::UnexpectedRx);
        }
        let slot = usize::from(self.inbox[0].is_some());
        self.inbox[slot] = Some(Message::from_frame(frame, at));
        Ok(())
    }

    // Do not repeat a possibly executed command. Re-establish a verified
    // boundary instead. A peer reset is still reported to the engine.
    async fn restart(&mut self) -> Result<(), Error<B::Error>> {
        self.inbox = [None, None];
        self.response_to = None;
        self.bist_request = None;
        self.cable = cable::Discovery::New;
        let mut reset = false;
        if P::VCONN_SWAP && self.vconn.is_some() {
            // A second reset during discharge doesn't excuse verification.
            for attempt in 0..2 {
                match self.power_off().await {
                    Ok(()) => break,
                    Err(Error::HardReset) if attempt == 0 => reset = true,
                    Err(Error::Bus(e)) => {
                        self.stop();
                        return Err(Error::Bus(e));
                    }
                    Err(_) => {
                        self.stop();
                        return Err(Error::RecoveryIncomplete);
                    }
                }
            }
        }
        let result = self.transport.recover_attached().await;
        if reset && result.is_ok() {
            return Err(Error::HardReset);
        }
        if !matches!(result, Ok(()) | Err(Error::HardReset)) {
            self.stop();
        }
        result
    }

    async fn recover_error(&mut self, error: Error<B::Error>) -> Result<(), Error<B::Error>> {
        if matches!(error, Error::Bus(_)) {
            self.stop();
            return Err(error);
        }
        if matches!(error, Error::HardReset) {
            self.restart().await?;
            return Err(Error::HardReset);
        }
        // Successful readback, not the number of malformed peer packets,
        // decides whether this controller can continue. Preserve the stack's
        // VCONN tenure across local FIFO recovery.
        if P::VCONN_SWAP
            && let Some((cc, _)) = self.vconn
        {
            return self.recover_powered(cc).await;
        }
        self.restart().await
    }

    async fn poll(&mut self) -> Result<(Tx, Instant), Error<B::Error>> {
        let mut buffer = [0; MAX_FRAME_BYTES];
        let mut at = Instant::from_ticks(0);
        let transmitting = matches!(self.transport.state, State::Waiting(_));
        let report = self
            .transport
            .poll(&mut buffer, || {
                at = self.platform.now();
                at.as_millis()
            })
            .await;
        let result = report.and_then(|report| {
            if let Some(frame) = report.received {
                self.enqueue(frame, at)?;
            }
            Ok(report.tx)
        });
        match result {
            Ok(tx) => Ok((tx, at)),
            Err(error) => {
                self.recover_error(error).await?;
                Ok((
                    if transmitting {
                        Tx::NotAcknowledged
                    } else {
                        Tx::Idle
                    },
                    at,
                ))
            }
        }
    }

    async fn tx_error(
        &mut self,
        error: Error<B::Error>,
        unsent: Option<TxMode>,
    ) -> TxError<Error<B::Error>> {
        match self.recover_error(error).await {
            // Only a known unqueued AMS start can retain its MessageID.
            Ok(()) if unsent == Some(TxMode::StartAms) => TxError::Deferred,
            Ok(()) => TxError::NoGoodCrc,
            Err(error) => session::tx_error(error),
        }
    }

    // Discarded promises an SOP frame, not merely a late cable reply.
    fn displaced(&self, mode: TxMode) -> TxError<Error<B::Error>> {
        if self.inbox[0]
            .as_ref()
            .is_some_and(|m| m.sop == pd_phy::Sop::Sop)
        {
            TxError::Discarded
        } else if mode == TxMode::StartAms {
            TxError::Deferred
        } else {
            TxError::NoGoodCrc
        }
    }

    async fn send(
        &mut self,
        sop: Sop,
        data: &[u8],
        mode: TxMode,
    ) -> Result<Instant, TxError<Error<B::Error>>> {
        self.bist_request = None;
        if self.inbox[0].is_some() {
            return Err(self.displaced(mode));
        }
        if sop != Sop::Partner && !self.plug_ready(sop) {
            return Err(TxError::InvalidFrame);
        }
        if sop == Sop::CableDoublePrime && !self.far_filter {
            self.transport.state = State::Halted;
            if let Err(e) = self.filters(true, true).await {
                return Err(self.tx_error(e, Some(mode)).await);
            }
            self.transport.state = State::Ready;
        }
        let access = match mode {
            TxMode::Normal => Access::ResponseOrContinuation,
            TxMode::StartAms => Access::StartPd3Contract,
        };
        let began = self.platform.now();
        let response = self.response_to.take().and_then(|(address, header, at)| {
            (mode == TxMode::Normal
                && matches!(
                    (address, sop),
                    (pd_phy::Sop::Sop, Sop::Partner)
                        | (pd_phy::Sop::SopPrime, Sop::Cable)
                        | (pd_phy::Sop::SopDoublePrime, Sop::CableDoublePrime)
                )
                && arbitration::is_response_to(header, data))
            .then_some(at)
        });
        // Includes time spent in policy, bus acquisition and register setup.
        let late = |now: Instant| {
            response.is_some_and(|at| {
                now.saturating_duration_since(at).as_millis() >= arbitration::REPLY_LIMIT_MS
            })
        };
        loop {
            if late(self.platform.now()) {
                return Err(TxError::NoGoodCrc);
            }
            // Before the final gate, only RX evidence can defer submission.
            // At the gate, activity or power loss alone does not imply a frame.
            let mut check_rx = true;
            let mut powered = true;
            match self
                .transport
                .start_with_vbus(
                    sop,
                    data,
                    access,
                    || self.platform.now().as_millis(),
                    |s| {
                        check_rx = s.status1 & status1::RX_EMPTY == 0;
                        powered = self.platform.vbus_present(s)
                            && (sop == Sop::Partner
                                || (self.platform.vbus_matches(s, true)
                                    && vconn::allowed(&self.platform, self.vconn, sop)));
                        powered && !late(self.platform.now())
                    },
                )
                .await
            {
                Ok(Start::Submitted) => break,
                Ok(Start::Deferred) => {
                    // Discarded consumes a MessageID and promises the stack a
                    // packet on its next receive. Verify and queue it first.
                    if check_rx {
                        self.poll().await.map_err(session::tx_error)?;
                        if self.inbox[0].is_some() {
                            return Err(self.displaced(mode));
                        }
                    }
                    if mode == TxMode::StartAms {
                        return Err(TxError::Deferred);
                    }
                    let waited = self.platform.now().saturating_duration_since(began);
                    if !powered || waited.as_millis() >= arbitration::LINE_BUSY_MS {
                        return Err(TxError::NoGoodCrc);
                    }
                    self.platform.wait().await;
                }
                Err(Error::InvalidTx | Error::Frame(_) | Error::Encode(_)) => {
                    return Err(TxError::InvalidFrame);
                }
                Err(error) => return Err(self.tx_error(error, Some(mode)).await),
            }
        }
        let mut ack = None;
        loop {
            let (tx, at) = self.poll().await.map_err(session::tx_error)?;
            match tx {
                Tx::Acknowledged { .. } => return Ok(ack.unwrap_or(at)),
                Tx::Waiting => {
                    // A matching GoodCRC can precede I_TXSENT by several polls.
                    if matches!(&self.transport.state, State::Waiting(p) if p.good_crc_ms.is_some())
                    {
                        ack.get_or_insert(at);
                    }
                    self.platform.wait().await;
                }
                Tx::NotAcknowledged => return Err(TxError::NoGoodCrc),
                Tx::Interrupted => return Err(self.displaced(TxMode::Normal)),
                Tx::Idle => return Err(self.tx_error(Error::UnexpectedTx, None).await),
            }
        }
    }

    async fn transmit_hard_reset(&mut self) -> Result<(), TxError<Error<B::Error>>> {
        if let Err(error) = self.signal_reset().await {
            return Err(self.tx_error(error, None).await);
        }
        self.restart().await.map_err(session::tx_error)
    }

    async fn signal_reset(&mut self) -> Result<(), Error<B::Error>> {
        // PD §7.31.10.1, Table 7.10; DS Table 12. Expiry counts as sent
        // to the policy engine, not proof of signaling or a VBUS transition.
        const COMPLETE_MS: u64 = 5;
        self.inbox = [None, None];
        self.transport.state = State::Halted;
        // Reject stale I_HARDSENT before issuing the self-clearing command
        // (DS Tables 25, 35). No SinkTxOK gate for a Hard Reset.
        let _ = self.transport.events(None).await?;
        self.transport
            .device
            .send_hard_reset()
            .await
            .map_err(Error::Bus)?;
        let began = self.platform.now().as_millis();
        loop {
            let irq = self.transport.read_irq().await?;
            if irq.a & interrupta::I_HARDSENT != 0
                || self.platform.now().as_millis().saturating_sub(began) >= COMPLETE_MS
            {
                return Ok(());
            }
            self.platform.wait().await;
        }
    }
}
