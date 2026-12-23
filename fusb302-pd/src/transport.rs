//! One owner, one outstanding sink transmission. Policy supplies MessageIDs,
//! AMS classification and a monotonic millisecond clock. No software retries.

mod adapter;
pub use adapter::{
    CableError, CableQuery, CableReply, CableReport, CableStart, CableStatus, Platform, Session,
    Sink,
};

use crate::{
    Frame, FrameError, MAX_FRAME_BYTES, ReadError, Sop,
    arbitration::{Access, SinkTx},
    is_good_crc, read_nonempty, validate_message,
};
use embedded_hal_async::i2c::I2c;
use fusb302_driver::{
    Fusb302, Interrupts, Reset, Status,
    control::{Control3, Retries},
    register::{interrupt, interrupta, interruptb, status0, status1},
    tx::{self, GatedBus, Packet},
};
use thiserror::Error;

// Host observation window retained from the existing firmware's TX wait,
// in milliseconds. Not the on-wire CRCReceiveTimer (DS Table 12). Some
// immediate responses left a matching GoodCRC in RX without I_TXSENT.
const CONFIRM_MS: u64 = 15;
// PD Table 6.2: MessageID in bits 11:9; compare in place.
const ID: u16 = 0b111 << 9;

fn soft_reset(header: u16) -> bool {
    // PD Tables 6.2, 6.4: non-extended, no objects, control type 01101.
    header & 0xf01f == 0b01101
}

#[derive(Debug, Error)]
pub enum Error<E> {
    #[error("I2C operation failed: {0:?}")]
    Bus(E),
    #[error(transparent)]
    Frame(#[from] FrameError),
    #[error(transparent)]
    Encode(#[from] tx::EncodeError),
    #[error("unexpected address or receive queue full")]
    UnexpectedRx,
    #[error("invalid sink transmit header")]
    InvalidTx,
    #[error("a transmission is already pending")]
    Busy,
    #[error("transport halted; recover the controller before reuse")]
    Halted,
    #[error("hard reset received")]
    HardReset,
    #[error("transmit collision")]
    Collision,
    #[error("controller fault or full FIFO")]
    Fault,
    #[error("unexpected or contradictory transmission evidence")]
    UnexpectedTx,
    #[error("GoodCRC does not match an outstanding transmission")]
    UnexpectedAck,
    #[error("missing Soft_Reset frame")]
    MissingReset,
    #[error("CONTROL3 readback mismatch")]
    RetryConfiguration,
    #[error("transmit confirmation timed out")]
    Timeout,
    #[error("disconnect CC reception, TX and VCONN and stop toggling before recovery")]
    NotQuiescent,
    #[error("FIFO recovery not confirmed")]
    RecoveryIncomplete,
}

/// Submission is not delivery.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
#[must_use]
pub enum Start {
    Submitted,
    /// No FIFO write. Service incoming traffic and re-evaluate permission.
    Deferred,
}

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Tx {
    Idle,
    Waiting,
    /// First software observation of the matching GoodCRC. Do not restart
    /// the sender response timer at the later confirmation (PD §7.31.2).
    Acknowledged {
        at_ms: u64,
    },
    /// Hardware retries exhausted. Policy owns protocol recovery (PD §7.1.1).
    NotAcknowledged,
    /// A received Soft_Reset or an SOP packet during collision superseded TX.
    Interrupted,
}

/// A peer request or response may arrive while confirmation is pending.
/// Handle both fields before starting another exchange.
#[derive(Debug)]
#[must_use]
pub struct Report<'a> {
    pub received: Option<Frame<'a>>,
    pub tx: Tx,
    /// Poll again: another packet may be buffered or still arriving.
    pub rx_pending: bool,
}

/// Confirmation evidence for one submitted packet. For sessions that own
/// their own IRQ loop; never share a controller with an active `Transport`.
pub struct Pending {
    sop: Sop,
    header: u16,
    submitted_ms: u64,
    good_crc_ms: Option<u64>,
    sent: bool,
    retry_failed: bool,
    collision: bool,
}

impl Pending {
    /// Start the observation window after the FIFO write completes.
    pub fn new(sop: Sop, header: u16, submitted_ms: u64) -> Self {
        Self {
            sop,
            header,
            submitted_ms,
            good_crc_ms: None,
            sent: false,
            retry_failed: false,
            collision: false,
        }
    }

    pub fn reset_with_zero_id(&self) -> bool {
        soft_reset(self.header) && self.header & ID == 0
    }

    /// Only feed CRC-checked frames. PD Table 6.2: a cable acknowledgement
    /// comes from the opposite end (bit 8); never check power role on SOP.
    #[must_use]
    pub fn acknowledge(&mut self, sop: Sop, header: u16, now_ms: impl FnOnce() -> u64) -> bool {
        const CABLE_PLUG: u16 = 1 << 8;
        if self.retry_failed
            || !is_good_crc(header)
            || self.sop != sop
            || (self.header ^ header) & ID != 0
            || (sop != Sop::Partner && (self.header ^ header) & CABLE_PLUG == 0)
        {
            return false;
        }
        self.good_crc_ms.get_or_insert_with(now_ms);
        true
    }

    /// Latch I_TXSENT. A simultaneous or later I_RETRYFAIL conflicts with
    /// either positive indication and must halt the session.
    #[must_use]
    pub fn observe_irq(&mut self, flags: u8) -> bool {
        self.sent |= flags & interrupta::I_TXSENT != 0;
        self.retry_failed |= flags & interrupta::I_RETRYFAIL != 0;
        !self.retry_failed || (!self.sent && self.good_crc_ms.is_none())
    }

    pub fn expired(&self, now: u64) -> bool {
        now.saturating_sub(self.submitted_ms) >= CONFIRM_MS
    }

    /// After ruling out faults, retries, collisions and resets, return the
    /// first matching GoodCRC time, not the later confirmation time.
    pub fn confirmed_at(&self, now: u64, status: u8) -> Option<u64> {
        let empty = status & (status1::TX_EMPTY | status1::TX_FULL) == status1::TX_EMPTY;
        self.good_crc_ms
            .filter(|_| !self.retry_failed && (self.sent || (self.expired(now) && empty)))
    }
}

enum State {
    Ready,
    Waiting(Pending),
    Halted,
}

pub struct Transport<B> {
    device: Fusb302<B>,
    state: State,
    draining: bool,
    reset_pending: bool,
    reset_seen: bool,
    flags: [u8; 3],
    sink_tx: SinkTx,
}

impl<B> Transport<B> {
    /// Take exclusive ownership at a known FIFO boundary. The application
    /// must configure the CC path, power, automatic GoodCRC (AUTO_CRC set,
    /// AUTO_PRE clear, DS p. 11, Tables 19 and 22), SOP filters and
    /// VBUS sensing beforehand. Do not enable automatic resets or BIST.
    pub fn new(device: Fusb302<B>) -> Self {
        Self {
            device,
            state: State::Ready,
            draining: false,
            reset_pending: false,
            reset_seen: false,
            flags: [0; 3],
            sink_tx: SinkTx::default(),
        }
    }

    /// Releases ownership without undoing writes or draining either FIFO.
    pub fn into_device(self) -> Fusb302<B> {
        self.device
    }

    pub fn halted(&self) -> bool {
        matches!(self.state, State::Halted)
    }

    /// OR-latched INTERRUPTA, INTERRUPTB, INTERRUPT, including on later
    /// failure. Not counters; partial read-clear transactions can lose events.
    pub fn take_flags(&mut self) -> [u8; 3] {
        core::mem::take(&mut self.flags)
    }
}

fn fault(status: Status) -> bool {
    status.status1 & (status1::OCP | status1::OVRTEMP | status1::RX_FULL | status1::TX_FULL) != 0
        || status.status0 & status0::ALERT != 0
}

impl<B: I2c> Transport<B> {
    /// Restart PD on a known attached sink route (VCONN, toggle and BIST off).
    /// Unlike [recover], this keeps Rd, the selected CC and hardware GoodCRC.
    /// Interrupt evidence remains available via [Self::take_flags]. A packet
    /// that arrives after the flush stays queued for the next poll. A new
    /// Hard Reset during recovery is reported with the transport ready.
    pub fn recover_attached(&mut self) -> impl Future<Output = Result<(), Error<B::Error>>> {
        self.recover_route(None, |_| true)
    }

    async fn recover_route(
        &mut self,
        powered: Option<(fusb302_driver::cc::Cc, bool)>,
        rails_valid: impl FnOnce(Status) -> bool,
    ) -> Result<(), Error<B::Error>> {
        self.state = State::Halted;
        self.sink_tx.forget();
        if !self.device.restart_pd(powered).await.map_err(Error::Bus)? {
            return Err(Error::RecoveryIncomplete);
        }
        let irq = self.device.take_interrupts().await.map_err(Error::Bus)?;
        self.flags[0] |= irq.a;
        self.flags[1] |= irq.b;
        self.flags[2] |= irq.main;
        let reset = irq.a & interrupta::I_HARDRST != 0;
        if irq.status.status1 & status1::TX_EMPTY == 0
            || fault(irq.status)
            || irq.a & interrupta::I_OCP_TEMP != 0
            || irq.main & interrupt::I_ALERT != 0
            || (!reset && !rails_valid(irq.status))
        {
            return Err(Error::RecoveryIncomplete);
        }
        // The peer may repeat its packet right after the flush. Its interrupts
        // are consumed here, so remember to read it.
        self.draining = irq.status.status1 & status1::RX_EMPTY == 0
            || irq.main & interrupt::I_CRC_CHK != 0
            || irq.b & interruptb::I_GCRCSENT != 0;
        if reset && self.draining {
            // Nothing from before a Hard Reset may reach the policy.
            self.device.flush_rx().await.map_err(Error::Bus)?;
        }
        self.reset_seen = false;
        self.reset_pending = false;
        self.state = State::Ready;
        if reset {
            return Err(Error::HardReset);
        }
        Ok(())
    }

    // DS Tables 35–39: read-clear IRQs can coalesce. Reset/fault/collision
    // outrank successful delivery; never treat I_CRC_CHK as CRC proof.
    async fn sample_irq(&mut self) -> Result<Interrupts, Error<B::Error>> {
        let irq = self.device.take_interrupts().await.map_err(Error::Bus)?;
        self.flags[0] |= irq.a;
        self.flags[1] |= irq.b;
        self.flags[2] |= irq.main;
        // An IRQ can reveal a break in the quiet interval between samples.
        if irq.a != 0
            || irq.b != 0
            || irq.main != 0
            || !Access::ResponseOrContinuation.allowed(irq.status)
            || !self.sink_tx.ng(irq.status)
        {
            self.sink_tx.forget();
        }
        if irq.a & interrupta::I_HARDRST != 0 {
            return Err(Error::HardReset);
        }
        if irq.a & interrupta::I_OCP_TEMP != 0
            || irq.main & interrupt::I_ALERT != 0
            || fault(irq.status)
        {
            return Err(Error::Fault);
        }
        Ok(irq)
    }

    async fn read_irq(&mut self) -> Result<Interrupts, Error<B::Error>> {
        let irq = self.sample_irq().await?;
        if irq.main & interrupt::I_COLLISION != 0 {
            return Err(Error::Collision);
        }
        Ok(irq)
    }

    async fn events(&mut self, pending: Option<&Pending>) -> Result<Interrupts, Error<B::Error>> {
        let irq = if let Some(tx) = pending {
            let irq = self.sample_irq().await?;
            // DS Table 39: collision suppresses this TX attempt but RX
            // continues. Contradictory delivery evidence is not recoverable.
            if (tx.collision || irq.main & interrupt::I_COLLISION != 0)
                && (tx.sent
                    || tx.good_crc_ms.is_some()
                    || irq.a & (interrupta::I_TXSENT | interrupta::I_RETRYFAIL) != 0)
            {
                return Err(Error::Collision);
            }
            irq
        } else {
            self.read_irq().await?
        };
        let tx_flags = interrupta::I_TXSENT | interrupta::I_RETRYFAIL;
        if irq.a & (interrupta::I_HARDSENT | interrupta::I_SOFTFAIL) != 0
            || (pending.is_none() && irq.a & tx_flags != 0)
        {
            return Err(Error::UnexpectedTx);
        }
        // INTERRUPTA precedes STATUS and INTERRUPT in the burst. A peer
        // Soft_Reset can reach the FIFO a poll before its I_SOFTRST latch.
        if irq.a & interrupta::I_SOFTRST != 0
            && !self.reset_seen
            && !pending.is_some_and(|p| soft_reset(p.header))
        {
            self.reset_pending = true;
            self.draining = true;
        }
        self.reset_seen = false;
        self.draining |= irq.main & interrupt::I_CRC_CHK != 0
            || irq.a & interrupta::I_TXSENT != 0
            || irq.b & interruptb::I_GCRCSENT != 0;
        Ok(irq)
    }

    /// Consume fresh events and at most one completed frame. Poll until idle
    /// after an IRQ, and periodically while waiting (even without an IRQ).
    /// Sample the clock immediately after IRQ observation, before draining RX.
    /// A failed or cancelled poll leaves the transport halted.
    pub async fn poll<'a>(
        &mut self,
        buffer: &'a mut [u8; MAX_FRAME_BYTES],
        now_ms: impl FnOnce() -> u64,
    ) -> Result<Report<'a>, Error<B::Error>> {
        // Arm before the first await. A dropped future may have consumed
        // IRQs or a partial FIFO packet even if I²C never reported success.
        let mut pending = match core::mem::replace(&mut self.state, State::Halted) {
            State::Halted => return Err(Error::Halted),
            State::Ready => None,
            State::Waiting(tx) => Some(tx),
        };
        let irq = self.events(pending.as_ref()).await?;
        let now = now_ms();
        let mut received = None;
        let mut status = irq.status;
        if self.draining {
            // The IRQ burst samples STATUS before the final I_CRC_CHK bit.
            // Recheck for late activity or overflow before touching the FIFO.
            status = self.device.status().await.map_err(Error::Bus)?;
            if fault(status) {
                return Err(Error::Fault);
            }
            self.draining = status.status1 & status1::RX_EMPTY == 0;
            // Completion hints can coalesce. Drain to observed empty, never
            // by scanning for token patterns (DS Tables 40–42).
            if self.draining && status.status0 & status0::ACTIVITY == 0 {
                received = match read_nonempty(&mut self.device, buffer).await {
                    Ok(frame) => Some(frame),
                    // PD Table 6.57: ignore only after the entire packet
                    // and CRC have been checked. Keep draining next poll.
                    Err(ReadError::Frame(FrameError::InvalidChunkNumber)) => None,
                    Err(ReadError::Bus(e)) => return Err(Error::Bus(e)),
                    Err(ReadError::Frame(e)) => return Err(Error::Frame(e)),
                };
            }
        }
        let rx_pending = status.status1 & status1::RX_EMPTY == 0;
        if self.reset_pending && !rx_pending {
            return Err(Error::MissingReset);
        }
        let reset = received.as_ref().is_some_and(|f| soft_reset(f.header()));
        if reset {
            self.reset_seen = !self.reset_pending;
            self.reset_pending = false;
        }
        if let Some(ack) = received.as_ref().filter(|f| is_good_crc(f.header())) {
            // PD §§6.1.2–3, 9.1.2.2.1.6: ignore revision for GoodCRC. Identity
            // is per SOP* and MessageID, not a global success interrupt.
            let tx = pending.as_mut().ok_or(Error::UnexpectedAck)?;
            if !tx.acknowledge(ack.sop(), ack.header(), || now) {
                return Err(Error::UnexpectedAck);
            }
            received = None;
        }
        // Borrow in place: moving Pending here keeps a second copy across flush_tx.
        let tx = if let Some(tx) = pending.as_mut() {
            tx.collision |= irq.main & interrupt::I_COLLISION != 0;
            if tx.collision && tx.good_crc_ms.is_some() {
                return Err(Error::Collision);
            }
            if !tx.observe_irq(irq.a) {
                return Err(Error::UnexpectedTx);
            }
            let expired = tx.expired(now);
            if irq.a & interrupta::I_RETRYFAIL != 0 {
                Tx::NotAcknowledged
            } else if tx.collision && received.as_ref().is_some_and(|f| f.sop() == Sop::Partner) {
                // PD §7.3, Table 7.3: deliver SOP, discard the pending TX.
                // DS Tables 22, 38: clear only unsent TX bytes, never RX.
                if status.status1 & status1::TX_EMPTY == 0 {
                    self.device.flush_tx().await.map_err(Error::Bus)?;
                    let live = self.device.status().await.map_err(Error::Bus)?;
                    if fault(live) || live.status1 & status1::TX_EMPTY == 0 {
                        return Err(Error::RecoveryIncomplete);
                    }
                }
                Tx::Interrupted
            } else if tx.collision && expired {
                // Without a valid SOP there is nothing to hand to policy.
                return Err(Error::Collision);
            } else if reset {
                Tx::Interrupted
            } else if let Some(at_ms) = tx.confirmed_at(now, status.status1)
                && !self.reset_pending
            {
                Tx::Acknowledged { at_ms }
            } else if expired {
                return Err(Error::Timeout);
            } else {
                self.state = State::Waiting(pending.ok_or(Error::UnexpectedTx)?);
                return Ok(Report {
                    received,
                    tx: Tx::Waiting,
                    rx_pending,
                });
            }
        } else {
            Tx::Idle
        };
        self.state = State::Ready;
        Ok(Report {
            received,
            tx,
            rx_pending,
        })
    }
}

impl<B: GatedBus> Transport<B> {
    /// Submit one framed PD message (header + wire payload, no token or CRC).
    /// The policy layer supplies the correct access class for the *port*
    /// contract, including for cable messages. No elapsed-time bypass.
    pub async fn start(
        &mut self,
        sop: tx::Sop,
        message: &[u8],
        access: Access,
        now_ms: impl Fn() -> u64,
    ) -> Result<Start, Error<B::Error>> {
        self.start_with_vbus(sop, message, access, now_ms, |status| {
            status.status0 & status0::VBUSOK != 0
        })
        .await
    }

    /// Like [Self::start], with a synchronous, contract-qualified VBUS check
    /// at the final bus gate. See [Platform::vbus_present]. Other gates,
    /// including SinkTxOK, are unchanged.
    pub async fn start_with_vbus(
        &mut self,
        sop: tx::Sop,
        message: &[u8],
        access: Access,
        now_ms: impl Fn() -> u64,
        vbus_present: impl FnOnce(Status) -> bool,
    ) -> Result<Start, Error<B::Error>> {
        match self.state {
            State::Halted => return Err(Error::Halted),
            State::Waiting(_) => return Err(Error::Busy),
            State::Ready => {}
        }
        // Debug ordered sets belong to the controller API, not this sink.
        if matches!(sop, Sop::Debug | Sop::DebugDoublePrime) {
            return Err(Error::InvalidTx);
        }
        let header = validate_message(message)?;
        // PD Table 6.2: bit 8 is clear for a sink or port (not a cable
        // plug); bit 5 is reserved when addressing either cable plug.
        const SOURCE_OR_PLUG: u16 = 1 << 8;
        const DATA_ROLE: u16 = 1 << 5;
        if header & SOURCE_OR_PLUG != 0 || (sop != tx::Sop::Partner && header & DATA_ROLE != 0) {
            return Err(Error::InvalidTx);
        }
        // PD §6.5.1.1: extended port-to-plug messages must be chunked.
        // validate_message above has checked the extended header length.
        if sop != tx::Sop::Partner && header & crate::EXTENDED != 0 && message[3] & 0x80 == 0 {
            return Err(Error::InvalidTx);
        }
        if is_good_crc(header) || (soft_reset(header) && header & ID != 0) {
            return Err(Error::InvalidTx);
        }
        // PD Table 6.2: revision bits 7:6. Use two retries for PD3 (PD Table 7.12)
        // and three for PD2 compatibility, excluding the first packet (DS Table 25).
        let retries = match (header >> 6) & 3 {
            1 => Retries::Three,
            2 => Retries::Two,
            _ => return Err(Error::InvalidTx),
        };
        let settings = Control3 {
            auto_retry: true,
            retries,
            ..Control3::default()
        };
        let packet = Packet::new(sop, message)?;
        self.state = State::Halted;
        let irq = self.events(None).await?;
        if irq.status.status1 & status1::RX_EMPTY == 0
            || self.reset_pending
            || irq.main & interrupt::I_CRC_CHK != 0
            || irq.b & interruptb::I_GCRCSENT != 0
        {
            self.state = State::Ready;
            return Ok(Start::Deferred);
        }
        self.draining = false;
        if irq.status.status1 & status1::TX_EMPTY == 0 {
            return Err(Error::UnexpectedTx);
        }
        self.device
            .set_control3(settings)
            .await
            .map_err(Error::Bus)?;
        if !self
            .device
            .control3_matches(settings)
            .await
            .map_err(Error::Bus)?
        {
            return Err(Error::RetryConfiguration);
        }
        let mut late_fault = false;
        let sent = self
            .device
            .submit_if(&packet, |s| {
                late_fault = fault(s);
                let present = vbus_present(s);
                if access == Access::StartPd3Contract {
                    self.sink_tx.qualify(s, present, now_ms())
                } else {
                    self.sink_tx.forget();
                    access.allowed_with_vbus(s, present)
                }
            })
            .await
            .map_err(Error::Bus)?;
        if late_fault {
            return Err(Error::Fault);
        }
        if !sent {
            self.state = State::Ready;
            return Ok(Start::Deferred);
        }
        self.sink_tx.forget();
        self.state = State::Waiting(Pending::new(sop, header, now_ms()));
        Ok(Start::Submitted)
    }
}

/// Destructive local recovery at an explicitly quiesced boundary. This is
/// not a protocol Soft_Reset, Hard Reset, VBUS check or permission to resume.
/// Reconfigure the port and reconcile policy before creating a new transport.
/// If interrupted, assume the controller state is unknown.
pub async fn recover<B: I2c>(device: &mut Fusb302<B>) -> Result<Interrupts, Error<B::Error>> {
    let snapshot = device.snapshot().await.map_err(Error::Bus)?;
    // DS Tables 18, 19, 24: no selected CC, VCONN, TX, AUTO_CRC or toggle.
    const CC_OR_VCONN: u8 = 0x3c;
    const TX_OR_AUTO_CRC: u8 = 0x07;
    const TOGGLE: u8 = 1;
    if snapshot.switches[0] & CC_OR_VCONN != 0
        || snapshot.switches[1] & TX_OR_AUTO_CRC != 0
        || snapshot.control[2] & TOGGLE != 0
        || snapshot.status.status0 & status0::ACTIVITY != 0
    {
        return Err(Error::NotQuiescent);
    }
    // DS Table 28 does not guarantee PD_RESET flushes either FIFO.
    device.reset(Reset::PdLogic).await.map_err(Error::Bus)?;
    device.flush_tx().await.map_err(Error::Bus)?;
    device.flush_rx().await.map_err(Error::Bus)?;
    let irq = device.take_interrupts().await.map_err(Error::Bus)?;
    let empty = status1::TX_EMPTY | status1::RX_EMPTY;
    if irq.status.status1 & empty != empty || fault(irq.status) {
        return Err(Error::RecoveryIncomplete);
    }
    Ok(irq)
}
