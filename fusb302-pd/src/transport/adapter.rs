//! Sink adapter for the maintained usbpd-traits fork.

mod bist;
mod cable;
mod identity;

pub use cable::CableStart;

use super::{Error, Start, State, Transport, Tx, fault};
use crate::{
    Frame, HEADER_BYTES, MAX_FRAME_BYTES, MAX_OBJECTS, OBJECT_BYTES, Sop, arbitration::Access,
};
use core::future::{Future, pending};
use fusb302_driver::{
    Fusb302,
    register::{interrupta, status0},
    tx::{self, GatedBus},
};
use usbpd_traits::{Driver, DriverRxError, DriverTxError};

/// Application context missing from the byte-oriented [Driver] interface.
pub trait Platform {
    /// Monotonic milliseconds, including time spent in I²C calls.
    fn now_ms(&self) -> u64;

    /// Yield until a controller event or a short timer, whichever comes first.
    /// Must wake without an IRQ too (e.g. after 1 ms for the 5 ms reset timer).
    fn wait(&mut self) -> impl Future<Output = ()>;

    /// Classify an authorized SOP message using the *current* contract and
    /// AMS, not just its type. A Request can answer Source_Capabilities or
    /// start a new exchange (PD §§7.2–7.3).
    fn access(&self, message: &[u8]) -> Access;

    /// Authorize one SOP′ query only while Ready as the DFP and VCONN
    /// Source under an explicit PD3 fixed 5 V contract. Check measured
    /// vSafe5V, stable VCONN and cable state (PD §§6.1.3, 7.13, 8.6.1.2.1).
    /// Must remain valid throughout the handoff; monitored on each poll.
    fn cable_ready(&self) -> Option<CableStart> {
        None
    }

    /// Confirm Ready, fixed PDO 1 and measured vSafe5V, and arm an
    /// independent carrier cutoff that survives cancellation or I²C
    /// failure. Only grant if entry within 300 ms of the request GoodCRC
    /// and a 30–60 ms carrier are guaranteed (PD §7.31.6, Table 7.9).
    fn arm_bist_cutoff(&mut self) -> bool {
        false
    }

    /// Release the independent cutoff after verified carrier shutdown.
    fn disarm_bist_cutoff(&mut self) {}

    /// Notify the supervisor to stop this session and reclaim the controller.
    /// Must be idempotent. Also called on reuse after cancelled in-flight I/O.
    fn on_halt(&mut self);
}

// PD Table 6.2: Driver sees header and data, never the FIFO token or CRC.
struct Message {
    bytes: [u8; HEADER_BYTES + MAX_OBJECTS * OBJECT_BYTES],
    len: usize,
    observed_ms: u64,
}

impl Message {
    fn carrier_request(&self) -> bool {
        // PD Tables 6.2, 6.5, 6.23: non-extended BIST, one object.
        // Only the BDO's high nibble is significant (0101 = carrier).
        let header = u16::from_le_bytes([self.bytes[0], self.bytes[1]]);
        header & 0xf01f == 0x1003 && self.bytes[5] >> 4 == 0b0101
    }

    fn from_frame(frame: Frame<'_>, observed_ms: u64) -> Self {
        let mut message = Self {
            bytes: [0; HEADER_BYTES + MAX_OBJECTS * OBJECT_BYTES],
            len: HEADER_BYTES + frame.data().len(),
            observed_ms,
        };
        message.bytes[..HEADER_BYTES].copy_from_slice(&frame.header().to_le_bytes());
        message.bytes[HEADER_BYTES..message.len].copy_from_slice(frame.data());
        message
    }
}

/// One attached sink session. Hardware handles GoodCRC and retry; the
/// protocol layer owns SOP MessageIDs. Cable discovery and BIST need opt-in.
///
/// Receive cancellation during an idle [Platform::wait] is safe. Cancellation
/// during controller I/O or a submitted TX ends the session. Supervise the
/// policy engine externally: the trait has no permanent-failure result.
pub struct Sink<B, P> {
    transport: Transport<B>,
    platform: P,
    // Two crossing SOP messages, matching the firmware's bounded queue.
    // Never overwrite an unconsumed frame.
    inbox: [Option<Message>; 2],
    ack_ms: Option<u64>,
    bist_request_ms: Option<u64>,
    cable_active: bool,
    cable_sent: bool,
}

impl<B, P: Platform> Sink<B, P> {
    /// Same prerequisites as [Transport::new]. Configure SOP only, sink
    /// AUTO_CRC (DS Table 19), and a matching active CC/TX pin. The owner
    /// must authorize any on-wire Hard Reset requested by the policy engine.
    pub fn new(device: Fusb302<B>, platform: P) -> Self {
        Self {
            transport: Transport::new(device),
            platform,
            inbox: [None, None],
            ack_ms: None,
            bist_request_ms: None,
            cable_active: false,
            cable_sent: false,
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
        self.transport.state = State::Halted;
        self.platform.on_halt();
    }

    async fn require_ready(&mut self) {
        if self.halted() {
            // The fork loops on Discarded in receive_frame and hard_reset.
            // Never spin in that loop or repeat an uncertain operation.
            self.stop();
            pending::<()>().await;
        }
    }

    fn enqueue(&mut self, frame: Frame<'_>) -> Result<(), DriverRxError> {
        // The trait cannot represent SOP′/SOP″. Never merge address spaces.
        if frame.sop() != Sop::Partner || self.inbox[1].is_some() {
            self.stop();
            return Err(DriverRxError::Discarded);
        }
        let slot = usize::from(self.inbox[0].is_some());
        self.inbox[slot] = Some(Message::from_frame(frame, self.platform.now_ms()));
        Ok(())
    }
}

impl<B: GatedBus, P: Platform> Sink<B, P> {
    async fn poll(&mut self) -> Result<Tx, DriverRxError> {
        let mut buffer = [0; MAX_FRAME_BYTES];
        let report = self
            .transport
            .poll(&mut buffer, || self.platform.now_ms())
            .await
            .map_err(|error| {
                self.stop();
                match error {
                    Error::HardReset => DriverRxError::HardReset,
                    _ => DriverRxError::Discarded,
                }
            })?;
        if let Some(frame) = report.received {
            self.enqueue(frame)?;
        }
        Ok(report.tx)
    }

    fn tx_error(&mut self, error: Error<B::Error>) -> DriverTxError {
        self.stop();
        match error {
            Error::HardReset => DriverTxError::HardReset,
            _ => DriverTxError::Discarded,
        }
    }
}

impl<B: GatedBus, P: Platform> Driver for Sink<B, P> {
    const HAS_AUTO_GOOD_CRC: bool = true;
    const HAS_AUTO_RETRY: bool = true;

    fn sender_response_elapsed_ms(&self) -> u64 {
        self.ack_ms
            .map_or(0, |at| self.platform.now_ms().saturating_sub(at))
    }

    async fn wait_for_vbus(&mut self) {
        self.bist_request_ms = None;
        self.require_ready().await;
        loop {
            // Non-destructive level check only; VBUSOK is not vSafe5V
            // (DS Tables 10, 37, 39). Do not clear a pending Source_Capabilities.
            self.transport.state = State::Halted;
            match self.transport.device.status().await {
                Ok(status) if !fault(status) => {
                    self.transport.state = State::Ready;
                    if status.status0 & status0::VBUSOK != 0 {
                        return;
                    }
                }
                _ => {
                    self.stop();
                    pending::<()>().await;
                }
            }
            self.platform.wait().await;
        }
    }

    async fn receive(&mut self, buffer: &mut [u8]) -> Result<usize, DriverRxError> {
        self.bist_request_ms = None;
        self.require_ready().await;
        loop {
            if let Some(message) = self.inbox[0].take() {
                self.inbox[0] = self.inbox[1].take();
                // Discard a packet that cannot fit. Retaining it would make
                // the fork retry forever with the same undersized buffer.
                let out = buffer
                    .get_mut(..message.len)
                    .ok_or(DriverRxError::Discarded)?;
                out.copy_from_slice(&message.bytes[..message.len]);
                self.bist_request_ms = message.carrier_request().then_some(message.observed_ms);
                return Ok(out.len());
            }
            self.poll().await?;
            if self.inbox[0].is_none() {
                self.platform.wait().await;
            }
        }
    }

    async fn transmit(&mut self, data: &[u8]) -> Result<(), DriverTxError> {
        self.bist_request_ms = None;
        self.require_ready().await;
        let access = self.platform.access(data);
        let deferred = match access {
            Access::ResponseOrContinuation => DriverTxError::Discarded,
            _ => DriverTxError::Deferred,
        };
        if self.inbox[0].is_some() {
            return Err(deferred);
        }
        match self
            .transport
            .start(tx::Sop::Partner, data, access, || self.platform.now_ms())
            .await
        {
            Ok(Start::Submitted) => {}
            Ok(Start::Deferred) => return Err(deferred),
            Err(error) => return Err(self.tx_error(error)),
        }
        loop {
            match self.poll().await {
                Ok(Tx::Acknowledged { at_ms }) => {
                    self.ack_ms = Some(at_ms);
                    return Ok(());
                }
                Ok(Tx::Waiting) => self.platform.wait().await,
                Ok(Tx::NotAcknowledged) => return Err(DriverTxError::NotAcknowledged),
                Err(DriverRxError::HardReset) => return Err(DriverTxError::HardReset),
                // A Soft_Reset is queued for receive. Unlike Deferred, our
                // interrupted packet may already have been on the wire.
                Ok(Tx::Interrupted | Tx::Idle) | Err(DriverRxError::Discarded) => {
                    return Err(DriverTxError::Discarded);
                }
            }
        }
    }

    async fn discover_cable(
        &mut self,
        next_tx_id: u8,
        last_rx_id: Option<u8>,
    ) -> Result<usbpd_traits::CableReport, DriverRxError> {
        self.bist_request_ms = None;
        self.require_ready().await;
        self.discover(next_tx_id, last_rx_id).await
    }

    async fn transmit_bist_carrier(&mut self) -> Result<(), DriverTxError> {
        self.require_ready().await;
        self.carrier().await
    }

    async fn transmit_hard_reset(&mut self) -> Result<(), DriverTxError> {
        // PD §7.31.10.1, Table 7.9; DS Table 12. Expiry counts as sent
        // to the policy engine, not proof of signaling or a VBUS transition.
        const COMPLETE_MS: u64 = 5;
        self.require_ready().await;
        self.transport.state = State::Halted;
        // Reject stale I_HARDSENT before issuing the self-clearing command
        // (DS Tables 25, 35). No SinkTxOK gate for a Hard Reset.
        let _ = self
            .transport
            .events(None)
            .await
            .map_err(|e| self.tx_error(e))?;
        self.transport
            .device
            .send_hard_reset()
            .await
            .map_err(|e| self.tx_error(Error::Bus(e)))?;
        let began = self.platform.now_ms();
        loop {
            let irq = self
                .transport
                .read_irq()
                .await
                .map_err(|e| self.tx_error(e))?;
            if irq.a & interrupta::I_HARDSENT != 0
                || self.platform.now_ms().saturating_sub(began) >= COMPLETE_MS
            {
                self.stop();
                return Ok(());
            }
            self.platform.wait().await;
        }
    }
}
