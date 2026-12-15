//! One-shot SOP BIST Carrier Mode (PD §§5.4.1, 9.2.26.4.1.1).

use super::{
    DriverTxError, Error, GatedBus, Platform, Sink, State, fault, interrupta, pending, status0,
};
use fusb302_driver::{Reset, control::Control1, register::status1};

// PD §§7.31.6.1–2, Table 7.9: start within 300 ms of GoodCRC (the
// platform must authorize a fresh request); tBISTContMode = 30/45/60 ms.
const ENTRY_MS: u64 = 300;
const NOMINAL_MS: u64 = 45;
const MAX_MS: u64 = 60;

impl<B: GatedBus, P: Platform> Sink<B, P> {
    pub(super) async fn carrier(&mut self) -> Result<(), DriverTxError> {
        let request = self
            .bist_request_ms
            .take()
            .ok_or(DriverTxError::Discarded)?;
        // Software observation is later than GoodCRC. Reject stale requests
        // here, but only the platform can bound the unobserved wire latency.
        let armed = self.platform.now_ms();
        if self.inbox[0].is_some()
            || self.transport.reset_pending
            || armed.saturating_sub(request) >= ENTRY_MS
            || !self.platform.arm_bist_cutoff()
        {
            return Err(DriverTxError::Discarded);
        }

        // No await before poisoning the session. Neither a dropped future nor
        // an uncertain I²C command may cancel the independent cutoff or retry.
        self.transport.state = State::Halted;
        let result = self.run_carrier(request, armed).await;
        self.stop();
        match result {
            Ok(()) => Ok(()),
            Err(Error::HardReset) => Err(DriverTxError::HardReset),
            // Driver's Discarded means *not sent*. The carrier may still be
            // running; leave recovery to the notified supervisor.
            Err(_) => pending().await,
        }
    }

    async fn run_carrier(&mut self, request: u64, armed: u64) -> Result<(), Error<B::Error>> {
        // DS Table 23: this adapter requires SOP only, so all four cable
        // filters stay off and RX_FLUSH is never asserted.
        let on = Control1 {
            bist_mode2: true,
            ..Control1::default()
        };
        let device = &mut self.transport.device;
        device.set_control1(on).await.map_err(Error::Bus)?;
        let snapshot = device.snapshot().await.map_err(Error::Bus)?;
        // DS Tables 23, 25: verify BIST_MODE2 and reject BIST_TMODE,
        // SEND_HARD_RESET or either automatic reset before TX_START.
        const SETTINGS: u8 = 0x73;
        const FORBIDDEN: u8 = 0x78;
        if snapshot.control[1] & SETTINGS != on.bits()
            || snapshot.control[3] & FORBIDDEN != 0
            || fault(snapshot.status)
        {
            return Err(Error::NotQuiescent);
        }
        let irq = self.transport.events(None).await?;
        // DS Tables 37–38: do not start over a queued packet or activity.
        const EMPTY: u8 = status1::TX_EMPTY | status1::RX_EMPTY;
        if self.transport.reset_pending
            || irq.status.status1 & EMPTY != EMPTY
            || irq.status.status0 & (status0::VBUSOK | status0::ACTIVITY) != status0::VBUSOK
        {
            return Err(Error::NotQuiescent);
        }
        let now = self.platform.now_ms();
        if now.saturating_sub(request) >= ENTRY_MS
            || now.saturating_sub(armed) >= MAX_MS - NOMINAL_MS
        {
            return Err(Error::Timeout);
        }
        // DS Tables 22–23: TX_START after BIST_MODE2, then clear and verify.
        let device = &mut self.transport.device;
        device.start_bist_carrier().await.map_err(Error::Bus)?;
        let started = self.platform.now_ms();
        while self.platform.now_ms().saturating_sub(started) < NOMINAL_MS
            && self.platform.now_ms().saturating_sub(armed) < MAX_MS
        {
            self.platform.wait().await;
        }
        device
            .set_control1(Control1::default())
            .await
            .map_err(Error::Bus)?;
        let stopped = device.snapshot().await.map_err(Error::Bus)?;
        if stopped.control[1] & SETTINGS != 0 || fault(stopped.status) {
            return Err(Error::RecoveryIncomplete);
        }
        // PE_SNK_Transition_to_default: local PD_RESET only (DS Table 28).
        // Preserve interrupt evidence; TX completion for BIST is unspecified.
        device.reset(Reset::PdLogic).await.map_err(Error::Bus)?;
        let irq = self.transport.read_irq().await?;
        if irq.a & interrupta::I_HARDSENT != 0 {
            return Err(Error::UnexpectedTx);
        }
        if self.platform.now_ms().saturating_sub(armed) >= MAX_MS {
            return Err(Error::Timeout);
        }
        self.platform.disarm_bist_cutoff();
        Ok(())
    }
}
