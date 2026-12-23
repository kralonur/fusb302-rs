//! One-shot SOP BIST Carrier and Test Data modes (PD §§9.2.28.1–2).

use super::{
    BistRequest, Error, GatedBus, Platform, Sink, State, TxError, fault, interrupta, status0,
};
use fusb302_driver::{
    control::Control1,
    register::{interrupt, status1},
};

// PD §§7.31.6.1–2, Table 7.10: start within 300 ms of GoodCRC (the
// platform must authorize a fresh request); tBISTContMode = 30/45/60 ms.
const ENTRY_MS: u64 = 300;
const NOMINAL_MS: u64 = 45;
const MAX_MS: u64 = 60;

impl<B: GatedBus, P: Platform> Sink<B, P> {
    pub(super) async fn carrier(&mut self) -> Result<(), TxError<Error<B::Error>>> {
        let Some(BistRequest::Carrier(request)) = self.bist_request.take() else {
            return Err(TxError::Discarded);
        };
        // Software observation is later than GoodCRC. Reject stale requests
        // here, but only the platform can bound the unobserved wire latency.
        let armed = self.platform.now().as_millis();
        if self.vconn.is_some()
            || self.inbox[0].is_some()
            || self.transport.reset_pending
            || armed.saturating_sub(request) >= ENTRY_MS
            || !self.platform.arm_bist_cutoff()
        {
            return Err(TxError::Discarded);
        }

        // No await before poisoning the session. Neither a dropped future nor
        // an uncertain I²C command may cancel the independent cutoff or retry.
        self.transport.state = State::Halted;
        let guard = BistGuard(self);
        let result = match guard.0.run_carrier(request, armed).await {
            Ok(()) => Ok(()),
            Err(Error::Bus(e)) => return Err(TxError::Phy(Error::Bus(e))),
            Err(Error::HardReset) => Err(TxError::HardReset),
            // Entry was refused before TX_START. Do not report a harmless
            // discard until BIST is off and the controller is verified.
            Err(_) => Err(TxError::Discarded),
        };
        let reset = guard.0.stop_carrier(armed).await.map_err(TxError::Phy)?;
        guard.0.platform.disarm_bist_cutoff();
        if reset {
            Err(TxError::HardReset)
        } else {
            result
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
        let now = self.platform.now().as_millis();
        if now.saturating_sub(request) >= ENTRY_MS
            || now.saturating_sub(armed) >= MAX_MS - NOMINAL_MS
        {
            return Err(Error::Timeout);
        }
        // DS Tables 22–23: TX_START after BIST_MODE2, then clear and verify.
        let device = &mut self.transport.device;
        if !device.start_bist_carrier().await.map_err(Error::Bus)? {
            return Err(Error::NotQuiescent);
        }
        let started = self.platform.now().as_millis();
        while self.platform.now().as_millis().saturating_sub(started) < NOMINAL_MS
            && self.platform.now().as_millis().saturating_sub(armed) < MAX_MS
        {
            self.platform.wait().await;
        }
        Ok(())
    }

    // Even an interrupt before TX_START can leave BIST_MODE2 set.
    async fn stop_carrier(&mut self, armed: u64) -> Result<bool, Error<B::Error>> {
        let device = &mut self.transport.device;
        device
            .set_control1(Control1::default())
            .await
            .map_err(Error::Bus)?;
        let stopped = device.snapshot().await.map_err(Error::Bus)?;
        if stopped.control[1] & 0x73 != 0 || fault(stopped.status) {
            return Err(Error::RecoveryIncomplete);
        }
        // PE_SNK_Transition_to_default: local PD_RESET only (DS Table 28).
        // Preserve interrupt evidence; TX completion for BIST is unspecified.
        if self.platform.now().as_millis().saturating_sub(armed) >= MAX_MS {
            return Err(Error::Timeout);
        }
        let reset = match self.transport.read_irq().await {
            Err(Error::HardReset) => true,
            Err(Error::Bus(e)) => return Err(Error::Bus(e)),
            Ok(irq) if irq.a & interrupta::I_HARDSENT != 0 => return Err(Error::UnexpectedTx),
            _ => false,
        };
        match self.restart().await {
            Ok(()) => Ok(reset),
            Err(Error::HardReset) => Ok(true),
            Err(error) => Err(error),
        }
    }

    /// Opt in immediately after `Phy::receive` delivers a policy-approved
    /// Test Data BDO. Not invoked by the trait. Returns `Ok` only after tester
    /// Hard Reset and verified shutdown; transition the sink to default then.
    /// No carrier timer applies (PD §§6.4.3.1, 7.31.6, 9.2.28.2.1).
    ///
    /// A refusal before arming performs no I/O. After a tester reset, verify
    /// shutdown and restart the attached controller. On uncertain shutdown or
    /// cancellation the independent supervisor stays armed: quiesce and verify
    /// BIST_TMODE before reuse. Inspect `take_flags` even on failed cleanup.
    pub async fn bist_test_data(&mut self) -> Result<(), Error<B::Error>> {
        if self.halted() {
            return Err(Error::Halted);
        }
        let Some(BistRequest::TestData(observed)) = self.bist_request.take() else {
            return Err(Error::NotQuiescent);
        };
        if self.vconn.is_some()
            || self.inbox[0].is_some()
            || self.transport.reset_pending
            || !self.platform.arm_bist_test_data(observed)
        {
            return Err(Error::NotQuiescent);
        }
        self.transport.state = State::Halted;
        let guard = BistGuard(self);
        let result = match guard.0.run_test_data().await {
            // Preempted before BIST_TMODE was set, or shut down and verified.
            result @ (Ok(()) | Err(Error::HardReset)) => result,
            Err(e) => return Err(e),
        };
        match guard.0.restart().await {
            Ok(()) | Err(Error::HardReset) => guard.0.platform.disarm_bist_test_data(),
            Err(e) => return Err(e),
        }
        result
    }

    async fn run_test_data(&mut self) -> Result<(), Error<B::Error>> {
        let transport = &mut self.transport;
        let snapshot = transport.device.snapshot().await.map_err(Error::Bus)?;
        let [cc, tx] = snapshot.switches;
        let [c0, c1, c2, c3] = snapshot.control;
        // DS Tables 18–19, 22–25, 27: powered sink, active Rd, matched
        // CC/TX, no VCONN, Rev 2.0 AUTO_CRC (either data role), SOP only,
        // no toggle, automatic TX/reset or prior BIST.
        if !matches!((cc, tx & 0xe7), (5 | 7, 0x25) | (10 | 11, 0x26))
            || snapshot.power & 15 != 15
            || c0 & 3 != 0
            || c1 & 0x73 != 0
            || c2 & 1 != 0
            || c3 & 0x78 != 0
            || fault(snapshot.status)
            || snapshot.status.status0 & status0::VBUSOK == 0
        {
            return Err(Error::NotQuiescent);
        }
        let irq = transport.events(None).await?;
        const EMPTY: u8 = status1::TX_EMPTY | status1::RX_EMPTY;
        if transport.reset_pending
            || irq.status.status1 & EMPTY != EMPTY
            || irq.status.status0 & (status0::VBUSOK | status0::ACTIVITY) != status0::VBUSOK
            || irq.main & interrupt::I_VBUSOK != 0
            || !self.platform.bist_test_data_valid()
        {
            return Err(Error::NotQuiescent);
        }
        if !transport
            .device
            .set_bist_test_data(true)
            .await
            .map_err(Error::Bus)?
        {
            return Err(Error::RetryConfiguration);
        }
        // DS p. 12, Tables 25, 35–39: hardware returns GoodCRC and discards
        // traffic. Even Soft_Reset is not a policy event here. Do not read
        // FIFOs, send packets or impose a software test duration.
        let result = loop {
            let irq = match transport.events(None).await {
                Err(Error::HardReset) => break Ok(()),
                other => other?,
            };
            if irq.status.status0 & status0::VBUSOK == 0
                || irq.main & interrupt::I_VBUSOK != 0
                || !self.platform.bist_test_data_valid()
            {
                // VBUSOK is not a detach threshold. Abort on uncertainty;
                // Type-C policy handles detach and Hard Reset exceptions.
                break Err(Error::NotQuiescent);
            }
            self.platform.wait().await;
        };
        if !transport
            .device
            .set_bist_test_data(false)
            .await
            .map_err(Error::Bus)?
        {
            return Err(Error::RecoveryIncomplete);
        }
        result
    }
}

// Also notify on future cancellation, without attempting async I/O in Drop.
struct BistGuard<'a, B, P: Platform>(&'a mut Sink<B, P>);

impl<B, P: Platform> Drop for BistGuard<'_, B, P> {
    fn drop(&mut self) {
        // Only a complete, verified restart can put the transport back in Ready.
        if !self.0.terminal && !matches!(self.0.transport.state, State::Ready) {
            self.0.stop();
        }
    }
}
