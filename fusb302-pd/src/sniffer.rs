//! Passive capture on an already configured, dedicated FUSB302B tap.
//!
//! The caller must ensure board-level isolation, a settled manual CC route,
//! no outstanding commands, a known FIFO boundary and exclusive controller
//! access. Select SOP* filters for the desired traffic (DS Tables 23, 42).
//! The first poll verifies passive setup. Call [Sniffer::check] periodically
//! to catch later changes. No register writes, acknowledgements or automatic
//! recovery: a failed check cannot make an active port passive.

use embedded_hal_async::i2c::I2c;
use fusb302_driver::{
    Fusb302, Power, Status,
    cc::{Measurement, RouteError},
    register::{interrupt, interrupta, interruptb, status0, status1},
};

use crate::{Frame, MAX_FRAME_BYTES, ReadError, read_nonempty};

#[derive(Debug, thiserror::Error)]
pub enum Error<E> {
    #[error("controller is not configured for passive capture")]
    Configuration,
    #[error("unexpected transmit or autonomous toggle evidence")]
    Active,
    #[error("controller fault or full FIFO")]
    Fault,
    #[error("hard reset interrupted capture")]
    HardReset,
    #[error(transparent)]
    Read(#[from] ReadError<E>),
    #[error("capture halted; re-establish configuration and FIFO alignment")]
    Halted,
}

/// One observation. Interrupts are coalesced, not associated with a specific frame.
#[derive(Debug)]
#[must_use]
pub struct Report<'a> {
    /// Includes GoodCRC, duplicates and Soft_Reset, without protocol handling.
    pub received: Option<Frame<'a>>,
    /// RX was nonempty before any FIFO read. Poll again, even without an IRQ.
    pub rx_pending: bool,
}

enum State {
    Unchecked,
    Ready,
    Draining,
    Halted,
}

/// Exclusive, receive-only controller owner.
pub struct Sniffer<B> {
    device: Fusb302<B>,
    state: State,
    flags: [u8; 3],
}

impl<B> Sniffer<B> {
    /// Take ownership without I/O. The first poll checks the setup before
    /// consuming any interrupts or FIFO bytes.
    pub fn new(device: Fusb302<B>) -> Self {
        Self {
            device,
            state: State::Unchecked,
            flags: [0; 3],
        }
    }

    /// End capture without flushing or reconfiguring the controller.
    pub fn into_device(self) -> Fusb302<B> {
        self.device
    }

    pub fn halted(&self) -> bool {
        matches!(self.state, State::Halted)
    }

    /// Take OR-latched INTERRUPTA, INTERRUPTB and INTERRUPT (DS Tables 35–39),
    /// including on subsequent failure. Partial read-clear transfers may lose bits.
    pub fn take_flags(&mut self) -> [u8; 3] {
        core::mem::take(&mut self.flags)
    }
}

fn check_status<E>(status: Status) -> Result<(), Error<E>> {
    if status.status0 & status0::ALERT != 0
        || status.status1 & (status1::OCP | status1::OVRTEMP | status1::TX_FULL | status1::RX_FULL)
            != 0
    {
        return Err(Error::Fault);
    }
    if status.status1 & status1::TX_EMPTY == 0 {
        return Err(Error::Active);
    }
    Ok(())
}

impl<B: I2c> Sniffer<B> {
    /// Recheck passive operation without reading events or changing the
    /// drain position. This is not a guarantee against later external reset.
    pub async fn check(&mut self) -> Result<(), Error<B::Error>> {
        let previous = core::mem::replace(&mut self.state, State::Halted);
        if matches!(previous, State::Halted) {
            return Err(Error::Halted);
        }
        self.check_setup().await?;
        self.state = match previous {
            State::Draining => State::Draining,
            _ => State::Ready,
        };
        Ok(())
    }

    async fn check_setup(&mut self) -> Result<(), Error<B::Error>> {
        let snapshot = self.device.snapshot().await.map_err(ReadError::Bus)?;
        let [sw0, sw1] = snapshot.switches;
        let [c0, c1, c2, c3] = snapshot.control;
        // DS Tables 18–19: exactly one MEAS_CC, no Rp/Rd, VCONN, TXCC or AUTO_CRC.
        // Tables 22–25: no TX_START/AUTO_PRE, BIST, toggle, automatic retries
        // or resets. N_RETRIES alone is inert.
        const CC1: u8 = 1 << 2;
        const CC2: u8 = 1 << 3;
        const TX_OR_AUTO_CRC: u8 = 0x07;
        const TX_START_OR_AUTO_PRE: u8 = 0x03;
        const BIST_MODE2: u8 = 1 << 4;
        const TOGGLE: u8 = 1;
        const RESET_BIST_OR_RETRY: u8 = 0x79;
        // DS p. 11 and Table 27: receiver activity starts the oscillator;
        // PWR[3] need not force it on. Keep measurement and references on.
        let power = Power::Measure as u8;
        if !matches!(sw0, CC1 | CC2)
            || sw1 & TX_OR_AUTO_CRC != 0
            || c0 & TX_START_OR_AUTO_PRE != 0
            || c1 & BIST_MODE2 != 0
            || c2 & TOGGLE != 0
            || c3 & RESET_BIST_OR_RETRY != 0
            || snapshot.power & power != power
        {
            return Err(Error::Configuration);
        }
        check_status(snapshot.status)?;
        // MEAS_VBUS is outside Snapshot (DS Table 20). Activity is fine:
        // we need the routing readback, not a valid comparator sample.
        match self.device.measurement().await {
            Ok(Measurement::Cc { .. } | Measurement::Activity(_)) => Ok(()),
            Err(RouteError::Bus(e)) => Err(ReadError::Bus(e).into()),
            _ => Err(Error::Configuration),
        }
    }

    /// Read events and at most one CRC-checked packet. Poll periodically and
    /// until idle after an interrupt. Errors or dropping a started poll halt
    /// capture; recover the device explicitly before starting a new session.
    pub async fn poll<'a>(
        &mut self,
        buffer: &'a mut [u8; MAX_FRAME_BYTES],
    ) -> Result<Report<'a>, Error<B::Error>> {
        if matches!(self.state, State::Unchecked) {
            self.check().await?;
        }
        if self.halted() {
            return Err(Error::Halted);
        }
        let draining = matches!(self.state, State::Draining);
        self.state = State::Halted;
        let irq = self
            .device
            .take_interrupts()
            .await
            .map_err(ReadError::Bus)?;
        self.flags[0] |= irq.a;
        self.flags[1] |= irq.b;
        self.flags[2] |= irq.main;
        check_status(irq.status)?;
        if irq.a & interrupta::I_OCP_TEMP != 0 || irq.main & interrupt::I_ALERT != 0 {
            return Err(Error::Fault);
        }
        if irq.a
            & (interrupta::I_TXSENT
                | interrupta::I_HARDSENT
                | interrupta::I_RETRYFAIL
                | interrupta::I_SOFTFAIL
                | interrupta::I_TOGDONE)
            != 0
            || irq.b & interruptb::I_GCRCSENT != 0
            || irq.main & interrupt::I_COLLISION != 0
        {
            return Err(Error::Active);
        }
        if irq.a & interrupta::I_HARDRST != 0 {
            return Err(Error::HardReset);
        }

        // DS Tables 37–40: I_CRC_CHK means checked, not valid. STATUS in
        // the IRQ burst precedes that latch. Re-sample, defer during BMC
        // activity and keep draining coalesced packets until observed empty.
        let drain = draining || irq.main & interrupt::I_CRC_CHK != 0;
        let status = if drain {
            let status = self.device.status().await.map_err(ReadError::Bus)?;
            check_status(status)?;
            status
        } else {
            irq.status
        };
        let rx_pending = status.status1 & status1::RX_EMPTY == 0;
        let received = if drain && rx_pending && status.status0 & status0::ACTIVITY == 0 {
            Some(read_nonempty(&mut self.device, buffer).await?)
        } else {
            None
        };
        self.state = if drain && rx_pending {
            State::Draining
        } else {
            State::Ready
        };
        Ok(Report {
            received,
            rx_pending,
        })
    }
}
