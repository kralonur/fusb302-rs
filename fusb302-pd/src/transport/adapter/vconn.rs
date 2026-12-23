//! Optional pd-phy VCONN ownership. The platform, not the I²C task,
//! provides asynchronous protection and verifies rail voltage.
use super::{Error, GatedBus, Platform, Sink, Sop, State, TxError, fault, session};
use fusb302_driver::{
    cc::{Cc, OverCurrent, RouteError},
    control::Control1,
};

type Route = (Cc, OverCurrent);

pub(super) fn allowed<P: Platform>(platform: &P, route: Option<Route>, sop: Sop) -> bool {
    P::VCONN_SWAP
        && route.is_some()
        && route == platform.vconn_route()
        && platform.vconn_matches(true)
        && (sop == Sop::Cable || sop == Sop::CableDoublePrime && platform.second_plug())
}

impl<B: GatedBus, P: Platform> Sink<B, P> {
    pub(super) fn plug_ready(&self, sop: Sop) -> bool {
        allowed(&self.platform, self.vconn, sop)
    }

    pub(super) async fn filters(
        &mut self,
        enabled: bool,
        second: bool,
    ) -> Result<(), Error<B::Error>> {
        let settings = Control1 {
            sop_prime: enabled,
            sop_double_prime: second,
            ..Control1::default()
        };
        let device = &mut self.transport.device;
        device.set_control1(settings).await.map_err(Error::Bus)?;
        if !device
            .control1_matches(settings)
            .await
            .map_err(Error::Bus)?
        {
            return Err(Error::RecoveryIncomplete);
        }
        self.far_filter = second;
        Ok(())
    }

    // Bound rail waits separately from the board's bus and supervisor budget.
    async fn rail(&mut self, enabled: bool) -> Result<bool, Error<B::Error>> {
        let began = self.platform.now();
        loop {
            let irq = self.transport.events(None).await?;
            if enabled
                && (!self.platform.vbus_matches(irq.status, true)
                    || self.platform.vconn_route() != self.vconn)
            {
                return Ok(false);
            }
            if self.platform.vconn_matches(enabled) {
                return Ok(true);
            }
            if self
                .platform
                .now()
                .saturating_duration_since(began)
                .as_millis()
                >= 10
            {
                return Ok(false);
            }
            self.platform.wait().await;
        }
    }

    pub(super) async fn power_off(&mut self) -> Result<(), Error<B::Error>> {
        // Even a filter failure must not prevent the cutoff attempt.
        let filters = self.filters(false, false).await;
        self.transport
            .device
            .disable_vconn()
            .await
            .map_err(|e| match e {
                RouteError::Bus(source) => Error::Bus(source),
                _ => Error::RecoveryIncomplete,
            })?;
        filters?;
        if !self.rail(false).await? {
            return Err(Error::RecoveryIncomplete);
        }
        self.vconn = None;
        self.cable = super::cable::Discovery::New;
        Ok(())
    }

    async fn power_on(&mut self) -> Result<bool, Error<B::Error>> {
        let Some((cc, trip)) = self.platform.vconn_route() else {
            return Ok(false);
        };
        if self.vconn.is_some() {
            return Ok(self.plug_ready(Sop::Cable));
        }
        let cfg = self.transport.device.snapshot().await.map_err(Error::Bus)?;
        let [sw0, sw1] = cfg.switches;
        let [c0, c1, c2, c3] = cfg.control;
        // DS Tables 18–25: attached Rd, matching sink/UFP AUTO_CRC on
        // that pin, no toggle, debug filters, source or BIST bits.
        if sw0 & !3 != cc.measurement_bit()
            || sw0 & cc as u8 == 0
            || sw1 & 0x97 != 4 | cc as u8
            || c0 & 3 != 0
            || c1 != 0
            || c2 & 1 != 0
            || c3 & 0x78 != 0
            || cfg.power & 7 != 7
            || fault(cfg.status)
            || !self.platform.vbus_matches(cfg.status, true)
            || self.platform.vconn_route() != Some((cc, trip))
        {
            return Ok(false);
        }
        let irq = self.transport.events(None).await?;
        if !self.platform.vbus_matches(irq.status, true)
            || self.platform.vconn_route() != Some((cc, trip))
        {
            return Ok(false);
        }
        // Mark a possibly-powered route before the first destructive await.
        self.vconn = Some((cc, trip));
        match self.transport.device.enable_vconn(cc, trip).await {
            Ok(()) => {}
            Err(RouteError::Bus(e)) => return Err(Error::Bus(e)),
            Err(_) => return Ok(false),
        }
        if !self.rail(true).await? {
            return Ok(false);
        }
        // Do not auto-acknowledge the far plug until its existence is confirmed.
        self.filters(true, false).await?;
        Ok(self.plug_ready(Sop::Cable))
    }

    // A local framing error does not end the contract or VCONN tenure.
    // Require the same isolated route, filters and live rail on both sides
    // of PD_RESET. A real Hard Reset discovered here still takes precedence.
    pub(super) async fn recover_powered(&mut self, cc: Cc) -> Result<(), Error<B::Error>> {
        if !self.plug_ready(Sop::Cable) {
            self.stop();
            return Err(Error::RecoveryIncomplete);
        }
        match self
            .transport
            .recover_route(Some((cc, self.far_filter)), |status| {
                allowed(&self.platform, self.vconn, Sop::Cable)
                    && self.platform.vbus_matches(status, true)
            })
            .await
        {
            Ok(()) => Ok(()),
            Err(Error::HardReset) => {
                self.restart().await?;
                Err(Error::HardReset)
            }
            Err(error) => {
                // The contracted rail or controller route can no longer be
                // verified. Independent supervision must cut power.
                self.stop();
                Err(error)
            }
        }
    }

    pub(super) async fn switch_vconn(&mut self, on: bool) -> Result<(), TxError<Error<B::Error>>> {
        self.bist_request = None;
        // VCONN handoff has its own PS_RDY timer, not tReceiverResponse.
        self.response_to = None;
        self.transport.sink_tx.forget();
        self.transport.state = State::Halted;
        let result = async {
            if on && self.power_on().await? {
                return Ok(true);
            }
            if !on || self.vconn.is_some() {
                self.power_off().await?;
            }
            Ok(!on)
        }
        .await;
        match result {
            Ok(accepted) => {
                self.transport.state = State::Ready;
                if accepted {
                    Ok(())
                } else {
                    Err(TxError::Discarded)
                }
            }
            Err(error) => {
                // A failed handoff is reported to the engine; unlike a
                // packet error it must not leave a partially powered route.
                if matches!(error, Error::Bus(_) | Error::HardReset) {
                    self.recover_error(error).await.map_err(session::tx_error)?;
                } else {
                    self.restart().await.map_err(session::tx_error)?;
                }
                Err(TxError::Discarded)
            }
        }
    }
}
