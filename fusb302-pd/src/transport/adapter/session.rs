//! Keep a destructive IRQ/FIFO read alive across policy timer races.
use super::{Error, GatedBus, Platform, Sink, fault};
use core::{future::Future, pin::Pin};
use embedded_hal_async::i2c::ErrorType;
use pd_phy::{Instant, Phy, Received, RxError, SinkPhy, Sop, TxError, TxMode};

type Completion<'a, B, P> = (
    &'a mut Sink<B, P>,
    Result<(), Error<<B as ErrorType>::Error>>,
);

pin_project_lite::pin_project! {
    /// A pinned borrow of a sink. Use `let mut phy = core::pin::pin!(sink.phy());`.
    /// Only the outstanding read borrows the sink when `idle` is empty.
    pub struct Session<'a, B, P, F> {
        idle: Option<&'a mut Sink<B, P>>,
        start: fn(&'a mut Sink<B, P>) -> F,
        #[pin]
        read: Option<F>,
    }
}

impl<B: GatedBus, P: Platform> Sink<B, P> {
    /// Borrow this sink for one policy run. Dropping the entire session
    /// during I/O, unlike cancelling an individual receive, requires recovery.
    /// Supply space for 30 bytes to receive. A smaller buffer that cannot
    /// hold the next frame leaves it queued until cancelled and retried.
    pub fn phy(&mut self) -> Session<'_, B, P, impl Future<Output = Completion<'_, B, P>>> {
        Session {
            idle: Some(self),
            start: |sink| async move {
                let result = sink.poll().await.map(|_| ());
                (sink, result)
            },
            read: None,
        }
    }
}

impl<'a, B: GatedBus, P: Platform, F: Future<Output = Completion<'a, B, P>>> Session<'a, B, P, F> {
    // Finish a cancelled receive before *any* other controller operation.
    // No idle IRQ/timer wait is ever stored in the session.
    async fn ready(self: Pin<&mut Self>) -> Result<&mut Sink<B, P>, Error<B::Error>> {
        let mut this = self.project();
        if let Some(read) = this.read.as_mut().as_pin_mut() {
            let (sink, result) = read.await;
            this.read.set(None);
            *this.idle = Some(sink);
            if matches!(result, Err(Error::HardReset)) {
                // Only receive/transmit can report a reset. In particular,
                // a permission check after a timer race must not swallow it.
                this.idle
                    .as_deref_mut()
                    .ok_or(Error::RecoveryIncomplete)?
                    .pending_reset = true;
            } else {
                result?;
            }
        }
        let sink = this.idle.as_deref_mut().ok_or(Error::RecoveryIncomplete)?;
        if sink.halted() && !sink.terminal && !sink.cable_active {
            match sink.recover_error(Error::Halted).await {
                Err(Error::HardReset) => sink.pending_reset = true,
                result => result?,
            }
        }
        sink.require_ready()?;
        Ok(sink)
    }

    async fn before_tx(self: Pin<&mut Self>) -> Result<&mut Sink<B, P>, TxError<Error<B::Error>>> {
        let sink = self.ready().await.map_err(tx_error)?;
        if core::mem::take(&mut sink.pending_reset) {
            return Err(TxError::HardReset);
        }
        Ok(sink)
    }
}

pub(super) fn tx_error<E>(error: Error<E>) -> TxError<Error<E>> {
    match error {
        Error::HardReset => TxError::HardReset,
        other => TxError::Phy(other),
    }
}

impl<'a, B: GatedBus, P: Platform, F: Future<Output = Completion<'a, B, P>>> Phy
    for Pin<&mut Session<'a, B, P, F>>
{
    type Error = Error<B::Error>;

    const VCONN_SWAP: bool = P::VCONN_SWAP;
    const SOP_DOUBLE_PRIME: bool = P::VCONN_SWAP;

    async fn set_vconn(&mut self, enabled: bool) -> Result<(), TxError<Self::Error>> {
        let sink = self.as_mut().before_tx().await?;
        if !P::VCONN_SWAP {
            return Err(TxError::Discarded);
        }
        sink.switch_vconn(enabled).await
    }

    async fn receive(&mut self, buf: &mut [u8]) -> Result<Received, RxError<Self::Error>> {
        loop {
            let resumed = self.read.is_some();
            let sink = self.as_mut().ready().await.map_err(RxError::Phy)?;
            if core::mem::take(&mut sink.pending_reset) {
                return Err(RxError::HardReset);
            }
            sink.bist_request = None;
            if let Some(message) = &sink.inbox[0] {
                let len = usize::from(message.len);
                let Some(out) = buf.get_mut(..len) else {
                    // RxError has no buffer-size variant. Never truncate an
                    // acknowledged frame or misreport a controller failure.
                    return core::future::pending().await;
                };
                out.copy_from_slice(&message.bytes[..len]);
                let acknowledged_at = message.acknowledged_at;
                let sop = message.sop;
                sink.bist_request = message.bist_request();
                let header = u16::from_le_bytes([out[0], out[1]]);
                sink.response_to = Some((sop, header, acknowledged_at));
                sink.inbox[0] = sink.inbox[1].take();
                return Ok(Received {
                    sop,
                    len,
                    acknowledged_at,
                });
            }
            if resumed {
                sink.platform.wait().await;
            }
            let mut this = self.as_mut().project();
            this.read.set(Some((this.start)(
                this.idle
                    .take()
                    .ok_or(RxError::Phy(Error::RecoveryIncomplete))?,
            )));
        }
    }

    async fn transmit(
        &mut self,
        sop: Sop,
        frame: &[u8],
        mode: TxMode,
    ) -> Result<Instant, TxError<Self::Error>> {
        let sink = self.as_mut().before_tx().await?;
        let address = match sop {
            Sop::Sop => crate::Sop::Partner,
            Sop::SopPrime => crate::Sop::Cable,
            Sop::SopDoublePrime => crate::Sop::CableDoublePrime,
        };
        sink.send(address, frame, mode).await
    }

    async fn transmit_hard_reset(&mut self) -> Result<(), TxError<Self::Error>> {
        self.as_mut().before_tx().await?.transmit_hard_reset().await
    }

    async fn transmit_bist_carrier(&mut self) -> Result<(), TxError<Self::Error>> {
        self.as_mut().before_tx().await?.carrier().await
    }
}

impl<'a, B: GatedBus, P: Platform, F: Future<Output = Completion<'a, B, P>>> SinkPhy
    for Pin<&mut Session<'a, B, P, F>>
{
    async fn sink_tx_ok(&mut self) -> Result<bool, Self::Error> {
        let sink = self.as_mut().ready().await?;
        if sink.pending_reset || sink.inbox[0].is_some() {
            return Ok(false);
        }
        let Some(status) = sink.status().await? else {
            return Ok(false);
        };
        Ok(sink.transport.sink_tx.qualify(
            status,
            sink.platform.vbus_present(status),
            sink.platform.now().as_millis(),
        ))
    }

    async fn wait_for_vbus(&mut self, present: bool) -> Result<(), Self::Error> {
        let sink = self.as_mut().ready().await?;
        sink.transport.sink_tx.forget();
        sink.bist_request = None;
        loop {
            if let Some(status) = sink.status().await?
                && sink.platform.vbus_matches(status, present)
            {
                return Ok(());
            }
            sink.platform.wait().await;
        }
    }
}

impl<B: GatedBus, P: Platform> Sink<B, P> {
    // Normal samples consume no IRQ or FIFO state. Recover only on fault.
    async fn status(&mut self) -> Result<Option<fusb302_driver::Status>, Error<B::Error>> {
        let status = self.transport.device.status().await.map_err(|error| {
            self.stop();
            Error::Bus(error)
        })?;
        if fault(status) {
            match self.recover_error(Error::Fault).await {
                Err(Error::HardReset) => self.pending_reset = true,
                result => result?,
            }
            return Ok(None);
        }
        Ok(Some(status))
    }
}
