//! Link-only Cortex-M probe, not firmware. See tools/footprint.sh.
//! Keep the bus, clock and suspension points opaque to the optimizer.
#![no_std]
#![no_main]
use core::{
    convert::Infallible,
    future::poll_fn,
    hint::black_box,
    mem::size_of_val,
    pin::pin,
    task::{Context, Poll, Waker},
};
use embedded_hal_async::i2c::{ErrorType, I2c, Operation};
use fusb302_driver::{Address, Fusb302, Status, tx::GatedBus};
use fusb302_pd::transport::{Platform, Sink};
use pd_phy::{Instant, Phy, Sop, TxMode};

struct Bus;
impl ErrorType for Bus {
    type Error = Infallible;
}
async fn wait() {
    poll_fn(|_| {
        if black_box(true) {
            Poll::Ready(())
        } else {
            Poll::Pending
        }
    })
    .await
}
impl I2c for Bus {
    async fn transaction(&mut self, addr: u8, ops: &mut [Operation<'_>]) -> Result<(), Infallible> {
        black_box((addr, ops));
        wait().await;
        Ok(())
    }
}
impl GatedBus for Bus {
    async fn gated_write(
        &mut self,
        addr: u8,
        reg: u8,
        allow: impl FnOnce(Status) -> bool,
        bytes: &[u8],
    ) -> Result<bool, Infallible> {
        let mut s = [0; 2];
        self.write_read(addr, &[reg], &mut s).await?;
        let send = allow(Status {
            status0: s[0],
            status1: s[1],
        });
        if send {
            self.write(addr, bytes).await?;
        }
        Ok(send)
    }
}
struct Host;
impl Platform for Host {
    fn now(&self) -> Instant {
        Instant::from_ticks(black_box(0))
    }
    async fn wait(&mut self) {
        wait().await
    }
    fn vbus_matches(&self, _: Status, _: bool) -> bool {
        unreachable!()
    }
    fn on_halt(&mut self) {
        black_box(());
    }
}
fn sink() -> Sink<Bus, Host> {
    Sink::new(Fusb302::new(Bus, Address::B10), Host)
}
async fn exchange() {
    let mut sink = sink();
    let mut port = pin!(sink.phy());
    let mut buf = [0; 30];
    let msg = black_box([0x87, 0]);
    if port
        .transmit(Sop::Sop, &msg, TxMode::StartAms)
        .await
        .is_ok()
    {
        let result = port.receive(&mut buf).await;
        black_box((result.is_ok(), buf));
    }
}
// Read these constants from LLVM IR, before the linker removes this function.
#[unsafe(no_mangle)]
pub fn sizes() -> [usize; 4] {
    let mut sink = sink();
    let mut port = pin!(sink.phy());
    let tx = size_of_val(&port.transmit(Sop::Sop, &[0x87, 0], TxMode::StartAms));
    let rx = size_of_val(&port.receive(&mut [0; 30]));
    [
        size_of_val(&*port) + size_of::<Sink<Bus, Host>>(),
        tx,
        rx,
        size_of_val(&exchange()),
    ]
}
#[unsafe(no_mangle)]
pub extern "C" fn main() -> ! {
    let mut task = pin!(exchange());
    let mut cx = Context::from_waker(Waker::noop());
    while task.as_mut().poll(&mut cx).is_pending() {}
    loop {
        core::hint::spin_loop();
    }
}
#[panic_handler]
fn panic(_: &core::panic::PanicInfo) -> ! {
    loop {
        core::hint::spin_loop();
    }
}
