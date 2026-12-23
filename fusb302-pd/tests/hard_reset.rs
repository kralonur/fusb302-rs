//! Exercise hard reset recovery without replacing the PHY or restarting pd_sink::run.
use core::{
    cell::RefCell,
    convert::Infallible,
    pin::pin,
    task::{Context, Poll, Waker},
};
use critical_section as _;
use embassy_time::{Duration, Instant, MockDriver, Timer};
use embedded_hal_async::i2c::{ErrorType, I2c, Operation};
use fusb302_driver::{Address, Fusb302, Status, tx::GatedBus};
use fusb302_pd::transport::{Platform, Sink};
use pd_message::{
    pdo::{SinkFixed, SinkPdo},
    status::SinkCapsExtended,
    units::{Milliamps, Millivolts},
};
use pd_sink::{Capabilities, Config, Event, Policy, Request};
use std::sync::Mutex;

// SWITCHES0 through POWER: attached on CC1, automatic GoodCRC and two retries.
const ATTACHED: &[u8] = &[7, 0x25, 0x26, 0, 4, 0, 2, 5, 0, 15];
// SOP, header, payload and little-endian CRC32. Restart both ID counters at zero.
const OFFER: &[u8] = &[0xe0, 0xa1, 0x11, 0x2c, 0x91, 1, 0, 0xda, 0x2e, 0x2c, 0x31];
const GOOD_CRC: &[u8] = &[0xe0, 0xc1, 1, 0x66, 0xc4, 0x3f, 0xe4];
const ACCEPT: &[u8] = &[0xe0, 0xa3, 3, 0x6f, 0xac, 0xfa, 0x5d];
const PS_RDY: &[u8] = &[0xe0, 0xa6, 5, 0x1f, 0xfd, 0xee, 0xc9];
const REQUEST: &[u8] = &[
    0x43, 0x12, 0x12, 0x12, 0x13, 0x86, 0x82, 0x10, 0xc8, 0x20, 0x03, 0x10, 0xff, 0x14, 0xfe, 0xa1,
];

#[derive(Debug, PartialEq)]
enum Step {
    Read(u8, usize),
    Write(u8, u8),
}
use Step::{Read, Write};
const RESTART: &[Step] = &[
    Read(2, 10),
    Write(0x0c, 2), // PD_RESET, not SW_RES
    Write(6, 0x44),
    Write(7, 4), // TX_FLUSH, RX_FLUSH
    Write(9, 5),
    Read(2, 10),   // restore retries and verify self-clearing commands
    Read(0x3e, 5), // clear IRQs and verify idle before resuming
];

#[derive(Default)]
struct Wire {
    vbus: bool,
    irq_a: u8,
    main: u8,
    fifo: &'static [u8],
    recovery: &'static [Step],
    resets_sent: usize,
    requests: usize,
}
impl Wire {
    fn receive(&mut self, frame: &'static [u8]) {
        assert!(self.vbus && self.fifo.is_empty());
        self.fifo = frame;
        self.main |= 0x10;
    }
    fn status(&self) -> [u8; 2] {
        [
            if self.vbus { 0x83 } else { 3 },
            if self.fifo.is_empty() { 0x28 } else { 8 },
        ]
    }
    fn step(&mut self, step: Step) {
        if let Some((expected, rest)) = self.recovery.split_first() {
            assert_eq!(&step, expected);
            self.recovery = rest;
        }
    }
}
struct Bus<'a>(&'a RefCell<Wire>);
impl ErrorType for Bus<'_> {
    type Error = Infallible;
}
impl I2c for Bus<'_> {
    async fn transaction(&mut self, _: u8, ops: &mut [Operation<'_>]) -> Result<(), Infallible> {
        let mut wire = self.0.borrow_mut();
        match ops {
            [Operation::Write([reg]), Operation::Read(out)] => {
                wire.step(Read(*reg, out.len()));
                match *reg {
                    2..=11 => {
                        let start = usize::from(*reg - 2);
                        out.copy_from_slice(&ATTACHED[start..start + out.len()]);
                    }
                    0x3e => {
                        let [s0, s1] = wire.status();
                        out.copy_from_slice(&[wire.irq_a, 0, s0, s1, wire.main]);
                        if wire.irq_a & 9 != 0 {
                            wire.recovery = RESTART;
                        }
                        wire.irq_a = 0;
                        wire.main = 0;
                    }
                    0x40 => out.copy_from_slice(&wire.status()),
                    0x43 => {
                        let (data, rest) = wire.fifo.split_at(out.len());
                        out.copy_from_slice(data);
                        wire.fifo = rest;
                    }
                    _ => panic!("unexpected read {reg:#x}"),
                }
            }
            [Operation::Write([reg, value])] => {
                if !wire.recovery.is_empty() {
                    wire.step(Write(*reg, *value));
                } else if (*reg, *value) == (9, 0x45) {
                    wire.resets_sent += 1;
                    wire.irq_a |= 8; // I_HARDSENT
                } else {
                    assert_eq!((*reg, *value), (9, 5));
                }
            }
            _ => panic!("unexpected operation"),
        }
        Ok(())
    }
}
impl GatedBus for Bus<'_> {
    async fn gated_write(
        &mut self,
        _: u8,
        reg: u8,
        allow: impl FnOnce(Status) -> bool,
        bytes: &[u8],
    ) -> Result<bool, Infallible> {
        assert_eq!(reg, 0x40);
        let mut wire = self.0.borrow_mut();
        assert!(wire.recovery.is_empty());
        let [status0, status1] = wire.status();
        assert!(allow(Status { status0, status1 }));
        assert_eq!(bytes, REQUEST);
        wire.requests += 1;
        wire.irq_a |= 4; // I_TXSENT
        wire.receive(GOOD_CRC);
        Ok(true)
    }
}
struct Host<'a>(&'a RefCell<Vec<(u64, bool)>>, Instant);
impl Platform for Host<'_> {
    async fn wait(&mut self) {
        Timer::after(Duration::from_millis(1)).await
    }
    fn vbus_matches(&self, status: Status, present: bool) -> bool {
        let matched = (status.status0 & 0x80 != 0) == present;
        if matched {
            self.0
                .borrow_mut()
                .push((self.1.elapsed().as_millis(), present));
        }
        matched
    }
    fn on_halt(&mut self) {
        panic!("unexpected PHY halt")
    }
}
struct Load<'a>(&'a RefCell<Vec<(u64, Event)>>, Instant);
impl Policy for Load<'_> {
    fn select(&mut self, s: &Capabilities) -> Option<Request> {
        s.highest_fixed(Millivolts(5000)..=Millivolts(5000), Milliamps(2000), false)
    }
    fn event(&mut self, e: Event) {
        self.0.borrow_mut().push((self.1.elapsed().as_millis(), e));
    }
}

fn session(pd: bool) {
    // The Embassy mock clock is process-global.
    static CLOCK: Mutex<()> = Mutex::new(());
    let _guard = CLOCK.lock().unwrap_or_else(|e| e.into_inner());
    let wire = RefCell::new(Wire {
        vbus: true,
        ..Default::default()
    });
    let events = RefCell::new(vec![]);
    let supplies = [SinkPdo::Fixed(SinkFixed::new(
        Millivolts(5000),
        Milliamps(2000),
    ))];
    let config = Config {
        spr: &supplies,
        epr: &[],
        extended: SinkCapsExtended {
            spr_pdp_w: [10; 3],
            ..Default::default()
        },
        no_usb_suspend: false,
    };
    let start = Instant::now();
    let vbus = RefCell::new(vec![]);
    let mut port = Sink::new(Fusb302::new(Bus(&wire), Address::B10), Host(&vbus, start));
    let mut policy = Load(&events, start);
    let mut ended = None;
    {
        let mut phy = pin!(port.phy());
        let mut engine = pin!(pd_sink::run(&mut phy, &mut policy, config));
        let mut cx = Context::from_waker(Waker::noop());
        for t in 0..if pd { 600 } else { 5000 } {
            if pd {
                let mut w = wire.borrow_mut();
                match t {
                    10 | 510 => w.receive(OFFER),
                    15 | 515 => w.receive(ACCEPT),
                    30 | 530 => w.receive(PS_RDY),
                    100 => w.irq_a |= 1, // I_HARDRST
                    130 => w.vbus = false,
                    500 => w.vbus = true,
                    _ => {}
                }
            }
            if let Poll::Ready(r) = engine.as_mut().poll(&mut cx) {
                assert!(
                    matches!(r, Err(pd_sink::Error::NoResponse)),
                    "at {t} ms: {r:?}"
                );
                ended = Some(t);
                break;
            }
            MockDriver::get().advance(Duration::from_millis(1));
        }
    }
    let w = wire.borrow();
    let events = events.borrow();
    println!(
        "pd={pd}: NoResponse at {ended:?} ms, hard resets sent {}, events (ms) {events:?}",
        w.resets_sent
    );
    assert!(w.recovery.is_empty() && w.fifo.is_empty());
    if pd {
        assert_eq!(
            vbus.borrow().as_slice(),
            [(0, true), (130, false), (500, true)]
        );
        assert_eq!(ended, None);
        assert_eq!(w.requests, 2);
        assert_eq!(w.resets_sent, 0);
        assert_eq!(port.take_flags()[0] & 1, 1);
        assert!(matches!(
            events.as_slice(),
            [
                (15, Event::Transition { .. }),
                (30, Event::Contract(_)),
                (100, Event::HardReset),
                (515, Event::Transition { .. }),
                (530, Event::Contract(_))
            ]
        ));
    } else {
        assert!(matches!(ended, Some(3800..=4000)));
        assert_eq!(w.resets_sent, 3);
        assert_eq!(port.take_flags()[0] & 8, 8);
        assert_eq!(vbus.borrow().as_slice(), [(0, true)]);
        assert_eq!(
            events.as_slice(),
            [
                (465, Event::HardReset),
                (1615, Event::HardReset),
                (2765, Event::HardReset)
            ]
        );
    }
}
#[test]
fn plain_charger_exhausts_hard_reset_retries() {
    session(false);
}
#[test]
fn charger_hard_reset_renegotiates_in_same_run() {
    session(true);
}
