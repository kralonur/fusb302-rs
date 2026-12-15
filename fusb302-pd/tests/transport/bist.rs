//! Strict bus scripts: no extra command (in particular no SEND_HARD_RESET).
use super::{ALLOW, Bus, Context, IDLE, RX, Read, Step, Suspend, Waker, Write, pin, run, session};
use fusb302_pd::{
    arbitration::Access,
    transport::{Platform, Sink},
};
use usbpd_traits::{Driver, DriverTxError};

#[derive(Default)]
struct Host {
    authorize: bool,
    armed: bool,
    stopped: bool,
    ms: u64,
}

impl Platform for Host {
    fn now_ms(&self) -> u64 {
        self.ms
    }
    async fn wait(&mut self) {
        assert!(self.armed && !self.stopped);
        self.ms += 1;
    }
    fn access(&self, _: &[u8]) -> Access {
        panic!("no packet TX")
    }
    fn on_halt(&mut self) {
        self.stopped = true;
    }
    fn arm_bist_cutoff(&mut self) -> bool {
        assert!(!self.armed);
        self.armed = core::mem::take(&mut self.authorize);
        self.armed
    }
    fn disarm_bist_cutoff(&mut self) {
        assert!(self.armed);
        assert_eq!(self.ms, 45);
        self.armed = false;
    }
}

// PD §§6.4.3, 9.2.26.4.1.1: SOP BIST, one BDO, mode 0101.
// CRC32 over a3 11 00 00 00 50, little endian.
const REQUEST: &[Step] = &[
    Read(0x3e, &[0, 1, 0x83, 8, 0x10]),
    RX,
    Read(0x43, &[0xe0, 0xa3, 0x11]),
    Read(0x43, &[0, 0, 0, 0x50, 0x25, 0x2d, 0xa1, 0x18]),
];

async fn requested(script: &[Step], authorize: bool) -> Sink<Bus<'_>, Host> {
    let mut port = Sink::new(
        session(script).into_device(),
        Host {
            authorize,
            ..Host::default()
        },
    );
    assert_eq!(port.receive(&mut [0; 6]).await.unwrap(), 6);
    port
}

// DS Tables 16, 22–23, 28. Snapshot verifies CONTROL1 without reading IRQs.
const CONFIG: Step = Read(1, &[0x91, 7, 0x25]);
const MASKS: Step = Read(0x0e, &[0, 0]);
const ON: Step = Read(6, &[0x24, 0x10, 2, 5, 0, 15]);
const OFF: Step = Read(6, &[0x24, 0, 2, 5, 0, 15]);
const START: &[Step] = &[
    Write(&[7, 0x10]),
    CONFIG,
    ON,
    MASKS,
    ALLOW,
    IDLE,
    Read(6, &[0x24]),
    Write(&[6, 0x25]),
];
const STOP: &[Step] = &[Write(&[7, 0]), CONFIG, OFF, MASKS, ALLOW, Write(&[0x0c, 2])];

#[test]
fn requires_both_request_and_authorization() {
    run(async {
        let mut port = requested(REQUEST, false).await;
        assert!(matches!(
            port.transmit_bist_carrier().await,
            Err(DriverTxError::Discarded)
        ));
        assert!(!port.halted());
        let mut unrequested = Sink::new(
            session(&[]).into_device(),
            Host {
                authorize: true,
                ..Host::default()
            },
        );
        assert!(matches!(
            unrequested.transmit_bist_carrier().await,
            Err(DriverTxError::Discarded)
        ));
        assert!(unrequested.into_parts().1.authorize);
    });
}

#[test]
fn nominal_carrier_stops_with_local_reset_and_retains_flags() {
    run(async {
        let script = [REQUEST, START, STOP, &[Read(0x3e, &[4, 0, 0x83, 0x28, 0])]].concat();
        let mut port = requested(&script, true).await;
        port.transmit_bist_carrier().await.unwrap();
        assert!(port.halted());
        assert_eq!(port.take_flags(), [4, 1, 0x10]);
        let (device, host) = port.into_parts();
        assert!(device.into_inner().0.is_empty());
        assert!(host.stopped && !host.armed);
        assert_eq!(host.ms, 45);
    });
}

#[test]
fn received_hard_reset_preempts_start_and_remains_latched() {
    run(async {
        let script = [REQUEST, &START[..5], &[Read(0x3e, &[1, 0, 0x83, 0x28, 0])]].concat();
        let mut port = requested(&script, true).await;
        assert!(matches!(
            port.transmit_bist_carrier().await,
            Err(DriverTxError::HardReset)
        ));
        assert!(port.halted());
        assert_eq!(port.take_flags(), [1, 1, 0x10]);
        let (device, host) = port.into_parts();
        assert!(device.into_inner().0.is_empty());
        assert!(host.stopped && host.armed);
    });
}

#[test]
fn cancelled_start_or_unverified_stop_leaves_cutoff_armed() {
    for (tail, notified) in [
        ([&START[..START.len() - 1], &[Suspend]].concat(), false),
        (
            [START, &[Write(&[7, 0]), CONFIG, ON, MASKS, ALLOW]].concat(),
            true,
        ),
    ] {
        run(async {
            let script = [REQUEST, &tail].concat();
            let mut port = requested(&script, true).await;
            assert!(
                pin!(port.transmit_bist_carrier())
                    .poll(&mut Context::from_waker(Waker::noop()))
                    .is_pending()
            );
            assert!(port.halted());
            let (device, host) = port.into_parts();
            assert!(device.into_inner().0.is_empty());
            assert!(host.armed);
            assert_eq!(host.stopped, notified);
        });
    }
}
