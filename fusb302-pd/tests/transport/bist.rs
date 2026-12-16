//! Strict bus scripts: no extra command (in particular no SEND_HARD_RESET).
use super::{ALLOW, Bus, Context, IDLE, RX, Read, Step, Suspend, Waker, Write, pin, run, session};
use fusb302_pd::{
    arbitration::Access,
    transport::{Error, Platform, Sink},
};
use usbpd_traits::{Driver, DriverTxError};

#[derive(Default)]
struct Host {
    authorize: bool,
    armed: bool,
    revoke_at: Option<u64>,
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
    fn arm_bist_test_data(&mut self, observed_ms: u64) -> bool {
        assert_eq!(observed_ms, 0);
        assert!(!self.armed);
        self.armed = core::mem::take(&mut self.authorize);
        self.armed
    }
    fn bist_test_data_valid(&self) -> bool {
        assert!(self.armed);
        self.revoke_at.is_none_or(|at| self.ms < at)
    }
    fn disarm_bist_test_data(&mut self) {
        assert!(self.armed);
        self.armed = false;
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
    Read(6, &[0x24, 0x10]),
    ALLOW,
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
fn refused_or_cancelled_start_or_unverified_stop_leaves_cutoff_armed() {
    for tail in [
        // TX no longer empty at the driver's final check: never pulse TX_START.
        [&START[..START.len() - 2], &[Read(0x40, &[0x83, 0x20])]].concat(),
        [&START[..START.len() - 1], &[Suspend]].concat(),
        [START, &[Write(&[7, 0]), CONFIG, ON, MASKS, ALLOW]].concat(),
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
            assert!(host.stopped);
        });
    }
}

// PD Table 6.23. CRCs from zlib.crc32; only bits 31:28 select Test Data.
const DATA: Step = Read(0x43, &[0, 0, 0, 0x80, 0xf1, 0xff, 0x72, 0x9e]);
const RESERVED: Step = Read(0x43, &[0xff, 0xff, 0xff, 0x8f, 0x0e, 0x2d, 0x74, 0xfd]);
const SHARED: Step = Read(0x43, &[0, 0, 0, 0x90, 0x95, 0xef, 0xc5, 0x83]);
const TEST_ON: &[Step] = &[
    CONFIG,
    OFF,
    MASKS,
    ALLOW,
    IDLE,
    Read(9, &[5]),
    Write(&[9, 0x25]),
    Read(9, &[0x25]),
];
const HARD: Step = Read(0x3e, &[1, 0, 0x83, 0x28, 0]);
const TEST_OFF: &[Step] = &[Read(9, &[0x25]), Write(&[9, 5]), Read(9, &[5])];

#[test]
fn test_data_requires_distinct_one_shot_request_and_permission() {
    run(async {
        for (object, authorize) in [(SHARED, true), (REQUEST[3], true), (DATA, false)] {
            let script = [&REQUEST[..3], &[object]].concat();
            let mut port = requested(&script, authorize).await;
            assert!(matches!(
                port.bist_test_data().await,
                Err(Error::NotQuiescent)
            ));
            assert!(matches!(
                port.transmit_bist_carrier().await,
                Err(DriverTxError::Discarded)
            ));
            assert!(!port.halted());
            assert_eq!(port.into_parts().1.authorize, authorize);
        }
        let script = [&REQUEST[..3], &[DATA]].concat();
        let mut port = requested(&script, true).await;
        assert!(matches!(
            port.transmit_bist_carrier().await,
            Err(DriverTxError::Discarded)
        ));
        assert!(matches!(
            port.bist_test_data().await,
            Err(Error::NotQuiescent)
        ));
        assert!(port.into_parts().1.authorize);
    });
}

#[test]
fn test_data_ignores_soft_reset_and_has_no_carrier_deadline() {
    for object in [DATA, RESERVED] {
        run(async {
            let traffic = Read(0x3e, &[2, 1, 0x83, 0x28, 0x10]);
            let script = [
                &REQUEST[..3],
                &[object],
                TEST_ON,
                &[traffic; 301],
                &[HARD],
                TEST_OFF,
            ]
            .concat();
            let mut port = requested(&script, true).await;
            port.bist_test_data().await.unwrap();
            assert!(port.halted());
            assert_eq!(port.take_flags(), [3, 1, 0x10]);
            let (device, host) = port.into_parts();
            assert!(device.into_inner().0.is_empty());
            assert!(host.stopped && !host.armed);
            assert_eq!(host.ms, 301);
        });
    }
}

#[test]
fn test_data_aborts_on_lost_supervision_or_vbus_even_if_level_recovers() {
    for (event, revoke_at) in [
        (IDLE, Some(1)),
        (Read(0x3e, &[0, 0, 3, 0x28, 0]), None),
        (Read(0x3e, &[0, 0, 0x83, 0x28, 0x80]), None),
    ] {
        run(async {
            let script = [&REQUEST[..3], &[DATA], TEST_ON, &[IDLE, event], TEST_OFF].concat();
            let mut port = Sink::new(
                session(&script).into_device(),
                Host {
                    authorize: true,
                    revoke_at,
                    ..Host::default()
                },
            );
            port.receive(&mut [0; 6]).await.unwrap();
            assert!(matches!(
                port.bist_test_data().await,
                Err(Error::NotQuiescent)
            ));
            assert!(port.halted());
            let (device, host) = port.into_parts();
            assert!(device.into_inner().0.is_empty());
            assert!(host.stopped && host.armed);
        });
    }
}

#[test]
fn test_data_rejects_unsafe_entry_or_uncertain_shutdown() {
    for tail in [
        vec![Read(1, &[0x91, 7, 0x21]), OFF, MASKS, ALLOW], // no AUTO_CRC
        [&TEST_ON[..4], &[HARD]].concat(),
        [&TEST_ON[..5], &[Read(9, &[0x45])]].concat(), // pending command
        [&TEST_ON[..7], &[Read(9, &[5])]].concat(),
        [
            TEST_ON,
            &[HARD, Read(9, &[0xe5]), Write(&[9, 5]), Read(9, &[0x25])],
        ]
        .concat(),
    ] {
        run(async {
            let script = [&REQUEST[..3], &[DATA], &tail].concat();
            let mut port = requested(&script, true).await;
            assert!(port.bist_test_data().await.is_err());
            assert!(port.halted());
            let (device, host) = port.into_parts();
            assert!(device.into_inner().0.is_empty());
            assert!(host.stopped && host.armed);
        });
    }
}

#[test]
fn cancelled_test_data_notifies_and_never_retries() {
    let steps = [TEST_ON, &[HARD], TEST_OFF].concat();
    for interrupted in 0..steps.len() {
        run(async {
            let script = [&REQUEST[..3], &[DATA], &steps[..interrupted], &[Suspend]].concat();
            let mut port = requested(&script, true).await;
            assert!(
                pin!(port.bist_test_data())
                    .poll(&mut Context::from_waker(Waker::noop()))
                    .is_pending()
            );
            assert!(port.halted());
            assert!(matches!(port.bist_test_data().await, Err(Error::Halted)));
            let (device, host) = port.into_parts();
            assert!(device.into_inner().0.is_empty());
            assert!(host.stopped && host.armed);
        });
    }
}
