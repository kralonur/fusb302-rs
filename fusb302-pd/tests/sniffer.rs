use core::{
    convert::Infallible,
    pin::pin,
    task::{Context, Waker},
};
use embedded_hal_async::i2c::{ErrorType, I2c, Operation};
use fusb302_driver::{Address, Fusb302};
use fusb302_pd::{
    MAX_FRAME_BYTES,
    sniffer::{Error, Sniffer},
};

// Accept register-pointer reads only. In particular, no corrective writes
// to a live port, no FIFO TX and no implicit retry after cancellation.
type Read = (u8, &'static [u8]);
struct Bus<'a>(&'a [Read]);

impl ErrorType for Bus<'_> {
    type Error = Infallible;
}

impl I2c for Bus<'_> {
    async fn transaction(&mut self, addr: u8, ops: &mut [Operation<'_>]) -> Result<(), Infallible> {
        assert_eq!(addr, 0x22);
        let [Operation::Write(pointer), Operation::Read(out)] = ops else {
            panic!("not a read")
        };
        let (&(register, data), rest) = self.0.split_first().expect("unexpected read");
        self.0 = rest;
        assert_eq!(*pointer, [register]);
        if data.is_empty() {
            core::future::pending::<()>().await;
        }
        out.copy_from_slice(data);
        Ok(())
    }
}

fn session(script: &[Read]) -> Sniffer<Bus<'_>> {
    Sniffer::new(Fusb302::new(Bus(script), Address::B))
}

fn run(future: impl Future<Output = ()>) {
    assert!(
        pin!(future)
            .poll(&mut Context::from_waker(Waker::noop()))
            .is_ready()
    );
}

// DS Tables 18–27. CC2, all SOP filters enabled, inert retry count.
const SETUP: [Read; 8] = [
    (1, &[0x91, 8, 0x20]),
    (6, &[4, 0x63, 2, 6, 0, 15]),
    (14, &[0, 0]),
    (0x40, &[0, 8]),
    (11, &[15]),
    (8, &[2]),
    (2, &[8, 0x20, 0x26]),
    (0x40, &[0, 8]),
];
const RX: Read = (0x40, &[0, 8]);
const MORE: Read = (0x3e, &[0, 0, 0, 8, 0]);
const COMPLETE: Read = (0x3e, &[0, 0, 0, 8, 0x10]);
const ACK: Read = (0x43, &[0xe0, 0xc1, 1]);

#[test]
fn rejects_active_or_ambiguous_setup_before_consuming_events() {
    run(async {
        for replacement in [
            (1, &[0x91, 9, 0x20][..]),  // Rd
            (1, &[0x91, 0x18, 0x20]),   // VCONN
            (1, &[0x91, 0x88, 0x20]),   // Rp
            (1, &[0x91, 12, 0x20]),     // both inputs
            (1, &[0x91, 8, 0x24]),      // AUTO_CRC
            (1, &[0x91, 8, 0x22]),      // TXCC2
            (6, &[6, 0, 2, 6, 0, 15]),  // AUTO_PRE
            (6, &[4, 16, 2, 6, 0, 15]), // BIST_MODE2
            (6, &[4, 0, 3, 6, 0, 15]),  // TOGGLE
            (6, &[4, 0, 2, 7, 0, 15]),  // AUTO_RETRY
            (6, &[4, 0, 2, 6, 0, 9]),   // receiver and measurement off
            (2, &[8, 0x20, 0x66]),      // MEAS_VBUS
        ] {
            let mut script = SETUP;
            *script.iter_mut().find(|r| r.0 == replacement.0).unwrap() = replacement;
            let mut tap = session(&script);
            assert!(matches!(
                tap.poll(&mut [0; MAX_FRAME_BYTES]).await,
                Err(Error::Configuration)
            ));
            assert!(tap.halted());
        }
    });
}

#[test]
fn waits_for_completion_and_quiet_then_drains_goodcrc_and_accept() {
    run(async {
        let mut script = SETUP.to_vec();
        script.extend_from_slice(&[
            MORE,
            COMPLETE,
            (0x40, &[0x40, 8]),
            MORE,
            RX,
            ACK,
            (0x43, &[0x66, 0xc4, 0x3f, 0xe4]),
            MORE,
            RX,
            (0x43, &[0xe0, 0x83, 1]),
            (0x43, &[0xe1, 0xe9, 0x70, 0x26]),
            (0x3e, &[0, 0, 0, 0x28, 0x80]),
            (0x40, &[0, 0x28]),
        ]);
        let mut tap = session(&script);
        let mut buf = [0; MAX_FRAME_BYTES];
        for _ in 0..2 {
            let report = tap.poll(&mut buf).await.unwrap();
            assert!(report.rx_pending && report.received.is_none());
        }
        for header in [0x01c1, 0x0183] {
            let report = tap.poll(&mut buf).await.unwrap();
            assert_eq!(report.received.unwrap().header(), header);
            assert!(report.rx_pending);
        }
        assert!(!tap.poll(&mut buf).await.unwrap().rx_pending);
        assert_eq!(tap.take_flags(), [0, 0, 0x90]);
        assert!(tap.into_device().into_inner().0.is_empty());
    });
}

#[test]
fn oscillator_can_start_on_activity_but_later_rd_ends_capture() {
    run(async {
        let mut script = SETUP.to_vec();
        // DS p. 11, Table 27: bandgap, receiver and measurement powered.
        script[1] = (6, &[4, 0x63, 2, 6, 0, 7]);
        script[4] = (11, &[7]);
        script.extend_from_slice(&SETUP[..4]);
        script[SETUP.len()] = (1, &[0x91, 3, 0x20]); // reset restores both Rd
        let mut tap = session(&script);
        tap.check().await.unwrap();
        assert!(matches!(tap.check().await, Err(Error::Configuration)));
        assert!(tap.halted());
        assert!(tap.into_device().into_inner().0.is_empty());
    });
}

#[test]
fn local_goodcrc_sent_is_not_a_captured_ack() {
    run(async {
        let mut script = SETUP.to_vec();
        script.push((0x3e, &[2, 1, 0, 8, 0x10]));
        let mut tap = session(&script);
        assert!(matches!(
            tap.poll(&mut [0; MAX_FRAME_BYTES]).await,
            Err(Error::Active)
        ));
        assert_eq!(tap.take_flags(), [2, 1, 0x10]);
        assert!(tap.halted());
    });
}

#[test]
fn cancelled_fifo_read_retains_events_but_never_resumes() {
    run(async {
        let mut script = SETUP.to_vec();
        script.extend_from_slice(&[COMPLETE, RX, ACK, (0x43, &[])]);
        let mut tap = session(&script);
        let mut buf = [0; MAX_FRAME_BYTES];
        assert!(
            pin!(tap.poll(&mut buf))
                .poll(&mut Context::from_waker(Waker::noop()))
                .is_pending()
        );
        assert_eq!(tap.take_flags(), [0, 0, 0x10]);
        assert!(matches!(tap.poll(&mut buf).await, Err(Error::Halted)));
    });
}
