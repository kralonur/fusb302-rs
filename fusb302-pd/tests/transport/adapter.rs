//! Exercise the exact fork Driver boundary using the same FIFO scripts.
use super::*;
use fusb302_pd::{
    arbitration::Access,
    transport::{Platform, Sink},
};
use usbpd_traits::{Driver, DriverRxError, DriverTxError};

#[derive(Default)]
struct Host {
    ms: u64,
    suspend: bool,
    stopped: bool,
    measured: Option<bool>,
}

impl Platform for Host {
    fn now_ms(&self) -> u64 {
        self.ms
    }

    async fn wait(&mut self) {
        if self.suspend {
            core::future::pending::<()>().await;
        }
        self.ms += 1;
    }

    fn access(&self, message: &[u8]) -> Access {
        assert_eq!(message, MESSAGE);
        StartPd3Contract
    }

    fn vbus_present(&self, status: Status) -> bool {
        self.measured.unwrap_or(status.status0 & 0x80 != 0)
    }

    fn on_halt(&mut self) {
        self.stopped = true;
    }
}

fn sink(script: &[Step]) -> Sink<Bus<'_>, Host> {
    Sink::new(session(script).into_device(), Host::default())
}

// DS Tables 35–39. Completion and nonempty FIFO, then coalesced data.
const COMPLETE: Step = Read(0x3e, &[0, 0, 0x83, 8, 0x10]);
const MORE: Step = Read(0x3e, &[0, 0, 0x83, 8, 0]);
const ACCEPT: Step = Read(0x43, &[0xe0, 0x83, 1]);
const ACCEPT_CRC: Step = Read(0x43, &[0xe1, 0xe9, 0x70, 0x26]);

#[test]
fn vbus_wait_does_not_consume_irqs_and_rx_keeps_padding_not_crc() {
    run(async {
        let mut port = sink(&[
            Read(0x40, &[0, 0x28]),
            ALLOW,
            COMPLETE,
            RX,
            // PD Figure 6.1, request chunk 1. CRC from zlib.crc32.
            Read(0x43, &[0xe0, 0x81, 0x90]),
            Read(0x43, &[0, 0x8c]),
            Read(0x43, &[0, 0, 0x2a, 0xa3, 0x07, 0x5d]),
        ]);
        port.wait_for_vbus().await;
        let mut buf = [0xff; 7];
        assert_eq!(port.receive(&mut buf).await.unwrap(), 6);
        assert_eq!(buf, [0x81, 0x90, 0, 0x8c, 0, 0, 0xff]);
        let (device, host) = port.into_parts();
        assert!(device.into_inner().0.is_empty());
        assert_eq!(host.ms, 1);
    });
}

#[test]
fn measured_vbus_is_checked_at_wait_and_at_submission_without_relaxing_sink_tx_ok() {
    run(async {
        // TC Table 4-3: a valid low-voltage contract need not assert VBUSOK.
        const LOW: Step = Read(0x40, &[3, 0x28]);
        let mut port = Sink::new(
            session(&[
                LOW,
                IDLE,
                RETRIES,
                VERIFY,
                Read(0x40, &[2, 0x28]),
                IDLE,
                RETRIES,
                VERIFY,
                LOW,
                SEND,
                Read(0x3e, &[4, 0, 3, 8, 0x10]),
                RX,
                ACK,
                CRC,
            ])
            .into_device(),
            Host {
                measured: Some(true),
                ..Host::default()
            },
        );
        port.wait_for_vbus().await;
        assert!(matches!(
            port.transmit(MESSAGE).await,
            Err(DriverTxError::Deferred)
        ));
        port.transmit(MESSAGE).await.unwrap();
        assert!(port.into_parts().0.into_inner().0.is_empty());

        let mut port = Sink::new(
            session(&[IDLE, RETRIES, VERIFY, ALLOW]).into_device(),
            Host {
                measured: Some(false),
                ..Host::default()
            },
        );
        assert!(matches!(
            port.transmit(MESSAGE).await,
            Err(DriverTxError::Deferred)
        ));
    });
}

#[test]
fn collision_keeps_incoming_sop_and_reconciles_only_the_tx_fifo() {
    run(async {
        // DS Tables 22, 38–39; PD §7.3. Collision precedes RX completion.
        let mut port = sink(&[
            IDLE,
            RETRIES,
            VERIFY,
            ALLOW,
            SEND,
            Read(0x3e, &[0, 0, 0xc3, 0x20, 2]),
            COMPLETE,
            Read(0x40, &[0x83, 0]),
            ACCEPT,
            ACCEPT_CRC,
            Read(6, &[4]),
            Write(&[6, 0x44]),
            ALLOW,
        ]);
        assert!(matches!(
            port.transmit(MESSAGE).await,
            Err(DriverTxError::Discarded)
        ));
        assert!(!port.halted());
        assert_eq!(port.take_flags()[2], 0x12);
        let mut buf = [0; 2];
        assert_eq!(port.receive(&mut buf).await.unwrap(), 2);
        assert_eq!(buf, [0x83, 1]);
        assert!(port.into_parts().0.into_inner().0.is_empty());
    });
}

#[test]
fn crossing_messages_remain_ordered_and_ack_clock_does_not_restart() {
    run(async {
        // Matching GoodCRC, then two SOP frames before late I_TXSENT.
        let mut port = sink(&[
            IDLE,
            RETRIES,
            VERIFY,
            ALLOW,
            SEND,
            COMPLETE,
            RX,
            ACK,
            CRC,
            MORE,
            RX,
            ACCEPT,
            ACCEPT_CRC,
            Read(0x3e, &[4, 0, 0x83, 8, 0]),
            RX,
            Read(0x43, &[0xe0, 0x81, 0x90]),
            Read(0x43, &[0, 0x8c]),
            Read(0x43, &[0, 0, 0x2a, 0xa3, 0x07, 0x5d]),
        ]);
        port.transmit(MESSAGE).await.unwrap();
        assert_eq!(port.sender_response_elapsed_ms(), 2);
        assert!(matches!(
            port.transmit(MESSAGE).await,
            Err(DriverTxError::Deferred)
        ));
        let mut buf = [0; 6];
        assert_eq!(port.receive(&mut buf).await.unwrap(), 2);
        assert_eq!(buf[..2], [0x83, 1]);
        assert_eq!(port.receive(&mut buf).await.unwrap(), 6);
        assert_eq!(buf, [0x81, 0x90, 0, 0x8c, 0, 0]);
        assert!(port.into_parts().0.into_inner().0.is_empty());
    });
}

#[test]
fn unsent_and_exhausted_retries_are_distinct_and_do_not_halt() {
    run(async {
        let mut port = sink(&[
            IDLE,
            RETRIES,
            VERIFY,
            Read(0x40, &[0x82, 0x28]), // SinkTxNG
            IDLE,
            RETRIES,
            VERIFY,
            ALLOW,
            SEND,
            Read(0x3e, &[0x10, 0, 0x83, 0x28, 0]), // I_RETRYFAIL
        ]);
        assert!(matches!(
            port.transmit(MESSAGE).await,
            Err(DriverTxError::Deferred)
        ));
        assert!(matches!(
            port.transmit(MESSAGE).await,
            Err(DriverTxError::NotAcknowledged)
        ));
        assert!(!port.halted());
        assert!(port.into_parts().0.into_inner().0.is_empty());
    });
}

#[test]
fn interrupted_send_preserves_peer_soft_reset() {
    run(async {
        let mut port = sink(&[
            IDLE,
            RETRIES,
            VERIFY,
            ALLOW,
            SEND,
            Read(0x3e, &[2, 1, 0x83, 8, 0x10]),
            RX,
            Read(0x43, &[0xe0, 0x8d, 1]),
            Read(0x43, &[0x6f, 0xc4, 0xf3, 0xb8]),
        ]);
        assert!(matches!(
            port.transmit(MESSAGE).await,
            Err(DriverTxError::Discarded)
        ));
        let mut buf = [0; 2];
        assert_eq!(port.receive(&mut buf).await.unwrap(), 2);
        assert_eq!(buf, [0x8d, 1]);
    });
}

#[test]
fn idle_cancellation_is_safe_but_submitted_tx_cannot_be_replayed() {
    run(async {
        let mut port = Sink::new(
            session(&[IDLE, IDLE, RETRIES, VERIFY, ALLOW, SEND, IDLE]).into_device(),
            Host {
                suspend: true,
                ..Host::default()
            },
        );
        let mut cx = Context::from_waker(Waker::noop());
        let mut buf = [0; 2];
        assert!(pin!(port.receive(&mut buf)).poll(&mut cx).is_pending());
        assert!(!port.halted());
        assert!(pin!(port.transmit(MESSAGE)).poll(&mut cx).is_pending());
        assert!(port.halted());
        assert!(pin!(port.transmit_hard_reset()).poll(&mut cx).is_pending());
        assert!(port.into_parts().1.stopped);
    });
}

#[test]
fn reset_or_unrepresentable_address_stops_without_a_discard_loop() {
    run(async {
        let mut buf = [0; 2];
        let mut port = sink(&[Read(0x3e, &[1, 0, 0x83, 0x28, 0])]);
        assert!(matches!(
            port.receive(&mut buf).await,
            Err(DriverRxError::HardReset)
        ));
        assert!(port.halted());
        let mut port = sink(&[COMPLETE, RX, Read(0x43, &[0xc0, 0x83, 1]), ACCEPT_CRC]);
        assert!(matches!(
            port.receive(&mut buf).await,
            Err(DriverRxError::Discarded)
        ));
        assert!(
            pin!(port.receive(&mut buf))
                .poll(&mut Context::from_waker(Waker::noop()))
                .is_pending()
        );
        assert!(port.into_parts().1.stopped);
    });
}

#[test]
fn hard_reset_checks_fresh_completion_or_deadline_and_never_repeats_the_command() {
    // CONTROL3.SEND_HARD_RESET (DS Table 25), I_HARDSENT (Table 35).
    const COMMAND: [Step; 3] = [IDLE, Read(9, &[5]), Write(&[9, 0x45])];
    run(async {
        for (last, expected_ms) in [(Read(0x3e, &[8, 0, 0x83, 0x28, 0]), 0), (IDLE, 5)] {
            let mut script = COMMAND.to_vec();
            script.extend(core::iter::repeat_n(IDLE, expected_ms));
            script.push(last);
            let mut port = sink(&script);
            port.transmit_hard_reset().await.unwrap();
            assert!(port.halted());
            let (device, host) = port.into_parts();
            assert_eq!(host.ms, expected_ms as u64);
            assert!(device.into_inner().0.is_empty());
        }
        let mut script = COMMAND.to_vec();
        script.push(Read(0x3e, &[9, 0, 0x83, 0x28, 0]));
        let mut port = sink(&script);
        assert!(matches!(
            port.transmit_hard_reset().await,
            Err(DriverTxError::HardReset)
        ));
        assert_eq!(port.take_flags(), [9, 0, 0]);
        let mut port = sink(&[Read(0x3e, &[8, 0, 0x83, 0x28, 0])]);
        assert!(matches!(
            port.transmit_hard_reset().await,
            Err(DriverTxError::Discarded)
        ));
        assert!(port.halted());
    });
}
