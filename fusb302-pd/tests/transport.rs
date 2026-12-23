//! Script host-visible I²C operations (DS Figures 14–15). In particular,
//! an unexpected FIFO access, second write or read-clear retry fails the test.
use core::{
    pin::pin,
    task::{Context, Poll, Waker},
};
use embedded_hal_async::i2c::{ErrorKind, ErrorType, I2c, Operation};
use fusb302_driver::{
    Address, Fusb302, Status,
    tx::{GatedBus, Sop},
};
use fusb302_pd::{
    MAX_FRAME_BYTES,
    arbitration::Access::{StartPd2OrNoContract, StartPd3Contract},
    transport::{Error, Start, Transport, Tx, recover},
};

#[path = "transport/adapter.rs"]
mod adapter;
#[path = "transport/bist.rs"]
mod bist;
#[path = "transport/cable.rs"]
mod cable;
#[path = "transport/vconn.rs"]
mod vconn;

#[derive(Clone, Copy)]
enum Step {
    Read(u8, &'static [u8]),
    Write(&'static [u8]),
    Fail,
    Suspend,
    Yield,
}
use Step::*;

struct Bus<'a>(&'a [Step]);

impl ErrorType for Bus<'_> {
    type Error = ErrorKind;
}

impl I2c for Bus<'_> {
    async fn transaction(
        &mut self,
        address: u8,
        ops: &mut [Operation<'_>],
    ) -> Result<(), ErrorKind> {
        assert_eq!(address, 0x24); // B10, DS Table 15.
        if let [Yield, rest @ ..] = self.0 {
            self.0 = rest;
            let mut first = true;
            core::future::poll_fn(|cx| {
                if core::mem::take(&mut first) {
                    cx.waker().wake_by_ref();
                    Poll::Pending
                } else {
                    Poll::Ready(())
                }
            })
            .await;
        }
        let (step, rest) = self.0.split_first().expect("unexpected transaction");
        self.0 = rest;
        match (*step, ops) {
            (Read(reg, reply), [Operation::Write(pointer), Operation::Read(out)]) => {
                assert_eq!(*pointer, [reg]);
                out.copy_from_slice(reply);
            }
            (Write(expected), [Operation::Write(bytes)]) => assert_eq!(*bytes, expected),
            (Fail, _) => return Err(ErrorKind::Bus),
            (Suspend, _) => core::future::pending().await,
            _ => panic!("unexpected operation"),
        }
        Ok(())
    }
}

impl GatedBus for Bus<'_> {
    async fn gated_write(
        &mut self,
        address: u8,
        reg: u8,
        allow: impl FnOnce(Status) -> bool,
        bytes: &[u8],
    ) -> Result<bool, ErrorKind> {
        let mut levels = [0; 2];
        self.write_read(address, &[reg], &mut levels).await?;
        let send = allow(Status {
            status0: levels[0],
            status1: levels[1],
        });
        if send {
            self.write(address, bytes).await?;
        }
        Ok(send)
    }
}

fn run(future: impl Future<Output = ()>) {
    assert!(
        pin!(future)
            .poll(&mut Context::from_waker(Waker::noop()))
            .is_ready()
    );
}

// DS Tables 25, 35–39, 41. PD3 Get_Source_Cap (PD Table 6.4), SOP, ID 0.
const IDLE: Step = Read(0x3e, &[0, 0, 0x83, 0x28, 0]);
const RETRIES: Step = Write(&[9, 5]);
const VERIFY: Step = Read(9, &[5]);
const ALLOW: Step = Read(0x40, &[0x83, 0x28]);
const MESSAGE: &[u8] = &[0x87, 0];
const SEND: Step = Write(&[
    0x43, 0x12, 0x12, 0x12, 0x13, 0x82, 0x87, 0, 0xff, 0x14, 0xfe, 0xa1,
]);
const RX: Step = Read(0x40, &[0x83, 8]);
// GoodCRC ID 0, deliberately using ignored revision 11. CRCs from zlib.crc32.
const ACK: Step = Read(0x43, &[0xe0, 0xc1, 1]);
const CRC: Step = Read(0x43, &[0x66, 0xc4, 0x3f, 0xe4]);

fn session(script: &[Step]) -> Transport<Bus<'_>> {
    Transport::new(Fusb302::new(Bus(script), Address::B10))
}

async fn submitted(script: &[Step]) -> Transport<Bus<'_>> {
    let mut port = session(script);
    assert_eq!(
        port.start(Sop::Partner, MESSAGE, StartPd3Contract, || 100)
            .await
            .unwrap(),
        Start::Submitted
    );
    port
}

#[test]
fn coalesced_ack_and_response_survive_separate_polls() {
    run(async {
        let mut port = submitted(&[
            IDLE,
            RETRIES,
            VERIFY,
            ALLOW,
            SEND,
            Read(0x3e, &[4, 1, 0x83, 8, 0x10]),
            RX,
            ACK,
            CRC,
            // No second completion interrupt. The next packet is Accept.
            Read(0x3e, &[0, 0, 0x83, 8, 0]),
            RX,
            Read(0x43, &[0xe0, 0x83, 1]),
            Read(0x43, &[0xe1, 0xe9, 0x70, 0x26]),
        ])
        .await;
        assert!(matches!(
            port.start(Sop::Partner, MESSAGE, StartPd3Contract, || 101)
                .await,
            Err(Error::Busy)
        ));
        let mut buffer = [0; MAX_FRAME_BYTES];
        let report = port.poll(&mut buffer, || 102).await.unwrap();
        assert_eq!(report.tx, Tx::Acknowledged { at_ms: 102 });
        assert!(report.received.is_none() && report.rx_pending);
        let response = port.poll(&mut buffer, || 103).await.unwrap();
        assert_eq!(response.received.unwrap().header(), 0x0183);
        assert_eq!(port.take_flags(), [4, 1, 0x10]);
        assert!(port.into_device().into_inner().0.is_empty());
    });
}

#[test]
fn ack_requires_both_address_and_id_even_with_txsent() {
    for (head, tail) in [
        (Read(0x43, &[0xc0, 0xc1, 1]), CRC), // SOP′ instead of SOP
        (
            Read(0x43, &[0xe0, 0xc1, 3]),
            Read(0x43, &[0x4a, 0xa5, 0x31, 0x0a]),
        ),
    ] {
        run(async {
            let script = [
                IDLE,
                RETRIES,
                VERIFY,
                ALLOW,
                SEND,
                Read(0x3e, &[4, 0, 0x83, 8, 0]),
                RX,
                head,
                tail,
            ];
            let mut port = submitted(&script).await;
            assert!(matches!(
                port.poll(&mut [0; MAX_FRAME_BYTES], || 101).await,
                Err(Error::UnexpectedAck)
            ));
            assert!(port.halted());
        });
    }
}

#[test]
fn missing_txsent_uses_first_ack_time_and_requires_empty_tx() {
    run(async {
        let mut port = submitted(&[
            IDLE,
            RETRIES,
            VERIFY,
            ALLOW,
            SEND,
            Read(0x3e, &[0, 0, 0x83, 8, 0x10]),
            RX,
            ACK,
            CRC,
            Read(0x3e, &[0, 0, 0x83, 8, 0]),
            RX,
            ACK,
            CRC,
            IDLE,
            Read(0x40, &[0x83, 0x28]),
        ])
        .await;
        let mut buf = [0; MAX_FRAME_BYTES];
        for ms in [102, 103] {
            assert_eq!(port.poll(&mut buf, || ms).await.unwrap().tx, Tx::Waiting);
        }
        assert_eq!(
            port.poll(&mut buf, || 115).await.unwrap().tx,
            Tx::Acknowledged { at_ms: 102 }
        );
        let mut port = submitted(&[
            IDLE,
            RETRIES,
            VERIFY,
            ALLOW,
            SEND,
            Read(0x3e, &[0, 0, 0x83, 0, 0x10]),
            Read(0x40, &[0x83, 0]),
            ACK,
            CRC,
        ])
        .await;
        assert!(matches!(
            port.poll(&mut buf, || 115).await,
            Err(Error::Timeout)
        ));
    });
}

#[test]
fn faults_and_stale_evidence_never_complete_a_send() {
    run(async {
        let mut buf = [0; MAX_FRAME_BYTES];
        let mut port = session(&[Read(0x3e, &[4, 0, 0x83, 0x28, 0])]);
        assert!(matches!(
            port.start(Sop::Partner, MESSAGE, StartPd3Contract, || 0)
                .await,
            Err(Error::UnexpectedTx)
        ));
        let mut port = submitted(&[
            IDLE,
            RETRIES,
            VERIFY,
            ALLOW,
            SEND,
            Read(0x3e, &[5, 1, 0x83, 8, 0x10]),
        ])
        .await;
        assert!(matches!(
            port.poll(&mut buf, || 101).await,
            Err(Error::HardReset)
        ));
        assert_eq!(port.take_flags(), [5, 1, 0x10]);
        let mut port = submitted(&[
            IDLE,
            RETRIES,
            VERIFY,
            ALLOW,
            SEND,
            Read(0x3e, &[4, 0, 0x83, 8, 2]),
        ])
        .await;
        assert!(matches!(
            port.poll(&mut buf, || 101).await,
            Err(Error::Collision)
        ));
        assert!(matches!(
            port.poll(&mut buf, || 102).await,
            Err(Error::Halted)
        ));
        let mut port = submitted(&[
            IDLE,
            RETRIES,
            VERIFY,
            ALLOW,
            SEND,
            Read(0x3e, &[0x10, 0, 0x83, 0x28, 0]),
        ])
        .await;
        assert_eq!(
            port.poll(&mut buf, || 102).await.unwrap().tx,
            Tx::NotAcknowledged
        );
        assert!(port.into_device().into_inner().0.is_empty());
    });
}

#[test]
fn collision_without_a_completed_sop_never_claims_delivery_or_an_empty_outbox() {
    run(async {
        // DS Table 39: I_COLLISION alone is not a completed RX frame.
        let mut port = submitted(&[
            IDLE,
            RETRIES,
            VERIFY,
            ALLOW,
            SEND,
            Read(0x3e, &[0, 0, 0xc3, 0x20, 2]),
            IDLE,
        ])
        .await;
        let mut buf = [0; MAX_FRAME_BYTES];
        assert_eq!(port.poll(&mut buf, || 101).await.unwrap().tx, Tx::Waiting);
        assert!(matches!(
            port.poll(&mut buf, || 115).await,
            Err(Error::Collision)
        ));
        assert!(port.halted());
        assert_eq!(port.take_flags(), [0, 0, 2]);
    });
}

#[test]
fn final_gate_refuses_late_sinktxng_or_rx_without_writing_fifo() {
    run(async {
        let mut port = session(&[
            IDLE,
            RETRIES,
            VERIFY,
            Read(0x40, &[0x82, 0x28]),
            IDLE,
            Write(&[9, 7]),
            Read(9, &[7]),
            Read(0x40, &[0x83, 8]),
            IDLE,
            RETRIES,
            Read(9, &[7]),
        ]);
        assert_eq!(
            port.start(Sop::Partner, MESSAGE, StartPd3Contract, || 0)
                .await
                .unwrap(),
            Start::Deferred
        );
        assert_eq!(
            port.start(Sop::Partner, &[0x47, 0], StartPd2OrNoContract, || 0)
                .await
                .unwrap(),
            Start::Deferred
        );
        assert!(matches!(
            port.start(Sop::Partner, MESSAGE, StartPd3Contract, || 0)
                .await,
            Err(Error::RetryConfiguration)
        ));
        assert!(port.halted());
    });
}

#[test]
fn late_activity_defers_drain_and_soft_reset_interrupts_wait() {
    run(async {
        let mut port = submitted(&[
            IDLE,
            RETRIES,
            VERIFY,
            ALLOW,
            SEND,
            Read(0x3e, &[0, 0, 0x83, 8, 0x10]),
            Read(0x40, &[0xc3, 8]), // BMC active on the final sample.
            Read(0x3e, &[0, 0, 0x83, 8, 0]),
            RX,
            Read(0x43, &[0xe0, 0x8d, 1]),
            Read(0x43, &[0x6f, 0xc4, 0xf3, 0xb8]),
            Read(0x3e, &[2, 0, 0x83, 0x28, 0]), // I_SOFTRST one poll later.
            ALLOW,
        ])
        .await;
        let mut buf = [0; MAX_FRAME_BYTES];
        let waiting = port.poll(&mut buf, || 101).await.unwrap();
        assert!(waiting.rx_pending && waiting.received.is_none());
        let reset = port.poll(&mut buf, || 102).await.unwrap();
        assert_eq!(reset.tx, Tx::Interrupted);
        assert_eq!(reset.received.unwrap().header(), 0x018d);
        assert_eq!(port.poll(&mut buf, || 103).await.unwrap().tx, Tx::Idle);
        assert!(port.into_device().into_inner().0.is_empty());
    });
}

#[test]
fn extended_request_is_submitted_as_one_padded_packet() {
    run(async {
        // Request chunk 1 (PD Figure 6.1), one object including padding.
        let mut port = session(&[
            IDLE,
            RETRIES,
            VERIFY,
            ALLOW,
            Write(&[
                0x43, 0x12, 0x12, 0x12, 0x13, 0x86, 0x81, 0x90, 0, 0x8c, 0, 0, 0xff, 0x14, 0xfe,
                0xa1,
            ]),
        ]);
        let msg = [0x81, 0x90, 0, 0x8c, 0, 0];
        let access = fusb302_pd::arbitration::Access::ResponseOrContinuation;
        assert_eq!(
            port.start(Sop::Partner, &msg, access, || 0).await.unwrap(),
            Start::Submitted
        );
        assert!(port.into_device().into_inner().0.is_empty());
    });
}

#[test]
fn invalid_or_debug_tx_never_touches_hardware() {
    run(async {
        let mut port = session(&[]);
        for sop in [Sop::Debug, Sop::DebugDoublePrime] {
            assert!(matches!(
                port.start(sop, MESSAGE, StartPd3Contract, || 0).await,
                Err(Error::InvalidTx)
            ));
        }
        for msg in [
            &[0x81, 0x90, 0, 0x8c, 0, 1][..], // non-zero padding
            &[0x81, 0x90, 0, 0x8e, 0, 0],     // reserved bit
            &[0x81, 0x90, 1, 0, 0],           // reserved object count
            &[0x81, 0x90, 1, 0x80],           // truncated
        ] {
            assert!(matches!(
                port.start(Sop::Partner, msg, StartPd3Contract, || 0).await,
                Err(Error::Frame(_))
            ));
        }
        // PD §6.5.1.1: an otherwise valid unchunked Get_Manufacturer_Info
        // is never valid to either plug, even for just two data bytes.
        for sop in [Sop::Cable, Sop::CableDoublePrime] {
            assert!(matches!(
                port.start(sop, &[0x86, 0x80, 2, 0, 0, 0], StartPd3Contract, || 0)
                    .await,
                Err(Error::InvalidTx)
            ));
        }
        assert!(!port.halted());
    });
}

#[test]
fn cancellation_cannot_resume_after_an_uncertain_read_or_write() {
    run(async {
        let mut port = session(&[IDLE, RETRIES, VERIFY, ALLOW, Suspend]);
        let mut cx = Context::from_waker(Waker::noop());
        assert!(
            pin!(port.start(Sop::Partner, MESSAGE, StartPd3Contract, || 0))
                .poll(&mut cx)
                .is_pending()
        );
        assert!(port.halted());
        let mut port = session(&[Read(0x3e, &[0, 0, 0x83, 8, 0x10]), RX, ACK, Suspend]);
        let mut buf = [0; MAX_FRAME_BYTES];
        assert!(matches!(
            pin!(port.poll(&mut buf, || 0)).poll(&mut cx),
            Poll::Pending
        ));
        assert!(port.halted());
        assert_eq!(port.take_flags(), [0, 0, 0x10]);
    });
}

#[test]
fn recovery_refuses_live_rx_and_flushes_both_fifos_after_disconnect() {
    run(async {
        let mut chip = session(&[
            Read(1, &[0x91, 7, 0x20]),
            Read(6, &[0; 6]),
            Read(14, &[0; 2]),
            Read(0x40, &[0, 0]),
            Read(1, &[0x91, 3, 0x20]),
            Read(6, &[0; 6]),
            Read(14, &[0; 2]),
            Read(0x40, &[0, 0]),
            Write(&[12, 2]),
            Read(6, &[0x24]),
            Write(&[6, 0x64]),
            Read(7, &[1]),
            Write(&[7, 5]),
            IDLE,
        ])
        .into_device();
        assert!(matches!(recover(&mut chip).await, Err(Error::NotQuiescent)));
        let events = recover(&mut chip).await.unwrap();
        assert_eq!(events.status.status1, 0x28);
        assert!(chip.into_inner().0.is_empty());
    });
}

#[test]
fn invalid_chunk_numbers_do_not_hide_a_coalesced_ack() {
    run(async {
        // PD Table 6.57: request 10 and full data chunk 15. CRCs from zlib.
        const FULL: [u8; 30] = {
            let mut bytes = [0; 30];
            bytes[26] = 0x26;
            bytes[27] = 0xdc;
            bytes[28] = 0xcd;
            bytes[29] = 0xb2;
            bytes
        };
        let mut port = submitted(&[
            IDLE,
            RETRIES,
            VERIFY,
            ALLOW,
            SEND,
            Read(0x3e, &[4, 1, 0x83, 8, 0x10]),
            RX,
            Read(0x43, &[0xe0, 0x81, 0x90]),
            Read(0x43, &[0, 0xd4]),
            Read(0x43, &[0, 0, 0x22, 0xdc, 0xa8, 0x3f]),
            Read(0x3e, &[0, 0, 0x83, 8, 0]),
            RX,
            Read(0x43, &[0xe0, 0x81, 0xf0]),
            Read(0x43, &[4, 0xf9]),
            Read(0x43, &FULL),
            Read(0x3e, &[0, 0, 0x83, 8, 0]),
            RX,
            ACK,
            CRC,
        ])
        .await;
        let mut buffer = [0; MAX_FRAME_BYTES];
        for _ in 0..2 {
            let report = port.poll(&mut buffer, || 101).await.unwrap();
            assert!(report.received.is_none() && report.rx_pending);
            assert_eq!(report.tx, Tx::Waiting);
        }
        let report = port.poll(&mut buffer, || 102).await.unwrap();
        assert_eq!(report.tx, Tx::Acknowledged { at_ms: 102 });
        assert!(port.into_device().into_inner().0.is_empty());
    });
}

#[test]
fn invalid_chunk_number_does_not_excuse_bad_crc_or_missing_ndo() {
    use fusb302_pd::FrameError;
    run(async {
        for (script, expected) in [
            (
                &[
                    Read(0x3e, &[0, 1, 0x83, 8, 0x10]),
                    RX,
                    Read(0x43, &[0xe0, 0x81, 0x90]),
                    Read(0x43, &[0, 0xd4]),
                    Read(0x43, &[0, 0, 0x23, 0xdc, 0xa8, 0x3f]),
                ][..],
                FrameError::Crc,
            ),
            (
                &[
                    Read(0x3e, &[0, 1, 0x83, 8, 0x10]),
                    RX,
                    Read(0x43, &[0xe0, 0x81, 0x80]),
                    Read(0x43, &[0, 0xd4]),
                ][..],
                FrameError::InvalidLength,
            ),
        ] {
            let mut port = session(script);
            assert!(matches!(
                port.poll(&mut [0; MAX_FRAME_BYTES], || 0).await,
                Err(Error::Frame(e)) if e == expected
            ));
            assert!(port.halted());
            assert!(port.into_device().into_inner().0.is_empty());
        }
    });
}
