//! Exercise the pd-phy boundary using the same FIFO scripts.
use super::*;
use fusb302_pd::transport::{Platform, Sink};
use pd_phy::{Phy, RxError, SinkPhy, Sop as AddressType, TxError, TxMode};

#[derive(Default)]
struct Host {
    ms: u64,
    suspend: bool,
    stopped: bool,
    measured: Option<bool>,
    clock: Option<std::rc::Rc<core::cell::Cell<u64>>>,
    embassy: bool,
}

impl Platform for Host {
    fn now(&self) -> pd_phy::Instant {
        if self.embassy {
            pd_phy::Instant::now()
        } else {
            pd_phy::Instant::from_millis(self.clock.as_ref().map_or(self.ms, |clock| clock.get()))
        }
    }

    async fn wait(&mut self) {
        if self.suspend {
            core::future::pending::<()>().await;
        }
        self.ms += 1;
        if let Some(clock) = &self.clock {
            clock.set(clock.get() + 1);
        }
    }

    fn vbus_matches(&self, status: Status, present: bool) -> bool {
        self.vbus_present(status) == present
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
const CONFIG: Step = Read(2, &[7, 0x25, 0x26, 0, 4, 0, 2, 5, 0, 15]);
pub(super) const RECOVER: &[Step] = &[
    CONFIG,
    Write(&[0x0c, 2]),
    Write(&[6, 0x44]),
    Write(&[7, 4]),
    RETRIES,
    CONFIG,
    IDLE,
];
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
        pin!(port.phy()).wait_for_vbus(true).await.unwrap();
        let mut buf = [0xff; 7];
        assert_eq!(pin!(port.phy()).receive(&mut buf).await.unwrap().len, 6);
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
        pin!(port.phy()).wait_for_vbus(true).await.unwrap();
        assert!(matches!(
            pin!(port.phy())
                .transmit(AddressType::Sop, MESSAGE, TxMode::StartAms)
                .await,
            Err(TxError::Deferred)
        ));
        pin!(port.phy())
            .transmit(AddressType::Sop, MESSAGE, TxMode::StartAms)
            .await
            .unwrap();
        assert!(port.into_parts().0.into_inner().0.is_empty());

        let mut port = Sink::new(
            session(&[IDLE, RETRIES, VERIFY, ALLOW]).into_device(),
            Host {
                measured: Some(false),
                ..Host::default()
            },
        );
        assert!(matches!(
            pin!(port.phy())
                .transmit(AddressType::Sop, MESSAGE, TxMode::StartAms)
                .await,
            Err(TxError::Deferred)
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
            pin!(port.phy())
                .transmit(AddressType::Sop, MESSAGE, TxMode::StartAms)
                .await,
            Err(TxError::Discarded)
        ));
        assert!(!port.halted());
        assert_eq!(port.take_flags()[2], 0x12);
        let mut buf = [0; 2];
        assert_eq!(pin!(port.phy()).receive(&mut buf).await.unwrap().len, 2);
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
        let ack = pin!(port.phy())
            .transmit(AddressType::Sop, MESSAGE, TxMode::StartAms)
            .await
            .unwrap();
        assert_eq!(ack.as_millis(), 0);
        assert!(matches!(
            pin!(port.phy())
                .transmit(AddressType::Sop, MESSAGE, TxMode::StartAms)
                .await,
            Err(TxError::Discarded)
        ));
        let mut buf = [0; 6];
        let first = pin!(port.phy()).receive(&mut buf).await.unwrap();
        assert_eq!((first.len, first.acknowledged_at.as_millis()), (2, 1));
        assert_eq!(buf[..2], [0x83, 1]);
        let second = pin!(port.phy()).receive(&mut buf).await.unwrap();
        assert_eq!((second.len, second.acknowledged_at.as_millis()), (6, 2));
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
            pin!(port.phy())
                .transmit(AddressType::Sop, MESSAGE, TxMode::StartAms)
                .await,
            Err(TxError::Deferred)
        ));
        assert!(matches!(
            pin!(port.phy())
                .transmit(AddressType::Sop, MESSAGE, TxMode::StartAms)
                .await,
            Err(TxError::NoGoodCrc)
        ));
        assert!(!port.halted());
        assert!(port.into_parts().0.into_inner().0.is_empty());
    });
}

#[test]
fn recovered_pre_write_fault_defers_ams_but_not_an_already_submitted_packet() {
    run(async {
        let fault = Read(0x3e, &[0, 0, 0x83, 0x29, 0]);
        let script = [
            &[fault][..],
            RECOVER,
            &[IDLE, RETRIES, VERIFY, Read(0x40, &[0x83, 0x29])],
            RECOVER,
            &[IDLE, RETRIES, VERIFY, ALLOW, SEND, fault],
            RECOVER,
        ]
        .concat();
        let mut port = sink(&script);
        {
            let mut phy = pin!(port.phy());
            for _ in 0..2 {
                assert!(matches!(
                    phy.transmit(AddressType::Sop, MESSAGE, TxMode::StartAms)
                        .await,
                    Err(TxError::Deferred)
                ));
            }
            assert!(matches!(
                phy.transmit(AddressType::Sop, MESSAGE, TxMode::StartAms)
                    .await,
                Err(TxError::NoGoodCrc)
            ));
        }
        assert!(!port.halted() && port.into_parts().0.into_inner().0.is_empty());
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
            pin!(port.phy())
                .transmit(AddressType::Sop, MESSAGE, TxMode::StartAms)
                .await,
            Err(TxError::Discarded)
        ));
        let mut buf = [0; 2];
        assert_eq!(pin!(port.phy()).receive(&mut buf).await.unwrap().len, 2);
        assert_eq!(buf, [0x8d, 1]);
    });
}

#[test]
fn idle_cancellation_is_safe_but_submitted_tx_cannot_be_replayed() {
    run(async {
        let script = [
            &[IDLE, IDLE, RETRIES, VERIFY, ALLOW, SEND, IDLE][..],
            RECOVER,
            &[ALLOW],
        ]
        .concat();
        let mut port = Sink::new(
            session(&script).into_device(),
            Host {
                suspend: true,
                ..Host::default()
            },
        );
        let mut cx = Context::from_waker(Waker::noop());
        let mut buf = [0; 2];
        assert!(
            pin!(pin!(port.phy()).receive(&mut buf))
                .poll(&mut cx)
                .is_pending()
        );
        assert!(!port.halted());
        assert!(
            pin!(pin!(port.phy()).transmit(AddressType::Sop, MESSAGE, TxMode::StartAms))
                .poll(&mut cx)
                .is_pending()
        );
        assert!(port.halted());
        assert!(pin!(port.phy()).sink_tx_ok().await.unwrap());
        let (device, host) = port.into_parts();
        assert!(!host.stopped && device.into_inner().0.is_empty());
    });
}

#[test]
fn peer_reset_and_unexpected_address_recover_without_replaying_rx() {
    run(async {
        let mut buf = [0; 2];
        let script = [&[Read(0x3e, &[1, 0, 0x83, 0x28, 0])][..], RECOVER].concat();
        let mut port = sink(&script);
        assert!(matches!(
            pin!(port.phy()).receive(&mut buf).await,
            Err(RxError::HardReset)
        ));
        assert!(!port.halted());
        let script = [
            &[COMPLETE, RX, Read(0x43, &[0xc0, 0x83, 1]), ACCEPT_CRC][..],
            RECOVER,
            &[COMPLETE, RX, ACCEPT, ACCEPT_CRC],
        ]
        .concat();
        let mut port = sink(&script);
        assert_eq!(pin!(port.phy()).receive(&mut buf).await.unwrap().len, 2);
        assert!(!port.halted());
        assert_eq!(buf, [0x83, 1]);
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
            script.extend_from_slice(RECOVER);
            let mut port = sink(&script);
            pin!(port.phy()).transmit_hard_reset().await.unwrap();
            assert!(!port.halted());
            let (device, host) = port.into_parts();
            assert_eq!(host.ms, expected_ms as u64);
            assert!(device.into_inner().0.is_empty());
        }
        let mut script = COMMAND.to_vec();
        script.push(Read(0x3e, &[9, 0, 0x83, 0x28, 0]));
        script.extend_from_slice(RECOVER);
        let mut port = sink(&script);
        assert!(matches!(
            pin!(port.phy()).transmit_hard_reset().await,
            Err(TxError::HardReset)
        ));
        assert_eq!(port.take_flags(), [9, 0, 0]);
        let script = [&[Read(0x3e, &[8, 0, 0x83, 0x28, 0])][..], RECOVER].concat();
        let mut port = sink(&script);
        assert!(matches!(
            pin!(port.phy()).transmit_hard_reset().await,
            Err(TxError::NoGoodCrc)
        ));
        assert!(!port.halted());
        let mut script = COMMAND.to_vec();
        script.push(Read(0x3e, &[8, 0, 0x83, 0x28, 0]));
        script.extend_from_slice(&RECOVER[..5]);
        script.push(Read(2, &[7, 0x25, 0x26, 0, 4, 0, 2, 7, 0, 15]));
        let mut port = sink(&script);
        assert!(matches!(
            pin!(port.phy()).transmit_hard_reset().await,
            Err(TxError::Phy(Error::RecoveryIncomplete))
        ));
        assert!(port.halted() && port.into_parts().1.stopped);
    });
}

#[test]
fn timer_cancelling_receive_mid_fifo_does_not_lose_or_replay_a_frame() {
    run(async {
        let mut port = sink(&[COMPLETE, RX, ACCEPT, Yield, ACCEPT_CRC]);
        {
            let mut phy = pin!(port.phy());
            let mut cx = Context::from_waker(Waker::noop());
            assert!(pin!(phy.receive(&mut [0; 2])).poll(&mut cx).is_pending());
            // A competing send must finish the abandoned read before deciding.
            assert!(matches!(
                phy.transmit(AddressType::Sop, MESSAGE, TxMode::Normal)
                    .await,
                Err(TxError::Discarded)
            ));
            let mut buf = [0; 2];
            assert_eq!(phy.receive(&mut buf).await.unwrap().sop, AddressType::Sop);
            assert_eq!(buf, [0x83, 1]);
        }
        assert!(!port.halted());
        assert!(port.into_parts().0.into_inner().0.is_empty());
    });
}

#[test]
fn phy_checks_rp_and_vbus_and_rejects_cable_bypass() {
    run(async {
        let mut port = sink(&[Read(0x40, &[0, 0x28]), Read(0x40, &[0x82, 0x28]), ALLOW]);
        let mut phy = pin!(port.phy());
        phy.wait_for_vbus(false).await.unwrap();
        assert!(!phy.sink_tx_ok().await.unwrap());
        assert!(phy.sink_tx_ok().await.unwrap());
        for address in [AddressType::SopPrime, AddressType::SopDoublePrime] {
            assert!(matches!(
                phy.transmit(address, MESSAGE, TxMode::Normal).await,
                Err(TxError::InvalidFrame)
            ));
        }
        assert!(matches!(
            phy.transmit(AddressType::Sop, &[0], TxMode::Normal).await,
            Err(TxError::InvalidFrame)
        ));
    });
}

#[test]
fn bus_errors_are_terminal_and_never_replay_a_possibly_executed_write() {
    run(async {
        let mut port = sink(&[IDLE, RETRIES, VERIFY, ALLOW, Fail]);
        assert!(matches!(
            pin!(port.phy())
                .transmit(AddressType::Sop, MESSAGE, TxMode::Normal)
                .await,
            Err(TxError::Phy(Error::Bus(ErrorKind::Bus)))
        ));
        assert!(port.halted() && port.into_parts().1.stopped);

        let mut port = sink(&[COMPLETE, RX, Fail]);
        assert!(matches!(
            pin!(port.phy()).receive(&mut [0; 30]).await,
            Err(RxError::Phy(Error::Bus(ErrorKind::Bus)))
        ));
        assert!(port.halted() && port.into_parts().1.stopped);
    });
}

#[test]
fn status_fault_and_cancelled_reset_are_not_fatal() {
    run(async {
        let script = [
            &[Read(0x40, &[0x83, 0x29])][..],
            RECOVER,
            &[ALLOW, Yield, Read(0x3e, &[1, 0, 0x83, 0x28, 0])],
            RECOVER,
        ]
        .concat();
        let mut port = sink(&script);
        let mut phy = pin!(port.phy());
        assert!(!phy.sink_tx_ok().await.unwrap());
        assert!(phy.sink_tx_ok().await.unwrap());
        let mut buf = [0; 30];
        assert!(
            pin!(phy.receive(&mut buf))
                .poll(&mut Context::from_waker(Waker::noop()))
                .is_pending()
        );
        assert!(!phy.sink_tx_ok().await.unwrap());
        assert!(matches!(
            phy.receive(&mut buf).await,
            Err(RxError::HardReset)
        ));
    });
}

#[test]
fn undersized_read_can_be_cancelled_and_retried_without_dropping_sop() {
    run(async {
        let mut port = sink(&[COMPLETE, RX, ACCEPT, ACCEPT_CRC]);
        let mut phy = pin!(port.phy());
        assert!(
            pin!(phy.receive(&mut [0]))
                .poll(&mut Context::from_waker(Waker::noop()))
                .is_pending()
        );
        let mut buf = [0; 2];
        assert_eq!(phy.receive(&mut buf).await.unwrap().len, 2);
        assert_eq!(buf, [0x83, 1]);
    });
}

#[test]
fn normal_response_displaced_by_rx_delivers_the_verified_frame() {
    run(async {
        let mut port = sink(&[IDLE, RETRIES, VERIFY, RX, COMPLETE, RX, ACCEPT, ACCEPT_CRC]);
        let mut phy = pin!(port.phy());
        assert!(matches!(
            phy.transmit(AddressType::Sop, MESSAGE, TxMode::Normal)
                .await,
            Err(TxError::Discarded)
        ));
        let mut buf = [0; 2];
        assert_eq!(phy.receive(&mut buf).await.unwrap().len, 2);
        assert_eq!(buf, [0x83, 1]);
    });
}

#[test]
fn pd_sink_negotiates_fixed_contract_through_the_fifo() {
    fixed_contract(None);
}

#[test]
fn pd_sink_rechecks_activity_and_submits_the_same_request_once() {
    fixed_contract(Some(Read(0x40, &[0xc3, 0x28])));
}

#[test]
fn a_late_reply_still_goes_out_until_the_peer_may_have_given_up() {
    // Get_Sink_Cap at 0 ms; Reject must start before 18 ms, including
    // processing, activity backoff and bus acquisition. Never submit twice.
    const GET: &[Step] = &[
        COMPLETE,
        RX,
        Read(0x43, &[0xe0, 0xa8, 1]),
        Read(0x43, &[0x88, 0x14, 0, 0x50]),
    ];
    const REJECT: Step = Write(&[
        0x43, 0x12, 0x12, 0x12, 0x13, 0x82, 0x84, 0, 0xff, 0x14, 0xfe, 0xa1,
    ]);
    run(async {
        for delay in [16, 17, 18, 25] {
            let mut script = GET.to_vec();
            if delay < 18 {
                script.extend([IDLE, RETRIES, VERIFY, Read(0x40, &[0xc3, 0x28])]);
            }
            if delay == 16 {
                script.extend([
                    IDLE,
                    RETRIES,
                    VERIFY,
                    ALLOW,
                    REJECT,
                    Read(0x3e, &[4, 0, 0x83, 8, 0x10]),
                    RX,
                    ACK,
                    CRC,
                ]);
            }
            let clock = std::rc::Rc::new(core::cell::Cell::new(0));
            let mut port = Sink::new(
                session(&script).into_device(),
                Host {
                    clock: Some(clock.clone()),
                    ..Host::default()
                },
            );
            {
                let mut phy = pin!(port.phy());
                phy.receive(&mut [0; 30]).await.unwrap();
                clock.set(delay);
                let result = phy
                    .transmit(AddressType::Sop, &[0x84, 0], TxMode::Normal)
                    .await;
                if delay == 16 {
                    assert_eq!(result.unwrap().as_millis(), 17);
                } else {
                    assert!(matches!(result, Err(TxError::NoGoodCrc)));
                }
            }
            assert!(!port.halted() && port.into_parts().0.into_inner().0.is_empty());
        }
        let script = [GET, &[IDLE, RETRIES, VERIFY, Yield, ALLOW]].concat();
        let clock = std::rc::Rc::new(core::cell::Cell::new(0));
        let mut port = Sink::new(
            session(&script).into_device(),
            Host {
                clock: Some(clock.clone()),
                ..Host::default()
            },
        );
        let mut phy = pin!(port.phy());
        phy.receive(&mut [0; 30]).await.unwrap();
        clock.set(17);
        let mut tx = pin!(phy.transmit(AddressType::Sop, &[0x84, 0], TxMode::Normal));
        assert!(
            tx.as_mut()
                .poll(&mut Context::from_waker(Waker::noop()))
                .is_pending()
        );
        clock.set(18);
        assert!(matches!(tx.await, Err(TxError::NoGoodCrc)));
    });
}

#[test]
fn ignored_pd2_ping_does_not_spend_the_next_initiators_message_id() {
    run(async {
        let clock = std::rc::Rc::new(core::cell::Cell::new(0));
        let mut port = Sink::new(
            session(&[
                COMPLETE,
                RX,
                Read(0x43, &[0xe0, 0x65, 1]),
                Read(0x43, &[0x8b, 0xbd, 0x54, 0x2e]),
                IDLE,
                Write(&[9, 7]),
                Read(9, &[7]),
                ALLOW,
                Write(&[
                    0x43, 0x12, 0x12, 0x12, 0x13, 0x82, 0x47, 0, 0xff, 0x14, 0xfe, 0xa1,
                ]),
                Read(0x3e, &[4, 0, 0x83, 8, 0x10]),
                RX,
                ACK,
                CRC,
            ])
            .into_device(),
            Host {
                clock: Some(clock.clone()),
                ..Host::default()
            },
        );
        {
            let mut phy = pin!(port.phy());
            phy.receive(&mut [0; 30]).await.unwrap();
            clock.set(100);
            phy.transmit(AddressType::Sop, &[0x47, 0], TxMode::Normal)
                .await
                .unwrap();
        }
        assert!(port.into_parts().0.into_inner().0.is_empty());
    });
}

#[test]
fn pd2_sink_capabilities_complete_the_query_before_a_later_initiation() {
    run(async {
        let clock = std::rc::Rc::new(core::cell::Cell::new(0));
        let mut port = Sink::new(
            session(&[
                // Get_Sink_Cap ID 0 and its GoodCRC.
                IDLE,
                Write(&[9, 7]),
                Read(9, &[7]),
                ALLOW,
                Write(&[
                    0x43, 0x12, 0x12, 0x12, 0x13, 0x82, 0x48, 0, 0xff, 0x14, 0xfe, 0xa1,
                ]),
                Read(0x3e, &[4, 0, 0x83, 8, 0x10]),
                RX,
                ACK,
                CRC,
                // One fixed sink PDO: 5 V at 3 A.
                COMPLETE,
                RX,
                Read(0x43, &[0xe0, 0x64, 0x11]),
                Read(0x43, &[0x2c, 0x91, 1, 0, 0xdd, 0xa1, 0x09, 0x70]),
                // Get_Source_Cap ID 1, not a response to the sink PDO.
                IDLE,
                Write(&[9, 7]),
                Read(9, &[7]),
                ALLOW,
                Write(&[
                    0x43, 0x12, 0x12, 0x12, 0x13, 0x82, 0x47, 2, 0xff, 0x14, 0xfe, 0xa1,
                ]),
                Read(0x3e, &[4, 0, 0x83, 8, 0x10]),
                RX,
                Read(0x43, &[0xe0, 0x61, 3]),
                Read(0x43, &[0xa3, 0x19, 0x36, 0xa4]),
            ])
            .into_device(),
            Host {
                clock: Some(clock.clone()),
                ..Host::default()
            },
        );
        {
            let mut phy = pin!(port.phy());
            phy.transmit(AddressType::Sop, &[0x48, 0], TxMode::Normal)
                .await
                .unwrap();
            let mut buf = [0; 30];
            let rx = phy.receive(&mut buf).await.unwrap();
            assert_eq!(&buf[..rx.len], &[0x64, 0x11, 0x2c, 0x91, 1, 0]);
            clock.set(100);
            phy.transmit(AddressType::Sop, &[0x47, 2], TxMode::Normal)
                .await
                .unwrap();
        }
        assert!(port.into_parts().0.into_inner().0.is_empty());
    });
}

#[test]
fn a_terminal_control_reply_does_not_expire_a_later_normal_initiation() {
    run(async {
        let clock = std::rc::Rc::new(core::cell::Cell::new(0));
        let mut port = Sink::new(
            session(&[
                COMPLETE,
                RX,
                ACCEPT,
                ACCEPT_CRC,
                IDLE,
                RETRIES,
                VERIFY,
                ALLOW,
                SEND,
                Read(0x3e, &[4, 0, 0x83, 8, 0x10]),
                RX,
                ACK,
                CRC,
            ])
            .into_device(),
            Host {
                clock: Some(clock.clone()),
                ..Host::default()
            },
        );
        let mut phy = pin!(port.phy());
        phy.receive(&mut [0; 30]).await.unwrap();
        clock.set(100);
        phy.transmit(AddressType::Sop, MESSAGE, TxMode::Normal)
            .await
            .unwrap();
    });
}

#[test]
fn repeated_bad_peer_frames_do_not_classify_a_verified_chip_as_broken() {
    run(async {
        let bad = [COMPLETE, RX, ACCEPT, Read(0x43, &[0, 0, 0, 0])];
        let mut script = [&bad[..], RECOVER].concat().repeat(12);
        script.extend([COMPLETE, RX, ACCEPT, ACCEPT_CRC]);
        let mut port = sink(&script);
        let mut buf = [0; 2];
        pin!(port.phy()).receive(&mut buf).await.unwrap();
        assert_eq!(buf, [0x83, 1]);
        assert!(!port.halted() && port.into_parts().0.into_inner().0.is_empty());
    });
}

#[test]
fn recovery_keeps_a_packet_that_arrives_after_the_flush() {
    run(async {
        // The peer repeats its packet while a collision is cleaned up. A Hard
        // Reset in the same interrupt read makes that packet obsolete.
        const COLLISION: Step = Read(0x3e, &[0, 0, 0x83, 0x28, 2]);
        let recover = |last| [&[COLLISION][..], &RECOVER[..RECOVER.len() - 1], &[last]].concat();
        let mut script = recover(Read(0x3e, &[0, 1, 0x83, 8, 0x10]));
        script.extend([MORE, RX, ACCEPT, ACCEPT_CRC]);
        script.extend(recover(Read(0x3e, &[1, 1, 0x83, 8, 0x10])));
        script.extend([Read(7, &[0]), Write(&[7, 4])]);
        let mut port = sink(&script);
        {
            let mut phy = pin!(port.phy());
            let mut buf = [0; 30];
            assert_eq!(phy.receive(&mut buf).await.unwrap().len, 2);
            assert_eq!(buf[..2], [0x83, 1]);
            assert!(matches!(
                phy.receive(&mut buf).await,
                Err(RxError::HardReset)
            ));
        }
        assert!(!port.halted() && port.into_parts().0.into_inner().0.is_empty());
    });
}

#[test]
fn recovery_accepts_the_source_power_role() {
    run(async {
        // As for a sink that answers as the cable plug: the bit is Cable Plug on SOP′.
        const PLUG: Step = Read(2, &[7, 0xa5, 0x26, 0, 4, 0, 2, 5, 0, 15]);
        let mut script = vec![Read(0x3e, &[0, 0, 0x83, 0x28, 2]), PLUG];
        script.extend_from_slice(&RECOVER[1..5]);
        script.extend([PLUG, COMPLETE, MORE, RX, ACCEPT, ACCEPT_CRC]);
        let mut port = sink(&script);
        let mut buf = [0; 30];
        assert_eq!(pin!(port.phy()).receive(&mut buf).await.unwrap().len, 2);
        assert!(!port.halted() && port.into_parts().0.into_inner().0.is_empty());
    });
}

#[test]
fn response_expiry_or_power_loss_is_not_a_phantom_rx_or_a_halt() {
    run(async {
        for (status, attempts, elapsed) in [
            (Read(0x40, &[0xc3, 0x28]), 11, 10),
            (Read(0x40, &[3, 0x28]), 1, 0),
        ] {
            let script = [IDLE, RETRIES, VERIFY, status].repeat(attempts);
            let mut port = sink(&script);
            assert!(matches!(
                pin!(port.phy())
                    .transmit(AddressType::Sop, MESSAGE, TxMode::Normal)
                    .await,
                Err(TxError::NoGoodCrc)
            ));
            assert!(!port.halted());
            let (dev, host) = port.into_parts();
            assert!(dev.into_inner().0.is_empty());
            assert_eq!(host.ms, elapsed);
        }
    });
}

#[test]
fn comparator_programs_and_verifies_mdac_and_rechecks_both_edges() {
    use fusb302_driver::cc::Dac;
    use fusb302_pd::arbitration::SinkTx;
    run(async {
        const HIGH: Step = Read(0x40, &[0xa2, 0x28]);
        const LOW: Step = Read(0x40, &[0x82, 0x28]);
        let mut port = sink(&[
            Read(8, &[2]),
            Read(2, &[7, 0x25, 0x26]),
            Write(&[4, 0x1a]),
            Read(4, &[0x1a]),
            LOW,
            HIGH,
            IDLE,
            RETRIES,
            VERIFY,
            LOW,
            HIGH,
            IDLE,
            RETRIES,
            VERIFY,
            HIGH,
            SEND,
            Read(0x3e, &[4, 0, 0x83, 8, 0x10]),
            RX,
            ACK,
            CRC,
        ]);
        port.configure_sink_tx(SinkTx::comparator(Dac::new(0x1a).unwrap(), false))
            .await
            .unwrap();
        {
            let mut phy = pin!(port.phy());
            assert!(!phy.sink_tx_ok().await.unwrap());
            assert!(phy.sink_tx_ok().await.unwrap());
            assert!(matches!(
                phy.transmit(AddressType::Sop, MESSAGE, TxMode::StartAms)
                    .await,
                Err(TxError::Deferred)
            ));
            assert!(phy.sink_tx_ok().await.unwrap());
            phy.transmit(AddressType::Sop, MESSAGE, TxMode::StartAms)
                .await
                .unwrap();
        }
        assert!(port.into_parts().0.into_inner().0.is_empty());
    });
}

#[test]
fn stale_permission_needs_a_quiet_interval_and_survives_neither_rx_nor_activity() {
    use fusb302_pd::arbitration::SinkTx;
    const NG: Step = Read(0x40, &[0x82, 0x28]);
    run(async {
        const QUIET: Step = Read(0x3e, &[0, 0, 0x82, 0x28, 0]);
        for (irq, gate, ok) in [
            (QUIET, NG, true),
            (QUIET, Read(0x40, &[0xc2, 0x28]), false),
            (IDLE, NG, false), // changed to SinkTxOK between readings
            (Read(0x3e, &[0, 0, 0x82, 0x28, 0x40]), NG, false), // I_ACTIVITY
        ] {
            let clock = std::rc::Rc::new(core::cell::Cell::new(0));
            let mut script = vec![NG, NG, NG, irq, RETRIES, VERIFY, gate];
            if ok {
                script.extend([SEND, Read(0x3e, &[4, 0, 0x83, 8, 0x10]), RX, ACK, CRC]);
            }
            script.push(NG);
            let mut port = Sink::new(
                session(&script).into_device(),
                Host {
                    clock: Some(clock.clone()),
                    ..Host::default()
                },
            );
            port.configure_sink_tx(SinkTx::standard(true))
                .await
                .unwrap();
            {
                let mut phy = pin!(port.phy());
                assert!(!phy.sink_tx_ok().await.unwrap());
                clock.set(99);
                assert!(!phy.sink_tx_ok().await.unwrap());
                clock.set(100);
                assert!(phy.sink_tx_ok().await.unwrap());
                let result = phy
                    .transmit(AddressType::Sop, MESSAGE, TxMode::StartAms)
                    .await;
                assert_eq!(result.is_ok(), ok);
                assert!(!phy.sink_tx_ok().await.unwrap());
            }
            assert!(port.into_parts().0.into_inner().0.is_empty());
        }
    });
}

fn fixed_contract(refused: Option<Step>) {
    use core::cell::Cell;
    use critical_section as _;
    use pd_message::{
        pdo::{SinkFixed, SinkPdo},
        status::SinkCapsExtended,
        units::{Milliamps, Millivolts},
    };
    use pd_sink::{Capabilities, Config, Event, Policy, Request};

    struct Load<'a>(&'a Cell<Option<Event>>);
    impl Policy for Load<'_> {
        fn select(&mut self, source: &Capabilities) -> Option<Request> {
            source.highest_fixed(Millivolts(5000)..=Millivolts(5000), Milliamps(2000), false)
        }
        fn event(&mut self, event: Event) {
            self.0.set(Some(event));
        }
    }

    let setup = [
        ALLOW,
        // Source_Capabilities: fixed 5 V / 3 A, source DFP, ID 0.
        COMPLETE,
        RX,
        Read(0x43, &[0xe0, 0xa1, 0x11]),
        Read(0x43, &[0x2c, 0x91, 1, 0, 0xda, 0x2e, 0x2c, 0x31]),
        // Request is a response: Rp need not advertise SinkTxOK.
        IDLE,
        RETRIES,
        VERIFY,
        refused.unwrap_or(Read(0x40, &[0x82, 0x28])),
    ];
    let mut script = setup.to_vec();
    if refused.is_some() {
        script.extend([IDLE, RETRIES, VERIFY, Read(0x40, &[0x82, 0x28])]);
    }
    script.extend([
        Write(&[
            0x43, 0x12, 0x12, 0x12, 0x13, 0x86, 0x82, 0x10, 0xc8, 0x20, 0x03, 0x10, 0xff, 0x14,
            0xfe, 0xa1,
        ]),
        Read(0x3e, &[4, 0, 0x83, 8, 0x10]),
        RX,
        ACK,
        CRC,
        // Accept (ID 1) must not authorize the load before PS_RDY (ID 2).
        COMPLETE,
        RX,
        Read(0x43, &[0xe0, 0xa3, 3]),
        Read(0x43, &[0x6f, 0xac, 0xfa, 0x5d]),
        Yield,
        COMPLETE,
        RX,
        Read(0x43, &[0xe0, 0xa6, 5]),
        Read(0x43, &[0x1f, 0xfd, 0xee, 0xc9]),
        Suspend,
    ]);
    let mut port = Sink::new(
        session(&script).into_device(),
        Host {
            embassy: true,
            ..Host::default()
        },
    );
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
    let event = Cell::new(None);
    let mut policy = Load(&event);
    {
        let mut phy = pin!(port.phy());
        let mut engine = pin!(pd_sink::run(&mut phy, &mut policy, config));
        let mut cx = Context::from_waker(Waker::noop());
        assert!(engine.as_mut().poll(&mut cx).is_pending());
        let Some(Event::Transition { request, .. }) = event.take() else {
            panic!("expected transition on Accept");
        };
        assert_eq!(request.voltage(), Some(Millivolts(5000)));
        assert_eq!(request.current(), Some(Milliamps(2000)));
        assert!(engine.as_mut().poll(&mut cx).is_pending());
        assert_eq!(event.get(), Some(Event::Contract(request)));
    }
    let (device, host) = port.into_parts();
    assert!(!host.stopped);
    assert!(device.into_inner().0.is_empty());
}
