//! Exclusive Discover Identity handoff outside the SOP policy engine.
use super::*;
use fusb302_pd::transport::{CableError, CableStatus};
use fusb302_pd::transport::{CableQuery, CableReply, CableStart, Platform, Sink};
use pd_phy::Phy;
const VDM_RESPONSE_MS: u64 = 50;

#[path = "cable/queries.rs"]
mod queries;

#[test]
fn inspection_never_powers_the_measured_pin_or_restores_vconn() {
    use fusb302_driver::cc::Cc;
    use fusb302_pd::cable::inspection_baseline;

    // DS Table 18: MEAS on the active pin, VCONN on the other; restore both Rd.
    for (active, allowed, restore) in [(Cc::Cc1, 0x24, 0x07), (Cc::Cc2, 0x18, 0x0b)] {
        for route in 0..=u8::MAX {
            assert_eq!(
                inspection_baseline(active, route),
                (route == allowed).then_some(restore)
            );
        }
    }
}

struct Host {
    start: Option<CableStart>,
    ms: u64,
    suspend: bool,
    query_until_ms: u64,
}

impl Platform for Host {
    fn now(&self) -> pd_phy::Instant {
        pd_phy::Instant::from_millis(self.ms)
    }
    async fn wait(&mut self) {
        if self.suspend {
            core::future::pending::<()>().await;
        }
        self.ms += 1;
    }
    fn vbus_matches(&self, _: fusb302_driver::Status, _: bool) -> bool {
        panic!("no VBUS wait")
    }
    fn on_halt(&mut self) {}
    fn allow_cable_query(&self, _: CableQuery) -> bool {
        self.ms < self.query_until_ms
    }
    fn cable_ready(&self) -> Option<CableStart> {
        self.start
    }
}

fn sink(script: &[Step], start: CableStart) -> Sink<Bus<'_>, Host> {
    Sink::new(
        session(script).into_device(),
        Host {
            start: Some(start),
            query_until_ms: u64::MAX,
            ms: 0,
            suspend: false,
        },
    )
}

// DS Tables 18–19, 22–25, 27. CC1 sink/DFP with existing VCONN on CC2.
// Only ENSOP1 and retry settings may change.
const SETUP: &[Step] = &[
    Read(1, &[0x91, 0x25, 0x35]),
    Read(6, &[4, 0, 2, 5, 0, 15]),
    Read(0x0e, &[0, 0]),
    ALLOW,
    Write(&[7, 1]),
    Read(7, &[1]),
];
const OFF: &[Step] = &[Write(&[7, 0]), Read(7, &[0])];
const START: &[Step] = &[IDLE, RETRIES, VERIFY, ALLOW];
// DS Table 41; PD Tables 6.2, 6.33: SOP′ Sync-1,1,3,3; port ID 0.
const IDENTITY: Step = Write(&[
    0x43, 0x12, 0x12, 0x1b, 0x1b, 0x86, 0x8f, 0x10, 1, 0xa8, 0, 0xff, 0xff, 0x14, 0xfe, 0xa1,
]);
// CRCs from Python zlib.crc32 over PD header + objects.
const SENT: Step = Read(0x3e, &[4, 0, 0x83, 8, 0x10]);
const RECEIVED: Step = Read(0x3e, &[0, 1, 0x83, 8, 0x10]);
const ACK0: &[Step] = &[
    RX,
    Read(0x43, &[0xc0, 0x81, 1]),
    Read(0x43, &[0x63, 0x8b, 0x46, 0x14]),
];

#[test]
fn early_identity_survives_late_sent_and_never_changes_partner_ids() {
    run(async {
        let script = [
            SETUP,
            START,
            &[IDENTITY, Read(0x3e, &[0, 0, 0x83, 8, 0x10])],
            ACK0,
            &[
                RECEIVED,
                RX,
                Read(0x43, &[0xc0, 0x8f, 0x51]),
                Read(
                    0x43,
                    &[
                        0x41, 0xa8, 0, 0xff, 0x34, 0x12, 0, 0x18, 0x10, 0x32, 0x54, 0x76, 0, 1,
                        0x34, 0x12, 0x40, 0x20, 8, 0, 0x4a, 0xe5, 0x3d, 0xc6,
                    ],
                ),
                Read(0x3e, &[4, 0, 0x83, 0x28, 0]),
                ALLOW,
            ],
            OFF,
            &[VERIFY],
        ]
        .concat();
        let mut port = sink(&script, CableStart::Fresh);
        let report = port.discover_cable(6, Some(3)).await.unwrap();
        assert_eq!(report.status, CableStatus::Identity);
        assert_eq!((report.next_tx_id, report.last_rx_id), (6, Some(3)));
        assert_eq!(
            (report.count, report.revision, report.objects[1]),
            (5, 2, 0x18001234)
        );
        assert!(!port.halted());
        assert!(port.discover_cable(6, Some(3)).await.is_err());
        // Passive, nonmodal: no second plug or SVID discovery (Table 7.5).
        for query in [
            CableQuery::SecondStatus,
            CableQuery::Svids,
            CableQuery::Modes(1),
        ] {
            assert!(port.query_cable(query).await.is_err());
        }
        assert!(!port.halted());
        assert!(port.into_parts().0.into_inner().0.is_empty());
    });
}

// PD §§6.1.3, 7.7: synchronize at ID 0, highest supported revision.
const RESET: Step = Write(&[
    0x43, 0x12, 0x12, 0x1b, 0x1b, 0x82, 0x8d, 0, 0xff, 0x14, 0xfe, 0xa1,
]);

#[test]
fn after_swap_pd2_accept_selects_id_one_and_restores_pd3_retries() {
    const QUERY: Step = Write(&[
        0x43, 0x12, 0x12, 0x1b, 0x1b, 0x86, 0x4f, 0x12, 1, 0x80, 0, 0xff, 0xff, 0x14, 0xfe, 0xa1,
    ]);
    run(async {
        let before = [
            SETUP,
            START,
            &[RESET, SENT],
            ACK0,
            &[
                RECEIVED,
                RX,
                Read(0x43, &[0xc0, 0x43, 1]),
                Read(0x43, &[0xaf, 0x3e, 0x8a, 0xed]),
                IDLE,
                Write(&[9, 7]),
                Read(9, &[7]),
            ],
        ]
        .concat();
        let script = [
            &before[..],
            &[
                ALLOW,
                QUERY,
                SENT,
                RX,
                Read(0x43, &[0xc0, 0x81, 3]),
                Read(0x43, &[0x4f, 0xea, 0x48, 0xfa]),
                RECEIVED,
                RX,
                Read(0x43, &[0xc0, 0x4f, 0x13]),
                Read(0x43, &[0x81, 0x80, 0, 0xff, 0x1b, 0xd1, 0x5e, 0xf1]),
            ],
            OFF,
            &[RETRIES, VERIFY],
        ]
        .concat();
        let mut port = sink(&script, CableStart::AfterVconnSwap);
        let report = port.discover_cable(0, None).await.unwrap();
        assert_eq!((report.status, report.revision), (CableStatus::Nak, 1));
        assert!(port.into_parts().0.into_inner().0.is_empty());

        // Even PD2 cable traffic still needs SinkTxOK on the PD3 port.
        let script = [
            &before[..],
            &[Read(0x40, &[0x82, 0x28])],
            OFF,
            &[RETRIES, VERIFY],
        ]
        .concat();
        let mut port = sink(&script, CableStart::AfterVconnSwap);
        // Soft_Reset already went out, so this is not an unsent Deferred.
        assert_eq!(
            port.discover_cable(2, None).await.unwrap().status,
            CableStatus::Timeout
        );
        assert!(port.into_parts().0.into_inner().0.is_empty());
    });
}

#[test]
fn refuses_unauthorized_or_wrong_role_and_verifies_restore_after_defer() {
    run(async {
        let mut port = Sink::new(
            session(&[]).into_device(),
            Host {
                start: None,
                query_until_ms: 0,
                ms: 0,
                suspend: false,
            },
        );
        assert!(port.discover_cable(0, None).await.is_err());
        let mut script = SETUP[..4].to_vec();
        script[0] = Read(1, &[0x91, 0x25, 0x25]); // UFP
        let mut port = sink(&script, CableStart::Fresh);
        assert!(port.discover_cable(0, None).await.is_err());
        assert!(port.halted());
        for (verify, fail) in [(VERIFY, false), (Read(9, &[7]), true)] {
            let script = [
                SETUP,
                &START[..3],
                &[Read(0x40, &[0x82, 0x28])],
                OFF,
                &[verify],
            ]
            .concat();
            let mut port = sink(&script, CableStart::Fresh);
            let result = port.discover_cable(0, None).await;
            if fail {
                assert!(matches!(result, Err(CableError::Discarded)));
            } else {
                assert_eq!(result.unwrap().status, CableStatus::Deferred);
            }
            assert_eq!(port.halted(), fail);
            assert!(port.into_parts().0.into_inner().0.is_empty());
        }
    });
}

#[test]
fn stale_reply_before_ack_and_failed_synchronization_end_the_session() {
    run(async {
        let script = [
            SETUP,
            START,
            &[
                IDENTITY,
                RECEIVED,
                RX,
                Read(0x43, &[0xc0, 0x8f, 0x11]),
                Read(0x43, &[0x81, 0xa8, 0, 0xff, 0x97, 0x8b, 0x28, 0xac]),
            ],
        ]
        .concat();
        let mut port = sink(&script, CableStart::Fresh);
        assert!(port.discover_cable(0, None).await.is_err());
        assert!(port.halted());

        // DS Table 35: I_RETRYFAIL on Soft_Reset. Never send the VDM.
        let script = [
            SETUP,
            START,
            &[RESET, Read(0x3e, &[0x10, 0, 0x83, 0x28, 0])],
        ]
        .concat();
        let mut port = sink(&script, CableStart::AfterVconnSwap);
        assert!(port.discover_cable(0, None).await.is_err());
        assert!(port.halted());
    });
}

#[test]
fn partner_preempts_cable_without_being_lost_or_reported_as_unsent() {
    run(async {
        let script = [
            SETUP,
            START,
            &[IDENTITY, SENT],
            ACK0,
            &[
                RECEIVED,
                RX,
                Read(0x43, &[0xe0, 0x83, 1]),
                Read(0x43, &[0xe1, 0xe9, 0x70, 0x26]),
            ],
            OFF,
            &[VERIFY],
        ]
        .concat();
        let mut port = sink(&script, CableStart::Fresh);
        let report = port.discover_cable(1, None).await.unwrap();
        assert_eq!(report.status, CableStatus::Timeout);
        let mut buf = [0; 2];
        assert_eq!(pin!(port.phy()).receive(&mut buf).await.unwrap().len, 2);
        assert_eq!(buf, [0x83, 1]);
        assert!(port.into_parts().0.into_inner().0.is_empty());
    });
}

#[test]
fn response_timer_starts_at_goodcrc_and_cancellation_cannot_reopen_filter() {
    run(async {
        let script = [SETUP, START, &[IDENTITY, SENT], ACK0].concat();
        let mut port = Sink::new(
            session(&script).into_device(),
            Host {
                start: Some(CableStart::Fresh),
                ms: 0,
                suspend: true,
                query_until_ms: 0,
            },
        );
        assert!(
            pin!(port.discover_cable(0, None))
                .poll(&mut Context::from_waker(Waker::noop()))
                .is_pending()
        );
        assert!(port.halted());
        assert!(port.into_parts().0.into_inner().0.is_empty());

        // Delay I_TXSENT one poll. No extra millisecond for confirmation.
        let mut script = [
            SETUP,
            START,
            &[IDENTITY, Read(0x3e, &[0, 0, 0x83, 8, 0x10])],
            ACK0,
            &[Read(0x3e, &[4, 0, 0x83, 0x28, 0]), ALLOW],
        ]
        .concat();
        script.extend(core::iter::repeat_n(IDLE, VDM_RESPONSE_MS as usize - 1));
        script.extend_from_slice(OFF);
        script.push(VERIFY);
        let mut port = sink(&script, CableStart::Fresh);
        assert_eq!(
            port.discover_cable(0, None).await.unwrap().status,
            CableStatus::Timeout
        );
        let (device, host) = port.into_parts();
        assert_eq!(host.ms, VDM_RESPONSE_MS);
        assert!(device.into_inner().0.is_empty());
    });
}
