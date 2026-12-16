//! PD Tables 6.33–34, 6.43, 7.5 and §8.7.1.2. Only SOP′ discovers
//! modes. SOP″ has separate IDs and only its own reset and Status here.
//! Packet CRCs calculated independently with Python zlib.crc32.
use super::*;

// Active, modal, second controller present. SVDM 2.0, not requested 2.1.
const ACTIVE: &[Step] = &[
    RECEIVED,
    RX,
    Read(0x43, &[0xc0, 0x8f, 0x51]),
    Read(
        0x43,
        &[
            0x41, 0xa0, 0, 0xff, 0x34, 0x12, 0, 0x24, 1, 0, 0, 0, 2, 0, 0, 0, 8, 0, 0, 0, 0x92,
            0x52, 0x0f, 0x49,
        ],
    ),
];
const ACK1: &[Step] = &[
    RX,
    Read(0x43, &[0xc0, 0x81, 3]),
    Read(0x43, &[0x4f, 0xea, 0x48, 0xfa]),
];
const ACK2: &[Step] = &[
    RX,
    Read(0x43, &[0xc0, 0x81, 5]),
    Read(0x43, &[0x7a, 0x4f, 0x2b, 0x13]),
];
const SVIDS: Step = Write(&[
    0x43, 0x12, 0x12, 0x1b, 0x1b, 0x86, 0x8f, 0x12, 2, 0xa0, 0, 0xff, 0xff, 0x14, 0xfe, 0xa1,
]);
const RESTORE: &[Step] = &[Write(&[7, 0]), Read(7, &[0]), VERIFY];

fn discover_active() -> Vec<Step> {
    [SETUP, START, &[IDENTITY, SENT], ACK0, ACTIVE, RESTORE].concat()
}

#[test]
fn authorization_must_cover_the_whole_query_and_cancellation_keeps_the_session_closed() {
    run(async {
        for query_until_ms in [1, 2] {
            let mut script = discover_active();
            if query_until_ms == 2 {
                script.extend([SETUP, START, &[SVIDS, SENT], ACK1].concat());
            }
            let mut port = Sink::new(
                session(&script).into_device(),
                Host {
                    start: Some(CableStart::Fresh),
                    ms: 0,
                    suspend: false,
                    query_until_ms,
                },
            );
            port.discover_cable(0, None).await.unwrap();
            // Identity returned at 1 ms. Refusal before handoff is harmless;
            // revocation during the response wait must halt the session.
            assert!(port.query_cable(CableQuery::Svids).await.is_err());
            assert_eq!(port.halted(), query_until_ms == 2);
            assert!(port.into_parts().0.into_inner().0.is_empty());
        }

        let mut script = discover_active();
        script.extend([SETUP, START, &[SVIDS, Suspend]].concat());
        let mut port = sink(&script, CableStart::Fresh);
        port.discover_cable(0, None).await.unwrap();
        assert!(
            pin!(port.query_cable(CableQuery::Svids))
                .poll(&mut Context::from_waker(Waker::noop()))
                .is_pending()
        );
        assert!(port.halted());
        assert!(port.query_cable(CableQuery::Svids).await.is_err());
    });
}

#[test]
fn a_full_page_can_end_with_a_separate_zero_vdo_and_retires_old_modes() {
    run(async {
        // PD §8.6.2, PD2 Figure 6-9: SVIDs 1..12, then just the terminator.
        let mut script = discover_active();
        script.extend(
            [
                SETUP,
                START,
                &[SVIDS, SENT],
                ACK1,
                &[
                    RECEIVED,
                    RX,
                    Read(0x43, &[0xc0, 0x8f, 0x73]),
                    Read(
                        0x43,
                        &[
                            0x42, 0xa0, 0, 0xff, 2, 0, 1, 0, 4, 0, 3, 0, 6, 0, 5, 0, 8, 0, 7, 0,
                            10, 0, 9, 0, 12, 0, 11, 0, 0x3e, 0x69, 0x9b, 0x29,
                        ],
                    ),
                ],
                RESTORE,
                SETUP,
                START,
                &[
                    Write(&[
                        0x43, 0x12, 0x12, 0x1b, 0x1b, 0x86, 0x8f, 0x14, 2, 0xa0, 0, 0xff, 0xff,
                        0x14, 0xfe, 0xa1,
                    ]),
                    SENT,
                ],
                ACK2,
                &[
                    RECEIVED,
                    RX,
                    Read(0x43, &[0xc0, 0x8f, 0x25]),
                    Read(
                        0x43,
                        &[0x42, 0xa0, 0, 0xff, 0, 0, 0, 0, 0x64, 0x2c, 0x95, 0xda],
                    ),
                ],
                RESTORE,
            ]
            .concat(),
        );
        let mut port = sink(&script, CableStart::Fresh);
        port.discover_cable(0, None).await.unwrap();
        assert!(matches!(
            port.query_cable(CableQuery::Svids).await,
            Ok(CableReply::Svids {
                ids: [1, 2, 3, 4, 5, 6, 7, 8, 9, 10, 11, 12],
                count: 12,
                more: true
            })
        ));
        assert!(matches!(
            port.query_cable(CableQuery::Svids).await,
            Ok(CableReply::Svids {
                count: 0,
                more: false,
                ..
            })
        ));
        assert!(port.query_cable(CableQuery::Modes(12)).await.is_err());
        assert!(port.query_cable(CableQuery::Svids).await.is_err());
        assert!(port.into_parts().0.into_inner().0.is_empty());
    });
}

#[test]
fn manufacturer_info_is_chunked_and_timeout_retires_only_cable_access() {
    run(async {
        // PD Tables 6.56–57, §6.5.1.1: target and reference zero.
        let mut script = discover_active();
        script.extend(
            [
                SETUP,
                START,
                &[
                    Write(&[
                        0x43, 0x12, 0x12, 0x1b, 0x1b, 0x86, 0x86, 0x92, 2, 0x80, 0, 0, 0xff, 0x14,
                        0xfe, 0xa1,
                    ]),
                    SENT,
                ],
                ACK1,
                &[
                    RECEIVED,
                    RX,
                    Read(0x43, &[0xc0, 0x87, 0xa3]),
                    Read(0x43, &[6, 0x80]),
                    Read(
                        0x43,
                        &[0x34, 0x12, 0x78, 0x56, b'A', 0, 0x3e, 0x02, 0x10, 0xde],
                    ),
                ],
                RESTORE,
                SETUP,
                START,
                &[
                    Write(&[
                        0x43, 0x12, 0x12, 0x1b, 0x1b, 0x82, 0x92, 4, 0xff, 0x14, 0xfe, 0xa1,
                    ]),
                    SENT,
                ],
                ACK2,
                &[IDLE, ALLOW],
            ]
            .concat(),
        );
        script.extend(core::iter::repeat_n(
            IDLE,
            usbpd_traits::SENDER_RESPONSE_MS as usize - 1,
        ));
        script.extend_from_slice(RESTORE);
        let mut port = sink(&script, CableStart::Fresh);
        port.discover_cable(0, None).await.unwrap();
        assert!(matches!(
            port.query_cable(CableQuery::Manufacturer).await,
            Ok(CableReply::Manufacturer {
                vid: 0x1234,
                pid: 0x5678,
                name: [b'A', ..],
                len: 1
            })
        ));
        assert_eq!(
            port.query_cable(CableQuery::Status).await.unwrap(),
            CableReply::Timeout
        );
        assert!(port.query_cable(CableQuery::Status).await.is_err());
        assert!(!port.halted());
        assert!(port.into_parts().0.into_inner().0.is_empty());
    });
}

#[test]
fn only_the_advertised_mode_can_be_queried_and_the_version_is_retained() {
    run(async {
        let script = [
            SETUP,
            START,
            &[IDENTITY, SENT],
            ACK0,
            ACTIVE,
            RESTORE,
            SETUP,
            START,
            &[SVIDS, SENT],
            ACK1,
            ACTIVE, // Duplicate ID 0, not a reply to SVIDs (PD §7.32.3).
            &[
                RECEIVED,
                RX,
                Read(0x43, &[0xc0, 0x8f, 0x23]),
                Read(
                    0x43,
                    &[
                        0x42, 0xa0, 0, 0xff, 0, 0, 0x34, 0x12, 0x51, 0xd7, 0x1c, 0xe1,
                    ],
                ),
            ],
            RESTORE,
            SETUP,
            START,
            &[
                Write(&[
                    0x43, 0x12, 0x12, 0x1b, 0x1b, 0x86, 0x8f, 0x14, 3, 0xa0, 0x34, 0x12, 0xff,
                    0x14, 0xfe, 0xa1,
                ]),
                SENT,
            ],
            ACK2,
            &[
                RECEIVED,
                RX,
                Read(0x43, &[0xc0, 0x8f, 0x25]),
                Read(
                    0x43,
                    &[0x43, 0xa0, 0x34, 0x12, 4, 3, 2, 1, 0x35, 0x11, 0x85, 0x91],
                ),
            ],
            RESTORE,
        ]
        .concat();
        let mut port = sink(&script, CableStart::Fresh);
        assert!(port.query_cable(CableQuery::Svids).await.is_err());
        assert_eq!(
            port.discover_cable(4, Some(2)).await.unwrap().status,
            CableStatus::Identity
        );
        assert!(port.query_cable(CableQuery::Modes(0x1234)).await.is_err());
        assert!(matches!(
            port.query_cable(CableQuery::Svids).await,
            Ok(CableReply::Svids {
                ids: [0x1234, ..],
                count: 1,
                more: false
            })
        ));
        assert!(port.query_cable(CableQuery::Svids).await.is_err());
        assert!(port.query_cable(CableQuery::Modes(0)).await.is_err());
        assert!(port.query_cable(CableQuery::Modes(0x1235)).await.is_err());
        assert!(matches!(
            port.query_cable(CableQuery::Modes(0x1234)).await,
            Ok(CableReply::Modes {
                vdos: [0x01020304, ..],
                count: 1
            })
        ));
        assert!(!port.halted());
        assert!(port.into_parts().0.into_inner().0.is_empty());
    });
}

#[test]
fn pd2_cable_uses_legacy_svdm_and_restores_pd3_retries_even_on_nak() {
    run(async {
        // PD Tables 6.1, 7.11; PD2 Tables 6-19, 6-34. The port pair stays
        // at PD3 and gates each TX, but the plug uses 1.0 SVDMs and 3 retries.
        const LEGACY: &[Step] = &[IDLE, Write(&[9, 7]), Read(9, &[7]), ALLOW];
        const NORMAL: &[Step] = &[Write(&[7, 0]), Read(7, &[0]), RETRIES, VERIFY];
        let script = [
            SETUP,
            START,
            &[IDENTITY, SENT],
            ACK0,
            &[
                RECEIVED,
                RX,
                Read(0x43, &[0xc0, 0x4f, 0x51]),
                Read(
                    0x43,
                    &[
                        0x41, 0x80, 0, 0xff, 0x34, 0x12, 0, 0x1c, 1, 0, 0, 0, 2, 0, 0, 0, 8, 0, 0,
                        0, 0xcc, 0x78, 0x52, 0xb7,
                    ],
                ),
            ],
            RESTORE,
            SETUP,
            LEGACY,
            &[
                Write(&[
                    0x43, 0x12, 0x12, 0x1b, 0x1b, 0x86, 0x4f, 0x12, 2, 0x80, 0, 0xff, 0xff, 0x14,
                    0xfe, 0xa1,
                ]),
                SENT,
                RX,
                Read(0x43, &[0xc0, 0x41, 3]),
                Read(0x43, &[1, 0x3d, 0xb2, 0x31]),
                RECEIVED,
                RX,
                Read(0x43, &[0xc0, 0x4f, 0x23]),
                Read(
                    0x43,
                    &[
                        0x42, 0x80, 0, 0xff, 0, 0, 0x34, 0x12, 0x6c, 0xe0, 0x1e, 0x56,
                    ],
                ),
            ],
            NORMAL,
            SETUP,
            LEGACY,
            &[
                Write(&[
                    0x43, 0x12, 0x12, 0x1b, 0x1b, 0x86, 0x4f, 0x14, 3, 0x80, 0x34, 0x12, 0xff,
                    0x14, 0xfe, 0xa1,
                ]),
                SENT,
                RX,
                Read(0x43, &[0xc0, 0x41, 5]),
                Read(0x43, &[0x34, 0x98, 0xd1, 0xd8]),
                RECEIVED,
                RX,
                Read(0x43, &[0xc0, 0x4f, 0x15]),
                Read(0x43, &[0x83, 0x80, 0x34, 0x12, 2, 0x81, 0x86, 0xb1]),
            ],
            NORMAL,
        ]
        .concat();
        let mut port = sink(&script, CableStart::Fresh);
        assert_eq!(port.discover_cable(0, None).await.unwrap().revision, 1);
        for q in [
            CableQuery::Status,
            CableQuery::Manufacturer,
            CableQuery::Revision,
        ] {
            assert!(port.query_cable(q).await.is_err());
        }
        assert!(matches!(
            port.query_cable(CableQuery::Svids).await,
            Ok(CableReply::Svids {
                ids: [0x1234, ..],
                count: 1,
                more: false
            })
        ));
        let q = CableQuery::Modes(0x1234);
        assert_eq!(port.query_cable(q).await.unwrap(), CableReply::Nak);
        assert!(port.query_cable(q).await.is_err());
        assert!(!port.halted());
        assert!(port.into_parts().0.into_inner().0.is_empty());
    });
}

#[test]
fn busy_never_triggers_an_immediate_retry() {
    run(async {
        let script = [
            SETUP,
            START,
            &[IDENTITY, SENT],
            ACK0,
            ACTIVE,
            RESTORE,
            SETUP,
            START,
            &[SVIDS, SENT],
            ACK1,
            &[
                RECEIVED,
                RX,
                Read(0x43, &[0xc0, 0x8f, 0x13]),
                Read(0x43, &[0xc2, 0xa0, 0, 0xff, 0x9c, 0x7e, 0x5a, 0x51]),
            ],
            RESTORE,
        ]
        .concat();
        let mut port = sink(&script, CableStart::Fresh);
        port.discover_cable(0, None).await.unwrap();
        assert_eq!(
            port.query_cable(CableQuery::Svids).await.unwrap(),
            CableReply::Busy
        );
        assert_eq!(
            port.query_cable(CableQuery::Svids).await.unwrap(),
            CableReply::Deferred
        );
        assert!(port.into_parts().0.into_inner().0.is_empty());
    });
}

#[test]
fn each_plug_synchronizes_once_after_swap_and_advances_only_its_own_id() {
    run(async {
        // DS Tables 23, 41–42: ENSOP2 only, Sync-1,3,1,3; RX token 101.
        let primary = [
            SETUP,
            START,
            &[RESET, SENT],
            ACK0,
            &[
                RECEIVED,
                RX,
                Read(0x43, &[0xc0, 0x83, 1]),
                Read(0x43, &[0xe1, 0xe9, 0x70, 0x26]),
            ],
            START,
            &[
                Write(&[
                    0x43, 0x12, 0x12, 0x1b, 0x1b, 0x86, 0x8f, 0x12, 1, 0xa8, 0, 0xff, 0xff, 0x14,
                    0xfe, 0xa1,
                ]),
                SENT,
            ],
            ACK1,
            &[
                RECEIVED,
                RX,
                Read(0x43, &[0xc0, 0x8f, 0x53]),
                Read(
                    0x43,
                    &[
                        0x41, 0xa0, 0, 0xff, 0x34, 0x12, 0, 0x24, 1, 0, 0, 0, 2, 0, 0, 0, 8, 0, 0,
                        0, 0xef, 0x53, 0xcb, 0xad,
                    ],
                ),
            ],
            RESTORE,
        ]
        .concat();
        let script = [
            &primary[..],
            &SETUP[..4],
            &[Write(&[7, 2]), Read(7, &[2])],
            START,
            &[
                Write(&[
                    0x43, 0x12, 0x1b, 0x12, 0x1b, 0x82, 0x8d, 0, 0xff, 0x14, 0xfe, 0xa1,
                ]),
                SENT,
                RX,
                Read(0x43, &[0xa0, 0x81, 1]),
                Read(0x43, &[0x63, 0x8b, 0x46, 0x14]),
                RECEIVED,
                RX,
                Read(0x43, &[0xa0, 0x83, 1]),
                Read(0x43, &[0xe1, 0xe9, 0x70, 0x26]),
            ],
            START,
            &[
                Write(&[
                    0x43, 0x12, 0x1b, 0x12, 0x1b, 0x82, 0x92, 2, 0xff, 0x14, 0xfe, 0xa1,
                ]),
                SENT,
                RX,
                Read(0x43, &[0xa0, 0x81, 3]),
                Read(0x43, &[0x4f, 0xea, 0x48, 0xfa]),
                RECEIVED,
                RX,
                Read(0x43, &[0xa0, 0x82, 0x93]),
                Read(0x43, &[2, 0x80]),
                Read(0x43, &[0x25, 1, 0xca, 0x7a, 0xd4, 0xa0]),
            ],
            RESTORE,
            SETUP,
            START,
            &[
                Write(&[
                    0x43, 0x12, 0x12, 0x1b, 0x1b, 0x82, 0x98, 4, 0xff, 0x14, 0xfe, 0xa1,
                ]),
                SENT,
            ],
            ACK2,
            &[
                RECEIVED,
                RX,
                Read(0x43, &[0xc0, 0x8c, 0x15]),
                Read(0x43, &[0, 0, 0x10, 0x32, 0x23, 0x2e, 0xa5, 0xf2]),
            ],
            RESTORE,
        ]
        .concat();
        let mut port = sink(&script, CableStart::AfterVconnSwap);
        port.discover_cable(7, None).await.unwrap();
        assert_eq!(
            port.query_cable(CableQuery::SecondStatus).await.unwrap(),
            CableReply::Status {
                temperature: 37,
                thermal_shutdown: true
            }
        );
        assert_eq!(
            port.query_cable(CableQuery::Revision).await.unwrap(),
            CableReply::Revision(0x32100000)
        );
        assert!(!port.halted());
        assert!(port.into_parts().0.into_inner().0.is_empty());
    });
}
