//! Port-side VCONN handoff, unlike the board's inspection/plug emulator.
use super::*;
use fusb302_driver::cc::{Cc, OverCurrent};
use fusb302_pd::transport::{Platform, Sink};
use pd_phy::{Phy, RxError, Sop as Address, TxError, TxMode};

#[derive(Default)]
struct Board {
    authorized: bool,
    second: bool,
    short: bool,
    elapsed: u64,
}

impl Platform for Board {
    const VCONN_SWAP: bool = true;
    fn now(&self) -> pd_phy::Instant {
        pd_phy::Instant::from_millis(self.elapsed)
    }
    async fn wait(&mut self) {
        self.elapsed += 1;
    }
    fn vbus_matches(&self, s: Status, on: bool) -> bool {
        self.vbus_present(s) == on
    }
    fn vconn_route(&self) -> Option<(Cc, OverCurrent)> {
        self.authorized
            .then(|| (Cc::Cc1, OverCurrent::from_milliamps(200).unwrap()))
    }
    fn vconn_matches(&self, on: bool) -> bool {
        !on || !self.short
    }
    fn second_plug(&self) -> bool {
        self.second
    }
    fn arm_bist_cutoff(&mut self) -> bool {
        panic!("cannot arm BIST during a VCONN tenure")
    }
    fn on_halt(&mut self) {
        panic!("unexpected halt");
    }
}

const ON: &[Step] = &[
    Read(1, &[0x91, 7, 0x25]),
    Read(6, &[4, 0, 2, 5, 0, 15]),
    Read(14, &[0, 0]),
    ALLOW,
    IDLE,
    Read(8, &[2]),
    Read(2, &[7, 0x25, 0x26]),
    ALLOW,
    Write(&[13, 9]),
    Read(13, &[9]), // 200 mA OCP before CC2 power
    Write(&[2, 0x25]),
    Read(2, &[0x25]),
    IDLE,
    Write(&[7, 1]),
    Read(7, &[1]),
];
const OFF: &[Step] = &[
    Write(&[7, 0]),
    Read(7, &[0]),
    Read(2, &[0x25]),
    Read(8, &[2]),
    Write(&[2, 5]),
    Read(2, &[5]),
    IDLE,
];

fn port(script: &[Step], board: Board) -> Sink<Bus<'_>, Board> {
    Sink::new(session(script).into_device(), board)
}

#[test]
fn authorized_swap_sends_and_receives_both_plugs_and_turns_off() {
    run(async {
        let mut script = ON.to_vec();
        for (far, packet, good_crc, accept) in [
            (
                false,
                Write(&[
                    0x43, 0x12, 0x12, 0x1b, 0x1b, 0x82, 0x8d, 0, 0xff, 0x14, 0xfe, 0xa1,
                ]),
                Read(0x43, &[0xc0, 0x81, 1]),
                Read(0x43, &[0xc0, 0x83, 1]),
            ),
            (
                true,
                Write(&[
                    0x43, 0x12, 0x1b, 0x12, 0x1b, 0x82, 0x8d, 0, 0xff, 0x14, 0xfe, 0xa1,
                ]),
                Read(0x43, &[0xa0, 0x81, 1]),
                Read(0x43, &[0xa0, 0x83, 1]),
            ),
        ] {
            if far {
                script.extend([Write(&[7, 3]), Read(7, &[3])]);
            }
            script.extend([
                IDLE,
                RETRIES,
                VERIFY,
                ALLOW,
                packet,
                Read(0x3e, &[4, 0, 0x83, 8, 0x10]),
                RX,
                good_crc,
                Read(0x43, &[0x63, 0x8b, 0x46, 0x14]),
                Read(0x3e, &[0, 1, 0x83, 8, 0x10]),
                RX,
                accept,
                Read(0x43, &[0xe1, 0xe9, 0x70, 0x26]),
            ]);
        }
        script.extend_from_slice(OFF);
        let mut sink = port(
            &script,
            Board {
                authorized: true,
                second: true,
                ..Board::default()
            },
        );
        {
            let mut phy = pin!(sink.phy());
            phy.set_vconn(true).await.unwrap();
            for plug in [Address::SopPrime, Address::SopDoublePrime] {
                phy.transmit(plug, &[0x8d, 0], TxMode::StartAms)
                    .await
                    .unwrap();
                let mut buf = [0; 2];
                assert_eq!(phy.receive(&mut buf).await.unwrap().sop, plug);
                assert_eq!(buf, [0x83, 1]);
            }
            phy.set_vconn(false).await.unwrap();
            assert!(matches!(
                phy.transmit(Address::SopPrime, MESSAGE, TxMode::Normal)
                    .await,
                Err(TxError::InvalidFrame)
            ));
        }
        assert!(sink.into_parts().0.into_inner().0.is_empty());
    });
}

#[test]
fn no_authority_wrong_role_short_or_unconfirmed_far_plug_fail_closed() {
    run(async {
        let mut denied = port(&[], Board::default());
        assert!(matches!(
            pin!(denied.phy()).set_vconn(true).await,
            Err(TxError::Discarded)
        ));
        let mut role = ON[..4].to_vec();
        role[0] = Read(1, &[0x91, 7, 0xa5]);
        let mut short = ON[..12].to_vec();
        short.extend([IDLE; 11]);
        short.extend_from_slice(OFF);
        for (script, short) in [(role, false), (short, true)] {
            let mut sink = port(
                &script,
                Board {
                    authorized: true,
                    short,
                    ..Board::default()
                },
            );
            assert!(matches!(
                pin!(sink.phy()).set_vconn(true).await,
                Err(TxError::Discarded)
            ));
            assert!(!sink.halted() && sink.into_parts().0.into_inner().0.is_empty());
        }
        let script = [ON, OFF].concat();
        let mut sink = port(
            &script,
            Board {
                authorized: true,
                ..Board::default()
            },
        );
        let mut phy = pin!(sink.phy());
        phy.set_vconn(true).await.unwrap();
        assert!(matches!(
            phy.transmit(Address::SopDoublePrime, MESSAGE, TxMode::StartAms)
                .await,
            Err(TxError::InvalidFrame)
        ));
        phy.set_vconn(false).await.unwrap();
    });
}

#[test]
fn powered_cable_blocks_bist_and_a_late_power_drop_blocks_the_write() {
    run(async {
        let script = [
            ON,
            &[
                Read(0x3e, &[0, 1, 0x83, 8, 0x10]),
                RX,
                Read(0x43, &[0xe0, 0xa3, 0x11]),
                Read(0x43, &[0, 0, 0, 0x50, 0x25, 0x2d, 0xa1, 0x18]),
                IDLE,
                RETRIES,
                VERIFY,
                Read(0x40, &[3, 0x28]),
            ],
            OFF,
        ]
        .concat();
        let mut sink = port(
            &script,
            Board {
                authorized: true,
                ..Board::default()
            },
        );
        let mut phy = pin!(sink.phy());
        phy.set_vconn(true).await.unwrap();
        phy.receive(&mut [0; 30]).await.unwrap();
        assert!(matches!(
            phy.transmit_bist_carrier().await,
            Err(TxError::Discarded)
        ));
        assert!(matches!(
            phy.transmit(Address::SopPrime, &[0x8d, 0], TxMode::StartAms)
                .await,
            Err(TxError::Deferred)
        ));
        phy.set_vconn(false).await.unwrap();
    });
}

#[test]
fn bad_crc_preserves_owned_vconn_and_the_verified_plug_route() {
    // No VCONN switch writes between the handoff and explicit release.
    const CFG: Step = Read(2, &[0x25, 0x25, 0x26, 0, 4, 1, 2, 5, 0, 15]);
    let script = [
        ON,
        &[
            Read(0x3e, &[0, 1, 0x83, 8, 0x10]),
            RX,
            Read(0x43, &[0xc0, 0x83, 1]),
            Read(0x43, &[0, 0, 0, 0]),
            CFG,
            Write(&[12, 2]),
            Write(&[6, 0x44]),
            Write(&[7, 5]),
            RETRIES,
            CFG,
            IDLE,
            Read(0x3e, &[0, 1, 0x83, 8, 0x10]),
            RX,
            Read(0x43, &[0xc0, 0x83, 1]),
            Read(0x43, &[0xe1, 0xe9, 0x70, 0x26]),
            IDLE,
            RETRIES,
            VERIFY,
            ALLOW,
            Write(&[
                0x43, 0x12, 0x12, 0x1b, 0x1b, 0x82, 0x8d, 0, 0xff, 0x14, 0xfe, 0xa1,
            ]),
            Read(0x3e, &[4, 0, 0x83, 8, 0x10]),
            RX,
            Read(0x43, &[0xc0, 0x81, 1]),
            Read(0x43, &[0x63, 0x8b, 0x46, 0x14]),
        ],
        OFF,
    ]
    .concat();
    run(async {
        let mut sink = port(
            &script,
            Board {
                authorized: true,
                ..Board::default()
            },
        );
        {
            let mut phy = pin!(sink.phy());
            phy.set_vconn(true).await.unwrap();
            assert_eq!(
                phy.receive(&mut [0; 30]).await.unwrap().sop,
                Address::SopPrime
            );
            phy.transmit(Address::SopPrime, &[0x8d, 0], TxMode::StartAms)
                .await
                .unwrap();
            phy.set_vconn(false).await.unwrap();
        }
        assert!(!sink.halted() && sink.into_parts().0.into_inner().0.is_empty());
    });
}

#[test]
fn peer_reset_cuts_vconn_and_restores_partner_only_before_reporting_reset() {
    run(async {
        const CFG: Step = Read(2, &[5, 0x25, 0x26, 0, 4, 0, 2, 5, 0, 15]);
        let script = [
            ON,
            &[Read(0x3e, &[1, 0, 0x83, 0x28, 0])],
            OFF,
            &[
                CFG,
                Write(&[12, 2]),
                Write(&[6, 0x44]),
                Write(&[7, 4]),
                RETRIES,
                CFG,
                IDLE,
            ],
        ]
        .concat();
        let mut sink = port(
            &script,
            Board {
                authorized: true,
                ..Board::default()
            },
        );
        {
            let mut phy = pin!(sink.phy());
            phy.set_vconn(true).await.unwrap();
            assert!(matches!(
                phy.receive(&mut [0; 30]).await,
                Err(RxError::HardReset)
            ));
        }
        assert!(!sink.halted() && sink.into_parts().0.into_inner().0.is_empty());
    });
}
