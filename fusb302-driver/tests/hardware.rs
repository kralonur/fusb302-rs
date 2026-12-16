//! Check externally visible I²C sequences, not private field encoders.
use core::{
    convert::Infallible,
    pin::pin,
    task::{Context, Poll, Waker},
};
use embedded_hal_async::i2c::{ErrorType, I2c, Operation};
use fusb302_driver::{
    Address, Fusb302, Power, PowerBlocks, Reset,
    cc::{Cc, Dac, Measurement, OverCurrent, RouteError, Termination, ToggleStatus},
    control::{Control0, Control2, Control3, Control4, Retries},
    register::{Readable, status0a, status1a},
    tx::{DataRole, GoodCrcRevision, Packet, PowerRole, Sop, Transmitter},
};

// Emulate ordinary register storage. Keep W/C bits set deliberately so
// accidental replay is observable. DS Table 16: FIFO writes are not registers.
struct Bus {
    regs: [u8; 0x43],
    writes: Vec<Vec<u8>>,
    ignore: Option<u8>,
}

impl Bus {
    fn new() -> Self {
        Self {
            regs: [0; 0x43],
            writes: Vec::new(),
            ignore: None,
        }
    }
}

impl ErrorType for Bus {
    type Error = Infallible;
}

impl I2c for Bus {
    async fn transaction(
        &mut self,
        address: u8,
        ops: &mut [Operation<'_>],
    ) -> Result<(), Infallible> {
        assert_eq!(address, 0x22);
        match ops {
            [Operation::Write([reg]), Operation::Read(out)] => {
                let start = usize::from(*reg);
                out.copy_from_slice(&self.regs[start..start + out.len()]);
                // DS Tables 35, 36, 39: never consume events during inspection.
                for irq in [0x3e, 0x3f, 0x42] {
                    if (start..start + out.len()).contains(&irq) {
                        self.regs[irq] = 0;
                    }
                }
            }
            [Operation::Write(bytes)] => {
                self.writes.push(bytes.to_vec());
                if bytes[0] != 0x43 && self.ignore != Some(bytes[0]) {
                    assert_eq!(bytes.len(), 2);
                    self.regs[usize::from(bytes[0])] = bytes[1];
                }
            }
            _ => panic!("expected DS Figure 14 or 15"),
        }
        Ok(())
    }
}

fn run(future: impl Future<Output = ()>) {
    let result = pin!(future).poll(&mut Context::from_waker(Waker::noop()));
    assert_eq!(result, Poll::Ready(()));
}

#[test]
fn cc_and_vbus_never_share_the_mux_and_activity_invalidates_cc() {
    run(async {
        let mut bus = Bus::new();
        bus.regs[0x02] = 0x07; // Both Rd, measuring CC1.
        bus.regs[0x40] = 0x63; // ACTIVITY, COMP and highest BC_LVL.
        let mut chip = Fusb302::new(&mut bus, Address::B);
        chip.set_power(Power::Measure).await.unwrap();
        chip.select_vbus(Dac::new(11).unwrap()).await.unwrap();
        chip.select_cc(Cc::Cc2, Dac::new(0x31).unwrap())
            .await
            .unwrap();
        assert_eq!(
            chip.measurement().await.unwrap(),
            Measurement::Activity(Cc::Cc2)
        );
        chip.disconnect_measurement().await.unwrap();
        // DS Tables 18, 20: disconnect CC before selecting VBUS and vice versa.
        assert_eq!(
            bus.writes,
            [[0x0b, 7], [2, 3], [4, 0x4b], [4, 0x31], [2, 0x0b], [2, 3]]
        );
    });
}

#[test]
fn vconn_preserves_the_active_rd_and_blocks_toggle_or_rerouting() {
    run(async {
        let mut bus = Bus::new();
        bus.regs[2] = 0x0b; // Both Rd, CC2 active.
        let mut chip = Fusb302::new(&mut bus, Address::B);
        let trip = OverCurrent::from_milliamps(300).unwrap();
        assert!(matches!(
            chip.enable_vconn(Cc::Cc1, trip).await,
            Err(RouteError::WrongPin)
        ));
        chip.enable_vconn(Cc::Cc2, trip).await.unwrap();
        assert!(matches!(
            chip.set_over_current(trip).await,
            Err(RouteError::VconnActive)
        ));
        assert!(matches!(
            chip.set_control2(Control2 {
                toggle: true,
                ..Default::default()
            })
            .await,
            Err(RouteError::VconnActive)
        ));
        assert!(matches!(
            chip.set_transmitter(Transmitter::Manual(Cc::Cc1)).await,
            Err(RouteError::WrongPin)
        ));
        chip.disable_vconn().await.unwrap();
        // DS Tables 18, 29: 300 mA nominal trip, CC1 powered then open.
        assert_eq!(bus.writes, [[0x0d, 0x0a], [2, 0x1a], [2, 0x0a]]);
    });
}

#[test]
fn live_vconn_stays_isolated_through_pull_changes_and_vbus_measurement() {
    use Termination::{Open, Rd, Rp};

    run(async {
        // DS Table 18: active CC measured, opposite pin supplying VCONN.
        for (active, powered, rd, rp, no_mux) in [
            (Cc::Cc1, Cc::Cc2, 0x25, 0x64, 0x21),
            (Cc::Cc2, Cc::Cc1, 0x1a, 0x98, 0x12),
        ] {
            let mut bus = Bus::new();
            bus.regs[2] = rd;
            let mut chip = Fusb302::new(&mut bus, Address::B);
            let cc = Dac::new(0x31).unwrap();
            assert!(matches!(
                chip.select_cc(powered, cc).await,
                Err(RouteError::WrongPin)
            ));
            for pull in [Rd, Rp] {
                assert!(matches!(
                    chip.set_terminations(pull, pull).await,
                    Err(RouteError::WrongPin)
                ));
            }
            for pull in [Rp, Rd] {
                let (a, b) = if active == Cc::Cc1 {
                    (pull, Open)
                } else {
                    (Open, pull)
                };
                chip.set_terminations(a, b).await.unwrap();
            }
            chip.select_cc(active, cc).await.unwrap();
            chip.select_vbus(Dac::new(11).unwrap()).await.unwrap();
            chip.select_cc(active, cc).await.unwrap();
            chip.disconnect_measurement().await.unwrap();
            // No write on rejection or redundant SWITCHES0 write for MDAC alone.
            assert_eq!(
                bus.writes,
                [
                    [2, rp],
                    [2, rd],
                    [4, 0x31],
                    [2, no_mux],
                    [4, 0x4b],
                    [4, 0x31],
                    [2, rd],
                    [2, no_mux],
                ]
            );
        }
    });
}

#[test]
fn vconn_shutdown_does_not_write_switches_owned_by_toggle() {
    run(async {
        let mut bus = Bus::new();
        bus.regs[8] = 3; // DS Table 24: DRP toggle running.
        bus.regs[2] = 3;
        let mut chip = Fusb302::new(&mut bus, Address::B);
        chip.disable_vconn().await.unwrap();
        assert!(bus.writes.is_empty());

        // Inconsistent state: stop toggle before rewriting SWITCHES0.
        bus.regs[2] = 0x25;
        let mut chip = Fusb302::new(&mut bus, Address::B);
        assert!(matches!(
            chip.disable_vconn().await,
            Err(RouteError::Toggling)
        ));
        assert!(bus.writes.is_empty());
    });
}

#[test]
fn carrier_start_requires_mode_and_empty_tx_fifo() {
    run(async {
        // DS Tables 22, 23, 38: no TX_START if a packet could be sent.
        for (mode, status, start) in [
            (0, 8, false),
            (0x10, 0, false),
            (0x10, 12, false),
            (0x10, 8, true),
        ] {
            let mut bus = Bus::new();
            bus.regs[6] = 0x24;
            bus.regs[7] = mode;
            bus.regs[0x41] = status;
            let mut chip = Fusb302::new(&mut bus, Address::B);
            assert_eq!(chip.start_bist_carrier().await.unwrap(), start);
            if start {
                assert_eq!(bus.writes, [[6, 0x25]]);
            } else {
                assert!(bus.writes.is_empty());
            }
        }
    });
}

#[test]
fn fault_or_failed_ocp_readback_prevents_vconn_enable() {
    run(async {
        let mut bus = Bus::new();
        bus.regs[2] = 0x07;
        bus.regs[0x41] = 2; // OVRTEMP (DS Table 38).
        let trip = OverCurrent::from_milliamps(80).unwrap();
        let mut chip = Fusb302::new(&mut bus, Address::B);
        assert!(matches!(
            chip.enable_vconn(Cc::Cc1, trip).await,
            Err(RouteError::Fault)
        ));
        assert!(bus.writes.is_empty());
        bus.regs[0x41] = 0;
        bus.ignore = Some(0x0d);
        let mut chip = Fusb302::new(&mut bus, Address::B);
        assert!(matches!(
            chip.enable_vconn(Cc::Cc1, trip).await,
            Err(RouteError::Readback { register: 0x0d })
        ));
        assert_eq!(bus.writes, [[0x0d, 7]]);
    });
}

#[test]
fn audio_exit_uses_only_control4_bit_zero_and_requires_stopped_toggle() {
    run(async {
        let mut bus = Bus::new();
        bus.regs[0x10] = 0xfe; // Undefined bits must not be echoed.
        let mut chip = Fusb302::new(&mut bus, Address::B);
        let audio = Control4 {
            exit_on_audio: true,
        };
        chip.set_control4(audio).await.unwrap();
        chip.set_control2(Control2 {
            toggle: true,
            rd_only: true,
            ..Default::default()
        })
        .await
        .unwrap();
        assert!(matches!(
            chip.set_control4(Control4::default()).await,
            Err(RouteError::Toggling)
        ));
        chip.set_control2(Control2::default()).await.unwrap();
        chip.set_control4(Control4::default()).await.unwrap();
        // DS Tables 16, 24, 32: never probe the conflicting 00h address.
        assert_eq!(bus.writes, [[0x10, 1], [8, 0x23], [8, 2], [0x10, 0]]);
        bus.ignore = Some(0x10);
        let mut chip = Fusb302::new(&mut bus, Address::B);
        assert!(matches!(
            chip.set_control4(audio).await,
            Err(RouteError::Readback { register: 0x10 })
        ));
    });
}

#[test]
fn auxiliary_registers_do_not_consume_interrupts_or_enable_vconn() {
    run(async {
        let mut bus = Bus::new();
        // DS Tables 33–35: internal power request, failed retries, Ra/Ra,
        // a debug packet and a pending toggle interrupt.
        bus.regs[0x3c..=0x3e].copy_from_slice(&[0x1c, 0x3a, 0x40]);
        let mut chip = Fusb302::new(&mut bus, Address::B);
        assert_eq!(
            chip.read_register(Readable::Status0A).await.unwrap(),
            status0a::POWER | status0a::RETRYFAIL
        );
        assert_eq!(
            chip.read_register(Readable::Status1A).await.unwrap(),
            status1a::TOGSS | status1a::RXSOP1DB
        );
        assert_eq!(
            chip.toggle_status().await.unwrap(),
            ToggleStatus::AudioAccessory
        );
        chip.set_power_blocks(PowerBlocks {
            bandgap_and_wake: true,
            receiver_and_references: true,
            measure: false,
            oscillator: true,
        })
        .await
        .unwrap();
        chip.set_over_current(OverCurrent::from_milliamps(100).unwrap())
            .await
            .unwrap();
        assert_eq!(chip.read_register(Readable::OcpReg).await.unwrap(), 8);
        assert_eq!(chip.take_interrupts().await.unwrap().a, 0x40);
        assert_eq!(bus.writes, [[0x0b, 0x0b], [0x0d, 8]]);
    });
}

#[test]
fn commands_do_not_replay_tx_start_or_preserve_stale_retry_bits() {
    run(async {
        let mut bus = Bus::new();
        bus.regs[6..=7].fill(0xff); // Includes TX_START and reserved bits.
        let mut chip = Fusb302::new(&mut bus, Address::B);
        chip.flush_tx().await.unwrap();
        chip.flush_rx().await.unwrap();
        for retries in [Retries::Three, Retries::Two] {
            chip.set_control3(Control3 {
                auto_retry: true,
                retries,
                ..Default::default()
            })
            .await
            .unwrap();
        }
        chip.send_hard_reset().await.unwrap();
        chip.reset(Reset::PdLogic).await.unwrap();
        // DS Tables 22–25, 28: only the requested command and persistent fields.
        assert_eq!(
            bus.writes,
            [[6, 0x6e], [7, 0x77], [9, 7], [9, 5], [9, 0x45], [12, 2]]
        );
    });
}

#[test]
fn automatic_preamble_prevents_enabling_hardware_goodcrc() {
    run(async {
        let mut bus = Bus::new();
        bus.regs[2] = 0x05; // CC1 Rd + measurement.
        bus.regs[6] = 2; // DS p. 11, Table 22: AUTO_PRE.
        let mut chip = Fusb302::new(&mut bus, Address::B);
        assert!(matches!(
            chip.set_transmitter(Transmitter::AutoGoodCrc {
                pin: Cc::Cc1,
                power: PowerRole::Sink,
                data: DataRole::Ufp,
            })
            .await,
            Err(RouteError::AutoPreamble)
        ));
        assert!(bus.writes.is_empty());
    });
}

#[test]
fn hardware_goodcrc_prevents_enabling_automatic_preamble() {
    run(async {
        let mut bus = Bus::new();
        bus.regs[3] = 0x25; // DS Table 19: AUTO_CRC enabled on CC1.
        let mut chip = Fusb302::new(&mut bus, Address::B);
        let preamble = Control0 {
            auto_preamble: true,
            ..Default::default()
        };
        assert!(matches!(
            chip.set_control0(preamble).await,
            Err(RouteError::AutoPreamble)
        ));
        chip.set_control0(Control0::default()).await.unwrap();
        chip.set_transmitter(Transmitter::Off).await.unwrap();
        chip.set_control0(preamble).await.unwrap();
        assert_eq!(bus.writes, [[6, 0x24], [3, 0x20], [6, 0x26]]);
    });
}

#[test]
fn debug_ordered_sets_use_rst2_and_staged_tx_does_not_start_early() {
    run(async {
        let mut bus = Bus::new();
        bus.regs[2] = 0x08; // CC2 selected.
        bus.regs[6] = 0x64; // Stale TX_FLUSH must not be replayed.
        let mut chip = Fusb302::new(&mut bus, Address::B);
        chip.set_transmitter_with_revision(
            Transmitter::AutoGoodCrc {
                pin: Cc::Cc2,
                power: PowerRole::Source,
                data: DataRole::Dfp,
            },
            GoodCrcRevision::Rev1,
        )
        .await
        .unwrap();
        for sop in [Sop::Debug, Sop::DebugDoublePrime] {
            let message = &[0x81, 0];
            assert!(Packet::legacy_without_txoff(sop, message).is_err());
            let packet = Packet::new(sop, message).unwrap();
            chip.load_tx(&packet).await.unwrap();
            chip.start_tx().await.unwrap();
        }
        // PD Table 5.3; DS Tables 19, 22, 41: no TXON until explicit start.
        assert_eq!(
            bus.writes,
            [
                vec![3, 0x96],
                vec![
                    0x43, 0x12, 0x16, 0x16, 0x1b, 0x82, 0x81, 0, 0xff, 0x14, 0xfe
                ],
                vec![6, 0x25],
                vec![
                    0x43, 0x12, 0x16, 0x1b, 0x13, 0x82, 0x81, 0, 0xff, 0x14, 0xfe
                ],
                vec![6, 0x25],
            ]
        );
    });
}

#[test]
fn cable_reset_is_not_a_message_or_a_hard_reset() {
    run(async {
        let mut bus = Bus::new();
        let mut chip = Fusb302::new(&mut bus, Address::B);
        chip.submit_tx(&Packet::cable_reset()).await.unwrap();
        // PD Table 5.4, DS Table 41: no PACKSYM, JAM_CRC or EOP.
        assert_eq!(bus.writes, [[0x43, 0x15, 0x12, 0x15, 0x1b, 0xfe, 0xa1]]);
    });
}

#[test]
fn goodcrc_revision_and_cable_tx_are_independent_of_the_pd_header() {
    run(async {
        let mut bus = Bus::new();
        bus.regs[2] = 0x05; // CC1 Rd + measurement.
        let mut chip = Fusb302::new(&mut bus, Address::B);
        chip.set_transmitter(Transmitter::AutoGoodCrc {
            pin: Cc::Cc1,
            power: PowerRole::Sink,
            data: DataRole::Ufp,
        })
        .await
        .unwrap();
        // PD Table 5.3 SOP″, DS Tables 19 and 41: complete FIFO in one write.
        let packet = Packet::new(Sop::CableDoublePrime, &[0x8d, 0]).unwrap();
        chip.submit_tx(&packet).await.unwrap();
        assert_eq!(bus.writes.len(), 2);
        assert_eq!(bus.writes[0], [3, 0x25]);
        assert_eq!(
            bus.writes[1],
            [
                0x43, 0x12, 0x1b, 0x12, 0x1b, 0x82, 0x8d, 0, 0xff, 0x14, 0xfe, 0xa1
            ]
        );
        assert!(Packet::new(Sop::Partner, &[0; 31]).is_err());
        assert!(Packet::legacy_without_txoff(Sop::Partner, &[0; 2]).is_err());
    });
}
