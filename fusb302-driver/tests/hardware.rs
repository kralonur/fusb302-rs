//! Check externally visible I²C sequences, not private field encoders.
use core::{
    convert::Infallible,
    pin::pin,
    task::{Context, Poll, Waker},
};
use embedded_hal_async::i2c::{ErrorType, I2c, Operation};
use fusb302_driver::{
    Address, Fusb302, Power, Reset,
    cc::{Cc, Dac, Measurement, OverCurrent, RouteError},
    control::{Control2, Control3, Retries},
    tx::{DataRole, Packet, PowerRole, Sop, Transmitter},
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
