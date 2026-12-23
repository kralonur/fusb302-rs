//! Manual CC routing, measurement and VCONN. DS = onsemi FUSB302B/D Rev. 5.
//!
//! Stop autonomous toggling before manual routing (DS p. 6). The caller owns
//! settling, debounce, attachment and role decisions. A failed or cancelled
//! write can leave hardware changed; re-establish the actual state before use.

use crate::{
    Fusb302,
    register::{self, status0, status1},
};
use embedded_hal_async::i2c::I2c;
use thiserror::Error;

/// Physical CC pins. The discriminants select TXCC1 or TXCC2 (DS Table 19).
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
#[repr(u8)]
pub enum Cc {
    Cc1 = 1,
    Cc2 = 2,
}

impl Cc {
    /// SWITCHES0 MEAS_CC1/2 selection (DS Table 18).
    pub const fn measurement_bit(self) -> u8 {
        (self as u8) << 2
    }

    /// SWITCHES0 VCONN_CC1/2 selection (DS Table 18), not authorization.
    pub const fn vconn_bit(self) -> u8 {
        (self as u8) << 4
    }
}

// DS Table 18: each pair of SWITCHES0 bits addresses CC1 then CC2.
const PULL_DOWN: u8 = 0x03;
const MEASURE_CC: u8 = 0x0c;
const VCONN: u8 = 0x30;
const PULL_UP: u8 = 0xc0;
// DS Table 19: either TXCC switch connects the BMC transmitter.
const TX_CC: u8 = 0x03;
// DS Table 20: VBUS comparator selection requires both MEAS_CC bits clear.
const MEAS_VBUS: u8 = 1 << 6;
// DS Table 20: exclude the undefined bit 7 on readback.
const MEASURE_MASK: u8 = 0x7f;
// DS Table 24: the hardware toggle engine owns SWITCHES0 when enabled.
const TOGGLE: u8 = 1;

/// One termination per pin (DS Table 18). Rp current is set by CONTROL0.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Termination {
    Open,
    Rd,
    Rp,
}

impl Termination {
    /// SWITCHES0 termination bits for one pin (DS Table 18).
    pub const fn bits(self, pin: Cc) -> u8 {
        match self {
            Self::Open => 0,
            Self::Rd => pin as u8,
            Self::Rp => (pin as u8) << 6,
        }
    }
}

/// Six-bit DAC code for MEASURE or SLICE (DS Tables 20–21).
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Dac(u8);

impl Dac {
    /// Nominal MDAC step: 42 mV on CC, 420 mV on VBUS, starting at one
    /// step for code zero (DS Tables 10, 20). The top CC code is specified
    /// as >2.688 V. A DAC code is not a voltage rating (DS Tables 7–8).
    pub const fn new(code: u8) -> Option<Self> {
        if code <= 0x3f { Some(Self(code)) } else { None }
    }
}

/// Receiver slicer hysteresis in millivolts, SDAC_HYS (DS Table 21).
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
#[repr(u8)]
pub enum Hysteresis {
    None = 0,
    Mv85 = 1,
    Mv170 = 2,
    Mv255 = 3,
}

/// BC_LVL bands (DS Tables 5, 10 and 37), not a current contract.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Level {
    BelowDefault,
    UsbDefault,
    A1_5,
    A3,
}

/// Comparator observation after the caller's settling interval.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Measurement {
    /// BC_LVL and COMP only when ACTIVITY is clear (DS Table 37).
    Cc {
        pin: Cc,
        level: Level,
        above_threshold: bool,
    },
    /// CC signaling makes a level sample unreliable.
    Activity(Cc),
    /// Programmable VBUS comparator, not the fixed VBUSOK flag (DS pp. 6, 21).
    Vbus { above_threshold: bool },
}

/// Autonomous TOGSS result (DS Table 34), not a debounced attachment.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum ToggleStatus {
    Running,
    Source(Cc),
    Sink(Cc),
    AudioAccessory,
    Reserved,
}

/// Nominal VCONN trip setting, not a continuous load rating. DS Table 29
/// encodes 1–8 steps of 10 or 100 mA. DS Table 8 limits supply current to
/// 560 mA even when the trip point is higher.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct OverCurrent(u8);

impl OverCurrent {
    pub const fn from_milliamps(ma: u16) -> Option<Self> {
        match ma {
            10..=80 if ma.is_multiple_of(10) => Some(Self((ma / 10 - 1) as u8)),
            100..=800 if ma.is_multiple_of(100) => Some(Self(0x08 | (ma / 100 - 1) as u8)),
            _ => None,
        }
    }
}

#[derive(Debug, Error)]
pub enum RouteError<E> {
    #[error("disable TX routing before changing CC or starting toggle")]
    TransmitterActive,
    #[error("clear MEAS_VBUS before starting toggle")]
    VbusSelected,
    #[error("I2C access failed: {0:?}")]
    Bus(E),
    #[error("autonomous toggling owns CC routing")]
    Toggling,
    #[error("disable VCONN before changing the route")]
    VconnActive,
    #[error("measurement block or input not selected")]
    NotMeasuring,
    #[error("CC measurement, VCONN or TX routing conflicts with the requested pin")]
    WrongPin,
    #[error("automatic preamble and automatic GoodCRC cannot be enabled together")]
    AutoPreamble,
    #[error("overcurrent or overtemperature reported")]
    Fault,
    #[error("register {register:#04x} readback did not match the requested settings")]
    Readback { register: u8 },
}

impl<B: I2c> Fusb302<B> {
    /// Read STATUS1A without consuming I_TOGDONE (DS Tables 34–35).
    /// Only interpret Running while autonomous polling is enabled.
    pub async fn toggle_status(&mut self) -> Result<ToggleStatus, B::Error> {
        let [status] = self.read(register::STATUS1A).await?;
        // DS Table 34: TOGSS occupies bits 5:3; 011 and 100 are undefined.
        Ok(match (status & register::status1a::TOGSS) >> 3 {
            0 => ToggleStatus::Running,
            1 => ToggleStatus::Source(Cc::Cc1),
            2 => ToggleStatus::Source(Cc::Cc2),
            5 => ToggleStatus::Sink(Cc::Cc1),
            6 => ToggleStatus::Sink(Cc::Cc2),
            7 => ToggleStatus::AudioAccessory,
            _ => ToggleStatus::Reserved,
        })
    }

    /// Change only MDAC on a manually selected CC line. Does not re-route
    /// CC or TX. Wait for the comparator to settle before using COMP.
    pub async fn set_cc_threshold(&mut self, threshold: Dac) -> Result<(), RouteError<B::Error>> {
        let [switches, tx, measure] = self.manual_route().await?;
        let pin = (switches & MEASURE_CC) >> 2;
        if !matches!(pin, 1 | 2) || tx & TX_CC != pin || measure & MEAS_VBUS != 0 {
            return Err(RouteError::WrongPin);
        }
        Self::check_vconn_isolation(switches)?;
        self.write_checked(register::MEASURE, threshold.0, MEASURE_MASK)
            .await
    }

    /// Replace SLICE without touching the measurement comparator (DS Table 21).
    pub async fn set_slice(&mut self, dac: Dac, hysteresis: Hysteresis) -> Result<(), B::Error> {
        self.write(register::SLICE, dac.0 | ((hysteresis as u8) << 6))
            .await
    }

    pub(crate) async fn check_toggle_stopped(&mut self) -> Result<(), RouteError<B::Error>> {
        let [control] = self
            .read(register::CONTROL2)
            .await
            .map_err(RouteError::Bus)?;
        if control & TOGGLE != 0 {
            return Err(RouteError::Toggling);
        }
        Ok(())
    }

    // SWITCHES0, SWITCHES1 and MEASURE are contiguous (DS Tables 16, 18–20).
    async fn manual_route(&mut self) -> Result<[u8; 3], RouteError<B::Error>> {
        self.check_toggle_stopped().await?;
        self.read(register::SWITCHES0)
            .await
            .map_err(RouteError::Bus)
    }

    // DS Table 18: align each pair with bits 1:0 to compare pins.
    fn check_vconn_isolation(switches: u8) -> Result<(), RouteError<B::Error>> {
        let powered = (switches & VCONN) >> 4;
        let pulls = (switches & PULL_DOWN) | ((switches & PULL_UP) >> 6);
        let measured = (switches & MEASURE_CC) >> 2;
        if switches & VCONN == VCONN || powered & (pulls | measured) != 0 {
            return Err(RouteError::WrongPin);
        }
        Ok(())
    }

    async fn editable_route(&mut self) -> Result<[u8; 2], RouteError<B::Error>> {
        let [switches, tx, measure] = self.manual_route().await?;
        if tx & TX_CC != 0 {
            return Err(RouteError::TransmitterActive);
        }
        if switches & VCONN != 0 {
            Self::check_vconn_isolation(switches)?;
            self.check_vconn_fault().await?;
        }
        Ok([switches, measure])
    }

    /// DS Table 4: autonomous toggle requires VCONN and MEAS_VBUS off.
    pub(crate) async fn check_toggle_route(&mut self) -> Result<(), RouteError<B::Error>> {
        let [switches, tx, measure] = self.manual_route().await?;
        if switches & VCONN != 0 {
            return Err(RouteError::VconnActive);
        }
        if tx & TX_CC != 0 {
            return Err(RouteError::TransmitterActive);
        }
        if measure & MEAS_VBUS != 0 {
            return Err(RouteError::VbusSelected);
        }
        Ok(())
    }

    pub(crate) async fn check_tx_pin(&mut self, pin: Cc) -> Result<(), RouteError<B::Error>> {
        let [switches, _, measure] = self.manual_route().await?;
        if switches & MEASURE_CC != pin.measurement_bit()
            || switches & pin.vconn_bit() != 0
            || measure & MEAS_VBUS != 0
        {
            return Err(RouteError::WrongPin);
        }
        Ok(())
    }

    // Only for stable configuration bytes. Never replay a self-clearing
    // command or compare undefined bits (DS Table 16, note 9).
    pub(crate) async fn write_checked(
        &mut self,
        register: u8,
        value: u8,
        mask: u8,
    ) -> Result<(), RouteError<B::Error>> {
        self.write(register, value).await.map_err(RouteError::Bus)?;
        let [actual] = self.read(register).await.map_err(RouteError::Bus)?;
        if actual & mask != value {
            return Err(RouteError::Readback { register });
        }
        Ok(())
    }

    /// Replace both terminations, preserving measurement and VCONN (DS Table 18).
    /// A pin supplying VCONN must be passed as [Termination::Open].
    pub async fn set_terminations(
        &mut self,
        cc1: Termination,
        cc2: Termination,
    ) -> Result<(), RouteError<B::Error>> {
        let [current, _] = self.editable_route().await?;
        let switches = (current & (MEASURE_CC | VCONN)) | cc1.bits(Cc::Cc1) | cc2.bits(Cc::Cc2);
        Self::check_vconn_isolation(switches)?;
        self.write_checked(register::SWITCHES0, switches, u8::MAX)
            .await
    }

    // Leave MEASURE unchanged until both CC paths are disconnected (DS Table 20).
    async fn disconnect_cc(&mut self) -> Result<u8, RouteError<B::Error>> {
        let [switches, measure] = self.editable_route().await?;
        if switches & MEASURE_CC != 0 {
            self.write_checked(register::SWITCHES0, switches & !MEASURE_CC, u8::MAX)
                .await?;
        }
        Ok(measure)
    }

    /// Release the measurement mux without changing terminations or the
    /// DAC threshold (DS Tables 18, 20). Does not power down the chip.
    pub async fn disconnect_measurement(&mut self) -> Result<(), RouteError<B::Error>> {
        let measure = self.disconnect_cc().await?;
        if measure & MEAS_VBUS != 0 {
            self.write_checked(
                register::MEASURE,
                measure & !MEAS_VBUS & MEASURE_MASK,
                MEASURE_MASK,
            )
            .await?;
        }
        Ok(())
    }

    /// Select a CC pin not supplying VCONN. Clear MEAS_VBUS before
    /// connecting the CC path (DS Tables 18, 20). Wait for settling before sampling.
    pub async fn select_cc(&mut self, pin: Cc, threshold: Dac) -> Result<(), RouteError<B::Error>> {
        let [current, _] = self.editable_route().await?;
        let switches = (current & !MEASURE_CC) | pin.measurement_bit();
        Self::check_vconn_isolation(switches)?;
        self.write_checked(register::MEASURE, threshold.0, MEASURE_MASK)
            .await?;
        if switches != current {
            self.write_checked(register::SWITCHES0, switches, u8::MAX)
                .await?;
        }
        Ok(())
    }

    /// Disconnect CC measurement **before** enabling MEAS_VBUS (DS Table 20).
    /// This interrupts CC reception. Do not use during a live exchange.
    pub async fn select_vbus(&mut self, threshold: Dac) -> Result<(), RouteError<B::Error>> {
        self.disconnect_cc().await?;
        self.write_checked(register::MEASURE, MEAS_VBUS | threshold.0, MEASURE_MASK)
            .await
    }

    /// Read back the selected input, power and comparator. Sequential, not
    /// atomic. Requires receiver references and measurement power (DS Tables
    /// 10, 27, 37). A single quiet sample does not establish attachment.
    pub async fn measurement(&mut self) -> Result<Measurement, RouteError<B::Error>> {
        let [power] = self.read(register::POWER).await.map_err(RouteError::Bus)?;
        // DS Table 27: bandgap, current references and measurement block.
        const REQUIRED: u8 = crate::Power::Measure as u8;
        if power & REQUIRED != REQUIRED {
            return Err(RouteError::NotMeasuring);
        }
        let [switches, _, measure] = self.manual_route().await?;
        let status = self.status().await.map_err(RouteError::Bus)?.status0;
        let above_threshold = status & status0::COMP != 0;
        let pin = match (measure & MEAS_VBUS, (switches & MEASURE_CC) >> 2) {
            (MEAS_VBUS, 0) => return Ok(Measurement::Vbus { above_threshold }),
            (0, 1) => Cc::Cc1,
            (0, 2) => Cc::Cc2,
            _ => return Err(RouteError::NotMeasuring),
        };
        if status & status0::ACTIVITY != 0 {
            return Ok(Measurement::Activity(pin));
        }
        let level = match status & status0::BC_LVL {
            0 => Level::BelowDefault,
            1 => Level::UsbDefault,
            2 => Level::A1_5,
            _ => Level::A3,
        };
        Ok(Measurement::Cc {
            pin,
            level,
            above_threshold,
        })
    }

    /// Program and verify the VCONN trip point without energizing either pin.
    /// Refuse to change protection on a live switch (DS Tables 18, 29).
    pub async fn set_over_current(
        &mut self,
        trip: OverCurrent,
    ) -> Result<(), RouteError<B::Error>> {
        let [switches] = self
            .read(register::SWITCHES0)
            .await
            .map_err(RouteError::Bus)?;
        if switches & VCONN != 0 {
            return Err(RouteError::VconnActive);
        }
        self.write_trip(trip).await
    }

    async fn write_trip(&mut self, trip: OverCurrent) -> Result<(), RouteError<B::Error>> {
        // DS Table 29: upper nibble reserved.
        self.write_checked(register::OCPREG, trip.0, 0x0f).await
    }

    // Do not assert or replay a VCONN switch during a reported fault (DS Table 38).
    async fn check_vconn_fault(&mut self) -> Result<(), RouteError<B::Error>> {
        let status = self.status().await.map_err(RouteError::Bus)?;
        if status.status1 & (status1::OCP | status1::OVRTEMP) != 0 {
            return Err(RouteError::Fault);
        }
        Ok(())
    }

    /// Source VCONN on the pin opposite the selected active CC, removing
    /// pulls only from the powered pin (DS Table 18). The caller must verify
    /// orientation, VCONN ownership, TX routing and board limits beforehand.
    /// Set and verify OCP before switching. Readback is **not** rail validity:
    /// OCP is disabled during soft-start (DS Table 10). Monitor faults after
    /// enabling. An error or cancellation can leave VCONN on.
    pub async fn enable_vconn(
        &mut self,
        active: Cc,
        trip: OverCurrent,
    ) -> Result<(), RouteError<B::Error>> {
        let [switches, tx, measure] = self.manual_route().await?;
        if switches & VCONN != 0 {
            return Err(RouteError::VconnActive);
        }
        if switches & MEASURE_CC != (active as u8) << 2
            || measure & MEAS_VBUS != 0
            || tx & TX_CC & !(active as u8) != 0
        {
            return Err(RouteError::WrongPin);
        }
        self.check_vconn_fault().await?;
        self.write_trip(trip).await?;
        let other = match active {
            Cc::Cc1 => Cc::Cc2,
            Cc::Cc2 => Cc::Cc1,
        };
        let pulls = Termination::Rd.bits(other) | Termination::Rp.bits(other);
        let routed = (switches & !pulls) | other.vconn_bit();
        self.write_checked(register::SWITCHES0, routed, u8::MAX)
            .await
    }

    /// Clear both VCONN switches, without restoring old terminations or
    /// claiming discharge of the rail (DS Table 18). Already off is a no-op.
    /// Stop autonomous toggle before changing SWITCHES0.
    pub async fn disable_vconn(&mut self) -> Result<(), RouteError<B::Error>> {
        let [switches] = self
            .read(register::SWITCHES0)
            .await
            .map_err(RouteError::Bus)?;
        if switches & VCONN == 0 {
            return Ok(());
        }
        self.check_toggle_stopped().await?;
        self.write_checked(register::SWITCHES0, switches & !VCONN, u8::MAX)
            .await
    }
}
