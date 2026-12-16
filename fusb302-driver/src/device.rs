//! Power, interrupt masks and local reset.

use embedded_hal_async::i2c::I2c;

use crate::{Fusb302, register};

/// POWER presets (DS Table 27). Bit 0 enables the bandgap/wake circuit,
/// bit 1 the receiver and current references, bit 2 the measurement block,
/// and bit 3 the internal oscillator. The chip may raise power internally
/// (DS Table 33).
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
#[repr(u8)]
pub enum Power {
    Off = 0,
    Wake = 0b0001,
    Receiver = 0b0011,
    /// BC_LVL measurement conditions in DS Table 10.
    Measure = 0b0111,
    WakeAndOscillator = 0b1001,
    All = 0b1111,
}

/// Individual POWER enables (DS Table 27). Prefer [Power] presets unless
/// managing block dependencies directly, e.g. receiver references for measurement.
#[derive(Debug, Default, Clone, Copy, PartialEq, Eq)]
pub struct PowerBlocks {
    pub bandgap_and_wake: bool,
    pub receiver_and_references: bool,
    pub measure: bool,
    pub oscillator: bool,
}

/// Local self-clearing commands (DS Table 28), not on-wire Hard Reset.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
#[repr(u8)]
pub enum Reset {
    /// Restore all I²C registers to defaults, including both Rd switches.
    Device = 1,
    /// Reset the PD transmitter and receiver logic. No FIFO flush is assumed.
    PdLogic = 2,
}

/// Set a bit to **mask** the corresponding event. See DS Tables 26, 30–31.
/// The global interrupt gate is separate (CONTROL0, DS Table 22).
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
pub struct InterruptMasks {
    /// Use the bit positions in [`register::interrupt`].
    pub main: u8,
    /// Use the bit positions in [`register::interrupta`].
    pub a: u8,
    /// MASKB has just one defined bit: M_GCRCSENT.
    pub good_crc_sent: bool,
}

impl<B: I2c> Fusb302<B> {
    /// Replace POWER without setting reserved bits (DS Table 27).
    pub async fn set_power(&mut self, power: Power) -> Result<(), B::Error> {
        self.write(register::POWER, power as u8).await
    }

    /// Replace `PWR[3:0]` with the reserved bits clear (DS Table 27).
    pub async fn set_power_blocks(&mut self, blocks: PowerBlocks) -> Result<(), B::Error> {
        let bits = (blocks.bandgap_and_wake as u8)
            | ((blocks.receiver_and_references as u8) << 1)
            | ((blocks.measure as u8) << 2)
            | ((blocks.oscillator as u8) << 3);
        self.write(register::POWER, bits).await
    }

    /// Issue a local reset. Acknowledging the write does not verify recovery.
    pub async fn reset(&mut self, reset: Reset) -> Result<(), B::Error> {
        self.write(register::RESET, reset as u8).await
    }

    /// Replace all per-event masks. May partially apply on failure or
    /// cancellation; use the global mask while changing live routing.
    pub async fn set_interrupt_masks(&mut self, masks: InterruptMasks) -> Result<(), B::Error> {
        self.write(register::MASK, masks.main).await?;
        self.write(register::MASKA, masks.a).await?;
        self.write(register::MASKB, u8::from(masks.good_crc_sent))
            .await
    }
}
