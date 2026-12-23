#![no_std]
#![cfg_attr(not(test), deny(clippy::unwrap_used))]
#![forbid(unsafe_code)]
#![doc = include_str!("../README.md")]

use embedded_hal_async::i2c::I2c;

pub mod cc;
pub mod control;
mod device;
pub mod register;
pub mod tx;

pub use device::{InterruptMasks, Power, PowerBlocks, Reset};

/// Seven-bit I²C addresses without the R/W bit (DS Table 15).
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
#[repr(u8)]
pub enum Address {
    /// FUSB302BMPX, FUSB302BVMPX or FUSB302BUCX.
    B = 0x22,
    B01 = 0x23,
    B10 = 0x24,
    B11 = 0x25,
}

/// Non-destructive registers in [Fusb302::snapshot_by_register] order
/// (DS Table 16). Group power with the controls, then all three masks.
pub const SNAPSHOT_REGISTERS: [u8; 13] = {
    use register::*;
    [
        DEVICE_ID, SWITCHES0, SWITCHES1, CONTROL0, CONTROL1, CONTROL2, CONTROL3, POWER, MASK,
        MASKA, MASKB, STATUS0, STATUS1,
    ]
};

/// The first unsuccessful single-register observation.
#[derive(Debug, PartialEq, Eq, thiserror::Error)]
#[error("snapshot read failed at register {register:#04x}")]
pub struct SnapshotError<E> {
    pub register: u8,
    pub source: E,
}

/// Selected non-destructive observations (DS Table 16). Not atomic.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Snapshot {
    /// DEVICE_ID (DS Table 17).
    pub device_id: u8,
    /// SWITCHES0 and SWITCHES1 (DS Tables 18–19).
    pub switches: [u8; 2],
    /// CONTROL0 through CONTROL3 (DS Tables 22–25).
    pub control: [u8; 4],
    /// MASK, MASKA, MASKB (DS Tables 26, 30–31).
    pub masks: [u8; 3],
    /// POWER (DS Table 27).
    pub power: u8,
    pub status: Status,
}

/// Live levels, not a log of events. See [`register::status0`] and [`register::status1`].
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Status {
    pub status0: u8,
    pub status1: u8,
}

/// One sequential read of INTERRUPTA through INTERRUPT (DS Tables 35–39).
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
#[must_use = "reading the interrupt registers clears their pending events"]
pub struct Interrupts {
    /// See [`register::interrupta`].
    pub a: u8,
    /// See [`register::interruptb`].
    pub b: u8,
    /// The two live status registers between INTERRUPTB and INTERRUPT.
    pub status: Status,
    /// See [`register::interrupt`]. I_CRC_CHK means checked, not necessarily valid.
    pub main: u8,
}

/// Packet address for TX ordered sets and RX FIFO tokens (DS Tables 41–42).
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Sop {
    Partner,
    Cable,
    CableDoublePrime,
    /// SOP′_Debug
    Debug,
    /// SOP″_Debug
    DebugDoublePrime,
}

impl Sop {
    /// Only bits 7:5 are defined. Reject reserved codes (DS Table 42).
    pub const fn from_token(token: u8) -> Option<Self> {
        Self::from_code(token >> 5)
    }

    /// Decode a right-aligned three-bit SOP* address (DS Table 42).
    pub const fn from_code(code: u8) -> Option<Self> {
        match code {
            0b111 => Some(Self::Partner),
            0b110 => Some(Self::Cable),
            0b101 => Some(Self::CableDoublePrime),
            0b100 => Some(Self::Debug),
            0b011 => Some(Self::DebugDoublePrime),
            _ => None,
        }
    }
}

/// One controller. Keep a single owner of interrupt and FIFO reads.
pub struct Fusb302<B> {
    bus: B,
    address: Address,
}

impl<B> Fusb302<B> {
    /// Bind an address without probing, resetting or changing configuration.
    pub const fn new(bus: B, address: Address) -> Self {
        Self { bus, address }
    }

    pub fn into_inner(self) -> B {
        self.bus
    }
}

impl<B: I2c> Fusb302<B> {
    // DS Figure 14: single register write. Never retry a possibly executed command.
    async fn write(&mut self, register: u8, value: u8) -> Result<(), B::Error> {
        self.bus.write(self.address as u8, &[register, value]).await
    }

    // DS Figure 15: register pointer write, repeated START, sequential read.
    async fn read<const N: usize>(&mut self, start: u8) -> Result<[u8; N], B::Error> {
        let mut bytes = [0; N];
        self.bus
            .write_read(self.address as u8, &[start], &mut bytes)
            .await?;
        Ok(bytes)
    }

    /// Inspect one register without consuming events or FIFO data. Ignore
    /// undefined bits (DS Table 16, note 9). For STATUS0A and STATUS1A see
    /// [`register::status0a`] and [`register::status1a`].
    pub async fn read_register(&mut self, reg: register::Readable) -> Result<u8, B::Error> {
        let [value] = self.read(reg as u8).await?;
        Ok(value)
    }

    /// Read and acknowledge just one event register (DS Tables 35, 36, 39).
    /// A failed or cancelled bus operation may already have cleared the flags.
    pub async fn take_interrupt(&mut self, reg: register::Interrupt) -> Result<u8, B::Error> {
        let [value] = self.read(reg as u8).await?;
        Ok(value)
    }

    /// Read selected configuration and status without clearing events or draining RX.
    pub async fn snapshot(&mut self) -> Result<Snapshot, B::Error> {
        // DS Table 16: separate contiguous ranges. Stop before RESET (0x0c)
        // and before the read-clear INTERRUPT register (0x42).
        let [device_id, sw0, sw1] = self.read(register::DEVICE_ID).await?;
        let [c0, c1, c2, c3, mask, power] = self.read(register::CONTROL0).await?;
        let [mask_a, mask_b] = self.read(register::MASKA).await?;
        Ok(Snapshot {
            device_id,
            switches: [sw0, sw1],
            control: [c0, c1, c2, c3],
            masks: [mask, mask_a, mask_b],
            power,
            status: self.status().await?,
        })
    }

    /// Read the same fields as [Self::snapshot] in [SNAPSHOT_REGISTERS] order.
    /// One transaction per byte identifies the exact failing register without
    /// retrying a failed burst. No interrupt or FIFO reads (DS Figure 15, Table 16).
    pub async fn snapshot_by_register(
        &mut self,
    ) -> Result<[u8; SNAPSHOT_REGISTERS.len()], SnapshotError<B::Error>> {
        let mut values = [0; SNAPSHOT_REGISTERS.len()];
        for (value, &register) in values.iter_mut().zip(&SNAPSHOT_REGISTERS) {
            self.bus
                .write_read(
                    self.address as u8,
                    &[register],
                    core::slice::from_mut(value),
                )
                .await
                .map_err(|source| SnapshotError { register, source })?;
        }
        Ok(values)
    }

    /// Read only STATUS0 and STATUS1 (DS Tables 37–38).
    pub async fn status(&mut self) -> Result<Status, B::Error> {
        let [status0, status1] = self.read(register::STATUS0).await?;
        Ok(Status { status0, status1 })
    }

    /// Consume all three interrupt registers. The burst ends before FIFOS.
    /// Events may arrive during the read. On bus error or cancellation, some
    /// events may already have been cleared (DS Tables 35, 36 and 39).
    pub async fn take_interrupts(&mut self) -> Result<Interrupts, B::Error> {
        let [a, b, status0, status1, main] = self.read(register::INTERRUPTA).await?;
        Ok(Interrupts {
            a,
            b,
            status: Status { status0, status1 },
            main,
        })
    }

    /// Consume exactly the requested RX bytes (DS Table 16 note 10, Table 40).
    /// The caller must establish availability. Errors or cancellation may
    /// leave the FIFO partway through a packet; do not blindly retry.
    pub async fn read_fifo(&mut self, bytes: &mut [u8]) -> Result<(), B::Error> {
        if bytes.is_empty() {
            return Ok(());
        }
        self.bus
            .write_read(self.address as u8, &[register::FIFOS], bytes)
            .await
    }
}
