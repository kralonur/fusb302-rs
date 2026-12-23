//! Complete CONTROL register settings (FUSB302B/D Rev. 5, Tables 22–25, 32).
//! Defaults match power-on reset. Each setter replaces all settings in one
//! register. One-shot commands preserve only that register's persistent fields.

use crate::{
    Fusb302,
    cc::RouteError,
    register::{self, status1},
};
use embedded_hal_async::i2c::I2c;

/// HOST_CUR advertisement when a pull-up is enabled in SWITCHES0 (DS Table 22).
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
#[repr(u8)]
pub enum HostCurrent {
    Off = 0,
    UsbDefault = 1,
    A1_5 = 2,
    A3 = 3,
}

/// CONTROL0 (DS Table 22). TX_START and TX_FLUSH are not settings.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Control0 {
    pub host_current: HostCurrent,
    /// Mask all interrupts to the host, regardless of individual masks.
    pub interrupt_mask: bool,
    /// Start the preamble automatically after receiving a valid packet.
    /// Keep clear whenever AUTO_CRC is enabled (DS p. 11, Table 22).
    pub auto_preamble: bool,
}

impl Default for Control0 {
    fn default() -> Self {
        Self {
            host_current: HostCurrent::UsbDefault,
            interrupt_mask: true,
            auto_preamble: false,
        }
    }
}

impl Control0 {
    pub const fn bits(self) -> u8 {
        ((self.interrupt_mask as u8) << 5)
            | ((self.host_current as u8) << 2)
            | ((self.auto_preamble as u8) << 1)
    }
}

/// CONTROL1 (DS Table 23). Filters enable additional packet types beyond SOP.
#[derive(Debug, Default, Clone, Copy, PartialEq, Eq)]
pub struct Control1 {
    pub sop_prime: bool,
    pub sop_double_prime: bool,
    pub sop_prime_debug: bool,
    pub sop_double_prime_debug: bool,
    /// Transmit the BIST Mode 2 alternating pattern.
    pub bist_mode2: bool,
}

impl Control1 {
    /// Decode only persistent fields, never replaying RX_FLUSH (DS Table 23).
    pub const fn from_bits(bits: u8) -> Self {
        Self {
            sop_prime: bits & 1 != 0,
            sop_double_prime: bits & (1 << 1) != 0,
            bist_mode2: bits & (1 << 4) != 0,
            sop_prime_debug: bits & (1 << 5) != 0,
            sop_double_prime_debug: bits & (1 << 6) != 0,
        }
    }

    pub const fn bits(self) -> u8 {
        ((self.sop_double_prime_debug as u8) << 6)
            | ((self.sop_prime_debug as u8) << 5)
            | ((self.bist_mode2 as u8) << 4)
            | ((self.sop_double_prime as u8) << 1)
            | self.sop_prime as u8
    }
}

/// MODE must be nonzero even when toggling is disabled (DS Table 24).
#[derive(Debug, Default, Clone, Copy, PartialEq, Eq)]
#[repr(u8)]
pub enum ToggleMode {
    #[default]
    DualRole = 1,
    Sink = 2,
    Source = 3,
}

/// TOG_SAVE_PWR delay between toggle cycles (DS Tables 16, 24).
#[derive(Debug, Default, Clone, Copy, PartialEq, Eq)]
#[repr(u8)]
pub enum ToggleDelay {
    #[default]
    None = 0,
    Ms40 = 1,
    Ms80 = 2,
    Ms160 = 3,
}

/// CONTROL2 (DS Table 24).
#[derive(Debug, Default, Clone, Copy, PartialEq, Eq)]
pub struct Control2 {
    /// Enable autonomous polling in the selected mode.
    pub toggle: bool,
    pub mode: ToggleMode,
    pub delay: ToggleDelay,
    /// Stop on Rd but not Ra, subject to [Control4::exit_on_audio].
    pub rd_only: bool,
    /// Enable wake detection when powered appropriately (DS Table 27).
    pub wake: bool,
}

impl Control2 {
    pub const fn bits(self) -> u8 {
        ((self.delay as u8) << 6)
            | ((self.rd_only as u8) << 5)
            | ((self.wake as u8) << 3)
            | ((self.mode as u8) << 1)
            | self.toggle as u8
    }
}

/// N_RETRIES counts retransmissions, excluding the initial attempt (DS Table 25).
#[derive(Debug, Default, Clone, Copy, PartialEq, Eq)]
#[repr(u8)]
pub enum Retries {
    Zero = 0,
    One = 1,
    Two = 2,
    #[default]
    Three = 3,
}

/// CONTROL3 (DS Table 25). Automatic retries and resets default to disabled.
#[derive(Debug, Default, Clone, Copy, PartialEq, Eq)]
pub struct Control3 {
    /// Retry if no GoodCRC arrives.
    pub auto_retry: bool,
    pub retries: Retries,
    /// Send Soft_Reset if retries fail.
    pub auto_soft_reset: bool,
    /// Send a Hard Reset if Soft_Reset fails.
    pub auto_hard_reset: bool,
    /// Clear RX immediately after sending GoodCRC.
    pub bist_tmode: bool,
}

impl Control3 {
    /// Decode only persistent fields, never replaying SEND_HARD_RESET (DS Table 25).
    pub const fn from_bits(bits: u8) -> Self {
        Self {
            auto_retry: bits & 1 != 0,
            retries: match (bits >> 1) & 0b11 {
                0 => Retries::Zero,
                1 => Retries::One,
                2 => Retries::Two,
                _ => Retries::Three,
            },
            auto_soft_reset: bits & (1 << 3) != 0,
            auto_hard_reset: bits & (1 << 4) != 0,
            bist_tmode: bits & (1 << 5) != 0,
        }
    }

    pub const fn bits(self) -> u8 {
        ((self.bist_tmode as u8) << 5)
            | ((self.auto_hard_reset as u8) << 4)
            | ((self.auto_soft_reset as u8) << 3)
            | ((self.retries as u8) << 1)
            | self.auto_retry as u8
    }
}

/// CONTROL4 (DS Tables 16, 32). Only bit 0 is defined.
#[derive(Debug, Default, Clone, Copy, PartialEq, Eq)]
pub struct Control4 {
    /// Also stop on Ra on both pins when [Control2::rd_only] is set.
    pub exit_on_audio: bool,
}

// DS Table 22: INT_MASK, HOST_CUR and AUTO_PRE are persistent.
const CONTROL0_SETTINGS: u8 = 0b0010_1110;

// DS Table 22: self-clearing command, not a persistent setting.
const TX_START: u8 = 1;

// DS Table 23: self-clearing RX FIFO flush command.
const RX_FLUSH: u8 = 1 << 2;

// DS Table 25: self-clearing on-wire reset command.
const SEND_HARD_RESET: u8 = 1 << 6;

// Persistent fields only, excluding commands and reserved bits.
const CONTROL1_SETTINGS: u8 = Control1::from_bits(u8::MAX).bits();
const CONTROL3_SETTINGS: u8 = Control3::from_bits(u8::MAX).bits();

impl<B: I2c> Fusb302<B> {
    /// Replace CONTROL0 without starting transmission or flushing TX.
    /// Reject AUTO_PRE while automatic GoodCRC is enabled (DS p. 11).
    pub async fn set_control0(&mut self, settings: Control0) -> Result<(), RouteError<B::Error>> {
        if settings.auto_preamble {
            let [tx] = self
                .read(register::SWITCHES1)
                .await
                .map_err(RouteError::Bus)?;
            if tx & register::AUTO_CRC != 0 {
                return Err(RouteError::AutoPreamble);
            }
        }
        self.write(register::CONTROL0, settings.bits())
            .await
            .map_err(RouteError::Bus)
    }

    /// Replace CONTROL1 without flushing RX.
    pub async fn set_control1(&mut self, settings: Control1) -> Result<(), B::Error> {
        self.write(register::CONTROL1, settings.bits()).await
    }

    /// Verify the SOP filters and BIST_MODE2 without reading events (DS Table 23).
    pub async fn control1_matches(&mut self, settings: Control1) -> Result<bool, B::Error> {
        let [actual] = self.read(register::CONTROL1).await?;
        Ok(actual & CONTROL1_SETTINGS == settings.bits())
    }

    /// Replace CONTROL2, including the toggle enable bit.
    /// Stop an existing toggle before restarting. Before enabling, configure
    /// pull-up current and masks, then consume stale events (DS “Toggle Functionality”, Table 4).
    pub async fn set_control2(&mut self, settings: Control2) -> Result<(), RouteError<B::Error>> {
        if settings.toggle {
            self.check_toggle_route().await?;
        }
        self.write(register::CONTROL2, settings.bits())
            .await
            .map_err(RouteError::Bus)
    }

    /// Replace CONTROL3 without issuing SEND_HARD_RESET.
    pub async fn set_control3(&mut self, settings: Control3) -> Result<(), B::Error> {
        self.write(register::CONTROL3, settings.bits()).await
    }

    /// Set and verify TOG_EXIT_AUD before starting autonomous toggle.
    /// Does not start toggle or change CONTROL2 (DS Tables 24, 32).
    pub async fn set_control4(&mut self, settings: Control4) -> Result<(), RouteError<B::Error>> {
        self.check_toggle_stopped().await?;
        const TOG_EXIT_AUD: u8 = 1;
        self.write_checked(
            register::CONTROL4,
            u8::from(settings.exit_on_audio),
            TOG_EXIT_AUD,
        )
        .await
    }

    /// Check all persistent CONTROL3 fields, ignoring the command and
    /// reserved bits (DS Table 25).
    pub async fn control3_matches(&mut self, settings: Control3) -> Result<bool, B::Error> {
        let [actual] = self.read(register::CONTROL3).await?;
        Ok(actual & CONTROL3_SETTINGS == settings.bits())
    }

    /// Enable automatic RX discard after GoodCRC, or explicitly clear it
    /// after tester Hard Reset (FUSB302B/D Rev. 5 p. 12, Table 25). Requires
    /// exclusive, supervised ownership; configure AUTO_CRC with AUTO_PRE
    /// clear separately (DS p. 11).
    /// Preserves retry settings. Returns false on unsafe entry or failed
    /// readback; assume unknown state after any failure or cancellation.
    /// Disabling also clears automatic resets, never sends a reset.
    pub async fn set_bist_test_data(&mut self, enabled: bool) -> Result<bool, B::Error> {
        const RETRY: u8 = 0x07;
        const BIST_TMODE: u8 = 1 << 5;
        let [current] = self.read(register::CONTROL3).await?;
        let defined = CONTROL3_SETTINGS | SEND_HARD_RESET;
        if enabled && current & defined & !RETRY != 0 {
            return Ok(false);
        }
        let target = (current & RETRY) | if enabled { BIST_TMODE } else { 0 };
        self.write(register::CONTROL3, target).await?;
        let [actual] = self.read(register::CONTROL3).await?;
        Ok(actual & defined == target)
    }

    // Keep only R/W fields. Never echo reserved or self-clearing bits.
    async fn control0_command(&mut self, command: u8) -> Result<(), B::Error> {
        let [current] = self.read(register::CONTROL0).await?;
        self.write(register::CONTROL0, (current & CONTROL0_SETTINGS) | command)
            .await
    }

    /// Pulse TX_START (DS Table 22). The caller owns arbitration and must
    /// keep BIST_MODE2 off for packets. For a supervised carrier the caller
    /// must already have verified BIST_MODE2 and excluded pending packets.
    pub async fn start_tx(&mut self) -> Result<(), B::Error> {
        self.control0_command(TX_START).await
    }

    /// Pulse TX_START only with BIST_MODE2 set and the TX FIFO empty
    /// (DS Tables 22–23, 38). Returns false without writing otherwise.
    /// Checks are sequential; keep exclusive ownership and arrange an
    /// independent cutoff before enabling BIST.
    pub async fn start_bist_carrier(&mut self) -> Result<bool, B::Error> {
        // DS Table 23: select the alternating carrier instead of a packet.
        const BIST_MODE2: u8 = 1 << 4;
        let [control0, control1] = self.read(register::CONTROL0).await?;
        if control1 & BIST_MODE2 == 0 {
            return Ok(false);
        }
        let tx = self.status().await?.status1;
        if tx & (status1::TX_EMPTY | status1::TX_FULL) != status1::TX_EMPTY {
            return Ok(false);
        }
        self.write(
            register::CONTROL0,
            (control0 & CONTROL0_SETTINGS) | TX_START,
        )
        .await?;
        Ok(true)
    }

    /// Restart an attached sink's PD logic without resetting the Type-C route.
    /// Use only at a protocol recovery boundary with BIST off. Pass None
    /// on Hard Reset (VCONN must be off). For a local FIFO error only,
    /// an independently supervised VCONN source may pass the active CC and
    /// whether SOP″ reception is enabled (SOP′ is mandatory in this case).
    /// Never rewrites SWITCHES0 or re-enables lost power. The power role may be
    /// either: it only fills a bit of the GoodCRC, which is Cable Plug on SOP′.
    /// False means unsafe route or readback. Also check IRQs and live rails.
    pub async fn restart_pd(
        &mut self,
        powered: Option<(crate::cc::Cc, bool)>,
    ) -> Result<bool, B::Error> {
        // DS Tables 16, 18–28. One nondestructive burst ends before RESET.
        let mut cfg = self.read::<10>(register::SWITCHES0).await?;
        let pin = cfg[1] & 3;
        let route_ok = match powered {
            None => cfg[0] & 0xfc == pin << 2,
            Some((active, second)) => {
                let other = 3 ^ pin;
                pin == active as u8
                    && cfg[0] == (pin | pin << 2 | other << 4)
                    && cfg[1] & 0x10 == 0
                    && cfg[5] & CONTROL1_SETTINGS == 1 | (u8::from(second) << 1)
            }
        };
        if !matches!(pin, 1 | 2)
            || !route_ok
            || cfg[0] & pin == 0
            || cfg[1] & register::AUTO_CRC == 0
            || cfg[2] & 0x40 != 0
            || cfg[4] & 2 != 0
            || cfg[5] & 0x70 != 0
            || cfg[6] & 1 != 0
            || cfg[7] & 0x38 != 0
            || cfg[9] & 7 != 7
        {
            return Ok(false);
        }
        // Do not replay TX_START or SEND_HARD_RESET, even on a timeout.
        cfg[4] &= CONTROL0_SETTINGS;
        cfg[5] &= 3;
        cfg[7] &= 7;
        for (reg, value) in [
            (register::RESET, crate::Reset::PdLogic as u8),
            (register::CONTROL0, cfg[4] | 0x40),
            (register::CONTROL1, cfg[5] | RX_FLUSH),
            (register::CONTROL3, cfg[7]),
        ] {
            self.write(reg, value).await?;
        }
        let after = self.read::<10>(register::SWITCHES0).await?;
        // Compare defined settings and require command bits to have cleared.
        let masks = [0xff, 0xf7, 0x7f, 0xff, 0x6f, 0x77, 0xef, 0x7f, 0xff, 0x0f];
        Ok((0..cfg.len()).all(|i| (cfg[i] ^ after[i]) & masks[i] == 0))
    }

    /// Request TX FIFO flush without asserting TX_START (DS Table 22).
    pub async fn flush_tx(&mut self) -> Result<(), B::Error> {
        const TX_FLUSH: u8 = 1 << 6;
        self.control0_command(TX_FLUSH).await
    }

    /// Request RX FIFO flush (DS Table 23). Quiesce reception first to avoid discarding live traffic.
    pub async fn flush_rx(&mut self) -> Result<(), B::Error> {
        let [current] = self.read(register::CONTROL1).await?;
        self.flush_rx_with_control1(Control1::from_bits(current))
            .await
    }

    /// Replace CONTROL1 and flush RX in a single write (DS Table 23).
    /// Quiesce reception first to avoid discarding live traffic.
    pub async fn flush_rx_with_control1(&mut self, settings: Control1) -> Result<(), B::Error> {
        self.write(register::CONTROL1, settings.bits() | RX_FLUSH)
            .await
    }

    /// Request a Hard Reset on the wire; does not wait for I_HARDSENT (DS Tables 25, 35).
    pub async fn send_hard_reset(&mut self) -> Result<(), B::Error> {
        let [current] = self.read(register::CONTROL3).await?;
        self.send_hard_reset_with_control3(Control3::from_bits(current))
            .await
    }

    /// Replace CONTROL3 and request a Hard Reset in a single write (DS Table 25).
    /// Use after a separate read when the caller must track a possible send
    /// even if the command write fails or is cancelled.
    pub async fn send_hard_reset_with_control3(
        &mut self,
        settings: Control3,
    ) -> Result<(), B::Error> {
        self.write(register::CONTROL3, settings.bits() | SEND_HARD_RESET)
            .await
    }
}
