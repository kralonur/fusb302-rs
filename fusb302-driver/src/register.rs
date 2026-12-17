//! FUSB302B/D Rev. 5 (DS) register addresses and masks.
//! Burst start addresses below follow DS Table 16 and Figure 15.

pub(crate) const DEVICE_ID: u8 = 0x01;
pub(crate) const SWITCHES0: u8 = 0x02;
pub(crate) const SWITCHES1: u8 = 0x03;
pub(crate) const MEASURE: u8 = 0x04;
pub(crate) const SLICE: u8 = 0x05;
pub(crate) const CONTROL0: u8 = 0x06;
pub(crate) const CONTROL1: u8 = 0x07;
pub(crate) const CONTROL2: u8 = 0x08;
pub(crate) const CONTROL3: u8 = 0x09;
pub(crate) const MASK: u8 = 0x0a;
pub(crate) const POWER: u8 = 0x0b;
/// Write-only reset command address for fault reporting (DS Table 28).
pub const RESET: u8 = 0x0c;
pub(crate) const OCPREG: u8 = 0x0d;
pub(crate) const MASKA: u8 = 0x0e;
pub(crate) const MASKB: u8 = 0x0f;
// DS Table 16 and the Fairchild register map (see README); not 00h.
pub(crate) const CONTROL4: u8 = 0x10;
pub(crate) const STATUS0A: u8 = 0x3c;
pub(crate) const STATUS1A: u8 = 0x3d;
pub(crate) const INTERRUPTA: u8 = 0x3e;
pub(crate) const STATUS0: u8 = 0x40;
pub(crate) const STATUS1: u8 = 0x41;
/// DS Table 40: reads advance the FIFO, not the register address.
pub const FIFOS: u8 = 0x43;

// DS Table 19: SWITCHES1 automatic GoodCRC response enable.
pub(crate) const AUTO_CRC: u8 = 1 << 2;

/// Read-clear event registers (DS Tables 35, 36 and 39). Kept separate
/// from [Readable] so acknowledging events requires an explicit operation.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
#[repr(u8)]
pub enum Interrupt {
    A = INTERRUPTA,
    B = 0x3f,
    Main = 0x42,
}

/// Non-destructive single-byte reads (DS Table 16). Excludes write-only
/// RESET, read-clear interrupts, FIFOS and undefined addresses.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
#[repr(u8)]
pub enum Readable {
    DeviceId = DEVICE_ID,
    Switches0 = SWITCHES0,
    Switches1 = SWITCHES1,
    Measure = MEASURE,
    Slice = SLICE,
    Control0 = CONTROL0,
    Control1 = CONTROL1,
    Control2 = CONTROL2,
    Control3 = CONTROL3,
    Mask = MASK,
    Power = POWER,
    OcpReg = OCPREG,
    MaskA = MASKA,
    MaskB = MASKB,
    Control4 = CONTROL4,
    Status0A = STATUS0A,
    Status1A = STATUS1A,
    Status0 = STATUS0,
    Status1 = STATUS1,
}

/// DS Table 33. A new TX start or Hard Reset command clears failure status.
pub mod status0a {
    pub const HARDRST: u8 = 0x01;
    pub const SOFTRST: u8 = 0x02;
    /// Internal requests corresponding to POWER bits 3:2.
    pub const POWER: u8 = 0x0c;
    pub const RETRYFAIL: u8 = 0x10;
    pub const SOFTFAIL: u8 = 0x20;
}

/// DS Table 34. SOP flags describe the last enqueue, not the FIFO head.
pub mod status1a {
    pub const RXSOP: u8 = 0x01;
    pub const RXSOP1DB: u8 = 0x02;
    pub const RXSOP2DB: u8 = 0x04;
    pub const TOGSS: u8 = 0x38;
}

/// DS Table 37.
pub mod status0 {
    /// `BC_LVL[1:0]`: CC voltage band, not an attachment decision. Only valid
    /// with `PWR[2]`, the CC measurement path selected and no signaling (DS Tables 18, 27, 37).
    pub const BC_LVL: u8 = 0x03;
    /// CC wake indication.
    pub const WAKE: u8 = 0x04;
    /// A FIFO is full.
    pub const ALERT: u8 = 0x08;
    /// Last packet CRC result, only valid until the next SOP.
    pub const CRC_CHK: u8 = 0x10;
    /// COMP: comparator result against the MDAC level (DS Tables 20, 37).
    pub const COMP: u8 = 0x20;
    /// ACTIVITY: BMC transitions; BC_LVL/COMP are not meaningful then.
    pub const ACTIVITY: u8 = 0x40;
    /// VBUS comparator output, not proof of a particular voltage (DS Tables 10, 37, 39).
    pub const VBUSOK: u8 = 0x80;
}

/// DS Table 38.
pub mod status1 {
    /// Over-current or short on the VCONN switch.
    pub const OCP: u8 = 0x01;
    /// Device temperature too high.
    pub const OVRTEMP: u8 = 0x02;
    pub const TX_FULL: u8 = 0x04;
    pub const TX_EMPTY: u8 = 0x08;
    pub const RX_FULL: u8 = 0x10;
    pub const RX_EMPTY: u8 = 0x20;
    /// Last enqueued packet was SOP′, not necessarily the FIFO head.
    pub const RXSOP1: u8 = 0x40;
    /// Last enqueued packet was SOP″, not necessarily the FIFO head.
    pub const RXSOP2: u8 = 0x80;
}

/// DS Table 35.
pub mod interrupta {
    /// Hard Reset ordered set received.
    pub const I_HARDRST: u8 = 0x01;
    /// Soft_Reset packet received.
    pub const I_SOFTRST: u8 = 0x02;
    /// A sent packet was acknowledged with GoodCRC.
    pub const I_TXSENT: u8 = 0x04;
    /// Hard Reset ordered set sent.
    pub const I_HARDSENT: u8 = 0x08;
    /// Automatic packet retries failed.
    pub const I_RETRYFAIL: u8 = 0x10;
    /// Automatic Soft_Reset retries failed.
    pub const I_SOFTFAIL: u8 = 0x20;
    /// Toggle stopped because a device was detected.
    pub const I_TOGDONE: u8 = 0x40;
    /// VCONN over-current or over-temperature.
    pub const I_OCP_TEMP: u8 = 0x80;
}

/// DS Table 36.
pub mod interruptb {
    /// GoodCRC sent for an incoming packet with a correct CRC.
    pub const I_GCRCSENT: u8 = 0x01;
}

/// DS Table 39.
pub mod interrupt {
    /// Change in BC_LVL.
    pub const I_BC_LVL: u8 = 0x01;
    /// Transmit attempted during CC activity; not sent, the packet is received.
    pub const I_COLLISION: u8 = 0x02;
    /// CC wake detection.
    pub const I_WAKE: u8 = 0x04;
    /// A FIFO is full.
    pub const I_ALERT: u8 = 0x08;
    /// CRC_CHK newly valid: an incoming packet's CRC was checked.
    pub const I_CRC_CHK: u8 = 0x10;
    /// Comparator threshold crossing.
    pub const I_COMP_CHNG: u8 = 0x20;
    /// BMC activity started or stopped.
    pub const I_ACTIVITY: u8 = 0x40;
    /// VBUS threshold crossing.
    pub const I_VBUSOK: u8 = 0x80;
}
