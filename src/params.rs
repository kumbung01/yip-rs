//! Runtime link configuration and the values derived from it.
//!
//! `Config` is only an input: `init` derives the parameter sets below and the
//! roles and drivers keep those, never the `Config` itself. The setters are
//! `const`; derivation and its checks run in `init`.
//!
//! Buffer sizes, PDU layout and timer tick rate stay build constants in
//! `config.rs`.

use crate::config::{
    RADIO_CRC_LEN_BYTES, RADIO_PREAMBLE_BITS, RADIO_RAMPUP_TIMER_TICKS, TIMER_TICKS_PER_US,
};
use crate::packetbuffer::PacketBuffer;
use crate::pdu::{PduByte0, PduByte1};

/// On-air bitrate. Central and peripheral must use the same value.
#[derive(Clone, Copy, PartialEq, Eq)]
pub enum RadioBitrate {
    Mbit1,
    Mbit2,
    #[cfg(feature = "_nrf54")]
    Mbit4,
}

impl RadioBitrate {
    const fn bits_per_us(self) -> u32 {
        match self {
            Self::Mbit1 => 1,
            Self::Mbit2 => 2,
            #[cfg(feature = "_nrf54")]
            Self::Mbit4 => 4,
        }
    }

    /// Shortest slot that completes a full exchange without skipping slots.
    /// 4 Mbit: measured, no skipped slot at 250 us with the central at 64 or
    /// 128 MHz. 2 Mbit: the slot size already in use, above the computed
    /// exchange time of about 320 us. 1 Mbit has no limit set.
    const fn min_slot_us(self) -> u32 {
        match self {
            Self::Mbit1 => 1,
            Self::Mbit2 => 350,
            #[cfg(feature = "_nrf54")]
            Self::Mbit4 => 250,
        }
    }

    // Maximum TX + RX chain delay across nRF52840 and nRF54L at this PHY.
    // Zephyr's radio_nrf52840.h and radio_nrf54lx.h give identical BLE values.
    const fn ack_round_trip_ns(self) -> u32 {
        match self {
            Self::Mbit1 => 2 * (600 + 9_400),
            Self::Mbit2 => 2 * (600 + 5_000),
            #[cfg(feature = "_nrf54")]
            // Measured as reply ADDRESS minus nominal airtime: nRF54LM20 central,
            // nRF54L15 peripheral, 6 to 7 us (average 6.95) over 380 exchanges.
            // The same measurement at 2 Mbit gives 11.5 us against 11.2 above.
            Self::Mbit4 => 7_000,
        }
    }
}

/// Link settings passed to `init_central` and `init_peripheral`.
///
/// Start from [`Config::new`] (or `Config::default()`) and chain `set_*`
/// calls. Everything is `const`, so one `const` value can be shared by the
/// central and peripheral firmware:
///
/// ```ignore
/// const CONFIG: yip::Config = yip::Config::new().set_slot_us(350).set_addr_base_len(3);
/// ```
///
/// Slot size, bitrate, addresses and heartbeat period must match on both ends.
#[derive(Clone, Copy)]
pub struct Config {
    slot_us: u32,
    bitrate: RadioBitrate,
    addr_base_len: u8,
    base_addrs: [[u8; 4]; 2],
    addr_prefixes: [u8; 8],
    heartbeat_us: u32,
    sync_timeout_us: u32,
    central_timeout_us: u32,
    peripheral_timeout_us: u32,
    peripheral_lfclk_ppm: u32,
    central_schedule_ppm: u32,
    keep_hfclk: bool,
}

impl Config {
    pub const fn new() -> Self {
        Self {
            slot_us: 500,
            bitrate: RadioBitrate::Mbit2,
            addr_base_len: 4,
            base_addrs: [[0xE7; 4], [0xC2; 4]],
            addr_prefixes: [0xE7, 0xC2, 0xC3, 0xC4, 0xC5, 0xC6, 0xC7, 0xC8],
            heartbeat_us: 500_000,
            sync_timeout_us: 250_000,
            central_timeout_us: 1_000_000,
            peripheral_timeout_us: 500_000,
            // Conservative crystal budget, including temperature/load/aging as
            // appropriate for the board. Keep the nominal-clock budget even
            // after startup calibration.
            peripheral_lfclk_ppm: 50,
            central_schedule_ppm: 20,
            keep_hfclk: false,
        }
    }

    /// Central slot duration in microseconds. The peripheral learns it from Sync.
    ///
    /// `init` panics below the minimum for the bitrate: 350 us at 2 Mbit,
    /// 250 us at 4 Mbit.
    pub const fn set_slot_us(mut self, slot_us: u32) -> Self {
        assert!(slot_us > 0, "slot_us must be greater than 0");
        self.slot_us = slot_us;
        self
    }

    pub const fn set_bitrate(mut self, bitrate: RadioBitrate) -> Self {
        self.bitrate = bitrate;
        self
    }

    /// Base address length in bytes (RADIO `BALEN`), 2 to 4. The on-air
    /// address is this plus one prefix byte.
    pub const fn set_addr_base_len(mut self, len: u8) -> Self {
        assert!(len >= 2 && len <= 4, "addr_base_len must be 2, 3 or 4");
        self.addr_base_len = len;
        self
    }

    /// Base addresses: `[0]` for pipe 0, `[1]` for pipes 1 to 7.
    pub const fn set_base_addrs(mut self, base_addrs: [[u8; 4]; 2]) -> Self {
        self.base_addrs = base_addrs;
        self
    }

    /// Base address of pipe 0 (RADIO `BASE0`).
    pub const fn set_base0(mut self, base: [u8; 4]) -> Self {
        self.base_addrs[0] = base;
        self
    }

    /// Base address of pipes 1 to 7 (RADIO `BASE1`).
    pub const fn set_base1(mut self, base: [u8; 4]) -> Self {
        self.base_addrs[1] = base;
        self
    }

    /// Address prefix byte of each pipe.
    pub const fn set_addr_prefixes(mut self, prefixes: [u8; 8]) -> Self {
        self.addr_prefixes = prefixes;
        self
    }

    /// Idle heartbeat period in microseconds.
    pub const fn set_heartbeat_us(mut self, heartbeat_us: u32) -> Self {
        assert!(heartbeat_us > 0, "heartbeat_us must be greater than 0");
        self.heartbeat_us = heartbeat_us;
        self
    }

    /// Peripheral scan window per channel while looking for Sync.
    pub const fn set_sync_timeout_us(mut self, sync_timeout_us: u32) -> Self {
        self.sync_timeout_us = sync_timeout_us;
        self
    }

    /// Central drops a link after this long without a valid reply.
    pub const fn set_central_timeout_us(mut self, timeout_us: u32) -> Self {
        self.central_timeout_us = timeout_us;
        self
    }

    /// Peripheral rescans after this long without a valid poll.
    pub const fn set_peripheral_timeout_us(mut self, timeout_us: u32) -> Self {
        self.peripheral_timeout_us = timeout_us;
        self
    }

    /// Peripheral low-frequency crystal tolerance, widening its RX windows.
    pub const fn set_peripheral_lfclk_ppm(mut self, ppm: u32) -> Self {
        self.peripheral_lfclk_ppm = ppm;
        self
    }

    /// Central slot schedule tolerance, widening the peripheral's RX windows.
    pub const fn set_central_schedule_ppm(mut self, ppm: u32) -> Self {
        self.central_schedule_ppm = ppm;
        self
    }

    /// nRF52 peripheral: keep the external high-frequency clock running
    /// between radio slots (USB needs it). Ignored by the nRF54 backend.
    pub const fn set_keep_hfclk(mut self, keep: bool) -> Self {
        self.keep_hfclk = keep;
        self
    }
}

impl Default for Config {
    fn default() -> Self {
        Self::new()
    }
}

/// Builds a [`Config`] from `field: value` pairs; fields left out keep the
/// [`Config::new`] defaults. Each field maps to the `set_*` method of the same
/// name, so the result is usable in a `const`:
///
/// ```ignore
/// const CONFIG: yip::Config = yip::config! {
///     base_addrs: [[0x11, 0x22, 0x33, 0x44], [0xA1, 0xA2, 0xA3, 0xA4]],
///     addr_prefixes: [0xE7, 0xC2, 0xC3, 0xC4, 0xC5, 0xC6, 0xC7, 0xC8],
///     slot_us: 350,
/// };
/// ```
#[macro_export]
macro_rules! config {
    (@set $c:expr;) => { $c };
    (@set $c:expr; slot_us: $v:expr, $($rest:tt)*) => {
        $crate::config!(@set $c.set_slot_us($v); $($rest)*)
    };
    (@set $c:expr; bitrate: $v:expr, $($rest:tt)*) => {
        $crate::config!(@set $c.set_bitrate($v); $($rest)*)
    };
    (@set $c:expr; addr_base_len: $v:expr, $($rest:tt)*) => {
        $crate::config!(@set $c.set_addr_base_len($v); $($rest)*)
    };
    (@set $c:expr; base_addrs: $v:expr, $($rest:tt)*) => {
        $crate::config!(@set $c.set_base_addrs($v); $($rest)*)
    };
    (@set $c:expr; base0: $v:expr, $($rest:tt)*) => {
        $crate::config!(@set $c.set_base0($v); $($rest)*)
    };
    (@set $c:expr; base1: $v:expr, $($rest:tt)*) => {
        $crate::config!(@set $c.set_base1($v); $($rest)*)
    };
    (@set $c:expr; addr_prefixes: $v:expr, $($rest:tt)*) => {
        $crate::config!(@set $c.set_addr_prefixes($v); $($rest)*)
    };
    (@set $c:expr; heartbeat_us: $v:expr, $($rest:tt)*) => {
        $crate::config!(@set $c.set_heartbeat_us($v); $($rest)*)
    };
    (@set $c:expr; sync_timeout_us: $v:expr, $($rest:tt)*) => {
        $crate::config!(@set $c.set_sync_timeout_us($v); $($rest)*)
    };
    (@set $c:expr; central_timeout_us: $v:expr, $($rest:tt)*) => {
        $crate::config!(@set $c.set_central_timeout_us($v); $($rest)*)
    };
    (@set $c:expr; peripheral_timeout_us: $v:expr, $($rest:tt)*) => {
        $crate::config!(@set $c.set_peripheral_timeout_us($v); $($rest)*)
    };
    (@set $c:expr; peripheral_lfclk_ppm: $v:expr, $($rest:tt)*) => {
        $crate::config!(@set $c.set_peripheral_lfclk_ppm($v); $($rest)*)
    };
    (@set $c:expr; central_schedule_ppm: $v:expr, $($rest:tt)*) => {
        $crate::config!(@set $c.set_central_schedule_ppm($v); $($rest)*)
    };
    (@set $c:expr; keep_hfclk: $v:expr, $($rest:tt)*) => {
        $crate::config!(@set $c.set_keep_hfclk($v); $($rest)*)
    };
    (@set $c:expr; $key:ident: $($rest:tt)*) => {
        compile_error!(concat!("unknown yip::Config field: ", stringify!($key)))
    };
    ($($key:ident: $value:expr),* $(,)?) => {
        $crate::config!(@set $crate::Config::new(); $($key: $value,)*)
    };
}

/// RADIO register values, written once by `RadioDriver::init`.
pub(crate) struct RadioParams {
    pub bitrate: RadioBitrate,
    pub addr_base_len: u8,
    /// `BASE0`, `BASE1`.
    pub base: [u32; 2],
    /// `PREFIX0`, `PREFIX1`.
    pub prefix: [u32; 2],
}

impl RadioParams {
    pub(crate) const fn derive(config: &Config) -> Self {
        let p = config.addr_prefixes;
        Self {
            bitrate: config.bitrate,
            addr_base_len: config.addr_base_len,
            base: [
                u32::from_le_bytes(config.base_addrs[0]),
                u32::from_le_bytes(config.base_addrs[1]),
            ],
            prefix: [
                u32::from_le_bytes([p[0], p[1], p[2], p[3]]),
                u32::from_le_bytes([p[4], p[5], p[6], p[7]]),
            ],
        }
    }
}

/// Timing values kept by the clock driver. Each backend reads its own subset.
#[allow(dead_code)]
#[derive(Clone, Copy)]
pub(crate) struct ClockParams {
    pub slot_us: u32,
    /// Ramp-up, preamble and address: TX start to the peer's ADDRESS event.
    pub addr_delay_ticks: u32,
    /// LENGTH and S1 fields.
    pub header_ticks: u32,
    pub ticks_per_byte: u32,
    pub ack_chain_delay_ticks: u32,
    pub sync_timeout_ticks: u32,
    /// Peripheral LFCLK plus central schedule tolerance.
    pub relative_clock_ppm: u32,
    /// Full-packet airtime: only nRF54 timing-diagnostics keeps a full-packet deadline.
    pub packet_airtime_ticks: u32,
    /// One slot in 32.768 kHz cycles, rounded up, plus two cycles of guard.
    pub slot_lfclk_cycles: u16,
    pub keep_hfclk: bool,
}

impl ClockParams {
    /// Used until the clock driver's `configure` runs.
    pub(crate) const DEFAULT: Self = Self::derive(&Config::new());

    pub(crate) const fn derive(config: &Config) -> Self {
        // Checked here rather than in the setters, which may run in any order.
        assert!(
            config.slot_us >= config.bitrate.min_slot_us(),
            "slot_us is below the minimum for the bitrate (350 us at 2 Mbit, 250 us at 4 Mbit)"
        );
        let bits_per_us = config.bitrate.bits_per_us();
        assert!((8 * TIMER_TICKS_PER_US) % bits_per_us == 0);
        let ticks_per_byte = 8 * TIMER_TICKS_PER_US / bits_per_us;

        // BASE_ADDR[BALEN] + PREFIX[1]
        let addr_bits = (config.addr_base_len as u32 + 1) * 8;
        let header_bits = PduByte0::LENGTH_BIT_COUNT as u32 + PduByte1::S1_BITS as u32;

        Self {
            slot_us: config.slot_us,
            addr_delay_ticks: RADIO_RAMPUP_TIMER_TICKS
                + (RADIO_PREAMBLE_BITS + addr_bits) * TIMER_TICKS_PER_US / bits_per_us,
            header_ticks: (header_bits * TIMER_TICKS_PER_US).div_ceil(bits_per_us),
            ticks_per_byte,
            ack_chain_delay_ticks: (config.bitrate.ack_round_trip_ns() * TIMER_TICKS_PER_US)
                .div_ceil(1_000),
            sync_timeout_ticks: config.sync_timeout_us * TIMER_TICKS_PER_US,
            relative_clock_ppm: config.peripheral_lfclk_ppm + config.central_schedule_ppm,
            packet_airtime_ticks: (core::mem::size_of::<PacketBuffer>() as u32
                + RADIO_CRC_LEN_BYTES)
                * ticks_per_byte,
            slot_lfclk_cycles: {
                let cycles = (config.slot_us as u64 * 32_768).div_ceil(1_000_000) + 2;
                if cycles > u16::MAX as u64 {
                    u16::MAX
                } else {
                    cycles as u16
                }
            },
            keep_hfclk: config.keep_hfclk,
        }
    }
}

/// Slot counts kept by the central role.
#[derive(Clone, Copy)]
pub(crate) struct CentralParams {
    pub slot_us: u32,
    /// Slots without a valid reply before a link is dropped.
    pub timeout_slots: u32,
    /// Only the nRF52 ACK diagnostics report per heartbeat period.
    #[allow(dead_code)]
    pub heartbeat_slots: u32,
}

impl CentralParams {
    pub(crate) const fn derive(config: &Config) -> Self {
        Self {
            slot_us: config.slot_us,
            timeout_slots: config.central_timeout_us.div_ceil(config.slot_us),
            heartbeat_slots: config.heartbeat_us.div_ceil(config.slot_us),
        }
    }
}

/// Periods kept by the peripheral role; slot counts follow from Sync.
#[derive(Clone, Copy)]
pub(crate) struct PeripheralParams {
    pub heartbeat_us: u32,
    pub timeout_ticks: u32,
}

impl PeripheralParams {
    pub(crate) const fn derive(config: &Config) -> Self {
        Self {
            heartbeat_us: config.heartbeat_us,
            timeout_ticks: config.peripheral_timeout_us * TIMER_TICKS_PER_US,
        }
    }
}
