use embassy_nrf::pac::{radio::vals as radiovals, timer::vals as timervals};
use embassy_nrf::timer::Frequency;

use crate::config::RadioBitrate::*;

#[derive(PartialEq, Eq)]
pub(crate) enum UpdateResult {
    Updated,
    Failed,
}

// Yip limits
pub(crate) const YIP_MAX_LINK_COUNT: usize = 7;
pub(crate) const YIP_POOL_SIZE: usize = 16;

// Yip configs
pub(crate) const YIP_SLOTSIZE_US: u64 = if cfg!(feature = "350us-experimental") {
    350
} else {
    500
};
pub(crate) const YIP_PACKET_SIZE: usize = 251;
pub(crate) const YIP_SUB_PACKET_SIZE: usize = 18;
pub(crate) const CHANNELS: u32 = 39; // 39 channels

// timeslot constants
pub(crate) const ISR_MARGIN_US: u32 = 20;
pub(crate) const HEARTBEAT_DURATION_US: u32 = 500_000;
pub(crate) const PERIPHERAL_SYNC_TIMEOUT_US: u32 = 250_000;

pub(crate) const TIMEOUT_MARGIN_US: u32 = 10;
pub(crate) const TIMESLOT_MARGIN_US: u32 = 20;

// Conservative crystal budget, including temperature/load/aging as appropriate
// for the board. Keep the nominal-clock budget even after startup calibration.
pub(crate) const PERIPHERAL_LFCLK_PPM: u32 = 50;
pub(crate) const CENTRAL_SCHEDULE_PPM: u32 = 20;
pub(crate) const RELATIVE_CLOCK_PPM: u32 = PERIPHERAL_LFCLK_PPM + CENTRAL_SCHEDULE_PPM;
pub(crate) const BASE_RX_MARGIN_US: u32 = 30;

pub(crate) const TIMEOUT_LIMIT_US_CENTRAL: u32 = 1000_000;
pub(crate) const TIMEOUT_LIMIT_US_PERIPHERAL: u32 = 500_000;

// radio configs
pub enum RadioBitrate {
    _1mbit,
    _2mbit,
    #[cfg(feature = "nrf54lm20")]
    _4mbit,
}

#[allow(dead_code)] // Both ramp-up modes remain valid configuration choices.
pub enum RadioRampup {
    Normal,
    Fast,
}

pub(crate) const YIP_RADIO_BITRATE: RadioBitrate = RadioBitrate::_2mbit;
pub(crate) const YIP_RADIO_RAMPUP_MODE: RadioRampup = RadioRampup::Fast;
pub(crate) const RADIO_PREAMBLE_LEN_MODE: radiovals::Plen = radiovals::Plen::_16bit;

pub(crate) const RADIO_CRC_LEN_MODE: radiovals::Len = radiovals::Len::Two;
pub(crate) const RADIO_CRC_SKIPADDR: radiovals::Skipaddr = radiovals::Skipaddr::Skip;
pub(crate) const RADIO_RSSI_PADDING_BYTES: usize = 4;

// base addresses + prefixes per pipe
pub(crate) const RADIO_ADDR_PREFIX_0: [u8; 4] = [0xE7, 0xC2, 0xC3, 0xC4];
pub(crate) const RADIO_ADDR_PREFIX_1: [u8; 4] = [0xC5, 0xC6, 0xC7, 0xC8];
pub(crate) const RADIO_ADDR_BASE_0: [u8; 4] = [0xE7, 0xE7, 0xE7, 0xE7];
pub(crate) const RADIO_ADDR_BASE_1: [u8; 4] = [0xC2, 0xC2, 0xC2, 0xC2];

// timer configs
pub(crate) const TIMER_BITMODE: timervals::Bitmode = timervals::Bitmode::_32bit;
pub(crate) const TIMER_FREQUENCY_MODE: Frequency = Frequency::F1MHz;

// rtc configs
#[cfg(feature = "nrf52840")]
pub(crate) const RTC_PRESCALE: u32 = 0;

// rssi configs
pub(crate) const RSSI_BASELINE: u8 = 60;
pub(crate) const RSSI_DIFF_THRESHOLD_UP: i16 = 4;
pub(crate) const RSSI_DIFF_THRESHOLD_DN: i16 = -2;

pub(crate) const TX_POWER_INITIAL_DB: radiovals::Txpower = radiovals::Txpower::_0dBm;
pub(crate) const TX_POWER_SAMPLE_CNT: u8 = 8;

// constants for peripherals

// Reserve 3 RTC ticks before compare.
#[cfg(feature = "nrf52840")]
const RTC_COMPARE_MARGIN_TICKS: u32 = 3;

// radio derived constants
#[cfg(feature = "nrf52840")]
pub(crate) const RADIO_MARGIN_RTC_TICKS: u32 = {
    let ticks = us_to_rtc_ticks(ISR_MARGIN_US) as u32;
    if ticks < RTC_COMPARE_MARGIN_TICKS {
        RTC_COMPARE_MARGIN_TICKS
    } else {
        ticks
    }
};

pub(crate) const RADIO_CRC_LEN_BYTES: u32 = match RADIO_CRC_LEN_MODE {
    radiovals::Len::Disabled => 0,
    radiovals::Len::One => 1,
    radiovals::Len::Two => 2,
    radiovals::Len::Three => 3,
};

pub(crate) const RADIO_RAMPUP_US: u32 = match YIP_RADIO_RAMPUP_MODE {
    RadioRampup::Normal => 129,
    RadioRampup::Fast => 40,
};

#[cfg(feature = "nrf52840")]
pub(crate) const RTC_TICK_HZ: u32 = {
    debug_assert!(RTC_PRESCALE <= 4095);
    debug_assert!(32_768 % (RTC_PRESCALE + 1) == 0);

    32_768 / (RTC_PRESCALE + 1)
};

pub(crate) const TIMER_TICKS_PER_US: u32 = {
    let timer_tick_hz = TIMER_FREQUENCY_MODE.as_hz();
    debug_assert!(timer_tick_hz % 1_000_000 == 0);

    timer_tick_hz / 1_000_000
};

pub(crate) const TIMEOUT_MARGIN_TIMER_TICKS: u32 = TIMEOUT_MARGIN_US * TIMER_TICKS_PER_US;

// Maximum TX + RX chain delay across nRF52840 and nRF54L at the selected PHY.
// Zephyr's radio_nrf52840.h and radio_nrf54lx.h give identical BLE values.
pub(crate) const ACK_CHAIN_DELAY_TICKS: u32 = {
    let round_trip_ns = match YIP_RADIO_BITRATE {
        _1mbit => 2 * (600 + 9_400),
        _2mbit => 2 * (600 + 5_000),
        #[cfg(feature = "nrf54lm20")]
        _4mbit => 5_000, // Provisional round-trip budget pending measurement.
    };
    (round_trip_ns * TIMER_TICKS_PER_US).div_ceil(1_000)
};

pub(crate) const RADIO_BITS_PER_US: u32 = match YIP_RADIO_BITRATE {
    _1mbit => 1,
    _2mbit => 2,
    #[cfg(feature = "nrf54lm20")]
    _4mbit => 4,
};

pub(crate) const TIMER_TICKS_PER_BYTE: u32 = {
    debug_assert!(RADIO_BITS_PER_US > 0);
    debug_assert!((8 * TIMER_TICKS_PER_US) % RADIO_BITS_PER_US == 0);

    8 * TIMER_TICKS_PER_US / RADIO_BITS_PER_US
};

// pub(crate) const YIP_RADIO_RAMPUP_MODE: radiovals::Ru = radiovals::Ru::Default;
pub(crate) const RADIO_RAMPUP_TIMER_TICKS: u32 = RADIO_RAMPUP_US * TIMER_TICKS_PER_US;

pub(crate) const RADIO_ADDR_BALEN: u8 = if cfg!(feature = "350us-experimental") {
    3
} else {
    RADIO_ADDR_BASE_0.len() as u8
};
pub(crate) const RADIO_ADDR_BYTES: u8 = RADIO_ADDR_BALEN + 1; // BASE_ADDR[BALEN] + PREFIX[1]
pub(crate) const RADIO_ADDR_BITS: u32 = RADIO_ADDR_BYTES as u32 * 8;

pub(crate) const RADIO_PREAMBLE_BYTES: u8 = match RADIO_PREAMBLE_LEN_MODE {
    radiovals::Plen::_8bit => 1,
    radiovals::Plen::_16bit => 2,
    _ => panic!("unsupported preamble mode"),
};
pub(crate) const RADIO_PREAMBLE_BITS: u32 = RADIO_PREAMBLE_BYTES as u32 * 8;

pub(crate) const ADDR_DELAY_TICKS: u32 = RADIO_RAMPUP_TIMER_TICKS
    + (RADIO_PREAMBLE_BITS + RADIO_ADDR_BITS) * TIMER_TICKS_PER_US / RADIO_BITS_PER_US;

// Full-packet airtime: only nRF54 timing-diagnostics keeps a full-packet deadline.
#[cfg(feature = "nrf54lm20")]
pub(crate) const PACKETBUF_AIRTIME_TICKS: u32 =
    (core::mem::size_of::<crate::packetbuffer::PacketBuffer>() as u32 + RADIO_CRC_LEN_BYTES)
        * TIMER_TICKS_PER_BYTE;

// helper functions
#[inline]
#[cfg(feature = "nrf52840")]
pub(crate) const fn us_to_rtc_ticks(us: u32) -> u64 {
    (us as u64 * RTC_TICK_HZ as u64).div_ceil(1_000_000)
}

pub(crate) const fn us_to_timer_ticks64(us: u32) -> u64 {
    us as u64 * TIMER_TICKS_PER_US as u64
}

pub(crate) const fn us_to_timer_ticks32(us: u32) -> u32 {
    us * TIMER_TICKS_PER_US
}

#[cfg(feature = "nrf52840")]
pub(crate) const RTC_MASK: u32 = 0x00FF_FFFF;

#[inline]
#[cfg(feature = "nrf52840")]
pub(crate) const fn rtc_wrap(value: u32) -> u32 {
    value & RTC_MASK
}

#[inline]
#[cfg(feature = "nrf52840")]
pub(crate) const fn rtc_elapsed(now: u32, since: u32) -> u32 {
    rtc_wrap(now.wrapping_sub(since))
}

pub(crate) const fn index_of(values: &[radiovals::Txpower], target: radiovals::Txpower) -> usize {
    let mut i = 0;
    while i < values.len() {
        if values[i].to_bits() == target.to_bits() {
            return i;
        }
        i += 1;
    }
    panic!("value not found");
}

macro_rules! error {
    ($($arg:tt)*) => {
        #[cfg(feature = "defmt")]
        defmt::error!($($arg)*);
        #[cfg(feature = "log")]
        log::error!($($arg)*);
    };
}

macro_rules! link_diagnostic {
    ($($arg:tt)*) => {{
        #[cfg(all(feature = "link-diagnostics", feature = "defmt"))]
        defmt::info!($($arg)*);
        #[cfg(all(feature = "link-diagnostics", feature = "log"))]
        log::info!($($arg)*);
    }};
}
