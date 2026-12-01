use crate::hardware::api::RadioDriver;

use crate::config::*;
use crate::params::{RadioBitrate, RadioParams};

use crate::pdu::{PduByte0, PduByte1};

use embassy_nrf::pac::radio::regs::Rxaddresses;
use embassy_nrf::{
    Peri,
    pac::{
        self,
        radio::vals::{self, Mode, Ru, S1incl, Txpower},
    },
    peripherals,
};

pub(crate) use crate::hardware::api::radio::RadioEvents;

pub(crate) struct Nrf54Radio {
    _radio: Peri<'static, peripherals::RADIO>,
}

impl Nrf54Radio {
    pub fn new(radio: Peri<'static, peripherals::RADIO>) -> Self {
        Self { _radio: radio }
    }

    fn set_radio_rampup_mode(&mut self) {
        pac::RADIO.timing().write(|w| {
            w.set_ru(RADIO_RAMPUP_MODE);
        });
    }

    fn set_radio_frequency(&mut self, bitrate: RadioBitrate) {
        pac::RADIO.mode().write(|w| w.set_mode(radio_mode(bitrate)));
    }

    fn configure_crc(&mut self) {
        let radio = pac::RADIO;

        radio.crcinit().write(|w| w.set_crcinit(0xFFFF));
        radio.crccnf().write(|w| {
            w.set_len(RADIO_CRC_LEN_MODE);
            w.set_skipaddr(RADIO_CRC_SKIPADDR);
        });

        // x^16 + x^12 + x^5 + 1
        radio.crcpoly().write(|w| w.set_crcpoly(0x11021));
    }

    fn configure_payload_format(&mut self, addr_base_len: u8) {
        let radio = pac::RADIO;

        radio.pcnf0().write(|w| {
            w.set_lflen(PduByte0::LENGTH_BIT_COUNT as u8);
            w.set_s0len(false);
            w.set_s1len(PduByte1::S1_BITS);

            w.set_s1incl(S1incl::Automatic);
            w.set_cilen(0);
            w.set_plen(RADIO_PREAMBLE_LEN_MODE);
            w.set_crcinc(vals::Crcinc::Exclude);
            w.set_termlen(0);
        });

        radio.pcnf1().write(|w| {
            w.set_maxlen(YIP_SUB_PACKET_SIZE as u8);
            w.set_statlen(0);
            w.set_endian(vals::Endian::Big);
            w.set_balen(addr_base_len);
            w.set_whiteen(true);
        });
    }

    fn set_base_addr(&mut self, params: &RadioParams) {
        use pac::radio::regs::Prefix0;
        use pac::radio::regs::Prefix1;

        let radio = pac::RADIO;

        radio.prefix0().write_value(Prefix0(params.prefix[0]));
        radio.prefix1().write_value(Prefix1(params.prefix[1]));
        radio.base0().write_value(params.base[0]);
        radio.base1().write_value(params.base[1]);
    }

    fn set_short(&mut self) {
        let radio = pac::RADIO;

        radio.shorts().write(|w| {
            w.set_ready_start(true);
            w.set_phyend_disable(true);
            w.set_address_rssistart(true);
        });
    }

    fn set_whiten_seed(&mut self, channel: u8) {
        pac::RADIO.datawhite().modify(|w| {
            w.set_iv((channel as u16 & 0x3F) | 0x40);
        });
    }
}

const fn radio_mode(bitrate: RadioBitrate) -> Mode {
    match bitrate {
        RadioBitrate::Mbit1 => Mode::Ble1mbit,
        RadioBitrate::Mbit2 => Mode::Ble2mbit,
        #[cfg(feature = "nrf54lm20")]
        RadioBitrate::Mbit4 => Mode::Nrf4mbit0bt6,
    }
}

pub(crate) const RADIO_RAMPUP_MODE: Ru = match YIP_RADIO_RAMPUP_MODE {
    RadioRampup::Normal => Ru::Legacy,
    RadioRampup::Fast => Ru::Fast,
};

pub(crate) const TX_POWER_INITIAL_INDEX: usize = index_of(TX_POWER, TX_POWER_INITIAL_DB);

pub(crate) const TX_POWER: &[Txpower] = &[
    Txpower::Neg16dBm,
    Txpower::Neg14dBm,
    Txpower::Neg12dBm,
    Txpower::Neg10dBm,
    Txpower::Neg9dBm,
    Txpower::Neg8dBm,
    Txpower::Neg7dBm,
    Txpower::Neg6dBm,
    Txpower::Neg5dBm,
    Txpower::Neg4dBm,
    Txpower::Neg3dBm,
    Txpower::Neg2dBm,
    Txpower::Neg1dBm,
    Txpower::_0dBm,
    Txpower::Pos1dBm,
    Txpower::Pos2dBm,
    Txpower::Pos3dBm,
    Txpower::Pos4dBm,
    Txpower::Pos5dBm,
    Txpower::Pos6dBm,
    Txpower::Pos7dBm,
    Txpower::Pos8dBm,
];

impl RadioDriver for Nrf54Radio {
    fn init(&mut self, params: &RadioParams) {
        self.set_radio_frequency(params.bitrate);
        self.configure_crc();
        self.set_base_addr(params);
        self.configure_payload_format(params.addr_base_len);
        self.set_short();
        self.set_radio_rampup_mode();
    }

    unsafe fn set_packetptr(&mut self, packet: *mut u8) {
        pac::RADIO.packetptr().write_value(packet as usize as u32);
    }

    fn set_txaddress(&mut self, pipe: u8) {
        pac::RADIO.txaddress().write(|w| w.set_txaddress(pipe));
    }

    fn set_rxaddress(&mut self, pipe: u8) {
        pac::RADIO
            .rxaddresses()
            .write_value(Rxaddresses(1u32 << pipe));
    }

    fn set_channel(&mut self, channel: u8) {
        pac::RADIO.frequency().write(|w| w.set_frequency(channel));

        self.set_whiten_seed(channel);
    }

    fn take_interrupt_events(&mut self) -> RadioEvents {
        let radio = embassy_nrf::pac::RADIO;
        let mut events = RadioEvents::default();

        #[cfg(feature = "ack-diagnostics")]
        {
            events.crc_error = radio.events_crcerror().read() != 0;
            radio.events_crcerror().write_value(0);
            events.end = radio.events_end().read() != 0;
            radio.events_end().write_value(0);
        }

        if radio.events_crcok().read() != 0 {
            radio.events_crcok().write_value(0);
            events.crc_ok = true;
        }

        if radio.events_disabled().read() != 0 {
            radio.events_disabled().write_value(0);
            events.disabled = true;
        }

        if radio.events_txready().read() != 0 {
            radio.events_txready().write_value(0);
            events.txready = true;
        }

        if radio.events_rxready().read() != 0 {
            radio.events_rxready().write_value(0);
            events.rxready = true;
        }

        events
    }

    fn get_rssi_sample(&mut self) -> u8 {
        pac::RADIO.rssisample().read().rssisample()
    }

    fn set_tx_power(&mut self, power: Txpower) {
        pac::RADIO.txpower().write(|w| w.set_txpower(power));
    }

    fn disable(&mut self) {
        pac::RADIO.tasks_disable().write_value(1);
        while pac::RADIO.events_disabled().read() == 0 {}
        pac::RADIO.events_disabled().write_value(0);
    }
}
