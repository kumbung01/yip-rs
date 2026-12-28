use embassy_nrf::{Peri, pac};

use super::{BridgeChannel, Channel, Group, PeriDomain, Radio, Routes, connect};
use crate::hardware::api::CentralPpi;
use crate::hardware::clock::Nrf54CentralClock;
use crate::hardware::egu::{Nrf54Egu, Trigger};

pub(crate) const CENTRAL_RADIO_CHANNEL_COUNT: usize = 5;

pub(crate) struct Nrf54CentralPpi {
    routes: Routes<CENTRAL_RADIO_CHANNEL_COUNT>,
    group: Group<'static, Radio>,
    completion_group: Group<'static, Radio>,
    rx_group: Group<'static, Radio>,
}

impl Nrf54CentralPpi {
    pub(crate) fn new<S: BridgeChannel>(
        radio_channels: [Channel<'static, Radio>; CENTRAL_RADIO_CHANNEL_COUNT],
        peri_channels: [Channel<'static, PeriDomain>; 1],
        peri_to_radio: (Peri<'static, S>, Peri<'static, S::Paired>),
        [group, completion_group, rx_group]: [Group<'static, Radio>; 3],
    ) -> Self {
        let mut this = Self {
            routes: Routes::new(radio_channels, peri_channels, peri_to_radio),
            group,
            completion_group,
            rx_group,
        };
        this.clear_all();
        this
    }

    fn clear_all(&mut self) {
        self.clear();
        self.routes.clear_endpoints();
    }
}

impl Drop for Nrf54CentralPpi {
    fn drop(&mut self) {
        self.clear_all();
    }
}

impl CentralPpi for Nrf54CentralPpi {
    type Clock = Nrf54CentralClock;
    type Egu = Nrf54Egu;

    fn clear(&mut self) {
        self.disable();
        self.group.clear();
        self.completion_group.clear();
        self.rx_group.clear();
        self.routes.active_mask = 0;
    }

    fn enable(&mut self) {
        self.routes.enable();
    }

    fn disable(&mut self) {
        self.routes.disable();
    }

    fn configure_central(&mut self, clock: &mut Nrf54CentralClock, egu: &mut Nrf54Egu) {
        self.clear_all();
        let radio = pac::RADIO;
        radio.shorts().modify(|w| {
            w.set_ready_start(true);
            w.set_rxready_start(false);
        });
        let timer = pac::TIMER10;
        let egu = egu.regs();
        let trigger = Trigger::TimeslotEnd.number();
        self.group.include(self.routes.radio_channels.number(1));
        // One-shot completion: timeout, CRCOK and CRCERROR publish on channel
        // 2, so one disable gates all.
        self.completion_group
            .include(self.routes.radio_channels.number(2));
        // RX-phase address disarm (channel 4).
        self.rx_group.include(self.routes.radio_channels.number(4));
        self.routes.connect_grtc(
            clock.grtc.number(),
            &[
                radio.subscribe_txen(),
                // Each slot counts from 0: after a silent slot the timer was
                // left running past CC0, after a reply it was stopped.
                timer.subscribe_clear(),
                timer.subscribe_start(),
                self.group.subscribe_en(),
                self.completion_group.subscribe_en(),
            ],
        );

        connect(
            self.routes.radio_channels.channel(1),
            &[radio.publish_disabled()],
            &[radio.subscribe_rxen(), self.group.subscribe_dis()],
        );

        connect(
            self.routes.radio_channels.channel(2),
            &[
                timer.publish_compare(0),
                radio.publish_crcok(),
                radio.publish_crcerror(),
            ],
            // A task subscribes to one channel only: TIMER STOP belongs to
            // channel 4 and CLEAR to channel 0, so completion leaves the timer
            // alone. CC0 cannot fire again before the next slot's CLEAR, and
            // channel 2 is disarmed until then anyway.
            &[
                egu.subscribe_trigger(trigger),
                radio.subscribe_disable(),
                self.completion_group.subscribe_dis(),
                self.rx_group.subscribe_dis(),
            ],
        );

        // CC0 is an address deadline. RXADDRESS also fires during our own TX,
        // so the disarm is armed only in RX: RXREADY enables channel 4, whose
        // RXADDRESS stops TIMER10 (CC0 can no longer fire) and disarms itself.
        // The radio always ends a matched packet with CRCOK or CRCERROR.
        connect(
            self.routes.radio_channels.channel(3),
            &[radio.publish_rxready()],
            &[self.rx_group.subscribe_en()],
        );
        connect(
            self.routes.radio_channels.channel(4),
            &[radio.publish_rxaddress()],
            &[timer.subscribe_stop(), self.rx_group.subscribe_dis()],
        );
        self.completion_group.disable();
        self.rx_group.disable();
        self.routes.activate(&[0, 1, 3]);
    }
}
