use crate::hardware::egu::Trigger;
use embassy_nrf::{
    Peri,
    pac::{
        self,
        common::{RW, Reg},
        shared,
    },
};

mod central;
mod peripheral;
#[path = "ppi/resources.rs"]
mod resources;
pub(crate) use central::CENTRAL_RADIO_CHANNEL_COUNT;
pub(crate) use central::Nrf54CentralPpi;
pub(crate) use peripheral::Nrf54PeripheralPpi;
pub use resources::*;

#[macro_export]
macro_rules! ppi_channels {
    ($($channel:expr),+ $(,)?) => {
        [$(::core::convert::Into::into($channel)),+]
    };
}

#[macro_export]
macro_rules! ppi_groups {
    ($($group:expr),+ $(,)?) => {
        [$(::core::convert::Into::into($group)),+]
    };
}

pub(crate) const RADIO_CHANNEL_COUNT: usize = 11;

// Wiring never arms a channel. Publish/subscribe bindings remain fixed
// throughout connected RX/ACK; only CHEN masks change between states.
fn connect<D: Domain>(
    channel: &Channel<'_, D>,
    pubs: &[Reg<shared::regs::Publish, RW>],
    subs: &[Reg<shared::regs::Subscribe, RW>],
) {
    let ch = channel.number() as u8;
    for publish in pubs {
        publish.write(|w| {
            w.set_chidx(ch);
            w.set_en(true);
        });
    }
    for subscribe in subs {
        subscribe.write(|w| {
            w.set_chidx(ch);
            w.set_en(true);
        });
    }
}

/// The channels and the GRTC bridge a role routes its events through. A role
/// uses `N` radio-domain channels, addressed by their index.
struct Routes<const N: usize> {
    radio_channels: Channels<'static, Radio, N>,
    peri_channels: Channels<'static, PeriDomain, 1>,
    peri_to_radio: Ppib<'static>,
    grtc_channel: Option<usize>,
    active_mask: u32,
}

impl<const N: usize> Routes<N> {
    fn new<S: BridgeChannel>(
        radio_channels: [Channel<'static, Radio>; N],
        peri_channels: [Channel<'static, PeriDomain>; 1],
        peri_to_radio: (Peri<'static, S>, Peri<'static, S::Paired>),
    ) -> Self {
        Self {
            radio_channels: Channels::new(radio_channels),
            peri_channels: Channels::new(peri_channels),
            peri_to_radio: Ppib::new(peri_to_radio.0, peri_to_radio.1),
            grtc_channel: None,
            active_mask: 0,
        }
    }

    fn mask(&self, indices: &[usize]) -> u32 {
        indices
            .iter()
            .fold(0, |mask, &i| mask | (1 << self.radio_channels.number(i)))
    }

    fn activate(&mut self, indices: &[usize]) {
        self.active_mask = self.mask(indices);
        self.enable();
    }

    fn enable(&mut self) {
        pac::DPPIC10
            .chenset()
            .write_value(pac::dppic::regs::Chen(self.active_mask));
        self.peri_channels.enable();
    }

    fn disable(&mut self) {
        self.radio_channels.disable();
        self.peri_channels.disable();
    }

    /// Route the GRTC compare of `grtc_channel` across the bridge to `tasks`.
    fn connect_grtc(&mut self, grtc_channel: usize, tasks: &[Reg<shared::regs::Subscribe, RW>]) {
        self.grtc_channel = Some(grtc_channel);
        connect(
            self.peri_channels.channel(0),
            &[pac::GRTC.publish_compare(grtc_channel)],
            &[self.peri_to_radio.subscribe_send()],
        );
        connect(
            self.radio_channels.channel(0),
            &[self.peri_to_radio.publish_receive()],
            tasks,
        );
    }

    /// Unbind every publisher and subscriber either role may have installed.
    fn clear_endpoints(&mut self) {
        #[cfg(feature = "timing-diagnostics")]
        pac::TIMER10.subscribe_capture(0).write(|w| w.set_en(false));
        cortex_m::asm::dsb();
        if let Some(channel) = self.grtc_channel {
            pac::GRTC
                .publish_compare(channel)
                .write(|w| w.set_en(false));
        }
        self.peri_to_radio.disable();
        let radio = pac::RADIO;
        let timer = pac::TIMER10;
        for endpoint in [
            radio.subscribe_txen(),
            radio.subscribe_start(),
            radio.subscribe_rxen(),
            radio.subscribe_disable(),
            timer.subscribe_start(),
            timer.subscribe_stop(),
            timer.subscribe_clear(),
            timer.subscribe_capture(2),
        ] {
            endpoint.write(|w| w.set_en(false));
        }
        for endpoint in [
            radio.publish_disabled(),
            radio.publish_txready(),
            radio.publish_rxready(),
            radio.publish_crcok(),
            radio.publish_crcerror(),
            radio.publish_rxaddress(),
            timer.publish_compare(0),
            timer.publish_compare(1),
        ] {
            endpoint.write(|w| w.set_en(false));
        }
        for &trigger in Trigger::ALL {
            let index = trigger.number();
            pac::EGU10
                .subscribe_trigger(index)
                .write(|w| w.set_en(false));
            pac::EGU10
                .publish_triggered(index)
                .write(|w| w.set_en(false));
            if index >= 2 {
                pac::EGU10.events_triggered(index).write_value(0);
            }
        }
    }
}
