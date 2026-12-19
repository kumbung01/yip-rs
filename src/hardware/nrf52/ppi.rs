mod central;
mod peripheral;

pub(crate) use central::Nrf52CentralPpi;
pub(crate) use peripheral::Nrf52PeripheralPpi;

use core::marker::PhantomData;
use embassy_nrf::{
    Peri,
    pac::{
        self,
        common::{RW, Reg, W},
        ppi::regs::Chen,
    },
    ppi::{ConfigurableChannel, Group},
};

pub(crate) const YIP_PPI_CHANNEL_COUNT: usize = 12;

/// A configurable PPI channel owned by YIP. Only its number is kept, because the
/// routes are written through the PAC.
pub struct PpiChannel<'d> {
    number: u8,
    _owner: PhantomData<&'d mut ()>,
}

impl<'d, C: ConfigurableChannel> From<Peri<'d, C>> for PpiChannel<'d> {
    fn from(channel: Peri<'d, C>) -> Self {
        Self {
            number: channel.number() as u8,
            _owner: PhantomData,
        }
    }
}

impl PpiChannel<'_> {
    fn number(&self) -> usize {
        self.number as usize
    }
}

/// A PPI channel group owned by YIP, kept as its number like [`PpiChannel`].
pub struct PpiGroup<'d> {
    number: u8,
    _owner: PhantomData<&'d mut ()>,
}

impl<'d, G: Group> From<Peri<'d, G>> for PpiGroup<'d> {
    fn from(group: Peri<'d, G>) -> Self {
        Self {
            number: group.number() as u8,
            _owner: PhantomData,
        }
    }
}

impl PpiGroup<'_> {
    fn number(&self) -> usize {
        self.number as usize
    }
}

#[macro_export]
macro_rules! ppi_channels {
    ($($channel:expr),+ $(,)?) => {
        [$($crate::PpiChannel::from($channel)),+]
    };
}

#[macro_export]
macro_rules! ppi_groups {
    ($($group:expr),+ $(,)?) => {
        [$($crate::PpiGroup::from($group)),+]
    };
}

/// The channels a role routes its events through, addressed by their index in
/// the array the application passed.
struct Channels {
    channels: [PpiChannel<'static>; YIP_PPI_CHANNEL_COUNT],
    all: u32,
}

impl Channels {
    fn new(channels: [PpiChannel<'static>; YIP_PPI_CHANNEL_COUNT]) -> Self {
        let all = channels
            .iter()
            .fold(0, |mask, channel| mask | (1u32 << channel.number()));
        Self { channels, all }
    }

    fn number(&self, channel: usize) -> usize {
        self.channels[channel].number()
    }

    fn mask(&self, channels: &[usize]) -> u32 {
        channels
            .iter()
            .fold(0, |mask, &channel| mask | (1u32 << self.number(channel)))
    }

    /// Route `event` to `task0` and optionally `task1`; returns the channel's mask.
    fn connect(
        &self,
        channel: usize,
        event: Reg<u32, RW>,
        task0: Reg<u32, W>,
        task1: Option<Reg<u32, W>>,
    ) -> u32 {
        let n = self.number(channel);
        let ppi = pac::PPI;

        ppi.ch(n).eep().write_value(event.as_ptr() as u32);
        ppi.ch(n).tep().write_value(task0.as_ptr() as u32);
        ppi.fork(n)
            .tep()
            .write_value(task1.map_or(0, |reg| reg.as_ptr() as u32));

        1u32 << n
    }

    fn clear_endpoints(&self) {
        let ppi = pac::PPI;
        for channel in &self.channels {
            let number = channel.number();

            ppi.ch(number).eep().write_value(0);
            ppi.ch(number).tep().write_value(0);
            ppi.fork(number).tep().write_value(0);
        }
    }

    fn enable(&self, channels: u32) {
        pac::PPI.chenset().write_value(Chen(channels));
    }

    fn disable(&self) {
        pac::PPI.chenclr().write_value(Chen(self.all));
    }
}
