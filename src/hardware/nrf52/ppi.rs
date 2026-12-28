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
    peripherals::{PPI_CH20, PPI_CH21, PPI_CH22, PPI_CH27, PPI_CH31},
    ppi::{ConfigurableChannel, Group},
};

/// Configurable channels the central routes through. `ack-diagnostics` adds
/// one for the ADDRESS capture.
pub(crate) const CENTRAL_PPI_CHANNEL_COUNT: usize = if cfg!(feature = "ack-diagnostics") {
    8
} else {
    7
};
/// Configurable channels the peripheral routes through. Its phases never need
/// more than six at once and rewrite the shared ones on entry.
pub(crate) const PERIPHERAL_PPI_CHANNEL_COUNT: usize = 6;

// Pre-programmed channels. Their endpoints are fixed in hardware to TIMER0 and
// RTC0, which is why both roles take those instances; only the fork is writable.
const FIXED_TIMER_COMPARE0_TXEN: usize = 20;
const FIXED_TIMER_COMPARE0_RXEN: usize = 21;
const FIXED_TIMER_COMPARE1_DISABLE: usize = 22;
const FIXED_RADIO_END_CAPTURE2: usize = 27;
const FIXED_RTC_COMPARE0_TIMER_START: usize = 31;

/// The pre-programmed PPI channels the central uses: `TIMER0.COMPARE[0]` to
/// `RADIO.TXEN` (20) and `RADIO.END` to `TIMER0.CAPTURE[2]` (27).
pub struct CentralFixedPpi {
    _owner: (),
}

impl CentralFixedPpi {
    pub fn new(_ch20: Peri<'static, PPI_CH20>, _ch27: Peri<'static, PPI_CH27>) -> Self {
        Self { _owner: () }
    }
}

/// The pre-programmed PPI channels the peripheral uses: `TIMER0.COMPARE[0]` to
/// `RADIO.RXEN` (21), `TIMER0.COMPARE[1]` to `RADIO.DISABLE` (22) and
/// `RTC0.COMPARE[0]` to `TIMER0.START` (31).
pub struct PeripheralFixedPpi {
    _owner: (),
}

impl PeripheralFixedPpi {
    pub fn new(
        _ch21: Peri<'static, PPI_CH21>,
        _ch22: Peri<'static, PPI_CH22>,
        _ch31: Peri<'static, PPI_CH31>,
    ) -> Self {
        Self { _owner: () }
    }
}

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
    #[inline(always)]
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

/// The channels a role routes its events through. Configurable channels are
/// addressed by their index in the array the application passed, pre-programmed
/// ones by their hardware number.
struct Channels<const N: usize> {
    channels: [PpiChannel<'static>; N],
    fixed: u32,
    all: u32,
}

impl<const N: usize> Channels<N> {
    fn new(channels: [PpiChannel<'static>; N], fixed: &[usize]) -> Self {
        let fixed = fixed
            .iter()
            .fold(0, |mask, &number| mask | (1u32 << number));
        let all = channels
            .iter()
            .fold(fixed, |mask, channel| mask | (1u32 << channel.number()));
        Self {
            channels,
            fixed,
            all,
        }
    }

    // Inlined so a phase change in the radio ISR is a run of register writes
    // even at `opt-level = "z"`.
    #[inline(always)]
    fn number(&self, channel: usize) -> usize {
        self.channels[channel].number()
    }

    fn mask(&self, channels: &[usize]) -> u32 {
        channels
            .iter()
            .fold(0, |mask, &channel| mask | (1u32 << self.number(channel)))
    }

    /// Route `event` to `task0` and optionally `task1`; returns the channel's mask.
    /// The channel must be disabled while its endpoints change.
    #[inline(always)]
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

    /// Change only the event and primary task of a channel `connect` installed,
    /// keeping its fork. The channel must be disabled.
    #[inline(always)]
    fn reroute(&self, channel: usize, event: Reg<u32, RW>, task: Reg<u32, W>) {
        let n = self.number(channel);
        let ppi = pac::PPI;

        ppi.ch(n).eep().write_value(event.as_ptr() as u32);
        ppi.ch(n).tep().write_value(task.as_ptr() as u32);
    }

    /// Change only the event of a channel `connect` installed. The channel
    /// must be disabled.
    #[inline(always)]
    fn set_event(&self, channel: usize, event: Reg<u32, RW>) {
        pac::PPI
            .ch(self.number(channel))
            .eep()
            .write_value(event.as_ptr() as u32);
    }

    /// Set the fork of pre-programmed channel `number`; returns the channel's mask.
    #[inline(always)]
    fn fork_fixed(&self, number: usize, task: Option<Reg<u32, W>>) -> u32 {
        debug_assert!(self.fixed & (1u32 << number) != 0);
        pac::PPI
            .fork(number)
            .tep()
            .write_value(task.map_or(0, |reg| reg.as_ptr() as u32));

        1u32 << number
    }

    fn clear_endpoints(&self) {
        let ppi = pac::PPI;
        for channel in &self.channels {
            let number = channel.number();

            ppi.ch(number).eep().write_value(0);
            ppi.ch(number).tep().write_value(0);
            ppi.fork(number).tep().write_value(0);
        }
        for number in 0..32 {
            if self.fixed & (1u32 << number) != 0 {
                ppi.fork(number).tep().write_value(0);
            }
        }
    }

    fn enable(&self, channels: u32) {
        pac::PPI.chenset().write_value(Chen(channels));
    }

    fn disable(&self) {
        pac::PPI.chenclr().write_value(Chen(self.all));
    }
}
