use crate::hardware::context::SlotContext;
use crate::hardware::{
    clock::{Nrf52CentralClock, Nrf52PeripheralClock},
    egu::{EguChannels, Nrf52Egu, Nrf52EguInstance},
    power::Nrf52Power,
    ppi::{
        CENTRAL_PPI_CHANNEL_COUNT, Nrf52CentralPpi, Nrf52PeripheralPpi,
        PERIPHERAL_PPI_CHANNEL_COUNT,
    },
    radio::Nrf52Radio,
};
// `ppi_channels!` and `ppi_groups!` name these types from the caller's crate.
pub use crate::hardware::ppi::{CentralFixedPpi, PeripheralFixedPpi, PpiChannel, PpiGroup};
use crate::params::Config;
use crate::session::YipSession;
use crate::{central, peripheral, register_egu};

use embassy_nrf::{
    Peri,
    interrupt::typelevel::{Binding, Handler},
    peripherals::{RADIO, RTC0, TIMER0},
};

pub(crate) struct CentralDevice {
    pub(crate) radio: Nrf52Radio,
    pub(crate) clock: Nrf52CentralClock,
    pub(crate) ppi: Nrf52CentralPpi,
    pub(crate) egu: Nrf52Egu,
    pub(crate) power: Nrf52Power,
    pub(crate) context: SlotContext,
}

pub(crate) struct PeripheralDevice {
    pub(crate) radio: Nrf52Radio,
    pub(crate) clock: Nrf52PeripheralClock,
    pub(crate) ppi: Nrf52PeripheralPpi,
    pub(crate) egu: Nrf52Egu,
    pub(crate) power: Nrf52Power,
    pub(crate) context: SlotContext,
}

/// Initialize the central with `W` links. Only values derived from `config`
/// are kept. `seed` starts the slot numbering and the links' Sync epochs.
///
/// The timer is TIMER0 because the pre-programmed PPI channels in `fixed` are
/// wired to it. `channels` takes seven configurable channels, eight with the
/// `ack-diagnostics` feature. `egu` takes channels 0, 1 and 2 of one EGU.
pub fn init_central<const W: usize, E>(
    radio: Peri<'static, RADIO>,
    timer: Peri<'static, TIMER0>,
    channels: [PpiChannel<'static>; CENTRAL_PPI_CHANNEL_COUNT],
    fixed: CentralFixedPpi,
    groups: [PpiGroup<'static>; 3],
    egu: EguChannels<E>,
    _irq: impl Binding<E::Interrupt, central::YipInterruptHandler>,
    seed: u32,
    config: Config,
) -> [YipSession; W]
where
    E: Nrf52EguInstance,
    central::YipInterruptHandler: Handler<E::Interrupt>,
{
    // Applies the anomaly 246 workaround before RADIO DMA can start.
    let power = Nrf52Power::new();
    // Sessions trigger this EGU to wake the role.
    let egu = Nrf52Egu::new(egu);
    register_egu(egu.regs());

    central::init(
        CentralDevice {
            radio: Nrf52Radio::new(radio),
            clock: Nrf52CentralClock::new(timer),
            ppi: Nrf52CentralPpi::new(channels, fixed, groups),
            egu,
            power,
            context: SlotContext {
                refslot: seed,
                ..SlotContext::default()
            },
        },
        config,
    )
}

/// Initialize peripheral `id`; RTC-to-TIMER ratio calibration blocks for about
/// 125 ms. Only values derived from `config` are kept.
///
/// The timer and RTC are TIMER0 and RTC0 because the pre-programmed PPI
/// channels in `fixed` are wired to them. `channels` takes six configurable
/// channels. `egu` takes channels 0, 1 and 2 of one EGU.
pub fn init_peripheral<E>(
    radio: Peri<'static, RADIO>,
    timer: Peri<'static, TIMER0>,
    rtc: Peri<'static, RTC0>,
    channels: [PpiChannel<'static>; PERIPHERAL_PPI_CHANNEL_COUNT],
    fixed: PeripheralFixedPpi,
    groups: [PpiGroup<'static>; 1],
    egu: EguChannels<E>,
    _irq: impl Binding<E::Interrupt, peripheral::YipInterruptHandler>,
    id: u8,
    config: Config,
) -> YipSession
where
    E: Nrf52EguInstance,
    peripheral::YipInterruptHandler: Handler<E::Interrupt>,
{
    // Applies the anomaly 246 workaround before RADIO DMA can start.
    let power = Nrf52Power::new();
    // Sessions trigger this EGU to wake the role.
    let egu = Nrf52Egu::new(egu);
    register_egu(egu.regs());

    peripheral::init(
        PeripheralDevice {
            radio: Nrf52Radio::new(radio),
            clock: Nrf52PeripheralClock::new(rtc, timer),
            ppi: Nrf52PeripheralPpi::new(channels, fixed, groups),
            egu,
            power,
            // A peripheral adopts the central's slot numbering on sync.
            context: SlotContext::default(),
        },
        id,
        config,
    )
}
