use crate::hardware::context::SlotContext;
use crate::hardware::{
    clock::{Nrf52CentralClock, Nrf52PeripheralClock},
    egu::{Nrf52Egu, Nrf52EguInstance},
    power::Nrf52Power,
    ppi::{Nrf52CentralPpi, Nrf52PeripheralPpi, YIP_PPI_CHANNEL_COUNT},
    radio::Nrf52Radio,
};
// `ppi_channels!` and `ppi_groups!` name these types from the caller's crate.
pub use crate::hardware::ppi::{PpiChannel, PpiGroup};
use crate::params::Config;
use crate::session::YipSession;
use crate::{central, peripheral, register_egu};

use embassy_nrf::{
    Peri,
    interrupt::typelevel::{Binding, Handler},
    peripherals::RADIO,
    rtc::Instance as RtcInstance,
    timer::Instance as TimerInstance,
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
pub fn init_central<const W: usize, T, E>(
    radio: Peri<'static, RADIO>,
    timer: Peri<'static, T>,
    channels: [PpiChannel<'static>; YIP_PPI_CHANNEL_COUNT],
    groups: [PpiGroup<'static>; 3],
    egu: Peri<'static, E>,
    _irq: impl Binding<E::Interrupt, central::YipInterruptHandler>,
    seed: u32,
    config: Config,
) -> [YipSession; W]
where
    T: TimerInstance,
    E: Nrf52EguInstance,
    central::YipInterruptHandler: Handler<E::Interrupt>,
{
    // Sessions trigger this EGU to wake the role.
    let egu = Nrf52Egu::new(egu);
    register_egu(egu.regs());

    central::init(
        CentralDevice {
            radio: Nrf52Radio::new(radio),
            clock: Nrf52CentralClock::new(timer),
            ppi: Nrf52CentralPpi::new(channels, groups),
            egu,
            power: Nrf52Power,
            context: SlotContext {
                refslot: seed,
                ..SlotContext::default()
            },
        },
        config,
    )
}

/// Initialize peripheral `id`; RTC-to-TIMER ratio calibration blocks for about
/// 500 ms. Only values derived from `config` are kept.
pub fn init_peripheral<T, R, E>(
    radio: Peri<'static, RADIO>,
    timer: Peri<'static, T>,
    rtc: Peri<'static, R>,
    channels: [PpiChannel<'static>; YIP_PPI_CHANNEL_COUNT],
    groups: [PpiGroup<'static>; 1],
    egu: Peri<'static, E>,
    _irq: impl Binding<E::Interrupt, peripheral::YipInterruptHandler>,
    id: u8,
    config: Config,
) -> YipSession
where
    T: TimerInstance,
    R: RtcInstance,
    E: Nrf52EguInstance,
    peripheral::YipInterruptHandler: Handler<E::Interrupt>,
{
    // Sessions trigger this EGU to wake the role.
    let egu = Nrf52Egu::new(egu);
    register_egu(egu.regs());

    peripheral::init(
        PeripheralDevice {
            radio: Nrf52Radio::new(radio),
            clock: Nrf52PeripheralClock::new(rtc, timer),
            ppi: Nrf52PeripheralPpi::new(channels, groups),
            egu,
            power: Nrf52Power,
            // A peripheral adopts the central's slot numbering on sync.
            context: SlotContext::default(),
        },
        id,
        config,
    )
}
