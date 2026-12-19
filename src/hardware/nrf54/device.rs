use crate::hardware::clock::{GrtcChannel, Nrf54CentralClock, Nrf54PeripheralClock};
use crate::hardware::context::SlotContext;
use crate::hardware::egu::Nrf54Egu;
use crate::hardware::power::Nrf54Power;
use crate::hardware::ppi::{
    BridgeChannel, CENTRAL_RADIO_CHANNEL_COUNT, Channel, Group as PpiGroup, Nrf54CentralPpi,
    Nrf54PeripheralPpi, PeriDomain, RADIO_CHANNEL_COUNT, Radio as RadioDomain,
};
use crate::hardware::radio::Nrf54Radio;
use crate::params::Config;
use crate::session::YipSession;
use crate::{central, peripheral, register_egu};

use embassy_nrf::{
    Peri,
    interrupt::typelevel::{Binding, EGU10},
    peripherals::{RADIO, TIMER10},
};

pub(crate) struct CentralDevice {
    pub(crate) radio: Nrf54Radio,
    pub(crate) clock: Nrf54CentralClock,
    pub(crate) ppi: Nrf54CentralPpi,
    pub(crate) egu: Nrf54Egu,
    pub(crate) power: Nrf54Power,
    pub(crate) context: SlotContext,
}

pub(crate) struct PeripheralDevice {
    pub(crate) radio: Nrf54Radio,
    pub(crate) clock: Nrf54PeripheralClock,
    pub(crate) ppi: Nrf54PeripheralPpi,
    pub(crate) egu: Nrf54Egu,
    pub(crate) power: Nrf54Power,
    pub(crate) context: SlotContext,
}

/// Initialize the central with `W` links. Only values derived from `config`
/// are kept. `seed` starts the slot numbering and the links' Sync epochs.
pub fn init_central<const W: usize, R, B>(
    radio: Peri<'static, RADIO>,
    timer: Peri<'static, TIMER10>,
    grtc: Peri<'static, R>,
    radio_channels: [Channel<'static, RadioDomain>; CENTRAL_RADIO_CHANNEL_COUNT],
    peri_channels: [Channel<'static, PeriDomain>; 1],
    bridge: (Peri<'static, B>, Peri<'static, B::Paired>),
    groups: [PpiGroup<'static, RadioDomain>; 3],
    _irq: impl Binding<EGU10, central::YipInterruptHandler>,
    seed: u32,
    config: Config,
) -> [YipSession; W]
where
    R: GrtcChannel,
    B: BridgeChannel,
{
    // Sessions trigger this EGU to wake the role.
    let egu = Nrf54Egu::new();
    register_egu(egu.regs());

    central::init(
        CentralDevice {
            radio: Nrf54Radio::new(radio),
            clock: Nrf54CentralClock::new(grtc, timer),
            ppi: Nrf54CentralPpi::new(radio_channels, peri_channels, bridge, groups),
            egu,
            power: Nrf54Power,
            context: SlotContext {
                refslot: seed,
                ..SlotContext::default()
            },
        },
        config,
    )
}

/// Initialize peripheral `id`; GRTC-to-TIMER ratio calibration blocks for about
/// 500 ms. Only values derived from `config` are kept.
pub fn init_peripheral<R, B>(
    radio: Peri<'static, RADIO>,
    timer: Peri<'static, TIMER10>,
    grtc: Peri<'static, R>,
    radio_channels: [Channel<'static, RadioDomain>; RADIO_CHANNEL_COUNT],
    peri_channels: [Channel<'static, PeriDomain>; 1],
    bridge: (Peri<'static, B>, Peri<'static, B::Paired>),
    groups: [PpiGroup<'static, RadioDomain>; 4],
    _irq: impl Binding<EGU10, peripheral::YipInterruptHandler>,
    id: u8,
    config: Config,
) -> YipSession
where
    R: GrtcChannel,
    B: BridgeChannel,
{
    // Sessions trigger this EGU to wake the role.
    let egu = Nrf54Egu::new();
    register_egu(egu.regs());

    peripheral::init(
        PeripheralDevice {
            radio: Nrf54Radio::new(radio),
            clock: Nrf54PeripheralClock::new(grtc, timer),
            ppi: Nrf54PeripheralPpi::new(radio_channels, peri_channels, bridge, groups),
            egu,
            power: Nrf54Power,
            // A peripheral adopts the central's slot numbering on sync.
            context: SlotContext::default(),
        },
        id,
        config,
    )
}
