use crate::hardware::api::EguDriver;

use embassy_nrf::{
    Peri,
    egu::{Channel, Egu as EmbassyEgu},
    interrupt, pac,
};

use embassy_nrf::interrupt::typelevel::Interrupt as _;

pub(crate) struct Nrf52Egu {
    _egu: EmbassyEgu<'static>,
    regs: pac::egu::Egu,
    irq: interrupt::Interrupt,
}

impl Nrf52Egu {
    pub fn new<E: Nrf52EguInstance>((egu, _, _): EguChannels<E>) -> Self {
        let regs = <E as Nrf52EguInstance>::regs();

        Self {
            _egu: EmbassyEgu::new(egu),
            irq: E::Interrupt::IRQ,
            regs,
        }
    }

    pub(crate) fn regs(&self) -> pac::egu::Egu {
        self.regs
    }

    fn disable_interrupt(&self, trigger: Trigger) {
        self.regs
            .intenclr()
            .write(|w| w.set_triggered(trigger.number(), true));
    }
}

#[derive(Clone, Copy, Debug, Eq, PartialEq)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
pub(crate) enum Trigger {
    TimeslotEnd = 0,
    Start = 1,
    /// ACK START fallback relay; its interrupt is never enabled.
    AckStart = 2,
}

impl Trigger {
    const ALL: &'static [Self] = &[Self::TimeslotEnd, Self::Start, Self::AckStart];

    pub(crate) const fn number(self) -> usize {
        self as usize
    }

    fn from_index(index: usize) -> Option<Self> {
        Self::ALL
            .iter()
            .copied()
            .find(|trigger| trigger.number() == index)
    }
}

/// Channels 0, 1 and 2 of one EGU, in `Trigger` order.
///
/// The driver also owns the instance's interrupt enables, so the remaining
/// channels are free for PPI use only, not for interrupts.
pub type EguChannels<E> = (
    Peri<'static, E>,
    Peri<'static, <E as Nrf52EguInstance>::Ch1>,
    Peri<'static, <E as Nrf52EguInstance>::Ch2>,
);

/// Channel 0 of an EGU. It names the other two channels, so channels of
/// different EGUs cannot be mixed.
pub trait Nrf52EguInstance: Channel {
    type Ch1: Channel;
    type Ch2: Channel;

    fn regs() -> pac::egu::Egu;
}

macro_rules! impl_egu_regs {
    ($($reg:ident: $ch0:ident, $ch1:ident, $ch2:ident;)+) => {
        $(
            impl Nrf52EguInstance for embassy_nrf::peripherals::$ch0 {
                type Ch1 = embassy_nrf::peripherals::$ch1;
                type Ch2 = embassy_nrf::peripherals::$ch2;

                fn regs() -> pac::egu::Egu {
                    pac::$reg
                }
            }
        )+
    };
}

impl_egu_regs!(
    EGU0: EGU0_CH0, EGU0_CH1, EGU0_CH2;
    EGU1: EGU1_CH0, EGU1_CH1, EGU1_CH2;
    EGU2: EGU2_CH0, EGU2_CH1, EGU2_CH2;
    EGU3: EGU3_CH0, EGU3_CH1, EGU3_CH2;
    EGU4: EGU4_CH0, EGU4_CH1, EGU4_CH2;
    EGU5: EGU5_CH0, EGU5_CH1, EGU5_CH2;
);

// Keep the chip's IRQ names out of the common role implementations.
macro_rules! impl_yip_egu_handlers {
    () => {
        $crate::isr::impl_yip_egu_handlers!(
            EGU0_SWI0, EGU1_SWI1, EGU2_SWI2, EGU3_SWI3, EGU4_SWI4, EGU5_SWI5,
        );
    };
}

pub(crate) use impl_yip_egu_handlers;

impl EguDriver for Nrf52Egu {
    type Registers = pac::egu::Egu;
    type Trigger = Trigger;

    fn irq(&self) -> interrupt::Interrupt {
        self.irq
    }

    fn select_interrupt(&mut self, trigger: Trigger) {
        self.regs
            .inten()
            .write(|w| w.set_triggered(trigger.number(), true));
    }

    fn get_and_clear_triggered(&mut self) -> Option<Trigger> {
        let enabled = self.regs.intenset().read().0;
        let trigger = Trigger::from_index(enabled.trailing_zeros() as usize)
            .filter(|trigger| self.regs.events_triggered(trigger.number()).read() != 0)?;

        self.disable_interrupt(trigger);
        self.clear_triggered(trigger);

        Some(trigger)
    }

    fn clear_triggered(&mut self, trigger: Trigger) {
        self.regs.events_triggered(trigger.number()).write_value(0);
    }

    fn clear_all(&mut self) {
        for &trigger in Trigger::ALL {
            self.disable_interrupt(trigger);
            self.clear_triggered(trigger);
        }
    }

    fn trigger_regs(regs: &pac::egu::Egu, trigger: Trigger) {
        regs.tasks_trigger(trigger.number()).write_value(1);
    }
}
