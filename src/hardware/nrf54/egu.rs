use crate::hardware::api::EguDriver;

use core::sync::atomic::{AtomicBool, Ordering};

use embassy_nrf::{
    interrupt,
    pac::{self, egu},
};

use embassy_nrf::interrupt::typelevel::Interrupt as _;

pub(crate) struct Nrf54Egu {
    regs: egu::Egu,
    irq: interrupt::Interrupt,
}

// Embassy does not expose an EGU10 ownership token on this chip.
static EGU10_TAKEN: AtomicBool = AtomicBool::new(false);

impl Nrf54Egu {
    pub fn new() -> Self {
        let already_taken = EGU10_TAKEN.swap(true, Ordering::Relaxed);
        debug_assert!(
            !already_taken,
            "EGU10 is already in use"
        );

        Self {
            irq: interrupt::typelevel::EGU10::IRQ,
            regs: pac::EGU10,
        }
    }

    pub(crate) fn regs(&self) -> egu::Egu {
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
    TimeslotEnd,
    Start,
    Rx(Rx),
    HbWait(HbWait),
    TxAck(TxAck),
}

macro_rules! state_triggers {
    ($($state:ident { $($name:ident = $number:literal),+ $(,)? })+) => {
        $(
            #[derive(Clone, Copy, Debug, Eq, PartialEq)]
            #[repr(usize)]
            #[cfg_attr(feature = "defmt", derive(defmt::Format))]
            pub(crate) enum $state { $($name = $number),+ }
        )+
    };
}

// Reserve low indices for role interrupts; allocate DPPI relays from the end.
state_triggers! {
    Rx { Rxen = 15, Failure = 14, Done = 13, Disabled = 12 }
    HbWait { Wake = 11 }
    TxAck { Disabled = 10, Done = 9, Start = 8 }
}

impl Trigger {
    pub(crate) const ALL: &'static [Self] = &[
        Self::TimeslotEnd,
        Self::Start,
        Self::Rx(Rx::Rxen),
        Self::HbWait(HbWait::Wake),
        Self::Rx(Rx::Failure),
        Self::Rx(Rx::Done),
        Self::Rx(Rx::Disabled),
        Self::TxAck(TxAck::Disabled),
        Self::TxAck(TxAck::Done),
        Self::TxAck(TxAck::Start),
    ];

    pub(crate) const fn number(self) -> usize {
        match self {
            Self::TimeslotEnd => 0,
            Self::Start => 1,
            Self::Rx(trigger) => trigger as usize,
            Self::HbWait(trigger) => trigger as usize,
            Self::TxAck(trigger) => trigger as usize,
        }
    }

    fn from_index(index: usize) -> Option<Self> {
        Self::ALL
            .iter()
            .copied()
            .find(|trigger| trigger.number() == index)
    }
}

// EGU10 is the fixed interrupt source for the nRF54 backend.
macro_rules! impl_yip_egu_handlers {
    () => {
        $crate::isr::impl_yip_egu_handlers!(EGU10);
    };
}

pub(crate) use impl_yip_egu_handlers;

impl EguDriver for Nrf54Egu {
    type Registers = egu::Egu;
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

    fn enable_interrupt_regs(regs: &egu::Egu, trigger: Trigger) {
        regs.intenset()
            .write(|w| w.set_triggered(trigger.number(), true));
    }

    fn trigger_regs(regs: &egu::Egu, trigger: Trigger) {
        regs.tasks_trigger(trigger.number()).write_value(1);
    }
}
