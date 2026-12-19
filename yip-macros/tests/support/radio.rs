//! Host hardware for driving the production role handlers with packet loss.
//! Timing and RF delivery are controlled by the tests, not simulated RF physics.

#[path = "../../../src/hardware/api/mod.rs"]
pub(crate) mod api;
#[path = "../../../src/hardware/context.rs"]
mod context;

use crate::params::{ClockParams, RadioParams};
use crate::{config::UpdateResult, interrupt::Interrupt, pac::radio::vals::Txpower};
use api::{
    CentralClock, CentralPpi, EguDriver, PeripheralClock, PeripheralPpi, PowerDriver, RadioDriver,
};

macro_rules! impl_yip_egu_handlers {
    () => {};
}
pub(crate) use impl_yip_egu_handlers;

pub mod clock {
    pub(crate) type Timing = super::api::clock::Timing<u64>;
}
pub mod egu {
    #[derive(Clone, Copy, Debug, Eq, PartialEq)]
    pub(crate) enum Trigger {
        TimeslotEnd,
        Start,
    }
}
pub mod radio {
    use crate::pac::radio::vals::Txpower;
    pub(crate) const TX_POWER: &[Txpower] = &[Txpower];
    pub(crate) const TX_POWER_INITIAL_INDEX: usize = 0;
}
// Mirrors the backends: each role owns its own clock and PPI driver.
pub mod device {
    #[derive(Default)]
    pub(crate) struct CentralDevice {
        pub(crate) radio: super::Radio,
        pub(crate) clock: super::HostCentralClock,
        pub(crate) ppi: super::HostCentralPpi,
        pub(crate) egu: super::Egu,
        pub(crate) power: super::Power,
        pub(crate) context: super::context::SlotContext,
    }

    #[derive(Default)]
    pub(crate) struct PeripheralDevice {
        pub(crate) radio: super::Radio,
        pub(crate) clock: super::HostPeripheralClock,
        pub(crate) ppi: super::HostPeripheralPpi,
        pub(crate) egu: super::Egu,
        pub(crate) power: super::Power,
        pub(crate) context: super::context::SlotContext,
    }
}

#[derive(Default)]
pub(crate) struct Radio {
    packet: usize,
    pub events: api::radio::RadioEvents,
    pub stops: usize,
}
impl Radio {
    pub fn snapshot(&self) -> Vec<u8> {
        // The boxed role owns this DMA buffer until the next handler call.
        unsafe {
            core::slice::from_raw_parts(
                self.packet as *const u8,
                core::mem::size_of::<crate::packetbuffer::PacketBuffer>(),
            )
            .to_vec()
        }
    }
    pub fn receive(&mut self, packet: Option<&[u8]>) {
        if let Some(packet) = packet {
            assert_eq!(
                packet.len(),
                core::mem::size_of::<crate::packetbuffer::PacketBuffer>()
            );
            unsafe {
                core::ptr::copy_nonoverlapping(
                    packet.as_ptr(),
                    self.packet as *mut u8,
                    packet.len(),
                )
            };
        }
        self.events = api::radio::RadioEvents {
            crc_ok: packet.is_some(),
            disabled: true,
            rxready: true,
            ..Default::default()
        };
    }
}
impl RadioDriver for Radio {
    fn init(&mut self, _: &RadioParams) {}
    unsafe fn set_packetptr(&mut self, packet: *mut u8) {
        self.packet = packet as usize;
    }
    fn set_txaddress(&mut self, _: u8) {}
    fn set_rxaddress(&mut self, _: u8) {}
    fn set_channel(&mut self, _: u8) {}
    fn take_interrupt_events(&mut self) -> api::radio::RadioEvents {
        core::mem::take(&mut self.events)
    }
    fn get_rssi_sample(&mut self) -> u8 {
        60
    }
    fn set_tx_power(&mut self, _: Txpower) {}
    fn disable(&mut self) {
        self.stops += 1;
    }
}

#[derive(Default)]
pub(crate) struct HostCentralClock;
impl CentralClock for HostCentralClock {
    fn configure(&mut self, _: ClockParams) {}
    fn start_central(&mut self) {}
    fn stop_central(&mut self) {}
    fn set_next_slot_central(&mut self) -> u32 {
        2
    }
    fn set_timeout_central(&mut self, _: usize) -> u32 {
        300
    }
}

#[derive(Default)]
pub(crate) struct HostPeripheralClock {
    pub hf_stops: usize,
    /// Simulates an expired sync anchor: scheduling the next RX fails.
    pub fail_schedule: bool,
}
impl PeripheralClock for HostPeripheralClock {
    type Timing = clock::Timing;
    fn configure(&mut self, _: ClockParams) {}
    fn start_hfclk(&mut self) {}
    fn calibrate_hfclk(&mut self) {}
    fn stop_hfclk(&mut self) {
        self.hf_stops += 1;
    }
    fn start_peripheral(&mut self) {}
    fn stop_peripheral(&mut self) {}
    fn set_next_sync(&mut self) {}
    fn set_next_hb_wake(&mut self, _: &Self::Timing) {}
    fn set_next_slot_peripheral(&mut self, _: &Self::Timing) -> Result<(u32, u32), ()> {
        if self.fail_schedule {
            return Err(());
        }
        Ok((1, 300))
    }
    fn update_sync(&mut self, _: &mut Self::Timing) -> UpdateResult {
        UpdateResult::Updated
    }
}

#[derive(Default)]
pub(crate) struct Egu;
impl EguDriver for Egu {
    type Registers = ();
    type Trigger = egu::Trigger;
    fn irq(&self) -> Interrupt {
        Interrupt
    }
    fn select_interrupt(&mut self, _: egu::Trigger) {}
    fn get_and_clear_triggered(&mut self) -> Option<egu::Trigger> {
        None
    }
    fn clear_triggered(&mut self, _: egu::Trigger) {}
    fn clear_all(&mut self) {}
    fn trigger_regs(_: &(), _: egu::Trigger) {}
}

#[derive(Default)]
pub(crate) struct HostCentralPpi;
impl CentralPpi for HostCentralPpi {
    type Clock = HostCentralClock;
    type Egu = Egu;
    fn clear(&mut self) {}
    fn enable(&mut self) {}
    fn disable(&mut self) {}
    fn configure_central(&mut self, _: &mut HostCentralClock, _: &mut Egu) {}
}

#[derive(Default)]
pub(crate) struct HostPeripheralPpi;
impl PeripheralPpi for HostPeripheralPpi {
    type Clock = HostPeripheralClock;
    type Egu = Egu;
    fn clear(&mut self) {}
    fn disable(&mut self) {}
    fn configure_sync(&mut self, _: &mut HostPeripheralClock, _: &mut Egu) {}
    fn configure_rx(&mut self, _: &mut HostPeripheralClock, _: &mut Egu) {}
    fn configure_peripheral_hb_wait(&mut self, _: &mut HostPeripheralClock, _: &mut Egu) {}
    fn configure_peripheral_next_rx(&mut self, _: &mut HostPeripheralClock, _: &mut Egu) {}
    fn configure_peripheral_tx_ack(&mut self, _: &mut Egu) {}
    fn calibrate_clock_ratio(&mut self, _: &mut HostPeripheralClock) {}
}

#[derive(Default)]
pub(crate) struct Power;
impl PowerDriver for Power {
    fn start_central(&mut self) {}
    fn stop_central(&mut self) {}
    fn start_peripheral(&mut self) {}
    fn stop_peripheral(&mut self) {}
    fn prepare_rx(&mut self) {}
    fn finish_rx(&mut self) {}
}
