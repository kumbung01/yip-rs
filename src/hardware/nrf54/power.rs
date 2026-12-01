use crate::hardware::api::PowerDriver;
use embassy_nrf::pac;

/// Instruction cache, RRAM power mode and constant latency around the radio.
pub(crate) struct Nrf54Power;

impl PowerDriver for Nrf54Power {
    fn start_peripheral(&mut self) {
        // The instruction cache is CPU-wide; it stays on while the role runs,
        // including across resyncs.
        pac::ICACHE.enable().write(|w| w.set_enable(true));
        cortex_m::asm::dsb();
        cortex_m::asm::isb();
    }

    fn stop_peripheral(&mut self) {
        // Erratum 20: CONSTLAT is only needed while RADIO is active.
        pac::POWER.tasks_lowpwr().write_value(1);
        set_rram_mode(pac::rramc::vals::Mode::PowerOff);
        cortex_m::asm::dsb();
        pac::ICACHE.enable().write(|w| w.set_enable(false));
        cortex_m::asm::dsb();
        cortex_m::asm::isb();
    }

    fn prepare_rx(&mut self) {
        // Keep RRAM in standby so the RX completion interrupt wakes quickly.
        set_rram_mode(pac::rramc::vals::Mode::Standby);
        pac::RRAMC.tasks_wakeup().write_value(1);
    }

    fn finish_rx(&mut self) {
        set_rram_mode(pac::rramc::vals::Mode::PowerOff);
    }
}

/// RRAMC is global: applications sharing it must coordinate this policy.
fn set_rram_mode(mode: pac::rramc::vals::Mode) {
    pac::RRAMC
        .power()
        .lowpowerconfig()
        .modify(|w| w.set_mode(mode));
}
