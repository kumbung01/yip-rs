use crate::hardware::api::PowerDriver;
use embassy_nrf::pac;

/// Instruction cache, RRAM power mode and constant latency around the radio.
pub(crate) struct Nrf54Power;

impl PowerDriver for Nrf54Power {
    fn start_central(&mut self) {
        // Erratum 20: a TX that starts while the CPU sleeps can lose its
        // payload. GRTC starts one every slot, so hold CONSTLAT while running.
        pac::POWER.tasks_constlat().write_value(1);
        // The central sleeps between its two interrupts of every slot. From
        // the reset-default mode RRAM takes about 16 us to power up before the
        // handler can run; from standby the handler starts within 1 us.
        set_rram_mode(pac::rramc::vals::Mode::Standby);
    }

    fn stop_central(&mut self) {
        pac::POWER.tasks_lowpwr().write_value(1);
        set_rram_mode(RRAM_IDLE_MODE);
    }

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
        set_rram_mode(RRAM_IDLE_MODE);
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
        set_rram_mode(RRAM_IDLE_MODE);
    }
}

/// Reset-default RRAM low-power mode, restored outside connected RX and when
/// the central stops. The two
/// chips encode it differently: nRF54L15 also has deeper Nap and PowerOff modes.
#[cfg(feature = "nrf54lm20")]
const RRAM_IDLE_MODE: pac::rramc::vals::Mode = pac::rramc::vals::Mode::PowerOff;
#[cfg(feature = "nrf54l15")]
const RRAM_IDLE_MODE: pac::rramc::vals::Mode = pac::rramc::vals::Mode::PowerDown;

/// RRAMC is global: applications sharing it must coordinate this policy.
fn set_rram_mode(mode: pac::rramc::vals::Mode) {
    pac::RRAMC
        .power()
        .lowpowerconfig()
        .modify(|w| w.set_mode(mode));
}
