use crate::hardware::api::PowerDriver;

/// nRF52 needs no chip-wide power handling around the radio, only the one-time
/// workaround in `new`.
pub(crate) struct Nrf52Power(());

impl Nrf52Power {
    /// Work around nRF52840 anomaly 246: a CPU access to a RAM block that RADIO
    /// DMA is using can leave about 350 uA of extra current in System ON idle.
    /// The write lasts until reset and costs up to 40 uA while the 16 MHz clock
    /// runs.
    pub(crate) fn new() -> Self {
        // SAFETY: the undocumented register and value are the ones Nordic gives
        // in the anomaly. The single word write touches no memory Rust owns.
        unsafe { (0x4007_AC84 as *mut u32).write_volatile(2) };
        cortex_m::asm::dsb();
        Self(())
    }
}

impl PowerDriver for Nrf52Power {
    fn start_central(&mut self) {}
    fn stop_central(&mut self) {}
    fn start_peripheral(&mut self) {}
    fn stop_peripheral(&mut self) {}
    fn prepare_rx(&mut self) {}
    fn finish_rx(&mut self) {}
}
