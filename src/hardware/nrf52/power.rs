use crate::hardware::api::PowerDriver;

/// nRF52 needs no chip-wide power handling around the radio.
pub(crate) struct Nrf52Power;

impl PowerDriver for Nrf52Power {
    fn start_central(&mut self) {}
    fn stop_central(&mut self) {}
    fn start_peripheral(&mut self) {}
    fn stop_peripheral(&mut self) {}
    fn prepare_rx(&mut self) {}
    fn finish_rx(&mut self) {}
}
