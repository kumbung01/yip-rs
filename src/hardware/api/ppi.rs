//! Each role has its own contract, so a backend can give the roles separate
//! drivers that own only the resources that role needs.

/// Required central hardware API. Every chip backend must implement all methods.
pub(crate) trait CentralPpi {
    type Clock;
    type Egu;

    fn clear(&mut self);
    fn enable(&mut self);
    fn disable(&mut self);
    fn configure_central(&mut self, clock: &mut Self::Clock, egu: &mut Self::Egu);
}

/// Required peripheral hardware API. Every chip backend must implement all methods.
pub(crate) trait PeripheralPpi {
    type Clock;
    type Egu;

    fn clear(&mut self);
    fn disable(&mut self);
    fn configure_sync(&mut self, clock: &mut Self::Clock, egu: &mut Self::Egu);
    /// Install connected RX/ACK routes after sync, leaving channels disarmed.
    fn configure_rx(&mut self, clock: &mut Self::Clock, egu: &mut Self::Egu);
    fn configure_peripheral_hb_wait(&mut self, clock: &mut Self::Clock, egu: &mut Self::Egu);
    fn configure_peripheral_next_rx(&mut self, clock: &mut Self::Clock, egu: &mut Self::Egu);
    fn configure_peripheral_tx_ack(&mut self, egu: &mut Self::Egu);
    /// Measure the low-frequency timebase against the 1 MHz TIMER synchronously
    /// and store the ratio in `clock`, before any radio route is installed.
    fn calibrate_clock_ratio(&mut self, clock: &mut Self::Clock);
}
