/// Required hardware API. Every chip backend must implement all methods.
///
/// Chip-wide state around the radio that is not RADIO, clock, PPI or EGU:
/// instruction cache, non-volatile memory power mode and constant latency.
/// Backends with nothing to do implement these as no-ops.
pub(crate) trait PowerDriver {
    /// The central role is starting.
    fn start_central(&mut self);
    /// The central role has stopped and the radio is disabled.
    fn stop_central(&mut self);
    /// The peripheral role is starting.
    fn start_peripheral(&mut self);
    /// The peripheral role has stopped and the radio is disabled.
    fn stop_peripheral(&mut self);
    /// A connected RX window is about to be armed.
    fn prepare_rx(&mut self);
    /// A connected RX window completed, successfully or not.
    fn finish_rx(&mut self);
}
