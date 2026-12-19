use crate::config::UpdateResult;
use crate::params::ClockParams;

/// Required central hardware API. Every chip backend must implement all methods.
pub(crate) trait CentralClock {
    /// Replace the timing values derived from the link configuration.
    fn configure(&mut self, params: ClockParams);

    fn start_central(&mut self);
    fn stop_central(&mut self);
    fn set_next_slot_central(&mut self) -> u32;
    fn set_timeout_central(&mut self, bytes: usize) -> u32;
}

/// Required peripheral hardware API. Every chip backend must implement all methods.
pub(crate) trait PeripheralClock {
    type Timing;

    /// Replace the timing values derived from the link configuration.
    fn configure(&mut self, params: ClockParams);

    /// Request HFCLK without blocking.
    fn start_hfclk(&mut self);
    fn calibrate_hfclk(&mut self);
    fn stop_hfclk(&mut self);
    fn start_peripheral(&mut self);
    fn stop_peripheral(&mut self);
    fn set_next_sync(&mut self);
    fn set_next_hb_wake(&mut self, tm: &Self::Timing);
    fn set_next_slot_peripheral(&mut self, tm: &Self::Timing) -> Result<(u32, u32), ()>;
    /// Re-anchor `tm.sync` from the received packet's ADDRESS capture.
    fn update_sync(&mut self, tm: &mut Self::Timing) -> UpdateResult;

    /// Timing diagnostics: interrupt latency at `point` as `(row, us)`, if the
    /// backend can measure it.
    #[cfg(all(feature = "timing-diagnostics", target_arch = "arm"))]
    fn irq_latency(&self, point: LatencyPoint) -> Option<(usize, u32)>;
    /// Timing diagnostics: accumulate a sample from `irq_latency`.
    #[cfg(all(feature = "timing-diagnostics", target_arch = "arm"))]
    fn record_irq_latency(&self, sample: (usize, u32));
}

#[derive(Default)]
pub(crate) struct Timing<T> {
    pub sync: T,
    pub hb_loops: u32,
    pub loop_us: u32,
    pub slot_now: u32,
    pub check_next_slot: bool,
    pub is_hb: bool,
}

/// Where an interrupt-latency diagnostic sample is taken.
#[cfg(all(feature = "timing-diagnostics", target_arch = "arm"))]
#[derive(Clone, Copy)]
pub(crate) enum LatencyPoint {
    /// Scheduled heartbeat wake-up to handler entry.
    Wake,
    /// RX completion to handler entry.
    RxDone,
}
