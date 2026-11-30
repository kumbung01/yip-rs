use crate::config::UpdateResult;

/// Required hardware API. Every chip backend must implement all methods.
pub(crate) trait ClockDriver {
    type Timing;

    fn start_central(&mut self);
    fn stop_central(&mut self);
    fn set_next_slot_central(&mut self) -> u32;
    fn set_timeout_central(&mut self, bytes: usize) -> u32;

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
