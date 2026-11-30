/// Required hardware API. Every chip backend must implement all methods.
///
/// Each backend defines its own `Trigger`. Role code uses only
/// `Trigger::Start` and `Trigger::TimeslotEnd`.
pub(crate) trait EguDriver {
    type Registers;
    type Trigger: Copy;

    fn irq(&self) -> embassy_nrf::interrupt::Interrupt;
    /// Enable only `trigger`'s interrupt.
    fn select_interrupt(&mut self, trigger: Self::Trigger);
    /// Take the enabled trigger if it fired, disabling its interrupt.
    fn get_and_clear_triggered(&mut self) -> Option<Self::Trigger>;
    /// Clear a latched event without changing its interrupt enable.
    fn clear_triggered(&mut self, trigger: Self::Trigger);
    fn clear_all(&mut self);

    // Session writers trigger the role from thread context without the device.
    fn enable_interrupt_regs(regs: &Self::Registers, trigger: Self::Trigger);
    fn trigger_regs(regs: &Self::Registers, trigger: Self::Trigger);
}
