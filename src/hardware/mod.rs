//! Chip-specific hardware selected by the application's Cargo feature.

pub(crate) mod api;
mod context;

#[cfg(any(
    all(feature = "nrf52840", feature = "_nrf54"),
    all(feature = "nrf54lm20", feature = "nrf54l15"),
))]
compile_error!("Select only one chip feature: nrf52840, nrf54lm20 or nrf54l15.");

#[cfg(not(any(feature = "nrf52840", feature = "_nrf54")))]
compile_error!("Select a chip feature: nrf52840, nrf54lm20 or nrf54l15.");

#[cfg(feature = "nrf52840")]
mod nrf52;
#[cfg(feature = "nrf52840")]
pub(crate) use nrf52::*;

#[cfg(feature = "_nrf54")]
mod nrf54;
#[cfg(feature = "_nrf54")]
pub(crate) use nrf54::*;

#[cfg(feature = "nrf52840")]
pub(crate) use nrf52::egu::Nrf52Egu as Egu;

#[cfg(feature = "_nrf54")]
pub(crate) use nrf54::egu::Nrf54Egu as Egu;
