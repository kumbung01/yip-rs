//! nRF54LM20 and nRF54L15 central/peripheral backend using GRTC, TIMER10 and
//! DPPI/PPIB. The chips differ only where a `cfg` says so.

pub(crate) mod clock;
pub(crate) mod device;
pub(crate) mod egu;
pub(crate) mod power;
pub(crate) mod ppi;
pub(crate) mod radio;

pub(crate) use egu::impl_yip_egu_handlers;
