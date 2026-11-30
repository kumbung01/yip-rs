use crate::packet::*;

#[repr(u8)]
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
pub enum LinkState {
    Connected(LinkSubstate),
    Disconnected,
}

#[repr(u8)]
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
pub enum LinkSubstate {
    Normal,
}

pub struct Link {
    pub(crate) current_tx: Option<CurrentTx>,
    pub(crate) current_rx: Option<CurrentRx>,

    pub(crate) sn: bool,
    pub(crate) nesn: bool,

    pub(crate) tx_attempts: u32,

    pub(crate) state: LinkState,
}

impl Link {
    pub(crate) fn new() -> Self {
        Self {
            current_tx: None,
            current_rx: None,

            sn: false,
            nesn: false,

            tx_attempts: 0,

            state: LinkState::Disconnected,
        }
    }

    pub(crate) fn try_set_state(&mut self, state: LinkState, conn: &ConnSignaler) -> bool {
        if self.state == state {
            return true;
        }
        // The ISR retries after the previous transition has been consumed.
        if conn.try_send(state).is_err() {
            #[cfg(any(feature = "defmt", feature = "log"))]
            error!("Link state queue full: {:?} -> {:?}", self.state, state);
            return false;
        }
        self.state = state;
        true
    }

    /// Tear-down notification: unlike `try_set_state`, never fails. An
    /// unconsumed earlier transition is replaced, so the app always sees the
    /// final state of a link that is being reset.
    pub(crate) fn force_set_state(&mut self, state: LinkState, conn: &ConnSignaler) {
        if self.state == state {
            return;
        }
        conn.replace(state);
        self.state = state;
    }

    pub(crate) fn reset(&mut self) {
        self.current_rx = None;
        self.current_tx = None;

        self.sn = false;
        self.nesn = false;

        self.tx_attempts = 0;

        self.state = LinkState::Disconnected;
    }
}
