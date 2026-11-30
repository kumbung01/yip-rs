use crate::linkedlist::EventSlot;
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

/// Connection events for one link, delivered before its received packets.
///
/// States alternate, so at most two events matter: a disconnect the app has
/// not read, then the current state. Older pairs are dropped; their packets
/// were already discarded when the link went down.
pub(crate) struct ConnEvents {
    pending: Option<LinkState>,
    // Set only when Connected replaces an unread Disconnected, so it is never
    // set while `pending` is empty.
    missed_disconnect: bool,
}

impl EventSlot for ConnEvents {
    type Event = LinkState;
    const EMPTY: Self = Self {
        pending: None,
        missed_disconnect: false,
    };

    fn post(&mut self, state: LinkState) {
        self.missed_disconnect = match state {
            // Remember an unread disconnect that this connect replaces.
            LinkState::Connected(_) => self.pending == Some(LinkState::Disconnected),
            // A pending Disconnected already reports it; never report it twice.
            LinkState::Disconnected => false,
        };
        self.pending = Some(state);
    }

    fn take(&mut self) -> Option<LinkState> {
        // Fast path: no event means no missed disconnect either.
        let pending = self.pending?;
        if core::mem::take(&mut self.missed_disconnect) {
            return Some(LinkState::Disconnected);
        }
        self.pending = None;
        Some(pending)
    }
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

    /// Publish a state change to the app, in order with received packets.
    /// Never fails; see `ConnEvents` for how unread changes are combined.
    pub(crate) fn set_state(&mut self, state: LinkState, rx: &RxSender) {
        if self.state == state {
            return;
        }
        rx.post_event(state);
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
