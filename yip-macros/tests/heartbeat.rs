#![allow(dead_code, unused_imports, unexpected_cfgs)]

// Run the actual central/peripheral handlers; only hardware and IRQ entry are mocked.
extern crate self as embassy_nrf;
pub mod interrupt {
    pub struct Interrupt;
    pub trait InterruptExt {
        unsafe fn enable(&self) {}
    }
    impl InterruptExt for Interrupt {}
}
pub mod pac {
    pub mod radio {
        pub mod vals {
            #[derive(Clone, Copy)]
            pub struct Txpower;
        }
    }
}
macro_rules! link_diagnostic {
    ($($arg:tt)*) => {};
}
macro_rules! error { ($($arg:tt)*) => { eprintln!($($arg)*) }; }
// `config!` expands to `$crate::Config`, as re-exported by the yip crate root.
use params::Config;
fn enable_start() {}
fn trigger_start() {}

mod config {
    #[derive(PartialEq)]
    pub enum UpdateResult {
        Updated,
        Failed,
    }
    pub const YIP_PACKET_SIZE: usize = 251;
    pub const YIP_SUB_PACKET_SIZE: usize = 18;
    pub const YIP_POOL_SIZE: usize = 16;
    pub const YIP_MAX_LINK_COUNT: usize = 7;
    pub const RADIO_RSSI_PADDING_BYTES: usize = 4;
    pub const TIMER_TICKS_PER_US: u32 = 1;
    pub const RADIO_RAMPUP_TIMER_TICKS: u32 = 40;
    pub const RADIO_PREAMBLE_BITS: u32 = 16;
    pub const RADIO_CRC_LEN_BYTES: u32 = 2;
    pub const CHANNELS: u32 = 39;
    pub const RSSI_BASELINE: u8 = 60;
    pub const RSSI_DIFF_THRESHOLD_UP: i16 = 4;
    pub const RSSI_DIFF_THRESHOLD_DN: i16 = -2;
    pub const TX_POWER_SAMPLE_CNT: u8 = 8;
    pub fn us_to_timer_ticks64(us: u32) -> u64 {
        us.into()
    }
}
#[path = "support/radio.rs"]
mod hardware;
#[path = "../../src/hop.rs"]
mod hop;
#[path = "../../src/link.rs"]
mod link;
#[path = "../../src/linkedlist.rs"]
mod linkedlist;
#[path = "../../src/packet.rs"]
mod packet;
#[path = "../../src/packetbuffer.rs"]
mod packetbuffer;
#[path = "../../src/params.rs"]
mod params;
#[path = "../../src/payload.rs"]
mod payload;
#[path = "../../src/pdu.rs"]
mod pdu;
#[path = "../../src/role.rs"]
mod role;
#[path = "../../src/session.rs"]
mod session;
#[path = "../../src/signal.rs"]
mod signal;

mod central {
    include!("../../src/central.rs");
    impl YipCentral {
        pub fn test_peer(sn: bool) -> Box<Self> {
            CHANNELS.link_ep(0).clear();
            while crate::take_event(&CHANNELS.session_ep(0)).is_some() {}
            let mut peer = Box::new(Self::new(
                CentralDevice::default(),
                2,
                CentralParams::derive(&Config::new()),
            ));
            peer.slots[0].link.state = Connected(Normal);
            peer.slots[0].link.sn = sn;
            peer.slots[0].link.nesn = sn;
            peer.setup();
            peer.prepare_tx();
            peer
        }
        pub fn poll(&self) -> Vec<u8> {
            self.device.radio.snapshot()
        }
        pub fn receive(&mut self, packet: Option<&[u8]>) {
            self.device.radio.receive(packet);
            self.timeslot_end();
        }
        pub fn jump(&mut self, slots: u32) {
            self.device.context.refslot += slots - 2;
            self.prepare_tx();
        }
        pub fn slot(&self) -> u32 {
            self.device.context.refslot
        }
        pub fn alive(&self) -> u32 {
            self.slots[0].alive.0
        }
        /// Central-side link reset, as on timeout or stop(): new epoch, Sync again.
        pub fn reset_link(&mut self) {
            self.slots[0].reset();
            CHANNELS.link_ep(0).clear();
            self.prepare_tx();
        }
        /// Disconnected central whose Sync carries the given SN/NESN.
        pub fn sync_with(&mut self, sn: bool, nesn: bool) {
            self.slots[0].link.reset();
            self.slots[0].link.sn = sn;
            self.slots[0].link.nesn = nesn;
            self.prepare_tx();
        }
        pub fn seq(&self) -> (bool, bool) {
            (self.slots[0].link.sn, self.slots[0].link.nesn)
        }
        /// Central has not accepted the peripheral yet: Sync with the same epoch.
        pub fn handshake(&mut self) {
            self.slots[0].link.reset();
            self.prepare_tx();
        }
        pub fn connected(&self) -> bool {
            matches!(self.slots[0].link.state, Connected(_))
        }
    }
}
mod peripheral {
    include!("../../src/peripheral.rs");
    impl YipPeripheral {
        pub fn test_peer(sn: bool) -> Box<Self> {
            CHANNELS.link_ep(0).clear();
            while crate::take_event(&CHANNELS.session_ep(0)).is_some() {}
            let mut peer = Box::new(Self::new(
                PeripheralDevice::default(),
                0,
                PeripheralParams::derive(&Config::new()),
            ));
            peer.slot.link.state = Connected(Normal);
            peer.slot.link.sn = sn;
            peer.slot.link.nesn = sn;
            peer.device.context.pipes = 2;
            peer.timing.loop_us = 1000;
            peer.timing.hb_loops = 500;
            peer.slot.last_retry.set_limit(500, peer.params.timeout_ticks);
            peer
        }
        pub fn receive(&mut self, packet: Option<&[u8]>, slot: u32, hb: bool) -> Option<Vec<u8>> {
            self.state = PeripheralState::Rx;
            self.timing.slot_now = slot;
            self.timing.is_hb = hb;
            unsafe {
                self.device.radio.set_packetptr(self.rxbuf.as_mut_ptr());
            }
            self.device.radio.receive(packet);
            self.disabled_rx();
            if self.state == PeripheralState::TxAck {
                let response = self.device.radio.snapshot();
                self.disabled_tx_ack();
                Some(response)
            } else {
                None
            }
        }
        pub fn polling(&self) -> bool {
            self.timing.check_next_slot
        }
        pub fn sleeping(&self) -> bool {
            self.state == PeripheralState::HbWait
        }
        pub fn idle(&self) -> u8 {
            self.idle_heartbeats
        }
        pub fn hf_stops(&self) -> usize {
            self.device.clock.hf_stops
        }
        pub fn radio_stops(&self) -> usize {
            self.device.radio.stops
        }
        pub fn expire_anchor(&mut self) {
            self.device.clock.fail_schedule = true;
        }
        pub fn has_pending_tx(&self) -> bool {
            self.slot.link.current_tx.is_some()
        }
        /// Scan-window reception of `packet`, as on a fresh start.
        pub fn sync_from(&mut self, packet: &[u8]) {
            self.slot.link.reset();
            self.state = PeripheralState::Syncing;
            unsafe {
                self.device.radio.set_packetptr(self.rxbuf.as_mut_ptr());
            }
            self.device.radio.receive(Some(packet));
            self.sync_disabled();
        }
        pub fn seq(&self) -> (bool, bool) {
            (self.slot.link.sn, self.slot.link.nesn)
        }
        pub fn scanning(&self) -> bool {
            self.state == PeripheralState::Syncing
        }
        pub fn connected(&self) -> bool {
            matches!(self.slot.link.state, Connected(_))
        }
        pub fn retries(&self) -> u32 {
            self.slot.link.tx_attempts.into()
        }
    }
}

use central::YipCentral;
use pdu::PduByte1;
use peripheral::YipPeripheral;

/// The pending connection event, if any. Tests call this only when no packet
/// is queued ahead of it, so a packet here is a test bug.
fn take_event(ep: &packet::YipSessionEndpoints) -> Option<link::LinkState> {
    use core::future::Future;
    let mut cx = core::task::Context::from_waker(core::task::Waker::noop());
    match core::pin::pin!(ep.rx.receive_any()).poll(&mut cx) {
        core::task::Poll::Ready(linkedlist::Received::Event(event)) => Some(event),
        core::task::Poll::Ready(linkedlist::Received::Item(_)) => panic!("expected an event"),
        core::task::Poll::Pending => None,
    }
}

// Production queues/pools are static, so each paired exchange owns them exclusively.
static TEST_LOCK: std::sync::Mutex<()> = std::sync::Mutex::new(());
fn exchange(
    c: &mut YipCentral,
    p: &mut YipPeripheral,
    down: bool,
    up: bool,
    hb: bool,
) -> Option<Vec<u8>> {
    let poll = c.poll();
    let response = p.receive(down.then_some(poll.as_slice()), c.slot(), hb);
    c.receive(response.as_deref().filter(|_| up));
    response
}
fn enqueue(ep: packet::YipSessionEndpoints, bytes: &[u8]) {
    let mut packet = ep.tx.try_acquire().unwrap();
    packet.set(bytes).unwrap();
    ep.tx.send(packet);
}

#[test]
fn empty_delivery_is_confirmed_then_stops_without_ack_loop() {
    let _guard = TEST_LOCK.lock().unwrap_or_else(|e| e.into_inner());
    for sn in [false, true] {
        let (mut c, mut p) = (YipCentral::test_peer(sn), YipPeripheral::test_peer(sn));
        let first = exchange(&mut c, &mut p, true, true, true).unwrap();
        assert!(p.polling());
        assert_ne!(
            PduByte1::from(c.poll()[1]).nesn(),
            sn,
            "central must acknowledge Empty"
        );
        let terminal = exchange(&mut c, &mut p, true, true, false);
        assert!(
            terminal.is_none(),
            "delivery confirmation must not transmit another ACK"
        );
        assert_eq!(p.radio_stops(), 1, "cancel the already started TX ramp-up");
        assert_ne!(PduByte1::from(c.poll()[1]).nesn(), sn);
        assert!(
            !p.polling(),
            "acknowledged Empty must not initiate another confirmation"
        );
        assert!(p.sleeping());
        assert_eq!(p.idle(), 1);
        c.jump(998);
        let next = exchange(&mut c, &mut p, true, true, true).unwrap();
        assert_ne!(PduByte1::from(first[1]).sn(), PduByte1::from(next[1]).sn());
        exchange(&mut c, &mut p, true, true, false);
        assert!(!p.polling());
        assert_eq!(p.idle(), 2);
        assert_eq!(
            p.hf_stops(),
            1,
            "idle confirmation must retain clock power saving"
        );
    }
}

#[test]
fn recovered_rx_retries_empty_instead_of_sleeping_after_lost_uplink() {
    let _guard = TEST_LOCK.lock().unwrap_or_else(|e| e.into_inner());
    let (mut c, mut p) = (
        YipCentral::test_peer(false),
        YipPeripheral::test_peer(false),
    );
    exchange(&mut c, &mut p, true, true, true);
    exchange(&mut c, &mut p, true, true, false);
    c.jump(998);
    for i in 0..5 {
        exchange(&mut c, &mut p, false, false, i == 0);
    }
    let first = exchange(&mut c, &mut p, true, false, false).unwrap();
    assert!(
        p.polling(),
        "successful RX after misses still needs Empty delivery confirmation"
    );
    let retried = exchange(&mut c, &mut p, true, true, false).unwrap();
    assert_eq!(first, retried);
    assert_eq!(p.retries(), 1);
    exchange(&mut c, &mut p, true, true, false);
    assert!(!p.polling());
    assert!(c.connected());
    assert!(c.slot() - c.alive() <= 4);
}

#[test]
fn lost_confirmation_cannot_replace_pending_empty_with_queued_data() {
    let _guard = TEST_LOCK.lock().unwrap_or_else(|e| e.into_inner());
    for first_delivered in [false, true] {
        let (mut c, mut p) = (
            YipCentral::test_peer(false),
            YipPeripheral::test_peer(false),
        );
        let first = exchange(&mut c, &mut p, true, first_delivered, true).unwrap();
        exchange(&mut c, &mut p, false, false, false);
        enqueue(
            YipPeripheral::session_endpoints::<1>()
                .into_iter()
                .next()
                .unwrap(),
            &[4, 5, 6],
        );
        let response = exchange(&mut c, &mut p, true, true, false).unwrap();
        if !first_delivered {
            assert_eq!(
                response, first,
                "pending Empty must be retried before queued key data"
            );
            exchange(&mut c, &mut p, true, true, false);
        }
        let [ep] = YipCentral::session_endpoints();
        let received = ep
            .rx
            .try_receive()
            .expect("key must be delivered after Empty confirmation");
        assert_eq!(received.as_ref(), &[4, 5, 6]);
        assert!(ep.rx.try_receive().is_none());
        exchange(&mut c, &mut p, true, true, false);
        assert!(!p.polling());
    }
}

#[test]
fn lost_terminal_response_does_not_drop_next_key_or_downlink_ack() {
    let _guard = TEST_LOCK.lock().unwrap_or_else(|e| e.into_inner());
    for terminal_delivered in [false, true] {
        let (mut c, mut p) = (
            YipCentral::test_peer(false),
            YipPeripheral::test_peer(false),
        );
        exchange(&mut c, &mut p, true, true, true);
        enqueue(
            YipCentral::session_endpoints::<1>()
                .into_iter()
                .next()
                .unwrap(),
            &[8, 9],
        );
        // Prepare the pending downlink without delivering the intervening poll.
        c.jump(2);
        exchange(&mut c, &mut p, true, terminal_delivered, false);
        assert!(!p.polling());
        let [peripheral_ep] = YipPeripheral::session_endpoints();
        assert_eq!(peripheral_ep.rx.try_receive().unwrap().as_ref(), &[8, 9]);
        enqueue(peripheral_ep, &[1, 2, 3]);
        c.jump(998);
        exchange(&mut c, &mut p, true, true, false);
        let [central_ep] = YipCentral::session_endpoints();
        assert_eq!(central_ep.rx.try_receive().unwrap().as_ref(), &[1, 2, 3]);
        exchange(&mut c, &mut p, true, true, false);
        assert!(!p.polling());
        let [peripheral_ep] = YipPeripheral::session_endpoints();
        assert!(
            peripheral_ep.rx.try_receive().is_none(),
            "downlink retry must not duplicate data"
        );
    }
}

#[test]
fn fragmented_bidirectional_data_still_completes_once_with_packet_loss() {
    let _guard = TEST_LOCK.lock().unwrap_or_else(|e| e.into_inner());
    let (mut c, mut p) = (
        YipCentral::test_peer(false),
        YipPeripheral::test_peer(false),
    );
    exchange(&mut c, &mut p, true, true, true);
    let down: Vec<u8> = (0..47).collect();
    let up: Vec<u8> = (50..101).collect();
    enqueue(
        YipCentral::session_endpoints::<1>()
            .into_iter()
            .next()
            .unwrap(),
        &down,
    );
    enqueue(
        YipPeripheral::session_endpoints::<1>()
            .into_iter()
            .next()
            .unwrap(),
        &up,
    );
    c.jump(2);
    let mut stopped = false;
    for step in 0..20 {
        exchange(&mut c, &mut p, step != 2, step != 0 && step != 4, false);
        if !p.polling() {
            stopped = true;
            break;
        }
    }
    assert!(stopped, "data completion must not leave an ACK loop");
    let [ep] = YipCentral::session_endpoints();
    assert_eq!(ep.rx.try_receive().unwrap().as_ref(), up);
    assert!(ep.rx.try_receive().is_none());
    let [ep] = YipPeripheral::session_endpoints();
    assert_eq!(ep.rx.try_receive().unwrap().as_ref(), down);
    assert!(ep.rx.try_receive().is_none());
}

#[test]
fn central_reset_sync_disconnects_peripheral_without_acking_pending_data() {
    let _guard = TEST_LOCK.lock().unwrap_or_else(|e| e.into_inner());
    let (mut c, mut p) = (
        YipCentral::test_peer(false),
        YipPeripheral::test_peer(false),
    );
    exchange(&mut c, &mut p, true, true, true);
    exchange(&mut c, &mut p, true, true, false);
    let [ep] = YipPeripheral::session_endpoints();
    enqueue(ep, &(50..90).collect::<Vec<u8>>());
    c.jump(998);
    // The first fragment's uplink is lost, then central resets the link.
    exchange(&mut c, &mut p, true, false, false).unwrap();
    c.reset_link();
    let response = exchange(&mut c, &mut p, true, true, false);
    assert!(response.is_none(), "a reset Sync must not be acknowledged");
    assert!(p.scanning(), "peripheral must rescan after central reset");
    assert!(!p.connected());
    assert!(!c.connected());
    let [ep] = YipPeripheral::session_endpoints();
    assert_eq!(
        take_event(&ep),
        Some(link::LinkState::Disconnected),
        "the peripheral app must see the disconnect"
    );
}

#[test]
fn handshake_sync_with_same_epoch_is_acknowledged() {
    let _guard = TEST_LOCK.lock().unwrap_or_else(|e| e.into_inner());
    let (mut c, mut p) = (
        YipCentral::test_peer(false),
        YipPeripheral::test_peer(false),
    );
    c.handshake();
    // First handshake uplink is lost; central repeats the same Sync.
    exchange(&mut c, &mut p, true, false, false).unwrap();
    assert!(!c.connected());
    exchange(&mut c, &mut p, true, true, false).unwrap();
    assert!(c.connected(), "central accepts the handshake reply");
    assert!(p.connected());
    let [ep] = YipCentral::session_endpoints();
    enqueue(ep, &[7, 7, 7]);
    for _ in 0..4 {
        exchange(&mut c, &mut p, true, true, false);
    }
    let [ep] = YipPeripheral::session_endpoints();
    assert_eq!(ep.rx.try_receive().unwrap().as_ref(), &[7, 7, 7]);
}

#[test]
fn expired_anchor_rescan_resets_link_and_notifies_app() {
    let _guard = TEST_LOCK.lock().unwrap_or_else(|e| e.into_inner());
    let (mut c, mut p) = (
        YipCentral::test_peer(false),
        YipPeripheral::test_peer(false),
    );
    exchange(&mut c, &mut p, true, true, true);
    exchange(&mut c, &mut p, true, true, false);
    let [ep] = YipPeripheral::session_endpoints();
    enqueue(ep, &(50..90).collect::<Vec<u8>>());
    let [ep] = YipPeripheral::session_endpoints();
    enqueue(ep, &[1, 2, 3]);
    c.jump(998);
    // First fragment goes out unacknowledged, so a partial packet is in flight.
    exchange(&mut c, &mut p, true, false, false).unwrap();
    assert!(p.has_pending_tx());
    // The next window cannot be scheduled (e.g. after a long debugger halt).
    p.expire_anchor();
    assert!(exchange(&mut c, &mut p, false, false, false).is_none());
    assert!(p.scanning(), "peripheral must rescan");
    assert!(!p.connected(), "link state must be reset");
    assert!(!p.has_pending_tx(), "the in-flight packet must not survive");
    let [ep] = YipPeripheral::session_endpoints();
    assert_eq!(ep.tx.queue.size(), 0, "queued TX must be cleared");
    assert_eq!(
        take_event(&ep),
        Some(link::LinkState::Disconnected),
        "the peripheral app must see the disconnect"
    );
}

#[test]
fn resync_replaces_unconsumed_connection_event_with_disconnect() {
    let _guard = TEST_LOCK.lock().unwrap_or_else(|e| e.into_inner());
    let (mut c, mut p) = (
        YipCentral::test_peer(false),
        YipPeripheral::test_peer(false),
    );
    exchange(&mut c, &mut p, true, true, true);
    // The app has not consumed the earlier Connected event yet.
    let [ep] = YipPeripheral::session_endpoints();
    ep.rx
        .queue
        .post_event(link::LinkState::Connected(link::LinkSubstate::Normal));
    c.reset_link();
    assert!(exchange(&mut c, &mut p, true, true, false).is_none());
    assert!(p.scanning(), "a full channel must not block the reset");
    let [ep] = YipPeripheral::session_endpoints();
    assert_eq!(
        take_event(&ep),
        Some(link::LinkState::Disconnected),
        "the stale Connected event is replaced"
    );
    assert!(take_event(&ep).is_none());
}

#[test]
fn central_stop_reports_disconnect_only_for_connected_links() {
    let _guard = TEST_LOCK.lock().unwrap_or_else(|e| e.into_inner());
    let mut c = YipCentral::test_peer(false);
    let [link0, link1] = YipCentral::session_endpoints::<2>();
    while take_event(&link1).is_some() {}
    c.stop();
    assert!(!c.connected());
    assert_eq!(take_event(&link0), Some(link::LinkState::Disconnected));
    assert_eq!(take_event(&link0), None);
    assert_eq!(take_event(&link1), None, "a link that never connected stays silent");
}

#[test]
fn peripheral_stop_replaces_unread_connected_with_disconnect() {
    let _guard = TEST_LOCK.lock().unwrap_or_else(|e| e.into_inner());
    let mut p = YipPeripheral::test_peer(false);
    let [ep] = YipPeripheral::session_endpoints();
    // The app has not read the Connected event yet when the role is stopped.
    ep.rx
        .queue
        .post_event(link::LinkState::Connected(link::LinkSubstate::Normal));
    p.stop();
    assert!(!p.connected());
    let [ep] = YipPeripheral::session_endpoints();
    assert_eq!(take_event(&ep), Some(link::LinkState::Disconnected));
    assert_eq!(take_event(&ep), None, "the stale Connected must not survive stop()");
    p.stop();
    assert_eq!(take_event(&ep), None, "stopping again reports nothing");
}

#[test]
fn sync_adopts_central_numbers_from_the_peers_point_of_view() {
    let _guard = TEST_LOCK.lock().unwrap_or_else(|e| e.into_inner());
    let (mut c, mut p) = (
        YipCentral::test_peer(false),
        YipPeripheral::test_peer(false),
    );
    // Sync from a central with different SN and NESN.
    c.sync_with(true, false);
    p.sync_from(&c.poll());
    assert_eq!(
        p.seq(),
        (false, true),
        "peripheral SN = central NESN, peripheral NESN = central SN"
    );

    // The first uplink after sync carries data; it must reach the central once.
    let [ep] = YipPeripheral::session_endpoints();
    enqueue(ep, &[1, 2, 3]);
    let [ep] = YipCentral::session_endpoints::<1>();
    enqueue(ep, &[7, 8]);
    for _ in 0..6 {
        exchange(&mut c, &mut p, true, true, false);
    }
    assert!(c.connected());
    let [ep] = YipCentral::session_endpoints::<1>();
    assert_eq!(ep.rx.try_receive().unwrap().as_ref(), &[1, 2, 3]);
    assert!(ep.rx.try_receive().is_none());
    let [ep] = YipPeripheral::session_endpoints();
    assert_eq!(ep.rx.try_receive().unwrap().as_ref(), &[7, 8]);
    assert!(ep.rx.try_receive().is_none());
}

#[test]
fn default_config_derives_the_previous_build_constants() {
    use params::{CentralParams, ClockParams, Config, PeripheralParams};
    let clock = ClockParams::derive(&Config::new());
    assert_eq!(clock.slot_us, 500);
    assert_eq!(clock.addr_delay_ticks, 68);
    assert_eq!(clock.header_ticks, 6);
    assert_eq!(clock.ticks_per_byte, 4);
    assert_eq!(clock.ack_chain_delay_ticks, 12);
    assert_eq!(clock.sync_timeout_ticks, 250_000);
    assert_eq!(clock.relative_clock_ppm, 70);
    assert_eq!(clock.slot_lfclk_cycles, 19, "500 us is 16.4 LFCLK cycles");
    assert!(!clock.keep_hfclk);
    let central = CentralParams::derive(&Config::new());
    assert_eq!((central.timeout_slots, central.heartbeat_slots), (2_000, 1_000));
    let peripheral = PeripheralParams::derive(&Config::default());
    assert_eq!(peripheral.heartbeat_us, 500_000);
    assert_eq!(peripheral.timeout_ticks, 500_000);
}

#[test]
fn setters_replace_the_350us_feature() {
    use params::{CentralParams, ClockParams, Config, RadioParams};
    const CONFIG: Config = Config::new().set_slot_us(350).set_addr_base_len(3);
    let clock = ClockParams::derive(&CONFIG);
    assert_eq!(clock.slot_us, 350);
    assert_eq!(clock.addr_delay_ticks, 64, "one address byte less at 2 Mbit");
    assert_eq!(CentralParams::derive(&CONFIG).timeout_slots, 2_858);
    let radio = RadioParams::derive(&CONFIG);
    assert_eq!(radio.addr_base_len, 3);
    assert_eq!(radio.base, [0xE7E7_E7E7, 0xC2C2_C2C2]);
    assert_eq!(radio.prefix, [0xC4C3_C2E7, 0xC8C7_C6C5]);
}

#[test]
fn config_macro_maps_fields_to_setters() {
    use params::{ClockParams, RadioParams};
    const CONFIG: Config = config! {
        base_addrs: [[0x11, 0x22, 0x33, 0x44], [0xA1, 0xA2, 0xA3, 0xA4]],
        slot_us: 350,
    };
    let radio = RadioParams::derive(&CONFIG);
    assert_eq!(radio.base, [0x4433_2211, 0xA4A3_A2A1]);
    assert_eq!(radio.addr_base_len, 4, "fields left out keep the defaults");
    assert_eq!(ClockParams::derive(&CONFIG).slot_us, 350);
    const BASE1: Config = config! { base1: [0xA1, 0xA2, 0xA3, 0xA4] };
    assert_eq!(RadioParams::derive(&BASE1).base, [0xE7E7_E7E7, 0xA4A3_A2A1]);
    const DEFAULT: Config = config! {};
    assert_eq!(RadioParams::derive(&DEFAULT).base, [0xE7E7_E7E7, 0xC2C2_C2C2]);
}

#[test]
fn slot_size_is_limited_by_bitrate() {
    use params::{ClockParams, Config, RadioBitrate};
    let at = |us| Config::new().set_bitrate(RadioBitrate::Mbit2).set_slot_us(us);
    assert_eq!(ClockParams::derive(&at(350)).slot_us, 350);
    assert!(std::panic::catch_unwind(|| ClockParams::derive(&at(349))).is_err());
    // Setter order does not matter: the check runs when values are derived.
    let reordered = Config::new().set_slot_us(349).set_bitrate(RadioBitrate::Mbit2);
    assert!(std::panic::catch_unwind(|| ClockParams::derive(&reordered)).is_err());
}
