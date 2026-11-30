#![allow(dead_code, unexpected_cfgs)]

// Exercise the production link and session code without MCU dependencies.
mod config {
    pub const YIP_PACKET_SIZE: usize = 251;
    pub const YIP_POOL_SIZE: usize = 16;
    pub const YIP_MAX_LINK_COUNT: usize = 7;
}

#[path = "../../src/link.rs"]
mod link;
#[path = "../../src/linkedlist.rs"]
mod linkedlist;
#[path = "../../src/packet.rs"]
mod packet;
#[path = "../../src/session.rs"]
mod session;

fn trigger_start() {
    unreachable!("connection notifications do not start the radio");
}

use core::future::Future;
use core::pin::pin;
use core::task::{Context, Poll, Waker};
use link::{Link, LinkState::*, LinkSubstate::Normal};
use packet::{PacketChannels, YipLinkEndpoints};
use session::{YipEvent, YipReader, YipSession};

fn poll_read(reader: &YipReader) -> Poll<YipEvent> {
    pin!(reader.read()).poll(&mut Context::from_waker(Waker::noop()))
}

fn deliver(ep: &YipLinkEndpoints, bytes: &[u8]) {
    let mut packet = ep.rx.try_acquire().unwrap();
    packet.set(bytes).unwrap();
    ep.rx.send(packet);
}

fn setup() -> (YipLinkEndpoints, YipReader, Link) {
    let channels = Box::leak(Box::new(PacketChannels::<1>::new()));
    let (reader, _) = YipSession::new(channels.session_ep(0)).split();
    (channels.link_ep(0), reader, Link::new())
}

#[test]
fn connection_event_is_read_before_the_packets_that_follow_it() {
    let (ep, reader, mut link) = setup();
    link.set_state(Connected(Normal), &ep.rx);
    deliver(&ep, &[1, 2]);
    deliver(&ep, &[3]);
    assert!(matches!(poll_read(&reader), Poll::Ready(YipEvent::Connected)));
    let Poll::Ready(YipEvent::Packet(first)) = poll_read(&reader) else { panic!() };
    assert_eq!(first.as_slice(), &[1, 2]);
    let Poll::Ready(YipEvent::Packet(second)) = poll_read(&reader) else { panic!() };
    assert_eq!(second.as_slice(), &[3]);
    assert!(poll_read(&reader).is_pending());
}

fn read_events(reader: &YipReader) -> Vec<&'static str> {
    let mut events = Vec::new();
    loop {
        match poll_read(reader) {
            Poll::Ready(YipEvent::Connected) => events.push("C"),
            Poll::Ready(YipEvent::Disconnected) => events.push("D"),
            Poll::Ready(YipEvent::Packet(_)) => events.push("P"),
            Poll::Pending => return events,
        }
    }
}

#[test]
fn unread_changes_are_combined_but_a_disconnect_is_never_lost() {
    let (ep, reader, mut link) = setup();
    // Connected, then dropped before the app read anything: only the current state.
    link.set_state(Connected(Normal), &ep.rx);
    link.set_state(Disconnected, &ep.rx);
    assert_eq!(read_events(&reader), ["D"]);

    // Dropped and recovered unread: the disconnect is still reported first.
    link.set_state(Connected(Normal), &ep.rx);
    assert_eq!(read_events(&reader), ["C"]);
    link.set_state(Disconnected, &ep.rx);
    link.set_state(Connected(Normal), &ep.rx);
    assert_eq!(read_events(&reader), ["D", "C"]);

    // Several flaps collapse to one disconnect and the current state.
    link.set_state(Disconnected, &ep.rx);
    link.set_state(Connected(Normal), &ep.rx);
    link.set_state(Disconnected, &ep.rx);
    link.set_state(Connected(Normal), &ep.rx);
    assert_eq!(read_events(&reader), ["D", "C"]);
    link.set_state(Disconnected, &ep.rx);
    link.set_state(Connected(Normal), &ep.rx);
    link.set_state(Disconnected, &ep.rx);
    assert_eq!(read_events(&reader), ["D"], "never report one disconnect twice");
}

#[test]
fn missed_disconnect_is_read_before_packets_of_the_new_connection() {
    let (ep, reader, mut link) = setup();
    link.set_state(Connected(Normal), &ep.rx);
    assert_eq!(read_events(&reader), ["C"]);
    link.set_state(Disconnected, &ep.rx);
    link.set_state(Connected(Normal), &ep.rx);
    deliver(&ep, &[5]);
    assert_eq!(read_events(&reader), ["D", "C", "P"]);
}

#[test]
fn same_state_does_not_post_duplicate_events() {
    let (ep, reader, mut link) = setup();
    link.set_state(Disconnected, &ep.rx);
    assert!(poll_read(&reader).is_pending());
    link.set_state(Connected(Normal), &ep.rx);
    assert!(matches!(poll_read(&reader), Poll::Ready(YipEvent::Connected)));
    link.set_state(Connected(Normal), &ep.rx);
    assert!(poll_read(&reader).is_pending());
}

#[test]
fn clearing_packets_on_disconnect_keeps_the_disconnect_event() {
    let (ep, reader, mut link) = setup();
    link.set_state(Connected(Normal), &ep.rx);
    assert!(matches!(poll_read(&reader), Poll::Ready(YipEvent::Connected)));
    deliver(&ep, &[9]);
    link.set_state(Disconnected, &ep.rx);
    link.reset();
    ep.clear();
    assert!(matches!(poll_read(&reader), Poll::Ready(YipEvent::Disconnected)));
    assert!(poll_read(&reader).is_pending(), "packets of the old connection are dropped");
}
