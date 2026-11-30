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
use packet::PacketChannels;
use session::YipSession;

#[test]
fn full_channel_defers_disconnect_and_reconnect_in_order() {
    let channels = Box::leak(Box::new(PacketChannels::<1>::new()));
    let ep = channels.link_ep(0);
    let (_, _, conn) = YipSession::new(channels.session_ep(0)).split();
    let mut link = Link::new();
    let mut cx = Context::from_waker(Waker::noop());

    assert!(link.try_set_state(Connected(Normal), &ep.conn));
    assert!(!link.try_set_state(Disconnected, &ep.conn));
    assert_eq!(link.state, Connected(Normal));
    assert_eq!(pin!(conn.wait_connected()).poll(&mut cx), Poll::Ready(()));

    assert!(link.try_set_state(Disconnected, &ep.conn));
    assert!(!link.try_set_state(Connected(Normal), &ep.conn));
    assert_eq!(link.state, Disconnected);
    assert_eq!(
        pin!(conn.wait_disconnected()).poll(&mut cx),
        Poll::Ready(())
    );

    assert!(link.try_set_state(Connected(Normal), &ep.conn));
    assert_eq!(link.state, Connected(Normal));
    assert_eq!(pin!(conn.wait_connected()).poll(&mut cx), Poll::Ready(()));
    assert_eq!(pin!(conn.wait()).poll(&mut cx), Poll::Pending);
}

#[test]
fn same_state_does_not_enqueue_duplicate_connection_events() {
    let channels = Box::leak(Box::new(PacketChannels::<1>::new()));
    let ep = channels.link_ep(0);
    let (_, _, conn) = YipSession::new(channels.session_ep(0)).split();
    let mut link = Link::new();
    let mut cx = Context::from_waker(Waker::noop());

    assert!(link.try_set_state(Disconnected, &ep.conn));
    assert_eq!(pin!(conn.wait()).poll(&mut cx), Poll::Pending);
    assert!(link.try_set_state(Connected(Normal), &ep.conn));
    assert!(link.try_set_state(Connected(Normal), &ep.conn));
    assert_eq!(pin!(conn.wait_connected()).poll(&mut cx), Poll::Ready(()));
    assert!(link.try_set_state(Connected(Normal), &ep.conn));
    assert_eq!(pin!(conn.wait()).poll(&mut cx), Poll::Pending);
}

#[test]
fn resetting_packets_does_not_erase_the_queued_disconnect() {
    let channels = Box::leak(Box::new(PacketChannels::<1>::new()));
    let ep = channels.link_ep(0);
    let (_, _, conn) = YipSession::new(channels.session_ep(0)).split();
    let mut link = Link::new();
    let mut cx = Context::from_waker(Waker::noop());

    assert!(link.try_set_state(Connected(Normal), &ep.conn));
    assert_eq!(pin!(conn.wait_connected()).poll(&mut cx), Poll::Ready(()));
    assert!(link.try_set_state(Disconnected, &ep.conn));
    link.reset();
    ep.clear();
    assert!(!link.try_set_state(Connected(Normal), &ep.conn));
    assert_eq!(
        pin!(conn.wait_disconnected()).poll(&mut cx),
        Poll::Ready(())
    );
    assert!(link.try_set_state(Connected(Normal), &ep.conn));
}
