use crate::hardware::api::{ClockDriver, EguDriver, PowerDriver, PpiDriver, RadioDriver};
use core::cell::RefCell;
use embassy_nrf::interrupt::{self, InterruptExt};
use embassy_sync::blocking_mutex::{Mutex, raw::CriticalSectionRawMutex};

use crate::link::LinkSubstate::{self, Normal};
use crate::packet::YipSessionEndpoints;
use crate::packetbuffer::PacketBuffer;
use crate::payload::{ControlCommand, ControlHeader, DownHeader, SyncPacket, UpHeader};
use crate::pdu::PacketKind;
use crate::pdu::PacketType::*;

use crate::config::*;
use crate::hardware::device::DeviceContext;
use crate::hardware::egu::Trigger;
use crate::hardware::impl_yip_egu_handlers;
use crate::hop::get_channel;
use crate::link::{Link, LinkState::*};
use crate::packet::CurrentPacket;
use crate::packet::PacketChannels;
use crate::params::{CentralParams, ClockParams, Config, RadioParams};
use crate::role::private::*;
use crate::session::YipSession;
use crate::signal::RssiState;

struct Alive(u32);

impl Alive {
    fn is_timeout(&mut self, slot_now: u32, limit_slots: u32) -> bool {
        slot_now.wrapping_sub(self.0) > limit_slots
    }

    fn update_alive(&mut self, slot_now: u32) {
        self.0 = slot_now;
    }
}

struct Slot {
    pub link: Link,
    pub rssi: RssiState,
    pub alive: Alive,
    pub txbuf: PacketBuffer,
    pub pkind: PacketKind,
    /// Sent in Sync; advanced on every link reset and never cleared.
    pub epoch: u8,
}

impl Slot {
    fn reset(&mut self) {
        self.epoch = self.epoch.wrapping_add(1);
        self.link.reset();
        self.rssi.reset();
        self.alive = Alive(0);
        self.txbuf.clear();
        self.pkind = PacketKind::Empty;
    }
}

/// Initialize the central with `W` links. Only values derived from `config`
/// are kept.
pub fn init<const W: usize>(
    mut device: DeviceContext<YipInterruptHandler>,
    config: Config,
) -> [YipSession; W] {
    device.radio.init(&RadioParams::derive(&config));
    device.clock.configure(ClockParams::derive(&config));
    let irq = device.egu.irq();

    IRQ_STACK.lock(|cell| {
        *cell.borrow_mut() = Some(YipCentral::new(device, W, CentralParams::derive(&config)));
    });

    unsafe {
        // SAFETY: 생성자의 Binding으로 벡터를 검증했고,
        // stack 초기화와 ISR 등록이 완료됨.
        irq.enable();
    }

    let eps = YipCentral::session_endpoints();
    eps.map(|ep| YipSession::new(ep))
}

pub fn start() {
    IRQ_STACK.lock(|cell| {
        cell.borrow_mut()
            .as_mut()
            .expect("stack not initialized")
            .start();
    });
}

pub fn stop() {
    IRQ_STACK.lock(|cell| {
        cell.borrow_mut()
            .as_mut()
            .expect("stack not initialized")
            .stop();
    });
}

pub struct YipCentral {
    state: CentralState,
    turn: usize,
    slots: [Slot; YIP_MAX_LINK_COUNT],
    device: DeviceContext<YipInterruptHandler>,
    params: CentralParams,
    // First slot, last slot, and count of ID 0 polls with no received address.
    #[cfg(all(feature = "ack-diagnostics", feature = "nrf52840"))]
    ack_quiet: Option<(u32, u32, u32)>,
}

#[repr(u8)]
#[derive(Clone, Copy, Eq, PartialEq)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
enum CentralState {
    Idle,
    Tx,
}

static CHANNELS: PacketChannels<YIP_MAX_LINK_COUNT> = PacketChannels::new();

pub(crate) static IRQ_STACK: Mutex<CriticalSectionRawMutex, RefCell<Option<YipCentral>>> =
    Mutex::new(RefCell::new(None));

pub struct YipInterruptHandler;

impl_yip_egu_handlers!();

impl RoleHeader for YipCentral {
    type TxHeader = DownHeader;
    type RxHeader = UpHeader;
}

impl YipCentral {
    pub(crate) fn start(&mut self) {
        self.device.power.start_central();
        self.setup();
        self.device.clock.start_central();
        self.prepare_tx();
    }

    pub(crate) fn stop(&mut self) {
        let DeviceContext {
            radio,
            clock,
            ppi,
            egu,
            ..
        } = &mut self.device;

        ppi.clear();
        clock.stop_central();
        radio.disable();
        egu.clear_all();

        for (i, slot) in self.slots.iter_mut().enumerate() {
            let ep = CHANNELS.link_ep(i);
            // Tell the app before the silent reset; no-op for idle links.
            slot.link.set_state(Disconnected, &ep.rx);
            slot.reset();
            ep.clear();
        }

        self.state = CentralState::Idle;
        self.device.power.stop_central();
        #[cfg(all(feature = "ack-diagnostics", feature = "nrf52840"))]
        {
            self.ack_quiet = None;
        }
    }

    pub fn setup(&mut self) {
        let DeviceContext {
            clock,
            ppi,
            egu,
            context,
            ..
        } = &mut self.device;

        context.slot_ticks = self.params.slot_us;
        ppi.configure_central(clock, egu);
        self.state = CentralState::Idle;
    }

    fn on_interrupt(&mut self) {
        use CentralState::*;
        use Trigger::*;

        if let Some(trigger) = self.device.egu.get_and_clear_triggered() {
            match (self.state, trigger) {
                (Tx, TimeslotEnd) => self.timeslot_end(),
                _ => {}
            }
        }
    }
}

impl YipCentral {
    pub(crate) fn new(
        device: DeviceContext<YipInterruptHandler>,
        pipes: usize,
        params: CentralParams,
    ) -> Self {
        debug_assert!(pipes <= YIP_MAX_LINK_COUNT);

        let seed = device.context.refslot;
        let mut central = Self {
            state: CentralState::Idle,
            turn: 0,
            device,
            params,
            #[cfg(all(feature = "ack-diagnostics", feature = "nrf52840"))]
            ack_quiet: None,
            slots: core::array::from_fn(|i| Slot {
                alive: Alive(0),
                link: Link::new(),
                rssi: RssiState::new(),
                txbuf: PacketBuffer::new(),
                pkind: PacketKind::Empty,
                // A random seed keeps epochs distinct across central reboots.
                epoch: seed.wrapping_add(i as u32) as u8,
            }),
        };

        central.device.set_pipes(pipes);

        central
    }

    fn prepare_tx(&mut self) {
        let DeviceContext {
            radio,
            clock,
            ppi,
            egu,
            context: ctx,
            ..
        } = &mut self.device;

        ppi.disable();

        self.state = CentralState::Tx;

        let slot_diff = clock.set_next_slot_central();

        ctx.refslot = ctx.refslot.wrapping_add(slot_diff);

        self.turn = (self.turn + slot_diff as usize) % ctx.pipes;

        let Slot {
            link,
            rssi,
            txbuf: buf,
            pkind: ptype,
            epoch,
            ..
        } = &mut self.slots[self.turn];
        let ep = CHANNELS.link_ep(self.turn);

        buf.clear();
        let mut body = buf.write_header::<Self>(DownHeader { rssi: rssi.get() });

        if link.current_tx.is_none() {
            link.current_tx = ep.tx.try_receive().map(CurrentPacket::new);
        }

        let (packet_type, more_frag) = match link.state {
            Disconnected => {
                body.write(ControlHeader {
                    command: ControlCommand::Sync,
                });

                body.write(SyncPacket {
                    refslot: ctx.refslot,
                    slot_ticks: ctx.slot_ticks,
                    pipes: ctx.pipes as u8,
                    epoch: *epoch,
                });

                *ptype = PacketKind::Control;
                (Control, link.current_tx.is_some())
            }

            Connected(substate) => match substate {
                LinkSubstate::Normal => {
                    if let Some(packet) = link.current_tx.as_mut() {
                        let is_new = packet.is_new();
                        if is_new {
                            body.write_bytes(&[packet.total_len() as u8]);
                        }

                        let frag = packet.get_fragment(body.free_size());
                        body.write_bytes(frag);

                        *ptype = PacketKind::Data;

                        (
                            if is_new { Start } else { Continue },
                            packet.remain_after_tx() > 0,
                        )
                    } else {
                        body.write_bytes(&[0]);
                        *ptype = PacketKind::Empty;
                        (Start, false)
                    }
                }
            },
        };

        let pdu = &mut buf.pdu1;

        pdu.set_packet_type(packet_type);

        pdu.set_sn(link.sn);
        pdu.set_nesn(link.nesn);

        // Preserve short-circuiting: skip the queue lock when more_frag is true.
        let more_data = more_frag || ep.tx.queue.size() > 0;

        pdu.set_md(more_data);

        let channel = get_channel(ctx.refslot as u32);
        radio.set_channel(channel);

        unsafe {
            radio.set_packetptr(buf.as_mut_ptr());
        }

        let _timeout = clock.set_timeout_central(buf.len());

        radio.set_txaddress(self.turn as u8);
        radio.set_rxaddress(self.turn as u8);

        egu.select_interrupt(Trigger::TimeslotEnd);

        ppi.enable();
    }

    fn timeslot_end(&mut self) {
        let DeviceContext {
            radio,
            clock: _clock,
            context: ctx,
            ppi,
            ..
        } = &mut self.device;

        ppi.disable();

        let Slot {
            link,
            rssi,
            alive,
            txbuf: buf,
            pkind,
            epoch,
        } = &mut self.slots[self.turn];
        let ep = CHANNELS.link_ep(self.turn);
        let timeout_slots = self.params.timeout_slots;

        let events = radio.take_interrupt_events();

        #[cfg(all(feature = "ack-diagnostics", feature = "nrf52840"))]
        if self.turn == usize::from(cfg!(feature = "ack-diagnostics-id1")) {
            let tx_start = _clock.timer.cc(0).read();
            let tx_end_us = _clock.timer.cc(2).read().wrapping_sub(tx_start);
            let address_us = _clock.timer.cc(3).read().wrapping_sub(tx_start);
            // ADDRESS also fires during TX. Only a capture after TX END is RX.
            let rx_addr_us = (address_us > tx_end_us).then_some(address_us);
            let deadline_us = _clock.timer.cc(1).read().wrapping_sub(tx_start);
            let result = if events.crc_ok {
                Some("ok")
            } else if events.crc_error {
                Some("crc_error")
            } else if rx_addr_us.is_some() {
                Some("incomplete")
            } else if !events.rxready {
                Some("rx_not_ready")
            } else {
                None
            };

            if result.is_none() {
                let quiet = self.ack_quiet.get_or_insert((ctx.refslot, ctx.refslot, 0));
                quiet.1 = ctx.refslot;
                quiet.2 += 1;
            }
            let heartbeat_slots = self.params.heartbeat_slots;
            let quiet_due = self
                .ack_quiet
                .is_some_and(|(first, last, _)| last.wrapping_sub(first) >= heartbeat_slots);
            let disconnect_due = !events.crc_ok
                && matches!(link.state, Connected(..))
                && alive.is_timeout(ctx.refslot, timeout_slots);
            if result.is_some() || quiet_due || disconnect_due {
                if let Some((first, last, count)) = self.ack_quiet.take() {
                    link_diagnostic!(
                        "ACK_NO_RX id={} first_slot={} last_slot={} count={} last_crc_slot={} age_ms={} link={:?}",
                        self.turn,
                        first,
                        last,
                        count,
                        alive.0,
                        last.wrapping_sub(alive.0) as u64 * u64::from(ctx.slot_ticks) / 1_000,
                        link.state
                    );
                }
            }
            if let Some(result) = result {
                link_diagnostic!(
                    "ACK_RX id={} slot={} result={} tx={:?} tx_end_us={} rx_addr_us={:?} deadline_us={} rx_len={} peer_sn={} peer_nesn={} expected_sn={}",
                    self.turn,
                    ctx.refslot,
                    result,
                    *pkind,
                    tx_end_us,
                    rx_addr_us,
                    deadline_us,
                    buf.len(),
                    buf.pdu1.sn(),
                    buf.pdu1.nesn(),
                    link.nesn
                );
            }
        }

        if !events.crc_ok {
            if matches!(link.state, Connected(..)) {
                if alive.is_timeout(ctx.refslot, timeout_slots) {
                    link.set_state(Disconnected, &ep.rx);
                    link_diagnostic!(
                        "LINK C TIMEOUT id={} slot={} last_crc_slot={} age_us={} kind={:?} sn={} nesn={} rxready={}",
                        self.turn,
                        ctx.refslot,
                        alive.0,
                        ctx.refslot.wrapping_sub(alive.0) as u64 * u64::from(ctx.slot_ticks),
                        *pkind,
                        link.sn,
                        link.nesn,
                        events.rxready
                    );
                    *epoch = epoch.wrapping_add(1);
                    link.reset();
                    rssi.reset();
                    ep.clear();
                }
            }

            self.prepare_tx();
            return;
        }

        if matches!(link.state, Disconnected) {
            link_diagnostic!(
                "LINK C RX_AFTER_DISCONNECT id={} slot={} last_crc_slot={} age_us={} peer_sn={} peer_nesn={}",
                self.turn,
                ctx.refslot,
                alive.0,
                ctx.refslot.wrapping_sub(alive.0) as u64 * u64::from(ctx.slot_ticks),
                buf.pdu1.sn(),
                buf.pdu1.nesn()
            );
        }
        alive.update_alive(ctx.refslot);
        link.set_state(Connected(Normal), &ep.rx);

        let rssi_sample = radio.get_rssi_sample();
        if buf.len() >= RADIO_RSSI_PADDING_BYTES {
            rssi.update(rssi_sample);
        }

        // break if we have to retry
        'rx: {
            // Peer SN differs from the expected SN, so this is a duplicate.
            let rx_sn = buf.pdu1.sn();
            // #[cfg(any(feature = "defmt", feature = "log"))]
            // let rx_nesn = buf.pdu1.nesn();
            let duplicate_payload = rx_sn != link.nesn;

            if duplicate_payload {
                break 'rx;
            }

            let rx_packet_type = buf.pdu1.packet_type();

            let Ok((_header, body)) = buf.read_header::<Self>() else {
                self.prepare_tx();

                return;
            };

            match rx_packet_type {
                Control => 'rx_control: {
                    let Some((&byte, _data)) = body.as_slice().split_first() else {
                        break 'rx_control;
                    };

                    let Ok(command) = ControlCommand::try_from(byte) else {
                        break 'rx_control;
                    };

                    match command {
                        ControlCommand::Sync => {
                            // noop, for now
                            error!("peripheral should not send this");
                        }
                    }
                }

                Start => 'rx_start: {
                    let Some((&total_len, data)) = body.as_slice().split_first() else {
                        link.current_rx = None;
                        break 'rx_start;
                    };

                    if total_len == 0 {
                        link.current_rx = None;
                        // A new empty uplink needs the same NESN confirmation as data.
                        break 'rx_start;
                    }

                    let rx_packet = link
                        .current_rx
                        .take()
                        .or_else(|| ep.rx.try_acquire().map(CurrentPacket::new));

                    let Some(mut rx_packet) = rx_packet else {
                        break 'rx;
                    };

                    rx_packet.clear();

                    if rx_packet.set_total_len(total_len as usize).is_err() {
                        break 'rx_start;
                    }

                    if rx_packet.append_from_slice(data).is_err() {
                        break 'rx_start;
                    }

                    if rx_packet.remaining_len() == 0 {
                        ep.rx.send(rx_packet.packet());
                    } else {
                        link.current_rx = Some(rx_packet);
                    }
                }

                Continue => 'rx_cont: {
                    let data = body.as_slice();

                    if data.is_empty() {
                        link.current_rx = None;

                        break 'rx_cont;
                    }

                    let Some(mut rx_packet) = link.current_rx.take() else {
                        break 'rx_cont;
                    };

                    if rx_packet.append_from_slice(data).is_err() {
                        break 'rx_cont;
                    }

                    if rx_packet.remaining_len() == 0 {
                        ep.rx.send(rx_packet.packet());
                    } else {
                        link.current_rx = Some(rx_packet);
                    }
                }

                Invalid => {}
            };

            link.nesn = !link.nesn;
        }

        'tx_commit: {
            if *pkind == PacketKind::Empty {
                break 'tx_commit;
            }

            // peripheral requested same sn, so tx failed
            let tx_failed = buf.pdu1.nesn() == link.sn;

            if tx_failed {
                break 'tx_commit;
            }

            link.sn = !link.sn;

            if *pkind == PacketKind::Data {
                let tx_packet = link
                    .current_tx
                    .as_mut()
                    .expect("packet must exists when Data");

                if tx_packet.commit_fragment() == 0 {
                    link.current_tx = None;
                }
            }
        }

        self.prepare_tx();
    }

    pub fn session_endpoints<const W: usize>() -> [YipSessionEndpoints; W] {
        debug_assert!(W <= YIP_MAX_LINK_COUNT);

        core::array::from_fn(|i| CHANNELS.session_ep(i))
    }
}
