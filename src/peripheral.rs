use crate::hardware::api::{ClockDriver, EguDriver, PpiDriver, RadioDriver};
use core::cell::RefCell;
use embassy_nrf::interrupt::{self, InterruptExt};
use embassy_sync::blocking_mutex::{Mutex, raw::CriticalSectionRawMutex};

use crate::hardware::clock::Timing;
use crate::hardware::device::DeviceContext;
use crate::hardware::egu::Trigger::{Start, TimeslotEnd};
use crate::hardware::impl_yip_egu_handlers;
use crate::session::YipSession;
use crate::{config::*, enable_start};

use crate::hop::get_channel;
use crate::link::{Link, LinkState::*, LinkSubstate::*};

use crate::packet::*;
use crate::packetbuffer::*;
use crate::payload::{ControlCommand, DownHeader, Payload, SyncPacket, UpHeader};
use crate::pdu::PacketKind;
use crate::pdu::PacketType;
use crate::role::private::*;
use crate::signal::TxpowerState;

// Each row covers 500 ms: window+1, RX CRC OK, RX miss, TX done,
// retransmitted TX done, invalid header, resync, successful sync.
#[cfg(feature = "retry-diagnostics")]
#[unsafe(no_mangle)]
pub static YIP_RETRY_WINDOWS: [[core::sync::atomic::AtomicU32; 8]; 256] =
    [const { [const { core::sync::atomic::AtomicU32::new(0) }; 8] }; 256];

#[cfg(feature = "retry-diagnostics")]
fn record_retry_window(events: u32) {
    use core::sync::atomic::Ordering::Relaxed;
    let window = (embassy_time::Instant::now().as_millis() / 500) as u32;
    let row = &YIP_RETRY_WINDOWS[window as usize % 256];
    // All writers run under IRQ_STACK's critical section.
    if row[0].load(Relaxed) != window.wrapping_add(1) {
        for count in &row[1..] {
            count.store(0, Relaxed);
        }
        row[0].store(window.wrapping_add(1), Relaxed);
    }
    for (bit, count) in row[1..].iter().enumerate() {
        if events & (1 << bit) != 0 {
            count.fetch_add(1, Relaxed);
        }
    }
}

// Rows: Idle, Syncing, HbWait, Rx, TxAck, ACK arm, RX events, RX parse, TX build, TX arm.
#[cfg(all(feature = "timing-diagnostics", target_arch = "arm"))]
#[unsafe(no_mangle)]
pub static YIP_TIMING: [[core::sync::atomic::AtomicU32; 4]; 10] = [const {
    use core::sync::atomic::AtomicU32;
    [
        AtomicU32::new(0),
        AtomicU32::new(u32::MAX),
        AtomicU32::new(0),
        AtomicU32::new(0),
    ]
}; 10];

// Count/min/max/last microseconds: scheduled prewake -> handler, RX completion -> handler.
#[cfg(all(
    feature = "timing-diagnostics",
    feature = "nrf54lm20",
    target_arch = "arm"
))]
#[unsafe(no_mangle)]
pub static YIP_IRQ_LATENCY: [[core::sync::atomic::AtomicU32; 4]; 2] = [const {
    use core::sync::atomic::AtomicU32;
    [
        AtomicU32::new(0),
        AtomicU32::new(u32::MAX),
        AtomicU32::new(0),
        AtomicU32::new(0),
    ]
}; 2];

#[cfg(all(feature = "timing-diagnostics", target_arch = "arm"))]
fn record_timing(index: usize, cycles: u32) {
    use core::sync::atomic::Ordering::Relaxed;
    let row = &YIP_TIMING[index];
    row[0].fetch_add(1, Relaxed);
    row[1].fetch_min(cycles, Relaxed);
    row[2].fetch_max(cycles, Relaxed);
    row[3].store(cycles, Relaxed);
}

#[repr(u8)]
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
enum PeripheralState {
    Idle,
    Syncing,
    HbWait,
    Rx,
    TxAck,
}

#[derive(Default)]
struct Retry {
    retry: Option<u32>,
    limit_slots: Option<u32>,
}

impl Retry {
    fn is_timeout(&mut self, slot_now: u32) -> bool {
        let limit_slots = self.limit_slots.expect("must exists here");
        let last_retry = self.retry.get_or_insert(slot_now);

        if slot_now.wrapping_sub(*last_retry) >= limit_slots {
            true
        } else {
            false
        }
    }

    fn set_limit(&mut self, slot_ticks: u32) {
        debug_assert!(slot_ticks > 0, "slotsize must be greater than 0");
        self.limit_slots =
            Some((us_to_timer_ticks64(TIMEOUT_LIMIT_US_PERIPHERAL) as u32).div_ceil(slot_ticks));
    }

    fn clear(&mut self) {
        self.retry = None;
    }
}

struct Slot {
    link: Link,
    tx_power: TxpowerState,
    last_retry: Retry,
    txbuf: PacketBuffer,
    pkind: PacketKind,
}

impl Slot {
    fn reset(&mut self) {
        self.link.reset();
        self.tx_power.reset();
        self.last_retry.clear();
        self.txbuf.clear();
        self.pkind = PacketKind::Empty;
    }
}

pub struct YipPeripheral {
    timing: Timing,
    idle_heartbeats: u8,
    // Epoch of the Sync this connection started from.
    sync_epoch: u8,
    state: PeripheralState,
    slot: Slot,
    rxbuf: PacketBuffer,
    device: DeviceContext<YipInterruptHandler>,
    id: u8,
}

static CHANNELS: PacketChannels<1> = PacketChannels::new();

pub(crate) static IRQ_STACK: Mutex<CriticalSectionRawMutex, RefCell<Option<YipPeripheral>>> =
    Mutex::new(RefCell::new(None));

pub struct YipInterruptHandler;

impl_yip_egu_handlers!();

impl RoleHeader for YipPeripheral {
    type TxHeader = UpHeader;
    type RxHeader = DownHeader;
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

/// Initialize the link; RTC/GRTC-to-TIMER ratio calibration blocks for about 500 ms.
pub fn init(mut device: DeviceContext<YipInterruptHandler>, id: u8) -> YipSession {
    #[cfg(all(feature = "timing-diagnostics", target_arch = "arm"))]
    unsafe {
        let mut core = cortex_m::Peripherals::steal();
        core.DCB.enable_trace();
        core.DWT.enable_cycle_counter();
    }
    device.clock.calibrate_hfclk();
    #[cfg(feature = "nrf52840")]
    device.ppi.calibrate_rtc_ratio(&mut device.clock);
    #[cfg(feature = "nrf54lm20")]
    device.ppi.calibrate_grtc_ratio(&mut device.clock);
    let irq = device.egu.irq();

    let mut role = YipPeripheral::new(device, id);
    role.setup();

    IRQ_STACK.lock(|cell| {
        *cell.borrow_mut() = Some(role);
    });

    enable_start();

    unsafe {
        // SAFETY: 생성자의 Binding으로 벡터를 검증했고,
        // stack 초기화와 ISR 등록이 완료됨.
        irq.enable();
    }

    let [ep] = YipPeripheral::session_endpoints();
    YipSession::new(ep)
}

impl YipPeripheral {
    pub(crate) fn start(&mut self) {
        link_diagnostic!(
            "LINK P START id={} phase={:?} link={:?}",
            self.id,
            self.state,
            self.slot.link.state
        );
        #[cfg(feature = "nrf54lm20")]
        {
            embassy_nrf::pac::ICACHE
                .enable()
                .write(|w| w.set_enable(true));
            cortex_m::asm::dsb();
            cortex_m::asm::isb();
        }
        self.setup();
        self.device.clock.start_peripheral();
        self.sync_start();
    }

    pub(crate) fn stop(&mut self) {
        link_diagnostic!(
            "LINK P STOP id={} phase={:?} link={:?} slot={}",
            self.id,
            self.state,
            self.slot.link.state,
            self.timing.slot_now
        );
        let DeviceContext {
            radio,
            clock,
            ppi,
            egu,
            ..
        } = &mut self.device;

        ppi.clear();
        clock.stop_peripheral();
        radio.disable();
        clock.stop_hfclk();
        #[cfg(feature = "nrf54lm20")]
        embassy_nrf::pac::POWER.tasks_lowpwr().write_value(1);
        egu.clear_all();

        self.slot.reset();
        CHANNELS.link_ep(0).clear();

        #[cfg(all(feature = "nrf54lm20", feature = "reduce-rram-latency"))]
        {
            embassy_nrf::pac::RRAMC
                .power()
                .lowpowerconfig()
                .modify(|w| {
                    w.set_mode(embassy_nrf::pac::rramc::vals::Mode::PowerOff);
                });
        }

        self.state = PeripheralState::Idle;

        #[cfg(feature = "nrf54lm20")]
        {
            cortex_m::asm::dsb();
            embassy_nrf::pac::ICACHE
                .enable()
                .write(|w| w.set_enable(false));
            cortex_m::asm::dsb();
            cortex_m::asm::isb();
        }
    }

    pub(crate) fn setup(&mut self) {
        let DeviceContext { radio, .. } = &mut self.device;

        radio.set_rxaddress(self.id);
        radio.set_txaddress(self.id);

        self.state = PeripheralState::Idle;
    }

    fn on_interrupt(&mut self) {
        #[cfg(all(
            feature = "timing-diagnostics",
            feature = "nrf54lm20",
            target_arch = "arm"
        ))]
        let irq_latency = match self.state {
            PeripheralState::HbWait => {
                let now = embassy_time::Instant::now().as_micros();
                let cc = embassy_nrf::pac::GRTC.cc(self.device.clock.grtc_num());
                let scheduled =
                    (u64::from(cc.cch().read().cch()) << 32) | u64::from(cc.ccl().read());
                now.checked_sub(scheduled)
                    .and_then(|us| u32::try_from(us).ok())
                    .map(|us| (0, us))
            }
            PeripheralState::Rx => {
                let timer = embassy_nrf::pac::TIMER10;
                timer.tasks_capture(3).write_value(1);
                let entry = timer.cc(3).read();
                let event = timer.cc(0).read();
                // CC1 stops/clears TIMER on timeout; only an intact CRC-success capture is usable.
                (embassy_nrf::pac::RADIO.events_crcok().read() != 0 && event != 0 && entry >= event)
                    .then_some((1, entry.wrapping_sub(event)))
            }
            _ => None,
        };
        #[cfg(all(feature = "timing-diagnostics", target_arch = "arm"))]
        unsafe {
            // A host detach can clear trace enable; restore it before measuring.
            let mut core = cortex_m::Peripherals::steal();
            core.DCB.enable_trace();
            core.DWT.enable_cycle_counter();
        }
        #[cfg(all(feature = "timing-diagnostics", target_arch = "arm"))]
        let started = cortex_m::peripheral::DWT::cycle_count();
        if let Some(trigger) = self.device.egu.get_and_clear_triggered() {
            use PeripheralState::*;
            #[cfg(all(feature = "timing-diagnostics", target_arch = "arm"))]
            let phase = self.state;
            match (self.state, trigger) {
                (Idle, Start) => self.start(),
                (Syncing, TimeslotEnd) => self.sync_disabled(),
                (HbWait, Start) => self.prepare_next_rx(),
                (Rx, TimeslotEnd) => self.disabled_rx(),
                (TxAck, TimeslotEnd) => self.disabled_tx_ack(),
                _ => {}
            }
            #[cfg(all(feature = "timing-diagnostics", target_arch = "arm"))]
            {
                let cycles = cortex_m::peripheral::DWT::cycle_count().wrapping_sub(started);
                record_timing(phase as usize, cycles);
            }
        }
        #[cfg(all(
            feature = "timing-diagnostics",
            feature = "nrf54lm20",
            target_arch = "arm"
        ))]
        if let Some((index, us)) = irq_latency {
            use core::sync::atomic::Ordering::Relaxed;
            let row = &YIP_IRQ_LATENCY[index];
            row[0].fetch_add(1, Relaxed);
            row[1].fetch_min(us, Relaxed);
            row[2].fetch_max(us, Relaxed);
            row[3].store(us, Relaxed);
        }
    }
}

impl YipPeripheral {
    pub(crate) fn new(device: DeviceContext<YipInterruptHandler>, id: u8) -> Self {
        Self {
            timing: Timing::default(),
            idle_heartbeats: 0,
            sync_epoch: 0,
            state: PeripheralState::Idle,
            id: id,
            device,
            slot: Slot {
                link: Link::new(),
                tx_power: TxpowerState::new(),
                last_retry: Retry::default(),
                txbuf: PacketBuffer::new(),
                pkind: PacketKind::Empty,
            },
            rxbuf: PacketBuffer::new(),
        }
    }

    fn resync(&mut self) {
        #[cfg(feature = "retry-diagnostics")]
        record_retry_window(1 << 5);
        self.device.ppi.clear();
        self.device.radio.disable();
        self.slot.reset();
        CHANNELS.link_ep(0).clear();
        self.sync_start();
    }

    fn sync_start(&mut self) {
        self.idle_heartbeats = 0;
        let DeviceContext {
            radio,
            clock,
            ppi,
            egu,
            context,
            ..
        } = &mut self.device;

        self.state = PeripheralState::Syncing;

        clock.set_next_sync();

        context.refslot = context.refslot.wrapping_add(1);

        let channel = get_channel(context.refslot as u32);
        radio.set_channel(channel);

        unsafe {
            radio.set_packetptr(self.rxbuf.as_mut_ptr());
        }

        ppi.configure_sync(clock, egu);
        egu.select_interrupt(TimeslotEnd);
    }

    fn sync_disabled(&mut self) {
        let DeviceContext {
            radio,
            clock,
            ppi,
            egu,
            context: ctx,
            ..
        } = &mut self.device;

        let tm = &mut self.timing;
        let rxbuf = &mut self.rxbuf;

        let events = radio.take_interrupt_events();

        let sync_packet = 'parse: {
            if !events.crc_ok || rxbuf.pdu1.packet_type() != PacketType::Control {
                break 'parse None;
            }

            let Ok((_, body)) = rxbuf.read_header::<Self>() else {
                break 'parse None;
            };

            let Some((&cmd, cmd_body)) = body.as_slice().split_first() else {
                break 'parse None;
            };

            if ControlCommand::try_from(cmd) != Ok(ControlCommand::Sync) {
                break 'parse None;
            }

            SyncPacket::decode(cmd_body).ok()
        };

        let Some(sync_packet) = sync_packet else {
            self.sync_start();
            return;
        };

        // set context here
        ctx.slot_ticks = sync_packet.slot_ticks;
        ctx.pipes = sync_packet.pipes as usize;

        // The sync packet carries the slot duration in microseconds.
        let Some(loop_us) = ctx
            .slot_ticks
            .checked_mul(ctx.pipes as u32)
            .filter(|&period| period > 0 && period <= HEARTBEAT_DURATION_US)
        else {
            error!("invalid connection loop duration");
            self.sync_start();
            return;
        };
        tm.loop_us = loop_us;
        tm.hb_loops = HEARTBEAT_DURATION_US / loop_us;
        if clock.update_sync(tm) == UpdateResult::Failed {
            error!("invalid sync capture");
            self.sync_start();
            return;
        }
        tm.is_hb = false;

        ctx.refslot = sync_packet.refslot;
        self.sync_epoch = sync_packet.epoch;

        self.slot.link.sn = rxbuf.pdu1.sn();
        self.slot.link.nesn = rxbuf.pdu1.nesn();
        self.slot.last_retry.set_limit(ctx.slot_ticks);
        self.slot.pkind = PacketKind::Empty;

        // Explicitly switch from scan routes to connected RX/ACK routes.
        ppi.configure_rx(clock, egu);

        let ep = CHANNELS.link_ep(0);

        if !self.slot.link.try_set_state(Connected(Normal), &ep.conn) {
            self.sync_start();
            return;
        }

        link_diagnostic!(
            "LINK P SYNC id={} slot={} loop_us={} sn={} nesn={}",
            self.id,
            ctx.refslot,
            tm.loop_us,
            self.slot.link.sn,
            self.slot.link.nesn
        );
        #[cfg(feature = "retry-diagnostics")]
        record_retry_window(1 << 6);
        self.prepare_next_rx();
    }

    fn wait_next_hb(&mut self) {
        // Clear before checking: a write racing this check re-latches Start
        // and still wakes HbWait, while a write already sent cannot cause an
        // extra RX window.
        self.device.egu.clear_triggered(Start);
        if CHANNELS.link_ep(0).tx.queue.size() > 0 {
            self.prepare_next_rx();
            return;
        }

        let DeviceContext {
            clock, ppi, egu, ..
        } = &mut self.device;

        self.state = PeripheralState::HbWait;

        if self.idle_heartbeats >= 2 {
            clock.stop_hfclk();
        }
        clock.set_next_hb_wake(&self.timing);

        ppi.configure_peripheral_hb_wait(clock, egu);
        egu.select_interrupt(Start);
    }

    fn prepare_next_rx(&mut self) {
        let DeviceContext {
            radio,
            clock,
            ppi,
            egu,
            context: ctx,
            ..
        } = &mut self.device;

        self.state = PeripheralState::Rx;

        let Ok((loop_diff, _timeout)) = clock.set_next_slot_peripheral(&self.timing) else {
            link_diagnostic!(
                "LINK P RESCAN id={} reason=schedule link={:?} slot={} refslot={} loop_us={}",
                self.id,
                self.slot.link.state,
                self.timing.slot_now,
                ctx.refslot,
                self.timing.loop_us
            );
            self.sync_start();
            return;
        };

        self.timing.slot_now = ctx.refslot.wrapping_add(loop_diff * ctx.pipes as u32);
        let channel = get_channel(self.timing.slot_now);
        radio.set_channel(channel);
        radio.set_tx_power(self.slot.tx_power.get());

        unsafe {
            radio.set_packetptr(self.rxbuf.as_mut_ptr());
        }

        // Prepare RRAM before arming RX so the completion IRQ can wake quickly.
        #[cfg(all(feature = "nrf54lm20", feature = "reduce-rram-latency"))]
        {
            embassy_nrf::pac::RRAMC
                .power()
                .lowpowerconfig()
                .modify(|w| {
                    w.set_mode(embassy_nrf::pac::rramc::vals::Mode::Standby);
                });
            embassy_nrf::pac::RRAMC.tasks_wakeup().write_value(1);
        }

        ppi.configure_peripheral_next_rx(clock, egu);
        egu.select_interrupt(TimeslotEnd);

        self.timing.is_hb = loop_diff % self.timing.hb_loops == 0;
    }

    fn disabled_rx(&mut self) {
        #[cfg(all(feature = "timing-diagnostics", target_arch = "arm"))]
        let ack_started = cortex_m::peripheral::DWT::cycle_count();
        let DeviceContext {
            radio,
            clock,
            ppi,
            egu,
            context: ctx,
            ..
        } = &mut self.device;
        let rxbuf = &mut self.rxbuf;
        let retry = &mut self.slot.last_retry;
        let link = &mut self.slot.link;
        let tm = &mut self.timing;
        let ep = CHANNELS.link_ep(0);

        #[cfg(all(feature = "nrf54lm20", feature = "reduce-rram-latency"))]
        {
            embassy_nrf::pac::RRAMC
                .power()
                .lowpowerconfig()
                .modify(|w| {
                    w.set_mode(embassy_nrf::pac::rramc::vals::Mode::PowerOff);
                });
        }

        let events = radio.take_interrupt_events();
        let rx_failed = !events.crc_ok;
        #[cfg(feature = "retry-diagnostics")]
        record_retry_window(if rx_failed { 1 << 1 } else { 1 });
        #[cfg(all(feature = "timing-diagnostics", target_arch = "arm"))]
        let events_done = cortex_m::peripheral::DWT::cycle_count();
        #[cfg(feature = "rx-slot-diagnostics")]
        let (rx_slot, rx_delta, rx_hb) =
            (tm.slot_now, tm.slot_now.wrapping_sub(ctx.refslot), tm.is_hb);
        // Both backends keep TX in TXIDLE until ACK setup. TXREADY may
        // legitimately precede this handler and is not an RX failure.
        if rx_failed {
            self.idle_heartbeats = 0;
            // do some timeout handle here

            // we must check next slot
            tm.check_next_slot = true;

            if retry.is_timeout(tm.slot_now) && link.try_set_state(Disconnected, &ep.conn) {
                link_diagnostic!(
                    "LINK P TIMEOUT id={} reason=rx slot={} retry_from={:?} rxready={}",
                    self.id,
                    tm.slot_now,
                    retry.retry,
                    events.rxready
                );
                self.resync();
            } else {
                radio.disable();
                self.prepare_next_rx();
            }

            #[cfg(feature = "rx-slot-diagnostics")]
            link_diagnostic!(
                "RX_DISABLED id={} slot={} delta={} crc_ok=false hb={} outcome=rx_miss rxready={}",
                self.id,
                rx_slot,
                rx_delta,
                rx_hb,
                events.rxready
            );
            return;
        }

        let my_sn = link.sn;
        let my_nesn = link.nesn;
        let ur_sn = rxbuf.pdu1.sn();
        let ur_nesn = rxbuf.pdu1.nesn();
        let rx_packet_type = rxbuf.pdu1.packet_type();

        let rx_md = rxbuf.pdu1.md();

        // Central sent not requested sn, so retransmit payload
        let is_retransmit_payload = my_nesn != ur_sn;

        let Ok((header, body)) = rxbuf.read_header::<Self>() else {
            #[cfg(feature = "retry-diagnostics")]
            record_retry_window(1 << 4);
            self.idle_heartbeats = 0;
            tm.check_next_slot = true;

            if retry.is_timeout(tm.slot_now) && link.try_set_state(Disconnected, &ep.conn) {
                link_diagnostic!(
                    "LINK P TIMEOUT id={} reason=header slot={} retry_from={:?}",
                    self.id,
                    tm.slot_now,
                    retry.retry
                );
                self.resync();
            } else {
                radio.disable();
                self.prepare_next_rx();
            }

            #[cfg(feature = "rx-slot-diagnostics")]
            link_diagnostic!(
                "RX_DISABLED id={} slot={} delta={} crc_ok=true hb={} outcome=header_error",
                self.id,
                rx_slot,
                rx_delta,
                rx_hb
            );
            return;
        };

        // Central keeps sending Sync until it accepts our first uplink; those
        // carry our epoch and are handled below as a normal handshake. A
        // different epoch means central reset the link: drop it without
        // ACKing or committing the pending TX.
        let central_reset = rx_packet_type == PacketType::Control
            && body
                .as_slice()
                .split_first()
                .filter(|&(&cmd, _)| ControlCommand::try_from(cmd) == Ok(ControlCommand::Sync))
                .and_then(|(_, sync)| SyncPacket::decode(sync).ok())
                .is_some_and(|sync| sync.epoch != self.sync_epoch);
        if central_reset {
            if link.try_set_state(Disconnected, &ep.conn) {
                link_diagnostic!(
                    "LINK P CENTRAL_RESET id={} slot={} epoch={}",
                    self.id,
                    tm.slot_now,
                    self.sync_epoch
                );
                self.resync();
            } else {
                // Retry once the app consumes the previous state. RX DISABLED
                // already started TX ramp-up; disarm it before disabling.
                ppi.disable();
                radio.disable();
                self.prepare_next_rx();
            }
            return;
        }

        let rx_outcome: Option<(CurrentRx, &[u8])> = 'rx_retry: {
            if is_retransmit_payload {
                break 'rx_retry None;
            }

            let slice = 'rx_skip: {
                match rx_packet_type {
                    PacketType::Control => {
                        let Some((&byte, _data)) = body.as_slice().split_first() else {
                            break 'rx_skip None;
                        };

                        let Ok(command) = ControlCommand::try_from(byte) else {
                            break 'rx_skip None;
                        };

                        match command {
                            ControlCommand::Sync => {
                                // noop, for now
                            }
                        }

                        None
                    }
                    PacketType::Start => {
                        let Some((&total_len, data)) = body.as_slice().split_first() else {
                            link.current_rx = None;
                            break 'rx_skip None;
                        };

                        if total_len == 0 {
                            link.current_rx = None;
                            break 'rx_retry None;
                        }

                        let rx_packet = link
                            .current_rx
                            .take()
                            .or_else(|| ep.rx.try_acquire().map(CurrentPacket::new));

                        let Some(mut rx_packet) = rx_packet else {
                            break 'rx_retry None;
                        };

                        rx_packet.clear();

                        if rx_packet.set_total_len(total_len as usize).is_err() {
                            break 'rx_skip None;
                        }

                        Some((rx_packet, data))
                    }
                    PacketType::Continue => {
                        let data = body.as_slice();

                        if data.is_empty() {
                            link.current_rx = None;

                            break 'rx_skip None;
                        }

                        let Some(rx_packet) = link.current_rx.take() else {
                            break 'rx_skip None;
                        };

                        Some((rx_packet, data))
                    }

                    PacketType::Invalid => None,
                }
            };

            link.nesn = !link.nesn;
            slice
        };

        let txbuf = &mut self.slot.txbuf;
        #[cfg(all(feature = "timing-diagnostics", target_arch = "arm"))]
        let parse_done = cortex_m::peripheral::DWT::cycle_count();

        // central requested same nesn, so tx failed
        let tx_failed = my_sn == ur_nesn && self.slot.pkind != PacketKind::Empty;
        let tx_acked = self.slot.pkind != PacketKind::Empty && !tx_failed;
        let heartbeat_acked = self.slot.pkind == PacketKind::Heartbeat && tx_acked;

        let is_new_packet_tx = if tx_failed {
            let slot_now = tm.slot_now;
            if retry.is_timeout(slot_now) && link.try_set_state(Disconnected, &ep.conn) {
                link_diagnostic!(
                    "LINK P TIMEOUT id={} reason=tx_ack slot={} retry_from={:?} sn={} peer_nesn={}",
                    self.id,
                    slot_now,
                    retry.retry,
                    my_sn,
                    ur_nesn
                );
                self.resync();
                #[cfg(feature = "rx-slot-diagnostics")]
                link_diagnostic!(
                    "RX_DISABLED id={} slot={} delta={} crc_ok=true hb={} outcome=tx_ack_timeout",
                    self.id,
                    rx_slot,
                    rx_delta,
                    rx_hb
                );
                return;
            }

            link.tx_attempts = link.tx_attempts.saturating_add(1);

            // Preserve the pending SN and payload, even for an empty heartbeat.
            // Queued data must not replace a heartbeat central may already have received.
            false
        } else {
            if self.slot.pkind != PacketKind::Empty {
                link.sn = !link.sn;
            }

            link.tx_attempts = 0;
            retry.clear();

            if let Some(packet) = link.current_tx.as_mut() {
                if packet.commit_fragment() == 0 {
                    link.current_tx = None;
                }
            }
            true
        };

        // we have to send new (sub)packet
        if is_new_packet_tx {
            txbuf.clear();

            let up_header = UpHeader::new();

            let mut tx_body = txbuf.write_header::<Self>(up_header);

            let (ptype, more_data) = if let Some(packet) = link.current_tx.as_mut() {
                tx_body.write_bytes(packet.get_fragment(tx_body.free_size()));

                self.slot.pkind = PacketKind::Data;

                (PacketType::Continue, packet.remain_after_tx() > 0)
            } else if let Some(phandle) = ep.tx.try_receive() {
                let mut packet = CurrentPacket::new(phandle);

                tx_body.write_bytes(&[packet.total_len() as u8]);
                tx_body.write_bytes(packet.get_fragment(tx_body.free_size()));

                let is_more = packet.remain_after_tx() > 0;
                self.slot.pkind = PacketKind::Data;

                link.current_tx = Some(packet);

                (PacketType::Start, is_more)
            } else {
                tx_body.write_bytes(&[0u8; RADIO_RSSI_PADDING_BYTES]);
                self.slot.pkind = if tx_acked {
                    PacketKind::Empty
                } else {
                    PacketKind::Heartbeat
                };

                (PacketType::Start, false)
            };

            txbuf.pdu1.set_packet_type(ptype);
            txbuf.pdu1.set_md(more_data);
        }
        // Confirm numbered data/heartbeat delivery, but not the final ACK-only response.
        tm.check_next_slot = self.slot.pkind != PacketKind::Empty || rx_md;

        let empty_rx = rx_packet_type == PacketType::Start && body.as_slice().first() == Some(&0);
        if self.slot.pkind == PacketKind::Data || tx_failed || rx_md || !empty_rx {
            self.idle_heartbeats = 0;
        } else if heartbeat_acked {
            self.idle_heartbeats = self.idle_heartbeats.saturating_add(1);
        }

        if self.slot.pkind == PacketKind::Empty && empty_rx {
            // Delivery is confirmed and this downlink has nothing to acknowledge.
            // RX DISABLED already started TX ramp-up; disarm TXEN routes before
            // explicitly disabling the radio instead of sending another empty ACK.
            ppi.disable();
            radio.disable();
            // An ACK-only Empty is never a failed TX; applied in prepare_next_rx.
            self.slot.tx_power.update(header.rssi);
            if clock.update_sync(tm) == UpdateResult::Updated {
                ctx.refslot = tm.slot_now;
            }
            if tm.check_next_slot {
                self.prepare_next_rx();
            } else {
                self.wait_next_hb();
            }
            #[cfg(feature = "rx-slot-diagnostics")]
            link_diagnostic!(
                "RX_DISABLED id={} slot={} delta={} crc_ok=true hb={} outcome=ack_confirmed",
                self.id,
                rx_slot,
                rx_delta,
                rx_hb
            );
            return;
        }

        // Repeat the confirmed SN for ACK-only responses. Central sees a duplicate,
        // while NESN acknowledges its nonempty downlink without an ACK-of-ACK loop.
        txbuf.pdu1.set_sn(if self.slot.pkind == PacketKind::Empty {
            !link.sn
        } else {
            link.sn
        });
        txbuf.pdu1.set_nesn(link.nesn);

        #[cfg(all(feature = "timing-diagnostics", target_arch = "arm"))]
        let build_done = cortex_m::peripheral::DWT::cycle_count();

        unsafe {
            radio.set_packetptr(txbuf.as_mut_ptr());
        }

        // after tx

        // set ppi here
        #[cfg(feature = "retry-diagnostics")]
        embassy_nrf::pac::RADIO.events_end().write_value(0);
        ppi.configure_peripheral_tx_ack(egu);
        egu.select_interrupt(TimeslotEnd);

        // The register is written in prepare_next_rx, while the radio is disabled.
        if tx_failed {
            if link.tx_attempts & 3 == 3 {
                self.slot.tx_power.raise();
            }
        } else {
            self.slot.tx_power.update(header.rssi);
        }

        #[cfg(all(feature = "timing-diagnostics", target_arch = "arm"))]
        let ack_cycles = cortex_m::peripheral::DWT::cycle_count().wrapping_sub(ack_started);

        self.state = PeripheralState::TxAck;

        #[cfg(all(feature = "timing-diagnostics", target_arch = "arm"))]
        {
            record_timing(5, ack_cycles);
            record_timing(6, events_done.wrapping_sub(ack_started));
            record_timing(7, parse_done.wrapping_sub(events_done));
            record_timing(8, build_done.wrapping_sub(parse_done));
            record_timing(
                9,
                ack_started
                    .wrapping_add(ack_cycles)
                    .wrapping_sub(build_done),
            );
        }

        // sync stuff
        if clock.update_sync(tm) == UpdateResult::Updated {
            ctx.refslot = tm.slot_now;
        }

        if rx_packet_type == PacketType::Control {
            link_diagnostic!(
                "LINK P CONTROL id={} link={:?} slot={} sn={} nesn={} peer_sn={} peer_nesn={}",
                self.id,
                link.state,
                tm.slot_now,
                my_sn,
                my_nesn,
                ur_sn,
                ur_nesn
            );
        }

        #[cfg(feature = "rx-slot-diagnostics")]
        link_diagnostic!(
            "RX_DISABLED id={} slot={} delta={} crc_ok=true hb={} outcome=ack_armed",
            self.id,
            rx_slot,
            rx_delta,
            rx_hb
        );

        // do some rx handle stuff here, after we set tx
        let Some((mut rx_packet, slice)) = rx_outcome else {
            return;
        };

        if rx_packet.append_from_slice(slice).is_err() {
            error!("this shouldn't be happening, so we dump packet");

            return;
        }

        if rx_packet.remaining_len() != 0 {
            link.current_rx = Some(rx_packet);
            return;
        }

        ep.rx.send(rx_packet.packet());
    }

    fn disabled_tx_ack(&mut self) {
        #[cfg(feature = "retry-diagnostics")]
        let tx_finished = embassy_nrf::pac::RADIO.events_end().read() != 0;
        let _events = self.device.radio.take_interrupt_events();
        #[cfg(feature = "retry-diagnostics")]
        if tx_finished {
            record_retry_window((1 << 2) | if self.slot.link.tx_attempts > 0 { 1 << 3 } else { 0 });
        }
        #[cfg(feature = "ack-diagnostics")]
        let (slot, kind, bytes, sn, nesn) = (
            self.timing.slot_now,
            self.slot.pkind,
            self.slot.txbuf.len(),
            self.slot.txbuf.pdu1.sn(),
            self.slot.txbuf.pdu1.nesn(),
        );

        if self.timing.check_next_slot {
            self.prepare_next_rx();
        } else {
            self.wait_next_hb();
        }

        #[cfg(feature = "ack-diagnostics")]
        link_diagnostic!(
            "ACK_TX_DONE id={} slot={} end={} disabled={} tx={:?} bytes={} sn={} nesn={}",
            self.id,
            slot,
            _events.end,
            _events.disabled,
            kind,
            bytes,
            sn,
            nesn
        );
    }

    pub fn session_endpoints<const W: usize>() -> [YipSessionEndpoints; W] {
        debug_assert!(W <= YIP_MAX_LINK_COUNT);

        core::array::from_fn(|i| CHANNELS.session_ep(i))
    }
}
