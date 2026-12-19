use embassy_nrf::pac;

use super::{Channels, PpiChannel, PpiGroup, YIP_PPI_CHANNEL_COUNT};
use crate::hardware::api::{PeripheralClock, PeripheralPpi};
use crate::hardware::clock::Nrf52PeripheralClock;
use crate::hardware::egu::{Nrf52Egu, Trigger};

// Connected peripheral routes. `configure_rx` installs them once after sync;
// each phase then only writes the group membership and the channel enable mask.
const HB_WAKE: usize = 0;
const RX_START: usize = 1;
const RX_ENABLE: usize = 2;
const RX_ADDRESS: usize = 3;
const RX_TIMEOUT: usize = 4;
const RX_CRCERROR: usize = 5;
const RX_CRCOK: usize = 6;
const RX_COMPLETE: usize = 7;
const ACK_TXEN: usize = 8;
const ACK_DONE: usize = 9;
const ACK_READY: usize = 10;
const ACK_FALLBACK: usize = 11;

/// PPI channel masks for the connected peripheral phases.
#[derive(Default)]
struct PeripheralRoutes {
    hb_wake: u32,
    rx: u32,
    rx_group: u32,
    ack_done: u32,
    ack_start: u32,
}

pub(crate) struct Nrf52PeripheralPpi {
    channels: Channels,
    group: PpiGroup<'static>,
    routes: PeripheralRoutes,
}

impl Nrf52PeripheralPpi {
    pub(crate) fn new(
        channels: [PpiChannel<'static>; YIP_PPI_CHANNEL_COUNT],
        [group]: [PpiGroup<'static>; 1],
    ) -> Self {
        let mut this = Self {
            channels: Channels::new(channels),
            group,
            routes: PeripheralRoutes::default(),
        };
        this.clear_all();
        this
    }

    fn set_group(&self, channels: u32) {
        pac::PPI.chg(self.group.number()).write(|w| w.0 = channels);
    }

    fn clear_all(&mut self) {
        self.clear();
        self.channels.clear_endpoints();
    }
}

impl Drop for Nrf52PeripheralPpi {
    fn drop(&mut self) {
        self.clear_all();
    }
}

impl PeripheralPpi for Nrf52PeripheralPpi {
    type Clock = Nrf52PeripheralClock;
    type Egu = Nrf52Egu;

    fn clear(&mut self) {
        self.disable();
        pac::PPI.chg(self.group.number()).write(|_| ());
    }

    fn disable(&mut self) {
        self.channels.disable();
    }

    fn configure_sync(&mut self, _clock: &mut Nrf52PeripheralClock, _egu: &mut Nrf52Egu) {
        let radio = pac::RADIO;
        let timer = _clock.timer.regs();
        let rtc = _clock.rtc.regs();
        let egu = _egu.regs();

        self.clear();

        // rtc.comp0 -> timer.en
        let mut channels = self.channels.connect(0, rtc.events_compare(0), timer.tasks_start(), None);

        // timer.comp0 -> radio.rxen
        channels |= self.channels.connect(1, timer.events_compare(0), radio.tasks_rxen(), None);

        // radio.addr -> timer.cap2,
        channels |= self.channels.connect(2, radio.events_address(), timer.tasks_capture(2), None);

        // timer.comp1 || radio.end(short) -> radio.dis
        channels |= self.channels.connect(3, timer.events_compare(1), radio.tasks_disable(), None);

        // radio.disabled -> egu.trig(TimeslotEnd), timer.shutdown
        channels |= self.channels.connect(
            4,
            radio.events_disabled(),
            egu.tasks_trigger(Trigger::TimeslotEnd.number()),
            Some(timer.tasks_shutdown()),
        );

        self.channels.enable(channels);
    }

    fn configure_rx(&mut self, clock: &mut Nrf52PeripheralClock, egu: &mut Nrf52Egu) {
        let ppi = pac::PPI;
        let radio = pac::RADIO;
        let timer = clock.timer.regs();
        let rtc = clock.rtc.regs();
        let egu = egu.regs();

        let timeslot_end = Trigger::TimeslotEnd.number();
        let group_num = self.group.number();
        let group_enable = ppi.tasks_chg(group_num).en();
        let group_disable = ppi.tasks_chg(group_num).dis();

        // Sync reuses the low channels, so install every connected route here.
        self.clear();

        // RX starts automatically; ACK TX waits in TXIDLE until its buffer
        // and completion route have been installed.
        radio.shorts().modify(|w| {
            w.set_ready_start(false);
            w.set_txready_start(false);
            w.set_rxready_start(true);
        });

        // Heartbeat wait: rtc.comp0 -> egu.trigger(start)
        self.channels.connect(
            HB_WAKE,
            rtc.events_compare(0),
            egu.tasks_trigger(Trigger::Start.number()),
            None,
        );

        // RX window: rtc.comp0 -> (timer.start, group.en)
        self.channels.connect(
            RX_START,
            rtc.events_compare(0),
            timer.tasks_start(),
            Some(group_enable),
        );
        self.channels.connect(RX_ENABLE, timer.events_compare(0), radio.tasks_rxen(), None);
        // radio.address -> (timer.cap2, timer.stop): a matched address disarms
        // the CC1 address deadline. Capture and stop see the same count.
        self.channels.connect(
            RX_ADDRESS,
            radio.events_address(),
            timer.tasks_capture(2),
            Some(timer.tasks_stop()),
        );

        // (timer.comp1 || radio.crcerror) -> (egu.trigger(timeslot_end), group.dis)
        self.channels.connect(
            RX_TIMEOUT,
            timer.events_compare(1),
            egu.tasks_trigger(timeslot_end),
            Some(group_disable),
        );
        self.channels.connect(
            RX_CRCERROR,
            radio.events_crcerror(),
            egu.tasks_trigger(timeslot_end),
            Some(group_disable),
        );
        self.channels.connect(
            RX_CRCOK,
            radio.events_crcok(),
            egu.tasks_trigger(timeslot_end),
            None,
        );

        // egu.triggered(timeslot_end) -> (radio.disable, timer.shutdown)
        self.channels.connect(
            RX_COMPLETE,
            egu.events_triggered(timeslot_end),
            radio.tasks_disable(),
            Some(timer.tasks_shutdown()),
        );

        // radio.disabled -> (radio.txen, group.dis)
        self.channels.connect(
            ACK_TXEN,
            radio.events_disabled(),
            radio.tasks_txen(),
            Some(group_disable),
        );

        // ACK: radio.disabled -> egu.trigger(timeslot_end)
        self.channels.connect(
            ACK_DONE,
            radio.events_disabled(),
            egu.tasks_trigger(timeslot_end),
            None,
        );

        // One-shot START from READY or the software fallback.
        self.channels.connect(
            ACK_READY,
            radio.events_txready(),
            radio.tasks_start(),
            Some(group_disable),
        );
        self.channels.connect(
            ACK_FALLBACK,
            egu.events_triggered(Trigger::AckStart.number()),
            radio.tasks_start(),
            Some(group_disable),
        );

        self.routes = PeripheralRoutes {
            hb_wake: self.channels.mask(&[HB_WAKE]),
            rx: self.channels.mask(&[
                RX_START,
                RX_ENABLE,
                RX_ADDRESS,
                RX_TIMEOUT,
                RX_CRCERROR,
                RX_CRCOK,
                RX_COMPLETE,
                ACK_TXEN,
            ]),
            rx_group: self.channels.mask(&[RX_ENABLE, RX_ADDRESS, RX_TIMEOUT, ACK_TXEN]),
            ack_done: self.channels.mask(&[ACK_DONE]),
            ack_start: self.channels.mask(&[ACK_READY, ACK_FALLBACK]),
        };
    }

    fn configure_peripheral_hb_wait(&mut self, _clock: &mut Nrf52PeripheralClock, _egu: &mut Nrf52Egu) {
        self.disable();
        self.channels.enable(self.routes.hb_wake);
    }

    fn configure_peripheral_next_rx(&mut self, _clock: &mut Nrf52PeripheralClock, _egu: &mut Nrf52Egu) {
        self.disable();
        self.set_group(self.routes.rx_group);
        self.channels.enable(self.routes.rx);
    }

    fn calibrate_clock_ratio(&mut self, clock: &mut Nrf52PeripheralClock) {
        use super::super::rtc_ratio::CALIBRATION_RTC_TICKS;
        use embassy_nrf::rtc::{CompareChannel, Interrupt};

        const {
            assert!(crate::config::TIMER_TICKS_PER_US == 1);
            assert!(crate::config::RTC_TICK_HZ == 32_768);
        }

        let hfclk_requested = pac::CLOCK.hfclkrun().read().status();
        clock.start_hfclk();
        while pac::CLOCK.hfclkstat().read().src() != pac::clock::vals::HfclkstatSrc::Xtal {
            core::hint::spin_loop();
        }

        self.clear_all();
        clock.rtc.disable();
        clock.timer.stop();
        clock.timer.clear();
        let rtc = clock.rtc.regs();
        let timer = clock.timer.regs();
        let start = crate::config::rtc_wrap(clock.rtc.read().wrapping_add(8));
        let end = crate::config::rtc_wrap(start.wrapping_add(CALIBRATION_RTC_TICKS));
        clock
            .rtc
            .set_compare(CompareChannel::_1, start)
            .expect("valid RTC compare");
        clock
            .rtc
            .set_compare(CompareChannel::_2, end)
            .expect("valid RTC compare");
        rtc.events_compare(1).write_value(0);
        rtc.events_compare(2).write_value(0);
        timer.cc(2).write_value(0);
        timer.cc(3).write_value(0);
        clock.rtc.enable_event(Interrupt::Compare1);
        clock.rtc.enable_event(Interrupt::Compare2);
        let channels = self.channels.connect(0, rtc.events_compare(1), timer.tasks_capture(2), None)
            | self.channels.connect(1, rtc.events_compare(2), timer.tasks_capture(3), None);
        self.channels.enable(channels);
        clock.timer.start();
        clock.rtc.enable();

        let last = loop {
            let captured = timer.cc(3).read();
            if captured != 0 {
                break captured;
            }
            timer.tasks_capture(0).write_value(1);
            assert!(
                timer.cc(0).read() < 1_000_000,
                "RTC/HF calibration timed out"
            );
            core::hint::spin_loop();
        };
        let measured = last.wrapping_sub(timer.cc(2).read());

        self.clear_all();
        clock.rtc.disable_event(Interrupt::Compare1);
        clock.rtc.disable_event(Interrupt::Compare2);
        clock.rtc.disable();
        rtc.events_compare(1).write_value(0);
        rtc.events_compare(2).write_value(0);
        rtc.tasks_clear().write_value(1);
        clock.timer.stop();
        clock.timer.clear();
        if !hfclk_requested {
            clock.stop_hfclk();
        }
        clock.ratio = super::super::rtc_ratio::RtcRatio::measured(measured)
            .expect("RTC/HF calibration outside supported clock range");
    }

    fn configure_peripheral_tx_ack(&mut self, _egu: &mut Nrf52Egu) {
        let radio = pac::RADIO;
        let egu = _egu.regs();

        self.disable();
        self.channels.enable(self.routes.ack_done);

        egu.events_triggered(Trigger::AckStart.number()).write_value(0);
        // RX END must not be mistaken for completion of the upcoming ACK.
        #[cfg(feature = "ack-diagnostics")]
        radio.events_end().write_value(0);
        self.set_group(self.routes.ack_start);

        // Make ACK buffer/register writes visible before permitting DMA START.
        cortex_m::asm::dsb();
        self.channels.enable(self.routes.ack_start);
        // READY may have occurred before the PPI route was enabled. Use the
        // same one-shot group so hardware and fallback cannot start twice.
        if radio.state().read().state() == pac::radio::vals::State::TxIdle {
            egu.tasks_trigger(Trigger::AckStart.number()).write_value(1);
        }
    }
}
