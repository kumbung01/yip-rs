use crate::hardware::api::{ClockDriver, PpiDriver};

use embassy_nrf::{
    Peri,
    pac::{
        self,
        common::{RW, Reg, W},
        ppi::regs::Chen,
    },
    ppi::{ConfigurableChannel, Group},
};
use core::marker::PhantomData;

use crate::hardware::clock::Nrf52Clock;
use crate::hardware::egu::{Nrf52Egu, Trigger};

pub(crate) const YIP_PPI_CHANNEL_COUNT: usize = 12;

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
/// A configurable PPI channel owned by YIP. Only its number is kept, because the
/// routes are written through the PAC.
pub struct PpiChannel<'d> {
    number: u8,
    _owner: PhantomData<&'d mut ()>,
}

impl<'d, C: ConfigurableChannel> From<Peri<'d, C>> for PpiChannel<'d> {
    fn from(channel: Peri<'d, C>) -> Self {
        Self {
            number: channel.number() as u8,
            _owner: PhantomData,
        }
    }
}

impl PpiChannel<'_> {
    fn number(&self) -> usize {
        self.number as usize
    }
}

/// A PPI channel group owned by YIP, kept as its number like [`PpiChannel`].
pub struct PpiGroup<'d> {
    number: u8,
    _owner: PhantomData<&'d mut ()>,
}

impl<'d, G: Group> From<Peri<'d, G>> for PpiGroup<'d> {
    fn from(group: Peri<'d, G>) -> Self {
        Self {
            number: group.number() as u8,
            _owner: PhantomData,
        }
    }
}

impl PpiGroup<'_> {
    fn number(&self) -> usize {
        self.number as usize
    }
}

#[macro_export]
macro_rules! ppi_channels {
    ($($channel:expr),+ $(,)?) => {
        [$($crate::PpiChannel::from($channel)),+]
    };
}

pub(crate) struct Nrf52Ppi {
    channels: [PpiChannel<'static>; YIP_PPI_CHANNEL_COUNT],
    mask: Chen,
    group: PpiGroup<'static>,
    completion_group: Option<PpiGroup<'static>>,
    // Central RX-phase group: the address deadline and its ADDRESS disarm.
    rx_group: Option<PpiGroup<'static>>,
    // Channels armed only through groups, never by `enable()`.
    completion_mask: u32,
    routes: PeripheralRoutes,
}

impl Nrf52Ppi {
    pub(crate) fn new(
        channels: [PpiChannel<'static>; YIP_PPI_CHANNEL_COUNT],
        group: PpiGroup<'static>,
    ) -> Self {
        let mask = Chen(
            channels
                .iter()
                .fold(0u32, |mask, ch| mask | (1u32 << ch.number())),
        );
        let mut this = Self {
            channels,
            mask,
            group,
            completion_group: None,
            rx_group: None,
            completion_mask: 0,
            routes: PeripheralRoutes::default(),
        };
        this.clear_all();
        this
    }

    pub(crate) fn set_central_completion_group(&mut self, group: PpiGroup<'static>) {
        pac::PPI.chg(group.number()).write(|_| ());
        self.completion_group = Some(group);
    }

    pub(crate) fn set_central_rx_group(&mut self, group: PpiGroup<'static>) {
        pac::PPI.chg(group.number()).write(|_| ());
        self.rx_group = Some(group);
    }

    fn include_group(&mut self, channel: usize) {
        pac::PPI.chg(self.group.number()).modify(|w| {
            w.set_ch(self.channels[channel].number(), true);
        })
    }

    fn connect(
        &mut self,
        channel: usize,
        event: Reg<u32, RW>,
        task0: Reg<u32, W>,
        task1: Option<Reg<u32, W>>,
    ) -> u32 {
        let n = self.channels[channel].number();
        let ppi = pac::PPI;

        ppi.ch(n).eep().write_value(event.as_ptr() as u32);
        ppi.ch(n).tep().write_value(task0.as_ptr() as u32);
        ppi.fork(n)
            .tep()
            .write_value(task1.map_or(0, |reg| reg.as_ptr() as u32));

        1u32 << self.channels[channel].number()
    }

    fn clear_all(&mut self) {
        let ppi = embassy_nrf::pac::PPI;

        self.clear();

        // 기존 endpoint 설정을 제거한다.
        for channel in &self.channels {
            let number = channel.number();

            ppi.ch(number).eep().write_value(0);
            ppi.ch(number).tep().write_value(0);
            ppi.fork(number).tep().write_value(0);
        }
    }

    fn enable_channels(&self, channels: u32) {
        pac::PPI.chenset().write_value(Chen(channels));
    }

    fn channel_mask(&self, channels: &[usize]) -> u32 {
        channels
            .iter()
            .fold(0, |mask, &channel| mask | (1u32 << self.channels[channel].number()))
    }

    fn set_group(&self, channels: u32) {
        pac::PPI.chg(self.group.number()).write(|w| w.0 = channels);
    }

    /// Measure RTC/TIMER synchronously before installing radio routes.
    pub(crate) fn calibrate_rtc_ratio(&mut self, clock: &mut Nrf52Clock) {
        use super::rtc_ratio::CALIBRATION_RTC_TICKS;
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
        let channels = self.connect(0, rtc.events_compare(1), timer.tasks_capture(2), None)
            | self.connect(1, rtc.events_compare(2), timer.tasks_capture(3), None);
        self.enable_channels(channels);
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
        clock.ratio = super::rtc_ratio::RtcRatio::measured(measured)
            .expect("RTC/HF calibration outside supported clock range");
    }
}

impl Drop for Nrf52Ppi {
    fn drop(&mut self) {
        self.clear_all();
    }
}

impl PpiDriver for Nrf52Ppi {
    type Clock = Nrf52Clock;
    type Egu = Nrf52Egu;

    fn clear(&mut self) {
        let ppi = embassy_nrf::pac::PPI;

        // 우선 채널을 모두 끈다.
        self.disable();

        // 그룹에서 모든 채널을 제거한다.
        ppi.chg(self.group.number()).write(|_| ());
        for group in [&self.completion_group, &self.rx_group].into_iter().flatten() {
            ppi.chg(group.number()).write(|_| ());
        }
        self.completion_mask = 0;
    }

    fn enable(&mut self) {
        // Completion stays disarmed until the scheduled TX actually starts.
        pac::PPI
            .chenset()
            .write_value(Chen(self.mask.0 & !self.completion_mask));
    }

    fn disable(&mut self) {
        pac::PPI.chenclr().write_value(self.mask);
    }

    fn configure_central(&mut self, clock: &mut Nrf52Clock, _egu: &mut Nrf52Egu) {
        self.clear_all();
        let ppi = pac::PPI;
        let radio = pac::RADIO;
        let timer = clock.timer.regs();
        let egu = _egu.regs();

        let timeslot_end = Trigger::TimeslotEnd.number();

        let group_num = self.group.number();
        let task_group_enable = ppi.tasks_chg(group_num).en();
        let task_group_disable = ppi.tasks_chg(group_num).dis();
        let completion_num = self
            .completion_group
            .as_ref()
            .expect("central requires a completion PPI group")
            .number();
        let completion_enable = ppi.tasks_chg(completion_num).en();
        let completion_disable = ppi.tasks_chg(completion_num).dis();
        let rx_num = self
            .rx_group
            .as_ref()
            .expect("central requires an RX PPI group")
            .number();
        self.completion_mask = (1u32 << self.channels[2].number())
            | (1u32 << self.channels[3].number())
            | (1u32 << self.channels[9].number());
        ppi.chg(completion_num).write(|w| {
            w.set_ch(self.channels[2].number(), true);
            w.set_ch(self.channels[3].number(), true);
        });
        // The deadline (2) also belongs to the RX group, so a received ADDRESS
        // can disarm it without touching CRCOK (3) in the completion group.
        ppi.chg(rx_num).write(|w| {
            w.set_ch(self.channels[2].number(), true);
            w.set_ch(self.channels[9].number(), true);
        });

        // timer.comp0 -> radio.txen, group.en
        self.connect(
            0,
            timer.events_compare(0),
            radio.tasks_txen(),
            Some(task_group_enable),
        );
        self.include_group(0);

        // radio.disabled -> (radio.rxen, group.dis)
        self.connect(
            1,
            radio.events_disabled(),
            radio.tasks_rxen(),
            Some(task_group_disable),
        );
        self.include_group(1);

        // First completion disarms both CRCOK and timeout before ISR dispatch.
        self.connect(
            2,
            timer.events_compare(1),
            egu.tasks_trigger(timeslot_end),
            Some(completion_disable),
        );

        self.connect(
            3,
            radio.events_crcok(),
            egu.tasks_trigger(timeslot_end),
            Some(completion_disable),
        );

        // egu.triggered0 -> (radio.disable)
        self.connect(
            4,
            egu.events_triggered(timeslot_end),
            radio.tasks_disable(),
            None,
        );

        // configure_central()
        self.connect(5, radio.events_end(), timer.tasks_capture(2), None);
        self.include_group(5);

        // A PPI channel has one fork; use a spare channel for the second group.
        self.connect(6, timer.events_compare(0), completion_enable, None);

        // CC1 is an address deadline. ADDRESS also fires during our own TX, so
        // the disarm channel is armed only once the radio is in RX: RXREADY
        // enables the RX group; ADDRESS then disables the deadline (and itself).
        // The radio always ends a matched packet with CRCOK or CRCERROR.
        self.connect(
            8,
            radio.events_rxready(),
            ppi.tasks_chg(rx_num).en(),
            None,
        );
        self.connect(
            9,
            radio.events_address(),
            ppi.tasks_chg(rx_num).dis(),
            None,
        );
        self.connect(
            10,
            radio.events_crcerror(),
            egu.tasks_trigger(timeslot_end),
            Some(completion_disable),
        );

        // Unlike the TX-only END capture, keep ADDRESS capture active through RX.
        // Scheduling uses CC3 only after these channels have been disabled.
        #[cfg(feature = "ack-diagnostics")]
        self.connect(7, radio.events_address(), timer.tasks_capture(3), None);
    }

    fn configure_sync(&mut self, _clock: &mut Nrf52Clock, _egu: &mut Nrf52Egu) {
        let radio = pac::RADIO;
        let timer = _clock.timer.regs();
        let rtc = _clock.rtc.regs();
        let egu = _egu.regs();

        self.clear();

        // rtc.comp0 -> timer.en
        let mut channels = self.connect(0, rtc.events_compare(0), timer.tasks_start(), None);

        // timer.comp0 -> radio.rxen
        channels |= self.connect(1, timer.events_compare(0), radio.tasks_rxen(), None);

        // radio.addr -> timer.cap2,
        channels |= self.connect(2, radio.events_address(), timer.tasks_capture(2), None);

        // timer.comp1 || radio.end(short) -> radio.dis
        channels |= self.connect(3, timer.events_compare(1), radio.tasks_disable(), None);

        // radio.disabled -> egu.trig(TimeslotEnd), timer.shutdown
        channels |= self.connect(
            4,
            radio.events_disabled(),
            egu.tasks_trigger(Trigger::TimeslotEnd.number()),
            Some(timer.tasks_shutdown()),
        );

        self.enable_channels(channels);
    }

    fn configure_rx(&mut self, clock: &mut Nrf52Clock, egu: &mut Nrf52Egu) {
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
        self.connect(
            HB_WAKE,
            rtc.events_compare(0),
            egu.tasks_trigger(Trigger::Start.number()),
            None,
        );

        // RX window: rtc.comp0 -> (timer.start, group.en)
        self.connect(
            RX_START,
            rtc.events_compare(0),
            timer.tasks_start(),
            Some(group_enable),
        );
        self.connect(RX_ENABLE, timer.events_compare(0), radio.tasks_rxen(), None);
        // radio.address -> (timer.cap2, timer.stop): a matched address disarms
        // the CC1 address deadline. Capture and stop see the same count.
        self.connect(
            RX_ADDRESS,
            radio.events_address(),
            timer.tasks_capture(2),
            Some(timer.tasks_stop()),
        );

        // (timer.comp1 || radio.crcerror) -> (egu.trigger(timeslot_end), group.dis)
        self.connect(
            RX_TIMEOUT,
            timer.events_compare(1),
            egu.tasks_trigger(timeslot_end),
            Some(group_disable),
        );
        self.connect(
            RX_CRCERROR,
            radio.events_crcerror(),
            egu.tasks_trigger(timeslot_end),
            Some(group_disable),
        );
        self.connect(
            RX_CRCOK,
            radio.events_crcok(),
            egu.tasks_trigger(timeslot_end),
            None,
        );

        // egu.triggered(timeslot_end) -> (radio.disable, timer.shutdown)
        self.connect(
            RX_COMPLETE,
            egu.events_triggered(timeslot_end),
            radio.tasks_disable(),
            Some(timer.tasks_shutdown()),
        );

        // radio.disabled -> (radio.txen, group.dis)
        self.connect(
            ACK_TXEN,
            radio.events_disabled(),
            radio.tasks_txen(),
            Some(group_disable),
        );

        // ACK: radio.disabled -> egu.trigger(timeslot_end)
        self.connect(
            ACK_DONE,
            radio.events_disabled(),
            egu.tasks_trigger(timeslot_end),
            None,
        );

        // One-shot START from READY or the software fallback.
        self.connect(
            ACK_READY,
            radio.events_txready(),
            radio.tasks_start(),
            Some(group_disable),
        );
        self.connect(
            ACK_FALLBACK,
            egu.events_triggered(Trigger::AckStart.number()),
            radio.tasks_start(),
            Some(group_disable),
        );

        self.routes = PeripheralRoutes {
            hb_wake: self.channel_mask(&[HB_WAKE]),
            rx: self.channel_mask(&[
                RX_START,
                RX_ENABLE,
                RX_ADDRESS,
                RX_TIMEOUT,
                RX_CRCERROR,
                RX_CRCOK,
                RX_COMPLETE,
                ACK_TXEN,
            ]),
            rx_group: self.channel_mask(&[RX_ENABLE, RX_ADDRESS, RX_TIMEOUT, ACK_TXEN]),
            ack_done: self.channel_mask(&[ACK_DONE]),
            ack_start: self.channel_mask(&[ACK_READY, ACK_FALLBACK]),
        };
    }

    fn configure_peripheral_hb_wait(&mut self, _clock: &mut Nrf52Clock, _egu: &mut Nrf52Egu) {
        self.disable();
        self.enable_channels(self.routes.hb_wake);
    }

    fn configure_peripheral_next_rx(&mut self, _clock: &mut Nrf52Clock, _egu: &mut Nrf52Egu) {
        self.disable();
        self.set_group(self.routes.rx_group);
        self.enable_channels(self.routes.rx);
    }

    fn calibrate_clock_ratio(&mut self, clock: &mut Nrf52Clock) {
        self.calibrate_rtc_ratio(clock);
    }

    fn configure_peripheral_tx_ack(&mut self, _egu: &mut Nrf52Egu) {
        let radio = pac::RADIO;
        let egu = _egu.regs();

        self.disable();
        self.enable_channels(self.routes.ack_done);

        egu.events_triggered(Trigger::AckStart.number()).write_value(0);
        // RX END must not be mistaken for completion of the upcoming ACK.
        #[cfg(feature = "ack-diagnostics")]
        radio.events_end().write_value(0);
        self.set_group(self.routes.ack_start);

        // Make ACK buffer/register writes visible before permitting DMA START.
        cortex_m::asm::dsb();
        self.enable_channels(self.routes.ack_start);
        // READY may have occurred before the PPI route was enabled. Use the
        // same one-shot group so hardware and fallback cannot start twice.
        if radio.state().read().state() == pac::radio::vals::State::TxIdle {
            egu.tasks_trigger(Trigger::AckStart.number()).write_value(1);
        }
    }
}
