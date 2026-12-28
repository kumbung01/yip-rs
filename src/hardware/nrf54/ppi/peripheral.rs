use embassy_nrf::{Peri, pac};

use super::{
    BridgeChannel, Channel, Group, PeriDomain, RADIO_CHANNEL_COUNT, Radio, Routes, connect,
};
use crate::hardware::api::{EguDriver, PeripheralClock, PeripheralPpi};
use crate::hardware::clock::Nrf54PeripheralClock;
use crate::hardware::egu::{HbWait, Nrf54Egu, Rx, Trigger, TxAck};

pub(crate) struct Nrf54PeripheralPpi {
    routes: Routes<RADIO_CHANNEL_COUNT>,
    group: Group<'static, Radio>,
    error_group: Group<'static, Radio>,
    completion_group: Group<'static, Radio>,
    ack_group: Group<'static, Radio>,
}

impl Nrf54PeripheralPpi {
    pub(crate) fn new<S: BridgeChannel>(
        radio_channels: [Channel<'static, Radio>; RADIO_CHANNEL_COUNT],
        peri_channels: [Channel<'static, PeriDomain>; 1],
        peri_to_radio: (Peri<'static, S>, Peri<'static, S::Paired>),
        [group, error_group, completion_group, ack_group]: [Group<'static, Radio>; 4],
    ) -> Self {
        let mut this = Self {
            routes: Routes::new(radio_channels, peri_channels, peri_to_radio),
            group,
            error_group,
            completion_group,
            ack_group,
        };
        this.clear_all();
        this
    }

    fn clear_all(&mut self) {
        self.clear();
        self.routes.clear_endpoints();
    }

    fn clear_peripheral_next_rx(&mut self) {
        self.disable();
        cortex_m::asm::dsb();
    }

    fn clear_peripheral_tx_ack(&mut self) {
        self.disable();
        cortex_m::asm::dsb();
    }
}

impl Drop for Nrf54PeripheralPpi {
    fn drop(&mut self) {
        self.clear_all();
    }
}

impl PeripheralPpi for Nrf54PeripheralPpi {
    type Clock = Nrf54PeripheralClock;
    type Egu = Nrf54Egu;

    fn clear(&mut self) {
        self.disable();
        self.group.clear();
        self.error_group.clear();
        self.completion_group.clear();
        self.ack_group.clear();
        self.routes.active_mask = 0;
    }

    fn disable(&mut self) {
        self.routes.disable();
    }

    fn configure_sync(&mut self, clock: &mut Nrf54PeripheralClock, egu: &mut Nrf54Egu) {
        self.clear_all();
        let radio = pac::RADIO;
        radio.shorts().modify(|w| {
            w.set_ready_start(true);
            w.set_rxready_start(false);
        });
        let timer = pac::TIMER10;
        let egu = egu.regs();
        self.routes.connect_grtc(
            clock.grtc.number(),
            &[egu.subscribe_trigger(Trigger::Rx(Rx::Rxen).number())],
        );
        connect(
            self.routes.radio_channels.channel(4),
            &[egu.publish_triggered(Trigger::Rx(Rx::Rxen).number())],
            &[timer.subscribe_start(), radio.subscribe_rxen()],
        );
        connect(
            self.routes.radio_channels.channel(1),
            &[radio.publish_rxaddress()],
            &[timer.subscribe_capture(2)],
        );
        connect(
            self.routes.radio_channels.channel(2),
            &[timer.publish_compare(1)],
            &[radio.subscribe_disable()],
        );
        connect(
            self.routes.radio_channels.channel(3),
            &[radio.publish_disabled()],
            &[egu.subscribe_trigger(Trigger::TimeslotEnd.number())],
        );
        self.routes.activate(&[0, 1, 2, 3, 4]);
    }

    fn configure_rx(&mut self, clock: &mut Nrf54PeripheralClock, _egu: &mut Nrf54Egu) {
        self.clear_all();
        let radio = pac::RADIO;
        let timer = pac::TIMER10;
        let egu = pac::EGU10;
        radio.shorts().modify(|w| {
            w.set_ready_start(false);
            w.set_rxready_start(true);
        });
        self.group.set_channels(&[
            self.routes.radio_channels.number(1),
            self.routes.radio_channels.number(2),
            self.routes.radio_channels.number(5),
        ]);
        self.error_group.set_channels(&[
            self.routes.radio_channels.number(1),
            self.routes.radio_channels.number(2),
            self.routes.radio_channels.number(5),
        ]);
        self.completion_group.set_channels(&[
            self.routes.radio_channels.number(2),
            self.routes.radio_channels.number(3),
        ]);
        self.ack_group
            .set_channels(&[self.routes.radio_channels.number(8)]);

        // 0: one GRTC publisher fans out to separate, state-gated EGU outputs.
        self.routes.connect_grtc(
            clock.grtc.number(),
            &[
                egu.subscribe_trigger(Trigger::HbWait(HbWait::Wake).number()),
                egu.subscribe_trigger(Trigger::Rx(Rx::Rxen).number()),
            ],
        );
        // RXADDRESS -> (capture 2, stop): a matched address disarms the CC1
        // address deadline. Capture and stop see the same count.
        connect(
            self.routes.radio_channels.channel(1),
            &[radio.publish_rxaddress()],
            &[
                timer.subscribe_capture(2),
                #[cfg(not(feature = "timing-diagnostics"))]
                timer.subscribe_stop(),
            ],
        );
        // Errors must disarm automatic TXEN before forwarding completion.
        connect(
            self.routes.radio_channels.channel(2),
            &[timer.publish_compare(1), radio.publish_crcerror()],
            &[
                self.error_group.subscribe_dis(),
                egu.subscribe_trigger(Trigger::Rx(Rx::Failure).number()),
            ],
        );
        connect(
            self.routes.radio_channels.channel(3),
            &[
                radio.publish_crcok(),
                egu.publish_triggered(Trigger::Rx(Rx::Failure).number()),
            ],
            &[
                radio.subscribe_disable(),
                egu.subscribe_trigger(Trigger::Rx(Rx::Done).number()),
                self.completion_group.subscribe_dis(),
            ],
        );
        // DISABLED has one publisher; EGU splits it into RX and ACK routes.
        connect(
            self.routes.radio_channels.channel(4),
            &[radio.publish_disabled()],
            &[
                egu.subscribe_trigger(Trigger::Rx(Rx::Disabled).number()),
                egu.subscribe_trigger(Trigger::TxAck(TxAck::Disabled).number()),
            ],
        );
        connect(
            self.routes.radio_channels.channel(5),
            &[egu.publish_triggered(Trigger::Rx(Rx::Disabled).number())],
            &[radio.subscribe_txen(), self.group.subscribe_dis()],
        );
        connect(
            self.routes.radio_channels.channel(6),
            &[egu.publish_triggered(Trigger::TxAck(TxAck::Disabled).number())],
            &[egu.subscribe_trigger(Trigger::TxAck(TxAck::Done).number())],
        );
        // Both completions reach the SAME TimeslotEnd subscriber.
        #[cfg(feature = "timing-diagnostics")]
        timer.subscribe_capture(0).write(|w| {
            w.set_chidx(self.routes.radio_channels.number(7) as u8);
            w.set_en(true);
        });
        connect(
            self.routes.radio_channels.channel(7),
            &[
                egu.publish_triggered(Trigger::Rx(Rx::Done).number()),
                egu.publish_triggered(Trigger::TxAck(TxAck::Done).number()),
            ],
            &[egu.subscribe_trigger(Trigger::TimeslotEnd.number())],
        );
        connect(
            self.routes.radio_channels.channel(8),
            &[
                radio.publish_txready(),
                egu.publish_triggered(Trigger::TxAck(TxAck::Start).number()),
            ],
            &[radio.subscribe_start(), self.ack_group.subscribe_dis()],
        );
        connect(
            self.routes.radio_channels.channel(9),
            &[egu.publish_triggered(Trigger::HbWait(HbWait::Wake).number())],
            &[egu.subscribe_trigger(Trigger::Start.number())],
        );
        connect(
            self.routes.radio_channels.channel(10),
            &[egu.publish_triggered(Trigger::Rx(Rx::Rxen).number())],
            &[
                radio.subscribe_rxen(),
                timer.subscribe_start(),
                self.group.subscribe_en(),
                self.error_group.subscribe_en(),
                self.completion_group.subscribe_en(),
            ],
        );
    }

    fn configure_peripheral_hb_wait(
        &mut self,
        _clock: &mut Nrf54PeripheralClock,
        _egu: &mut Nrf54Egu,
    ) {
        self.clear_peripheral_tx_ack();
        self.routes.activate(&[0, 9]);
    }

    fn configure_peripheral_next_rx(
        &mut self,
        _clock: &mut Nrf54PeripheralClock,
        _egu: &mut Nrf54Egu,
    ) {
        self.clear_peripheral_tx_ack();
        // Completion stays disarmed until the actual RX-start pulse enables
        // groups. Old CRCOK/timeout events cannot complete a future window.
        self.routes.activate(&[0, 4, 7, 10]);
    }

    /// Capture a 500 ms GRTC interval before installing the radio routes.
    fn calibrate_clock_ratio(&mut self, clock: &mut Nrf54PeripheralClock) {
        use super::super::clock::ratio::{CALIBRATION_US, GrtcRatio};
        use embassy_time::Instant;

        const { assert!(crate::config::TIMER_TICKS_PER_US == 1) };
        let requested = clock.hfclk_requested;
        let oscillator = pac::CLOCK;
        let timer = clock.timer.regs();
        let shorts = timer.shorts().read();
        self.clear_all();
        clock.grtc.disable();
        timer.tasks_stop().write_value(1);
        timer.tasks_clear().write_value(1);
        timer.shorts().write(|_| ());
        timer.tasks_start().write_value(1);

        if !oscillator.xo().stat().read().state() {
            oscillator.events_xotuned().write_value(0);
        }
        clock.start_hfclk();
        loop {
            if oscillator.events_xotunefailed().read() != 0
                || oscillator.events_xotuneerror().read() != 0
            {
                oscillator.events_xotunefailed().write_value(0);
                oscillator.events_xotuneerror().write_value(0);
                oscillator.events_xotuned().write_value(0);
                oscillator.tasks_xotune().write_value(1);
            }
            if oscillator.xo().stat().read().state() && oscillator.events_xotuned().read() != 0 {
                break;
            }
            timer.tasks_capture(0).write_value(1);
            assert!(
                timer.cc(0).read() < 200_000,
                "HFXO calibration startup timed out"
            );
        }
        timer.tasks_capture(0).write_value(1);
        let settled_from = timer.cc(0).read();
        loop {
            timer.tasks_capture(0).write_value(1);
            if timer.cc(0).read().wrapping_sub(settled_from) >= 50_000 {
                break;
            }
        }

        timer.tasks_stop().write_value(1);
        timer.tasks_clear().write_value(1);
        timer.cc(2).write_value(0);
        timer.cc(3).write_value(0);
        timer.tasks_start().write_value(1);
        let first = Instant::now().as_micros() + 10_000;
        // Reuse the owned GRTC channel and the same bridge for both endpoints.
        // Software rearms the second compare, but timestamps are hardware captures.
        for (capture, at) in [(2, first), (3, first + CALIBRATION_US as u64)] {
            self.disable();
            cortex_m::asm::dsb();
            timer.subscribe_capture(2).write(|w| w.set_en(false));
            timer.subscribe_capture(3).write(|w| w.set_en(false));
            self.routes
                .connect_grtc(clock.grtc.number(), &[timer.subscribe_capture(capture)]);
            self.routes.activate(&[0]);
            clock.grtc.set_compare(at);
            // nRF54L15 has no CCEN.PASTCC status: a compare armed in the past
            // fires at once, so check the arming time against the counter.
            #[cfg(feature = "nrf54l15")]
            assert!(
                Instant::now().as_micros() < at,
                "GRTC calibration compare armed too late"
            );
            while timer.cc(capture).read() == 0 {
                timer.tasks_capture(0).write_value(1);
                assert!(
                    timer.cc(0).read() < 2_000_000,
                    "GRTC/TIMER capture timed out"
                );
            }
            #[cfg(feature = "nrf54lm20")]
            assert!(
                !pac::GRTC.cc(clock.grtc.number()).ccen().read().pastcc(),
                "GRTC calibration compare armed too late"
            );
        }
        let measured = timer.cc(3).read().wrapping_sub(timer.cc(2).read());
        let tuned = oscillator.xo().stat().read().state()
            && oscillator.events_xotuneerror().read() == 0
            && oscillator.events_xotunefailed().read() == 0;

        self.clear_all();
        timer.subscribe_capture(3).write(|w| w.set_en(false));
        clock.grtc.disable();
        timer.tasks_stop().write_value(1);
        timer.tasks_clear().write_value(1);
        timer.shorts().write_value(shorts);
        if !requested {
            clock.stop_hfclk();
        }
        assert!(tuned, "HFXO changed during GRTC calibration");
        clock.ratio = GrtcRatio::measured(measured)
            .expect("GRTC/TIMER calibration outside supported clock range");
    }

    fn configure_peripheral_tx_ack(&mut self, _egu: &mut Nrf54Egu) {
        self.clear_peripheral_next_rx();
        #[cfg(feature = "ack-diagnostics")]
        pac::RADIO.events_end().write_value(0);
        // Completion must be armed before any START can transmit the ACK.
        self.routes.activate(&[4, 6, 7]);
        // Make ACK data/PACKETPTR writes visible before enabling DMA START.
        cortex_m::asm::dsb();
        pac::DPPIC10
            .chenset()
            .write_value(pac::dppic::regs::Chen(self.routes.mask(&[8])));
        self.routes.active_mask |= self.routes.mask(&[8]);
        // READY events are not replayed. A fallback uses the same one-shot
        // START channel, so READY racing this check cannot start TX twice.
        if pac::RADIO.state().read().state() == pac::radio::vals::State::TxIdle {
            Nrf54Egu::trigger_regs(&pac::EGU10, Trigger::TxAck(TxAck::Start));
        }
    }
}
