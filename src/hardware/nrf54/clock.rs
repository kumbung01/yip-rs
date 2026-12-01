#[cfg(target_arch = "arm")]
use crate::hardware::api::ClockDriver;

#[cfg(target_arch = "arm")]
use core::marker::PhantomData;
#[cfg(target_arch = "arm")]
use embassy_time::Instant;

#[cfg(target_arch = "arm")]
use embassy_nrf::{Peri, PeripheralType, peripherals, timer::Timer};

#[cfg(target_arch = "arm")]
use crate::config::*;
#[cfg(target_arch = "arm")]
use crate::params::ClockParams;

#[path = "clock/ratio.rs"]
pub(crate) mod ratio;
use ratio::GrtcRatio;

// About three 32.768 kHz ticks, matching the nRF52 scheduling headroom.
#[cfg(target_arch = "arm")]
const SCHEDULE_MARGIN_US: u32 = 100;
#[cfg(target_arch = "arm")]
const MAX_REFERENCE_AGE_US: u64 = 2_000_000;

/*
 * Clock handles all timing related functions.
 */

#[cfg(target_arch = "arm")]
pub trait GrtcChannel: PeripheralType + 'static {
    const NUMBER: usize;
}

#[cfg(target_arch = "arm")]
macro_rules! impl_grtc_channels {
    ($($number:literal),* $(,)?) => {
        paste::paste! {
            $(
                impl GrtcChannel for peripherals::[<GRTC_CH $number>] {
                    const NUMBER: usize = $number;
                }
            )*
        }
    };
}

// CC11 belongs to Embassy's time driver; some HAL releases also hide CH1.
// Expose only channels available in both the released and local HAL.
#[cfg(target_arch = "arm")]
impl_grtc_channels!(0, 2, 3, 4, 5, 6, 7, 8, 9, 10);

#[cfg(target_arch = "arm")]
pub(crate) struct GrtcCc<'d> {
    number: usize,
    _p: PhantomData<&'d ()>,
}

#[cfg(target_arch = "arm")]
impl<'d> GrtcCc<'d> {
    pub fn new<G: GrtcChannel>(_token: Peri<'d, G>) -> Self {
        Self {
            number: G::NUMBER,
            _p: PhantomData,
        }
    }

    pub(crate) fn disable(&mut self) {
        let grtc = embassy_nrf::pac::GRTC;
        // Writing CCL alone disarms this channel, without stopping Embassy's GRTC.
        let low = grtc.cc(self.number).ccl().read();
        grtc.cc(self.number).ccl().write_value(low);
        grtc.events_compare(self.number).write_value(0);
    }

    pub fn set_compare(&mut self, timestamp: u64) {
        let cc = embassy_nrf::pac::GRTC.cc(self.number);

        debug_assert!(timestamp < (1u64 << 52), "GRTC timestamp exceeds 52 bits");
        embassy_nrf::pac::GRTC
            .events_compare(self.number)
            .write_value(0);
        // CCL disables comparison; writing CCH re-enables it.
        cc.ccl().write_value(timestamp as u32);
        cc.cch().write(|w| {
            w.set_cch(((timestamp >> 32) & 0xF_FFFF) as u32);
        });
    }
}

// Retain the complete 52-bit GRTC range and the fractional capture conversion.
pub(crate) type Timestamp = fixed::types::U52F12;

#[cfg(target_arch = "arm")]
pub(crate) struct Nrf54Clock {
    pub(crate) grtc: GrtcCc<'static>,
    pub(crate) timer: Timer<'static>,
    ts: Timestamp,
    pub(crate) hfclk_requested: bool,
    hfclk_startup_us: u32,
    pub(crate) ratio: GrtcRatio,
    params: ClockParams,
    /// GRTC.TIMEOUT as the time driver left it, while the central has it raised.
    grtc_timeout: Option<u16>,
}

#[cfg(target_arch = "arm")]
impl Nrf54Clock {
    pub fn new<G: GrtcChannel>(
        grtc: Peri<'static, G>,
        timer: Peri<'static, peripherals::TIMER10>,
    ) -> Self {
        let mut timer = Timer::new(timer);

        // Work around the released HAL's 16 MHz assumption for TIMER10.
        // TIMER10 runs from 32 MHz: PRESCALER=5 gives a 1 MHz counter.
        const {
            debug_assert!(
                TIMER_TICKS_PER_US == 1,
                "update TIMER10 prescaler for the configured tick rate"
            );
        }
        timer.regs().prescaler().write(|w| w.set_prescaler(5));
        timer.regs().bitmode().write(|w| {
            w.set_bitmode(TIMER_BITMODE);
        });

        Self {
            grtc: GrtcCc::new(grtc),
            timer: timer,
            ts: Timestamp::ZERO,
            hfclk_requested: embassy_nrf::pac::CLOCK.xo().run().read().status(),
            hfclk_startup_us: 0,
            ratio: GrtcRatio::nominal(),
            params: ClockParams::DEFAULT,
            grtc_timeout: None,
        }
    }
}

// hw specific impl
#[cfg(target_arch = "arm")]
impl Nrf54Clock {
    pub(crate) fn grtc_num(&self) -> usize {
        self.grtc.number
    }
}

// central impl

#[cfg(target_arch = "arm")]
pub(crate) type Timing = crate::hardware::api::clock::Timing<Timestamp>;

#[cfg(target_arch = "arm")]
impl ClockDriver for Nrf54Clock {
    type Timing = Timing;

    fn configure(&mut self, params: ClockParams) {
        self.params = params;
    }

    fn start_central(&mut self) {
        // Slots are counted from `ts` on the shared GRTC, which keeps running
        // while stopped. Restart the count from now, as nRF52 does by clearing
        // its slot timer; otherwise a start long after boot or a previous stop
        // truncates `now - ts` to u32 and schedules compares in the past.
        self.ts = Timestamp::from_num(Instant::now().as_micros());

        // The time driver lets SYSCOUNTER sleep a few LFCLK cycles after the
        // CPU does, and reading the time then waits about 10 us for it to wake.
        // Every slot handler reads the time, so keep SYSCOUNTER awake for a
        // whole slot. TIMEOUT is global to GRTC: raise it only, and restore it
        // on stop.
        let timeout = embassy_nrf::pac::GRTC.timeout();
        let current = timeout.read().value();
        if self.params.slot_lfclk_cycles > current {
            self.grtc_timeout.get_or_insert(current);
            timeout.write(|w| w.set_value(self.params.slot_lfclk_cycles));
        }
    }

    fn stop_central(&mut self) {
        if let Some(timeout) = self.grtc_timeout.take() {
            embassy_nrf::pac::GRTC.timeout().write(|w| w.set_value(timeout));
        }
        self.grtc.disable();
        self.timer.stop();
        self.timer.clear();
    }

    fn set_next_slot_central(&mut self) -> u32 {
        let now_us = Instant::now().as_micros();
        let radio_margin_us = ISR_MARGIN_US;
        let elapsed_us = (now_us - self.ts.to_num::<u64>()) as u32;
        let slot_us = self.params.slot_us;
        let slot_diff = (elapsed_us + radio_margin_us).div_ceil(slot_us);
        let tx_start = self
            .ts
            .to_num::<u64>()
            .wrapping_add((slot_diff).wrapping_mul(slot_us) as u64);

        self.ts = Timestamp::from_num(tx_start);

        self.grtc.set_compare(tx_start);

        slot_diff
    }

    fn set_timeout_central(&mut self, bytes: usize) -> u32 {
        let p = self.params;
        let tx_ticks = p.addr_delay_ticks
            + p.header_ticks
            + (bytes as u32 + RADIO_CRC_LEN_BYTES) * p.ticks_per_byte;
        // Address deadline for the reply: a matched RXADDRESS stops TIMER10
        // (see `configure_central`), so the reply's airtime is not part of it.
        // Replies start on hardware TXREADY.
        let rx_ticks = p.addr_delay_ticks;

        let timeout_ticks =
            tx_ticks + rx_ticks + p.ack_chain_delay_ticks + TIMEOUT_MARGIN_TIMER_TICKS;
        debug_assert!(
            timeout_ticks < us_to_timer_ticks32(p.slot_us - TIMESLOT_MARGIN_US),
            "timeout_ticks: {}, slotsize timeout: {}",
            timeout_ticks,
            us_to_timer_ticks32(p.slot_us - TIMESLOT_MARGIN_US)
        );

        self.timer.cc(0).write(timeout_ticks);

        timeout_ticks
    }

    fn calibrate_hfclk(&mut self) {
        const TIMEOUT_US: u64 = 10_000;
        const SETTLE_US: u64 = 5_000;

        // Embassy owns the running GRTC; only read it during calibration.
        let now = || Instant::now().as_micros();
        let clock = embassy_nrf::pac::CLOCK;
        let stop_requested_at = now();
        clock.tasks_xostop().write_value(1);
        clock.tasks_pllstop().write_value(1);
        while clock.xo().stat().read().state() {
            assert!(
                now() - stop_requested_at < TIMEOUT_US,
                "HFCLK did not stop for calibration"
            );
            core::hint::spin_loop();
        }
        // Allow the crystal oscillation to decay before measuring a cold start.
        let stopped_at = now();
        while now() - stopped_at < SETTLE_US + 1 {
            core::hint::spin_loop();
        }

        clock.events_xotuned().write_value(0);
        clock.events_xotunefailed().write_value(0);
        clock.events_xotuneerror().write_value(0);
        let started_at = now();
        // nRF54LM20 erratum 39: explicitly request PLL before HFXO.
        clock.tasks_pllstart().write_value(1);
        clock.tasks_xostart().write_value(1);
        loop {
            if clock.events_xotunefailed().read() != 0 || clock.events_xotuneerror().read() != 0 {
                clock.events_xotunefailed().write_value(0);
                clock.events_xotuneerror().write_value(0);
                clock.events_xotuned().write_value(0);
                clock.tasks_xotune().write_value(1);
            }
            if clock.events_xotuned().read() != 0 {
                break;
            }
            assert!(now() - started_at < TIMEOUT_US, "HFCLK startup timed out");
            core::hint::spin_loop();
        }
        // Cover one GRTC tick of quantization, then retain the 25% startup margin.
        let elapsed_us = (now() - started_at) as u32 + 1;
        self.hfclk_startup_us = elapsed_us + elapsed_us.div_ceil(4);
        #[cfg(feature = "defmt")]
        defmt::info!(
            "HFXO cold start to XOTUNED {} us (+1 quantization); scheduled margin {} us",
            elapsed_us,
            self.hfclk_startup_us
        );
        if !self.hfclk_requested {
            clock.tasks_xostop().write_value(1);
            clock.tasks_pllstop().write_value(1);
        }
    }

    fn start_hfclk(&mut self) {
        embassy_nrf::pac::CLOCK.tasks_pllstart().write_value(1);
        embassy_nrf::pac::CLOCK.tasks_xostart().write_value(1);
        self.hfclk_requested = true;
    }

    fn stop_hfclk(&mut self) {
        embassy_nrf::pac::CLOCK.tasks_xostop().write_value(1);
        embassy_nrf::pac::CLOCK.tasks_pllstop().write_value(1);
        self.hfclk_requested = false;
    }

    fn start_peripheral(&mut self) {
        // GRTC is owned and started by Embassy; only our CC and TIMER10 are reset.
        self.grtc.disable();
        self.timer.stop();
        self.timer.clear();
        // CC1 owns peripheral timeout cleanup, independent of DPPI gating.
        // Early CRC completion may leave TIMER running until CC1 or the next
        // receive-window setup, which also stops and clears it explicitly.
        self.timer.regs().shorts().modify(|w| {
            w.set_compare_stop(1, true);
            w.set_compare_clear(1, true);
        });
        self.ts = Timestamp::from_num(Instant::now().as_micros());
    }

    fn stop_peripheral(&mut self) {
        self.grtc.disable();
        self.timer.stop();
        self.timer.clear();
    }

    fn set_next_sync(&mut self) {
        // Erratum 20: keep the MCU domain awake through RX and its ACK.
        embassy_nrf::pac::POWER.tasks_constlat().write_value(1);
        let startup_us = if self.hfclk_requested {
            0
        } else {
            self.start_hfclk();
            self.hfclk_startup_us
        };
        let now = Instant::now().as_micros();
        let margin = SCHEDULE_MARGIN_US + startup_us;
        let at = now + margin as u64;
        self.timer.stop();
        self.timer.clear();
        self.timer.cc(2).write(0);
        self.timer.cc(1).write(self.params.sync_timeout_ticks);
        self.ts = Timestamp::from_num(at);
        self.grtc.set_compare(at);
    }

    fn set_next_hb_wake(&mut self, tm: &Timing) {
        // The completed exchange no longer needs the RADIO erratum workaround.
        embassy_nrf::pac::POWER.tasks_lowpwr().write_value(1);
        let now = Instant::now().as_micros();
        let elapsed = now.wrapping_sub(tm.sync.to_num::<u64>());
        let at = if elapsed >= MAX_REFERENCE_AGE_US {
            now + SCHEDULE_MARGIN_US as u64
        } else {
            let min_grtc = elapsed as u32 + SCHEDULE_MARGIN_US;
            let earliest_us = self.ratio.grtc_to_timer(min_grtc);
            let hb_us = tm.hb_loops * tm.loop_us;
            let periods = (earliest_us + tm.loop_us) / hb_us + 1;
            let mut prepare_us = periods * hb_us - tm.loop_us;
            if (tm.sync.frac() + self.ratio.timer_to_grtc(prepare_us)).to_num::<u32>() < min_grtc {
                prepare_us += hb_us;
            }
            let wake = tm.sync + self.ratio.timer_to_grtc(prepare_us);
            wake.to_num::<u64>()
        };
        self.grtc.set_compare(at);
    }

    fn set_next_slot_peripheral(&mut self, tm: &Timing) -> Result<(u32, u32), ()> {
        embassy_nrf::pac::POWER.tasks_constlat().write_value(1);
        let startup_us = if self.hfclk_requested {
            0
        } else {
            self.start_hfclk();
            self.hfclk_startup_us
        };
        self.timer.stop();
        self.timer.clear();
        let now = Instant::now().as_micros();
        let elapsed = now.wrapping_sub(tm.sync.to_num::<u64>());
        if elapsed >= MAX_REFERENCE_AGE_US || tm.loop_us == 0 {
            link_diagnostic!(
                "LINK P SCHEDULE_REJECT now_us={} sync_us={} elapsed_us={} loop_us={}",
                now,
                tm.sync.to_num::<u64>(),
                elapsed,
                tm.loop_us
            );
            return Err(());
        }
        let elapsed_us = self.ratio.grtc_to_timer(elapsed as u32);
        let horizon = elapsed_us + 4 * tm.loop_us + 2_000;
        let rx_margin_us = BASE_RX_MARGIN_US + (horizon * self.params.relative_clock_ppm).div_ceil(1_000_000);
        let min_grtc = elapsed as u32 + SCHEDULE_MARGIN_US + startup_us;
        // Start below the anchor fraction; the exact comparison selects the first safe slot.
        let distance_us = self.ratio.grtc_to_timer(min_grtc - 1) + rx_margin_us;
        let mut loops = distance_us.div_ceil(tm.loop_us).max(1);
        let start = 'window: {
            for _ in 0..4 {
                let start_us = loops
                    .checked_mul(tm.loop_us)
                    .and_then(|us| us.checked_sub(rx_margin_us))
                    .ok_or(())?;
                let delta = self.ratio.timer_to_grtc(start_us);
                if (tm.sync.frac() + delta).to_num::<u32>() >= min_grtc {
                    break 'window tm.sync.checked_add(delta).ok_or(())?;
                }
                loops += 1;
            }
            return Err(());
        };
        // Address deadline: a matched RXADDRESS stops TIMER10 (see
        // `configure_rx`) and the radio then always ends the packet with CRCOK
        // or CRCERROR. timing-diagnostics needs TIMER10 running for its
        // completion-latency captures, so it keeps the full-packet deadline.
        let packet_airtime = if cfg!(feature = "timing-diagnostics") {
            self.params.packet_airtime_ticks
        } else {
            0
        };
        let timeout = self.params.addr_delay_ticks
            + packet_airtime
            + TIMEOUT_MARGIN_TIMER_TICKS
            + us_to_timer_ticks32(2 * rx_margin_us);
        self.timer.cc(2).write(0);
        self.timer.cc(1).write(timeout);
        // RXEN and TIMER START share the whole-microsecond GRTC compare event.
        self.ts = start.int();
        self.grtc.set_compare(start.to_num::<u64>());
        Ok((loops, timeout))
    }

    fn update_sync(&mut self, tm: &mut Timing) -> UpdateResult {
        let Some(sync) = self
            .timer
            .cc(2)
            .read()
            .checked_sub(self.params.addr_delay_ticks)
        else {
            return UpdateResult::Failed;
        };
        let Some(new_ts) = captured_timestamp(self.ts, sync, self.ratio) else {
            return UpdateResult::Failed;
        };
        tm.sync = new_ts;
        UpdateResult::Updated
    }

    #[cfg(all(feature = "timing-diagnostics", target_arch = "arm"))]
    fn irq_latency(&self, point: crate::hardware::api::clock::LatencyPoint) -> Option<(usize, u32)> {
        use crate::hardware::api::clock::LatencyPoint;
        match point {
            LatencyPoint::Wake => {
                let now = Instant::now().as_micros();
                let cc = embassy_nrf::pac::GRTC.cc(self.grtc_num());
                let scheduled =
                    (u64::from(cc.cch().read().cch()) << 32) | u64::from(cc.ccl().read());
                now.checked_sub(scheduled)
                    .and_then(|us| u32::try_from(us).ok())
                    .map(|us| (0, us))
            }
            LatencyPoint::RxDone => {
                let timer = embassy_nrf::pac::TIMER10;
                timer.tasks_capture(3).write_value(1);
                let entry = timer.cc(3).read();
                let event = timer.cc(0).read();
                // CC1 stops/clears TIMER on timeout; only an intact CRC-success capture is usable.
                (embassy_nrf::pac::RADIO.events_crcok().read() != 0 && event != 0 && entry >= event)
                    .then_some((1, entry.wrapping_sub(event)))
            }
        }
    }

    #[cfg(all(feature = "timing-diagnostics", target_arch = "arm"))]
    fn record_irq_latency(&self, (row, us): (usize, u32)) {
        use core::sync::atomic::Ordering::Relaxed;
        let row = &YIP_IRQ_LATENCY[row];
        row[0].fetch_add(1, Relaxed);
        row[1].fetch_min(us, Relaxed);
        row[2].fetch_max(us, Relaxed);
        row[3].store(us, Relaxed);
    }

}

/// TIMER capture is relative to the programmed whole-microsecond GRTC compare.
pub(crate) fn captured_timestamp(
    start: Timestamp,
    timer_ticks: u32,
    ratio: GrtcRatio,
) -> Option<Timestamp> {
    start.int().checked_add(ratio.timer_to_grtc(timer_ticks))
}

// Count/min/max/last microseconds: scheduled prewake -> handler, RX completion -> handler.
#[cfg(all(feature = "timing-diagnostics", target_arch = "arm"))]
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
