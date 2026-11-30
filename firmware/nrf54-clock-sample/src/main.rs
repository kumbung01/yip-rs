#![no_std]
#![no_main]

use defmt_rtt as _;
use embassy_nrf::{
    config::{Config, HfclkSource, LfclkSource},
    pac::{self, grtc::vals::Autoen, grtc::vals::Busy},
    timer::Timer,
};

const INTERVAL_US: u32 = 500_000;
const SAMPLES: u32 = 8;
const DOMAIN: usize = 2; // Application Secure access to SYSCOUNTER.

// This executable owns GRTC. No executor, Embassy time driver, or YIP is linked.
#[cortex_m_rt::entry]
fn main() -> ! {
    let mut config = Config::default();
    config.hfclk_source = HfclkSource::Internal;
    config.lfclk_source = LfclkSource::ExternalXtal;
    let p = embassy_nrf::init(config);
    let mut timer = Timer::new(p.TIMER10);
    // TIMER10's input is 32 MHz; both experiments use nominal 1 MHz ticks.
    timer.regs().prescaler().write(|w| w.set_prescaler(5));
    let grtc = pac::GRTC;
    grtc.mode().write(|w| {
        w.set_syscounteren(false);
        w.set_autoen(Autoen::Default);
    });
    while !grtc.status().lftimer().read().ready() {}
    grtc.tasks_clear().write_value(1);
    while !grtc.status().lftimer().read().ready() {}
    grtc.tasks_start().write_value(1);
    while !grtc.status().lftimer().read().ready() {}
    // TIMEOUT must exceed WAKETIME plus at least one LFCLK guard cycle.
    grtc.timeout().write(|w| w.set_value(8));
    grtc.waketime().write(|w| w.set_value(4));
    grtc.interval().write(|w| w.set_value(0));
    grtc.mode().modify(|w| w.set_syscounteren(true));

    // Two equal-length hardware routes, configured before either compare fires:
    // GRTC CC0/CC2 -> DPPIC20 -> PPIB21/11 -> DPPIC10 -> TIMER10 CAPTURE0/1.
    // No ISR or CPU timestamp participates in the measured interval.
    for (route, cc) in [(0, 0), (1, 2)] {
        grtc.publish_compare(cc).write(|w| {
            w.set_chidx(route as u8);
            w.set_en(true);
        });
        pac::PPIB21.subscribe_send(route).write(|w| {
            w.set_chidx(route as u8);
            w.set_en(true);
        });
        pac::PPIB11.publish_receive(route).write(|w| {
            w.set_chidx(route as u8);
            w.set_en(true);
        });
        pac::TIMER10.subscribe_capture(route).write(|w| {
            w.set_chidx(route as u8);
            w.set_en(true);
        });
    }
    pac::DPPIC20
        .chenset()
        .write_value(pac::dppic::regs::Chen(3));
    pac::DPPIC10
        .chenset()
        .write_value(pac::dppic::regs::Chen(3));

    defmt::info!(
        "CLOCK TEST nRF54LM20A: LF=LFXO, TIMER=1MHz, interval_us={}, samples={}",
        INTERVAL_US,
        SAMPLES
    );
    defmt::info!("delta_us = TIMER nominal us - GRTC us; positive means TIMER advances faster");
    defmt::info!(
        "forced_active: ACTIVE=1; released: ACTIVE=0; AUTOEN=0 in both; CPU polls TIMER only"
    );
    defmt::info!(
        "released permits GRTC sleep, not a claim of observed sleep; rtcompare_sync is an event flag"
    );
    defmt::info!("avg_delta_ns is an average of 1us samples, not ns capture resolution");

    let mut round = 0u32;
    loop {
        round = round.wrapping_add(1);
        let mut averages = [[0i64; 2]; 2];
        for (clock_index, hfxo) in [true, false].into_iter().enumerate() {
            let clock_name = if hfxo { "HFXO" } else { "HFINT" };
            select_hf_clock(&timer, hfxo);
            defmt::info!(
                "CLOCK round={} source={} xo_running={} lfclk_stat=0x{:08x}",
                round,
                clock_name,
                pac::CLOCK.xo().stat().read().state(),
                pac::CLOCK.lfclk().stat().read().0
            );

            let mut sums = [0i64; 2];
            let mut mins = [i64::MAX; 2];
            let mut maxs = [i64::MIN; 2];
            for sample in 1..=SAMPLES {
                // Alternate pair order to reduce systematic temperature/order bias.
                let order = if sample % 2 == 1 { [0, 1] } else { [1, 0] };
                for policy in order {
                    let forced_active = policy == 0;
                    let (elapsed, rtcompare_sync) = measure(&timer, forced_active);
                    assert_eq!(
                        pac::CLOCK.xo().stat().read().state(),
                        hfxo,
                        "HFXO state changed"
                    );
                    assert!(
                        pac::CLOCK.events_xotuneerror().read() == 0,
                        "HFXO tuning error"
                    );
                    let delta = elapsed as i64 - INTERVAL_US as i64;
                    sums[policy] += delta;
                    mins[policy] = mins[policy].min(delta);
                    maxs[policy] = maxs[policy].max(delta);
                    let ppm = delta * 1_000_000 / INTERVAL_US as i64;
                    defmt::info!(
                        "SAMPLE round={} source={} mode={} n={} grtc_us={} timer_us_nominal={} delta_us={} ppm={} rtcompare_sync={}",
                        round,
                        clock_name,
                        if forced_active {
                            "forced_active"
                        } else {
                            "released"
                        },
                        sample,
                        INTERVAL_US,
                        elapsed,
                        delta,
                        ppm,
                        rtcompare_sync
                    );
                }
            }
            for policy in 0..2 {
                averages[clock_index][policy] = sums[policy] * 1_000 / SAMPLES as i64;
                let avg_ppm =
                    sums[policy] as f32 * 1_000_000.0 / (SAMPLES as f32 * INTERVAL_US as f32);
                defmt::info!(
                    "SUMMARY round={} source={} mode={} samples={} avg_delta_ns={} min_delta_us={} max_delta_us={} avg_ppm={=f32}",
                    round,
                    clock_name,
                    if policy == 0 {
                        "forced_active"
                    } else {
                        "released"
                    },
                    SAMPLES,
                    averages[clock_index][policy],
                    mins[policy],
                    maxs[policy],
                    avg_ppm
                );
            }
            let difference = averages[clock_index][1] - averages[clock_index][0];
            defmt::info!(
                "MODE_DIFF round={} source={} released_minus_active_ns={} ppm={=f32}",
                round,
                clock_name,
                difference,
                difference as f32 * 1_000.0 / INTERVAL_US as f32
            );
        }
        defmt::info!(
            "SOURCE_DIFF round={} HFINT_minus_HFXO_active_ns={} HFINT_minus_HFXO_released_ns={}",
            round,
            averages[1][0] - averages[0][0],
            averages[1][1] - averages[0][1]
        );
    }
}

fn select_hf_clock(timer: &Timer<'_>, hfxo: bool) {
    let clock = pac::CLOCK;
    timer.stop();
    timer.clear();
    timer.start();
    clock.tasks_xostop().write_value(1);
    while clock.xo().stat().read().state() {
        assert!(timer.cc(3).capture() < 200_000, "HFXO did not stop");
    }
    clock.events_xostarted().write_value(0);
    clock.events_xotuned().write_value(0);
    clock.events_xotuneerror().write_value(0);
    clock.events_xotunefailed().write_value(0);
    if hfxo {
        clock.tasks_xostart().write_value(1);
        while clock.events_xotuned().read() == 0 {
            assert!(timer.cc(3).capture() < 200_000, "HFXO tuning timed out");
            if clock.events_xotunefailed().read() != 0 || clock.events_xotuneerror().read() != 0 {
                clock.events_xotunefailed().write_value(0);
                clock.events_xotuneerror().write_value(0);
                clock.tasks_xotune().write_value(1);
            }
        }
    }
    // Let the source transition and GRTC synchronization settle before sampling.
    let settled_from = timer.cc(3).capture();
    while timer.cc(3).capture().wrapping_sub(settled_from) < 50_000 {}
    timer.stop();
}

fn measure(timer: &Timer<'_>, forced_active: bool) -> (u32, bool) {
    let grtc = pac::GRTC;
    let counter = grtc.syscounter(DOMAIN);
    counter.active().write(|w| w.set_active(true));
    timer.stop();
    timer.clear();
    timer.cc(0).write(0);
    timer.cc(1).write(0);
    timer.start();
    let now = loop {
        let low = counter.syscounterl().read();
        let high = counter.syscounterh().read();
        if high.busy() == Busy::Ready && !high.overflow() {
            break ((high.value() as u64) << 32) | low as u64;
        }
        assert!(timer.cc(3).capture() < 100_000, "GRTC did not synchronize");
    };
    let first = now + 10_000;
    for (cc, at) in [(0, first), (2, first + INTERVAL_US as u64)] {
        grtc.events_compare(cc).write_value(0);
        grtc.cc(cc).ccl().write_value(at as u32);
        grtc.cc(cc).cch().write(|w| w.set_cch((at >> 32) as u32));
    }
    grtc.events_rtcomparesync().write_value(0);
    counter.active().write(|w| w.set_active(forced_active));
    cortex_m::asm::dsb();

    // Reading GRTC here would wake it and contaminate the released experiment.
    // Even with the CPU running, AUTOEN=0 permits GRTC's own sleep state.
    while timer.cc(1).read() == 0 {
        assert!(
            timer.cc(3).capture() < 2_000_000,
            "GRTC -> TIMER capture timed out"
        );
    }
    let start = timer.cc(0).read();
    let end = timer.cc(1).read();
    timer.stop();
    assert!(
        start != 0 && end > start,
        "missing or unordered hardware capture"
    );
    assert!(
        !grtc.cc(0).ccen().read().pastcc() && !grtc.cc(2).ccen().read().pastcc(),
        "late compare setup"
    );
    let rtcompare_sync = grtc.events_rtcomparesync().read() != 0;
    counter.active().write(|w| w.set_active(false));
    (end - start, rtcompare_sync)
}

#[panic_handler]
fn panic(info: &core::panic::PanicInfo<'_>) -> ! {
    defmt::error!("CLOCK TEST FAILED: {}", defmt::Display2Format(info));
    loop {
        cortex_m::asm::wfi();
    }
}
