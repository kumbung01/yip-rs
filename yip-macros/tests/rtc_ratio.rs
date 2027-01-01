// The included clock module has ARM-only users of some items.
#![allow(dead_code)]

// Exercise production timestamp conversion on the host against exact wide arithmetic.
// Supply the default margin policy without importing the MCU-dependent config module.
mod config {
    pub const RTC_MASK: u32 = 0x00ff_ffff;
    pub const BASE_RX_MARGIN_US: u32 = 30;
}

#[path = "../../src/hardware/nrf52/clock.rs"]
mod clock;
#[path = "../../src/hardware/nrf52/rtc_ratio.rs"]
mod rtc_ratio;

use clock::{TIMESTAMP_MASK, Timestamp};
use rtc_ratio::{CALIBRATION_RTC_TICKS, CAPTURE_RTC_TICKS, CAPTURE_TICKS_PER_US, RtcRatio};

fn interval_us(end: Timestamp, start: Timestamp, measured: u32) -> f64 {
    let bits = end.to_bits().wrapping_sub(start.to_bits()) & TIMESTAMP_MASK;
    bits as f64 * measured as f64 / (CALIBRATION_RTC_TICKS as f64 * 4294967296.0)
}

#[test]
fn conversion_error_is_bounded_for_all_supported_calibrations() {
    // A rounded Q0.32 coefficient contributes <= half a fractional bit per us.
    for measured in 450_000..=550_000 {
        let ratio = RtcRatio::measured(measured).unwrap();
        assert_eq!(ratio.measured_ticks(), measured);
        for us in [0, 1, 31, 250_000, 500_000, 2_000_000, u32::MAX] {
            let exact = ((us as u128 * CALIBRATION_RTC_TICKS as u128) << 32) / measured as u128;
            let actual = ratio.timer_to_rtc(us).to_bits() as u128;
            assert!(actual.abs_diff(exact) <= (us as u128).div_ceil(2));
        }
    }
}

#[test]
fn calibration_interval_and_reverse_conversions_use_one_mhz() {
    assert_eq!(CALIBRATION_RTC_TICKS, 32_768 / 2);
    let ratio = RtcRatio::nominal();
    assert_eq!(ratio.rtc_to_timer(CALIBRATION_RTC_TICKS), 500_000);
    assert!((ratio.timer_to_rtc(500_000).to_num::<f64>() - 16_384.0).abs() < 0.0001);
    for measured in [450_000, 499_939, 500_000, 500_250, 550_000] {
        let ratio = RtcRatio::measured(measured).unwrap();
        for rtc in [0, 1, 16_384, 65_536, 0x00ff_ffff] {
            assert_eq!(
                ratio.rtc_to_timer(rtc),
                (rtc as u64 * measured as u64 / 16_384) as u32
            );
        }
        for fraction in [0, 1, u32::MAX / 2, u32::MAX] {
            let exact_us = fraction as f64 * measured as f64 / (16_384.0 * 4294967296.0);
            assert!((ratio.fraction_to_timer(fraction) as f64 - exact_us).abs() <= 0.5);
        }
    }
    for invalid in [0, 449_999, 550_001, u32::MAX] {
        assert!(RtcRatio::measured(invalid).is_none());
    }
}

#[test]
fn capture_at_16_mhz_rounds_to_the_one_mhz_calibration_ticks() {
    let nominal = CAPTURE_RTC_TICKS as u64 * CAPTURE_TICKS_PER_US as u64 * 1_000_000 / 32_768;
    assert_eq!(nominal, 2_000_000);
    for (captured, expected) in [
        (2_000_000, 500_000),
        (2_000_040, 500_010), // +20 ppm survives the division
        (2_000_001, 500_000),
        (2_000_002, 500_001),
        (1_999_997, 499_999),
        (1_800_000, 450_000),
        (2_200_000, 550_000),
    ] {
        let ratio = RtcRatio::from_capture(captured).unwrap();
        assert_eq!(ratio.measured_ticks(), expected);
    }
    for invalid in [0, 500_000, 1_799_997, 2_200_002, u32::MAX] {
        assert!(RtcRatio::from_capture(invalid).is_none());
    }
}

#[test]
fn repeated_addition_preserves_fraction_without_accumulating_timer_rounding() {
    let ratio = RtcRatio::measured(499_939).unwrap();
    let start = Timestamp::from_num(123);
    let mut time = start;
    for _ in 0..500 {
        time += ratio.timer_to_rtc(1000);
    }
    assert_eq!(time, start + ratio.timer_to_rtc(500_000));
    assert!((interval_us(time, start, ratio.measured_ticks()) - 500_000.0).abs() < 0.002);
}

#[test]
fn captures_use_the_new_rtc_edge_and_do_not_add_the_rx_fraction_twice() {
    let ratio = RtcRatio::measured(499_939).unwrap();
    let old_scan = Timestamp::from_num(10);
    let new_window = Timestamp::from_num(0x00ff_fff0u32) + Timestamp::from_num(0.75);
    let captured = clock::captured_timestamp(new_window, 174_000, ratio);
    assert!(captured.to_num::<u32>() < 0x00ff_fff0);
    let edge = new_window.int();
    assert!((interval_us(captured, edge, ratio.measured_ticks()) - 174_000.0).abs() < 0.001);
    assert_eq!(captured, clock::captured_timestamp(edge, 174_000, ratio));
    assert_ne!(
        captured,
        clock::captured_timestamp(old_scan, 174_000, ratio)
    );
}
