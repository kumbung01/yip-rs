// The included clock module has feature-gated diagnostics this crate does not declare.
#![allow(unexpected_cfgs)]

#[path = "../../src/hardware/nrf54/clock.rs"]
mod clock;

use clock::ratio::{GrtcRatio, CALIBRATION_US};
use clock::{captured_timestamp, Timestamp};

#[test]
fn calibration_uses_one_mhz_for_half_a_second() {
    assert_eq!(CALIBRATION_US, 500_000);
    for invalid in [0, 449_999, 550_001, u32::MAX] {
        assert!(GrtcRatio::measured(invalid).is_none());
    }
    let ratio = GrtcRatio::nominal();
    for us in [0, 1, 31, 500_000, 2_000_000] {
        assert_eq!(ratio.timer_to_grtc(us), Timestamp::from_num(us));
        assert_eq!(ratio.grtc_to_timer(us), us);
    }
}

#[test]
fn forward_conversion_error_is_bounded_for_every_supported_calibration() {
    for measured in 450_000..=550_000 {
        let ratio = GrtcRatio::measured(measured).unwrap();
        for ticks in [0, 1, 93, 31_250, 500_000, 2_000_000, u32::MAX] {
            let exact = ((ticks as u128 * CALIBRATION_US as u128) << 12) / measured as u128;
            let actual = ratio.timer_to_grtc(ticks).to_bits() as u128;
            // Q1.31 rounding contributes <= ticks / 2^20 timestamp bits;
            // reducing to 12 fractional bits contributes at most one more bit.
            assert!(actual.abs_diff(exact) <= (ticks as u128).div_ceil(1 << 20) + 1);
        }
    }
}

#[test]
fn reverse_conversion_is_within_one_timer_tick_of_exact_floor() {
    for measured in [450_000, 499_939, 500_000, 500_250, 550_000] {
        let ratio = GrtcRatio::measured(measured).unwrap();
        for grtc in (0..=2_000_000).step_by(137).chain([u32::MAX / 2]) {
            let exact = (grtc as u64 * measured as u64 / CALIBRATION_US as u64) as u32;
            assert!(ratio.grtc_to_timer(grtc).abs_diff(exact) <= 1);
        }
    }
}

#[test]
fn captures_preserve_grtc_range_and_use_the_programmed_compare_edge() {
    let measured = 499_939;
    let ratio = GrtcRatio::measured(measured).unwrap();
    for edge in [(1u64 << 32) - 10, (1u64 << 40) + 123_456] {
        let start = Timestamp::from_num(edge) + Timestamp::from_num(0.75);
        let actual = captured_timestamp(start, 93, ratio).unwrap();
        let exact =
            ((edge as u128) << 12) + ((93u128 * CALIBRATION_US as u128) << 12) / measured as u128;
        assert!(actual.to_bits() as u128 >= (edge as u128) << 12);
        assert!((actual.to_bits() as u128).abs_diff(exact) <= 1);
        assert_eq!(actual, captured_timestamp(start.int(), 93, ratio).unwrap());
        assert_ne!(actual.frac(), Timestamp::ZERO);
    }
}

#[test]
fn each_packet_capture_replaces_the_anchor_without_accumulating_old_phase() {
    let measured = 500_250;
    let ratio = GrtcRatio::measured(measured).unwrap();
    let first = (1u64 << 32) + 100;
    let mut anchor = Timestamp::from_num(first);
    for packet in 1..=1000u64 {
        let edge = first + packet * 1000;
        let capture = 90 + (packet % 3) as u32;
        let previous = anchor;
        anchor = captured_timestamp(Timestamp::from_num(edge), capture, ratio).unwrap();
        let exact = ((edge as u128) << 12)
            + ((capture as u128 * CALIBRATION_US as u128) << 12) / measured as u128;
        assert!(anchor > previous);
        assert!((anchor.to_bits() as u128).abs_diff(exact) <= 1);
    }
}

#[test]
fn capture_overflow_is_rejected_at_the_52_bit_counter_limit() {
    let last_us = Timestamp::from_num((1u64 << 52) - 1);
    assert_eq!(
        captured_timestamp(last_us, 0, GrtcRatio::nominal()),
        Some(last_us)
    );
    assert_eq!(captured_timestamp(last_us, 1, GrtcRatio::nominal()), None);
}
