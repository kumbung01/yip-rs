# nRF54LM20A GRTC / TIMER comparison

Standalone Secure firmware, without YIP, radio, an async executor, or an Embassy
time driver. Booting starts only this experiment and RTT logging. It uses the
board's external 32.768 kHz crystal throughout.

Each round compares four cases, eight samples per case:

| HF source | GRTC policy |
| --- | --- |
| HFXO, running and tuned | `forced_active`: SYSCOUNTER[2].ACTIVE = 1 |
| HFXO, running and tuned | `released`: SYSCOUNTER[2].ACTIVE = 0 |
| HFINT, HFXO stopped | `forced_active` |
| HFINT, HFXO stopped | `released` |

`MODE.AUTOEN = Default` (0) in all cases. The CPU polls TIMER registers, so CPU
load stays similar while GRTC is allowed to sleep in the released case. This is
not a CPU sleep/power test. `released` describes the requested policy, not proof
that the counter slept. `rtcompare_sync` reports the observed RTCOMPARESYNC event;
it is not a sleep-duration measurement. No GRTC counter reads or logging occur
inside a measured interval. There is no time driver that could clear ACTIVE.

GRTC CC0 and CC2 are programmed 500,000 GRTC microseconds apart. Each event
captures the nominal 1 MHz TIMER10 through an equal-length DPPI/PPIB route.
The difference between the two hardware captures is the measurement. CPU/RTT
latency does not timestamp either endpoint. GRTC quantization and hardware-route
jitter can still affect the result. Source changes settle for approximately
50 ms before sampling; HFXO samples wait for XOTUNED first.

## Build and run

From `C:\git\rust\yip-rs`:

```powershell
cargo build --manifest-path firmware/nrf54-clock-sample/Cargo.toml --release --target thumbv8m.main-none-eabihf
probe-rs run --chip nRF54LM20A --probe 1366:1068:001051865026 --disable-double-buffering --verify --no-location firmware/nrf54-clock-sample/target/thumbv8m.main-none-eabihf/release/nrf54-clock-sample
```

The probe serial is the nRF54 probe configured in this repository. The run command
flashes the sample. It repeats until stopped or reset. Each round takes about
17 seconds. No buttons or central device are required.

## Reading the logs

- `timer_us_nominal`: TIMER ticks, with nominal 1 tick = 1 us. HFINT ticks are
  not independently accurate physical microseconds.
- `delta_us`: `timer_us_nominal - 500000`. Positive means TIMER advances faster
  than the GRTC time scale; negative means slower.
- `ppm`: `delta_us * 1000000 / 500000`. One TIMER tick corresponds to 2 ppm for
  this sample duration. This is measurement granularity, not guaranteed accuracy.
- `avg_delta_ns`: average delta expressed in ns for readable fractional-us means.
  Captures still have 1 us resolution.
- `avg_ppm` and the `MODE_DIFF` ppm value are directly expressed in ppm,
  including fractional values.
- `MODE_DIFF`: released mean minus forced-active mean with the same HF source.
  Compare this with sample spread to assess whether the GRTC policy matters.
- `SOURCE_DIFF`: HFINT mean minus HFXO mean for each policy. This also includes
  the TIMER clock-source change; it does not isolate GRTC error by itself.

This compares two on-chip time scales. It cannot establish absolute LFCLK
accuracy without an independent reference. No calibration coefficient is applied.
