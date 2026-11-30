# nRF54 peripheral

nRF54LM20A application core, Secure mode, without a bootloader.

`src/main.rs` uses the same hardware resources and DK button pins as
[nrf54-central](../nrf54-central/README.md). Embassy's time driver uses GRTC_CH11;
the radio scheduler owns GRTC_CH0, independently of the three-second send timer.

ACK automatic READY -> START is disabled: after
preparing the ACK, the role arms a one-shot TXREADY -> START route with an
already-ready fallback. It does not busy-wait for TX ramp-up.

- Initially waits for a button before calling `yip::peripheral::start()`.
- The most recent button received while scanning is sent after connection.
- Connected presses send a 200-byte message; incoming packets are logged.
- While connected, sends 1, 2, 3, 4 repeatedly at three-second intervals.
- Each received message prints cumulative send/receive statistics.
- There is no inactivity shutdown.

`PERIPHERAL_ID` is 1 for the second peripheral on the two-link central.
Change `SEND_INTERVAL` to adjust the periodic send interval.

The `nrf54lm20` feature enables `reduce-rram-latency`. RRAM stays in Standby
from connected RX scheduling until RX completion, then returns to PowerOff.
Stopping the peripheral also restores PowerOff.

From the repository root:

```powershell
cargo build --manifest-path firmware/nrf54-peripheral/Cargo.toml --release --target thumbv8m.main-none-eabihf
```

Or run `cargo run --release` from this directory with the appropriate nRF54
probe runner. Logs use defmt RTT, not USB serial. The local memory map reserves
the KMU SRAM area and is independent of the nRF52 and UF2 firmware layouts.

Clock synchronization uses a 1 MHz TIMER both at runtime and during the
500 ms GRTC/TIMER calibration inside `yip::peripheral::init()`. Initialization
waits for HFXO tuning, settles for 50 ms, and captures two GRTC compare events
500 ms apart through DPPI/PPIB. It waits synchronously; no separate async
calibration call is needed. A failed calibration stops startup in release
builds as well. RTT prints `GRTC ratio grtc_us ... timer_ticks ... delta_us ...
ppm ...` after measuring. Positive ppm means TIMER ticks faster than GRTC.

Each valid connected packet replaces the sync anchor with the programmed GRTC
compare time plus its TIMER capture (after subtracting the radio address delay),
converted using the measured ratio. There is no packet-derived drift predictor
or heartbeat-only update condition. Timestamps use `U52F12`: all 52 GRTC integer
bits are retained, with 12 fractional bits for conversion. The forward and reverse
Q1.31 coefficients are computed once; runtime conversion uses multiplication and
shifts for both received captures and slot intervals. The timestamp fraction is
preserved until programming the whole-microsecond GRTC compare. Receive
scheduling uses the shared 30 us base margin plus 70 ppm elapsed
clock budget, and opens the receive window early for the predicted packet.

Firmware build/link checks do not verify physical radio or ACK timing.

## RX-on time measurement

`--features rx-time-measure` starts without a button and logs hardware-measured
receiver time every 100 ms. TIMER20 runs from RADIO RXREADY to DISABLED and
TIMER21 counts RX windows; the RADIO-domain events reach them through PPIB11/21
channels 1-2 (DPPIC10 channel 11, DPPIC20 channels 1-2). DISABLED is taken from
YIP's connected-mode DPPI channel 4, so readings are valid while connected.
Flash with `--disable-double-buffering --verify`.
