# nRF52 peripheral

nRF52840 standalone SWD firmware, with FLASH at 0x0 and no bootloader.

- RADIO, TIMER2, RTC2, EGU2/SWI2, PPI channels 0..11 and group 0.
- Embassy timers use RTC1; Yip uses RTC2.
- DK buttons: P0.11, P0.12, P0.24, P0.25, active-low with pull-ups.
- External HF/LF crystals; defmt RTT logs.

The first button starts the peripheral. Presses while scanning or connected
extend the inactivity deadline by ten seconds. The most recent scanning-time
button is sent after connection; connected presses send 200-byte messages.
Ten seconds without a press stops the radio role and waits for another button.

`PERIPHERAL_ID` defaults to 0; use 1 for the second peripheral on a two-link
central. `IDLE_TIMEOUT` controls the ten-second deadline.

From the repository root:

```powershell
cargo build --manifest-path firmware/nrf52-peripheral/Cargo.toml --release --target thumbv7em-none-eabihf
```

Or run `cargo run --release` from this directory with the correct nRF52840 SWD
probe runner. This standalone layout is not a UF2 bootloader application.
Build/link validation does not verify radio behavior on a board.

## Packet timestamp synchronization (nRF52)

Both runtime and calibration use the 1 MHz TIMER. At startup, two PPI captures
measure 16,384 RTC ticks (500 ms at nominal 32.768 kHz); the expected difference
is 500,000 TIMER ticks. `yip::peripheral::init()` performs the complete measurement
synchronously before registering the radio interrupt and returns with the ratio
applied. It blocks for about 500 ms plus setup time; callers need no separate
calibration calls or asynchronous delay.

The measured ratio produces a Q0.32 conversion coefficient stored as `u32`.
Timestamps use RTC Q32.32 (`fixed::types::U32F32`); runtime conversion multiplies
the TIMER count by the coefficient and constructs the duration with `from_bits`.
Adding an interval preserves the fractional part,
and timestamps wrap with the RTC's 24-bit counter. One TIMER count over this
calibration interval is 2 ppm; the capture resolution is 1 us.

Every valid connected packet (including retries and empty packets) refreshes
the time anchor. There is no drift predictor on nRF52. Each refreshed anchor
starts a new heartbeat period. Receive windows retain a
conservative 70 ppm relative-error budget plus 30 us base margin, even after
calibration. `config.rs` specifies 50 ppm for the peripheral LFCLK and 20 ppm
for the central scheduling clock. Adjust these assumptions for the board's
total temperature, load and aging tolerance. With a 1 ms connection loop,
the per-side margin at 500 ms is 66 us.

For an unattended DK test, build with `cargo build --release --features radio-smoke-test`.
This starts peripheral ID 0 automatically and triggers thirty 200-byte sends
at two-second intervals, then remains connected. While scanning, only the latest
pending send is retained; an initial send is also pending at startup. Default
builds retain button-triggered behavior. The RTC timestamp representation above is specific to nRF52.

## RX-on time measurement

`--features rx-time-measure` logs hardware-measured receiver time every 100 ms:
TIMER3 runs from RADIO RXREADY to DISABLED and TIMER4 counts RX windows, both
through PPI channels 18-19. YIP does not own these resources. Each line reports
`windows`, total `rx_on_us` and `avg_us`; ramp-up before RXREADY is excluded.
