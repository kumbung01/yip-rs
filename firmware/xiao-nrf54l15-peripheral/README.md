# XIAO nRF54L15 peripheral

Seeed XIAO nRF54L15, application core, Secure mode, without a bootloader. It is
flashed over SWD through the board's own CMSIS-DAP probe; the UF2/serial
bootloader is not involved.

`yip`'s `nrf54l15` feature selects the same backend as `nrf54lm20`
([backend notes](../../src/hardware/nrf54/README.md)). The hardware resources
match [nrf54-peripheral](../nrf54-peripheral/README.md).

- Starts `yip::peripheral::start()` at boot as peripheral ID 0.
- While connected, sends 200-byte messages 1, 2, 3, 4 at three-second intervals.
- The USR button (P0.00) sends an extra message; the LED (P2.00) is on while connected.
- `CONFIG` in `src/main.rs` must match the central's `yip::Config`.

Board specifics handled in `main()`:

- The antenna switch is unpowered at reset: P2.03 is driven high to power it
  and P2.05 low to select the onboard ceramic antenna, as the Zephyr board
  definition does.
- GRTC keeps its state across a soft reset. Compare interrupts left enabled by
  earlier firmware (the factory image uses CC0) are cleared before
  `embassy_nrf::init`, because the Embassy time driver only services its own
  channel and would otherwise loop in the GRTC interrupt.
- Both crystals are used. embassy-nrf does not program the nRF54L internal
  load capacitors, so they keep their reset values; the Zephyr board
  definition asks for 16 pF on each.

## Build and flash

Cargo appends runner arrays from parent directories, so the repository runner
(nRF54LM20 DK) cannot be replaced from this directory. Build with Cargo and
flash with probe-rs directly, from this directory:

```powershell
cargo build --release
```

```powershell
probe-rs run --chip nRF54L15 --probe 2886:0066 --disable-double-buffering --verify --no-location target/thumbv8m.main-none-eabihf/release/yip-xiao-nrf54l15-peripheral
```

`memory.x` gives the application core 1428 KiB of RRAM and 188 KiB of SRAM,
leaving the rest to the FLPR core as Zephyr does.

Tested against [nrf54-central](../nrf54-central/README.md) on an nRF54LM20 DK
at 2 Mbit and at 4 Mbit (`set_bitrate(yip::RadioBitrate::Mbit4)` on both ends).
