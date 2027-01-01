# YIP

A 2.4 GHz TDMA link layer with per-slot frequency hopping for nRF52840 and nRF54L. It is written in `no_std` Rust and runs on [Embassy](https://github.com/embassy-rs/embassy).

## Background

YIP was built for the link between the two halves of a split keyboard and its dongle. When both halves transmitted at the same time their packets collided, and a Bluetooth LE connection was too slow for this link: its connection interval cannot go below 7.5 ms without the shorter intervals added in Bluetooth Core 6.2. In YIP a central divides time into slots and polls the peripherals in turn, so transmissions cannot collide, and with two links each peripheral is polled every 1 ms. Both ends then know the slot number, which made per-slot frequency hopping a natural addition. Each peripheral follows the central's slot clock.

The first implementation of this protocol was written in C on Zephyr ([`v3.1-branch-tdma-fhss` in my sdk-nrf fork](https://github.com/kumbung01/sdk-nrf/tree/v3.1-branch-tdma-fhss/subsys/esb)). This repository is the Rust rewrite.

## How it works

```text
slot      |<---- 500 us ---->|<---- 500 us ---->|<---- 500 us ---->|
channel   |      ch A        |      ch B        |      ch C        |
central   | TX->P0  RX       | TX->P1  RX       | TX->P0  RX       |
P0        | RX      TX reply |      (idle)      | RX      TX reply |
P1        |      (idle)      | RX      TX reply |      (idle)      |
```

- **Roles**: one central serves up to seven peripherals. It polls one link per slot, in turn, and the peripheral replies within the same slot.
- **Slots**: the default is 500 us at 2 Mbit. With two links, each peripheral is polled every 1 ms. The slot can be configured down to 350 us at 2 Mbit and 250 us at 4 Mbit (nRF54 only).
- **Frequency hopping**: every slot uses one of 39 channels (2401 to 2477 MHz, 2 MHz apart), chosen by hashing the slot number. Both ends know the slot number, so they compute the same channel.
- **Synchronization**: the central sends a Sync packet (slot number, slot length, link count, epoch) to links that are not connected. A peripheral scans channel by channel until it receives a Sync, then aligns its slot clock. After that, every valid packet refreshes its time anchor.
- **Receive window**: a peripheral widens its receive window by a clock error budget (50 ppm + 20 ppm by default) and a 30 us base margin. With no data to send, it exchanges a heartbeat every 500 ms and does not open a receive window in between.
- **Retransmission**: each direction has a one-bit SN and NESN, plus an MD bit, modeled on the BLE link layer. An unacknowledged packet is sent again with the same SN, and the receiver drops duplicates.
- **Fragmentation**: a message is split into 18-byte fragments and sent over several slots.
- **Link loss**: a link is dropped and resynchronized when no valid packet arrives for 1 s on the central or 500 ms on a peripheral. A peripheral recognizes a link reset by the central from the epoch in Sync.

### Timing is left to hardware

Radio turnarounds and receive timeouts are performed by hardware event routing, not by interrupt handlers. A late handler does not move the transmit time.

| | nRF52840 | nRF54L (LM20, L15) |
| --- | --- | --- |
| Event routing | PPI, EGU | DPPI, PPIB, EGU |
| Slot clock | RTC (32.768 kHz) | GRTC |
| Fine timing | TIMER (1 MHz) | TIMER (1 MHz) |
| Timestamp | fixed-point `U32F32` (RTC ticks) | fixed-point `U52F12` (us) |

At startup a peripheral measures the ratio between the low-frequency clock and TIMER and uses it as the conversion coefficient. nRF52 measures for 125 ms with TIMER at 16 MHz, then returns it to 1 MHz; nRF54 measures for 500 ms at 1 MHz. Time conversion at runtime uses multiplication and shifts only, with no division.

### Packet header

| Byte | Fields |
| --- | --- |
| 0 | length (6 bits) |
| 1 | SN (1), NESN (1), type (2: Start / Continue / Control), MD (1) |

The address is a 2 to 4 byte base plus a 1 byte prefix. The CRC is 2 bytes.

## Measurements

| Item | Result | Conditions | Record |
| --- | --- | --- | --- |
| Packet timestamp synchronization error | -4 to +1 us, mean -0.58 us | one pair of nRF52840 DKs, room temperature, 704 samples over 79.5 s | measurement log, not kept in this repository |
| Central slot-end handling time (timeout event to handler exit) | 35.5 us -> 18.0 us | nRF54LM20 DK at 128 MHz. 17.4 us with a CPU that never sleeps | [nRF54 backend notes](src/hardware/nrf54/README.md) |
| Shortest slot without skipped slots | 250 us -> 210 us | 4 Mbit, two links. One skip in 140,000 slots at 210 and 220 us, 4.6% skipped at 200 us | same document |
| TX + RX chain round-trip delay | 6 to 7 us at 4 Mbit (mean 6.95 us, 380 exchanges) | nRF54LM20 central, nRF54L15 peripheral | [`src/params.rs`](src/params.rs) |

The slot-end handling time was reduced by keeping RRAM in Standby and raising `GRTC.TIMEOUT` to one slot. RRAM takes about 16 us to power up again after it sleeps, and reading the GRTC counter after it sleeps waits about 10 us.

### Limitations and what has not been checked

- The synchronization error was measured on one pair at room temperature. There was no temperature sweep and no forced packet-loss test.
- RRAM Standby and the raised `GRTC.TIMEOUT` increase idle current. The increase has not been measured.
- There is no encryption or authentication.
- Hopping uses a fixed set of 39 channels in pseudo-random order. Channels with heavy interference are not avoided.
- `Config` rejects slots shorter than 250 us at 4 Mbit. The 210 us figure is experimental.

## Usage

A central with two links on nRF52840. A complete program is in [`examples/test.rs`](examples/test.rs).

```rust
let sessions = yip::init_central::<2, _>(
    p.RADIO, p.TIMER0,
    ppi_channels![p.PPI_CH0, /* ... */ p.PPI_CH6],
    yip::CentralFixedPpi::new(p.PPI_CH20, p.PPI_CH27),
    ppi_groups![p.PPI_GROUP0, p.PPI_GROUP1, p.PPI_GROUP2],
    (p.EGU2_CH0, p.EGU2_CH1, p.EGU2_CH2), Irqs, seed,
    yip::Config::default(),
);
yip::central::start();

// One session per link.
let (rx, mut tx) = session.split();
match rx.read().await {
    YipEvent::Connected | YipEvent::Disconnected => {}
    YipEvent::Packet(packet) => { /* received data */ }
}
let _ = tx.try_write(&data);
```

A peripheral is set up with `yip::init_peripheral`. On nRF52840 the roles use pre-programmed PPI channels, so the central needs TIMER0 and the peripheral needs TIMER0 and RTC0. On nRF54L both functions take DPPI channels, a PPIB pair and a GRTC channel instead of PPI channels. The full argument lists are in `src/hardware/nrf52/device.rs` and `src/hardware/nrf54/device.rs`.

Slot length, bitrate and addresses are set through `Config` and must match on both ends.

```rust
const CONFIG: yip::Config = yip::Config::new().set_slot_us(350).set_addr_base_len(3);
```

[rmk-yip](https://github.com/kumbung01/rmk-yip) is an example that connects YIP to the [RMK](https://github.com/rmk-rs/rmk) keyboard firmware.

## Repository layout

| Path | Contents |
| --- | --- |
| `src/central.rs`, `src/peripheral.rs` | State machine for each role |
| `src/hardware/api` | Chip-neutral driver interfaces (radio, clock, ppi, egu, power) |
| `src/hardware/nrf52`, `src/hardware/nrf54` | Chip backends |
| `src/pdu.rs`, `src/payload.rs`, `src/packet.rs` | Header, payload encoding, packet pool |
| `src/params.rs`, `src/config.rs` | Link configuration and the values derived from it |
| `src/hop.rs` | Channel selection |
| `yip-macros` | `Payload` derive macro and the host tests |
| `examples/test.rs` | nRF52840 central with two links |

Board firmware is not kept in this repository.

## Build and run

You need the Rust targets `thumbv7em-none-eabihf` (nRF52840) and `thumbv8m.main-none-eabihf` (nRF54L), and [probe-rs](https://probe.rs).

The library, the example and the host tests build as cloned. Two things to know:

- **Embassy revision**: `[patch.crates-io]` in the root `Cargo.toml` pins Embassy to the upstream commit that merged the nRF timer frequency fix ([embassy-rs/embassy#7352](https://github.com/embassy-rs/embassy/pull/7352)). `yip` uses `timer::Frequency::as_hz` from that fix, and no crates.io release includes it yet. An application that depends on `yip` needs the same patch in its own `Cargo.toml`, because Cargo reads `[patch]` only from the workspace root.
- **Probe**: the `--probe` values in `.cargo/config.toml` belong to my boards. Remove them or set the `PROBE_RS_PROBE` environment variable before `cargo run`.

The example is an nRF52840 central. `cargo run` flashes it through probe-rs.

```powershell
cargo run --example test --features defmt --release
```

The host tests are in `yip-macros`. They connect a mock radio to the real central and peripheral handlers and cover heartbeat exchange, packet loss and retransmission of fragmented data. They do not verify radio quality.

```powershell
cargo test --manifest-path yip-macros/Cargo.toml --target x86_64-pc-windows-msvc
```

## Documentation

- [`PROTOCOL.md`](PROTOCOL.md): rules for SN/NESN, empty packets, heartbeat, Sync and epoch (in Korean)
- [`DESIGN-DECISIONS.md`](DESIGN-DECISIONS.md): intended design decisions and the reasons for them (in Korean)
- [`src/hardware/nrf54/README.md`](src/hardware/nrf54/README.md): DPPI routes, errata handling and latency measurements of the nRF54 backend

## How this was developed

I designed the protocol and wrote the central and peripheral state machines and the PPI and DPPI event routes myself. I used AI coding tools for refactoring, diagnostic code for measurements, host tests and documentation, and checked the results by measuring on development boards.
