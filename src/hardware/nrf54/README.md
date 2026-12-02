# nRF54 peripheral hardware

The peripheral API follows the nRF52 scan / receive / ACK state machine.
GRTC supplies absolute microsecond timestamps; TIMER10 captures RXADDRESS
relative to the scheduled start and supplies receive timeouts. This replaces
the nRF52 RTC tick plus fractional TIMER CC0 start. Timestamps use `U52F12`,
preserving the complete GRTC range and the fractional TIMER conversion. Every
valid connected packet updates its anchor from the current GRTC compare edge
plus the ratio-corrected capture, after subtracting the radio address delay.
There is no drift accumulator or heartbeat-only update condition.

Both calibration and runtime use the 1 MHz TIMER. `peripheral::init()` waits for
HFXO to be tuned, allows 50 ms to settle, then synchronously captures a 500 ms
GRTC interval before installing the radio routes. It reuses the owned GRTC CC
and DPPI/PPIB route for two TIMER captures at fixed absolute compare times.
The CPU polls TIMER only while waiting; sleep is not required. Calibration
does not change Embassy's global GRTC mode, ACTIVE requests, or time-driver CC.
Missing captures, late compares, HFXO errors, and implausible ratios fail startup.
Logging builds print the measured TIMER ticks, delta in us, and relative ppm.

The measured ratio produces both Q1.31 conversion coefficients. Runtime
conversions use multiplication and shifts. Fractional timestamps and the ratio
conversion of slot intervals are retained; only the final hardware compare is
reduced to whole GRTC microseconds. The next receive window uses the configured
base margin and relative clock ppm budget. Preparation and slot calculations
are integrated into `clock.rs`.

## RADIO power and clock errata

The peripheral requests CONSTLAT before arming scan or connected RX and keeps
it through the ACK exchange (nRF54LM20 erratum 20). It releases CONSTLAT when
returning to the heartbeat wait or stopping the link. RRAM standby does not
replace this requirement. HFXO start/stop also brackets PLLSTART/PLLSTOP as
required by erratum 39, including startup calibration.

For hardware comparisons, use a pin reset. Erratum 63 permits incomplete soft
resets during MCU power transitions, so repeated debugger resets alone do not
establish the same initial state.

References: [RADIO erratum 20][err20], [HFXO erratum 39][err39],
[reset erratum 63][err63]. These links describe LM20B revision 1; the same
workarounds are documented for LM20A and engineering B.

## Instruction cache lifecycle

The nRF54 peripheral enables ICACHE at the beginning of `start()` and disables
it after cleanup in `stop()`, with synchronization barriers, through the
`PowerDriver` hooks in `power.rs`. Firmware `main()` does not configure it
separately. This is independent of defmt and the RRAM power policy below.
Resync leaves the cache enabled while the role runs.
The cache is a CPU-wide resource; this lifecycle applies globally.

## RRAM latency

The nRF54 backend always reduces the
peripheral's connected RX interrupt wake-up latency. Before
arming RX, it sets `RRAMC.POWER.LOWPOWERCONFIG.MODE` to Standby and triggers
RRAM wake-up. RX completion (including failures) and peripheral stop set the
mode back to PowerOff. This behavior does not depend on `defmt`.

Standby increases idle power while an RX window is scheduled. This changes
global RRAMC settings, so applications sharing RRAMC must coordinate this policy.

ICACHE, RRAM and the CONSTLAT release on stop live in `power.rs`
(`Nrf54Power`), behind the chip-neutral `PowerDriver` hooks that the role calls:
`start_peripheral`, `stop_peripheral`, `prepare_rx` and `finish_rx`. nRF52
implements them as no-ops, so `peripheral.rs` has no chip-specific code.

## Resources

- RADIO, TIMER10 and EGU10 in the RADIO DPPI domain (DPPIC10).
- One owned GRTC CC0..10 in the PERI domain; Embassy retains CC11.
- Eleven RADIO DPPI channels, one PERI channel and one PPIB21 -> PPIB11 bridge pair.
- Four RADIO groups: RX, RX error, RX completion and ACK start.

`DeviceContext::new` takes eleven RADIO channel tokens and four group tokens.
Central uses channels 0..4 and groups 0..2, with the remaining owned channels disabled.
Stopping disarms only the owned GRTC compare, never the shared counter or CC11.

## Fixed connected RX / ACK routes

The role explicitly calls `configure_rx()` once after successful sync. Subsequent prepare/RX/ACK
transitions disable owned channels, wait for register writes to complete, and
arm a new channel mask. They do not rewrite publishers, subscribers, shorts or
group membership. There is no cached layout or initialization check. Stop disarms
the routes; `configure_sync()` installs scan routes on restart/resync, and the
next successful sync explicitly installs connected routes again.
Channel numbers below are array positions, not hardware channel IDs.

| Channel | Publishers | Subscribers |
| --- | --- | --- |
| 0 | GRTC through PPIB | EGU HbWait::Wake, Rx::Rxen |
| 1 | RXADDRESS | TIMER capture 2, TIMER STOP |
| 2 | TIMER compare 1, CRCERROR | error group DIS, EGU Rx::Failure |
| 3 | CRCOK, EGU Rx::Failure | RADIO DISABLE, EGU Rx::Done, completion group DIS |
| 4 | DISABLED | EGU Rx::Disabled, TxAck::Disabled |
| 5 | EGU Rx::Disabled | TXEN, RX group DIS |
| 6 | EGU TxAck::Disabled | EGU TxAck::Done |
| 7 | EGU Rx::Done, TxAck::Done | EGU TimeslotEnd |
| 8 | TXREADY, EGU TxAck::Start | RADIO START, ACK-start group DIS |
| 9 | EGU HbWait::Wake | EGU Start |
| 10 | EGU Rx::Rxen | RXEN, TIMER START, all three RX group EN tasks |

EGU numbers are part of the shared `Trigger` API. IRQ indices remain 0
(TimeslotEnd) and 1 (Start). Internal relays descend from 15:
Rx::{Rxen,Failure,Done,Disabled}=15..12, HbWait::Wake=11,
TxAck::{Disabled,Done,Start}=10..8. Relay interrupts are never enabled.
Sync and connected RX reuse Rx::Rxen with different bindings installed at
explicit mode transitions.
EGU flags do not replay events when an output channel is enabled.

| State | Initially enabled RADIO channels |
| --- | --- |
| Preparation wakeup | 0, 9 |
| Scheduled RX | 0, 4, 7, 10 |
| ACK completion armed | 4, 6, 7 |
| ACK ready to start | 4, 6, 7, 8 |

Actual RX start enables the RX/error groups (1,2,5) and completion group (2,3).
Failure disables automatic TXEN before forwarding completion. CRCOK or forwarded
failure disables both completion sources. Successful RX DISABLED ramps TX up
and disarms the RX group. ACK completion routing is armed before channel 8;
a DSB makes ACK data/PACKETPTR writes visible before START. Channel 8 disables
itself after the first request. If TXREADY already happened, software triggers
TxAck::Start through that same one-shot route; there is no busy waiting.
Connected RX uses RXREADY_START, with READY_START off.

Scan/sync uses a separate graph, with GRTC -> EGU Rx::Rxen -> RXEN/TIMER START
and completion on DISABLED. Peripheral TIMER CC1 compare uses STOP/CLEAR
shorts instead of completion-channel STOP/CLEAR subscriptions.

Connected RX ends at an address deadline, not a full-packet deadline: CC1 is
the latest RXADDRESS of a packet sent on time (address delay, base margin and
both clock budgets). A matched RXADDRESS stops TIMER through channel 1, so CC1
cannot fire mid-packet, and the radio always finishes the packet with CRCOK or
CRCERROR. A missed window therefore closes one packet airtime earlier. The next
RX setup explicitly stops and clears the timer. CC2 ADDRESS capture remains
available for sync processing. `timing-diagnostics` keeps TIMER running for its
completion-latency captures and so keeps the full-packet deadline.
Central RX also ends at an address deadline (CC0). RXADDRESS fires during the
central's own TX too, so RXREADY (channel 3) first arms channel 4 through group
2; its RXADDRESS then stops TIMER10 and disarms itself. CRCOK, CRCERROR and the
deadline share completion channel 2. A task subscribes to one channel only, so
TIMER STOP lives on channel 4 and CLEAR on the slot-start channel 0; completion
leaves the timer running until the next slot clears it. Replies start on the
peripheral's hardware TXREADY. At 2 Mbit the central sees the reply's ADDRESS
79 us after its own TX end with no jitter, 11 us before the deadline: 40 us
ramp-up, 28 us preamble and address, 11 us chain delay. Scan and central retain READY_START. Switching
between sync and connected mode rewires endpoints with all owned channels off.
The added EGU hops change hardware propagation delay; board verification is
required for synchronization timing, especially sync acquisition and automatic TXEN.

## Validation

Optional `timing-diagnostics` records peripheral ISR cycle counts in RAM at
`YIP_TIMING`: count/min/max/last for Idle, Syncing, HbWait, Rx, TxAck, ACK
arming total, RX event handling, RX parsing, TX building, and TX arming.
Convert cycles using the actual CPU clock. These measurements exclude
sleep-to-IRQ-entry latency and include enabled logging inside each handler.
The feature does not enable per-packet logs.

On nRF54, `YIP_IRQ_LATENCY` records count/min/max/last in microseconds for
scheduled GRTC prewake to handler observation, and RX completion to handler
observation. The latter captures TIMER10 CC0 on the existing completion DPPI
channel and CC3 at handler entry. Only CRC-success samples whose timer was not
cleared by CC1 are recorded. Both include the vector prologue, IRQ mutex entry,
and timestamp read overhead; they are not first-instruction latency measurements.
`link-diagnostics`, `rx-slot-diagnostics`, and `ack-diagnostics` control the
corresponding YIP log detail. Instrumented and uninstrumented board runs are
both needed because logging can change timing.

From the repository root:

```powershell
cargo test --manifest-path yip-macros/Cargo.toml --test grtc_ratio --target x86_64-pc-windows-msvc
cargo build --manifest-path firmware/central/Cargo.toml --example nrf54_peripheral --release --target thumbv8m.main-none-eabihf
```

The tests cover conversion error across all accepted calibration values,
microsecond conversion in both directions, capture anchoring without adding
the old phase twice, and timestamps beyond 32 bits up to the GRTC limit.
The example links a complete peripheral, including EGU10 interrupt handling.

Board verification is still required: scan acquisition against an nRF52 central,
multi-fragment RX / ACK, per-packet synchronization, CRC-error and timeout paths, and
stop/restart while Embassy timers continue to operate. The 100 us scheduling
headroom and RADIO/PPIB propagation delays must be checked on the actual board.

References: [Nordic DPPI / domain routing][dppi], [nRF54LM20 TIMER registers][timer],
and the local Embassy `time_driver.rs` for the CCL-then-CCH compare sequence.

[dppi]: https://academy.nordicsemi.com/courses/nrf54l-series-express-course/lessons/lesson-2-power-domains-event-system-and-gpio/topic/event-system-and-dppi/
[timer]: https://docs.nordicsemi.com/r/bundle/ps_nrf54lm20a/page/timer.html-topic
[err20]: https://docs.nordicsemi.com/r/bundle/errata_nrf54lm20b_rev1/page/err/nrf54lm20b/rev1/latest/anomaly_20b_20.html
[err39]: https://docs.nordicsemi.com/r/bundle/errata_nrf54lm20b_rev1/page/err/nrf54lm20b/rev1/latest/anomaly_20b_39.html
[err63]: https://docs.nordicsemi.com/r/bundle/errata_nrf54lm20b_rev1/page/err/nrf54lm20b/rev1/latest/anomaly_20b_63.html

## Central interrupt latency

The central sleeps between the two interrupts of every slot, and two wake-up
costs used to add 17 us to each slot-end handler (measured on an nRF54LM20 DK at
128 MHz: 35.5 us from timeout event to handler exit, against 17.4 us with a
CPU that never sleeps). `start()` removes both and `stop()` restores them:

- RRAM is put in `Standby`. From the reset-default mode it takes about 16 us
  to power up before the first handler instruction can be fetched.
- `GRTC.TIMEOUT` is raised to one slot (in LFCLK cycles, plus guard). The
  Embassy time driver lets SYSCOUNTER sleep five LFCLK cycles after the CPU
  does, and reading the time in the handler then waits about 10 us for it.
  `TIMEOUT` is global to GRTC; it is only ever raised, never lowered.

Together they give 18.0 us with the CPU still sleeping. Both raise idle
current; that has not been measured. Constant latency made no difference, and a
hardware `RRAMC.WAKEUP` ahead of the timeout gave nothing beyond `Standby`.

At 4 Mbit with two links this moved the shortest slot without skipped slots
from 250 us to 210 us (one skip in 140,000 slots at 210 and 220 us, 4.6% at
200 us, no connection at 180 us). `Config` still rejects slots below 250 us
at 4 Mbit.

## nRF54L15

The `nrf54l15` feature uses this backend unchanged except for two `cfg` branches:

- GRTC has no `CCEN.PASTCC` status on nRF54L15, so ratio calibration checks
  the arming time against the counter instead of reading the bit.
- `RRAMC.POWER.LOWPOWERCONFIG.MODE` is encoded differently: the reset default
  restored outside connected RX is `PowerDown` (0) on nRF54L15 and `PowerOff`
  (0) on nRF54LM20. nRF54L15's own `PowerOff` (3) and `Nap` (2) are not used.

RADIO, TIMER, DPPIC, PPIB and EGU register definitions are identical, and
errata 20 and 39 apply to both chips.
