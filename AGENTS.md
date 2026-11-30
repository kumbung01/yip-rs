# Design Decisions

- Read `DESIGN-DECISIONS.md` before reviewing the protocol. Do not report the decisions listed there as defects.

# nRF54 Flashing

- When flashing nRF54 devices in this workspace with probe-rs, always include `--disable-double-buffering` in `run` and `download` commands and Cargo runners. This is a user requirement regardless of probe-rs version; do not re-enable double buffering based on earlier successful verification runs.
- Preserve `--verify` in flashing commands. `attach` does not flash and does not need the double-buffering option.
