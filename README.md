# Pico Jumbo Lights

Embassy-based firmware for Raspberry Pi Pico 2 (RP2350A).

## Hardware

- Board: Raspberry Pi Pico 2 (RP2350A revision)
- Flash: 4MB
- RAM: 512KB

## Building

```bash
cargo build --release
```

## Running

To flash and run the firmware on the device:

```bash
cargo run --release
```

This requires `probe-rs` to be installed:

```bash
cargo install probe-rs-tools --locked
```

## Development

The project uses:
- Embassy async runtime for embedded Rust
- defmt for efficient logging
- probe-rs for flashing and debugging
