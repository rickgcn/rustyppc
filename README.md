# RustyPPC

PowerPC Macintosh emulator and multi-VM manager written in Rust.

Currently emulates the **Power Macintosh G3 (Beige) Rev B/C** (`apple.gossamer-rev-bc`) and boots Open Firmware 2.4, Classic Mac OS (8.5–9.2), and Mac OS X (10.2).

## Emulated Hardware (`apple.gossamer-rev-bc`)

- **CPU**: MPC750 (G3) at 233 / 266 / 300 / 333 MHz, Cranelift JIT and reference interpreter
- **Memory & Bus**: MPC106 Grackle bridge, 32–768 MiB SDRAM across 3 DIMM slots with SPD EEPROMs
- **I/O Controller**: Heathrow Mac I/O ASIC (64-line IRQ controller, 16-channel DBDMA, 8 KiB NVRAM)
- **Video**: Onboard ATI 3D RAGE PRO (2 / 4 / 6 MiB VRAM, 2D acceleration, DDC/EDID 1.3 and Apple Monitor Sense)
- **Audio**: DAVBus + removable Whisper Audio I/O personality card (Screamer codec, TDA7433 I2C mixer, PERCH EEPROM)
- **Storage**: Dual IDE/ATA/ATAPI channels, MESH 8-bit SCSI-2 (ID 0–6), SWIM3 1.44 MB floppy drive
- **Network**: BMAC 10Base-T Ethernet with built-in L2 virtual switch, user-space NAT (DHCP/DNS/TCP/UDP/ICMP), and `.pcap` capture
- **Input & RTC**: VIA1 + Cuda (ADB keyboard/mouse, 256 B PRAM, host UTC/local RTC sync, 1 Hz timer)
- **Debugging**: GDB Remote Serial Protocol server, snapshots (`RPS1`), and per-subsystem trace channel

## Platform Support

| Host OS | Desktop UI (`rustyppc`) | Headless CLI (`rustyppc-cli`) | Cranelift JIT |
| :--- | :--- | :--- | :--- |
| **Windows (`x86_64`)** | Supported (Win32 + Direct2D) | Supported | Supported |
| **Linux (`x86_64` / `aarch64`)** | Not yet implemented | Supported (untested) | Supported (untested) |
| **macOS (`x86_64` / `aarch64`)** | Not yet implemented | Supported (untested) | `x86_64` untested; Apple Silicon W^X (`MAP_JIT`) not yet handled (use `--cpu-engine interpreter`) |

## Building

Requires the Rust toolchain specified in `rust-toolchain.toml` (Rust 1.98.0+).

```sh
# Desktop application (Windows)
cargo build --release -p rustyppc-ui

# Headless CLI
cargo build --release -p rustyppc-cli
```

A user-supplied 4 MiB Old World system ROM image is required to boot; no ROM or OS images are included in this repository.

## Usage

Launch the desktop UI:

```sh
cargo run --release -p rustyppc-ui
```

Or run headlessly via `rustyppc-cli`:

```sh
# List registered boards
rustyppc-cli list-machines

# Create a 4 GiB sparse raw disk image
rustyppc-cli create-disk --path disk.img --size-mib 4096

# Boot with ATA disk, CD-ROM, NAT networking, and local RTC
rustyppc-cli run \
  --rom path/to/rom.bin \
  --ram 256 \
  --hda disk.img \
  --cdrom install.iso \
  --net nat \
  --rtc local
```

Run `rustyppc-cli run --help` for all options (`--cpu-mhz`, `--cpu-engine`, `--scsi-disk`, `--floppy`, `--vram`, `--monitor`, `--gdb`, etc.).

## License

BSD-3-Clause. See [LICENSE](LICENSE).
