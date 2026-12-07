# Reader

> **This is a personal fork of [CrossPoint Reader](https://github.com/crosspoint-reader/crosspoint-reader).**
> It follows upstream `develop` closely and adds a few changes I use on my own devices.
> It is not an official CrossPoint release. For official firmware and support, use the upstream project.

## What's different in this fork

- **Sync On Sleep uploads on every sleep.** Each EPUB whose position changed waits in a queue on the SD card. Every sleep with books waiting joins a saved Wi-Fi network and uploads them, replacing the position on the server. Without Wi-Fi, the books wait for a later sleep. See [Syncing While Reading](./USER_GUIDE.md#syncing-while-reading) in the user guide.
- **TRMNL cover polling (X4, prototype).** When `/.crosspoint/trmnl.json` is enabled, the X4 wakes on a timer while asleep, polls a TRMNL-compatible server (`/api/setup`, `/api/display`, optional `/api/log`) over HTTP or HTTPS, fetches and refreshes the 1-bit BMP cover only when `filename` changes, and goes back to sleep. See [TRMNL X4 prototype](./docs/trmnl-x4-prototype.md).

Everything else is upstream CrossPoint. For features and supported devices, see the [upstream README](https://github.com/crosspoint-reader/crosspoint-reader#readme).

## Installation

This fork has no releases. Build the firmware yourself (see below), then flash `firmware.bin` with one of these:

- The [CrossPoint web installer](https://crosspointreader.com/#flash-tools): select your device and choose "Custom .bin".
- `pio run -e <env> --target upload` with the device connected over USB-C.

To go back to official firmware, flash an official release with the same web installer.

## Documentation

- [User Guide](./USER_GUIDE.md)
- [Web server usage](./docs/webserver.md)
- [SD card fonts](./docs/sd-card-fonts.md)
- [Plugins](./docs/sd-plugins.md)
- [Contributing docs](./docs/contributing/README.md)

## Development quick start

You need [pioarduino PlatformIO Core](https://github.com/pioarduino/platformio-core), Python 3.8+, and `clang-format` 21.

```bash
git clone --recursive https://github.com/canyonhhh/reader
cd reader
pio run --target upload
```

Nix/NixOS users can enter the development shell with `nix develop -f nix` or `nix-shell nix`.
