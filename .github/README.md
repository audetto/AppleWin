# AppleWin on Linux

Linux port of [AppleWin](https://github.com/AppleWin/AppleWin), sharing 100% of the core emulator and video generation while reimplementing audio, UI, scheduling, and host peripherals.

**Primary goal:** stay source-compatible with upstream AppleWin so `git merge` stays trivial. Shared files are modified only as a last resort.

## Install

[![Get it from the Snap Store](https://snapcraft.io/static/images/badges/en/snap-store-black.svg)](https://snapcraft.io/slot6)

The recommended SDL3 + Dear ImGui frontend (`sa2`) is available on the Snap Store as [`slot6`](https://snapcraft.io/slot6):

```bash
sudo snap install slot6
```

Optional interfaces for gamepads/joysticks and external drives:

```bash
sudo snap connect slot6:joystick
sudo snap connect slot6:removable-media
```

Run with `slot6`.

## Frontends

| Frontend | Backend | Notes |
| :--- | :--- | :--- |
| **`sa2`** *(recommended)* | SDL3 + Dear ImGui | Settings UI, 6502 debugger, drag-and-drop disks/states/WAV tapes, gamepad support. See [sa2 README](/source/frontends/sdl/README.md). |
| **`ra2`** (`applewin_libretro`) | [libretro](https://www.libretro.com) | Core for RetroArch and compatible frontends. See [ra2 README](/source/frontends/libretro/README.md). |
| **`qapple`** | Qt6 | Desktop UI (no joystick support; Open/Solid Apple mapped to `AltGr`/`Menu`; supports `.yaml` state drag-and-drop). |
| **`applen`** | ncurses | Terminal frontend with ASCII art hi-res mode and `evdev` joystick (`--device-name /dev/input/by-id/...`). |

<details>
<summary><code>applen</code> keyboard shortcuts</summary>

* `F2` / `Shift-F2`: reset / ctrl-reset
* `F3` / `Shift-F3` (or `F4`): pause / exit
* `F5`: swap disks
* `F11` / `F12`: load / save snapshot
* `Shift` + arrow keys: resize ASCII hi-res graphics

</details>

## Features & Limitations

* Almost everything from AppleWin works, including the debugger (in `sa2` ImGui) and **Appletini ONE** (SmartPort storage, RamWorks banked memory, extended video, and CPU acceleration).
* **Cassette tape:** drop a `.wav` file onto `sa2` (tested with [asciiexpress](https://asciiexpress.net/) formats).
* **[Network](/source/Tfe/README.md):** supported via [libslirp](https://gitlab.freedesktop.org/slirp/libslirp) without elevated privileges. If `libslirp` is unavailable, it falls back to `libpcap`, which requires `sudo setcap cap_net_raw=ep ./sa2` after each build.
* **Not supported:** serial port, SNES-MAX, and FourPlay.

## Build from Source

### 1. Clone (with submodules)

```bash
git clone --recursive https://github.com/audetto/AppleWin.git
```

### 2. Install dependencies

On Ubuntu, Debian, or Raspberry Pi OS:

```bash
sudo apt-get install -y $(cat AppleWin/source/linux/raspbian.list.txt)
```

See [build.yaml](/.github/workflows/build.yaml) for current CI setups (Linux and MSYS2), and [msys2.md](/source/frontends/docs/msys2.md) / [mxe.md](/source/frontends/docs/mxe.md) for Windows cross-builds.

### 3. Build

```bash
cd AppleWin
cmake -B build -DCMAKE_BUILD_TYPE=Release
cmake --build build
```

To build only specific frontends (all are built if none is specified), pass one or more of `BUILD_SA2`, `BUILD_LIBRETRO`, `BUILD_QAPPLE`, `BUILD_APPLEN`:

```bash
cmake -B build -DCMAKE_BUILD_TYPE=Release -DBUILD_SA2=ON -DBUILD_LIBRETRO=ON
cmake --build build
```

## Packaging

* **Snap:** build the `slot6` snap locally from the repository root with `snapcraft pack` using [snapcraft.yaml](/snap/snapcraft.yaml). See [snap/README.md](/snap/README.md) for prerequisites, local install, and Snap Store publishing.
* **DEB / RPM:** run `cpack -G DEB` or `cpack -G RPM` from the `build` directory.
