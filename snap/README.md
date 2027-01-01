# Building the `slot6` Snap

This directory contains the Snapcraft recipe (`core26`) for building and packaging the SDL3 frontend (`sa2`) as the `slot6` snap.

## Prerequisites

1. Install Snapcraft and LXD:
   ```bash
   sudo snap install snapcraft --classic
   sudo snap install lxd
   sudo lxd init --auto
   ```
   Make sure your user is in the `lxd` group (you may need to log out and back in after adding yourself):
   ```bash
   sudo usermod -aG lxd "$USER"
   ```

2. Ensure git submodules (Dear ImGui) are initialized:
   ```bash
   git submodule update --init --recursive
   ```

## Building

Run Snapcraft from the repository root:

```bash
snapcraft pack
```

Snapcraft will spin up a managed Ubuntu 26.04 (`core26`) LXD container, compile `sa2` in `Release` mode with Ninja and SDL3, extract the version from `resource/version.h`, and produce `slot6_<version>_<arch>.snap` in the repository root.

To inspect the expanded `snapcraft.yaml` (including the `gnome` extension):

```bash
snapcraft expand-extensions
```

## Installing Locally

```bash
sudo snap install --dangerous slot6_*.snap
```

Optional interfaces that are not auto-connected can be enabled with:

```bash
sudo snap connect slot6:joystick
sudo snap connect slot6:removable-media
```

Then run:

```bash
slot6
```

## Publishing to the Snap Store

1. Log in with your Ubuntu One account (and register the name once, if needed):
   ```bash
   snapcraft login
   snapcraft register slot6   # one-time
   ```

2. Upload and release to `edge` first:
   ```bash
   snapcraft upload --release=edge slot6_*.snap
   snapcraft upload-metadata --force slot6_*.snap
   snapcraft status slot6
   ```

3. Test installing from the store (if `slot6` is still set to Private, log `snapd` in with `sudo snap login` first):
   ```bash
   sudo snap install slot6 --edge
   ```

4. Promote the verified revision to `stable`:
   ```bash
   snapcraft release slot6 <revision> stable
   ```

To build and download both `amd64` and `arm64` packages via Launchpad's build farm before uploading:

```bash
snapcraft remote-build
```

Store listing, visibility (Public/Private), and automated GitHub builds can be managed at `https://snapcraft.io/slot6/listing`, `https://snapcraft.io/slot6/settings`, and `https://snapcraft.io/slot6/builds`.

## Cleaning Up

To remove the Snapcraft build container and cached build artifacts:

```bash
snapcraft clean
```
