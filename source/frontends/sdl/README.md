# SA2: Apple II Emulator for Linux based on SDL3

This file only lists options not already described in ``-h``.

The default frontend uses SDL3 + ImGui and requires an OpenGL ES2.0 implementation. It is possible to use plain SDL3 and select the renderer (pass ``--no-imgui`` and look at ``-h``).

## Network and port forwarding

When `libslirp` is used as backend for Uthernet cards, ports must be explicitly opened and forwarded to the guest (only MACRAW sockets for Uthernet 2).

Syntax is similar to Virtual Box
```
--nat 3,tcp,,8080,,http
```
Multiple `nat` options can be specified at once

- default host address is 0.0.0.0
- default guest address is the first in the dhcp range
- service names are accepted
- the slot (3) is currently ignored

Parsing errors are fatal, listening errors are logged to the console.

## Configuration

The configuration GUI only works with ImGui: otherwise either manually edit the configuration file ``~/.config/applewin/applewin.yaml``.
The format of the configuration file is the same as the Windows Registry of AppleWin.

*Drag & drop* works for floppy disks. With ImGui it is possible to select which drive they are dropped into (`System` -> `Settings` -> `Hardware` -> `D&D`).
If the filename ends with `.yaml`, it will be loaded as a *State* file.

Individual options can be passed via arguments too: ``-r "Configuration.Printer Filename=Printer.txt"``.

If you have a modern gamepad where the axes (``LEFTX`` and ``LEFTY``) move in a circle, the emulator will automatically map to a square: use ``--no-squaring`` to avoid this.

## Dear ImGui

The rendering is performed with [Dear ImGui](https://github.com/ocornut/imgui).

On a Raspberry Pi, a KMS driver is mandatory and best results are obtained on a Pi4 with FullKMS (full screen via ``F6``).

Output mentions the Dear ImGui version, e.g.: ``IMGUI_VERSION: 1.81 WIP``.

Some of the configuration options are exposed in the ``Settings`` menu. This is **not** a modal dialog: live options are applied immediately, while hardware changes are staged until you click **Apply & Restart**.

## Hotkeys

Press ``F1`` to see a list of hotkeys.

The application terminates if the `SDL_GAMEPAD_BUTTON_BACK` (i.e. `SELECT`) button is pressed twice in one second.

## macOS

When compiled for macOS, the `delete` key (or if you use a non-Apple keyboard, then its `backspace` key) is mapped to the emulated Apple ]['s `Delete` key.

## Audio

Audio works reasonably well, using AppleWin adaptive algorithm.

There is a command line argument to customise the SDL audio buffer: ``--audio-buffer 46``.
AppleWin target is between 92 and 185 ms, so any number above 90 will risk numerous underruns. It can be as small as 1, but it will probably put pressure on the host scheduling.

The value is rounded up to a power of two number of samples (at 44.1 kHz: 1-11 ms: 512, 12-23 ms: 1024, 24-46 ms: 2048, 47-92 ms: 4096).
The audio server may then grant a different size (PulseAudio typically gives less).

``--audio-device`` selects the output device by name: the available devices are listed at startup.

Use ``Ctrl-F1`` during emulation to have an idea of the size of the audio queue

```
Channels: 2, buffer:  21780,   123.47 ms, underruns:          0
Channels: 1, buffer:   9760,   110.66 ms, underruns:          1
```
(1) is the speaker, (2) the Mockingboard.

## Speed diagnostic

At the end of the run, it will print stats about timings:
```
Video refresh rate: 59.95 Hz, 16.68 ms
Global:  total =    3609.10 ms, mean =    3609.10 ms, std =       0.00 ms, n =      1
Frame:   total =    3595.66 ms, mean =       5.51 ms, std =       7.73 ms, n =    653
Screen:  total =    3229.41 ms, mean =       4.95 ms, std =       7.12 ms, n =    653
CPU:     total =     365.92 ms, mean =       0.56 ms, std =       0.68 ms, n =    653
```

- ``video refresh rate``: of the display the window is on
- ``frame``: one iteration of the main loop
- ``screen``: drawing and presenting the screen (this includes ``vsync``)
- ``cpu``: AW's code

## Debugging

For debugging and profiling (valgrind), it is best to switch off adaptive speed, as otherwise it enters a feedback loop and seems to hang.

Use ``--fixed-speed``.

## VSync and QEMU

If the renderer or OpenGL implementation does not support `vsync`, the emulator reverts to `sleep_until` from `<thread>`; pass `--timer` to force software timer sync. Pass `--gl-swap 0` (without `--timer`) to disable both vsync and timer sync, or `--gl-swap 0 --fixed-speed` to run the emulator uncapped at maximum speed.
