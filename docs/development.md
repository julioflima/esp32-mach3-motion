# Development

[Back to the README](../README.md)

## Repository layout

| Path | Contents |
|---|---|
| `common/esp_proto.h` | serial protocol: frames, CRC, parser, message layouts |
| `common/motion_core.h` | pulse generator, input filter, safety, latches (runs in the ESP32 interrupt and in the tests) |
| `firmware/Esp32Motion/` | ESP32 sketch (+ copies of the two headers above; the build checks they match) |
| `plugin/` | Mach3 plugin (C++, CMake, 32-bit DLL) |
| `bin/` | compiled files of the latest main build: `Esp32Motion.dll`, firmware `.bin`, `VERSION.txt` (written by CI, do not edit) |
| `tests/host_test.c` | automatic tests of the motion core and protocol, run on the PC |
| `tools/esp32_test.py` | moves the motors without Mach3 and checks the final position |
| `docs/` | this documentation and the pin map figure |
| `.github/workflows/build.yml` | CI: standards, tests, DLL, firmware, releases, `bin/` update |
| `VERSION`, `CHANGELOG.md` | version of the next release and what changed |

## Building

**Plugin** (Windows, Visual Studio 2022 with C++):

```bat
git clone --depth 1 https://github.com/jarekkt/step2mach.git %TEMP%\s2m
xcopy /E /I %TEMP%\s2m\sources\MachIncludes plugin\sdk\MachIncludes
cmake -S plugin -B build -A Win32
cmake --build build --config Release
```

The Mach3 headers (`MachIncludes`) come from the open step2mach project and are not stored here. The DLL must be **32-bit** (`-A Win32`) because Mach3 is.

**Firmware**: see [firmware](firmware.md#build-and-flash).

**Tests**:

```sh
gcc -O2 -Wall -Wextra -o host_test tests/host_test.c && ./host_test
gcc -O2 -Wall -Wextra -DMC_TICK_HZ=200000UL -o host_test200 tests/host_test.c && ./host_test200
```

They cover: exact step counts, no back-to-back pulses, DIR setup, carry above the per-slice limit, 6 random axes, full buffer, E-stop, watchdog (no edge after a silent PC), input filter, E-stop input, limits (stop on edge, jog off an active switch), probe latch, home latches, and the frame parser with garbage and bad CRCs.

**Without Mach3**: `pip install pyserial`, then `python tools/esp32_test.py AUTO --steps 3200 -1600` (close Mach3 first).

## Continuous integration

Every push runs:

| Job | What |
|---|---|
| standards | every tracked text file is plain ASCII; firmware header copies match `common/` |
| tests | host tests at 100 kHz and 200 kHz |
| plugin | builds the DLL with MSVC (Win32) and lists its exports |
| firmware | builds the sketch with `arduino-cli` and the latest esp32 core |
| release | updates the `latest` pre-release with the DLL and firmware of `main` |
| versioned | creates the fixed release `v<VERSION>` once, if it does not exist yet |

## Releasing

### Version numbers (rule)

Versions are `0.MINOR.PATCH`:

| What changed | New version | Example |
|---|---|---|
| **The DLL (plugin) changes in any way** | **next MINOR, PATCH back to 0** | `0.7.3` -> `0.8.0` |
| Firmware only, docs, figures, CI (DLL untouched) | next PATCH | `0.7.2` -> `0.7.3` |

So a user knows: same `0.MINOR` = the DLL they already have still fits; a new `0.MINOR` = install the new DLL **and** flash the firmware of the same version.

### Pictures carry the version

Every picture shows the version it belongs to (`ESP32 Motion v0.8.0 - ...`). The pictures are drawn by scripts: after changing `VERSION`, run

```
python3 tools/gen_pinout.py
python3 tools/gen_how_it_works.py
```

`gen_pinout.py` also keeps a copy per version in `docs/pinout/` (listed in [versions.md](versions.md); add the new version there). CI fails if `docs/esp32-pinout.svg`, `docs/how-it-works.svg` or `docs/pinout/esp32-pinout-v<VERSION>.svg` is missing or does not show the version in `VERSION`. Each release also carries its pin map as `Esp32Motion-pinout.svg`.

### Steps

1. Update `CHANGELOG.md`.
2. Set `VERSION` and `FW_VERSION` in the sketch, and regenerate the pictures (see above). Only when the DLL changes (new MINOR), also set `PLUGIN_NAME` in `plugin/Esp32Motion.cpp`; from 0.8 on it carries only `0.MINOR` (e.g. `ESP32-Motion-v0.8`), so a PATCH release does not touch the DLL.
3. Push to `main`: the CI publishes `v0.7.0` with `Esp32Motion.dll`, `Esp32Motion-firmware-full.bin` and `Esp32Motion-firmware-app.bin`.

## Project standard

- **English only and plain ASCII** in every file: code, comments, messages, documentation. The CI rejects any non-ASCII character.
- Every text shown to the user comes from `plugin/Messages.h`, following `ESP32: <what happened> - <what to do>`.
- The protocol only grows: new frames or fields appended at the end, never a changed layout (see [protocol](protocol.md#compatibility)).
- Anything that runs in the pulse interrupt lives in `common/motion_core.h` and gets a host test.
