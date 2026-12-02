# Contributing to TUIRadio

Thank you for helping. TUIRadio is a software-defined radio receiver for the
terminal, in strict C++11, with its own RTL-SDR driver, DSP, decoders and
codecs, and no third-party libraries. This page says how the code is laid
out, the rules every change follows, and how to test your work.

## How the code is organised

| Part | Where | Notes |
|---|---|---|
| USB and the drivers | `src/usb`, `src/rtlsdr`, `src/hackrf` | libtuiradio-usb (Linux usbfs ioctls, macOS IOKit), libtuiradio-rtlsdr (RTL2832U + a `detail::Tuner` per chip), libtuiradio-hackrf; each driver takes a `usb::Device`, so tests run it against a fake (`tests/test_rtlsdr.cpp`, `tests/test_hackrf.cpp`) |
| Signal processing | `src/dsp` | libtuiradio-dsp: receiver chain, RDS, spectrum, filters, voice cleaner, AUTO, monitor, demo band |
| Decoders | `src/decoders` | libtuiradio-decoders: one `dec::Decoder` per mode, each with an encoder for tests and the demo band |
| Codecs | `src/codecs` | libtuiradio-codecs: AAC (FAAD2 port), MP2 (pl_mpeg port) |
| Sound | `src/audio` | libtuiradio-audio: AudioQueue, ALSA ioctls or a pipe |
| SDRconnect | `src/sdrconnect` | libtuiradio-sdrconnect |
| The program | `src/app` | Source, Radio (the engine, threads), Ui (the screen), Store, Options |
| The screen's toolkit | `external/Graphicx` | a git submodule (MIT): every widget, layout, menu, dialog and picture export |
| SpeedX | `external/SpeedX` | a git submodule (MIT): SpeedX's modem, link formats and streaming receiver, built as `libspeedx` for the SpeedX decoder; never changed here (fix it upstream, then move the submodule) |

Every library works without the program; each directory has a README.

## The rules

1. **Strict C++11.** Every file compiles with
   `-std=c++11 -pedantic-errors -Werror=c++14-extensions -Werror=c++17-extensions -Wall -Wextra`
   and no warning.
2. **No third-party libraries.** The binary is fully static on Linux and uses
   only system libraries on macOS.
3. **TUIRadio draws nothing itself** (spec D30). The screen is composed from
   Graphicx widgets in one layout tree (`Ui::Impl::buildLayout`), every command
   is one Graphicx action (`Ui::Impl::registerActions`) that gives it a key, a
   menu item or button, and a help line. If you need something Graphicx does
   not have, add it to Graphicx as a general feature (see its CONTRIBUTING.md)
   and use it here. `make check-no-render` fails on drawing code in `src/app`.
4. **Every key has something to click.** Add new commands as actions, with a
   group and, if they have a key, a place in a toolbar menu or a button;
   `tests/test_ui_layout.cpp` checks this.
5. **Every file starts with the header block** (title lines, SPDX
   `GPL-3.0-or-later`, File, Layer, What this file does, How it fits in,
   Contributing), and every public member is commented.
6. **Credit what you port.** TUIRadio is derived from OFFgrid-SDR (diddy-boy)
   and builds on FAAD2, pl_mpeg, Dream, RNNoise, ft8_lib, webrtlsdr and
   others; say in the file what it takes from where, keep their notices in
   `licenses/`, and mark changes from the original ("Addition to the JS",
   "TUIRadio:").
7. **Everything from outside is hostile** (spec D31). In a decoder, check
   every length, count and index taken from received data, bound every
   allocation they drive, and clean text with `dec::safeText` / names with
   `dec::safeName`. In the program, clean what you show, log or write with
   `printable` / `csvText`, never build a path from received data
   (`fileNamePart`), and write files with the helpers in `SafeText.h`. Add the
   hostile input to `tests/test_security_*.cpp`. The fuzzer used for the
   review is described in spec E51.
8. **spec.md is normative.** A change in behaviour, API, files or tests is
   written there first (the changelog, a decision if it is one, the evidence
   you measured, open problems you leave).

## Building and testing

```bash
git clone https://github.com/solariun/TUIRadio.git && git submodule update --init
make            # bin/tuiradio
make test       # every test program and check-no-render
make screenshots  # docs/img/*.png for the README (run it when the interface changes)
bin/tuiradio --demo   # no hardware needed: a band of simulated stations
```

- Each test prints `PASS`/`FAIL` lines and exits non-zero on failure.
- Decoders: test against the encoder in the same directory (exact text at
  several rates, in noise, no text from noise alone).
- The interface: `tests/test_ui_layout.cpp` drives the real screen offscreen
  with Graphicx's `TestScreen`; add a check for what you change.
- Try it on the demo band, and on a stick if you touch the driver or the DSP.

Before sending a change, run the strict check on the files you touched:

```bash
c++ -std=c++11 -pedantic-errors -Werror=c++14-extensions -Werror=c++17-extensions \
    -Wall -Wextra -Isrc -Iexternal/Graphicx/include -isystem external/Graphicx/third_party \
    -fsyntax-only path/to/file.cpp
```

## Commits

One topic per commit, a short imperative title, a body that says what changed
and why. Tests and the strict build pass at every commit. A change to
Graphicx is committed there first; then TUIRadio moves its submodule.

## License

TUIRadio is GPL-3.0-or-later; contributions are released under the same
license.
