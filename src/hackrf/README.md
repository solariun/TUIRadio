# libtuiradio-hackrf — a HackRF driver in C++11, without libhackrf or libusb

Drives a Great Scott Gadgets **HackRF One** (also the Jawbreaker and the rad1o,
which speak the same protocol) as a receiver, straight through the operating
system's USB (the same `src/usb` layer the RTL-SDR driver uses):

- **Linux:** the kernel's usbfs (`/dev/bus/usb`), so it works in a fully static
  binary.
- **macOS:** IOKit (part of the OS).

It speaks the HackRF firmware's USB vendor requests as libhackrf sends them
(BSD-3-Clause); only the receive side is implemented. Like `hackrf_transfer`, it sets the
frequency, gains, amplifier and antenna power again right after the board starts
receiving (the firmware sets the RF path up afresh at that moment) — but never the
sample rate or the baseband filter: sent at that moment they left a HackRF One
(firmware 2024.02.1) streaming about 12.5 MS/s whatever rate was asked. Opened at
LNA 16 dB, VGA 24 dB, amplifier off.

Firmware before **2026.01.3** can lock the mixer 2.857 MHz off after a retune (TUIRadio's
spec D73, E100); `HackRf::firmwareAdvice()` returns a warning for such a board (and
`HackRf::firmwareAdvice(version)` for any version string), `""` for 2026.01.3 or newer and for
versions not of the form `YYYY.MM.N`.

| | |
|---|---|
| Frequency | 1 MHz – 6 GHz |
| Sample rate | 2 – 20 MS/s, signed 8-bit I/Q |
| Gain | RF amplifier 0/14 dB, IF LNA 0–40 dB (steps of 8), baseband VGA 0–62 dB (steps of 2) |
| Filter | MAX2837 baseband filter 1.75–28 MHz, follows the sample rate (3/4 of it) unless set |
| Other | frequency correction (ppm, applied to frequency and rate), antenna port power (3.3 V) |

## Files

| File | |
|---|---|
| `hackrf/HackRf.h` | **the public class** |
| `usb/UsbDevice.h` | the small USB interface it needs (also usable alone) |
| `hackrf/HackRf.cpp`, `usb/UsbLinux.cpp`, `usb/UsbMac.cpp` | internals |

## Use

```cpp
#include "hackrf/HackRf.h"

std::vector<usb::DeviceInfo> boards = hackrf::HackRf::find();
hackrf::HackRf rf;
if (boards.empty() || !rf.open(boards[0])) { /* rf.error() says why */ }
std::printf("%s, firmware %s\n", rf.boardName().c_str(), rf.firmwareVersion().c_str());
rf.setSampleRate(8000000);
rf.setCenterFrequency(433920000);      // Hz
rf.setGain(40);                        // spread over LNA, VGA and amplifier (nearest of rf.gains())
// or: rf.setLnaGain(32); rf.setVgaGain(20); rf.setAmp(false);
rf.start([](const int8_t* iq, size_t bytes) {
    // signed 8-bit I, Q, I, Q ... on the USB thread: copy it and return quickly.
    // hackrf::HackRf::toUnsigned() turns it into the RTL-SDR's unsigned form.
});
...
rf.stop();
```

Also: `setFrequencyCorrection(ppm)`, `setBasebandFilter(hz)` (0 = automatic),
`setAntennaPower(bool)`, `setAutoGain()` (the hardware has no AGC: this turns on the
driver's own, which measures the samples as they stream and moves the VGA — the LNA
only when the VGA runs out of range, never the amplifier — to keep them near -20 dBFS,
backing off 6 dB at once on clipping; it decides on the USB thread and writes from a
thread of its own, so the stream never waits for a USB request; `autoGain()`,
`currentGain()`, `lnaGain()`, `vgaGain()`, `amp()` show where it is; any manual gain
stops it), `basebandFilters()` (the filter steps), `serialNumber()`, `splitGain()` (how `setGain` divides a figure),
and `open(std::unique_ptr<usb::Device>, info)` for a device opened some other way (your
own USB layer, or a test double: `tests/test_hackrf.cpp`). Every call returns `false`
with `error()` on failure; it never throws.

## Build and link

`make libs` builds `build/lib/libtuiradio-hackrf.a` and `build/lib/libtuiradio-usb.a`.
Link both (hackrf first) with `-framework IOKit -framework CoreFoundation` on macOS,
`-pthread` on Linux. `tools/hackrf-probe.cpp` (`make tools`) is a complete small
program: it lists the boards, streams two seconds and reports the rate and level
(`bin/hackrf-probe RATE_HZ GAIN_DB [CENTRE_HZ [FILE.cu8]]`).

On Linux, give your user the board with a udev rule (see the top-level README.md).
