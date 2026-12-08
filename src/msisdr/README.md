# libtuiradio-msisdr — an MSi2500 / MSi001 driver in C++11, without libmirisdr or libusb

Drives the receivers built on Mirics' **MSi2500** USB interface and **MSi001** tuner:
the "**MSI.SDR**" / "MSI2500 SDR" boards (USB `1df7:2500`), the first **SDRplay RSP1**
(same chips, same id) and the Hauppauge WinTV 133 (`2040:d300`). It works straight through
the operating system's USB (the same `src/usb` layer as the RTL-SDR and HackRF drivers),
on Linux (usbfs) and macOS (IOKit). The SDRplay RSP1A, RSP2, RSPdx and later (`1df7:3000`
and up) use another protocol and are not driven by this; use SDRconnect for those.

The MSi2500 is driven with the vendor requests the Linux kernel's `msi2500` driver sends
(Antti Palosaari, GPL-2.0), and the MSi001 through the MSi2500's SPI bridge with the
register layout of the kernel's `msi001` driver: our own code, written from that
description. Samples come over an **isochronous** endpoint (`0x81`, alternate setting 1,
3 × 1024 bytes a microframe), which is why `usb::Device` grew `startIsoStream()` and
`setAltSetting()`.

| | |
|---|---|
| Frequency | 100 kHz – 2 GHz (below 50 MHz the tuner converts up by 120 MHz first) |
| Sample rate | 1.3 – 10 MS/s: 14-bit samples up to 6.048 MS/s, 8-bit above (the USB's limit) |
| Gain | LNA 0 / 24 dB, mixer 0 / 19 dB, IF amplifier 0–59 dB (steps of 1) |
| Filter | MSi001 IF filter 200 kHz, 300 kHz, 600 kHz, 1.536, 5, 6, 7, 8 MHz; automatic: the widest at or below the rate, or the next one up when that keeps less than 60 % of the span |
| Other | frequency correction (ppm, applied to the tuner and the ADC clock) |

The tuner's synthesizer fraction is a 12-bit numerator over a 12-bit denominator: the
driver searches the denominator for the closest fraction, and turns what is still off (a
few hertz at most) out of the samples, so the centre is exactly the one asked for.

**A stuck board.** Now and then an MSI.SDR clone starts, sends a packet or none, and stays
silent until it is reset on the bus (seen during development; nothing the driver sends
clears it). `start()` therefore waits up to half a second for the first 10 ms of samples;
if they do not come it stops and starts once more, then resets the board on the bus
(`usb::Device::reset()`: it enumerates again), opens it again and starts. Only if that
fails too does it give up, with "unplug it and plug it in again".

## Files

| File | |
|---|---|
| `msisdr/MsiSdr.h` | **the public class** |
| `usb/UsbDevice.h` | the small USB interface it needs (also usable alone) |
| `msisdr/MsiSdr.cpp`, `usb/UsbLinux.cpp`, `usb/UsbMac.cpp` | internals |

## Use

```cpp
#include "msisdr/MsiSdr.h"

std::vector<usb::DeviceInfo> boards = msisdr::MsiSdr::find();
msisdr::MsiSdr rf;
if (boards.empty() || !rf.open(boards[0])) { /* rf.error() says why */ }
rf.setSampleRate(2048000);
rf.setCenterFrequency(100000000);      // Hz
rf.setGain(60);                        // IF first, the mixer from 19 dB, the LNA from 43 dB
// or: rf.setLnaGain(true); rf.setMixerGain(true); rf.setIfGain(17);
rf.start([](const int16_t* iq, size_t samples) {
    // I, Q, I, Q ... scaled to the full 16-bit range, on the USB thread:
    // copy it and return quickly.  msisdr::MsiSdr::toUnsigned() makes the
    // RTL-SDR's unsigned 8-bit form.
});
...
rf.stop();
```

Also: `setFrequencyCorrection(ppm)`, `setBasebandFilter(hz)` (0 = automatic),
`basebandFilter()` (the one in use), `basebandFilters()`, `lostSamples()` (what the board
said it skipped: its sample counter jumped), `splitGain()`, and
`open(std::unique_ptr<usb::Device>, info)` for a device opened some other way (a test
double: `tests/test_msisdr.cpp`). The register words are public static functions
(`adcRegisters`, `tunerRegisters`, `gainRegister`, `unpack`) so they can be checked
without a board. Every call returns `false` with `error()` on failure; it never throws.
The hardware has no automatic gain and neither has this driver (TUIRadio adds its own on
top: see the top-level README).

## Build and link

`make libs` builds `build/lib/libtuiradio-msisdr.a` and `build/lib/libtuiradio-usb.a`.
Link both (msisdr first) with `-framework IOKit -framework CoreFoundation` on macOS,
`-pthread` on Linux. `tools/msi-probe.cpp` (`make tools`) lists the boards, streams two
seconds and reports the rate, the samples the board skipped and the level
(`bin/msi-probe RATE_HZ GAIN_DB [CENTRE_HZ [FILE.cu8]]`).

On Linux the kernel's own `msi2500` driver claims the board: TUIRadio detaches it, but
blacklisting it is cleaner (`echo 'blacklist msi2500' | sudo tee
/etc/modprobe.d/blacklist-msi2500.conf`), and give your user the board with a udev rule
(`ATTRS{idVendor}=="1df7", ATTRS{idProduct}=="2500"`, see the top-level README.md).

## Checked

On macOS with an MSI.SDR clone (`1df7:2500`, no strings): 2.048, 6, 8 and 10 MS/s with no
sample skipped after start-up and the true rate within 0.25 % of the one asked (1.3 to
8 MS/s measured); FM broadcast stations at 99.8–100.7 MHz in their right places (the
spectrum not mirrored, the 99.8 MHz station within 300 Hz) and demodulated by TUIRadio;
a shortwave broadcast carrier read at 9535.000 kHz (the crystal within about 2 ppm); the
reset-and-reopen path forced once and streaming again. **Not checked:** Linux (built only
on macOS), an SDRplay RSP1 or the Hauppauge board, the 8-bit sample levels in detail.
