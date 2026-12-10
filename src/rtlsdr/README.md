# libtuiradio-rtlsdr — an RTL-SDR driver in C++11, without libusb

Drives RTL2832U sticks with R820T, R820T2 and R828D tuners (RTL-SDR Blog V3/V4,
Nooelec NESDR SMArt and the like), the Elonics E4000 (Nooelec NESDR SMArt XTR,
52 MHz to 2.2 GHz) or the Fitipower FC0013 ("Generic RTL2832U" sticks, 22 MHz to
1.1 GHz) straight through the operating system:

- **Linux:** the kernel's usbfs (`/dev/bus/usb`), so it works in a fully static
  binary; detaches the `dvb_usb_rtl28xxu` TV driver and gives it back on close.
- **macOS:** IOKit (part of the OS).

Ported from [webrtlsdr](https://github.com/jtarrio/webrtlsdr) (Apache-2.0), the
driver of OFFgrid-SDR's browser version, which follows librtlsdr; the E4000 from
librtlsdr's `tuner_e4k.c` and the FC0013 from its `tuner_fc0013.c` (GPL-2.0+),
value for value (nothing of librtlsdr is built or linked).

## Files

| File | |
|---|---|
| `rtlsdr/RtlSdr.h` | **the public class** |
| `usb/UsbDevice.h` | the small USB interface it needs (also usable alone) |
| `rtlsdr/Tuner.h` | the contract every tuner driver implements |
| `rtlsdr/Rtl2832u.*`, `rtlsdr/R82xx.*`, `rtlsdr/E4000.*`, `usb/UsbLinux.cpp`, `usb/UsbMac.cpp` | internals |

## Use

```cpp
#include "rtlsdr/RtlSdr.h"

std::vector<usb::DeviceInfo> sticks = rtlsdr::RtlSdr::find();
rtlsdr::RtlSdr stick;
if (sticks.empty() || !stick.open(sticks[0])) { /* stick.error() says why */ }
stick.setSampleRate(2048000);
stick.setCenterFrequency(100000000);   // Hz
stick.setAutoGain();                   // or stick.setGain(30.0) (nearest of stick.gains())
stick.start([](const uint8_t* iq, size_t bytes) {
    // unsigned 8-bit I, Q, I, Q ... (127.5 = zero), on the USB thread:
    // copy it somewhere and return quickly.
});
...
stick.stop();
```

Also: `setFrequencyCorrection(ppm)`, `setDirectSampling(0|1|2)` (HF below the
tuner's range on sticks without an HF input), `setBiasTee(bool)`, `tunerName()`,
`isBlogV4()`, `minimumFrequency()` / `maximumFrequency()` (what this stick's tuner
reaches), `pllLocked()` (an E4000 may not lock near 1.1-1.25 GHz), and
`open(std::unique_ptr<usb::Device>, info)` for a device opened some other way (your
own USB layer, or a test double). Every call returns `false` with `error()` on
failure; it never throws.

## Tuners

| Chip | Sticks | Range | IF | Gain steps |
|---|---|---|---|---|
| R820T / R820T2 | RTL-SDR Blog V3, NESDR SMArt v4/v5, most clones | 24 MHz - 1.766 GHz | 3.57 MHz | 0 - 52.5 dB |
| R828D | RTL-SDR Blog V4 (HF input and upconverter built in) | 0 - 1.766 GHz | 3.57 MHz | 0 - 52.5 dB |
| E4000 | NESDR SMArt XTR, first-generation sticks | 52 MHz - 2.2 GHz (gap near 1.1-1.25 GHz) | zero IF | -1 - 42 dB |
| FC0013 | "Generic RTL2832U" sticks (0bda:2832) | 22 MHz - 1.1 GHz | zero IF | -29.2 - 19.7 dB |

The FC0013 adds to librtlsdr: five steps below its lowest (-29.2 ... -14.0 dB,
made with the IF gain), and automatic gain by the driver's own control (it
measures the samples and keeps -26 ... -12 dBFS) instead of the chip's AGC,
which clips the RTL2832U's ADC on a strong antenna.

`gains()` lists the steps of the tuner in the stick. With direct sampling chosen,
anything below the tuner's range goes to the RTL2832U's own ADC instead.

### Adding a tuner

Every chip implements `rtlsdr::detail::Tuner` (`Tuner.h`): power up/down,
frequency, gain, bandwidth, and what the RTL2832U must know about its output (IF,
spectrum inversion, range). Write the class, then add one probe to
`RtlSdr::open()`. `tests/test_rtlsdr.cpp` shows how to test it without a stick:
a fake `usb::Device` that answers the RTL2832U's requests and keeps the tuner's
registers.

## Build and link

`make libs` builds `build/lib/libtuiradio-rtlsdr.a` and the USB layer it needs,
`build/lib/libtuiradio-usb.a` (shared with the HackRF driver, `src/hackrf`). Link both
(rtlsdr first) with `-framework IOKit -framework CoreFoundation` on macOS, `-pthread`
on Linux.
`examples/fm-radio.cpp` and `tools/rtl-probe.cpp` use it. On Linux, give your user
the stick with a udev rule (see the top-level README.md).
