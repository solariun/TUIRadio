# libtuiradio-gnss — a GPS L1 C/A receiver

Strict C++11, no third-party code, no app dependency (D62): IQ at 2.048 MS/s in, a
position, velocity and time out. GPS PRN 1–32 in the fix, QZSS (193–202) ranging, SBAS
(120–158) tracked and shown. The rules, and why, are spec §6q; the measured numbers E92–E99
(weak signals: §6q.7).

```mermaid
flowchart LR
  IQ["IQ 2.048 MS/s"] --> DC["DC blocker"] --> EX["Excision\n(carriers, spurs)"]
  EX --> ACQ["Acquisition\nFFT code × Doppler"]
  EX --> TRK["Tracking ×12\nDLL, FLL → PLL"]
  ACQ --> TRK
  TRK --> NAV["Lnav\nbits, parity, subframes"]
  NAV --> ORB["Orbit\nephemeris, iono, tropo"]
  TRK --> PVT["Pvt\nLSQ, RAIM, DOP"]
  ORB --> PVT
  PVT --> VIEW["Receiver::view()"]
  PVT --> NMEA["Nmea"]
  ORB --> ST["Store\n(warm / hot starts)"]
  RX["Rinex\n(--gnss-ephemeris)"] --> CT["CoarseTime\ncodes + orbits"]
  ST --> CT
  TRK --> CT
  CT --> VIEW
```

| File | What it does |
|---|---|
| `Gnss.h/.cpp` | constants (WGS-84, L1, chip rate), geodesy (ECEF ↔ lat/lon/height, ENU), GPS time ↔ Unix, Maidenhead |
| `CaCode.h/.cpp` | the C/A Gold codes (GPS, QZSS, SBAS), and reference codes nobody sends (the noise floor) |
| `Excision.h/.cpp` | narrowband interference cut: overlap-add FFT, bins 10 dB over the median zeroed, exactly 2048 samples of delay |
| `Acquisition.h/.cpp` | FFT search over code phase × 500 Hz Doppler bins, K ms non-coherent, Gamma threshold (pfa 10⁻⁴, log space), code drift followed, per-row CFAR, Doppler refined on the squared signal; `deepSearch`: 10 ms coherent, 50 Hz sub-bins, two bit sets |
| `Tracking.h/.cpp` | one channel: E/P/L correlators, DLL, 5 ms FLL then 15 Hz PLL, lock and C/N0, bit sync, gap bridging; weak channels: FLL only, energy bit sync, differential bits |
| `Lnav.h/.cpp` | navigation data: parity, preamble, subframes 1–5, ephemeris, almanac, Klobuchar, UTC, each field range-checked |
| `Orbit.h/.cpp` | satellite position and clock from ephemeris or almanac, Klobuchar ionosphere, troposphere |
| `Pvt.h/.cpp` | weighted least squares, velocity and clock drift, DOP, CEP / 2DRMS, chi-square RAIM |
| `Receiver.h/.cpp` | the whole receiver: channels, the acquisition worker, measurements (Hatch smoothing), PVT epochs, starts, the immutable `View` |
| `Store.h/.cpp` | `gnss.ini`: what was learnt, as text, read as hostile input; `ephemerisPlausible` |
| `Rinex.h/.cpp` | RINEX 2/3 navigation files (`--gnss-ephemeris`): read as hostile input, the orbits nearest to now |
| `CoarseTime.h/.cpp` | a fix from code phases and orbits alone: five unknowns (x, y, z, clock, time error) |
| `Nmea.h/.cpp` | GGA, RMC, GSA, GSV, VTG, ZDA from a `View` |
| `SkySimulator.h/.cpp` | a synthetic sky (tests and pictures): L1 C/A IQ for a known position, full LNAV, noise at a chosen C/N0 |

```cpp
gnss::ReceiverOptions o;              // 2.048 MS/s, 12 channels
gnss::Receiver rx(o);
rx.process(samples, n);               // std::complex<float>, as they come
std::shared_ptr<const gnss::View> v = rx.view();
if (v->haveFix) use(v->fix.geo, v->fix.hdop, v->fix.drms2);
```

Tests: `tests/test_gnss.cpp` (each stage), `tests/test_gnss_e2e.cpp` (cold, hot,
interfered, weak and coarse-time starts on the simulator), `tests/test_security_gnss.cpp` (hostile input; set
`TUIRADIO_FUZZ_SCALE` for longer runs).
