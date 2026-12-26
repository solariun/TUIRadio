# libtuiradio-decoders — radio text and picture decoders in C++11

Twenty-one decoders behind one interface, each also usable alone through its own
header. Input: mono demodulated audio (any rate from 8 kHz up), or the stick's IQ
for VDL2, AIS, ADS-B, GNSS, DAB, DRM, ISDB-T and DVB-T2. Output: text (pictures for fax and SSTV, columns for
Hellschreiber, the time and the PC clock's error for time signals; for DAB and
DRM also sound, a station list and slideshow pictures; for ISDB-T the TV picture; for DVB-T2 the
multiplex's services and sound). No threads (one exception: DVB-T2's LDPC runs on worker threads,
`setWorkers(1)` keeps it inline), no devices, no terminal: the standard library,
libtuiradio-dsp's FFT and, for DAB and DRM's sound, libtuiradio-codecs; ISDB-T and DVB-T2 also
libtuiradio-dtv.

| Decoder | Header | Class | What it reads |
|---|---|---|---|
| CW | `Cw.h` | `dec::CwDecoder` | Morse; learns the speed (WPM) and finds the tone itself |
| RTTY | `Rtty.h` | `dec::RttyDecoder` | Baudot/ITA2; finds the tone pair, shift (170/200/425/450/850 Hz), speed (45.45/50/75 Bd) and polarity |
| PSK | `Psk.h` | `dec::PskAutoDecoder` (`dec::PskDecoder` for one speed) | PSK31, PSK63, PSK125 (Varicode); picks the speed, follows the tone ±50 Hz |
| NAVTEX | `Navtex.h` | `dec::NavtexDecoder` | SITOR-B (FEC) ships' broadcasts, whole messages with station, subject and number |
| DSC | `Navtex.h` | `dec::DscDecoder` | HF Digital Selective Calling: format, category, nature of distress, MMSIs |
| Hellschreiber | `Hell.h` | `dec::HellDecoder` | Feld Hell: 14-dot columns at 245 dots/s, as a picture |
| Weather fax | `Fax.h` | `dec::FaxDecoder` | HF radiofax (IOC 576), 60/90/120/240 LPM, 1809-pixel lines; start/phasing/stop tones, automatic slant correction, manual start and alignment |
| SSTV | `Sstv.h` | `dec::SstvDecoder` | slow-scan TV by VIS code: Martin M1/M2, Scottie S1/S2, PD90, PD120, with drift correction |
| Time signals | `Time.h` | `dec::TimeDecoder` | CHU (FSK code), WWV and WWVH (100 Hz BCD code, told apart by their ticks), RWM (minute marker): the time and the PC clock's error to ±2.5 ms |
| Clock | `Clock.h` | `dec::ClockCorrection` | the corrected time: offset, source, history, the PC clock's drift from two readings, save/load |
| ACARS | `Acars.h` | `dec::AcarsDecoder` | aircraft messages: 2400 bd MSK on AM audio; registration, flight, label (with its meaning), text; the parser is shared with VDL2 |
| VDL2 | `Vdl2.h` | `dec::Vdl2Decoder` | VHF Data Link Mode 2 from IQ: every channel 136.6–137 MHz at once; D8PSK, Reed-Solomon, AVLC; aircraft and ground addresses with countries, ACARS over AVLC |
| ADS-B / Mode S | `Adsb.h` | `dec::AdsbDecoder` | aircraft on 1090 MHz from IQ (2 MS/s and up): DF0/4/5/11/16/17/18/20/21, CRC-24 with one-bit repair, callsigns, CPR positions (global pairs, local from the receiver or the last fix), altitudes (25 ft, Gillham), velocities, squawks, emergencies; an aircraft table with trails; `feedAvr` reads dump1090's raw lines; `AdsbInfo.h`: airline from the callsign, military, flight phase, squawk meaning, closest approach (the dashboard) |
| GNSS (GPS) | `Gnss.h` | `dec::GnssDecoder` | GPS L1 C/A from IQ at exactly 2.048 MS/s: the receiver of libtuiradio-gnss behind the decoder interface; events (tracked, ephemeris, lost, first fix) as text, the receiver's `View` for the screen, a store snapshot every 30 s for warm / hot starts |
| SpeedX | `SpeedX.h` | `dec::SpeedxDecoder` | the SpeedX data protocol (github.com/solariun/SpeedX, MIT, linked from `external/SpeedX`) heard as a third station: every burst's header, codewords, ACKs and control messages with callsigns, the datagrams rebuilt (AX.25 read); profiles HF-2750 (USB), FM voice / FM data (FM audio), SDR-25/50/100 (IQ) |
| MTX | `Mtx.h` | `dec::MtxDecoder` | the MTX multi-tone modem (github.com/solariun/MTX, MIT, linked from `external/MTX`): every frame's mode, sender, codewords, SNR, offset and clock; its link report, AX.25 frames (read as AX.25 / APRS) or on-air test pattern; profiles ssb (USB), nfm / wfm (FM audio) |
| AIS | `Ais.h` | `dec::AisDecoder` | ships from IQ, both channels at once: positions, static/voyage data, class B, aids to navigation, base stations; a vessel table and `!AIVDM` sentences |
| FT8 / FT4 | `Ft8.h` (`Ftx.h`) | `dec::Ft8Decoder`, `dec::Ft4Decoder` | 15 s / 7.5 s slots by the corrected clock, every 77-bit message type, LDPC, up to three subtract-and-decode passes; country, distance and bearing of the caller; slot timings for the clock |
| WSPR | `Wspr.h` | `dec::WsprDecoder` | 2-minute slots, Fano decoder, about −28 dB; finds stations with the clock a minute out; measures the clock and the stick's frequency error |
| Callsigns, locators | `Callsign.h` | `dec::countryOf`, `dec::Locator` | offline callsign → country (ITU prefixes and areas), Maidenhead ↔ lat/lon, distance and bearing, 620 cities |
| JS8 | `Js8.h` (`Js8Modem.h`, `Js8Message.h`) | `dec::Js8Decoder` | JS8Call's Normal, Fast, Turbo and Slow speeds at once by the corrected clock: Costas sync, LDPC (174,87), subtract and decode again; every frame type (JS8Call's varicode, Huffman and JSC); messages put together from their frames, band activity, stations with distance; `takeTextLines` gives each text line described (`Js8Line`: offset, period, sender, CQ / heartbeat, to you) for colouring and labels; `buildFrames` / `js8::synthesize` make the signal |
| Heard | `Heard.h` | `dec::HeardList` | every FT8/FT4/WSPR decode, band by band: stations, countries, farthest, open directions, trend |
| DAB / DAB+ | `Dab.h` | `dec::DabDecoder` | digital radio from IQ at 2.048 MS/s (Band III, 5A–13F): lock, FIC, the ensemble and its stations, DAB+ (AAC) and classic DAB (MP2) sound through libtuiradio-codecs, dynamic label text, MOT slideshow and SPI logos; choose a station with `selectService` |
| ISDB-T TV | `IsdbtTv.h` | `dec::IsdbtDecoder` | one-seg digital television (Brazil ISDB-Tb, Japan, Latin America) from IQ at 1.02 MS/s up (2.031746 best): the receiver, transport stream and H.264 decoder of libtuiradio-dtv, the sound (AAC / HE-AAC v2 in LATM) through libtuiradio-codecs; the picture as RGB with `takeVideoFrame`, timed against the sound; services, network, now / next, the station's clock; `tv()` for the details and the constellation; the channel list in `isdbtChannels()` |
| DVB-T2 TV | `Dvbt2Tv.h` | `dec::Dvbt2Decoder` | DVB-T2 television (Europe) from IQ at 9.142857 MS/s (64/7; up to 20 MS/s resampled): libtuiradio-dtv's T2 receiver and transport stream; the services by logical channel number, encrypted ones marked, a free-to-air one with sound chosen; its sound (AAC / HE-AAC in LATM or ADTS, MPEG Layer II); now / next, network, clock; `tv()` with signal rows; `setKeepTs` / `takeTs` for recordings; `setWorkers` for the FEC threads; the picture (HEVC) named, not decoded; the channel list in `dvbtChannels()` |
| LTE | `Lte.h` | `dec::LteDecoder` | 4G cells in 13 MHz from IQ at 15.36 MS/s (or 7.68, 3.84, 1.92): PSS / SSS, MIB, SIB1: networks, area, cell |
| 5G NR | `Nr.h` | `dec::NrDecoder` | 5G cells in 13 MHz from IQ at 15.36 MS/s: SS blocks (15 and 30 kHz), polar-coded MIB, LDPC-coded SIB1 |
| GSM | `Gsm.h` | `dec::GsmDecoder` | 2G cells in 3.7 MHz from IQ at 4.333 MS/s (or 2.167, 1.083): correction and synchronisation bursts, System Information: network, area, cell, every message's bytes; no paging, calls or SMS |
| Bluetooth LE | `Ble.h` | `dec::BleDecoder` | advertising packets from IQ at 4 MS/s, by type, maker and service; the senders and every packet's bytes; drones' Remote ID; no address or name in its text |
| SiriusXM carriers | `Sdars.h` | `dec::SdarsDecoder` | proves and measures the satellite radio carriers from IQ at 7.68 MS/s; the programmes are encrypted and stay so |
| Pagers | `Pager.h` | `dec::PagerDecoder` | POCSAG 512 / 1200 / 2400 and FLEX 1600 / 3200 / 6400 at once, from IQ at 48 kS/s |
| TETRA, P25, DMR | `Tetra.h`, `P25.h`, `Dmr.h` (`LandMobile.h`) | `dec::TetraDecoder`, `dec::P25Decoder`, `dec::DmrDecoder` | signalling in the clear: network, calls, groups, callers, emergency; no decryption, no voice |
| DRM | `Drm.h` | `dec::DrmDecoder` | Digital Radio Mondiale from IQ (48 kS/s up): robustness modes A–D, every occupancy, 4/16/64-QAM, FAC and SDC, up to four services, AAC sound (with SBR/PS) through libtuiradio-codecs, text messages, MOT slideshow, Journaline pages; xHE-AAC is recognised but not played |
| VARA HF | `vara/Vara.h` | `dec::vara::VaraDecoder` | VARA HF frames (Winlink) from USB audio centred on 1500 Hz, any rate: every level of 500, 2300 and 2750 Hz (tone-shift, PSK, OFDM with a trellis/iterative receiver), the generator seeds learned from the air, beacons, CQ callsign frames, control frames, Morse IDs, the tuning tone, compressed text, transmissions and files; `view()` for a panel; `decodeRecording()` for a WAV/FLAC file; every setting in `VaraOptions.h`. A C++11 port of vara-by-ear (MIT); the protocol in docs/VARA-HF.md |
| AX.25 / APRS | `Ax25.h` | `dec::Ax25Decoder` | packet radio: AFSK 1200 (VHF), AFSK 300 (HF), G3RUH 9600; frames with digipeater paths; APRS positions (plain, compressed, Mic-E), weather, messages, status, objects, items, telemetry |
| FreeDV | `FreeDv.h` | `dec::FreeDvDecoder` | FreeDV digital voice from USB audio: Auto (1600, 700D, 700E at once; locked after three clean frames), Codec 2 speech at 48 kHz (`hasAudio`), freedv_api's muting of frames with errors, squelch by SNR, the text channel, mode / SNR / offset in the status |
| FreeDV modems | `FreeDvModem.h` | `dec::freedv::Rx`, `dec::freedv::Tx` | FreeDV digital voice from USB audio at 8 kHz: 1600 (FDMDV, 16 DQPSK carriers, Golay), 700D and 700E (OFDM, LDPC HRA_112_112 / HRA_56_56); sync, SNR, frequency offset, the varicode text channel, and Codec2 frames (1300 / 700C, packed as `codec2_decode` wants them) with the FEC's verdict and FreeDV's own bit-error flag for its squelch; `Tx` makes the signal. Speech itself is `src/codecs`. A C++11 port of codec2's modems (David Rowe VK5DGR, LGPL-2.1), cross-checked frame for frame against the C |

Signal generators for each (tests, demos, training): `FskEncoders.h` (namespace
`dec::enc`: CW, RTTY, NAVTEX, DSC, noise), `PskEncoders.h` (`synthPsk`, `synthHell`),
`PictureEncoders.h` (fax and SSTV transmissions, test pictures), `TimeEncoders.h`
(CHU, WWV, WWVH, RWM at any UTC time), `Ax25Encoders.h` (AX.25 frames, AFSK/G3RUH
audio, the demo APRS packets), `AviationEncoders.h` (ACARS audio, VDL2 bursts),
`AisEncoders.h` (AIS messages and GMSK bursts), `AdsbEncoders.h` (Mode S / ADS-B frames and their 1090 MHz pulses as IQ, the demo traffic), `Ftx.h` (FT8/FT4 synthesis),
`WsprEncoders.h` (WSPR transmissions), `FreeDvModem.h` (`dec::freedv::Tx`, FreeDV 1600/700D/700E), `DabEncoders.h` (the browser version's demo
multiplex, `dec::DabDemoMultiplex`) and `DrmEncoders.h` (a DRM transmitter for every
mode and occupancy, and the two demo stations).

FT8/FT4 follow [ft8_lib](https://github.com/kgoba/ft8_lib) by Kārlis Goba (MIT); WSPR
follows WSJT-X's wsprd (K1JT) and KA9Q's Fano decoder; ACARS follows acarsdec and
VDL2 dumpvdl2, as the browser version credits. DAB follows the browser version's
receiver (after welle.io / ETSI EN 300 401); DRM follows it and
[Dream](https://sourceforge.net/projects/drm/) (GPL-2.0-or-later, `licenses/dream-COPYING.txt`). Shared code tables: `Codes.h`.

The AX.25 modem, HDLC and frame code in `ax25/` come from
[AX25Toolkit](https://github.com/solariun/AX25Toolkit) (Gustavo Campos), whose DSP
derives from [Dire Wolf](https://github.com/wb2osz/direwolf) by John Langner,
WB2OSZ (GPL-2.0-or-later).

## Use

```cpp
#include "decoders/Decoder.h"

std::unique_ptr<dec::Decoder> d = dec::makeDecoder(dec::Kind::Rtty);
d->process(audio, n, 48000);          // feed as it arrives, any block size
std::string text;
d->takeText(text);                    // what's new since last time
dec::Status s = d->status();          // locked, snrDb, toneHz, shiftHz, baud, wpm, mode, info
```

Or one decoder with its own settings:

```cpp
#include "decoders/Rtty.h"
dec::RttyDecoder rtty;
rtty.setFixedShift(450);              // 0 = find it
rtty.setFixedBaud(50);
rtty.setAutoReverse(false);
```

Everything a decoder finds by itself can also be set by hand (default: found).
Every setting survives `reset()`:

| Decoder | Settings |
|---|---|
| RTTY | `setManualTones(low, high)` (no search), `setFixedShift`, `setFixedBaud`, `setReverse`, `setAutoReverse` |
| CW | `setFixedTone`, `setFilterWidth`, `setToneFilter`, `setFixedWpm` (5–60), `setSensitivity` (0 normal, 1 weak) |
| PSK (`PskAutoDecoder`) | `setToneHz` (the AFC holds ±70 Hz around it), `setAfc`, `setFixedSpeed` (31.25 / 62.5 / 125), `setSquelch` (0 normal, 1 weak, 2 off) |
| NAVTEX, DSC | `setManualSpace` (mark 170 Hz above), `setPolarity` (0 auto, 1 normal, 2 reverse) |
| HELL | `setToneHz`, `setSpeedTrim` (±20000 ppm) |
| FAX | `setLpm`, `setAutoSlant`, `setSlantPpm`, `setCenterHz`, `setInvert`; `startNow`, `stop`, `shift` |
| SSTV | `setToneOffset` (±300 Hz), `startMode(name)` (`modeNames()`: a picture whose VIS was missed), `setSlantTracking` |
| AX.25 | `setBaud`, `setSlicers`, `setToneOffset` (±500 Hz) |
| TIME | `setStation` |
| FT8, FT4 | `setDeep`, `setMaxPasses`, `setBand`, `setMyCall` |
| JS8 | `setSubmodes`, `setDeep`, `setBand`, `setMyCall`, `setMyGroups`, `setHome`; `view()` |
| WSPR | `setSearchRange`, `setFano` |

## Where the signal must be in the audio

Demodulate in USB with the dial below the signal by the decoder's
`audioCenterHz()`, as OFFgrid-SDR does:

| Decoder | Audio centre | Dial for a listed frequency F |
|---|---|---|
| RTTY, NAVTEX, DSC | 1500 Hz (tones e.g. 1415/1585) | F − 1.5 kHz |
| PSK, HELL | 1000 Hz | F − 1 kHz |
| FAX | 1900 Hz (1500 black … 2300 white) | F − 1.9 kHz |
| SSTV | 1500–2300 Hz video, 1200 Hz sync | F in USB (LSB below 10 MHz, NFM above 30 MHz) |
| TIME | the carrier at 1000 Hz | F − 1 kHz |
| AX.25 1200 | 1200/2200 Hz | F in NFM (APRS 144.800 / 144.390) |
| AX.25 300 | 1600/1800 Hz | F (the listed dial) in USB |
| CW | the tone anywhere 300–1200 Hz | the CW mode's pitch |

Time and slot decoders (TIME, FT8, FT4, JS8, WSPR) also need `setTimestamp(unix seconds)`
before each `process()`: the computer's clock at the block's first sample; slot
decoders also `setClockOffset()`. IQ decoders (AIS, VDL2, ADS-B, DAB, DRM: `wantsIq()`) take
`processIq(iq, n, rate, centerHz, dialHz)` instead of audio. DAB needs exactly 2.048 MS/s
with the stick within about 200 kHz of the channel's centre (the dial names the channel);
DRM any rate from 48 kS/s, the dial within about 1.6 kHz of the station (DRM's carrier 0:
the centre of a 10/20 kHz signal). Both give sound (`hasAudio`, `audioRate`, `takeAudio`:
interleaved stereo), stations (`services`, `selectService`) and pictures (`takeImages`:
JPEG/PNG bytes). ISDB-T takes any rate from 1.02 to 20 MS/s with the channel anywhere in
the span (the dial names it: within 150 kHz of a channel's centre it snaps to it), and gives
sound and services the same way, plus the picture: `takeVideoFrame(frame, audioDelay)`, where
`audioDelay` is how long the sound already taken waits before it is heard; it returns the
newest picture due by then. Slot decoders do about
0.2–0.8 s of work at each slot's end: call them from a thread of their own. Picture decoders give
`dec::PictureLine`s through `takeLines()` (a new picture number = a new picture).

## Tests

`make test` runs `tests/test_decoders_fsk.cpp` (CW, RTTY, NAVTEX, DSC),
`tests/test_decoders_psk.cpp` (PSK, Hell), `tests/test_decoders_picture.cpp` (fax,
SSTV), `tests/test_decoders_time.cpp` (time signals, clock) and
`tests/test_decoders_ax25.cpp` (AX.25, APRS), `tests/test_decoders_aviation.cpp`
(ACARS, VDL2), `tests/test_decoders_ais.cpp`, `tests/test_speedx.cpp` (a SpeedX conversation between two link engines, FM data, SDR IQ), `tests/test_mtx.cpp` (MTX link and test frames from MTX's own transmitter, ssb / nfm / wfm, 44.1 kHz), `tests/test_decoders_adsb.cpp` (published frames from "The 1090 MHz Riddle", CRC repair, Gillham, CPR, synthetic IQ at 2-20 MS/s), `tests/test_js8.cpp` and `tests/test_js8_message.cpp` (JS8: every speed, thresholds, messages from JS8Call's frame builder), `tests/test_decoders_ftx.cpp` (FT8, FT4,
callsigns, Heard), `tests/test_decoders_wspr.cpp`, `tests/test_decoders_dab.cpp`
(the demo multiplex: stations, byte-exact audio units, text, slides, logos, sound;
noise, frequency error, an echo, lost samples) and `tests/test_decoders_drm.cpp`
(every mode and occupancy, byte-exact audio units, sound, text, slides, Journaline;
echo, mirrored spectrum, noise), and `tests/test_vara.cpp` (VARA HF on the two
recordings in data/vara: the seeds, the beacons, the control frames, the OFDM frames,
the phrase list; the option parsers; AUTO's VARA check): exact text from the encoders at 48
and 12 kHz in noise, no false text on noise alone, reset, NaN recovery, speed
and tone search, and the CPU cost (every decoder runs hundreds of times faster
than real time).

`examples/decode.cpp` decodes a WAV file: `bin/example-decode rtty file.wav`.

## Credits

Ported from OFFgrid-SDR (diddy-boy, GPL-3.0-or-later). Changes from the browser
version are marked "Addition to the JS" in the code; several are fixes worth
carrying back (PSK's lost first character and stray character after an over,
NAVTEX/DSC decoding a single transmission, a signal detector for Hell).
