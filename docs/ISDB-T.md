# ISDB-T one-seg in TUIRadio

TUIRadio receives **ISDB-T one-seg** digital television: Brazil's ISDB-Tb (ABNT NBR
15601–15608), also used in Japan (ARIB STD-B31) and most of Latin America. A 6 MHz TV
channel is cut into 13 OFDM segments; the central one carries the **one-seg** programme for
phones and cars, a 320x240 (or 320x180) H.264 picture with AAC or HE-AAC v2 sound. One
segment is 429 kHz wide, so an RTL-SDR or a HackRF receives it at 2 MS/s. Everything below
is TUIRadio's own C++11 code: no libraries, no ffmpeg.

```
IQ (any rate 1.02–20 MS/s) ─ mix the channel to 0 Hz ─ decimate / resample ─ 1.015873 MS/s
  └ IsdbtRx: guard-interval search ─ mode, guard, timing, fractional frequency
             ─ whole-carrier frequency and pilot phase ─ FFT ─ channel estimate
             ─ TMCC (frame sync, parameters) ─ de-randomise ─ time and bit de-interleave
             ─ soft demap ─ depuncture ─ Viterbi ─ byte de-interleave ─ energy dispersal
             ─ Reed-Solomon (204,188) ─ 188-byte transport-stream packets
  └ TsDemux: PAT, PMT, SDT, NIT, EIT now / next, TOT ─ PES
       ├ H.264 Baseline decoder ─ picture (RGB)
       └ LATM / ADTS ─ AAC / HE-AAC v2 decoder ─ sound
  └ IsdbtDecoder: service choice, the picture timed against the sound, status, log
```

## Using it

* **Decoder ▾ > ISDB-T TV** (or `--decoder isdbt`, also `tv`, `one-seg`). It tunes to the
  nearest Brazilian channel (outside the TV bands: the channel that last locked, remembered)
  and gets the one-seg segment at exactly 1.015873 MS/s whatever the receiver runs at (it needs
  about 0.52 MS/s of the receiver; the rate is only raised, never lowered: spec.md §6h).
* **Nothing on the channel**: after 4 s the status says "No ISDB-T signal on TV n"; the TV
  screen says that **n** scans every channel. TUIRadio never scans by itself: only **n** (or
  *Scan*) starts it, and n again stops it. If a scan finds nothing, it says a UHF TV antenna
  is needed (470–806 MHz).
* The **TV screen** takes the screen: the picture; beside it the
  service, now / next, the station's clock, a signal table (mode, guard, modulation, code
  rate, interleave, MER, frequency offset, bit errors before Viterbi, packets, Reed-Solomon
  corrections, picture size and count, sound format) and the **constellation**, under a strip
  of the spectrum and waterfall. **p** switches between it and the usual screen (the services and log stay in the decoder panel).
* **← / →** step the channels (TV 7–13 on VHF, 14–51 on UHF); **n** scans every channel
  (2 s each, up to 5 s more where there is a signal), lists what it found in the decoder
  panel and tunes to the best. **j / k** or a click choose the service.
* *Decoder ▾ > TV picture: pixel style* cycles half blocks (best colour), quadrants,
  Braille and dots (braille dots alone over the panel, dithered: the look of a fastfetch logo). *Save picture* keeps the frame shown as a PNG.
* The **Channels** tab lists the channels ("Brazil ISDB-Tb channels").
* Try it with no hardware: `bin/tuiradio --demo -f 473.143M --decoder isdbt`. The demo band
  has a one-seg station on channel 14: a test card with a clock and a moving ball, its
  service, network, programme guide and clock. It has no sound.

Antenna: a UHF TV antenna (an indoor one near a window will do for a strong station), the
most RF gain that does not light the overload lamp. One-seg needs roughly 5–8 dB of SNR
for QPSK 2/3, 12–14 dB for 16QAM.

## Channels

| Band | Channels | Centre |
|---|---|---|
| VHF high | 7–13 | 177 + 6 (n − 7) + 1/7 MHz |
| UHF | 14–51 | 473 + 6 (n − 14) + 1/7 MHz |

ISDB-T channels sit 1/7 MHz (142.857 kHz) above the 6 MHz raster. The one-seg segment is the
channel's centre. TUIRadio snaps the dial to a channel centre within 150 kHz.

## The receiver (`src/dtv/IsdbtRx`)

**Rate.** The segment's sample rate is 512/63 MHz ÷ 8 = 1.015873 MS/s. Its FFT has 256, 512
or 1024 points in modes 1, 2 and 3 (carrier spacing 3.968, 1.984, 0.992 kHz); the segment
uses 108, 216 or 432 carriers around DC. The front end (`src/decoders/IsdbtTv.cpp`) mixes
the channel to 0 Hz at the input rate, decimates by an integer from 4 MS/s, then resamples
(flat to 225 kHz, 60 dB down from 400 kHz).

**Acquisition.** The guard interval repeats the end of each symbol. Over about 0.26 s, the
correlation of the signal with itself one FFT length later is tried for every mode and guard
(1/4, 1/8, 1/16, 1/32). The peak gives the mode, the guard, the symbol timing, and the
frequency offset within half a carrier (from the correlation's phase).

**Whole-carrier offset.** The TMCC and AC carriers are DBPSK: from one symbol to the next,
their phase turns by 0 or π. For each candidate shift q, the receiver sums
|Σ Y(k) Y*(k) prev| over those carriers. The guard interval also turns the phase by
2πqNg/N per symbol, and that is removed per candidate. The best q is folded into the NCO.

**Pilot phase.** Scattered pilots sit on every 12th carrier and move 3 carriers a symbol,
which gives four phases. Their power, summed over symbols, picks the phase. A false choice is
caught later: TMCC frame sync must agree with it (symbol index mod 4).

**Tracking.**
* **Channel estimate.** The scattered pilots carry a known BPSK value from an 11-bit PRBS
  (x¹¹ + x² + 1). Divided by it, they give the channel every 12 carriers. Pilots from the
  last four symbols fill the three carriers in between. After removing the delay's phase
  slope, the estimate is interpolated across in frequency.
* **Residual frequency.** It comes from how the pilots' phase drifts from symbol to symbol.
* **Clock drift.** The delay is followed. When it drifts by a whole sample, the FFT window
  moves one sample, which follows sample-clock offsets of tens of ppm.
* **Quality.** MER is measured on the data carriers after equalisation.

**TMCC.** One DBPSK bit per symbol, 204 per frame. A frame starts with a 16-bit sync word,
w0 or w1 in alternate frames. The 102 information bits are protected by a (273,191)
difference-set cyclic code, shortened to (184,102). Frame lock needs the parity to check, or
the sync to agree with the pilot phase. The parameters of layer A are taken from it:
* modulation (DQPSK, QPSK, 16QAM, 64QAM);
* code rate (1/2 … 7/8);
* time interleave I = 0, 1, 2 or 4 in mode 3 (×2 in mode 2, ×4 in mode 1);
* segment count and the partial-reception flag.

**Data.** For one-seg, layer A is the central segment. The data path:
1. **Carrier randomisation is undone.** This is the per-mode intra-segment table; the
   tables were extracted by a script from gr-isdbt.
2. **Time de-interleaving:** a convolutional delay per carrier, (95 − mi mod 96)·I symbols.
3. **Soft demapping** with the bit order of ARIB STD-B31.
4. **Bit de-interleaving:** delays of 0 to 120 bits per lane.
5. **Depuncturing** (1/2, 2/3, 3/4, 5/6, 7/8).
6. **Viterbi** (K = 7, 171/133).
7. **Byte de-interleaving** (I = 12, M = 17).
8. **Energy dispersal** (1 + x¹⁴ + x¹⁵).
9. **Reed-Solomon RS(204,188)**, which corrects up to 8 bytes.

The FEC stage does not rely on how a transmitter lines up its frames. It searches the
puncturing phase, the byte alignment (the 0x47 sync bytes), the interleaver's branch and the
energy dispersal's phase, the last of these by Reed-Solomon succeeding. A packet RS cannot
correct is passed on with its transport_error_indicator set.

Not received: DQPSK layers (unused in Brazil), the full-seg layers B and C (that is phase 2),
and captions.

## The transport stream (`src/dtv/Ts`)

188-byte packets with continuity counters. PSI/SI sections are reassembled and their CRC-32
checked. The tables read:
* **PAT** and **PMT** (one-seg PMTs are on PIDs 0x1FC8–0x1FCF);
* **SDT:** service and provider names, ISO 8859-15 text, ARIB / ABNT escapes removed;
* **NIT:** the network name;
* **EIT present / following:** on PID 0x0012 or one-seg's 0x0027;
* **TOT / TDT:** the clock is MJD + BCD, local time, with TOT's local offset.

PES packets carry the PTS. The decoder shows a one-seg service with a picture. A service
whose PMT is not in the received layer (a full-seg service) is listed in the log as not in
the one-seg layer.

## The picture (`src/dtv/H264*`)

An H.264 **Baseline** decoder written from ITU-T H.264:
* **Stream and headers:** Annex B; SPS / PPS / slice headers; POC types 0, 1 and 2;
  cropping.
* **Macroblocks:** CAVLC; I and P slices; I_4x4, I_16x16 and I_PCM; every P partition down
  to 4x4, and P_Skip.
* **Prediction:** median and directional motion-vector prediction; quarter-pel luma and
  eighth-pel chroma motion compensation; several reference frames with list modification;
  explicit weighted prediction.
* **Transforms and filtering:** the 4x4 transforms and DC transforms; the deblocking filter.
* **References:** sliding window and MMCO 1–6; frame_num gaps.

It is **bit-exact**: the tests compare each decoded picture's MD5 with ffmpeg's on three x264
clips. These features are refused with a reason shown:
* CABAC;
* B, SP and SI slices;
* FMO;
* 8x8 transforms;
* interlace;
* chroma other than 4:2:0;
* more than 8 bits.

Redundant pictures are skipped. A damaged slice stops at its first bad macroblock. The
macroblocks no slice reached are copied from the previous picture, so reception errors show
as frozen patches.

## The sound (`src/dtv/Latm`)

One-seg sends AAC in **LATM / LOAS** (stream type 0x11):
* the AudioSyncStream: 0x2B7, then a 13-bit length;
* AudioMuxElements with the StreamMuxConfig in band, audioMuxVersion 0 or 1.

The parser hands the AudioSpecificConfig to the AAC decoder (a FAAD2 port, in
libtuiradio-codecs) and gives it the raw access units. HE-AAC v2 is often signalled
implicitly, and the decoder finds SBR and PS itself. ADTS (stream type 0x0F) works too.

## Timing

Pictures carry their access unit's PTS. The sound carries its PES's PTS, counted on by its
samples. The sound handed to the player leaves a clock: the PTS just past its last sample.
The player says how long that sound waits in its buffers and the sound card's queue. The
picture shown is the newest one whose PTS is at most clock − delay, and late ones are
skipped. With no sound (none for 2 s), pictures are paced by the IQ samples themselves,
which are real time, 0.3 s behind their arrival. A jump of more than 5 s resynchronises.

## Tests

`make bin/test_dtv && ./bin/test_dtv` (from the repository root; `h264`, `latm` or `tv` runs
one part):
* the FEC units;
* the TS / SI round trip;
* the one-seg chain through noise, frequency and clock offsets and echoes, in every mode,
  guard and modulation;
* the three H.264 clips, bit-exact;
* the two LATM clips, decoded to ffmpeg's length and level;
* **end to end:** a transport stream with a picture, HE-AAC v2 sound and the SI goes in real
  time through the modulator at 2.03 MS/s with noise, into the TV decoder. Every picture
  shown must be bit-exact.

`test_security_decoders` feeds the decoder hostile input:
* crafted parameter sets and LATM headers;
* mutations of the test card's H.264, of a multiplex and of LOAS;
* NaN IQ and impossible rates.

`test_ui_layout` shows the demo station's test card on the TV screen.

## Credits

The ISDB-T carrier tables were extracted by a script from **gr-isdbt** (GPL-3.0-or-later;
Federico Larroca and the ARTES group, Universidad de la República, Uruguay). Its source
also confirmed the bit and byte orders. The H.264 CAVLC tables were converted from
**h264bsd** (BSD), which was also read as a reference. No code of either is used. The test
clips were made once with x264 and ffmpeg (HE-AAC v2 with macOS's AudioToolbox encoder);
none of these is linked or needed to build.
