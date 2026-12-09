# DVB-T2 in TUIRadio

TUIRadio receives **DVB-T2** digital television (ETSI EN 302 755, T2-base, SISO), the
standard of the Netherlands (Digitenne), Germany, the UK and most of Europe. An 8 MHz channel
is decoded at exactly 64/7 MS/s (9.142857 MS/s) and needs about 8.8 MS/s of the receiver
(the 7.62 MHz signal and room for the filters), so it needs a **HackRF** (up to 20 MS/s) or an
**MSi2500 / SDRplay RSP1** (up to 10 MS/s) — an RTL-SDR tops out near 3 MS/s — locally or
through a TUIRadio network server. Whatever rate the receiver runs at, TUIRadio cuts the
channel out of it and hands the decoder exactly 9.142857 MS/s (the decoder input contract,
spec.md §6h). Everything below is TUIRadio's
own C++11 code: no libraries.

What you get today:

* the multiplex's **services**, sorted by their logical channel numbers, each marked TV or
  radio, its picture codec, and whether it is **encrypted**;
* **now / next** from the programme guide, the network name and the station's clock;
* the **picture** of a free-to-air service: HEVC (H.265) Main and Main 10 in HD, the codec
  of the Netherlands and Germany, and H.264; with the sound, in step with it;
* the **sound** of a free-to-air service (AAC / HE-AAC in LATM or ADTS, MPEG Layer II);
* the **signal**: FFT size, guard, pilot pattern, the PLP's modulation, code rate and FEC
  size, MER, carrier and clock offsets, LDPC iterations, FEC blocks, packets, and a
  constellation;
* **Record TS**: the whole multiplex into a `.ts` file.

The picture decoder is TUIRadio's own (`src/dtv/Hevc*`, see [The picture](#the-picture-hevc)).
A 1080p50 picture needs about one core; when the computer cannot keep up, it skips the
pictures nothing else is predicted from (the TV screen says "the computer is behind") and
the sound goes on.

```
IQ (9.14–20 MS/s) ─ mix the channel to 0 Hz ─ resample to 64/7 MS/s
  └ Dvbt2Rx: P1 search (C-A-B correlation) ─ timing, coarse frequency, FFT size
             ─ guard and fine frequency from P2's cyclic prefix
             ─ P2: channel from its pilots ─ L1-pre (BPSK) ─ L1-post (BCH, LDPC, CRC-32)
             ─ data symbols: resample (clock error) ─ derotate ─ FFT
               ─ channel from the scattered pilots (time, then frequency)
               ─ common phase from the continual pilots ─ frequency de-interleave
             ─ at the frame's end, the PLP: time and cell de-interleave
               ─ soft demap (rotated constellations: Q delay undone) ─ bit de-interleave
               ─ LDPC (layered min-sum, worker threads) ─ BCH ─ BB descramble
               ─ BB frames to 188-byte TS packets (normal / high-efficiency mode, DNP)
  └ TsDemux: PAT, PMT, SDT, NIT (logical channel numbers), EIT now / next, TDT / TOT,
             CA descriptors and scrambling bits ─ PES
       └ LATM / ADTS ─ AAC / HE-AAC v2, or MPEG Layer II ─ sound
       └ HEVC (or H.264), on its own thread ─ RGB, at most 640 wide ─ shown at its PTS
         against the sound's clock
  └ Dvbt2Decoder: service choice (free-to-air with sound first), status, log, Record TS
```

## Using it

* **Decoder ▾ > DVB-T2 TV (Europe: Netherlands, Germany, UK ...)**, or
  `--decoder dvbt2` (also `dvb-t2`, `t2`). It tunes to the nearest European channel, or,
  when the dial is outside the TV bands, to the channel that last locked (remembered;
  channel 21, 474 MHz, the first time). **The receiver's rate:** kept when it is already
  8.8 MS/s or more (a HackRF at 20 MS/s keeps its 20 MHz view; only the channel is read);
  raised when it is lower, to exactly 9.142857 MS/s when the receiver can run it (a HackRF,
  an MSi: then nothing is resampled at all), else to the next rate it can run. The baseband
  filter is set to hold the channel, and the stick's clock error, measured by the decoder,
  is corrected before the decoder sees the samples.
* **A receiver too slow for it** (an RTL-SDR tops out near 3 MS/s): if a HackRF is plugged
  in, a dialog offers to switch to it; otherwise a message says DVB-T2 needs about 9 million
  samples a second, such as a HackRF One. The status says the same.
* **Nothing on the channel**: after 4 s the status says "No DVB-T2 signal on TV n"; the TV
  screen says that **n** scans every channel. TUIRadio never scans by itself: only **n** (or
  *Scan*) starts it, and n again stops it. If a scan finds nothing, it says a UHF TV antenna
  is needed (470–790 MHz).
* The **TV screen** takes the screen, the spectrum and waterfall kept as a strip above it: the
  **picture**, the service with its channel number, now / next, the station's clock,
  "Encrypted (CA)" for pay services, the picture codec and size, the signal table and the
  constellation. **p** switches between it and the usual
  screen. In the usual screen the picture stays in sight in a **small TV panel** beside the
  services (or, with no picture, why there is none).
* **The channel follows the dial**: tuned by hand anywhere inside a channel, the TV title and
  the channels list (marked ▸ and selected) still say which channel it is.
* **← / →** step the channels; **n** scans them all; **j / k** or a click in the decoder
  panel choose the service. Encrypted services are listed and marked but give no sound.
* *Decoder ▾ > Record TS* writes the transport stream to a numbered `.ts` file in the
  Recorder's folder (the status bar shows `REC TS n MB`); again to stop. Changing decoder
  or turning it off stops it too.
* Over the network: `bin/tuiradio --tcp HOST:1234 --decoder dvbt2`. The link must carry
  about 18 MB/s (9.14 MS/s of 8-bit IQ): wired Gigabit Ethernet at both ends. Over Wi-Fi
  the server drops blocks and the receiver keeps losing the frame; the frames that do
  decode still give the services, the programme guide and short pieces of sound (an audio
  PES broken by a lost packet keeps its whole AAC frames, see below).

Antenna: a UHF TV antenna. 256QAM 3/5 (Digitenne) needs about 21 dB of MER; the receiver
reports its MER in the signal table.

The demo band has no DVB-T2 multiplex (it runs at one rate, 2.048 MS/s); there the decoder
says the rate it needs.

**Try it with no hardware:** `make tools` builds `bin/dvbt2-testfile`, which writes a test
multiplex as a raw IQ file (18 MB a second; 20 s by default):

```bash
bin/dvbt2-testfile dvbt2-test-570M.cu8 20
bin/tuiradio --file dvbt2-test-570M.cu8 --center 570M -f 570M -r 9.142857 --decoder dvbt2
```

It holds "Digitenne (test)" on channel 33: NPO 1 (LCN 1, TV, HE-AAC v2 music), Radio Test
(LCN 2, AAC-LC) and Betaal Radio (LCN 42, scrambled: shown as encrypted, no sound), with
now / next, the network name and the clock. 8K, guard 1/8, PP7, 64QAM 2/3 at 30 dB SNR:
lighter than the real Digitenne, so it plays in real time. The file is a whole number of
T2 frames and loops; j / k change the service. (Run it from the TUIRadio folder: it takes
its sound from `tests/data/dtv`.)

## Channels

| Band | Channels | Centre | Width |
|---|---|---|---|
| VHF III | 5–12 | 177.5 + 7 (n − 5) MHz | 7 MHz |
| UHF | 21–48 | 306 + 8 n MHz | 8 MHz |

The **Channels** tab lists them ("Europe TV channels (VHF 5-12, UHF 21-48)"). The receiver
handles 8 MHz channels; the front end centres the dial's channel.

## The receiver (`src/dtv/Dvbt2Rx`)

**P1.** The 1K P1 symbol is found by its C-A-B structure (the prefix and suffix are the main
part shifted by one carrier); the correlation's peak gives the timing and the fractional
frequency offset, and the position of its 384 carriers the whole-bin offset. S1 / S2 give
the FFT size (1K–32K), SISO, and whether FEFs are present. MISO, T2-Lite and FEF content are
refused or skipped, with a reason in the status.

**Guard and fine frequency.** P1 names the guard group only for 8K and 32K. Every guard the
FFT size allows is tried on the first P2 symbol's cyclic prefix; the best correlation gives
the guard and the fine frequency.

**The clock.** A HackRF's tuner and ADC share one crystal, so the sample clock is off by
the same ratio as the carrier: ρ = 1 − offset / RF. Each symbol is resampled by ρ from the
first frame (a 32K symbol is 3.6 ms; 12 ppm uncorrected leaves the edge carriers at 7 dB
MER), then ρ is refined from the frame-to-frame drift of P1. DC is removed before the
derotation and the carriers on the receiver's own DC are erased.

**The channel.** P2 symbols are equalised from their dense pilots. Data symbols use the
scattered pilots (PP1–PP8) of the last Dy symbols, interpolated in time and then in
frequency, with the common phase tracked by the continual pilots. Each pilot carrier's estimate is
averaged over time, with the common phase and the phase slope across the carriers tracked
alongside it so a clock error does not smear the average (the decoding threshold for 256QAM
3/5 down from about 19.9 to 19.1 dB). Cells are divided as
Y·conj(H)/|H|², with |H|² kept as the cell's reliability for the demapper.

**L1.** L1-pre: 1840 BPSK cells, 16K LDPC 1/4 shortened and punctured, BCH, CRC-32: it
gives the guard, pilot pattern, number of data symbols, PAPR mode and the size and
modulation of L1-post. L1-post (BPSK to 64QAM) gives the PLPs: id, type, modulation, code
rate, FEC size, rotation, time interleaving, start and number of blocks.

**The PLP.** Time de-interleaving (TI blocks within a frame), cell de-interleaving (the
PRBS shift per FEC block), soft demapping of QPSK–256QAM from a lookup table (rotated
constellations: the Q component's delay undone first), the column-twist bit
de-interleaver and demux. Type-2 PLPs (sub-slices) and PLPs interleaved over several frames
are refused with a reason.

**FEC (`src/dtv/Dvbt2Fec`).** LDPC for 64800 and 16200 bits at every T2 code rate:
quasi-cyclic layered normalised min-sum over 360-lane layers (each edge stored as its group,
shift and position), with the helpers written so the compiler vectorises them (1.2 ns per
edge-iteration on an M-series core). Decoding stops when the syndrome is clean, or earlier
when only a few checks fail and BCH accepts the result. BCH corrects 12 errors (10 or 12
for 16K), with a byte-at-a-time remainder. A worker pool (about half the cores) decodes up
to two frames behind the demodulator, frames coming back in order; `setWorkers(1)` decodes
inline.

**BB frames to TS.** The BBHEADER's CRC-8 and mode (normal or high-efficiency), DFL and
SYNCD; null packets deleted by the transmitter (DNP) put back; sync bytes and, in normal
mode, the per-packet CRC-8 checked.

Speed (MacBook, simulated Digitenne multiplex, 32K 256QAM 3/5 at 21 dB): about 0.93× real
time with the worker pool, 0.45× at 40 dB, where LDPC converges in one or two iterations.

## The picture (HEVC)

`src/dtv/Hevc.h` is an H.265 / HEVC decoder (ITU-T H.265), Main and Main 10 profiles, 4:2:0,
up to 8192x4352:

* **Bitstream**: Annex B, VPS / SPS / PPS (scaling lists, VUI colour), slice headers with
  short- and long-term reference picture sets, weighted prediction, entry points.
* **Slice data**: CABAC; coding quadtree, PCM, lossless (transquant bypass) and
  transform-skip blocks, residuals with sign hiding; intra (35 modes, filtering, constrained
  intra), inter (merge, AMVP, temporal motion vectors, 8-tap luma / 4-tap chroma, weighted
  bi-prediction); dequantisation with scaling lists and the 4–32 point inverse transforms.
* **Tiles and wavefronts** (WPP), slices and dependent slice segments; tiles are decoded
  in parallel on up to two threads (Digitenne's HD services use tiles).
* **Filters**: deblocking and SAO, with the slice and tile boundary rules.
* **Pictures**: POC, the decoded picture buffer with bumping (C.5.2), output in display
  order with its PTS, cropped. Open GOPs: RASL pictures of a CRA it starts at are skipped.
* **Broken streams**: a slice that fails is concealed from the nearest picture, a missing
  reference is made up, and decoding starts again at the next random access point. Every
  size, count and index from the stream is checked before it is used.
* **Keeping up**: `setSkipNonReference(true)` skips the non-reference pictures of the
  highest temporal sub-layer (Digitenne: about half of them), and every picture it does
  show is right.

`Dvbt2Tv` feeds the video PES to a worker thread, converts each picture to RGB (BT.709 or
601, limited or full range, scaled to at most 640 wide) and hands it to the TV screen when
its PTS is due against the sound. More than 40 pictures waiting turns skipping on (off
again below 8); more than 400 starts over at the next random access point.

Speed (Apple M2, one core, the NPO 1 recording, 1080p50 with tiles): 84–88 pictures a
second.

## The transport stream (`src/dtv/Ts`)

The same `TsDemux` as ISDB-T, with a DVB mode (`setDvb(true)`):

* **Text**, EN 300 468 Annex A: no selector means ISO 6937 (diacritics before their letter,
  0xA4 the euro sign); selectors pick ISO 8859-5…15 (8859-9 and 8859-15 mapped), UTF-8
  (0x15) or UCS-2.
* **Logical channel numbers** (descriptor 0x83 in the NIT), applied to the services.
* **Encrypted** services: CA descriptors in the PMT (programme or stream level),
  free_CA_mode in the SDT, and the packets' scrambling bits.
* **Stream kinds**: HEVC, H.264, MPEG-2 video, AAC (ADTS / LATM), MPEG audio, and AC-3 /
  E-AC-3 / subtitles / teletext from the descriptors of private streams.

## Tested live

On a HackRF in the Netherlands (through a TUIRadio network server), five Digitenne
multiplexes: 32K, GI 1/8, PP2, one PLP of 256QAM 3/5 rotated, 64K FEC, high-efficiency
mode. Locked with MER around 24 dB; L1, LDPC and BCH clean; the transport stream decoded
with its SI. 570 MHz (channel 33) is free-to-air: NPO 1, 2, 3, NPO 1 Extra, Omroep Brabant,
L1 and the NPO radio stations, HEVC video and LATM AAC sound. 642 and 554 MHz carry
encrypted services, shown as such.

Sound, live over Wi-Fi (2026-12-06, about 30% of the samples arriving, in bursts of about
0.4 s): AAC from all 15 audio streams of 570 MHz decoded (48 kHz stereo, at most one bad
frame per stream, the ones cut at the gaps); the decoder played NPO 1 ("Buitenhof") from
the broken stream. An audio PES there is about 4.6 kB (25 packets, 0.38 s), so the decoder
subscribes its audio with `TsDemux::subscribe(pid, true)`: a PES broken by a lost packet
still comes, its intact start flagged `Pes::partial`, and the decoder keeps its whole
frames and drops the cut one (`LatmParser::dropPending`). Before this, one lost packet
cost the whole PES.

Picture, live (2026-12-06, the HackRF at 570 MHz, NPO 1, 1080p50 HEVC with tiles): the
picture shown in step with the sound. A 30 s recording of the same multiplex, decoded by
TUIRadio and by FFmpeg (used once, offline, only to check: not part of TUIRadio): 1170 of
1405 pictures identical. Every difference starts at a picture the reception broke (lost
packets) and ends at the next random access point (about 0.5 s later); there the two
decoders hide the damage differently. On that computer, with three of its eight cores
busy with other work, the decoder skipped about 40% of the pictures to keep up.

Packet bursts (fixed 2026-12-06): the receiver lost packets at a good MER (23–24 dB), a
burst every few seconds. A recorded replay showed whole groups of FEC blocks failing at
small dips in the channel: each pilot's raw, noisy value was the channel estimate, costing
about 1.4 dB of a 2–3 dB margin. The pilots are now averaged over time (see *The channel*).
Live afterwards: 75 s on 570 MHz, 1.45 million packets, no continuity errors, no timing
losses, MER 24.4 dB.

## When the computer cannot keep up

A 32K 256QAM multiplex with an HD picture needs about two cores. When it does not get them,
the Radio's IQ queue grows; before, every dropped block broke a frame, the broken frame's
183 FEC blocks each ran the full 30 LDPC iterations (as much work as 15 good frames), and
the receiver fell further behind and never came back. Now:

* **LDPC gives up on garbage**: it stops once the failing checks stop falling (about 6
  iterations on noise), so a broken frame costs about what a good one does.
* **After a lost frame** the search starts just after the frame it lost (a dropped block
  makes the next one come early): one dropped block costs one frame.
* **Overload stages**, from how long each IQ block waited in the queue:
  1. 0.25 s behind (or above 90% of real time): skip the pictures nothing refers to;
  2. 0.5 s: pause the picture (the sound goes on);
  3. 0.8 s: LDPC at most 12 iterations;
  4. 1.2 s: throw IQ away until less than 0.2 s behind, then relock at the next P1,
     keeping the frequency offset, clock and frame shape (a quick relock, not a search).

  Each 3 s caught up steps back one stage. The log and a **Computer** row on the TV screen
  say what it is doing. Live, with 12 busy loops on 8 cores for 25 s: no samples dropped by
  the Radio, the stages came and went, the picture came back, no packet errors after.
* **Clipping**: an IQ that clips (a preamp, or too much gain) shows a row "Gain: too high …
  lower it (g)". With a strong antenna and an amplifier, lower the HackRF's LNA / VGA gain
  and switch its own amp off. A higher sample rate does not help: everything is resampled
  to 64/7 MS/s, so 20 MS/s only costs more work.

### What it costs (2026-12-07)

On an M2, a 32K 256QAM 3/5 multiplex: the receiver about 1.2 cores of signal-time on a
good signal (LDPC and BCH about half of it, then the FFT, resampler and demapper), the HD
picture about a quarter of a core more. Near the cliff the cost climbs fast: every block
runs many more LDPC iterations, so a weak signal costs several times a strong one. The
FEC tries BCH as soon as few checks fail and stops a block that has stalled, which saves
about a fifth there; **set the gain so the MER is well clear of the cliff** (here gain 40
instead of 30 took the receiver from 30 LDPC iterations a block to 2).

## Tests

`./bin/test_dtv hevc` (the picture decoder):

* **Clips** in `tests/data/dtv/hevc-*.265` (176x144, made once with x265), each picture's
  MD5 checked against the one FFmpeg gave (the `.md5` files): intra only; P / B; a B
  pyramid; weighted prediction, AMP, scaling lists, transform skip, lossless blocks; several
  slices; open GOP; no WPP and 16 / 32 CTBs; Main 10. Each on one and on two threads.
* **Skipping**: with `setSkipNonReference`, fewer pictures, every one identical.
* **Joining mid-stream**, 60 damaged copies, noise, and the RGB conversion.

`./bin/test_dtv t2`, the receiver (also part of `make test`):

* **FEC**: every code rate at both sizes encodes to codewords and decodes bit-exact through
  noise; BCH corrects t errors and never passes t + 2 off as the original.
* **Interleavers**: frequency (1K–32K, even and odd symbols), cell and bit interleavers are
  permutations.
* **L1 and BB headers**: round trips; a flipped bit refused by its CRC.
* **SI**: ISO 6937, UTF-8 and 8859-9 text; LCNs; encrypted services by SDT, PMT and packets;
  HEVC, AC-3 and subtitles named.
* **The chain** through `Dvbt2Tx` (a test modulator), a channel model (noise, carrier
  offset, clock error, echo) and `Dvbt2Rx`, numbered packets back in order with none bad:
  8K 1/16 PP7 64QAM 2/3 rotated with an echo and 5 ppm; 2K QPSK 1/2 at 8 dB; 16K 19/128
  16QAM 3/4 at 20 dB and −12 ppm; 32K 1/8 PP2 256QAM 3/5 (Digitenne's) at 24 dB with an echo.
* **The decoder end to end**: a multiplex with a free service (HE-AAC v2 LATM, LCN 1, and
  an HEVC clip as its picture) and an encrypted radio service (LCN 42), through the
  modulator at 570 MHz: services by channel number, the free one chosen, now / next, the
  clock, 2.1 s of sound at the right level, the pictures shown at their PTS, the encrypted
  one refused, a too-low rate refused.
* **Lost packets**: a broken audio PES comes as its intact start flagged partial (other
  PIDs drop it); LATM PES cut mid-frame keep every whole frame, none failing.

`test_security_decoders` sends hostile L1-pre and L1-post (impossible sizes and starts,
reserved values, 255 PLPs), random BB headers, random Annex A text and NaN IQ; and to the
HEVC decoder, garbage slices with tiles, WPP and wild entry points (one and four threads),
refused sizes, bit depths and tile layouts, and 300 mutated clips.
`test_ui_layout` checks the TV screen's title, the rate message and channel stepping, and
Record TS on the demo's ISDB-T station. All of it is clean under ASan and UBSan.

## Credits

The tables (LDPC parity addresses, P1 patterns, pilot positions, interleaver permutations,
L1 puncturing) were extracted by a script (`tools/dvbt2-tables.py`) from **GNU Radio
gr-dtv** (GPL-3.0-or-later; Ron Economos and the GNU Radio project) and checked against
ETSI EN 302 755. No gr-dtv code is used.

The HEVC decoder is written from ITU-T H.265. Its test clips were made once with **x265**
and their MD5s taken with **FFmpeg**; neither is used by TUIRadio or needed to build or
test it. (One difference found: in a lossless block FFmpeg's SAO changes a chroma column
that H.265 8.7.3 leaves alone; TUIRadio follows the standard, and that clip is not among
the tests.)
