# TUIRadio — Specification (SDD), v0.16.0

**What it is.** TUIRadio (`tuiradio`) is a software-defined radio receiver for the **text terminal on Linux and
macOS**, in C++11. It began as a port of OFFgrid-SDR, the single-file browser receiver by diddy-boy, and became its
own project (D27); the code it takes from OFFgrid-SDR is credited file by file. It drives an RTL-SDR stick through **its own driver** (no librtlsdr, no
libusb), demodulates in software, plays the sound, and shows a full keyboard-and-mouse interface (big frequency,
mode buttons, lights, S-meter, spectrum, waterfall, band list, controls, RDS, status) drawn with the
**Graphicx** library (github.com/solariun/Graphicx), which was extended for this port with a pixel canvas, a cell
painter and a widget toolkit (§9). It builds into **one binary with no third-party libraries**: fully static on
Linux, OS libraries only on macOS (§0.2 D6).

**Status (2026-11-29): v0.7.0 — the interface is composed entirely from Graphicx v1.0.0 (D30), and the program, its
decoders and codecs passed a security review with fuzzing (D31); phases 1–5 committed earlier.** Phase 5 adds
DAB/DAB+ and DRM with their sound (a new codec library: AAC and MP2), AUTO, the Signal Monitor, the clean-up filters
with the RNNoise voice cleaner, peak hold and new-signal alerts, the likely-bands guide, the band survey, IQ history
with replay and saving, spectrum snapshots, setup, backup/restore, the upconverter and SDRconnect (SDRplay)
(§6d). **Live:** DAB+ from a real multiplex with sound (E40). Phase 4 adds ACARS, VDL2, AIS, FT8, FT4, WSPR, offline callsign/locator tools, the Heard list, a decoder thread (D18) and `--locator`. **First live data decode:** VDL2 from a real aircraft (E33).
Phase 3 adds weather fax, SSTV, time signals with the clock correction, AX.25/APRS (on Gustavo's AX25Toolkit, brought
forward from phase 4 at his request), PNG pictures, and full mouse use (D14). Phase 2 adds
six decoders (CW, RTTY, PSK31/63/125, NAVTEX, DSC, Hellschreiber), memories, frequency labels, a logbook, a settings
file, scanning and frequency calibration, and splits the code into four reusable static libraries (D11). Built: the USB layer (Linux
usbfs, macOS IOKit), the RTL-SDR driver (RTL2832U + R820T/R820T2/R828D, Blog V4 inputs), the DSP chain (WFM stereo
+ RDS, NFM, AM, SAM, USB, LSB, CW; spectrum; demo band), sound out (macOS AudioQueue, Linux ALSA ioctls or a
pipe), the sources (stick, rtl_tcp, IQ file, demo), the engine, the terminal interface, WAV recording and the
headless mode. Measured on macOS with a **Nooelec NESDR SMArt v5 (R820T)**: 2.048 MS/s sustained, 0 drops,
0 sound gaps in 20 s, two live FM stations decoded in stereo with RDS (§10). **Not verified:** any Linux build
(no Linux machine or cross-compiler was available; the Linux files were only syntax-checked against stub
headers, P1), the R828D / Blog V4 tuner on hardware (P3), rtl_tcp against a real server (P5).

This file is normative: every change to behaviour, API, file layout or tests is recorded here first. Where this
file and the code disagree, the disagreement is a defect to be resolved here first.

**Repository:** github.com/solariun/TUIRadio (D27; phases 1–5 were developed in github.com/solariun/offgrid-sdr
and moved here with their history). **Author:** Gustavo Campos. **License:** GPL-3.0-or-later (D3).

### Changelog

| Date | Change |
|---|---|
| 2026-12-06 | **`tools/dvbt2-testfile`: a DVB-T2 multiplex as an IQ file, to try the decoder with no hardware.** (The user has no wired network to m4; Wi-Fi carries a third of 9.14 MS/s.) `bin/dvbt2-testfile [OUT.cu8 [SECONDS [DATA_DIR]]]` (`make tools`): `Dvbt2Tx` + `TsMux` as test_dtv's end-to-end test; "Digitenne (test)", tsid 0x0906: NPO 1 (LCN 1, HEVC TV named, HE-AAC v2 looped), Radio Test (LCN 2, AAC-LC), Betaal Radio (LCN 42, scrambled packets, free_CA_mode), EIT now / next from the hour of making, NIT name and LCNs, TOT +60 min; 8K 1/8 PP7, one PLP 64QAM 2/3 (10 FEC blocks a frame), RMS 28 of 127.5, 30 dB SNR; unsigned 8-bit IQ at 64/7 MS/s, a whole number of T2 frames (loops seamlessly); write errors reported. Checked: a 20 s file plays in `bin/tuiradio --file … --center 570M -f 570M -r 9.142857 --decoder dvbt2` (lock on the first frame, never lost; NPO 1 sound, the three services, now / next, station clock); decoded offline, 19.4 s of sound from 20 s. Docs: docs/DVB-T2.md ("Try it with no hardware"), README (make tools, tools/). |
| 2026-12-06 | **DVB-T2 live over Wi-Fi: sound from a broken stream; the Settings rate row.** ("m4 is on Ethernet now, test it live"; this Mac still on Wi-Fi: ~3 MS/s of 9.14 arrive, m4's queue gapless for ~0.4 s.) Live on 570 MHz: P1 / L1 / TS lock in each burst, the services and EIT; AAC from all 15 audio PIDs decoded from the gap-free runs (48 kHz stereo, real programme). The app played nothing: one lost packet dropped the whole audio PES (~4.6 kB, 0.38 s). Now `TsDemux::subscribe(pid, partial)`: on a continuity error the open PES of such a PID goes to the handler with its intact start, `Pes::partial` set (`TsStats::partialPes`); `LatmParser::dropPending()` forgets the cut frame, keeping the configuration; Dvbt2Tv and IsdbtTv subscribe their audio that way and drop the cut frame (LATM, ADTS, MPEG audio). Replaying the live bursts: NPO 1 sound where there was none. Ui: the Settings *Sample rate* row is rebuilt when the running rate is not in its list (it showed 2.032 MS/s while DVB-T2 ran at 9.143 on a network receiver); rate matching within 1 Hz. Tests: test_dtv (a lost packet: partial start for the flagged PID only; LATM PES cut mid-frame: every whole frame, no failures). Docs: docs/DVB-T2.md. |
| 2026-12-06 | **Digital TV, phase 2, part 3: the DVB-T2 decoder, SI for DVB, the TV screen for both standards, Record TS, tests, docs.** New decoder **`dec::Kind::Dvbt2`** ("DVBT2"; also DVB-T2, T2), `src/decoders/Dvbt2Tv.h/.cpp`: IQ at 9.14–20.1 MS/s (refused below: "DVB-T2 needs about 9.14 MS/s (64/7 MHz): a HackRF") mixed and resampled to 64/7 MS/s into `Dvbt2Rx` (the clock ratio from the RF), TS into `TsDemux` in DVB mode; services sorted by LCN (label "LCN name", detail "TV, HEVC, encrypted: event"); the choice prefers a free-to-air service with playable sound; sound from LATM / ADTS AAC (`codec::AacDecoder`) or MPEG Layer II; "Playing NPO 1 (channel 1); picture HEVC: decoded in the HEVC phase" once the SDT names it; `tv()` with signal rows (Frame, PLP, MER, Offset, LDPC, FEC blocks, Packets); `setWorkers` (0 = about half the cores), `setKeepTs` / `takeTs`; `dvbtChannels()` (VHF 5–12 at 177.5 + 7 (n − 5) MHz, UHF 21–48 at 306 + 8n MHz). `TvInfo` generalised (standard, signal rows, LCN, encrypted). Ts: EN 300 468 Annex A text (ISO 6937 default with diacritic composition and the euro sign; 8859-9 and 8859-15 mapped; UTF-8, UCS-2), NIT LCN descriptor 0x83, SDT free_CA_mode, CA descriptors at programme and stream level, scrambling bits, DVB stream naming (HEVC, AC-3, E-AC-3, subtitles, teletext); `TsMux::SdtEntry::freeCa`. App: DecoderPlan (WFM, centred on the dial), Channels ("Europe TV channels (VHF 5-12, UHF 21-48)"), Radio (IQ and sound; TvInfo twice a second; **Record TS**: `startTsRecording` / `stopTsRecording` / `tsRecording` / `tsRecordedMegabytes`, the decoder's TS for ISDB-T or DVB-T2 written as it comes, ends on a write error or when the decoder stops or changes), Ui (starting DVB-T2 sets 9.142857 MS/s and tunes to the nearest channel, channel 21 outside the bands; ← / →, n scan, P, j / k as for ISDB-T; the menu "DVB-T2 TV (Europe: Netherlands, Germany, UK ...)"; the TV screen shared: title with LCN and "(encrypted)", the encrypted message, the signal rows; *Decoder ▾ > Record TS* into the Recorder's folder as numbered `.ts`, status `REC TS n MB`). Receiver fixes found by the tests: the guard candidates follow EN 302 755 tables 8 and 17 (P1 names the guard group only for 8K and 32K; 16K with 19/128 lost the frame after the first); the MER sample's cell-shift index past 63. Test modulator: `TxConfig::tamper` (L1-pre / L1-post) and `tamperBb` hooks. Debug prints removed. Tests: test_dtv `t2` part (25 checks: FEC at every rate and size, BCH t / t + 2, interleaver permutations, L1 and BB round trips, Annex A text, LCN / CA / stream kinds, four chains 2K–32K QPSK–256QAM with offsets, ±12 ppm, echoes and noise to 8 dB, the decoder end to end at 570 MHz with an FTA HE-AAC v2 service and an encrypted radio service); test_security_decoders DVB-T2 section (24 frames of hostile L1 and BB headers, 2000 random BB headers, 3000 random Annex A strings, NaN IQ and impossible rates); test_ui_layout (DVB-T2 screen title, the rate message on the demo band, channel stepping; Record TS on the demo's ISDB-T station: whole 188-byte packets, status, stop). `make test` passes; test_dtv t2 and test_security_decoders clean under ASan + UBSan (the AUTO VARA layout check, which runs before the TV checks, is timing-sensitive: it failed in 3 of 9 runs, while the sanitizer builds loaded the CPU). Docs: docs/DVB-T2.md, README (decoders table, keys, libtuiradio-dtv, credits for gr-dtv), src/dtv/README.md, src/decoders/README.md (DVB-T2's LDPC threads, the one exception to "no threads"). Live sound on m4 waits for wired Ethernet (Wi-Fi carries ~3.3 MS/s of the 9.14 needed). |
| 2026-12-06 | **Digital TV, phase 2, part 2: the DVB-T2 receiver and its speed; the transport stream live from m4.** `src/dtv/Dvbt2Tx.h/.cpp` (test modulator: TS → BB frames, normal / high-efficiency mode → BCH + LDPC → bit interleaving → rotated constellations → cell and time interleaving → P1, P2 with L1, data and frame-closing symbols, dummy cells → frequency interleaving, pilots, IFFT, guard). `src/dtv/Dvbt2Rx.h/.cpp`: P1 by C-A-B correlation (twiddles from a table), guard and fine frequency from P2's prefix, the clock ratio ρ = 1 − offset / RF (one crystal on the HackRF) then refined P1 to P1, DC removed before derotation and the receiver's DC carriers erased, phasor recursion instead of per-sample sin / cos, P2 and scattered-pilot channel estimates with continual-pilot phase, cells as Y·conj(H)/|H|², L1-pre / L1-post, PLP time / cell de-interleaving, PAM soft demapping from a 4096-bin table, bit de-interleaving, BB frames to TS with DNP and CRC-8. Speed: LDPC rewritten as quasi-cyclic layered min-sum over 360-lane layers (edges as group / shift / skip0, parity twisted, delta updates; `noinline` + `__restrict` helpers and select-based min so they vectorise: 1.19 ns per edge-iteration, from 2.3); early accept when ≤ 24 checks fail and BCH agrees; BCH remainder a byte at a time; a persistent FEC worker pool two frames behind the demodulator, frames in order, `flush()`. Simulated Digitenne (32K 256QAM 3/5): 0.93× real time at 21 dB, 0.45× at 40 dB; bit-exact at 21 dB, 7 of 549 blocks lost at 20, nothing at 19. Live on m4 (fresh connections give ~0.75 s gapless bursts over Wi-Fi): MER ~24 dB, TS with valid sync and SI from five multiplexes; 570 MHz (tsid 2310) free-to-air (NPO 1 / 2 / 3, NPO 1 Extra, Omroep Brabant, L1, NPO radio; HEVC 0x24, LATM 0x11 "dut"), 642 and 554 MHz encrypted. |
| 2026-12-06 | **Digital TV, phase 2 (DVB-T2 first), part 1: FEC, frame model, L1; live signalling from m4** ("Go on to phase 2 … test with remote hackrf"; the user chose DVB-T2 first, Netherlands). `tools/dvbt2-tables.py` extracts the standard's tables (LDPC addresses, P1 patterns, pilot positions, interleaver permutations, L1 puncturing) from GNU Radio gr-dtv (GPL-3.0-or-later, numbers only) into `src/dtv/Dvbt2Tables.h/.cpp`. `src/dtv/Dvbt2Fec.h/.cpp`: BCH (generator from the minimal polynomials, Berlekamp-Massey + Chien) and LDPC (all T2 rates, 64800 and 16200; layered normalised min-sum with early stop) with encoders. `src/dtv/Dvbt2.h/.cpp`: frame shapes and cell counts (checked against the standard's tables for 114 configurations), carrier maps and pilot references for P2 / data / frame-closing symbols, the P1 symbol, the frequency / cell / bit interleavers, constellations with rotation, L1-pre / L1-post fields, coding, shortening and puncturing (round trips at BPSK…64QAM). Live on m4 (642 MHz): P1 found, L1-pre and L1-post decode with good CRCs (32K, GI 1/8, PP2, one PLP 256QAM 3/5 rotated, 64K); the HackRF's 12 ppm clock error must be resampled out (32K edge carriers fall to 7 dB MER otherwise), after which MER is 22 dB. The network link to m4 carries only ~3.5 MS/s, so continuous T2 reception over it is not possible. No receiver class, decoder or UI yet. |
| 2026-12-06 | **Digital TV, phase 1, part 4: the TV screen, channels, scan, the demo station, docs** ("Yes, continue" to going on to the TV page, scan and signal info). Ui.cpp (Graphicx widgets only): with ISDB-T on, the spectrum and waterfall give way to the **TV screen** (store `tv_screen`; **P** / *Decoder ▾ > TV picture* swaps it with the usual one): the picture in an `ImageView` (half blocks, quadrants or Braille: *Decoder ▾ > TV picture: pixel style*, store `tv_pixels`), beside it the service, now / next (local times), the station's clock, a refusal if any, a signal table (mode and guard, layer A modulation / code rate / interleave, MER, offset, BER before Viterbi, packets ok / bad, RS bytes fixed, picture size and count, sound format) and the constellation (`Scatter`); the panel title "TV n · frequency · service · network". Starting ISDB-T tunes to the nearest channel (channel 14 when none is near) and sets 2.031746 MS/s when the rate is outside 1.05–20 MS/s (added to the RTL-SDR and HackRF rate lists); ← / → step the channels; **n** scans TV 7–51 (2 s a channel, up to 5 s more for a lock, 1.5 s for the names), lists what it found and tunes to the best MER; *Save picture* includes the TV picture. Demo band: a one-seg station on channel 14 (473.143 MHz; `dtv::IsdbtDemoStation`: an I_PCM H.264 test card at 320x240 with bars, a ramp, "TUIRADIO TV", the clock and a moving ball, IDR every 40 pictures; PAT / PMT / SDT / NIT / EIT now-next / TOT, no sound; mode 3, 1/8, 16QAM 2/3) made while the stick has it in view; `dsp::DemoSource::keepClear(lo, hi)` keeps the generic AM / SSB / NFM grid out of its 6 MHz (two of its stations sat inside the segment: MER 6–10 dB, 7 % of packets lost). H.264: a slice before its parameter sets (joining mid-stream) waits quietly instead of being reported as a refusal, and a decoded picture clears an earlier refusal. Makefile: `LIBS` lists libtuiradio-dtv once. Tests: test_ui_layout shows the demo's test card on the TV screen (the card's yellow and magenta bars counted by cell colour), the title, network, modulation, MER, constellation and clock, P both ways, decoder off; test_security_decoders gains a DTV section (a 4096x4096 picture, refused sizes / crops / scaling matrices, 300 mutated test-card streams, 400 mutated multiplexes, crafted and 300 mutated LATM streams, NaN IQ and impossible rates); test_dtv and test_security_decoders clean under ASan + UBSan. Docs: docs/ISDB-T.md (the whole chain, channels, use, tests, credits), README (decoders table, demo list, keys, the libtuiradio-dtv library, credits for gr-isdbt and h264bsd), src/decoders/README.md. |
| 2026-12-06 | **Digital TV, phase 1, part 3: sound, the ISDB-T decoder and its timing** ("Yes, continue" to going on to the LATM/AAC sound and the ISDB-T decoder). `src/dtv/Latm.h/.cpp`: `LatmParser` (LOAS sync with confirmation by the next frame; AudioMuxElement with in-band StreamMuxConfig, audioMuxVersion 0 and 1, one program / layer, several sub-frames, frame length type 0, other data and CRC skipped; the AudioSpecificConfig copied bit by bit and a generation count when it changes; payloads at any bit position; refusals with a reason) and `AdtsSplitter`; `parseAudioSpecificConfig` (explicit SBR / PS, GASpecificConfig; PCE and error-resilient tools refused). New decoder **`dec::Kind::Isdbt`** ("ISDBT"; also ISDB-T, ISDB-Tb, one-seg, 1seg, TV), `src/decoders/IsdbtTv.h/.cpp`: IQ at 1.02-20.1 MS/s mixed from the channel (snapped to the channel within 150 kHz of the dial) and converted to 512/63/8 MS/s (integer decimation from 4 MS/s, then the resampler; pass 225 kHz, stop 400 kHz, 60 dB); IsdbtRx -> TsDemux -> H.264 and LATM / ADTS + `codec::AacDecoder` (mono doubled, 5.1 first two channels); the service chosen by itself (a one-seg PMT with a picture first) or by `selectService`; a retune starts afresh. Sound with its PTS; pictures queued (12) and handed out by the new **`Decoder::takeVideoFrame(VideoFrame&, audioDelaySeconds)`** / `hasVideo()` (RGB, PTS, picture number): the newest picture due by the sound's clock (the PTS just past the sound taken, minus the caller's delay), late ones skipped; without sound for 2 s, paced by the IQ clock (0.3 s behind); a jump of more than 5 s resynchronises. `status()` (lock, MER, packet quality, mode, service and programme, the station's clock from the TOT with its local offset), log lines (found, locked, network, services, now / next, lost, refusals), `services()`, `tv()` (`TvInfo`: receiver status, network, service, provider, now / next, formats, clock, counts, constellation), `setKeepTs` / `takeTs`. `isdbtChannels()`: Brazil VHF 7-13 and UHF 14-51 at +1/7 MHz. App: Channels list "Brazil ISDB-Tb channels" ("TV 7" ... "TV 51"); DecoderPlan WFM, the stick a quarter of the rate below the dial; Radio takes the IQ and plays the decoder's sound for ISDB-T, and after each block keeps the picture due (`videoFrame()`, the delay being its FIFO plus the sound card's queue) and the `TvInfo` twice a second (`tvInfo()`). Makefile: every binary links libtuiradio-dtv. Tests (`test_dtv`, now 70 checks; `latm` / `tv` run one part): AAC-LC and HE-AAC v2 LATM clips from ffmpeg (tests/data/dtv/aac_lc.latm, aac_hev2.latm, AudioToolbox's encoder for HE-AAC v2) decode to ffmpeg's length and level, also rewrapped as ADTS, and 30 damaged copies survive; end to end, a transport stream (H.264 clip, HE-AAC v2, PAT / PMT / SDT / NIT / EIT / TOT) paced in real time through IsdbtTx (mode 3, 1/8, 16QAM 3/4), upsampled to 2.03 MS/s with the channel at +rate/4, 3 kHz off and noise 20 dB below the segment, into `makeDecoder(Kind::Isdbt)`: locked with no bad packets, the service, provider, network, now / next and the clock read, 29 of 30 pictures shown and all bit-exact in order, 2.09 s of sound at the right level; the same with no sound taken (IQ pacing); an unknown service and a too-low rate refused. |
| 2026-12-06 | **Digital TV, phase 1, part 2: the H.264 Baseline decoder** (continuing the digital TV work; "Yes, continue" to going on to the video decoder). `src/dtv/H264.h/.cpp`, `H264Recon.cpp`, `H264Internal.h`, `H264Tables.h/.cpp` in `libtuiradio-dtv`: `dtv::h264::Decoder` takes an Annex B byte stream in any pieces with optional PTS, gives `Picture`s (cropped Y / U / V, PTS, POC, IDR, concealed macroblocks) in decoding order, `Stats`, `lastRefusal()`; `toRgb` (BT.601 limited range). Constrained Baseline: I / P slices, CAVLC, intra 4x4 / 16x16 / chroma, I_PCM, all partitions and sub-partitions, median / directional MV prediction and P_Skip, quarter-pel luma and eighth-pel chroma MC, several references with list modification, explicit weighted prediction, deblocking (idc 0 / 1 / 2, offsets), sliding window, MMCO 1–6, frame_num gaps, POC types 0 / 1 / 2, cropping, several slices, constrained intra. Refused with a reason: CABAC, B / SP / SI, FMO, 8x8 transforms, interlace, non-4:2:0, high bit depth, scaling matrices; redundant pictures skipped. Concealment: unreached macroblocks copied from the previous picture. Tests (`test_dtv`, now 53 checks; `test_dtv h264` runs only these): an MD5; three x264 clips in `tests/data/dtv/` (320x240 30 frames 3 refs all partitions; 320x180 cropped 24 frames 4 refs 3 slices deblock offsets; 320x240 20 frames no deblocking p4x4 QP 30) decode bit-exactly to ffmpeg's framemd5; 40 damaged copies (flipped bits, cut pieces) and noise decode without a crash; clean under ASan + UBSan. Credits: h264bsd (BSD) for the generated CAVLC tables and as a reading reference. |
| 2026-12-06 | **Digital TV, phase 1 (ISDB-T one-seg), part 1: the library up to the transport stream** (asked by Gustavo: "add the decode for digital tv for brazil, americas, europe, asia", scope "Demod + channel info + video and sound (show TV using Graphicx)"; phase 1 "yes, start phase 1, I have a hackrf"; plan approved "Yes, start"). New library `libtuiradio-dtv` (`src/dtv/`, strict C++11, no third-party code), linked before `libtuiradio-dsp` (it uses its FFT):
`Fec.h/.cpp`: `ConvEncoder` / `Depuncturer` / `Viterbi` (K = 7, 171/133, X first; rates 1/2, 2/3, 3/4, 5/6, 7/8; soft input, streaming, fixed traceback 128, `reset(knownStart)`, the channel bit-error count before Viterbi); `ReedSolomon` (GF(256) 0x11D, any parity count and first root, shortened codes; Berlekamp-Massey, Chien, Forney); `ConvInterleaver` (Forney, I x M, interleave or de-interleave, `setBranch`); `EnergyDispersal` (1 + x^14 + x^15, 0xa9); `crc32Mpeg`.
`Ts.h/.cpp`: `TsDemux` (finds 0x47 in unaligned input, continuity, TEI packets dropped, sections reassembled across packets and several per packet, CRC checked; PAT, PMT (streams, language), SDT (service and provider names), NIT (network name), EIT present / following on 0x0012 and the one-seg PID 0x0027, TDT / TOT with local_time_offset; PES with PTS / DTS to a handler; `generation()` goes up on any change); `siText` (ISO 8859-15 by default, ABNT NBR 15603; the EN 300 468 selectors, UCS-2, UTF-8; 0x8A line break); `toLatin9`, MJD / BCD time; `TsMux` (sections, PAT / PMT / SDT / NIT / EIT p/f / TDT / TOT, PES with PTS / DTS / PCR and adaptation-field stuffing, null packets).
`Isdbt.h/.cpp`, `IsdbtTables.cpp`: one-seg rate 512/63/8 MS/s (FFT 256 / 512 / 1024 per mode, one bin per carrier); segment 0's layout per mode and pilot phase (scattered pilots 12k + 3(n mod 4), TMCC, AC, data); the 11-bit pilot PRBS over the 13N+1 carriers; TMCC word encode / decode (sync 0x35EE, inverted on odd frames; layers A-C; the (184,102) parity, g(x) of degree 82); constellations (QPSK / 16QAM / 64QAM, Gray, b0 = I sign), max-log soft demapping weighted by CSI, slicing; time-interleave lengths; packets per frame; the dispersal table per frame. The carrier randomisation, TMCC and AC tables were extracted by a script from gr-isdbt (GPL-3.0-or-later), which also confirmed the bit and byte orders (the sync byte on byte-interleaver branch 11).
`IsdbtTx`: a one-seg modulator for the tests (RS, dispersal per frame, byte interleaver, punctured code, bit interleaver 0 .. 120, mapping, time interleaver I·mi, randomisation, pilots, DBPSK TMCC / AC, IFFT, guard; optional random carriers either side as segments 1 and 2).
`IsdbtRx`: the one-seg receiver: acquisition over 0.26 s by guard correlation folded per mode x guard (mode, guard, timing, fractional frequency); the whole-carrier offset (+-296 carriers in mode 3) from the DBPSK carriers, the per-symbol turn 2 pi q Ng / N of each candidate taken off, then folded into the oscillator (the buffered samples re-mixed); the pilot phase from neighbouring scattered pilots; tracking with pilots held 4 symbols, their drift compensated and fed back to the oscillator, the delay slope taken off before interpolation across, the window moved a whole sample when the delay drifts (sample-clock offsets); TMCC frame lock only on a parity-checked word or one that agrees with the pilot phase (a chance sync match no longer moves the pilot phase); de-randomisation, time and bit de-interleaving, soft demapping; `TsRecovery`: the puncturing phase and byte alignment from 0x47 every 204 bytes in the Viterbi output (one more bit skipped per attempt), byte de-interleaving (branch 11, else 0), the dispersal phase found by RS, RS(204,188); MER, BER before Viterbi, RS counts, window moves in `RxStatus`.
Tests: new `test_dtv` (48): Viterbi at every rate clean and in noise against theory, RS 8 corrected / 9 refused, interleaver delay, PRBS 03 F6, CRC-32 0376E6E7; a muxed TS read back in uneven pieces after garbage (all tables, 4 PES), a bad CRC and a lost packet counted, 8859-1 selector; TMCC round trip, odd sync 0xCA11, parity refusal, layout counts; the chain end to end with numbered packets back byte for byte and in order: mode 3 1/8 QPSK 2/3 clean; SNR 8 dB +20.4 kHz with neighbours; -23.5 kHz + 20 ppm + echo; mode 1 1/4 16QAM 1/2 I=4 at 16 dB; mode 2 1/16 64QAM 3/4 I=4 at 24 dB -15 ppm; mode 3 1/32 QPSK 7/8 I=4 at 13 dB; mode 3 1/4 QPSK 1/2 at 5 dB with an echo at 118 us; noise alone gives nothing. Still to come in phase 1: H.264 and LATM / AAC, the ISDB-T decoder and TV page, channels and scan, docs. |
| 2026-12-05 | **ICOM transceivers over the network and USB, with profiles** (asked by Gustavo: "add ICOM network connection and ICOM usb connection", scope "Control + audio"; "since ICOM needs also user and pass, have a way to add, edit, delete and select to use").

New library `libtuiradio-icom` (`src/icom/`):

* `Civ`: frames, a parser (noise, splits, collisions), BCD, S-meter in dBm, the model table.
* `IcomLan`: the RS-BA1 network remote client.
  * One thread with three UDP streams.
  * Are-you-there / ready, login with the passcode-encoded user name and password, token confirmed and renewed every 60 s.
  * Capabilities (GUID or MAC), connection info ("in use by"), the stream request (receive only, 16-bit PCM mono at 8 / 16 / 24 / 48 kHz), status with the radio's ports.
  * CI-V open / close, CI-V data both ways, audio with its byte order detected.
  * Pings, idles, tracked packets and retransmission both ways.
  * A polite goodbye; clear errors for no answer (10 s), wrong password, refused, and stopped answering.
* `Serial`: termios 8N1 with RTS / DTR held low; port lists (macOS `/dev/cu.*`, Linux `/dev/serial/by-id`).
* `AudioInput`: macOS AudioQueue input with CoreAudio device UIDs (`-framework CoreAudio` added); Linux `arecord`, started with fork + exec.
* `Profiles`: `icom.ini` in the settings directory, mode 0600, written atomically, names validated, not in `--backup`.

App:

* `IcomSource` (`deviceId` "icom:<name>"):
  * 20 ms S16 sound blocks;
  * polls frequency and mode (1 s) and the S-meter (4 Hz), shown in `name()`;
  * ignores reports within 0.8 s of its own tuning;
  * a reconnect does not wait for the radio.
* `Source` gains `audioSource()`, `setRadioMode()` and `takeRadioChange()`.
* `Radio`, for an audio source:
  * the sound is made analytic (`dsp::Hilbert`, header-only, 129 taps, mirror more than 70 dB down);
  * DSB at offset 0 over 20 kHz;
  * the dial is the centre: `tune` sends CI-V `05`, `setMode` sends CI-V `06`;
  * the radio's own dial and mode are followed;
  * the start keeps the radio's dial (it does not send the previous frequency);
  * no IQ recording, history, server tap, DC removal or DC-spike hiding.
* `DeviceChoice::Icom`: saved radios appear in Settings > Source > Device and the Device menu.
* Settings section "ICOM radios":
  * Radio profile (the saved ones plus "New radio..."), Profile name, Connection (network / USB), Model;
  * network: Radio address, Control port, User, Password (masked: Graphicx `Form::password`), Audio rate;
  * USB: Serial port, Baud, Sound input;
  * CI-V address;
  * Connect to it, Save profile, Delete profile (confirmed).

Tests:

* `tests/IcomSim.h`: a simulated radio on loopback.
* test_icom: 73 checks.
  * CI-V and the passcode.
  * LAN: wrong password, full session, 1 kHz tone at 16 kHz, goodbye, no radio.
  * Profiles: 0600, rename, delete, duplicates.
  * IcomSource.
  * The whole `Radio`: dial and mode adopted, tone at dial + 1 kHz, tuning sent, the radio's dial followed.
* test_dsp: +2 Hilbert checks.
* test_ui_layout: +9 checks (type a profile, password as dots, saved 0600, in the Device list, delete confirmed).

Docs: `docs/ICOM.md` (setup, CI-V, the protocol byte by byte), `src/icom/README.md`, README. Not yet tried against a real radio. |
| 2026-12-05 | **Network streaming without cracks; network receiver in Settings; DAB logos per station; dashboard scroll bar** (asked by Gustavo: "the station list does not show the scroll", "enhance the server streaming quality, because in the same network, sometimes hiccups and cracks", "when connected via network rtl server, the settings/source still on demo", "on the DAB radio ... when the user changes the station, that logo must be cleaned"). Measured against a server on the LAN: arrival gaps up to 254 ms (7 over 100 ms in 15 s), ping up to 151 ms; the client kept under 0.25 s of sound and threw whole blocks away above it, so each stall was a crack and each burst another. Now: `dsp::AudioPacer` (linear-interpolation rate nudging, the fraction carried across blocks); Radio, for a `tcp:` source: a jitter buffer of 0.4 s laid at the start, held by a ratio of 1 ± 0.5 % from the queue level, laid again and deepened by 0.15 s (at most 1 s) if it runs dry, blocks dropped only past target + 0.8 s; `TcpSource`: SO_RCVBUF 4 MB, a 160-block queue (`SampleQueue::setMaxBlocks`); `IqServer`: SO_SNDBUF 4 MB, 120 blocks per client. Live: 0 underruns in 2 x 30 s (6 before). `TcpSource::deviceId()` "tcp:host:port"; `availableDevices(currentId, name)` adds `DeviceChoice::Network` ("Network: host:port"), so Settings > Source and the Device menu show it. DAB: SPI logos (every station's, "logo <SId> ...") kept per station (at most 64) and only the station heard shown; another station chosen (click, arrows, the decoder's pick): its own logo or nothing, slides queued before the change dropped; `DabDecoder` drops queued pictures on a new station. Graphicx `Table::scrollBar` (default on): ▐ thumb when the rows do not fit, click / drag on it, and the selection no longer pulls the view back on every draw (the wheel can scroll away). Tests: test_dsp (+5 pacer), test_server (+1 Device list), Graphicx test-controls (+4). |
| 2026-12-05 | **FT8 / FT4 dashboard and plain-language messages** (asked by Gustavo: "create a dashboard for the most users and can be filtered for distance and most users on ft8 ft4", "do not change the map actual size, locate it somewhere else", "also translate what the codes used means on the list when displaying"). `HeardList::activity(now, window, proto, band)` → `HeardActivity` per call (decodes, best / last SNR, first / last, bands in band order, modes, locator given or remembered, country, distance and bearing), most decodes first; `Radio::heardActivity` (printable calls). Ui: the dashboard (action `ftx.dashboard`, key P while FT8 / FT4 runs, saved as `ftx_dash`) in place of the spectrum and waterfall only, so the decoder panel and its map keep their size: Dropdowns Distance (any, <500, 500-2000, 2000-5000, 5000-10000, >10000 km, DX >3000 km), Sort (most heard, farthest, nearest, best signal, latest), Show (all, top 10/25/50/100), Mode (FT8 + FT4, FT8, FT4), Band (the bands heard in 6 h), Last (15 min, 1, 3, 6 h), saved as `ftx_*`; one filter row from 150 columns, two below; a sortable Table; totals, most heard, farthest; BarCharts by distance (all stations in the window) and by direction (those shown); a row picked highlights the station on the decoder panel's map, Enter says it. `ftxMeaning(text)`: CQ / QRZ / CQ DX, POTA, SOTA, WWFF, IOTA, TEST, FD, RU, continents, a frequency; reply with locator; report; R report; RRR; RR73; 73; two calls; "" for free text. `FtxDecoder::setExplain` (default on; *Explain messages* in the Decoder section, `ft_explain`) appends "→ meaning" to each line. Tests: test_decoders_ftx (+10 meanings, +7 activity: 173), test_ui_layout (explained lines; dashboard filters, summary, charts, table, the map kept, P back). |
| 2026-12-05 | **FT8 / FT4 world map** (asked by Gustavo: "on the FT8 and FT4 put a small world map <zoomable> pointing where the transmissions are coming from"). `HeardList::gridOf` (a call's locator, given or remembered) and `home`; `Radio::heardSpots(now, window, proto)` (one per call, its latest decode, locator to lat/lon by `Locator::toLatLon`, printable calls) and `Radio::heardHome`. Ui: a `MapView` framed beside the decoded text while FT8 or FT4 runs and the window is 100 columns or wider (36 %, 34-90 columns); the built-in world map shared with ADS-B (`world()`, read once); markers remade once a second from the last 30 minutes, coloured by SNR (Turbo, -24 to +10 dB), older slots dimmed, a great-circle line (cut at the 180th meridian) from the receiver's locator to each station of the latest slot and to the one picked; first view the whole world around the receiver; a click says call, locator, SNR, band, distance and bearing. `--discover` (headless): listens 3 s for TUIRadio servers on the network and prints address, name, device, frequency, rate, clients. Test: `test_ui_layout` (demo 20 m FT8 dial: stations on the map, a call drawn inside it, gone with the decoder). |
| 2026-12-05 | **Network server and discovery** (asked by Gustavo: "a device server ... server mode, it will broadcast on the network on an interval of 2 secs, and the client ... a pop up window with discovery, the client can highlight the one it wants and connect, also have a headless server mode ... leave a server always running"). `src/app/Server.{h,cpp}`: `IqServer` (rtl_tcp protocol: "RTL0" header, tuner type 5, 29 gains; commands 0x01 freq, 0x02 rate, 0x03/0x04 gain, 0x05 ppm, 0x08 AGC, 0x09 direct sampling, 0x0e bias tee; dual-stack listen, at most N clients (default 4, 1-32), per client a reader and a writer thread and a 48-block queue that drops the oldest when the client reads too slowly, 3 s send timeout), `DiscoveryBeacon` (every 2 s: "TUIRADIO-IQ 1" + key=value lines, at most 1 KB, to each IPv4 interface's broadcast address and 127.0.0.1, UDP 41235), `DiscoveryListener` (host from the sender, every value checked and printable, one row per server id, forgotten after 7 s, at most 64). `ServerRadio.{h,cpp}`: `SharedRadio` binds them to a Radio (a client's frequency → `Radio::tuneCenter`, the stick's exact centre; `Radio::setIqTap` hands the bytes over). **Headless**: `--server` (+ `--server-port`, `--server-clients`, `--server-name`, `--server-bind`): `Radio::setDspEnabled(false)` (samples only to the clients), status every 10 s, clients coming and going, Ctrl-C / SIGTERM stop, the Radio's reconnection keeps it alive across unplugging. **Interface**: *Device > Share this receiver on the network* (SHARED in the status bar, remembered as `share=1`; port `server_port`), *Device > Network servers...* (a list refreshed twice a second while open; this computer's own server shown as "(this one)" and not pickable, a full one greyed; Enter connects via `makeTcpSource` with the beacon's range, rate and centre; *Type an address*). `TcpSource` takes the far receiver's top frequency (a HackRF's 6 GHz). Tests: `test_server` (28: beacon round trip, hostile and random beacons, a real client through IqServer (header, IQ in order, frequency / rate / gain reaching the receiver, the client limit, leaving), discovery found and forgotten, a shared demo Radio received), `test_ui_layout` (Share → SHARED; a server on the network listed, this one marked; Esc; unshared). |
| 2026-12-05 | **LoRa, Meshtastic and D-STAR decoders; RTTY Auto + lock** (asked by Gustavo: "add the following decoders: APRS meshtastic lora AFSK ax25 dstar", "also channels, configurations and everything needed to dial up perfectly", "on RTTY, also add the auto mode, where the algorithm will find the two peaks and lock into it automatically"). APRS / AFSK / AX.25 were already one decoder (AX25: 1200 Bd AFSK, 300 Bd HF, 9600 G3RUH); `parseKind` now also takes AFSK; the menu says "AX.25 / APRS (AFSK packet)". New kinds (appended: LORA, MESHTASTIC, DSTAR; `--decoder lora|meshtastic|dstar`, also mesh, d-star), all IQ decoders. **LoRa** (`Lora.h`, `LoraCoding.cpp`, `LoraAes.cpp`, `LoraMesh.cpp`, `LoraEncoders.*`): dechirp + FFT, preamble / sync word / down-chirps, carrier and timing offset (integer and fractional) and the crystal error, explicit header, Gray, diagonal interleaver, Hamming, whitening, CRC, LDRO; SF search 7-12; LoRa APRS shown as APRS. **Meshtastic**: presets (LongFast default, LongTurbo included, or every preset), sync 0x2B, AES-128/256-CTR with the default key and up to 8 channel keys, protobuf Data read: text, position, nodeinfo (names kept), telemetry, traceroute, neighbour info, routing, waypoint, map report. **D-STAR** (`Dstar.h`, `DstarEncoders.*`): FM discriminator, GMSK 4800 bps clock, both polarities, frame sync, header Viterbi (K=3) + deinterleave + descramble + CRC-CCITT, voice-frame sync every 21, slow data (message, GPS, D-PRS with its CRC, header repeat), end pattern, last-heard list; AMBE voice not decoded. **Dialling up**: `planDecoder` sets each mode (LoRa: by frequency — 433.775 MHz SF12/125k/0x12, LoRaWAN channels any SF with 0x34, elsewhere any SF and sync), the receivers take `setHome` from the locator; **Settings > Decoder**: LoRa SF / search, bandwidth, sync word, hex; Meshtastic preset, channel key, hex; D-STAR slow data hex; **channel tabs**: LoRa APRS + LoRaWAN EU/US/AU/AS/IN, Meshtastic's LongFast slot per region (djb2("LongFast") mod the region's channels), D-STAR DV calling 145.375 / 433.450 (R1), 145.670 (US). **RTTY Auto + lock** (*Settings > Decoder: RTTY > Tones*): the two peaks the decoder finds and the dial moved to keep their centre on 1500 Hz (8 Hz dead band, held 0.6 s, at most every 1.5 s) by `Radio::nudge` (a retune that does not reset the decoder), so the dial reads the signal's frequency; saved as `rtty_tones=lock`. Tests: `test_decoders_lora` (66), `test_decoders_dstar` (86), `test_ui_layout` (RTTY lock pulls the dial from 170 Hz off onto the demo station). **On air: not verified yet** — a HackRF survey (ADS-B, APRS 144.39/144.80, AIS, ACARS, Meshtastic US/EU, LoRaWAN US/EU, LoRa APRS, D-STAR) heard nothing: the antenna brought FM broadcast only ~19 dB over the noise; the LoRa and D-STAR bit conventions are proven only against their own encoders. |
| 2026-12-05 | **The decoder's channels in the side list** (asked by Gustavo: "a new panel ... all the channels known to carry that protocol ... add it to all decoders"; "only SpeedX will be empty"): while a decoder runs, the side list gains a sixth tab named after it (NAVTX, SpdX shortened to fit the 40-column bar), selected when the decoder starts, gone when it stops. A note line says what the list is; each row a channel and its dial; ▸ marks the one tuned; Enter tunes there and re-plans the decoder (mode, filter, shift: AX.25 300 Bd on HF). Tables in `src/app/Channels.{h,cpp}` (`channelsFor`, `channelsNote`): CW QRP, RTTY (DWD weather + amateur dials), PSK, Feld Hell, NAVTEX, DSC, weather fax stations, SSTV (+ ISS), time stations, APRS by region (+ ISS, HF APRS), ACARS by region, VDL2 and AIS (one dial each), FT8/FT4 (`ft8Dials`/`ft4Dials`), WSPR, DAB (`dabChannels`), DRM broadcast bands, VARA Winlink segments, ADS-B; SpeedX none yet. ← → cycle over however many tabs there are. `test_files`: every decoder but SpeedX has named channels in range, spot checks; `test_ui_layout`: RTTY brings its tab and DWD weather 4.583 MHz. |
| 2026-12-05 | **ADS-B in the Bands list and the band plans** (asked by Gustavo): *Bands > Air & sea > ADS-B* (1089-1091 MHz, opens on 1090 MHz) tunes it **and starts the ADS-B decoder** — a band may now name a decoder (`Band::decoder`, only ADS-B does: 1090 MHz says nothing without it). "ADS-B" (1089-1091 MHz, aviation) added in frequency order to the General plan and 13 country plans; Ireland, Italy, the Netherlands and Russia already covered it, the German mobile-network plans and QO-100 are left as they are. README: how to start ADS-B. `test_files`: every country plan and General cover 1090 MHz; the band is ADS-B, Air & sea, starts its decoder. |
| 2026-12-05 | **A decoder chosen with no receiver shows as chosen** (asked by Gustavo: "when I choose the ADSB I see CW"): `Radio::snapshot()` reports the decoder as set (`setDecoder`) instead of waiting for the receive loop, which copies it only while samples flow; with the stick missing (RECEIVER LOST) the panel showed the default kind, CW, the menu no check and *ADS-B flight map* stayed greyed. The previous decoder's status is dropped when the kind changes. `test_reconnect`: ADSB chosen with the stick missing shows as ADSB, and off again (fails without the fix). |
| 2026-12-04 | **SpeedX submodule** to `a27dbca`: its docs (FM-Voice power tilt tried, no gain) and its own TUI's color options; no library change. |
| 2026-12-04 | **SpeedX updated** to `bc6cdc1` (its X3c): a better OFDM receiver under fading (each symbol's phase against a tracked reference), levels 5 and 6 now 16QAM 1/3 and 16QAM 2/5, FM-Voice 34 carriers 450-3000 Hz. Bursts at levels 5-6 and FM-Voice bursts from an older SpeedX no longer decode (the profile and levels changed on both ends). No SpeedX source file added (the Makefile's list stands); every test passes. |
| 2026-12-02 | **SpeedX updated** (P43 eased): the submodule moved to SpeedX `3ee6805` (its profiles HF-2300, HF-500, HF-Robust; signed sessions; hidden-station holds; floor decoding about 6x faster in a receiver that knows where a burst begins — an F0 burst in 0.42 s instead of 2.5 s; broadcasts never delivered cut; the bit-exact specification docs/SPEC.md); `Auth.cpp` built into `libspeedx.a`; `test_speedx`: a CALL heard well is now answered as an OFDM short burst (SpeedX answers floor bursts heard well faster), so the check wants the CALL as a floor short burst and an ACCEPT of either kind. The HackRF driver's note on libhackrf corrected: BSD-3-Clause, not GPL-2.0+. |
| 2026-12-02 | **SpeedX decoder** (v0.16.0, D47, R27, §6g, E77–E79): asked by Gustavo — SpeedX, his open HF/VHF data protocol (github.com/solariun/SpeedX, MIT), added as the submodule `external/SpeedX` (its `main`, `84bc69b`), its physical layer (`src/speedx`), the link's formats and ladder (`src/link/Engine`, `Ladder`, `Phy`) and streaming receiver (`src/live/StreamReceiver`) built as `build/lib/libspeedx.a` (`make` checks the submodule is there; `SPEEDX=path`); nothing of SpeedX changed. `src/decoders/SpeedX.*` (`dec::SpeedxDecoder`, `Kind::SpeedX`, "SPEEDX"): the input brought to the profile's form (audio to 48 kHz; the SDR profiles' IQ mixed, filtered to the positive band, resampled and taken as its real form, as SpeedX's HackRF link does), `sxlive::StreamReceiver` (each burst found as it begins, decoded once when it ends), and the link layer read as a third station: header flags, ACKs, CALL / ACCEPT / RESET / BYE with callsigns and sessions, data slots placed per direction, IR-HARQ increments added to the soft values kept, the datagram stream rebuilt from a session's start, broadcasts; datagrams that are AX.25 frames read with `ax25ParseFrame` (and APRS). Profiles HF-2750 (floor levels too), FM voice, FM data, SDR-25/50/100. SpeedX's receiver runs on a thread of the decoder's own (a floor burst can take it seconds), fed through a queue of at most 30 s (older samples dropped, its clock kept); the status says how far behind it is. `speedxConversation()`: a conversation made by two SpeedX link engines, rendered to audio (tests, demo). `Radio` gives SpeedX both the audio and the IQ (its profile takes one); `--headless` shows "decoder behind N" when the decoder queue drops blocks. Demo band: 14.110 MHz USB, a SpeedX conversation (N0TUI and N1TUI: CALL, ACCEPT, a broadcast, an APRS frame and a text one way, a reply, ACKs, BYE; OFDM levels only), every 33 s. `planDecoder`: USB 3 kHz below 30 MHz (HF-2750), NFM 12.5 kHz above (FM voice). Settings > Decoder: profile, floor levels, every burst, hex. Tests: `test_speedx` 24, `test_ui_layout` +2 (the demo conversation in the panel). |
| 2026-12-02 | **ADS-B / Mode S with a live flight map** (v0.15.0, D44–D46, R26, §6f, E72–E76): asked by Gustavo ("get some idea from https://elfradio.net/projects/airspace-monitor and add flight decoder and create a structure inside the TUIRadio, along with a Map (have a complete map pre-rendered in the repo) so it will show where it is live"). From the airspace monitor (VK7KSM's): aircraft on a map around the receiver, emergency squawks (7500/7600/7700) flagged, a flight card per aircraft (here the table and the selection). **Decoder** `src/decoders/Adsb.*` (`dec::AdsbDecoder`, `Kind::Adsb`, "ADSB"/"ADS-B"/"MODES"/"1090"): 1090 MHz pulse-position demodulation at any rate ≥ 2 MS/s (preamble test, start phases ≤ 1/6 µs apart ranked by the short gaps, half-bit energy comparison from 3 MS/s, a two-state Viterbi below it), CRC-24 with one-bit repair (DF17/18), DF0/4/5/11/16/17/18/20/21 (address/parity replies only from aircraft heard in DF11/17/18), identification and category, airborne (baro and GNSS height) and surface positions, CPR global (even/odd within 10 s) and local (from the last fix, or the receiver within 180 NM), 25-ft and Gillham altitudes, velocity over ground and air speed with heading, vertical rate, status (emergency, squawk), target state (selected altitude), operational status (version), Comm-B BDS 2,0 callsigns; the aircraft table with trails, distance and bearing; events as text; `feed`/`feedAvr` (dump1090's raw lines). `AdsbEncoders.*`: every frame type, Gillham and squawk codes, the pulses as IQ at any rate, the demo traffic. **Map**: Natural Earth 1:50m coastlines, land borders and lakes (public domain) made into `data/maps/world-50m.bin` (281 kB, `TRWMAP01`) by `tools/mapgen.cpp` and built into the program by `tools/embed.cpp` (`app::WorldMap`, `kWorldMapFiles`); Graphicx gains `MapView` (`maps.h`; Graphicx `9367cc2`, diagonal arrows in screenshots `4967d69`, fainter rings `bff3bb9`). **Screen**: while ADS-B runs the spectrum and waterfall give way to the flight map (aircraft as arrows by track, coloured by altitude, trails, emergencies in red, range rings, scale; wheel / drag / click, arrows / + / - / Home), the aircraft table (sortable; a row centres the map) and the events (**P** / *Decoder ▾ > ADS-B flight map* switches back and forth, saved as `adsb_map`). The decoder centres the stick on 1090 MHz and raises the rate to 2.4 MS/s (RTL-SDR) or 4 MS/s (HackRF) when lower; `Radio::setSampleRate` keeps a centred stick centred. Settings > Decoder: receiver lat / lon (else the locator), local from home, threshold, bit repair, every message, raw AVR lines, forget time, trail length (`dec_adsb_*`). Demo band: six aircraft around Schiphol on 1090 MHz, one squawking 7700 (`DemoSource::addWidebandBurstStation`, bursts added at the full rate). Tests: `test_decoders_adsb` 61, `test_ui_layout` +11, `test_files` +5 (the map), Graphicx `test_maps` 32. |
| 2026-12-01 | **VARA decoded online** (E71): asked by Gustavo ("use the api to transform TUIRadio into a online decoding"). `VaraDecoder` rebuilt on `modem::LiveReceiver` from VARA-Modem (`src/modem/LiveReceiver.*` and `VaraTx.*`, copied unchanged; LiveReceiver gained a look callback for the panel and spaces its seed searches 6 s apart): an 8 s window every 2 s instead of 24 s every 12 s; the window setting is 6-60 s (default 8). `test_vara` 43 (a beacon on the panel 1.7 s after it ends). |
| 2026-12-01 | **VARA HF decoder** (v0.14.0, D43, E68–E70): asked by Gustavo — vara-by-ear (github.com/whatthebaud/vara-by-ear, MIT, Python) ported in full to C++11 with no Python left, every option configurable, the decoding shown, AUTO detection, and a full protocol write-up. `src/decoders/vara/`: `VaraCore` (the 24-bit generator with its float32 rounding, the level tables of 500/2300/2750 Hz, turbo code with max-log BCJR, CRC-16/GENIBUS), `VaraDsp` (FFT of any length, scipy's `resample_poly`), `VaraFsk` (tone-shift levels, the seed search), `VaraPsk`, `VaraOfdm` (plain, trellis and loop receivers), `VaraControl` (control frames by a 2²⁴-state search, Morse, tuning tone), `VaraPayload` (beacons, callsign frames, transmissions, files, broadcasts, zlib), `VaraPhrases` (the 515-phrase list learned from a lesson recording), `VaraOptions`, `Vara` (`decodeAll`, `decodeRecording`, `phrasesFor`, the live `VaraDecoder` on a worker thread of its own with `VaraView` snapshots). `src/audio/AudioFile.*`: our own WAV and FLAC reader (RFC 9639). `data/vara/` (lessons.flac, sample.flac). The panel: a Graphicx `Timeline` (lanes data / call / control / tone, click to select), the text, the frame's tones (`Plot`) or constellation (`Scatter`, new in Graphicx with `Timeline`), the spectrogram (`Heatmap`) or the seed histogram (`BarChart`). Options: `--vara-*` (13), `vara_*` settings, the Settings panel's VARA section (with *Forget seeds*, *Learn phrases again*, *Decode a recording…*). AUTO: a flat 500/2300/2750 Hz block alone on the noise, confirmed by the decoder within 90 s (else USB). Demo: 7.105 MHz plays sample.flac. `docs/VARA-HF.md` (the protocol, 13 sections). Tests: `test_vara` 40, `test_ui_layout` 58, `test_analysis` 61. |
| 2026-11-30 | **The last receiver is opened again at start** (D42, E67): asked by Gustavo ("Yes, add it") after the D41 crash, where the program opened the RTL-SDR stick although the HackRF had been used last. The receiver in use is saved on exit as `device` (`Source::deviceId()`: `rtl:SERIAL` or `hackrf:SERIAL`); at start, when no source is named on the command line, the program looks for that receiver on the bus (`app::startDevice`) and opens it, with the `sample_rate` saved with it. Not on the bus: the old rule (the first RTL-SDR stick, else the first HackRF). The demo band, rtl_tcp, SDRconnect and files are not remembered (each is chosen by its option). `--device`, `--hackrf`, `--demo`, `--tcp`, `--sdrconnect`, `--file` and `--fresh` win over the saved receiver. Tests: `test_reconnect` (`startDevice`: found, absent, demo/empty/unknown ids ignored, two boards), `test_ui_layout` (the receiver saved as `device`). |
| 2026-11-30 | **Fix: segmentation fault at start with an RTL-SDR stick and a HackRF rate saved** (D41, E66): reported by Gustavo (`bin/tuiradio` → `zsh: segmentation fault`). *Cause:* the program opens the RTL-SDR stick when one is plugged in, whatever receiver was used last; the saved `sample_rate` was the HackRF's 20 MS/s; `RtlSource` passed it to the stick, `RtlSdr::setSampleRate` refused it (the RTL2832U takes 225 001–300 000 and 900 001–3 200 000 S/s), the source then reported 0 S/s, the receiver was built for 0 S/s and the RDS decoder (WFM was the mode) never sized its buffers: a read at address 0 on the DSP thread. The same happened when switching from a HackRF to a stick in the Device menu (`Radio::switchSource` hands the old rate on). *Fix:* (1) `RtlSdr::supportsRate` says which rates the stick takes; `RtlSource::setSampleRate` refuses any other and keeps its rate (2.048 MS/s for a new source), and `RtlSource::start` falls back to 2.048 MS/s if the stick still refuses; (2) `dsp::Receiver` produces nothing while its sample rate is not above 0, and `RdsDecoder::process` returns at once for such a rate (a guard: no source should report 0 any more). Tests: `test_rtlsdr` (the rates; 20 MS/s refused, the rate kept), `test_dsp` (a receiver at 0 S/s in WFM with RDS: no crash, no sound). |
| 2026-11-30 | **DAB at any sample rate** (D40): asked by Gustavo ("DAB only decode in specific sample rate … on HackRF it can go up to 20 MS/s"; test 175.500 MHz, inside 5A). `dec::DabDecoder::processIq` took only exactly 2.048 MS/s and refused the rest (status "DAB needs 2.048 MS/s"). Now any rate from 1.8 to 20 MS/s: the block's centre is mixed to 0 Hz at the input rate, integer decimation (`dsp::FirDecimator`) brings rates of 6 MS/s and more down to at least 3 MS/s, and `dsp::Resampler` converts to 2.048 MS/s (flat to 770 kHz, stopped from 1.0 MHz); 2.048 MS/s itself goes straight through as before. Below 1.8 MS/s the 1.536 MHz block does not fit: refused, the status says so. Because the mixing is done at the input rate, the block may now sit anywhere in the span (up to the rate's half minus 0.77 MHz), not just within ±200 kHz. |
| 2026-11-29 | **Every decoder tunable** (D39, §8b.2): Settings > Decoder for CW, PSK, NAVTEX, DSC, HELL, FAX, SSTV, TIME, AX.25, FT8, FT4, WSPR, VDL2 and AIS, from one table (`src/app/DecoderControls.*`), markers dragged on the audio spectrum for the tone decoders; new decoder setters: CW `setFixedWpm`, `setSensitivity`; PSK `setAfc`, `setFixedSpeed`, `setSquelch` and its AFC held around the tone set (it pulled any tone back to 1000 ± 70 Hz); NAVTEX/DSC `setManualSpace`, `setPolarity`; HELL `setToneHz`, `setSpeedTrim`; FAX `setCenterHz`, `setInvert`; SSTV `setToneOffset`, `startMode`, `modeNames`, `setSlantTracking`; AX.25 `setToneOffset`. Each with a test that fails without it. |
| 2026-11-29 | **RTTY tuned by hand** (D39, §8b): asked by Gustavo ("a way to put the left and right reader point … change the speed and other pointers, so I can quickly tune it"; the markers on the AUDIO spectrum; "the controls … invert, speed and distance will be updated by the drag"). The audio spectrum shows **S** and **M** at the two tones (shaded between) while RTTY decodes; dragging one moves that tone (Tones becomes Manual), dragging between them moves both (shift kept), dragging one past the other flips the polarity; a click elsewhere does nothing there. Settings > **Decoder** (only while a decoder runs; RTTY's rows for RTTY): Tones Auto/Manual, Mark (Hz), Space (Hz), Shift (Auto, 170, 200, 425, 450, 850), Speed (Auto, 45.45 … 300 baud), Polarity (Auto, Normal, Reverse), *Grab signal* (the pair found → Manual), *Reset to Auto*; saved (`rtty_*`). `dec::RttyDecoder::setManualTones(low, high)` (no search; lock and SNR measured on those tones), `dec::Status::inverted`; `Radio::setDecoderSetup` (the settings a reset re-applies, without restarting the decoder). `test_decoders_fsk` 72 (a 300 Hz shift at 75 Bd: nothing on Auto, exact text by hand; reversed by hand: polarity found). Live, 27.819 MHz (HackRF, RTL-SDR): no signal while checked (E63). |
| 2026-11-29 | **The Bands list follows the dial**: the band you are tuned in is selected and scrolled into view whenever the frequency moves to another band or the Bands tab opens (§8). Also: **Trace color** (Display; Theme by default, or a fixed colour for the spectrum's line and glow only). `test_ui_layout` 86. |
| 2026-11-29 | **Frequency Manager, band plan, theme in Settings** (v0.13.0, D36, D37, D38, §8a, E62): asked by Gustavo with SDR++'s side bar as the model. **Frequency Manager** — named lists of bookmarks (the memories gain a list; an old file loads into "General"), a Settings section with the list (choose, rename, +, −), the bookmarks of that list (Add here, Remove, Edit, Apply = tune), *Show on spectrum* per list, *Bookmark display* Top / Bottom / Off, **Import** / **Export** in SDR++'s own JSON (a list export, or SDR++'s whole `frequency_manager_config.json`; SDR++'s mode numbers mapped). **Band plan** — SDR++'s per-country band plan files (GPL-3.0, authors credited in each file), a copy of all 21 in `bandplans/` built into the program, plus any `*.json` in `<config>/bandplans/`; a Settings section: plan, Position Top / Bottom, Enabled, its country and author; drawn as a coloured strip with the band names along the spectrum (`Plot::spans`, new in Graphicx), colours by type as SDR++ (amateur red, aviation green, broadcast blue, marine cyan, military yellow, the rest grey). **Theme** — *Theme* and *Color map* choices in the Display section (the `t` / `c` keys still cycle them). **Trace** (Display): *Shaded* (the default: the thin dotted line over a soft glow of its own colour — the theme's accent — brighter higher up, as a radio's display; Gustavo: "a soft version of the color of the dotted line … like in radios … must respect the theme"), *Line* (the dots alone, as the audio scope; "much more neat"), *Filled*, *ASCII* (the line in plain `' - _ |` over the same glow — Gustavo: "plain ASCII line but filled … in the background color"), or *ASCII line* (those characters alone; Gustavo: "let the line with no background like before available" — *Line* and *ASCII line* are the two lines without background), for the spectrum (the audio spectrum under it is always *Line*; Gustavo: "for the bottom sound spectrum always line only"), saved as `trace`; a Graphicx option (`Plot::Style`). `app::Json` (D38), `app::BandPlan`, `app::Bookmarks`, `tools/embed.cpp`, `licenses/sdrpp-bandplans-NOTICE.txt`, `tests/test_files.cpp`. **Trace color** (Display, under Trace): *Theme* (the default: the line takes the theme's accent and follows every theme change) or a fixed colour (Amber, Orange, Yellow, Lime, Green, Cyan, Blue, Violet, Rose, Red, White) for the spectrum's line and its glow only — theme, waterfall, peak hold, markers, band strip and the sound spectrum keep their colours; saved as `trace_color` (`theme` or the colour's name; an unknown name = Theme). Gustavo: "it will automatically match the theme, but the user can change it … without compromising everything else". Graphicx: `Plot::Style` (`Shaded`, `Ascii`, `AsciiLine` included), `Plot::Span`, `Plot::spans`, `Plot::spansAtBottom`, `Plot::markerLabelsAtBottom`; Form buttons wrap onto the next row when they do not fit. |
| 2026-11-29 | **HackRF: its own Source panel, manual gain by default, a gain control that no longer clicks** (v0.12.0, D35, E61): Gustavo heard the HackRF "cracking really bad" and saw RTL-only rows (RTL AGC, Tuner AGC, Direct sampling, Offset tuning) offered for it. *Cause, measured on the board:* `HackRf::start()` sent the sample rate and the baseband filter again right after switching the board to receive; at that moment the firmware (2024.02.1) ignores them and the board streamed **~12.5 MS/s whatever rate was asked** (2, 2.048, 4, 8, 10 MS/s all gave 24.97 MB/s; once 0.96 MB/s), while the program took the samples as 2.048 MS/s: the sound came out 6.1x faster than real time and the sound queue kept one piece in six — the crackle — with the DSP at ~70 % of a core and the FM carrier seen +36 ppm off and drifting. libhackrf's `hackrf_transfer` sends only frequency, gains, amplifier and antenna there; the driver now does the same, and changing rate or ppm while streaming (checked live) is unaffected. *Also found:* the HackRF started in the driver's software gain control (`gainDb` -1 is shared with the RTL-SDR, where it means the tuner's AGC), and that control rewrote amplifier, LNA and VGA as three USB requests **on the USB stream thread**, the LNA moving 8 dB with the VGA moving back a request later. *Fix:* (0) no rate or filter request after the switch to receive; (1) the HackRF has its own gain settings, as SDR++'s panel: **LNA** 0-40 dB (8 dB steps), **VGA** 0-62 dB (2 dB steps), **Amp** (14 dB), **Auto gain** (the driver's control), **Bandwidth** (the MAX2837 baseband filter: Auto or 1.75-28 MHz); default LNA 16, VGA 24, Amp off, Auto gain off (SDR++'s defaults); saved as `hackrf_lna`, `hackrf_vga`, `hackrf_amp`, `hackrf_auto_gain`, `hackrf_filter`; the RTL-SDR's `gain` is no longer overwritten by the HackRF. (2) The driver's control decides on the USB thread but writes on a thread of its own (woken by a condition variable, never polled), moves the VGA alone while it stays within 0-62 dB (one request per decision), touches the LNA only past that, always lowering before raising, and never rewrites the amplifier. (3) The Settings panel's Source section shows only what the current receiver has: HackRF rows for a HackRF, RTL rows for an RTL-SDR. `Source::gainStages / setGainStages / setBasebandFilter / basebandFilters`; `Radio::setGainStages / setHackRfAutoGain / setBasebandFilter / currentGainDb`; `HackRf::lnaGain / vgaGain / amp / basebandFilters`. The control bar's Gain and the G/g keys still work on a HackRF (one figure split over the stages). Not yet confirmed live (P34). |
| 2026-11-29 | **Settings panel, as SDR++'s side bar** (v0.11.0, E60): asked by Gustavo with SDR++'s Source and Radio panels as the model. A Graphicx `Form` with collapsible sections (new in Graphicx) in the side bar (and in place of the spectrum in narrow windows, `,`): **Source** — device + refresh, sample rate (the receiver's list), direct sampling, PPM, gain, tuner AGC, bias-T, offset tuning (E4000, librtlsdr's `rtlsdr_set_offset_tuning`: the tuner's oscillator 0.85 x the rate below, the RTL2832U's IF shifts it back, the DC spike falls outside the band — the fix for the centre spike Gustavo reported, found in rtl-sdr.com's and RadioReference's reports), RTL AGC (`RtlSdr::setRtlAgc`), IQ correction (the DC blocker), Invert IQ (I and Q swapped), offset mode / MHz (upconverters); **Radio** — mode with the new **DSB** (both sidebands, product detector) and **RAW** (the channel's I and Q as left and right), bandwidth, snap interval, de-emphasis, squelch, noise reduction, **high pass** (300 Hz, 8th-order Butterworth), **low pass** (WFM 15 kHz; off: the full audio width), stereo, **decode RDS**, volume; **Display**; **Recorder** — audio WAV or **baseband** `.cu8` (`Radio::startBasebandRecording`), folder (must exist), **name template** (`recordingName`: SDR++'s codes, one safe file-name component). The old Controls sliders moved into the form. A click in the panel leaves the keys to the radio (unless a text field is being typed in). Tests: `test_dsp` (DSB, RAW in quadrature, the high-pass -28 dB at 200 Hz and 0.00 dB at 1 kHz, RDS 57 groups on / 0 off), `test_ui_layout` 53 (clicks on the panel's boxes, sections folding, `,` at 80 columns), `test_security_app` 77 (hostile templates), `test_reconnect` 30 (baseband bytes), `test_rtlsdr` 38 (offset tuning). |
| 2026-11-29 | **Centre spike hidden in the pictures** (E59): after the DC blocker, a zero-IF tuner still shows a band of noise around 0 Hz (about +15 dB over ±8 kHz on the NESDR SMArt XTR, seen by Gustavo on every channel, RTL and HackRF; it leaves the view when zooming, since zoom centres on the dial). `Radio::flattenCentre` draws the bins around DC that stand more than 3 dB above the floor next to them at that floor (at most ±12 kHz; the floor is the median from 12 to 36 kHz each side), in the spectrum and waterfall only: the sound never comes from there (the dial is a quarter span away). On by default; *View ▾ > Hide the centre spike* switches it (saved). `test_reconnect` 27 checks. |
| 2026-11-29 | **Screenshots in the README**: `tools/screenshots.cpp` (`make screenshots`) runs the real interface offscreen on the demo band through Graphicx's TestScreen and saves seven PNGs to `docs/img/` (12x24-pixel cells): the main screen, the control bar, the Device and Radio menus, RTTY, DAB and an 80-column window; the README shows them (the main one replaces the text-art screen). |
| 2026-11-29 | **Control bar** (E58): a row under the toolbar (two rows below 120 columns), at every window width, with Graphicx `SpinBox`es and a `Toggle`: *Freq* (tunes one step per arrow), *Step*, *Filter*, *Vol*, *Mute*, *Squelch*, *Gain* (below the lowest step: automatic), each with clickable arrows and the wheel, calling the same functions as the keys and sliders and showing the current values every frame; a click leaves the keyboard to tuning. Gustavo (2026-11-29): the mouse controls for volume and the rest were not visible; the mouse must do everything the keys do. `test_ui_layout` clicks every arrow (39 checks). |
| 2026-11-29 | **The centre spike removed** (E57): `dsp::DcBlocker` (the JS's DC spike removal, ported with the DSP library) was never run by the program, although its contract says the application runs it on the IQ before the spectrum and the receiver; `Radio::loopOnce` and the replay now do. Zero-IF tuners (the E4000 of the NESDR SMArt XTR, the HackRF) showed a spike at the centre of the span on every frequency; the R82xx's low IF hid it. Regression check in `test_reconnect` (a source with a DC offset: 44.6 dB spike without the blocker, none with it). |
| 2026-11-29 | **The receiver link reconnects by itself** (v0.10.0, R2.6, D34, E56): `Radio::watchLoop`, a thread of its own, watches the samples; a source that sends nothing for 5 s (unplugged, a USB error, a server gone) or did not open at start is reopened every `Radio::kRetrySeconds` (5 s; `setRetrySeconds` for tests), with frequency, gain, ppm, bias-tee and direct sampling set again; the same rule for all three drivers (RTL-SDR, HackRF, SDRconnect, whose own 3 s reconnection is switched off so the Radio's is the only one) and rtl_tcp; the program no longer exits when the receiver is missing at start (`Radio::start(..., keepTrying)`); the Device menu's switch does not keep trying (a receiver that does not open gives the previous one back); `Source::reconnectable()` (files and the demo band, which cannot fail, are not reopened); `Snapshot::sourceDown/sourceStatus/retryIn/reconnects`; the status bar shows *RECEIVER LOST - retry in N s* and a notice when it is lost and back; `--headless` prints both; `tests/test_reconnect.cpp` (19 checks, a simulated stick unplugged and plugged back). |
| 2026-11-29 | **HackRF One and the Device menu** (v0.9.0, D33, E55): `src/hackrf/` (libtuiradio-hackrf: `hackrf::HackRf`, the firmware's vendor requests as libhackrf sends them — board id, firmware version, serial, sample rate with the baseband filter at 3/4 of it, frequency, LNA/VGA/amplifier gain, ppm correction applied to frequency and rate, antenna power, receive streaming on endpoint 0x81; `open(std::unique_ptr<usb::Device>, info)`); the USB layer becomes its own library, `libtuiradio-usb`, shared by both drivers; `app::HackRfSource` (signed samples to unsigned, 2–20 MS/s, 1 MHz–6 GHz, `Source::minSampleRate`, `Source::deviceId`); `app::availableDevices()` / `makeSource()`; `Radio::switchSource` (stops, starts the new source with the current settings, restarts the old one when the new one fails); the **Device ▾** menu, first in the toolbar (key I): every RTL-SDR stick and HackRF board on the bus (scanned when it opens, the current one ticked), the demo band, rtl_tcp and SDRconnect (asking host:port); `--hackrf N`; `--list` shows both kinds; with no RTL-SDR stick, the first HackRF is used; `--gain` up to 120 dB; `tools/hackrf-probe.cpp`; a software gain control in the driver (`setAutoGain`: the board has none; LNA and VGA moved every 0.2 s of samples to keep -26…-12 dBFS, -6 dB at once on clipping, never the RF amplifier); every setting re-sent right after the board starts receiving, as `hackrf_transfer` does; `tests/test_hackrf.cpp` (41 checks, a simulated board, the gain control fed loud and quiet samples). Found by the tests and fixed: `splitGain(1e300)` cast an out-of-range double to int. |
| 2026-11-29 | **Elonics E4000 tuner (Nooelec NESDR SMArt XTR)** (v0.8.0, D32, E54): `src/rtlsdr/Tuner.h` (`detail::Tuner`, the contract every tuner driver implements; `RtlSdr` talks only to it); `R82xx` implements it; `src/rtlsdr/E4000.h/.cpp` (port of librtlsdr's `tuner_e4k.c`: fractional-N PLL, bands, RF tracking and IF filters, LNA/mixer gain, the chip's AGC; zero IF, 52 MHz–2.2 GHz); probed at I2C 0xc8 after the R82xx addresses; the RTL2832U set for a zero-IF tuner (both ADCs, zero-IF mode, no inversion, IF 0), and `leaveDirectSampling` asks the tuner whether to invert; the tuner's filters follow the sample rate (`Tuner::setBandwidth`); `RtlSdr::open(std::unique_ptr<usb::Device>, info)`, `minimumFrequency()`, `maximumFrequency()`, `pllLocked()`; `gains()` per tuner; the program clamps the dial to the source's own top (`Source::maxFrequency`, 2.2 GHz on an E4000), leaves the E4000's -1 dB step out (below 0 means automatic), and gives rtl_tcp the E4000's steps when its header says tuner 1; `tests/test_rtlsdr.cpp` (32 checks, a simulated stick). Found on the air and fixed: with librtlsdr's IF gains the E4000's own AGC made the ADC clip on an ordinary FM station; automatic gain now lowers IF stage 1 to -3 dB. |
| 2026-11-29 | **Final independent security review** (D31, E53): SDRconnect — one IQ message never becomes more than 2²⁰ samples after resampling (dropped and counted instead), and an exception in a message handler drops that message instead of ending the program; recording — a WAV started from the interface is a new numbered file (`createNumberedFile`: never over another file), `--wav` refuses FIFOs, devices and directories without blocking (`openForWriting`: `O_NONBLOCK` + `fstat`), and the file is opened before `Radio::mutex_` is taken (the DSP thread never waits on a slow open); the headless decoder saves pictures as new files (`writeNewFile`); `Store::getInt` clamps whole-number settings as doubles first (`noise_reduction`, `hum_filter` 0/50/60, `voice_cleaner`, `step`; `zoom` / `wf_range` through the slider's range): no int overflow from `1e300`; DAB rejects a sub-channel outside the CIF's 864 capacity units and checks the bound before forming the pointer; memory names and setting keys lose a leading `#`, `;` or `[` (`cleanLead`: they read back as themselves); the DSP thread restarts its loop after an exception; ALSA `hw:C,D` parsed with `strtol` (0–31 each); a forked player closes up to 2²⁰ descriptors; the clock tooltip goes through `printable`; `test_security_app` 70 checks. |
| 2026-11-29 | **Security review, decoders and codecs** (D31): `dec::safeText` (invalid UTF-8 → U+FFFD, C0/DEL/C1 dropped), `dec::safeName` (never a path), `dec::imageWithinLimits` (4 MiB, 8192 px a side, 16 Mpixels) applied to DAB labels/DLS/slide and logo names, DRM labels/text/Journaline/MOT names, ACARS/VDL2 fields, every APRS text; **DAB UEP table entry 45 corrected (128 → 140 CUs; the depuncturer read 768 values past its buffer)** and protections that do not fit their sub-channel refused; empty SPI packet; AX.25 modem below ~6 kHz; NaN/Inf IQ and rates in Receiver (stereo PLL), SignalMonitor, NAVTEX/DSC, RTTY, CW, AudioAnalyzer; DRM below 48 kS/s; Journaline inflate's incomplete distance code (as zlib); AAC/MP2 output kept finite within ±8; caps on MOT/SPI reassembly (≈4 MiB, 8192 segments, 64 SPI objects, 32 files, 8192 directory entries, 16 DRM objects), xHE payload, Journaline pages (1024), DAB FIG tables (1024 each), waiting images (16), units (10 000), DRM sound (120 s); `tests/test_security_decoders.cpp` (64 checks); ~195 million fuzz iterations (35 targets, ASan+UBSan). |
| 2026-11-29 | **Security review, program, network and files** (D31): `src/app/SafeText.*` (`printable`, `csvText`, `fileNamePart`, atomic and new-file writers); **backup / restore** moved into `Store` (`backup`, `restore`, `parseBackup`): only `settings.ini` and `clock.txt`, a hostile tag (`../`) rejects the whole file, ≤ 4 MB, rewritten clean at 0600 — the old code turned the tag into a path (and, by a length typo, never restored anything); SDRconnect: absurd sample rates (1e-300, inf) no longer hang or overflow the resampler, finite numbers only, property table capped (512 names, 16 KB values, cleaned), WebSocket parses each MB, 16 MB message limit, ping floods return at the deadline, close codes checked, peer text cleaned; rtl_tcp: connect/send/receive timeouts, no SIGPIPE, `[IPv6]:port`, values clamped; SIGPIPE ignored; data race on the tuner centre fixed (copied under the lock per block); Linux audio fallback started with fork + execv of an absolute PATH match (no shell), only stdin/out/err inherited, timeouts on write and close; settings written via unique temp file + fsync + rename (0600, directory 0700), logbook opened no-follow 0600, `clock.txt` atomic, pictures / CSV / IQ never overwrite or follow symlinks (`-2`, `-3` …), names from data through `fileNamePart`; logbook CSV formula injection (`= + - @`) neutralised; strict, range-checked options (`--rate` 8 kS/s – 20 MS/s), finite settings, bounded settings and logbook reading; headless output and every Radio text getter cleaned; decoder exceptions caught; decoder audio rates bounded; WAV size limit and NaN samples; null-output clock race; replay with a zero chunk; odd-length IQ files; SDRconnect IQ split into 64 KB blocks; USB strings cleaned, transfer lengths checked and capped; register helpers checked; udev advice `TAG+="uaccess"` (never root); `localtime_r`; `tests/test_security_app.cpp` (62 checks). DAB/DRM slides decoded with Graphicx's `untrustedImageLimits()`. |
| 2026-11-29 | **The interface moves onto Graphicx v1.0.0; TUIRadio draws nothing itself** (v0.7.0, D30). `Ui.cpp` loses its `Prompt` and `DecoderView` widgets, the Canvas snapshot, the header painting, `layout()` (~90 lines of rectangles), the menu/action plumbing and `say()`'s own notice; it gains one Graphicx layout tree (`buildLayout`), one action table (`registerActions`, groups and help lines; the toolbar, its menus and the F1 help come from it), `app.ask`/`confirm`/`message` with validation, `app.notify`, a decoder panel built from `TextView` / `StripView` / `RasterView` / `ListBox`+`TextView`+`ImageView` in a stack, `LevelMeter` and `Plot::setAutoRange` in the audio panel, `ImageComposer` for Snapshot (`Waterfall::keepRows`); `Ui::app()` / `Ui::tick()` for tests; `tests/test_ui_layout.cpp` (24 checks, the real screen offscreen); `make check-no-render` (run by `make test`); the Makefile builds every Graphicx source; `CONTRIBUTING.md`. Fixed on the way: the S-meter column took the space of the mode buttons on narrow windows. |
| 2026-11-29 | **Audio panel and a click for every key** (v0.6.0): `src/dsp/AudioAnalyzer.*` (`dsp::AudioAnalyzer`: the played sound's levels, spectrum, waveform), `tests/test_audio.cpp` (19 checks); Radio taps every block sent to the sound card (receiver, decoder, replay) and gives `audioView()`; Ui gains the audio panel (D28; `v`, *View ▾*, kept as `audio_panel`), an action table shared by keys and menus (D29), the *Tune ▾*, *Radio ▾* and *Memory ▾* menus (*Memory +* and *Scan mem* folded into *Memory ▾*), a larger *View ▾*, menus opened under their button; README's keys table gains a Mouse column. |
| 2026-11-25 | **Moved to its own repository and renamed TUIRadio** (D27): the port's history extracted from offgrid-sdr (5 commits); binary `tuiradio`; libraries `libtuiradio-{rtlsdr,dsp,decoders,codecs,audio,sdrconnect}`; headers installed under `include/tuiradio/`; settings in `~/.config/tuiradio` (`TUIRADIO_CONFIG`); saved files `tuiradio-…`; backup and clock file tags `tuiradio-…`; include guards `TUIRADIO_*`; change markers `TUIRadio:`; demo content renamed (callsign TUIRADIO, RDS PS `TUIRADIO`, DAB "TUIRadio DAB/Plus/Classic", DRM "TUIRadio" / "TUIRadio X", AIS "TUIRADIO EXPLORER"); `TUI.md` became `README.md`; `LICENSE` (GPL-3.0 text) and the needed notices in `licenses/` added. Defect found by the rename and fixed: the DRM decoder let one lucky 8-bit FAC CRC in the other orientation overwrite a station known to be mirrored (now ≥ 3 good FAC blocks are needed). |
| 2026-11-25 | **Phase 5** (v0.5.0): `src/codecs/` (libtuiradio-codecs: `Aac.*` + the FAAD2 port `Aac*.cpp`, `Mp2.*`), `src/sdrconnect/` (libtuiradio-sdrconnect: `WebSocket.*`, `SdrConnect.*`), `src/decoders/Dab*.{h,cpp}`, `Drm*.{h,cpp}`, `src/dsp/AudioFilters.*`, `VoiceCleaner.*`, `RnnoiseModel.cpp`, `AutoMode.*`, `SignalMonitor.*`, `Propagation.*`, `SpectrumTools.*`; tests `test_codecs`, `test_sdrconnect`, `test_filters`, `test_analysis`, `test_decoders_dab`, `test_decoders_drm` with `tests/data/`; Decoder.h gains `Kind::Dab/Drm`, `Service`, `EncodedImage`, decoder sound (`hasAudio`/`audioRate`/`takeAudio`), `services`/`selectService`, `takeImages`; ReceiverConfig gains the filters; Radio gains decoder sound with a jitter buffer (D21), decoder commands and services, centre-on-dial, the upconverter, the 20 s IQ history, replay and IQ saving, AUTO and the Signal Monitor (D22), filter settings; DecoderPlan gains `centerOnDial`; Bands gains the DAB channel table; Source gains SDRconnect; the demo band gains DAB (12A) and two DRM stations (D24); Ui gains AUTO, Filters ▾, Monitor ▾, View ▾, Replay, Save IQ, Snapshot, Setup, Survey, the Monitor tab, the likely-bands lines, DAB/DRM station lists and slides, a two-row toolbar; options `--sdrconnect`, `--upconverter`, `--backup`, `--restore`; version 0.5.0. |
| 2026-11-25 | Defects found in phase 5 and fixed the same day: AUTO added the decoder shift to its frequency, which is already the signal's (D12; RTTY still locked, PSK did not) and skipped the retune when the same decoder was already on; `Kind` names lacked DAB and DRM (`--decoder dab` refused, menu and AUTO could not name them); decoder sound was dropped whole when 0.5 s was queued and topped the sound card to 1.6 s although its ring holds ~1 s (DRM gaps; E42); the fifth side tab did not fit 34 columns (Graphicx compact tabs). |
| 2026-11-25 | **Graphicx**: `Tabs` drop their padding when the padded names would not fit; `tests/test_ui.cpp` 140 checks. |
| 2026-11-25 | **Phase 1 written**: `src/usb`, `src/rtlsdr`, `src/dsp`, `src/audio`, `src/app`, `tools/rtl-probe.cpp`, `tests/test_dsp.cpp`, `Makefile`, `TUI.md`, this file; Graphicx added as the submodule `external/Graphicx`; README.MD points to TUI.md. |
| 2026-11-25 | **Graphicx extended** (Graphicx `c06f4d5`, the submodule's commit): `color.h` (colormaps, themes), `canvas.h` (pixel drawing, two fonts), `ui.h` (Surface, Painter, DotCanvas, Display, layout), `widgets.h` (App and ~25 widgets), events and mouse in `terminal.h`; `tests/test_ui.cpp` (124 checks), `examples/canvas.cpp`, `examples/dashboard.cpp`. The existing picture API is unchanged (its 62 checks still pass). |
| 2026-11-25 | **Phase 4**: `src/decoders/Acars.*`, `Vdl2.*`, `AviationEncoders.*`, `Ais.*`, `AisEncoders.*`, `Ftx.*`, `Ft8.*`, `Callsign.*`, `Heard.*`, `Wspr.*`, `WsprEncoders.*`; tests `test_decoders_aviation.cpp`, `test_decoders_ais.cpp`, `test_decoders_ftx.cpp`, `test_decoders_wspr.cpp`; Decoder.h gains `Kind::Acars/Vdl2/Ais/Ft8/Ft4/Wspr`, `wantsIq`/`processIq` and `setClockOffset`; Radio runs decoders on a worker thread with a bounded job queue (D18), keeps the Heard list, hands FT8/FT4/WSPR slot timings to the clock, passes the dial and the locator; DemoSource gains AM-envelope and burst stations; the demo band gains ACARS, VDL2, AIS, FT8, FT4 and WSPR stations; the Ui gains the Heard tab; options `--locator`. |
| 2026-11-25 | **Phase 3** (Graphicx `b03690b`): `src/decoders/Fax.*`, `Sstv.*`, `PictureEncoders.*`, `Time.*`, `Clock.*`, `TimeEncoders.*`, `Ax25.*`, `Ax25Aprs.cpp`, `Ax25Encoders.*`, `ax25/` (modem, HDLC, frames from AX25Toolkit); tests `test_decoders_picture.cpp`, `test_decoders_time.cpp`, `test_decoders_ax25.cpp`; `src/app/DecoderPlan.*`; Decoder.h gains `Kind::Fax/Sstv/Time/Ax25`, `PictureLine`, `takeLines`, `setTimestamp` and the picture/time fields of `Status`; SampleQueue stamps each block's arrival time; Radio gains a decoder setup hook and picture lines; the demo band gains fax, SSTV, CHU, WWV and APRS (NFM) stations; the Ui gains the toolbar, prompt buttons, frequency-display mouse actions, the picture panel with PNG saving and the corrected clock; headless saves pictures. Graphicx gains `png.h` (PNG writer with its own deflate). |
| 2026-11-25 | Defects found in phase 3 and fixed the same day: the toolbar built in `stopDecoder()` instead of `build()` (an edit landed at the wrong match); the prompt's button row on its border (5 rows, now 6); time decoders saw the computer's clock +0.13–0.15 s late (timestamped when processed and the demo's code made before it started: now stamped on arrival and built at start, E28); the stick overloaded on 144.8 MHz with automatic gain (E30). |
| 2026-11-25 | **Phase 2**: `src/decoders` (libtuiradio-decoders: `Decoder.h` interface + factory, `Cw`, `Rtty`, `Psk`, `Navtex` (+DSC), `Hell`, `Codes`, `FskEncoders`, `PskEncoders`), `tests/test_decoders_fsk.cpp`, `tests/test_decoders_psk.cpp`; `src/app/Store.*`; `examples/fm-radio.cpp`, `examples/decode.cpp`; a README per library; Receiver gains `decoderAudio()` and `carrierOffsetHz()`; DemoSource gains `addAudioStation()` and the demo band carries decoder stations; Radio gains the decoder and the decoder shift (D12); Ui gains the decoder panel, list tabs, prompts, scan, calibration, labels; Makefile builds the libraries. |
| 2026-11-25 | Defects found in phase 2 and fixed the same day: the demo's Hilbert transformer gave LSB (sign) and then no sideband at all (wrong taps visited) — now USB 37 dB over LSB (E19); the carrier offset wandered ±100 Hz with a 1 s average, then started from a transient with an 8 s one — now a cumulative mean after 0.5 s of settling (E21); Hell's signal flag never rose on a real signal (E20); RTTY re-locked at 75 Bd after noise gaps (P13); `Label` name clash in Ui; tab keys tuned instead of switching tabs. |
| 2026-11-25 | Defects found while measuring and fixed the same day: the IQ byte count passed as a sample count (half rate, §10 E5); sound "gaps" counted before the first audio arrived (E7); PI printed through a `double` format (E9); overlapping S-meter labels, list scroll bar over text, clipped clock (E10); 8.4 MB/5.6 s of terminal output cut to 2.9 MB (E11). |

### How to read this document

§0 holds the decisions, §1 the files and build, §2 the requirements (numbered **R**), §3 the architecture, §4–§8
each part as built, §9 the Graphicx contract the program relies on, §10 the evidence (numbered **E**), §11 the open
problems (**P**), §12 the plan for the next phases, §13 the glossary. "As built" means read from the code on
2026-11-25.

## 0. Decisions

### 0.1 The idea in one picture

```
 RTL-SDR stick ──USB──> usb::Device ──> rtlsdr::RtlSdr ─┐
 rtl_tcp server ──TCP────────────────────────────────────┤  u8 IQ blocks
 IQ recording ──file─────────────────────────────────────┼──> app::Source ──> SampleQueue
 dsp::DemoSource ──generated─────────────────────────────┘                        │
                                                                                   v  DSP thread
                                         ┌──────────── app::Radio::loop ──────────────┐
                                         │ convertU8 → SpectrumAnalyzer → spectrum    │
                                         │           → Receiver → audio → AudioOutput │──> speakers
                                         │                              → WAV file    │
                                         └───────────── Snapshot (mutex) ─────────────┘
                                                              │  30 times a second
                                                              v
                                    app::Ui (Graphicx App + widgets) ──> terminal
```

### 0.2 Decisions

| # | Decision | Why |
|---|---|---|
| D1 | **Phased port.** Phase 1 = driver, DSP core (WFM stereo + RDS, NFM, AM, SAM, SSB, CW), spectrum, waterfall, interface, sound, recording. Decoders, DAB/DRM, AUTO and the rest follow in phases 2–5 (§12). | Decided by Gustavo (2026-11-25): the browser version is ~14,000 lines of JavaScript plus DAB/DRM/FT8/AAC engines; one pass would leave most of it unverified. |
| D2 | ~~In the offgrid-sdr repository, beside `index.html`~~ — superseded by D27. | Decided by Gustavo (phase 1). |
| D3 | **GPL-3.0-or-later** for the port; every source file carries `SPDX-License-Identifier: GPL-3.0-or-later`. Graphicx stays MIT. | Decided by Gustavo; required because the port reuses OFFgrid-SDR's code (GPL-3.0-or-later). |
| D4 | **Strict C++11**: every file compiles with `-std=c++11 -pedantic-errors -Werror=c++14-extensions -Werror=c++17-extensions -Wall -Wextra` with no warning. | Gustavo's rule for all his projects ("EVERYTHING must be C++11"). |
| D5 | **No third-party libraries.** USB through the kernel (usbfs) or IOKit; sound through ALSA ioctls or AudioQueue; FFT, filters, RDS written here. | Makes D6 possible and the build a single `make`. |
| D6 | **Fully static on Linux** (`-static`); **OS libraries only on macOS** (libSystem, libc++, IOKit, CoreFoundation, AudioToolbox). | Gustavo: "the build for linux and mac must be fully static". macOS has no static libSystem (Apple does not ship `crt0.o`/static libc), so the Mac binary is as static as macOS allows; `make check-static` shows it. |
| D7 | **The interface is Graphicx.** Everything drawn goes through Graphicx widgets; missing general features were added to Graphicx itself (§9), not to this program. | Gustavo: "extend graphicx to have all the graphics element for design … complete and powerful for all needs". |
| D8 | **Linux sound falls back to a pipe.** If the ALSA device can't be opened (a sound server owns it), raw S16 is piped to `pw-cat`, `pacat` or `aplay`. | Opening `/dev/snd` directly fails on most desktops (PipeWire/PulseAudio); a child process keeps the binary static. |
| D9 | **The RTL-SDR driver ports webrtlsdr**, the driver the browser version uses (Apache-2.0, which follows librtlsdr), not librtlsdr itself. | Same behaviour as the browser version, including its Blog V4 handling and gain model. |
| D11 | **Reusable libraries.** `libtuiradio-rtlsdr` (usb + rtlsdr), `libtuiradio-dsp`, `libtuiradio-decoders`, `libtuiradio-audio`, each with public headers, a README and no dependency on the program; the decoders depend only on the standard library and the DSP library's FFT; every decoder also has its own header. | Gustavo (2026-11-25): "make every decoder and appliable a lib so it can be reused in the future". |
| D12 | **In decoder modes the dial shows the signal's frequency**; the receiver is tuned below it by the decoder's audio centre (RTTY/NAVTEX/DSC 1500 Hz, PSK/HELL 1000 Hz; CW none). | As the browser version (`modeShift`), so listed frequencies are typed as they are. |
| D13 | **Settings in `$XDG_CONFIG_HOME/tuiradio/settings.ini` (else `~/.config/tuiradio`), the log in `logbook.csv` there**; plain text, saved on exit by a write-then-rename. The command line overrides saved settings; `--fresh` ignores them. | Human-readable, editable, no library. |
| D14 | **Everything by mouse too.** A toolbar for every keyboard-only action; OK/Cancel in prompts; click the frequency to type one, wheel over it to tune; click the decoder panel title for the decoder menu. | Gustavo (2026-11-25): "also make sure I can use mouse". |
| D15 | **AX.25 from AX25Toolkit.** The modem (Dire Wolf-derived), HDLC and frame code are copied into `src/decoders/ax25/` with their headers, adapted minimally (namespaces, float input, multi-slicer, two undefined-behaviour fixes); APRS interpretation ported from the browser version. | Gustavo: "also add the ax25 decoding you can also use the AX25ToolKit from my repos". AX25Toolkit has no LICENSE file (P16); Dire Wolf is GPL-2.0-or-later, compatible with D3. |
| D16 | **Pictures are saved as PNG** where tuiradio was started (`tuiradio-FAX-…png`, `tuiradio-SSTV-…png`), when the next picture starts, the decoder stops or the program ends; also headless. | The browser version archives fax charts; PNG via Graphicx's own encoder keeps D5. |
| D17 | **The clock correction is kept in `clock.txt`** (`dec::ClockCorrection::save()`), with the JS sign (offset = PC − true); **T** sets it from a full time code. | Same rules as the browser version (drift from two readings ≥ 0.5 day apart). |
| D18 | **Decoders run on their own thread.** The DSP thread queues each block's decoder input (audio tap or IQ, timestamp, clock offset, dial, centre); the worker creates/resets the decoder and publishes text, pictures, status, Heard notes and slot timings under the Radio mutex. The queue holds about 2 s; older jobs are dropped and counted. | FT8/WSPR slot decodes take 0.2–0.8 s of CPU; on the DSP thread they would stall the sound and overflow the 0.5 s sample queue. |
| D19 | **FT8/FT4/WSPR slot timings correct the clock automatically** (ClockCorrection::applyFtxTimings), as the browser version does. | Same behaviour as the browser version. |
| D20 | **DAB/DRM sound through our own codec library** (libtuiradio-codecs): FAAD2 (AAC-LC, HE-AAC, HE-AAC v2, DRM ER-AAC, 960/1024) and pl_mpeg's MP2 ported to C++11, required (no optional build). Damaged-input changes marked "OFFgrid-SDR" (rebuild on FAAD2 errors 21/23, no implicit SBR when the config says none, DRC gains not sticky). | D5 (no third-party libraries) and the browser version's choice of decoders; output is sample-for-sample FAAD2/pl_mpeg's (E36). |
| D21 | **Decoders with their own sound replace the receiver's**: resampled linearly to the sound card's rate, with volume and mute, through a FIFO that pre-buffers (DRM 1.6 s, DAB 0.4 s) and keeps the card's queue at 0.7 s; more than 4 s waiting drops the oldest. | DRM decodes in 1.2 s windows; the card's ring holds about 1 s; decoder jobs arrive every 0.1–0.3 s (E42). |
| D22 | **AUTO and the Signal Monitor listen to the raw IQ on the DSP thread** (their own mutex; AUTO's analysis ~25 ms once). AUTO's `tuneHz` is the signal's frequency, the dial's meaning in decoder modes (D12); DAB from AUTO must lock within 6 s, else NFM. | Same inputs as the browser version; cheap enough for the DSP thread (monitor < 1 % for 8 signals). |
| D23 | **Clean-up filters off by default except the limiter** (the browser version's default), kept in the settings; they act on AM/SAM/USB/LSB (blanker and hum also CW); decoders hear the audio before them. | With them off the receiver's output is bit for bit what it was (E38). |
| D24 | **The demo band carries DAB and DRM**: the browser version's DAB multiplex on 12A, made on the fly only while the stick is within 300 kHz of it (1.5 MHz wide, ~2 % of a core); DRM's two stations as 48 kS/s loops (11.700 and 11.750 MHz). | A 12 s DAB loop at 2.048 MS/s would be ~190 MB. |
| D25 | **SDRconnect through our own WebSocket client** (RFC 6455, no TLS), its JSON and IQ stream converted to u8 IQ for the same chain. | D5. |
| D26 | **20 s IQ history** (raw bytes, a ring) for *Replay* (a second Receiver following the live settings, paced in real time) and *Save IQ* (`.cu8`). | The browser version's waterfall replay; the saved file plays with `--file`. |
| D27 | **TUIRadio is its own project** in github.com/solariun/TUIRadio, not part of the OFFgrid-SDR fork: everything named TUIRadio / `tuiradio` (binary, libraries, config, files, demo content); OFFgrid-SDR, diddy-boy and every other source are credited in each file, `README.md` and `licenses/`, as the GPL requires. offgrid-sdr keeps a pointer. | Gustavo (2026-11-25): "rename binary and everything, not the same as the offgrid-SDR that is a fork, it is a new project". |
| D28 | **The audio panel shows what is heard now**: every block written to the sound card goes into a 2 s ring (`dsp::AudioAnalyzer`), and the panel reads the window that the card's queue says is playing (DRM's queue is ~0.7 s). Spectrum: 4096-point Hann FFT of (L+R)/2, dBFS (a full-scale sine's bin = 0 dB), rising at once and falling smoothly, spanning the mode's sound (WFM/DAB/DRM 16 kHz, NFM 5 kHz, AM/SAM the filter, SSB the filter + 500 Hz, CW 2 kHz); waveform: 20 ms from a rising zero crossing, its scale following the sound (red when clipping); meters: RMS dBFS over 50 ms, −60 … 0 dB. 6 rows between the waterfall and the decoder panel when the main area has room. | Gustavo (2026-11-29): "add an audio fft waveform for the playing channel audio. also the audio level". |
| D29 | **Every key has something to click.** Key actions live in one table (`bindAction`); the toolbar menus run the same entries and show each key; keys with no other click (arrows, Shift+arrows, PgUp/PgDn, step size, mute, volume, squelch, filter, gain, zoom, waterfall floor/range/colors, Del on a memory, j/k) are in *Tune ▾*, *Radio ▾*, *View ▾*, *Memory ▾*; Tab/Esc only move keyboard focus. | Gustavo (2026-11-29): "all keys must have at least a mouse button of clicable object to interact with". |
| D30 | **TUIRadio composes, Graphicx draws.** No drawing, widget subclass or rectangle arithmetic in `src/app` (`make check-no-render`): the screen is Graphicx widgets in one layout tree, every command one Graphicx action (key, menu item or button, help line), dialogs and notices from the Graphicx App, pictures from Graphicx exports. What TUIRadio needed and Graphicx lacked was added to Graphicx as general features. | Gustavo (2026-11-29): "no TUI render element must be part of the TUIRadio, instead it will use the Graphicx for that". |
| D44 | **ADS-B reads any rate from 2 MS/s, and asks for 2.4 MS/s or more.** A half bit is integrated over the samples it covers (fractions at its edges), so 2.048, 2.4, 2.56, 3.2 and the HackRF's 2–20 MS/s need no resampler; above 8 MS/s magnitudes are summed down to 4–8 MS/s. Below 3 MS/s a sample straddles two half bits and the frame's bits are chosen by a two-state Viterbi over how much of each sample the pulses cover. Two samples a bit (2 and 2.048 MS/s) are ambiguous when a frame is half a sample off and need about 6 dB more (E73), so starting the decoder raises a lower rate to 2.4 MS/s (RTL-SDR) or 4 MS/s (HackRF). DF11 replies carrying an interrogator code are not taken (only acquisition squitters): 128 accepted remainders let a DF17 read half a bit off pass as a DF11 about once in 800 frames (E73). *Rejected:* resampling every rate to 2 MS/s as dump1090 does (loses the HackRF's extra samples, and 2 MS/s is the worst rate); a fixed 2.4 MS/s demodulator (dump1090's 2.4 MHz phase tables: only that rate). | Gustavo (2026-12-02): "1090 MHz Mode S demodulation (2 MS/s or 2.4 MS/s from RTL-SDR, and HackRF if the driver supports it)". |
| D45 | **The world map is in the binary, made once from Natural Earth.** 1:50m coastlines, land borders and lakes (public domain; 98,788 points at 1/1000 degree, 281 kB) converted by `tools/mapgen.cpp` into a small format of our own, committed (`data/maps/`) and compiled in like the band plans; never downloaded. Drawn by a general Graphicx widget (`MapView`: polylines, markers, trails, rings, pan and zoom), so TUIRadio still draws nothing itself (D30). *Rejected:* 1:110m (coasts too coarse at the 100–400 km views a receiver needs); 1:10m (≈ 20× larger for detail a terminal cannot show); shipping the GeoJSON (3.3 MB, a JSON parser at start); a map widget in `src/app` (D30). | Gustavo (2026-12-02): "a Map (have a complete map pre-rendered in the repo)". |
| D46 | **ADS-B takes the main area.** A flight map needs room: while ADS-B runs the spectrum and waterfall (of no use for 1 µs pulses) give way to the map, the aircraft table and the events; **P** gives the usual screen back (the events then go to the decoder panel), remembered. *Rejected:* the map in the decoder panel (a third of the height: unreadable); a second window or tab (Graphicx has one screen). | 2026-12-02 |
| D47 | **SpeedX is linked, not ported; TUIRadio adds only the listener.** SpeedX is Gustavo's own living protocol: its modem, formats and receiver come from its repository as a submodule (`main`), built as one more static library, so a SpeedX change reaches TUIRadio by moving the submodule. What SpeedX has no code for — hearing other stations' links — is TUIRadio's (`SpeedX.cpp`), following `Engine::onData` / `deliverSlots` / `onBroadcast` for every pair of stations. Only the files the receiver needs are built (not its audio, radio, KISS or TUI). For the SDR profiles the IQ is turned into SpeedX's real form (the positive band only, as its HackRF link does) so the same streaming receiver serves every profile. Datagrams are rebuilt only from a session's start (CALL / ACCEPT or slot 0): a slot heard mid-stream may start inside a datagram. *Rejected:* copying SpeedX's sources in (they would drift); a burst-by-burst `receiveIQ` over sliding windows for the SDR profiles (each burst seen many times, reported by a second rule). | Gustavo (2026-12-02): "add it as a submodule … link its libspeedx … add a SpeedX decoder to TUIRadio". |
| D43 | **VARA is read by ear, as the reference does.** The decoder is a port, not a re-derivation: every step, constant and tie-break of vara-by-ear is kept so its output can be compared line for line (E68), and what the reference does not know stays unknown (docs/VARA-HF.md §12.2). It runs on a worker of its own (a look can take seconds) and publishes immutable views, so the panel never waits. AUTO's VARA check is a shape test that can be fooled (Olivia, wide tone modes): the decoder must confirm it. |
| D42 | **The program starts on the receiver used last, if it is plugged in.** A receiver's settings (rate, gain stages) are saved with it; opening another device at start throws them at hardware that cannot use them (D41). Only USB receivers (RTL-SDR, HackRF) are remembered, by serial: a stick or board that is not there now gives the old rule, never an error. A source named on the command line always wins. *Rejected:* remembering the demo band too (a stick plugged in later would be ignored at every start until the menu is used); remembering by bus position (`--device N` order changes when sticks are re-plugged); failing when the saved receiver is absent (the program must start with whatever is there). | Gustavo (2026-11-30): "Yes, add it". |
| D41 | **A source never takes a rate its hardware cannot run: it keeps the one it has.** A rate is a property of one receiver; one saved for a HackRF (2–20 MS/s) means nothing to an RTL-SDR (0.225–3.2 MS/s). The RTL-SDR source refuses an unsupported rate and stays at its own (2.048 MS/s for a new source), as the HackRF source already clamps to its range; and the DSP never runs at a rate of 0. *Rejected:* clamping to the nearest supported rate (20 MS/s would become 3.2 MS/s, which drops samples on most sticks); remembering the last receiver and opening it at start (a feature, not this fix: offered separately); rejecting a 0 rate only in the receiver (the source would still lie about its rate to the spectrum, the recorder and the decoders). | Gustavo (2026-11-30): segmentation fault at start. |
| D40 | **A decoder takes the receiver's rate, not the other way round.** The DAB receiver works at 2.048 MS/s, so it converts whatever comes (mix, decimate, resample) inside the decoder library; the radio never has to drop to a rate a decoder likes, and every program using libtuiradio-decoders gets it. *Rejected:* forcing the source to 2.048 MS/s when DAB starts (a HackRF's 20 MS/s view lost; a source that cannot do 2.048 MS/s, e.g. a HackRF at its 2.0 MS/s minimum, could never decode); converting in the Radio (DAB-only knowledge in the app). | Gustavo (2026-11-30): DAB must work at the HackRF's rates. |
| D39 | **A decoder can always be tuned by hand.** Automatic finding stays the default (nothing regresses), but every value it finds can be set: for RTTY the two tones (dragged on the audio spectrum, where the user sees them), shift, speed and polarity; a hand-set value is never overridden by the automatic search. The same rule applies to the other decoders' controls (designed decoder by decoder). *Rejected:* markers on the RF spectrum (Gustavo: on the audio spectrum, where the tones are); dragging that also sets the speed (a drag places frequencies; the speed is a choice). | Gustavo (2026-11-29): "WE MUST have controls for tweak the decoder to perform on ALL scenarios". |
| D38 | **One JSON reader, strict and bounded, for every JSON file from outside.** `app::Json` reads RFC 8259 JSON with limits (4 MB of text, 64 levels, 200 000 values, 64 kB per string), rejects anything else as a whole, and never throws; numbers must be finite; text is cleaned (`clean`/`printable`) when it leaves the reader for the screen or the settings. *Rejected:* a third-party library (D6: no dependencies); SDRconnect's flat reader (no nesting). | Band plans and bookmark files are written by other people and other programs (D31). |
| D37 | **Band plans are SDR++'s files, built in and extendable.** The 21 files ship in `bandplans/` (unchanged, their authors credited, GPL-3.0 like TUIRadio) and are compiled into the binary (D6: one file to install); a user adds or overrides a plan by dropping its `.json` into `<config>/bandplans/` (same name wins). Bands are a strip with names on the spectrum, never a shade over the signal. *Rejected:* extending `Bands.cpp` per country (re-typing hundreds of rows, no sharing with SDR++); loading only from disk (a missing folder would lose them). | Gustavo (2026-11-29): "load the file, but add a copy on our repo". |
| D36 | **Bookmarks live in named lists, in the same memories.** A memory gains its list's name; the existing Memories tab, scanning and backup keep working on all of them; the Frequency Manager edits one list at a time and exchanges lists with SDR++ in its own JSON, so a list moves between the two programs unchanged. *Rejected:* a separate bookmark store beside the memories (two places for one idea). | Gustavo (2026-11-29): SDR++'s Frequency Manager, Band Plan and theme as the model. |
| D35 | **A receiver's panel shows only what that receiver has; gain changes never run on the sample stream.** Each source offers its own controls (the HackRF its three stages and baseband filter, the RTL-SDR its tuner and RTL AGC) and keeps its own gain settings, so switching device never carries one board's gain meaning to another. A software gain control measures on the USB thread and writes from its own thread, one register per step where possible. *Rejected:* removing the HackRF's software AGC (useful for scanning and for DAB at unknown levels); keeping one shared `gain` (a HackRF figure of 40 dB means something else to an R820T, and -1 meant "tuner AGC" on one and "software control" on the other). | Gustavo (2026-11-29): HackRF "cracking really bad"; "only show what is part of the HackRF"; SDR++'s HackRF panel as the model. |
| D34 | **The receiver link heals itself.** Recovery is the Radio's, not each driver's: one watcher judges by the samples (anything that stops them counts), reopens through the same `Source::start()` every 5 s and re-applies the settings; the same for every driver (RTL-SDR, HackRF, SDRconnect, rtl_tcp); only sources that cannot fail opt out (`reconnectable`). Gustavo (2026-11-29): if the driver fails, the program must keep trying to reconnect every 5 s; all three drivers must comply. | 2026-11-29 |
| D33 | **Receivers are chosen at run time.** The program lists what is on the bus (`availableDevices`) and can change source while running (`Radio::switchSource`), never losing the dial, mode or filters; a source that fails to start gives the previous one back. Each driver is its own library over the shared USB layer. | 2026-11-29 |
| D32 | **One tuner contract.** Every tuner chip is a `detail::Tuner` (name, open/close, frequency, gain, bandwidth, IF, inversion, range, PLL lock, gain steps); `RtlSdr` holds policy only (direct sampling, re-applying after a ppm change) and never names a chip outside `open()`'s probes. A new tuner is one class plus one probe; the library stays usable by other programs without TUIRadio. | 2026-11-29 |
| D31 | **Everything from outside is hostile.** Bits, bytes, lengths, text and pictures received over the air; data from rtl_tcp and SDRconnect peers; files in the config directory and given on the command line. Decoders clean text at the source (`dec::safeText`, `safeName`) and bound every allocation driven by received fields; pictures are checked (`imageWithinLimits`) and decoded with Graphicx's untrusted limits; the program cleans every text it shows, logs or puts in a CSV (`printable`, `csvText`), never builds paths from received data (`fileNamePart`), writes files atomically or as new files without following symlinks, and times out network peers; Graphicx guarantees nothing from a widget's text reaches the terminal as a control or escape. | Anyone with a transmitter can send crafted signals; a receiver must not be a way into the computer or the terminal. Gustavo (2026-11-29): "make a deep secure review". |
| D10 | **No Linux cross-compiler was installed** (`brew install zig` declined by Gustavo, 2026-11-25). | Linux code is syntax-checked against stub headers only until a Linux build is run (P1). |

### 0.3 Development standards: the definition of done

A change is done when: (1) this file describes it; (2) every source compiles under D4 with no warning, on clang
(macOS) and — once P1 is closed — GCC (Linux); (3) `make test` passes (`tests/test_dsp.cpp`, and Graphicx's
`make test`); (4) it was run: on the stick when it touches the driver or the DSP, in a pseudo-terminal capture
when it touches the interface (§10 E8); (5) every new file starts with the header block (title lines, SPDX, File,
Layer, What this file does, How it fits in, Contributing). Commits carry no co-author or "generated by" lines.

## 1. Files and build (normative)

### 1.1 Files

| Path | Contents |
|---|---|
| `src/usb/UsbDevice.h` | `usb::Device`: find, open + claim, control, sync bulk read, async bulk stream |
| `src/usb/UsbLinux.cpp` | Linux usbfs: `/sys/bus/usb/devices` scan, `USBDEVFS_*` ioctls, URB stream thread (`#ifdef __linux__`) |
| `src/usb/UsbMac.cpp` | macOS IOKit: `IOUSBDeviceInterface500` / `IOUSBInterfaceInterface500`, `ReadPipeAsync` on a CFRunLoop thread (`#ifdef __APPLE__`) |
| `src/rtlsdr/RtlSdr.h/.cpp` | `rtlsdr::RtlSdr`, the public driver class; 42 known USB ids |
| `src/rtlsdr/Rtl2832u.h/.cpp` | the RTL2832U demodulator: registers, I2C repeater, GPIO, resampler, IF, FIFO |
| `src/hackrf/HackRf.h/.cpp` | `hackrf::HackRf`, the HackRF One driver (receive), over `src/usb` |
| `src/rtlsdr/Tuner.h` | `detail::Tuner`, the interface every tuner driver implements (D32) |
| `src/rtlsdr/R82xx.h/.cpp` | R820T / R820T2 / R828D tuners, Blog V4 band inputs and upconverter |
| `src/rtlsdr/E4000.h/.cpp` | Elonics E4000 tuner (NESDR SMArt XTR): zero IF, 52 MHz–2.2 GHz |
| `src/dsp/Receiver.h` | public DSP API: `convertU8`, `Mode`, `ReceiverConfig`, `RdsInfo`, `Receiver`, `SpectrumAnalyzer`, `DemoSource` |
| `src/dsp/Receiver.cpp`, `Filters.*`, `Fft.*`, `Rds.*`, `Spectrum.cpp`, `DemoSource.cpp`, `DspCommon.h` | the DSP (§6) |
| `src/audio/AudioOutput.h/.cpp` | `audio::AudioOutput`, `FrameRing`, the null output |
| `src/audio/AudioMac.cpp`, `AudioLinux.cpp` | AudioQueue; ALSA ioctls + pipe fallback |
| `src/app/Source.*` | `SampleQueue`; RTL, rtl_tcp, file and demo sources |
| `src/app/Radio.*` | the engine: DSP thread, tuning, snapshot, WAV recording |
| `src/app/Ui.*` | the terminal interface |
| `src/app/Bands.*`, `Options.*`, `main.cpp` | band plan and frequency text, command line, entry point, headless mode |
| `src/decoders/Decoder.h/.cpp` | the decoder interface, `Kind`, `Status`, `makeDecoder` |
| `src/decoders/Cw.*`, `Rtty.*`, `Psk.*`, `Navtex.*`, `Hell.*`, `Codes.*` | the decoders and their tables (§6b) |
| `src/decoders/FskEncoders.*`, `PskEncoders.*` | signal generators for tests and the demo band |
| `src/app/Store.*` | settings file, memories (in lists), labels, logbook |
| `src/app/Json.*`, `BandPlan.*`, `Bookmarks.*` | the strict JSON reader/writer (D38), SDR++'s band plans (D37), SDR++'s bookmark files (D36) |
| `bandplans/*.json`, `tools/embed.cpp` | SDR++'s 21 band plans (`licenses/sdrpp-bandplans-NOTICE.txt`), built into the program as `build/gen/BandPlanData.cpp` |
| `src/*/README.md` | one per library |
| `examples/fm-radio.cpp`, `examples/decode.cpp` | the libraries used on their own |
| `tools/rtl-probe.cpp` | driver smoke test |
| `tests/test_dsp.cpp`, `tests/test_decoders_fsk.cpp`, `tests/test_decoders_psk.cpp` | self-tests (PASS/FAIL lines, exit code) |
| `src/decoders/Dab*.{h,cpp}`, `Drm*.{h,cpp}` | DAB/DAB+ and DRM receivers, their transmitters (demo, tests) and demo data |
| `src/codecs/` | libtuiradio-codecs: `Aac.h` (`codec::AacDecoder`), `Mp2.h` (`codec::Mp2Decoder`), the FAAD2 port (`Aac*.cpp`/`.h`, internal) |
| `src/dsp/AudioFilters.*`, `VoiceCleaner.*`, `RnnoiseModel.cpp` | noise blanker, noise reduction, hum filter, auto/smart notch, limiter, DC blocker; RNNoise and the voice cleaner |
| `src/dsp/AutoMode.*`, `SignalMonitor.*`, `Propagation.*`, `SpectrumTools.*` | AUTO, the Signal Monitor (+ signal analyser, channel extractor), the propagation guide, peak hold / averaging / alerts |
| `src/sdrconnect/` | libtuiradio-sdrconnect: `WebSocket.*`, `SdrConnect.*` (`sdrc::Client`) |
| `src/decoders/vara/` | the VARA HF receiver (§6e): `VaraCore`, `VaraDsp`, `VaraFsk`, `VaraPsk`, `VaraOfdm`, `VaraControl`, `VaraPayload`, `VaraPhrases`, `VaraOptions`, `VaraTypes`, `Vara` |
| `src/audio/AudioFile.h/.cpp` | `audio::readAudioFile`: WAV (8/16/24/32-bit, float) and FLAC (RFC 9639) |
| `data/vara/` | lessons.flac (the phrase list is learned from it), sample.flac (the demo's beacons); installed to `share/tuiradio/vara` |
| `docs/VARA-HF.md` | the VARA HF protocol as far as it is known |
| `src/decoders/Adsb.h/.cpp`, `AdsbEncoders.h/.cpp` | the Mode S / ADS-B receiver (§6f) and its frame builders and pulse synthesiser |
| `src/app/WorldMap.h/.cpp`, `data/maps/world-50m.bin`, `data/maps/README.md`, `tools/mapgen.cpp` | the built-in world map (D45): its reader, the committed file and its source, the converter |
| `docs/ADS-B.md` | how the ADS-B receiver works, its formats and limits |
| `src/decoders/SpeedX.h/.cpp`, `external/SpeedX` | the SpeedX monitor (§6g); SpeedX itself (submodule, MIT) built as `libspeedx` |
| `tests/data/` | codec reference streams and hashes, the live DAB log |
| `external/Graphicx` | git submodule, MIT |
| `Makefile`, `README.md`, `spec.md`, `.gitignore` | build, user guide, this file |
| `LICENSE`, `licenses/` | GPL-3.0 text; notices of FAAD2, pl_mpeg, Dream, RNNoise, ft8_lib, Journaline, webrtlsdr, signals, vara-by-ear, SpeedX (MIT) |

### 1.2 Make targets (as built)

| Target | Result |
|---|---|
| `make libs` | `build/lib/libtuiradio-{usb,rtlsdr,hackrf,dsp,decoders,codecs,audio,sdrconnect}.a` |
| `make examples` | `bin/example-fm-radio`, `bin/example-decode` |
| `make install` | the libraries into `$(PREFIX)/lib`, headers into `$(PREFIX)/include/tuiradio/{usb,rtlsdr,hackrf,dsp,decoders,decoders/vara,codecs,audio,sdrconnect}`, the VARA recordings into `$(PREFIX)/share/tuiradio/vara` |
| `make` | `bin/tuiradio` (links the four libraries and Graphicx). Linux: `-static -pthread` (R1.1); macOS: `-framework IOKit -framework CoreFoundation -framework AudioToolbox`. Stops with a message when `$(GRAPHICX)/include/graphicx/widgets.h` is missing. |
| `make tools` | `bin/rtl-probe` |
| `make test` | builds and runs every `tests/test_*.cpp` and `make check-no-render` (27 programs, 1,760 checks on 2026-12-02, all passing on macOS; E35 had 16 and 1,090) |
| `make check-static` | macOS: `otool -L bin/tuiradio`; Linux: `file` and `ldd` |
| `make clean` | removes `build/` and `bin/` |
| Variables | `GRAPHICX=path` (default `external/Graphicx`), `STATIC=0` (Linux dynamic), `CXX` |

## 2. Requirements

**R1 Build.** R1.1 Linux: one static executable, no shared library at run time. R1.2 macOS: only OS libraries
(D6). R1.3 Strict C++11 (D4). R1.4 No library beyond the C++ standard library and the OS (D5).

**R2 Sources.** R2.1 RTL-SDR sticks by index (`--device N`, `--list`). R2.2 rtl_tcp (`--tcp host[:port]`,
default port 1234, commands 0x01–0x05, 0x09, 0x0e). R2.3 Raw u8 IQ files (`--file`, `--center`, `--rate`),
played in real time, looped, not tunable outside their span. R2.4 The demo band (`--demo`), in real time.
R2.5 A source never blocks on the DSP: a bounded queue (64 blocks) drops the oldest block and counts it.
R2.6 A receiver that fails, stops sending or is not there at start is reopened every 5 s until it answers, for every
driver (RTL-SDR, HackRF, SDRconnect) and rtl_tcp; the program keeps running and says so; the dial, mode, filters and
decoders carry on (D34).

**R3 Driver.** R3.1 RTL2832U with R820T, R820T2, R828D or Elonics E4000; Blog V4 recognised by its USB strings. R3.2 Sample rates
225,001–300,000 and 900,001–3,200,000 Hz. R3.3 Frequency, ppm, gain steps or AGC, direct sampling, bias-tee.
R3.4 Streaming ≥ 2.4 MS/s without loss. R3.5 Linux: detach `dvb_usb_rtl28xxu`, reattach on close; clear
messages for permission and busy errors.

**R4 Demodulation.** R4.1 WFM: stereo from the 19 kHz pilot with mono fallback, de-emphasis 50/75 µs, RDS (PI,
PS, RadioText, PTY, TP/TA/MS, clock). R4.2 NFM, AM, SAM, USB, LSB, CW (pitch 700 Hz). R4.3 Filter width per
mode (defaults: WFM 150 k, NFM 12.5 k, AM/SAM 10 k, SSB 2.8 k, CW 500 Hz), squelch, volume, AGC.
R4.4 Audio at the output's rate, exact on average. R4.5 Real time with headroom: ≤ 25 % of one core at
2.4 MS/s for WFM stereo + RDS.

**R5 Spectrum.** Windowed FFT (Blackman-Harris), 256–65,536 bins, dBFS (full-scale tone = 0 dB), averaged,
≤ 30 frames/s.

**R6 Sound.** R6.1 Never blocks the DSP. R6.2 Starts silent until ~40 ms is queued; counts real dropouts.
R6.3 Delay bounded to ≤ 250 ms (clock drift). R6.4 WAV recording, 16-bit stereo.

**R7 Interface.** R7.1 Everything usable by keyboard *and* mouse. R7.2 Works from 90 columns (no side panel
below 90, a 28-column panel from 90, 34 from 110). R7.3 Truecolor default, `--256` option. R7.4 Only changed
cells are sent; waterfall at 15 rows/s. R7.5 Every theme from Graphicx. R7.6 The keys of README.md.

**R9 Decoders.** R9.1 One interface (`process` mono audio at any rate ≥ 8 kHz, `takeText`, `status`, `reset`,
`audioCenterHz`; pictures through `takeColumns`). R9.2 CW (speed learned), RTTY (shift 170/200/425/450/850, 45.45/50/75
Bd, polarity found), PSK31/63/125 (speed picked, AFC ±50 Hz), NAVTEX (messages with station/subject/number), DSC
(format, category, nature, MMSIs), Feld Hell (columns). R9.3 No text from noise alone. R9.4 Decoders hear the sound
before squelch and volume. R9.5 Each decoder usable alone (D11).

**R10 Keeping things.** Memories (name, frequency, mode, filter), labels (shown on the spectrum), the log (CSV, UTC),
the settings and each band's last frequency (D13).

**R11 Scan and calibration.** Band scan in the band's step, memory scan; 0.2 s per channel; stop on squelch (or 12
dB over the noise when the squelch is off), resume 2 s after. Calibration from the carrier of a known station:
error = −offset / frequency, added to the ppm correction after confirmation.

**R12 Pictures.** Fax 60/90/120/240 LPM, 1809 px, start/phasing/stop, automatic slant; SSTV Martin M1/M2, Scottie
S1/S2, PD90, PD120 by VIS; drawn as they arrive; saved as PNG (D16).

**R13 Time.** CHU, WWV/WWVH, RWM: the PC clock's error to ±10 ms (measured ±2.5 ms); blocks time-stamped on arrival;
the corrected clock shown and kept (D17).

**R14 AX.25.** 1200 Bd (NFM, VHF), 300 Bd (USB, HF), 9600 Bd (flat audio ≥ 38.4 kHz); FCS checked; APRS interpreted.

**R15 Mouse.** Every action reachable with the mouse (D14).

**R16 Phase 4 decoders.** ACARS (AM), VDL2 (IQ, all channels), AIS (IQ, both channels), FT8, FT4, WSPR (slots by
the corrected clock); countries, distance and bearing from `--locator`; the Heard summary.

**R17 Digital broadcast.** R17.1 DAB/DAB+ from IQ at 2.048 MS/s: lock, FIC, ensemble and stations, DAB+ (HE-AAC
v2) and MP2 sound, DLS text, MOT slideshow, SPI logos, station choice (j/k, mouse), channel stepping 5A–13F.
R17.2 DRM from IQ ≥ 48 kS/s: modes A–D, all occupancies, 4/16/64-QAM, FAC/SDC, services, AAC sound, text, slideshow,
Journaline. R17.3 Sound without gaps once buffered (D21).

**R18 AUTO.** Identify the signal near the dial (by listening, or by frequency) and set mode, tuning and decoder.

**R19 Signal Monitor.** Up to 8 signals measured continuously: level, S/N, transmissions, occupancy, interval,
fades, drift, Follow; CSV log.

**R20 Clean-up filters.** Noise blanker, noise reduction (3 levels), hum filter 50/60 Hz, auto notch, AI voice
cleaner (RNNoise, 4 strengths), limiter with retune mute; persistent (D23).

**R21 Spectrum extras and guides.** Peak hold, averaging, new-signal alerts; likely bands open from the locator;
band survey (FT8 80–10 m).

**R22 Sources and keeping.** SDRconnect (`--sdrconnect`); HF upconverter offset (`--upconverter`); 20 s IQ
history with replay and `.cu8` saving; spectrum/waterfall snapshot PNG; `--backup` / `--restore`.

**R23 Audio panel.** The played sound's spectrum, waveform and L/R levels, in step with the speakers (D28).

**R24 Mouse for every key.** Each key's action is reachable with the mouse, also below 90 columns (D29).

**R25 Security (D31).** R25.1 No decoder or codec reads or writes out of bounds, loops forever or allocates without a
bound on any input (fuzzed under ASan/UBSan). R25.2 No text from outside reaches the terminal, a file name, a CSV
field or a log with control characters. R25.3 No file write follows a symlink or leaves a partial settings file; a
backup can only restore `settings.ini` and `clock.txt`. R25.4 Network peers cannot hang the program or exhaust its
memory. R25.5 No shell sees data from outside.

**R26 ADS-B (D44–D46).** R26.1 Mode S from IQ at any rate from 2 MS/s (RTL-SDR 2.048–3.2, HackRF 2–20). R26.2 CRC-24;
one-bit repair on DF17/18; no frame accepted on a bad parity; address/parity replies only from aircraft already heard.
R26.3 DF0/4/5/11/16/17/18/20/21: callsign, category, positions (CPR global and local), altitudes (25 ft and Gillham),
velocities, squawks, emergencies. R26.4 An aircraft table (address, callsign, squawk, altitude, speed, track,
vertical rate, distance, last seen, messages) with trails; bounded (aircraft, trail, messages). R26.5 A live map of
the whole world from data in the program (never downloaded), aircraft by position, track and altitude, trails,
range rings, pan and zoom by mouse and keys. R26.6 Emergencies (7500/7600/7700, status) stand out.

**R27 SpeedX (D47).** R27.1 Every SpeedX profile: HF-2750 with floor levels (USB audio), FM voice and FM data (an FM
radio's audio), SDR-25/50/100 (the stick's IQ), audio at any rate from 8 kHz. R27.2 Each burst once: header (source,
destination, level, flags), SNR, offset, codewords decoded; short bursts: ACKs and CALL / ACCEPT / RESET / BYE with
callsigns. R27.3 Datagrams rebuilt whole and in order from a session's start, increments combined, broadcasts;
AX.25 frames read as AX.25. R27.4 SpeedX's code used unchanged from its repository.

**R8 Headless.** `--headless N`: one status line per second for N seconds (level, noise, measured rate, DSP load,
sound queue and gaps, drops, stereo, overload, RDS, strongest spectrum peaks).

## 3. Architecture (as built)

**Threads.** (1) The source thread: the USB stream thread (RTL), the socket reader (rtl_tcp), or the pacing thread
(file, demo: one 16,384-sample block whenever ≥ 8,192 samples are due by the wall clock; after a stall of more
than 1 s it skips ahead instead of catching up). (2) The DSP thread (`Radio::loop`): pops a block (50 ms
timeout), applies pending settings, converts, feeds the spectrum and the receiver, writes sound (only while
less than 250 ms is queued), writes the WAV, updates the snapshot; once a second it computes the DSP load,
measured sample rate and overload. (3) The sound thread (Linux) or the AudioQueue callback (macOS). (4) The main
thread: the interface at 30 frames/s, reading `Radio::snapshot` and calling the setters.

**Locking.** One mutex in `Radio` guards the settings, the snapshot and the WAV file; the DSP thread holds it only
to apply changes and to copy results, never while demodulating. `SampleQueue` and `FrameRing` have their own.

**Tuning (as built, `Radio::tune`).** The dial is clamped to 24 kHz–1,766 MHz. While the dial stays within ±40 %
of the span from the stick's centre, only the receiver's offset changes (instant, no USB traffic). Otherwise the
centre moves to dial − span/4 (or + span/4 near 0 Hz), keeping the DC spike off the signal, the queue is cleared
and the sound flushed. A file source never moves; the dial is limited to ±47.5 % of its span.

## 4. USB layer (as built)

`usb::Device::find(ids)` returns `DeviceInfo` (ids, strings, OS path); `open(info, interface, error)` claims
the interface. Linux: `/sys/bus/usb/devices/*` attributes, `/dev/bus/usb/BBB/DDD`, `USBDEVFS_GETDRIVER` /
`USBDEVFS_DISCONNECT` / `USBDEVFS_CLAIMINTERFACE`, `USBDEVFS_CONTROL`, `USBDEVFS_BULK`, a stream of N URBs reaped
with `USBDEVFS_REAPURBNDELAY` after `poll`, `USBDEVFS_CLEAR_HALT` on a stall, `ENODEV`/`POLLHUP` = unplugged;
on close it releases and reconnects the kernel driver. macOS: `IOUSBHostDevice` (fallback `IOUSBDevice`)
matched by vendor/product, `DeviceRequestTO` (fallback `ControlRequestTO`), `ReadPipeTO`, and N `ReadPipeAsync`
in flight on a CFRunLoop thread, resubmitted from each callback; stop = `AbortPipe` and wait for every callback.
Internally failures throw `rtlsdr::detail::IoError`; every public driver call catches it and returns `false`
with `error()` (do not build with `-fno-exceptions`).

## 5. RTL-SDR driver (as built)

Follows webrtlsdr 3.0.7 (D9). Control transfers are retried up to 5 times, 5–25 ms apart, on any failure
(P4). Tuner probing: R820T/R828D at I2C 0x34, then 0x74, then the E4000 at 0xc8 (id 0x40 at register 0x02).
**E4000:** librtlsdr's `tuner_e4k.c` value for value — PLL `Flo = Fosc·(Z + X/65536)/R` (R 48…2 by frequency,
three-phase mixing below 350 MHz), bands at 140/350/1135 MHz, RF filter nearest the band table's centre, the
three IF filters set to the sample rate, gain = LNA + mixer in librtlsdr's 14 steps (-1…42 dB), automatic = the
chip's LNA and mixer AGC with IF stage 1 at -3 dB (an addition, E54); the tuning error of the fractional PLL
(≤ 220 Hz at R 2) is left to the DSP's carrier tracking. **R82xx** gain: webrtlsdr's model, steps of 3.5·k and 3.5·k+2.3
dB from 0 to 52.5 dB (`gains()`), not librtlsdr's 29-entry table. Direct sampling (`setDirectSampling`) takes
effect only below 28.8 MHz and never on a Blog V4, which has its own HF input: below 28.8 MHz the V4 selects its
HF input and upconverter (GPIO 5), 28.8–250 MHz the VHF input, above that UHF. The R82xx bandwidth is the
initialisation value, not changed with the sample rate (P6). Control calls are serialised; the sample callback
must not call `stop()` or `close()`. **Sample rates** (`RtlSdr::supportsRate`): 225 001–300 000 and 900 001–3 200 000 S/s, as librtlsdr; any
other is refused and the rate in use is kept (D41).

## 6. DSP (as built)

**Receiver chain** (`src/dsp/Receiver.cpp`): mixer (NCO) to 0 Hz → stage 1 FIR decimation (WFM to ~320–400
kHz, others to ~48 kHz) → stage 2 for SSB/CW (to ~12 kHz) → channel filter (real low-pass; SSB: complex
one-sided band-pass) → channel power and squelch → demodulator → fractional resampler to the audio rate →
squelch ramp, volume, clip, interleave. WFM: discriminator → RDS decoder on the multiplex; 19 kHz pilot PLL;
L−R from 38 kHz; 15 kHz low-pass with pilot removal; matrix (mono fallback); de-emphasis. NFM: discriminator +
DC removal. AM: envelope / carrier − 1. SAM: carrier PLL (OFFgrid-SDR's DemodSAM). USB/LSB: one-sided signal +
SSB high-pass (OFFgrid-SDR's SsbHighPass) + AGC. CW: narrow filter + BFO at `cwPitchHz` + AGC. Buffers only
grow: no allocation per block once sized.

**RDS** (`Rds.*`): a port of OFFgrid-SDR's RdsDecoder (names kept for cross-porting fixes) with a sturdier sync
rule (P7), RDS and RBDS programme-type tables (RBDS when de-emphasis is 75 µs), the RDS character set as UTF-8,
clock in local time; and an encoder for the demo (groups 0A, 2A, 4A). Changing the offset resets RDS, the pilot
PLL, SAM and the AGC.

**Details (as built):** filter widths are the flat passband (stop band 15 % of the width further out); SSB passes
100 Hz to the width; AGC attack 2 ms, hang 0.3 s (CW 0.5 s), decay 0.3 s, fixed gain ×20 with AGC off; WFM
stereo/mono cross-fade 50 ms; squelch ramp 5 ms; the noise floor is the 25th percentile of an FFT of the bins
outside the channel; SSB/CW audio may be up to ±4 frames off at an instant (exact over time); `process()`
allocates nothing once sized, except the caller's output vector and the RDS strings (~11 times a second).

**Spectrum** (`Spectrum.cpp`): ring of the latest N samples; 4-term Blackman-Harris; |X|²/(Σw)²; exponential
average in linear power; dB; fftshifted. **FFT** (`Fft.*`): radix-2, own code.

**Demo band** (`DemoSource.cpp`): deterministic. In 87.5–108 MHz: WFM stations at every x.3 and x.7 MHz with
pilot, stereo tones or melodies, RDS (`TUIRADIO `, `DEMO FM `, `RADIO 1 `, `CLASSIC ` (mono), `JAZZ 24 `,
`NEWS 24 `). Elsewhere, every 2 MHz: AM music (+0.15), USB voice (+0.45), CW "CQ CQ DE TUIRADIO" (+0.75), LSB
voice (+1.05), NFM tone (+1.35), AM tone (+1.65 MHz); noise at −42 dBFS (less lets the u8 quantiser's intermodulation fall on the regular station grid and garble RDS); output quantised like a stick. Each FM station is a full multiplex with pre-emphasis; the FM deviation is interpolated between programme samples (stepping it made images that broke RDS).

**Interface contract:** `convertU8(bytes, count, out)` takes the **byte** count (E5).

## 7. Sound (as built)

`FrameRing` (1 s at 48 kHz; when full the oldest frames go and an overflow is counted). macOS: AudioQueue,
float32 stereo, 4 × 1,024 frames, primed at 2 buffers (R6.2). Linux: `/dev/snd/pcmC0D0p` (or `--audio hw:C,D`)
with `HW_PARAMS` (RW interleaved, S16_LE, 2 ch, period ≥ 1,024, 4 periods, rate tried: asked, 48,000, 44,100),
`SW_PARAMS` (start at half the buffer, alsa-lib's boundary rule), `PREPARE`, `WRITEI_FRAMES` from a thread,
`PREPARE` again on `EPIPE`; else a pipe (D8). The null output (`--no-audio`, or when no output opens) drains
on the wall clock so timing is unchanged.

## 8. The program (as built)

**The receiver at start** (D42): a source named on the command line; else the receiver saved as `device` (`rtl:SERIAL`
or `hackrf:SERIAL`, written on exit from `Source::deviceId()`) when it is on the bus (`app::startDevice`); else the first
RTL-SDR stick, else the first HackRF. `--fresh` ignores the saved one.

**Options** (`Options.cpp`): as listed by `tuiradio --help` and README.md. Frequencies parse `94.0` (below 2000 =
MHz), `7074k`, `145.8M`, `1090 MHz`, `145.800.000` (dots as group marks), plain Hz.

**The Bands list follows the dial** (Gustavo, 2026-11-29: "the band box must automatically match the channel
set"): when the frequency moves into another band (`bandAt`, the narrowest) or the Bands tab is opened, that band
is selected and scrolled into view; nothing happens while the band stays the same (scrolling by hand is kept) or
outside every band; selecting never tunes.

**Band plan** (`Bands.cpp`): 41 bands in 4 groups (Broadcast: FM, LW, MW, 120–11 m, DAB III; Amateur: 160 m–70
cm; Air & sea: Airband 8.33 kHz, Marine VHF, AIS, NOAA, NAVTEX; Other: PMR446, CB, WWV, The Buzzer, ISM 433),
each with range, start frequency, mode and step; the narrowest band containing a frequency names it; each
band remembers its last frequency for the session.

**Interface** (`Ui.cpp`, v0.7.0: composition only, D30). The layout tree (`buildLayout`):
`column(top fit, body flex, RDS line 1, status 1)`; *top* = `overlay(header background Panel, column(header 3 rows,
toolbar fit))`; *header* = `row(freq BigText fit, unit, column(modes, info, lights) flex ≥ 54, column(S-meter 2 rows,
level history + clock) flex ≤ 45)`; *body* = `responsive().when(110: main | side 34).when(90: main | side
28).otherwise(main)`; *main* = `column(spectrum flex 2, waterfall flex 3 (7-column gutter under the plot's
labels), audio panel 6 rows (shown when the spectrum and waterfall keep 18 rows), decoder stack 33 % ≥ 5)`;
*side* = `column(framed(list panel, tabs + list) flex ≥ 8, framed(controls, 9 rows) 15)`. The decoder stack's
pages: `TextView` (text decoders), `StripView` (Hell), `RasterView` (fax; SSTV with its height, 256 or 496 rows),
and `framed(panel, row(ListBox stations, TextView text with the station's detail as heading, ImageView slide))`
(DAB, DRM); any page's title opens the decoder menu. The action table (`registerActions`): ~80 actions in groups
Tuning, Modes, Radio, Filters, Decoders, View, Memories, Signal Monitor, Tools; the toolbar's menus (Decoder, Tune,
Radio, Filters, Monitor, View, Memory) and buttons are lists of action ids; F1 shows `Actions::helpText`. The
header (rows 0–3): BigText frequency in the 3x5 font with quadrants; mode RadioGroup;
band / step / filter line; eight Leds; Meter −120…−10 dBFS with peak hold and labels; Sparkline of the level;
UTC clock; spectrum Plot with the passband as a shaded band and the dial as a
marker; Waterfall under the plot area; side panel (≥ 90 columns): Bands ListBox, Controls (Volume, Squelch, RF
gain, Auto gain, Filter, Zoom x1–x32, WF floor, WF range, Stereo, Bias-T); RDS line; StatusBar. Spectrum window:
span/zoom, centred on the dial in quarter-window jumps; the DC bin is replaced by its neighbours' mean;
waterfall rows = peak of two frames (15/s); the waterfall floor follows the 20th percentile − 3 dB until the
user moves it. With no widget focused, keys tune (App with `autoFocus = false`, `clearFocus()` on Esc).

**Headless** (`main.cpp`): R8; peaks = local maxima 15 dB over the median, DC excluded, top 5; the carrier offset
and its ppm; with `--decoder`, the decoder's status and each new piece of text (`decoded: …`).

**Phase 2 in the interface (as built).** The side list has three tabs (Bands, Memories, Log; ←/→ switch them while
the list is focused). A decoder (menu on `d`, or `--decoder`) sets the mode (CW for CW, else USB with a 3 kHz
filter and the decoder shift, D12), opens a panel under the waterfall (a third of the main area: wrapped text,
newest at the bottom; Hell: the columns as a half-block picture) titled with the decoder's mode and status, and
adds a green spectrum marker where the decoder expects the tone. The decoder is reset on every retune. Memories
(`M`) are named after the RDS station when there is one; `Del` deletes the selected one. Labels (`l`) within 500 Hz
replace each other; empty text removes. The log (`L`) records UTC time, dial, mode (or the decoder), level, SNR,
RDS station and notes. Scan state: SCAN light amber while moving, green while held on a signal. Calibration (`K`)
needs WFM, NFM or SAM and a signal ≥ 10 dB over the noise, and shows the measured offset, the error and the new
correction before applying it; the ppm is saved.

**Persistence** (`Store.cpp`, D13): `[settings]` key=value; `[bands]` name=Hz; `[memories]` name|Hz|mode|filter;
`[labels]` Hz|text (sorted). Text fields lose `| , " tab CR LF`. Saved on exit: frequency, mode, filter, volume,
squelch, gain, ppm, stereo, de-emphasis, theme, colormap, step, zoom, waterfall range, decoder.

## 8a. Frequency Manager, band plan and theme (as built, D36–D38)

**In plain words.** A *bookmark* is a saved station (name, frequency, mode, bandwidth). Bookmarks sit in named
*lists* ("General", "Shortwave", ...). The Frequency Manager in the Settings panel shows one list at a time:
add the frequency you are on, remove or edit a bookmark, tune to it, and move whole lists in and out of SDR++. A
*band plan* says who uses which frequencies in a country; it is drawn as a coloured strip with names along the
spectrum, so you see at a glance that you are in the 40 m amateur band or the aviation band.

```mermaid
flowchart LR
  F1[bandplans/*.json<br/>in the repo] -->|make: embedded| B[built-in plans]
  F2["&lt;config&gt;/bandplans/*.json"] --> L[BandPlans::load]
  B --> L
  L --> J[app::Json<br/>strict, bounded]
  J --> P[plan: name, country, author, bands]
  P --> S["Plot::spans<br/>strip Top / Bottom"]
  M[settings.ini<br/>[memories] + [lists]] --> FM[Frequency Manager]
  X[SDR++ JSON file] -->|Import| J --> FM
  FM -->|Export| X2[new JSON file]
  FM --> K["Plot::markers<br/>names Top / Bottom"]
```

**Store.** `[memories]` lines are `name|hz|mode|bandwidth|list` (the fifth field missing: "General"); `[lists]`
lines `name|shown` (1 = drawn on the spectrum); a memory's list that has no line is created, shown. Settings:
`fm_list` (the list being edited), `fm_display` (`top`, `bottom`, `off`), `bandplan` (a plan's name, default
"General"), `bandplan_pos` (`top`, `bottom`), `bandplan_on` (0/1, default 1). Names are `cleanLead`ed; at most 256
lists and 10 000 memories (more are dropped on load).

**SDR++ JSON.** Import accepts a list export `{"bookmarks": {NAME: {"frequency": Hz, "bandwidth": Hz, "mode": N}}}`
(into the list being edited) or SDR++'s `frequency_manager_config.json` `{"lists": {LIST: {"bookmarks": {...},
"showOnWaterfall": bool}}}` (every list, merged by name; a bookmark of the same name in the same list is
replaced). Export writes the list being edited as `{"bookmarks": {...}}` to a new file (never over an existing
one, never through a link). SDR++ modes: 0 NFM, 1 WFM, 2 AM, 3 DSB, 4 USB, 5 CW, 6 LSB, 7 RAW. A bookmark with
no finite frequency inside 1 kHz–6 GHz is skipped; a bandwidth outside 0–10 MHz becomes 0 (the mode's default).

**Band plans.** A plan file: `{"name", "country_name", "country_code", "author_name", "author_url", "bands":
[{"name", "type", "start", "end"}]}` (Hz). A band needs a finite `start < end` within 0–300 GHz; at most 2 000
bands per plan, 64 plans. The strip: one row at the top or bottom of the spectrum, each band in view a span of
its type's colour blended halfway into the background, its name centred when it fits; a type's colour is found
by its leading letters (`amateur1` → amateur). The bookmarks' names go to the other edge when both would share
one (band plan Top + bookmarks Top: the names one row below the strip).

**Theme.** The Display section's *Theme* lists the Graphicx themes and *Color map* the waterfall maps ("Theme's
own" first); both apply at once and are saved as before (`theme`, `colormap`). *Trace* draws the spectrum (the audio spectrum is
always *Line*) as a thin dotted line over a soft glow of the theme's colour (*Shaded*, default: only under the line,
45 % of the colour at the top of the plot fading to 5 % at the floor, blended into the theme's background), the line
alone (*Line*), filled to the bottom with dots (*Filled*), or in plain ASCII over the same glow (*ASCII*: `'` `-` `_` by
the height inside the cell, `|` on steep steps; no braille) — Graphicx's `Plot::Style` — saved as `trace` (`shaded`,
`line`, `filled`, `ascii`, `ascii_line`); *ASCII line* is that ASCII line alone, the background untouched.
*Trace color* under it: *Theme* (default; the theme's accent, so it changes with the theme) or a fixed colour for the
spectrum's line and its glow (the series' own colour, `useColor`), nothing else; saved as `trace_color`.

**Bounds (D31).** An import stops adding once the Store holds 10 000 memories (the rest counted as skipped); the
JSON reader's own caps refuse bigger files first; at most 64 files are read from `<config>/bandplans/` (the rest
reported). SDR++'s Netherlands plan has two bands whose end is below their start (a digit missing in its data): they
are dropped, 324 of 326 shown.

## 8b. Decoder controls: RTTY by hand (as built, D39)

**In plain words.** RTTY is two tones: *mark* and *space*. The decoder finds them by itself, but some stations
use a speed or a distance between the tones that the search does not expect, or the signal is too weak for it.
Then you put the two markers on the audio spectrum yourself: **S** on the space tone, **M** on the mark tone.

```mermaid
flowchart LR
  A[Audio spectrum] -- drag S or M --> T[that tone moves<br/>Tones: Manual]
  A -- drag between --> B[both move<br/>shift kept]
  A -- drag S past M --> P[polarity flips<br/>Normal / Reverse]
  C[Settings > Decoder] --> R[RttyDecoder]
  T --> R
  B --> R
  P --> R
  R -- status: tones, shift, speed, inverted --> A
```

**Rules.** The markers show the tones in use: the ones found (Auto) or set (Manual); the higher is mark unless
the polarity is reversed. A press within two columns of a marker drags it; between them drags both; a drag ends
on release. Tones are kept within 50–4000 Hz and at least 20 Hz apart. Changing *Mark* or *Space* in the panel is
Manual too; *Shift* in Manual moves both around their centre to that distance; *Speed* and *Polarity* apply in
both modes. Each change reaches the running decoder at once and is kept for its resets (`Radio::setDecoderSetup`).
Saved: `rtty_tones` (`auto`/`manual`), `rtty_mark`, `rtty_space`, `rtty_shift` (0 = Auto), `rtty_baud` (0 = Auto),
`rtty_polarity` (`auto`/`normal`/`reverse`).

### 8b.2 Every other decoder (as built)

`src/app/DecoderControls.*` holds each decoder's controls as a table; the Ui builds *Settings > Decoder: NAME* from
it while that decoder runs, binds the fields, applies the values (`applyDecoderControls`) to the running decoder at
once and to its resets (`Radio::setDecoderSetup`), draws its markers on the audio spectrum (`audioMarkers`) and lets
them be dragged (the value = the drop point − the marker's offset, kept in range, `clampDecoderValue`). **Auto never
calls the decoder's setter**, so every decoder keeps its own default. Saved as `dec_<key>` (removed when back on
Auto); a hand-edited value outside the control's choices or range is ignored (D31). *Reset to Auto* clears them and
resets the decoder.

| Decoder | Controls (key) | Markers (drag sets) |
|---|---|---|
| CW | Tone Hz (`cw_tone`, 0 = Auto) · Filter width 100–1000 · Tone filter On/Off · Speed 5–60 WPM (`setFixedWpm`) · Sensitivity Normal/Weak (`setSensitivity`) | T (tone) |
| PSK | Tone Hz (`setToneHz`; the AFC now holds around it, not 1000 ± 70) · AFC On/Off · PSK31/63/125 (`setFixedSpeed`) · Squelch Normal/Weak/Off | T (tone) |
| NAVTEX, DSC | Space tone Hz (`setManualSpace`; mark 170 Hz above) · Polarity Auto/Normal/Reverse (`setPolarity`) | S, M (both move) |
| HELL | Tone Hz (`setToneHz`) · Speed trim ±20000 ppm (`setSpeedTrim`) | T |
| FAX | LPM 60/90/120/240 (applied only when it changes: it restarts the picture) · Auto slant · Slant ppm · Centre Hz (`setCenterHz`, ±400 swing) · Invert · *Start now*, *Stop*, *Shift left/right* | B, W (black / white: the centre) |
| SSTV | Tone offset ±300 Hz (`setToneOffset`) · Slant tracking · Force mode (`modeNames`) + *Start mode now* (`startMode`, a picture whose VIS was missed) | Y (sync 1200), L (leader 1900): the offset |
| TIME | Station Auto/CHU/WWV/RWM | — |
| AX.25 | Speed 1200/300/9600 · Slicers 1–5 · Tone offset ±500 Hz (`setToneOffset`) | the two AFSK tones: the offset |
| FT8, FT4 | Deep decoding · Passes 1–3 · Band low/high Hz · My call | — |
| WSPR | Search low/high Hz · Effort More/Most (Fano 2.4 / 20000, 60000 cycles) | — |
| VDL2 | Messages only | — |
| AIS | NMEA in text | — |
| ACARS, DAB, DRM | none: they find everything themselves (DAB/DRM: the service list in the decoder panel) | — |

## 6b. Decoders (as built)

Common: every decoder implements `dec::Decoder` (D11, R9). Audio centres and dial offsets: RTTY/NAVTEX/DSC 1500 Hz
(tones e.g. 1415/1585 Hz; NAVTEX mark = higher tone, DSC a 1 bit = lower tone), PSK/HELL 1000 Hz, CW the tone
anywhere 300–1200 Hz. Ported from OFFgrid-SDR's JavaScript with these documented changes ("Addition to the JS" in the
code): **PSK** ignores a lone 0 before the first character (the JS lost the first character about half the time),
closes its squelch after 2 weak bit centres (the JS printed a stray character after each over), opens only on a
strong idle with a small AFC error, pulls in faster while shut; NaN recovery on every running value. **Hell** has a
tone-over-neighbours detector (tone at 1000 Hz against 500 and 1500 Hz, ≥ 6 dB, 1 s hold) for its signal flag.
**NAVTEX/DSC** find the 170 Hz pair by band energy, keep reading bits once the pair is known, break sync ties by
the phasing symbols, learn DX/RX parity from the phasing, so a single transmission decodes (the JS relied on its
looping demo); `navtexAudio` sends 144 phasing slots (≈10 s, as real stations). **CW** filters ±125 Hz around the
tone it finds by FFT before measuring the level (the JS relied on the receiver's narrow filter). **RTTY** runs a
twin decoder of the opposite polarity and switches when the twin reads better text; text already handed out is
not taken back. The first characters after a pause are lost while the speed is learned (CW, RTTY), as in the JS.

## 6c. Phase 3 decoders (as built)

**Fax** (`Fax.*`): instantaneous frequency from a 1900 Hz mix; states waiting → start tone (300 Hz) → phasing →
receiving → stop (450 Hz); lines assembled from two consecutive rows with an absolute start count (the JS rotated
one row); automatic slant from a line fit of the phasing pulses (≤ 500 ppm, outliers dropped); lines handed out
1.25 s late so the stop-tone trim can still drop them; `startNow()`, `stop()`, `shift()` for manual use.
**SSTV** (`Sstv.*`): pitch by a 1750 Hz mix, four 900 Hz low-pass stages, phase step; VIS → mode; line sync and
drift; the JS's six modes; a fixed 64k pitch ring. **Time** (`Time.*`): carrier found 700–1300 Hz; 5 ms frames;
tick profile per 5 ms of the second (1000 and 1200 Hz: WWV vs WWVH, an addition — the JS never used the 1200 Hz
profile); minute marker (CHU candidates refused while its FSK mark is on); CHU's Bell 103 bytes (seconds 31–39),
WWV's 100 Hz BCD; a single WWV frame accepted only when every bit is clear, else two agreeing frames; the second's
start at the rising frame's bin start (the JS's was 0–5 ms early); lost samples → `timeJump()`. **Clock**
(`Clock.*`): the JS clock rules (offset, source, ≤ 12 measurements, drift from two ≥ 0.5 day apart, 3 days for
hand settings, FT8 nudging). **AX.25** (`Ax25.*`, `ax25/`): up to 5 slicers (Dire Wolf style), DCD, HDLC with FCS
and byte-boundary closing flag, AX.25 address/control/PID, APRS (positions plain/compressed/Mic-E, weather,
messages/acks/bulletins, status, objects, items, telemetry, third-party), distance/bearing from a home.

## 6d. Phase 5 (as built)

**DAB** (`Dab*.cpp`, D20): the browser version's receiver, mode I at exactly 2.048 MS/s: null-symbol/guard
correlation lock with a re-lock that forgives gaps, coarse and fine frequency (±40 kHz), DQPSK, FIC (FIGs 0/1/2:
ensemble, services, sub-channels, labels, programme types), time de-interleaving, EEP/UEP, Viterbi, energy
dispersal; DAB+ super frames (fire code, RS(120,110)) → AUs → AAC; MP2 frames; X-PAD: DLS, MOT slideshow; the SPI
logo service. A dial within 768 kHz of a channel names it; the stick's offset from the centre is mixed out.
Default station: the first in label order about 3 s after the list is complete. **DRM** (`Drm*.cpp`): front end
(mix, decimate to 48 kHz, 16 kHz cut), mode/timing from the guard correlation, followed fine frequency, carrier
offset from the frequency pilots, frame start from the time references, pilot-based channel estimate, FAC, SDC
(4/16-QAM), MSC cell de-interleaving and multilevel Viterbi with iterated passes; AAC super frames → AUs (the CRC
byte goes to the codec, which checks it); text messages, packet mode, MOT slideshow, Journaline (with inflate). A
6 s window analysed every 1.2 s of signal (sample-counted, deterministic). **Codecs** (`src/codecs`, D20).
**Sound** (D21). **AUTO** (`AutoMode.*`, D22): ~2 s of IQ near the dial: FSK shift/baud, PSK, Morse, OOK, FM, AM,
carrier, SSB (carrier from voice harmonics), FT8/WSPR/time by frequency and content, a flat 10 kHz block = DRM;
by frequency alone DAB, airband/ACARS/VDL2, AIS, APRS, PMR446, CB, marine, FM broadcast; one more listen, then a
fall-back. **Signal Monitor** (`SignalMonitor.*`): its own ~100 Hz-bin spectrum, 10 measurements a second,
transmissions by hysteresis, Follow moves the band with the signal's centre. **Filters** (`AudioFilters.*`,
`VoiceCleaner.*`, D23): order hum → auto notch → smart notch → voice cleaner → noise reduction → retune mute →
limiter → squelch/volume; the blanker on a copy of the raw IQ. **Propagation** (`Propagation.*`): MUF/LUF from the
sun's elevation at the place (locator, else the time zone), bands rated open / possible / unlikely. **Alerts**
(`SpectrumTools.*`): a signal where nothing was for 2 minutes, after 10 s of learning. **Interface**: toolbar
(wraps to row 4), Filters ▾ / Monitor ▾ / View ▾ menus, keys A, F, O, j/k; the Monitor tab (two lines a signal);
the Heard tab opens with the likely-bands lines; watched signals shaded on the spectrum, alerts marked "new";
DAB/DRM: station list, text and the latest slide in the decoder panel.

## 6e. VARA HF (as built)

**Receiver** (`src/decoders/vara/`, D43): a line-by-line port of vara-by-ear; its output is the reference's,
line for line, on both shipped recordings (E61). One stretch of 48 kHz USB audio (signal centred on 1500 Hz) is
padded 5.5 s each side and searched in the reference's order: PSK levels, OFDM levels, tone-shift levels, CQ
callsign frames (500 Hz level 15), then control frames, Morse and the tuning tone; events are sorted by time,
broadcasts read, connected transmissions assembled. **Seeds**: the table and whitening generator states are learned
from tone-shift frames (pilot agreement over 65,536 table states, then the whitening state from the checksum) unless
given; the live decoder keeps them in `vara_seeds`. **Phrases**: `vara-phrases.bin` in the settings folder, else
learned once from `data/vara/lessons.flac` (its 2300 Hz OFDM frames, levels 10–14) and written atomically.
**Live, online** (`VaraDecoder` on `modem::LiveReceiver`, `src/modem/`, the VARA-Modem API, the same files in both
repositories): audio resampled to 48 kHz; the last `window` seconds (default 8, 6–60) examined every quarter
window (at least 2 s) on the receiver's worker; until the seeds are known a search runs at most every 6 s on up to a
minute kept, then that minute is decoded once; each event reported once (same kind and bytes within 1.5 s), from
the first look that holds all of it; control frames wait 2 s after their end; a look slower than the hop is flagged
("falling behind"). A beacon is on the panel about 2 s after it ends (E71).
`VaraView` (immutable snapshot, any thread): state, seeds, the seed search's histogram, the last 400 events with
their tone traces and constellations, the spectrogram of the last look (0–3 kHz, 128 × 23.4 Hz). **Recordings**:
`decodeRecording` reads WAV or FLAC (`audio::readAudioFile`), any rate (to 48 kHz as the reference does).
**AUTO** (`AutoMode.cpp`, check 0c, before the tone and voice checks): windows of each VARA width (500–650,
2250–2350, 2700–2800 Hz) slide across the ±3.7 kHz view; a fit needs its inside 6 dB above narrow strips just
outside both edges, those strips within 4 dB of the noise floor (IQ: the view's median), the inside flat
(interquartile spread < 6 dB, no peak 10 dB over the median), and not within 5 kHz of an SSTV calling frequency;
the narrowest fitting width wins; the dial is 1500 Hz below the midpoint of the block's −3 dB edges. The result
`needsConfirm`: the Ui keeps VARA only when the decoder learns the seeds or decodes a frame within 90 s.

## 6f. ADS-B / Mode S (as built, D44–D46)

**Demodulator** (`AdsbDecoder::processIq`): |IQ| per sample (NaN/Inf as 0), summed in groups of ⌊rate / 4 MS/s⌋
(≥ 8 MS/s → 4–8 MS/s), a prefix sum for integrals over fractional sample spans; the noise is the median of every
8th magnitude of each block, smoothed (0.7/0.3). At each start position (steps of ⌈(1 / samples-per-µs) / 0.17⌉
phases a sample: 3 at 2–2.9 MS/s, 2 at 3.2–5.8, 1 above) the preamble test: pulses 0–0.5, 1–1.5 µs above the
threshold (noise × 10^(dB/20), default 6 dB) and twice the 1.5–3.5 µs gap; all four pulses (also 3.5–4, 4.5–5 µs)
at least 0.7 of the threshold and 1.6× the gaps 1.5–3.5 and 5–7.5 µs; the passing phases ranked by pulses minus
the two short gaps (0.5–1, 4–4.5 µs). Bits: from 3 MS/s the energy of each bit's two halves compared; below, a
two-state Viterbi (state = the previous bit) where each sample, given to the bit its end falls in, is predicted as
noise + (pulses − noise) × the share of it covered by the high half bits, squared error, then run again to the
frame's length with a quiet bit-time after it. Clean CRC first on every ranked phase; only then one bit mended on
the best phase (DF17/18). After a frame, the scan skips past it. Buffers keep what a frame may still need
(≈ 120 µs) across blocks.
**Parsing** (`modesParse`, fields as in "The 1090 MHz Riddle"): DF0/16 (VS, AC13), DF4/20 (FS, AC13; DF20 MB = 0x20
→ BDS 2,0 callsign), DF5/21 (FS, ID13 squawk), DF11 (CA, AA; remainder 0 only), DF17/18 TC 1–4 (category, 8
characters A–Z 0–9 space, else none), 5–8 (movement, track, CPR), 9–18 (AC12), 20–22 (GNSS height, m → ft),
19 (subtypes 1–2 ground speed and track, 3–4 heading and IAS/TAS; vertical rate and its source), 28 (emergency,
squawk), 29 (selected altitude), 31 (version). Altitudes: Q = 1 → 25 n − 1000 ft; Q = 0 → Gillham (the 13-bit form,
M = 0 inserted for AC12) by the exclusive-or cascade; M = 1 (metres) → none. **CPR**: global (NL equal for both
latitudes, the newest frame's position), local (from the aircraft's fix of < 60 s, or the receiver: refused beyond
333 km), surface local only (90° zones). A fix implying more than 2800 km/h from the last one is dropped.
**Table** (`AdsbAircraft`): merged per address; trail point at most once a second (last replaced within the second),
`setTrailLength` (400); forgotten after `setForgetSeconds` (300 s); `setMaxAircraft` (2000, least recently heard out),
`setMaxMessages` (500); emergencies: squawk 7500 → 5 (unlawful), 7600 → 4 (no comms), 7700 → 1, or TC 28's state.
**Text**: events (new aircraft, callsign, squawk, emergency, first position with distance and bearing), or every
message (`setAllMessagesInText`), optionally with AVR lines.
**Program**: `planDecoder` AM, centred on the dial; the Ui raises the rate (D44); the Radio copies the table every
0.5 s for the screen (`adsbAircraft`, `adsbHome`), sets the decoder's receiver position from the locator when its
settings give none; the screen (D46): `framed(adsbPanel, map | table / events)`, a column below 130 columns.

## 6g. SpeedX (as built, D47)

**Input** (`SpeedxDecoder::process` / `processIq`): audio profiles — the decoder audio (before squelch and volume)
resampled to 48 kHz by `dsp::detail::Resampler` (flat to the profile's top + 200 Hz) unless already 48 kHz; SDR
profiles (rate r_p = 96, 144, 252 kS/s) — the stick's IQ multiplied by exp(−j2π(dial − centre + r_p/4)t), so the
band (lowHz..highHz above the dial) lies around 0 Hz; integer decimation to at least 4 r_p (`FirDecimator`, 511 taps
at most, 60 dB) and `Resampler` to r_p, flat to the band's farthest edge from r_p/4 and stopped just past it; then
each output sample turned a quarter turn more (the band back to 0..r_p/2, negative frequencies suppressed) and its
real part pushed: SpeedX's real form. NaN/Inf and values beyond 1e6 become 0. **Receiver**: `sxlive::StreamReceiver`
(hop 0.1 s, floor look every 0.5 s, 45 s kept; floor bursts only for HF-2750). **Each burst** (`SpeedxBurstInfo`):
its end (stream seconds, or Unix after `setTimestamp`), floor or OFDM, header (level and its name, kind = flags & 3,
`kIncrement`, source, destination, codewords), SNR, offset; a line `[t] SRC>DST kind level · SNR · offset · what`.
Short bursts: `decodeAck` (next slot & 0xFF, bitmap count, SNR heard) or `decodeControl` (type, callsign — names the
source's hash —, session; ACCEPT: the CALL's SNR). A CALL or ACCEPT with a session id new for the pair restarts
both directions' streams (slot 0 expected); RESET and BYE end them. **Data**: per direction, as `Engine::onData`
(an increment burst's first k codewords added to the k soft codewords kept from the last data burst at the same
LDPC size and decoded; what fails is kept in order), the decoded codewords' slots `[number & 0xFF][116 bytes]`
placed within 128 ahead of the next expected, then the stream `[length 2][bytes]` read in order as
`Engine::deliverSlots`. A stream not started (no CALL / ACCEPT heard) starts at a slot numbered 0 if nothing was
held yet; other slots are counted as "not placed". **Broadcasts** as `Engine::onBroadcast`. **Datagrams**
(`SpeedxDatagram`): AX.25 when `ax25ParseFrame` accepts them (monitor line, APRS), else printable bytes (200 at most);
optional hex. Bounds: 2000 bursts and datagrams kept, 512 stations / streams / sessions, a datagram ≤ 65 535 bytes,
text ≤ 1 MB. **Program**: `Radio` queues both the audio tap and the IQ for SpeedX (`decoderBoth_`), the decoder takes
the one its profile wants (`wantsIq`).

## 9. Graphicx contract (as built)

Since v0.7.0 TUIRadio needs Graphicx v1.0.0 (submodule `external/Graphicx`; documented in its `docs/` and
`spec.md`): `App` (`run`, `setLayout`, `screen`, `notify`, `actions`/`trigger`, `message`/`ask`/`confirm`,
`onUnhandled`, `focus`/`clearFocus`), `layout.h` (column, row, stack, overlay, framed, responsive, spacer, fit /
flex / fixed / percent with `atLeast`/`atMost`, `padding`, `showIf`, `page`), `actions.h` (actions with keys,
`keyText`, `label`, `checked`, `enabled`, `group`, `help`; `Toolbar` with `menu`/`action`/`activate`),
`views.h` (`TextView`, `StripView`, `RasterView`, `LevelMeter`), `export.h` (`ImageComposer`, `waterfallRows`),
`testing.h` (`TestScreen`, tests only), `Plot::setAutoRange`, `Waterfall::keepRows`, `Panel::onTitleClick`, and
the features below. The program relies on these Graphicx features, added for it (MIT):
`terminal::Session::enableMouse/readEvent`, `terminal::parseEvent` (SGR 1006 mouse, modifiers, F-keys,
kitty `u` keys, UTF-8); `ui::Surface/Painter/Display` (only changed cells; since E11 only changed colors are
sent; synchronized output); `ui::DotCanvas`; `PixelMode` HalfBlocks/Quadrants/Braille/Ascii; `ui::App` (focus,
mouse capture, popups, `bindKey`, `onUnhandled`, `onLayout`, `autoFocus`, `clearFocus`); widgets `BigText`,
`RadioGroup`, `Led`, `Meter`, `Sparkline`, `Plot` (bands, markers, max decimation, `onMouse`), `Waterfall`
(`addRow`, markers, colormap), `ListBox`, `Slider`, `Toggle`, `Panel`, `Label`, `StatusBar`, `Dialog`, `Menu`
(checked items), `Tabs` (compact when narrow), `gfx::loadImageFromMemory` (slides), `savePng`, and
`color.h` themes/colormaps, and `maps.h` `MapView` (setLines, markers with heading, label, detail, highlight
and trail, setCenter, setSpanKm, setHome, setRings, onSelect; since v0.15.0, Graphicx `bff3bb9`). A Graphicx change
that alters these is a change to this program.

## 10. Validation evidence

All on 2026-11-25, macOS (Apple clang 21), unless stated.

| # | What | Result |
|---|---|---|
| E1 | Strict C++11 (D4) over the 22 sources of `src/`, `tools/`, `tests/`; `UsbLinux.cpp` and `AudioLinux.cpp` with `-D__linux__` against stub kernel headers | no error, no warning |
| E2 | `make check-static` | IOKit, CoreFoundation, AudioToolbox, libc++, libSystem only |
| E3 | `rtl-probe` on a Nooelec NESDR SMArt v5 | found `0bda:2838`, tuner R820T, 8,192,000 bytes in 2.02 s = 4.064 MB/s (expected 4.096), loss estimate 1 transfer (start-up timing) |
| E4 | Driver against a mock USB device (agent test) | tuner at 0x34; 2.048 MS/s exact; 100 MHz → 99,999,983 Hz, PLL locked; IF 3,569,993 Hz |
| E5 | Demo, headless | before the fix 1.02 MS/s (bytes passed as samples); after 2.046–2.053 MS/s |
| E6 | Demo 100.3 MHz, headless 6 s | −28 dBFS, SNR 31 dB, STEREO, RDS PI C201 "RADIO 1 " Pop Music, RadioText complete by t=3 s, DSP 5 % |
| E7 | Stick, 94.0 / 99.4 MHz, headless | GLOW FM (PI 8441, RT "Het ritme van de Brainport") and VERONICA (PI 83E1), STEREO, RDS groups ~11/s; with sound 20 s: 2.048 MS/s every second, 0 gaps (after the priming fix; 25 at start-up before it), 0 drops, sound delay 75–91 ms |
| E8 | Interface in a 160x46 pseudo-terminal, demo and stick, captured and rendered (tty2html) | every element of §8 present; zoom, tuning and help dialog respond; layout checked at cell level |
| E9 | RDS PI in the interface | was "PI 0000" (an integer through a `double` format), now "PI C201" |
| E10 | Layout | S-meter labels no longer overlap; list text clear of the scroll bar; clock fits |
| E11 | Terminal output, 5.6 s demo at 160x46 | 8.4 MB before; 2.9 MB truecolor / 2.6 MB with `--256` after (changed-colors-only SGR, waterfall 15 rows/s) |
| E12 | WAV of 6 s from VERONICA | 289,537 frames at 48 kHz (6.03 s), RMS L 0.103 R 0.103, L−R 0.074 (real stereo) |
| E13 | DSP self-test (`make test`, 82 checks, ~5 s) | **all pass** (also clean under ASan+UBSan): FFT tone at −0.00 dBFS, leakage < −147 dB; resampler 480,000–480,001 frames in 10 s at 2.048 and 2.4 MS/s; blocks of 0–13 samples equal one big block; FM demo: levels within 0.1 dB, pilot on the stereo stations only, RDS PS in 0.45–0.70 s, tones 1000.0/1500.0 Hz, stereo separation ~25.7 dB, PI/RT/PTY/clock exact; HF demo: AM/SAM/NFM tones 1000.0 Hz, CW 700.0 Hz, ≥ 99.7 % of SSB energy in 100–3000 Hz, opposite sideband rejected by 79.7 dB, squelched empty channel silent. Cost at 2.4 MS/s (Apple M2, `-O2`): WFM stereo+RDS 5.3 % of a core, NFM 2.2 %, AM 2.2 %, SAM 2.4 %, USB/LSB 2.0 %, CW 2.1 %; demo generator 5.0 % |
| E15 | Decoder self-tests | `test_decoders_fsk` 62/62 (overs separated by loud noise gaps decode one by one at 45.45/170 and 50/450, speed kept; CW 20/35 WPM within 2 %, tone ±0.4 Hz; RTTY 45.45/170 and 50/450 normal and reversed; NAVTEX exact with header; DSC 4/4 calls; reset; 20 s of noise gives no text; 48 and 12 kHz at 15 dB SNR in 3 kHz). `test_decoders_psk` 62/62 (PSK31/63/125 exact at 10 dB SNR on tone and 30 Hz off, ±50 Hz AFC, speed picked, mid-over start, speed change, NaN/Inf, 60 s of noise gives no text; Hell 59/59 letters, signal flag up in every over and never on noise) |
| E16 | Decoder CPU (Apple, 48 kHz audio) | CW ~1530×, RTTY ~800×, NAVTEX ~1670×, DSC ~1660×, PSK (3 speeds) ~768×, Hell ~667× real time |
| E17 | Demo band through the whole radio (IQ → receiver → decoder), headless 25–40 s | RTTY 50/450 at 7.355 MHz ✓; PSK31 14.071 MHz and PSK63 7.0425 MHz exact; NAVTEX 518 kHz the whole message with header; DSC 8414.5 kHz both calls (safety, distress "sinking", MMSIs); CW 7.275 MHz 20 WPM ("RQ CQ DE TUIRADIO TUIRADIO K": the first letter after each pause is lost, as in the JS); Hell the picture readable; RTTY 45.45/170 at 7.312 MHz: every over after the first exact ("UUQ DE …" on the first while the speed is learned, P14) after the P13 fix |
| E18 | Interface (pty capture, temporary config dir) | PSK decoder panel shows the text; `M` wrote `PSK31 demo\|14071000\|USB\|3000`, `l` wrote the label, `L` appended `…,14071000,PSK,-46.5,23.2,,nice signal`; PSK light on |
| E19 | Demo audio stations: a 1 kHz tone at 10.5 MHz received in USB and LSB | USB −32.0 dBFS, audio RMS 0.357; LSB −69.2 dBFS, RMS 0.0045 (37 dB) |
| E20 | Hell signal flag on the demo station through the radio | was "searching" (contrast 44 % < 0.45); now up 78 of 80 quarter-seconds (down only in the gaps' tails) |
| E21 | Calibration on the stick, 24 s per station | GLOW FM 94.0 MHz: +43.8 Hz → −0.47 ppm (steady from 4 s: −0.45…−0.49); VERONICA 99.4 MHz: +31.8 Hz → −0.32 ppm; agreement 0.15 ppm (station tolerance, multipath); the NESDR SMArt v5 has a 0.5 ppm TCXO |
| E22 | `example-fm-radio` (driver + DSP + audio libraries only) on the stick | GLOW FM in stereo with RDS text, through the speakers |
| E23 | Phase 3 self-tests | `test_decoders_picture` 38/38 (fax 60/120/240 LPM and SSTV ×6 at 48/12 kHz, ±100 ppm sender clock, 20 dB: MAE fax 10–13, SSTV 5–9.5 of 255, aligned; no picture from noise); `test_decoders_time` 128/128 (CHU, WWV, WWVH, RWM at 48/12 kHz with the PC clock −0.4/+2.3 s: offset error 0.0 ms frame-aligned, ≤ 2.75 ms over all alignments; WWV vs WWVH named; lost samples; no time from noise; ClockCorrection drift, save/load); `test_decoders_ax25` 60/60 (7 packets byte-exact at 48/44.1/22.05/12 kHz, ±2 % tone/clock, de-emphasis, 300 and 9600 Bd, bad FCS rejected, APRS fields, no frames from 60 s of noise; ASan/UBSan clean) |
| E24 | Phase 3 CPU (48 kHz) | fax ~1240×, SSTV ~2430×, time ~1050–1150×, AX.25 1200 Bd with 5 slicers ~107× real time |
| E25 | APRS demo station through the radio (NFM, 1200 Bd), 40 s | all 7 packets, fully interpreted (Mic-E car 61 km/h 135°, weather 12.2 °C 270° 19 km/h 1014.2 hPa 78 %, message, status, object, walker, balloon 9,510 m) |
| E26 | Time demo stations through the radio | CHU 7850 kHz: ticks, minute, full code "2026-11-25 13:02:37 UTC"; WWV 10 MHz: ticks, minute, 49 bits, full code "13:03:00 UTC" |
| E27 | Picture demo stations through the radio | fax 7880 kHz: a chart, then phasing of the next; SSTV 14.230 MHz Martin M1: picture 1 complete, picture 2 started |
| E28 | Time-stamping | before: the demo's time stations read the PC clock +0.13–0.15 s off (should be ~0). After stamping blocks on arrival and locking the demo stations to the clock: CHU +0.005 and +0.010 s over two minutes, WWV +0.005 s (full codes); the decoder alone, fed the encoders' audio with exact stamps at fractions 0/0.37/0.73: +0.000 s |
| E29 | Pictures saved headless from the demo band | `tuiradio-SSTV-…-1.png` 320×256 (colour test card, no slant), `tuiradio-FAX-…-1.png` 1809×198 (chart, straight); viewed |
| E30 | Live APRS on the stick, 144.800 MHz NFM | automatic gain: OVERLOAD at −30 dBFS, 0 frames in 3 min; fixed 28 dB: no overload, channel at the noise floor (−50 dBFS) all 5 min, 0 frames — nothing received (antenna / local traffic), so not a decoder result (P19) |
| E30b | Phase 4 self-tests | aviation 38/38 (ACARS 4 demo messages exact at 48/12 kHz, bad CRC rejected; VDL2 5 frames on 3 channels at once at 2.048/2.4 MS/s +250 Hz; 7 % of a core for 10 channels); AIS 50/50 (both channels at once, ±1 kHz, 98 % at 16 dB SNR, gpsd's AIVDM re-encoded byte-exact, 2 % of a core); FT8/FT4 156/156 (encoder identical to ft8_lib on 7 references, every message type, FT8 15/15 to −18 dB and FT4 8/8 to −12 dB with the PC clock ±2 s corrected, dt ≤ 10 ms; ~0.5 s a slot); WSPR 39/39 (K1ABC FN42 37 reference symbols identical, 4 stations to −26 dB, clock 40 s out found and measured to 0.02 s, stick error measured; ~0.7 s a slot). All suites: 715 checks pass |
| E31 | Phase 4 demo band through the radio | ACARS all messages; VDL2 3 channels with ACARS-over-AVLC, acks, ATN; AIS both channels, 6 vessels with every field; WSPR G4OGR and K1OGS at −22/−26 dB, dt +0.0 s, RF 14.097062/14.097131 MHz (after placing the demo 1 s into the slot and passing the dial); FT8 8–10 decodes a slot with countries and distances from JO21, dt +0.0 s; FT4 contest exchange; DSP thread 2–3 %, 0 gaps, 0 drops |
| E32 | Heard tab (pty capture) | "20 m: 7 stations, 7 countries" after a minute of FT8 demo |
| E33 | **Live on the stick** | **VDL2 136.975 MHz: a real frame, 486649 (Netherlands) → ground, PH-CDQ, flight CD040P, label H1** (3 min, gain 28 dB); ACARS 131.725 MHz: none in 3 min; AIS 162.000 MHz: none in 4 min (inland, indoor antenna) |
| E34 | Strict C++11 (D4) over all 139 sources (`src/`, `tests/`, `examples/`, `tools/`, Graphicx) | no error, no warning |
| E35 | `make test`, 16 programs | **1,090 checks, 0 failed**: codecs 102, DAB 33, DRM 55, filters 49 (53 with the RNNoise reference file), analysis 61, SDRconnect 75, DSP 82, and the phase 2–4 suites unchanged |
| E36 | Codecs vs the original C (scratch harnesses) | every test stream bit-identical to FAAD2 / pl_mpeg; 180k damaged AUs differential: 0 mismatches; 3,059 random MP2 frames identical; ASan+UBSan 200k damaged units clean; real time ×530 (DRM) to ×3600 (MP2) |
| E37 | DAB / DRM self-tests | DAB: the demo multiplex's 845/848 AUs byte-identical, 0 bad super frames, DLS, 2 slides, 4 logos, sound RMS 0.10; at 6 dB SNR, 150 kHz off centre, an SFN echo and 50,000 lost samples still decodes. DRM: 660 AUs byte-exact and 660 decoded to PCM (RMS 0.118), text, PNG, 4 Journaline pages; modes A–D, 5–20 kHz, 16/64-QAM, echo, mirrored, 480 kS/s; nothing from noise; 5.3 % of a core at 2.048 MS/s |
| E38 | Filters | RNNoise port 950/950 frames bit-identical to the C reference (same compiler flags); receiver output with every filter off bit-identical to before (7 modes, hashes); voice cleaner Full: channel noise −50.8 dB, voice −0.1 dB; hum harmonics −130 dB; limiter peak 0.950 |
| E39 | AUTO on the demo band through the TUI | RTTY 45.45/170 (decoder locked, "QUQ DE TUIRADIO"), CW (21 WPM text), PSK31 at 14.070.994 (locked, text), PSK63 (text), NAVTEX (message), FT8 (4 signals), WWV (ticks), fax, SSTV, WFM recognised and set; DSC burst station misread as weak LSB voice (P25) |
| E40 | **Live DAB on the stick** (5A, 174.928 MHz, gain 35 dB), TUI | **EINDHOVEN-KEMPEN (8652), 8 DAB+ stations; Glow FM HE-AAC 32 kHz stereo playing with DLS ("Ella Langley - Choosin' Texas"); j → KempenFM HE-AAC 48 kHz**; FIC 99–100 %, SNR 6–7 dB, DSP 6 %. Agent run, 40 s: 295 super frames / 0 bad, 786 AUs / 0 CRC failures, 0 lock losses (`tests/data/dab_live_5A.txt`). 11C/12C/5C/6A/6B/7D/8A: no multiplex here |
| E41 | DAB and DRM demo stations in the TUI | DAB 12A: "TUIRadio DAB", both stations, DLS, slide shown; DRM 11.7 MHz: "TUIRadio" mode B 64-QAM MER 22 dB, text, slide; both with sound |
| E42 | Decoder sound | before D21: DRM 20–25 gaps in 30 s (the card's ~1 s ring overfilled to 1.6 s, then ran dry between 1.2 s windows); after: 0 gaps, DRM queue ~0.7 s, DAB ~0.4 s; offline DRM gives exactly 1.2 s of audio per 1.2 s of signal |
| E43 | Toolbar actions in a pty (mouse clicks) | Filters menu with ✓ marks; Monitor list and CSV (`tuiradio-monitor-….csv`); Save IQ (55 MB `.cu8` of the history); Snapshot PNG (1024 px: header, spectrum, waterfall; viewed); Replay ("REPLAY 7.2 s", back to live); five side tabs in 34 columns |
| E44 | `test_audio` | 19/19: RMS −3.01 / −23.01 dB for full-scale / 0.1 sines, peaks, clipping, a silent channel, the delay (0.7 s back is the tone, the newest is silence), the spectrum's peak bin at 1500 Hz reading −0.00 dB and −120 dB 4 kHz away, two tones at −12.9 / −32.0 dB, the scope starting on a rising zero crossing, NaN, rate change; 0.047 ms a frame (0.14 % of a core at 30/s) |
| E45 | Audio panel in a pty (demo) | WFM 100.3 MHz: melody to ~3 kHz on a 0–16 kHz axis, L −25.0 / R −15.2 dB (the stereo test), waveform; CW 7.275 MHz: the 700 Hz tone on 0–2 kHz, −20 dB; USB 10.45 MHz: voice band on 0–3.5 kHz, −47 dB; mute: silence |
| E46 | Menus by mouse (pty clicks) | *Tune ▾* → Up 1 MHz: 100.3 → 101.3 MHz (JAZZ 24); *Radio ▾* → Mute: MUTE light on; *Memory ▾* → Save: "memory saved: JAZZ 24"; menus open under their button with each key shown; all 17 test programs pass (1,109 checks) |
| E47 | The interface on Graphicx v1.0.0 (D30) | `make check-no-render`: 0 matches in `src/app` (46 in the old `Ui.cpp`); `test_ui_layout` 24/24: header, toolbar, side panel at 160/100/80 columns, audio panel, status, every action with a key reachable by a button, a menu item or a mode button, Tune ▸ Up 1 MHz and Radio ▸ Mute by mouse, Space unmutes, the frequency prompt by a click (wrong input refused, right input tuned), RTTY text in the decoder panel, F1 from the action table, the DAB station list, decoder off |
| E48 | All suites after the move | 18 test programs, 1,133 checks, 0 failed; the strict C++11 check clean on every file of both projects |
| E49 | Snapshot through `ImageComposer` (pty click) | 1024-px PNG: caption, spectrum with axes and grid, waterfall; viewed |
| E50 | Security tests | `test_security_app` 70/70 (hostile settings / backups / logbook / symlinks / options; rtl_tcp silent and wrong-header servers; WebSocket 1 GB frame, ping flood, 200 000-deep JSON; hostile SDRconnect peer), `test_security_decoders` 64/64 (the exact crash inputs, every UEP/EEP combination, a 516 kB inflate bomb stopped at 64 kB, 200-deep APRS nesting); with Graphicx's `test_security` 110/110 |
| E51 | Fuzzing (decoders, codecs, DSP) | ~195 million iterations over 35 targets (codecs, DAB PAD/DLS/slides/SPI/FIC/RS/protection, DRM superframes/xHE/text/MOT/Journaline/inflate vs zlib/NML/frames, AIS, ACARS, VDL2, AX.25, APRS, HDLC, FT8/FT4, LDPC, WSPR, strings, DSC/NAVTEX, RDS, every decoder's input path with NaN/Inf/odd rates), ASan+UBSan, coverage-guided: every target clean after the fixes |
| E52 | All suites after the reviews | TUIRadio 20 test programs, 1,267 checks, `check-no-render`; Graphicx 7 programs, 638 checks; strict C++11 on all 137 + 66 sources |
| E53 | Final independent review | a second reviewer, not told the first findings, read the program, network and decoder code: 5 defects (SDRconnect output size, recording file handling, headless PNG save, setting overflow, DAB sub-channel bounds) and 6 minor notes, all fixed; regression checks in `test_security_app` (`testFinalReview`); every suite passes again (E52) |
| E54 | Nooelec NESDR SMArt XTR (E4000), live, macOS | `rtl-probe`: tuner E4000, 8,192,000 bytes in 2.02 s = 4.065 MB/s; FM 98.9 MHz stereo, manual gain linear (9 → 19 dB: -39.5 → -29.6 dBFS); automatic gain clipped the ADC (-13 dBFS, OVERLOAD) with librtlsdr's IF gains, -22 dBFS clean after the fix; DAB 5A: ensemble EINDHOVEN-KEMPEN, stations listed (Omroep Veldhoven, RADIOS&B, Radio Horizon, Studio040 …); `test_rtlsdr` 32/32 on a simulated stick; all 21 test programs pass |
| E55 | HackRF One (firmware 2024.02.1), live, macOS | `hackrf-probe`: board id 2, serial read, 8,192,000 bytes in 2.01 s = 4.081 MB/s (expected 4.096), 20 MS/s at 19.98 MB/s; raw level follows the gain; WiFi seen at 2.437 GHz; with the indoor antenna FM and DAB were too weak, with the outside antenna: the DAB 5A block centred at 174.928 MHz (±770 kHz) in a 10 MHz capture, **DAB+ decoded live** (EINDHOVEN-KEMPEN, Glow FM with its DLS text), FM 98.9 MHz stereo; automatic gain (the driver's control): FM stereo at -32 dBFS, DAB locked with SNR 17 dB; `Radio::switchSource` demo → HackRF → demo live, a missing stick refused with the demo kept; the Device menu through TestScreen (`test_ui_layout` 27/27); `test_hackrf` 41/41, also under ASan+UBSan |
| E56 | Receiver link | `test_reconnect` 19/19 (a stick missing at start, then plugged: one reconnection, gain and centre set again; unplugged while running: down after the interval, tried every interval, back with the dial kept; a failed Device-menu switch returns to the previous source; a missing file fails, the demo band is never reopened); live: `--hackrf 0` with the board unplugged keeps running and prints *RECEIVER LOST: no HackRF found* with the countdown, every 5 s |
| E57 | Centre spike | HackRF captures run through the DC blocker offline: the centre 34.8 dB above its neighbourhood (10 MS/s, DAB 5A) and 8.5 dB (2.048 MS/s, FM) before, 1.8 and 3.0 dB after; `test_reconnect`: a DC-offset source gives no spike (44.6 dB with the blocker taken out); live re-check on the XTR not done (the stick left the USB bus during the test) |
| E58 | Control bar | through TestScreen at 160 and 80 columns: visible at both (one row / two), Vol ▶ ◀, Freq ▶ ◀, Gain down to auto, Squelch, Mute on and off, Filter and Step arrows; the keyboard back on tuning after a click; screenshots of both widths viewed |
| E59 | Centre spike | `flattenCentre` on a synthetic spectrum: a +15 dB, ±8 kHz hump flattened, a signal 15 kHz away and one 300 kHz away untouched, a quiet centre left alone; live on the XTR not yet re-checked (the stick was in use by the running program) |
| E65 | DAB at any rate (D40), live, macOS | `test_decoders_dab` 37: the demo multiplex brought to 2.0, 2.4, 10 (the block 2 MHz off centre) and 20 MS/s by an exact rational polyphase filter (L/M = 125/128, 75/64, 625/128, 625/64): each locked, 2 stations, FIC 100 %, SNR 56–58 dB, 6.5 s of sound in 10 s; all four refused on the old code; 1.5 MS/s refused, the status says so. Found while testing: an earlier test version made the signal with `dsp::Resampler` (upsampling) and at 2.4/3/10/20 MS/s the decoder re-acquired badly (FIC 0–44 %) although its own converter is clean (fed through it at 2.048002 MS/s: 120/120 FIBs from the first second); the test now uses the exact rational converter (P36). **Live**, HackRF One, 175.500 MHz (inside 5A), `-g 50`, 25 s each: EINDHOVEN-KEMPEN (8652), 8 stations, FIC 100 %, Glow FM DAB+ 96 kbit/s with its DLS text at **2.0** (SNR 28–35 dB, DSP 13–15 %), **8** (17–39 dB, 28–32 %), **10** (17–40 dB, 35 %) and **20 MS/s** (17–39 dB, 39–41 %); 0 drops at 2, 8, 10; at 20 MS/s 93 blocks dropped in the first seconds, then none (47 without any decoder: P35) |
| E66 | RTL rate refused, receiver at 0 S/s (D41), macOS | Reproduced first on Gustavo's settings (RTL-SDR stick (R820T) and HackRF One plugged in, `sample_rate=20000000` saved from the HackRF, WFM, RDS on): `bin/tuiradio` crashed in `RdsDecoder::process` (EXC_BAD_ACCESS at 0x0, three crash reports, the same under lldb); an instrumented copy showed the source's rate 2e7 before `start` and 0 after. A receiver alone at 0 S/s in WFM with RDS crashed the same way (AddressSanitizer: `Rds.cpp:256`). After the fix: `test_rtlsdr` and `test_dsp` new checks pass (they failed before: 20 MS/s accepted; the 0 S/s receiver crashed); **live**: the program starts on the same settings, on the R820T stick at 2.048 MS/s, and runs (12 s, no crash report); `make test` all green |
| E67 | Last receiver reopened (D42), macOS | `test_reconnect`: `startDevice` finds `hackrf:B` among two RTL sticks and two boards, gives -1 for an absent serial, for `demo`, an empty id and an unknown kind; `test_ui_layout`: the fake HackRF saved as `device=hackrf:test`. Both failed before (no `startDevice`; no `device` written). **Live**, RTL-SDR (R820T) and HackRF One plugged in, Gustavo's settings (`device=hackrf:…66a062dc2586339f`, 20 MS/s): opened the HackRF by itself and streamed **20.00 MS/s** (headless, 8 s: 19.998–20.002 MS/s, 0 drops, stereo); the same settings with the serial changed to one not on the bus: the R820T stick at 2.048 MS/s; `--device 0` with the HackRF saved: the R820T stick (the command line wins); `make test` all green |
| E64 | Every decoder tunable (D39, §8b.2) | Each new setter has a test that fails without it (run against the old code or with stub setters): CW — "R TU" (7 key-downs) nothing on Auto, exact at 20 WPM set; −4 dB: Weak 10/16 runs, Normal 1/16; 20 s of noise: nothing on Weak. NAVTEX — next to a station twice as loud, ours exact with the space set; polarity forced both ways; DSC both calls. PSK — PSK31 at 1500 Hz: nothing before (pulled to 980 Hz), full text after; AFC off holds 1200.0 Hz; PSK63 fixed exact, PSK31 fixed on it nothing; −7 dB: Weak 67/67 characters, Normal 0. HELL — 1500 Hz, 3 dB: 3/56 → 56/56 letters; 1 % fast: 5/56 → 56/56 trimmed. FAX — 300 Hz high: wrong picture (MAE 33.8) → right (11.5) with the centre; invert. SSTV — 200 Hz high: no picture → MAE 4.9 with the offset; M1/S1/PD90 without VIS: no picture → by *Start mode now*. AX.25 — 150 Hz off (300 Bd) and 300 Hz off (1200 Bd): 0/7 → 7/7 frames. `test_decoders_fsk` 106, `_psk` 75, `_picture` 48, `_ax25` 64, also under ASan+UBSan; `test_files` 49 (Auto touches nothing, values reach each decoder, drag ranges and steps, unique labels); `test_ui_layout` 103 (CW: section, Speed 20 saved, the found tone's T dragged to a tone by hand, Reset to Auto; ACARS: nothing to tune); all 24 programs. Kept by measurement: CW's 12x tone-peak test (lowered to 6–9x, 20 s of noise printed letters in 2–22 of 40 runs; 12x: 0/40, the same reach). Limits: a weak-squelch PSK prints a few strays at 0 to −2 dB; *Start mode now* numbers rows from where it starts; changing FAX centre / SSTV offset mid-picture glitches one sample, the AX.25 offset drops a packet being received |
| E63 | RTTY by hand (D39); 27.819 MHz live | `test_decoders_fsk` 72 (a 300 Hz shift at 75 Bd: nothing exact on Auto, exact by hand at 48 and 12 kHz; reversed by hand: polarity found; (0, 0) is Auto again); `test_ui_layout` 96 (Decoder section with RTTY, Tones Manual saved, S left of M on the audio spectrum, M dragged 6 columns: mark up, S dragged past M: Polarity Reverse in store and panel, Reset to Auto, the section goes with the decoder; found and fixed: a new section came up folded after the panel was rebuilt); demo band 7.3125 MHz: S/M on the found pair, locked 45.45 Bd 179 Hz, text decoded (`docs/img/rtty-audio.png`). **27.819 MHz** (HackRF, LNA/VGA 16/24 and `-g 70`; RTL-SDR): 25 s + 15 s + 14 s, then **600 s** with the decoder: never locked, channel at most 3.4 dB over the noise, the recorded audio's strongest bins +2.2 dB at 2.8 kHz (the filter edge), no tone pair: nothing was transmitting there while checked, so whether it is RTTY could not be told |
| E62 | Frequency Manager, band plan, theme, trace (D36–D38) | `test_files` 36/36 (JSON: values, escapes, surrogate pairs; trailing commas, comments, NaN, 1e999, lone surrogates, overlong UTF-8, junk after, 100 000 levels, 250 000 values, 70 kB strings, 5 MB refused; Store lists: old four-field file into General, save/load, rename, remove, 256-list cap; SDR++'s `frequency_manager_config.json` in Gustavo's format imported (Radio Brasil, 6.14005 MHz, AM, 2946 Hz), export → import round trip, the 8 mode numbers both ways, hostile bookmarks skipped or cleaned, 90 000 bookmarks: 10 000 kept in bounded time; the 21 built-in plans, Netherlands 324 bands, a user's plan replacing General, a broken file reported, 70 files → 64 plans); `test_ui_layout` 78/78 (Add here, New list, Import through the dialog, a bookmark named on the spectrum and hidden with its list, *FM Broadcast* in the strip and gone when off, country and author shown, Theme / Color map / Trace); Graphicx `test_ui` 149 (`Plot::Style` Line / Filled / AsSeries, spans top and bottom, label fit and ink, marker labels one row in), `test_controls` 123 (buttons wrap, whole, clickable); pictures `docs/img/frequency-manager.png`, `bandplan.png` viewed |
| E61 | HackRF rate, gain, panel (D35), live, macOS | HackRF One 2024.02.1 + NESDR SMArt v5, both on the bus. *Before:* `hackrf-probe` at 2 / 2.048 / 4 / 8 / 10 MS/s: 24.97 MB/s every time (once 0.96); `tuiradio --hackrf 0 --fresh --headless 15` at 98.9 MHz WFM: measured rate 12.50 MS/s, DSP 65–73 %, carrier +28 → +36 ppm, no stereo pilot, the WAV **91.9 s long for 15 s**. libhackrf (SDR++'s copy) on the same board: 4.184 MB/s at 2.048 MS/s, 15.965 at 8 MS/s. *After:* `hackrf-probe` 4.080 / 3.984 / 15.987 / 19.987 MB/s (expected 4.096 / 4.000 / 16.000 / 20.000), 3 runs at 2.048 all 4.08; live rate changes 2.048 → 8 → 2.048, ppm 10, retune: 4.096 / 16.0x / 4.1 MB/s (3 runs); `tuiradio` 98.9 MHz: 2.048 MS/s, DSP 5–8 %, **STEREO**, carrier −1.6 to −2.8 ppm, 0 drops, 0 gaps, the WAV 10.0 s for 10 s; at 10 MS/s: 10.00 MS/s, STEREO, DSP 48–65 %, 0 drops; 6.14005 MHz AM: 0 drops, 0 gaps at the default gain and with `-g auto` (the control raising the level −46 → −40 dBFS). RTL-SDR (R820T) at 98.9 MHz: 2.048 MS/s, 0 drops, 0 gaps, identical to the code before the change (`git stash` run). `test_hackrf` 45/45 (the new start-order check **fails on the old driver**: 43 checks, 1 failed), also under TSan and ASan+UBSan; `test_ui_layout` 63/63 (a HackRF-like source: LNA/VGA/Amp/Baseband filter/Auto gain shown, no RTL rows; the demo band: neither; Amp by a click; gain split; auto on/off) |
| E60 | Settings panel | through TestScreen: every Source and Radio option shown, IQ correction / Invert IQ / RTL AGC / Decode RDS / High pass switched by clicks and applied, DSB chosen in the header shown in the panel, a section folded and unfolded, `,` at 80 columns; picture viewed (`docs/img/settings.png`); offset tuning on the XTR: not yet checked live (the stick was held by the running program) |
| E72 | ADS-B published frames (macOS, clang) | `test_decoders_adsb`: KLM1023 (`8D4840D6202CC371C32CE0576098`, parity 576098), the CPR pair `8D40621D58C382D690C8AC2863A7`/`…386435CC412692AD6` → 52.257202, 3.919373 (book: 52.2572, 3.91937) globally and locally from (52.258, 3.918), 38 000 ft; `8D485020994409940838175B284F` → 159.20 kt, 182.88°, −832 ft/min; `8DA05F219B06B6AF189400CBC33F` → 243.98°, 375 kt TAS, −2304 ft/min. Gillham: 1280 altitudes −1200…126 700 ft through an independent Gray-code encoder and back; 4096 squawks; CPR at 648 places (worst 0.00045°). 61 checks; also clean under ASan + UBSan. |
| E73 | ADS-B synthetic IQ | pulses box-averaged per sample, random timing, 400 frames/s from four aircraft (DF17 ident/position/velocity, DF11, DF4, DF5): 800/800 at 2.0 and 2.048 MS/s (24 dB, A / noise RMS per sample), 2.4 (18 dB, 30 kHz off), 3.2 (18 dB); 200/200 at 8 and 20 MS/s; no false frame. Share at 2.4 MS/s by SNR: 8 dB 4 %, 10 dB 49 %, 12 dB 85 %, 14 dB 98 %, 16 dB 100 %. Before the Viterbi, 2.048 MS/s decoded 41 % at 30 dB (frames drift half a sample across their length); before ranking phases, 2.0 MS/s lost every frame 0.45–0.6 sample off. DF11 with an interrogator code: one false DF11 (a DF17 read half a bit off) per ~800 frames at 2.0/2.4/3.2 MS/s, none since only code 0 is taken. Noise alone (3 s): nothing. 300 000 random frames with good parity: bounded table, clean text. CPU: 6.9 % of a core at 2.4 MS/s (demo traffic). |
| E74 | ADS-B end to end (demo band) | `bin/tuiradio --demo -f 1090 --decoder adsb --headless 10 --rate 2.4e6`: six of six aircraft named and placed within 5 s, 12.6 msg/s (sent ~14), DSP 9 %; at 2.048 MS/s also 6/6 (the demo's pulses are point-sampled through 8-bit IQ, not box-averaged: a second model). `test_ui_layout`: the map, the table (six callsigns, 7700), arrows over the coastline, a row selects, P toggles, off restores. |
| E75 | World map | `tools/mapgen.cpp` on Natural Earth 5.2.0-pre GeoJSON (sha256 in `data/maps/README.md`): coast 1429 lines / 60 416 points, border 393 / 19 758, lakes 465 / 18 614; 280 817 bytes. `test_files`: read back with those counts, every point on the earth; cut files, a wrong header, a count past the end refused. Graphicx `test_maps`: 60 000 points at the world view in 2 ms a frame. |
| E80 | Whole suite, 2026-12-02 (macOS, clang) | `make test`: 27 programs, 1,760 checks, 0 failed (test_decoders_adsb 61, test_speedx 24, test_files 55, test_ui_layout 123, the rest unchanged); `make check-no-render` clean; Graphicx `make test` 733 checks. |
| E77 | SpeedX conversation | `test_speedx`: two `sxlink::Engine`s (N0CALL, N1CALL, HF-2750, `main` 84bc69b) exchange three datagrams one way (one an AX.25 UI frame), one the other way and a broadcast: 8 bursts in 14 s, every datagram delivered between the engines; their audio with noise at 15 dB through `SpeedxDecoder`: the CALL and ACCEPT (F4 floor short bursts) with both callsigns, 2 data bursts, 2 ACKs, the broadcast, all four datagrams whole and in order, the AX.25 frame as `N0CALL-1>APRS,WIDE1-1: >SpeedX link test` (APRS status); the same on the caller's thread, and at 44.1 kHz. FM data: a level-8 burst at 20 dB, its datagram. 20 s of noise: nothing. |
| E78 | SpeedX SDR profiles from IQ | `speedx::Modulator::burstIQ` (sdr-25, sdr-100), resampled to 2.4 / 2.0 MS/s and put 200 kHz above the stick's centre: the data burst (level 6) and an ACK decoded, the datagram whole (SNR 35 / 39 dB as SpeedX measures it). The IQ path costs 16 % (sdr-25) to 45 % (sdr-100) of a core at 2–8 MS/s. |
| E79 | SpeedX live (demo band) and cost | `bin/tuiradio --fresh --demo -f 14.110M --decoder speedx --headless 50`: the conversation decoded (CALL, ACCEPT, broadcast, data with the APRS frame and the text, reply, ACKs, BYE; SNR 21–27 dB) and again on the next loop. SpeedX's receiver on 10 s of 48 kHz noise: 1.1 s CPU (HF-2750, floor off), 3.4 s (floor on), 0.8 s (fm-data); decoding a floor burst takes it seconds (`FloorDemodulator::run` over the burst's span: its ±50 Hz preamble search), so on a busy channel the decoder runs behind (8–20 s on the demo, caught up in the gaps) — the reason it has a thread and a queue of its own (P43). Before that thread, the program's decoder queue dropped blocks (headless: "decoder behind 1070") and the bursts arrived torn. |
| E76 | ADS-B on real signals | **Not done**: no 1090 MHz antenna or recording was available while writing it (P38). |
| E68 | VARA port | `bin/tuiradio --vara-decode data/vara/sample.flac`: every line identical to vara-by-ear's (paths aside), 11.4 s against 46 s; lessons.flac: all 104 lines identical, 11 s against 40 s; the phrase list learned is byte-identical to the reference's (1,773 bytes); the FLAC reader bit-identical to libsndfile on both; `resample_poly` within 3e-7 of scipy; every PSK/OFDM frame (228) and FSK frame identical. `test_vara` 40/40. |
| E69 | VARA live | headless on the demo band (7.105 MHz, 100 s, at −50 dB): the seeds learned from the air (c04586, 007286), each loop's three beacons (KD6HWZ, KQ4QWH, VE3OOZ) and control frames reported once; `test_ui_layout`: the panel opens learning, a beacon decoded, the seeds shown. |
| E70 | VARA AUTO | `test_vara`: from the recordings' audio, 500 Hz (sample.flac, two beacons) and 2300 Hz (lessons.flac) with the dial within 80 / 40 Hz; synthetic IQ (a tone hopping across 1266–1734 Hz at 12 dB, three dials; 49 and 59 carriers at 15 dB; a block 703 Hz off) within 40 Hz; white noise not VARA. `test_analysis` 61/61 (SSB voice, SSTV, fax, RTTY unchanged: the voice formant fails the noise-floor rule). `test_ui_layout`: AUTO on the demo station starts VARA and the decoder confirms it. |
| E71 | VARA online | `test_vara`: sample.flac pushed into `VaraDecoder` in real time with the seeds given: the first beacon reported 1.7 s after its end (before: up to 12 s more); the panel's view (looks, spectrogram, events) and AUTO's confirmation from the new receiver. |
| E14 | Graphicx `make test` | 62 picture checks + 124 interface checks, 0 failures; `example-dashboard` driven in a pty (keys, mouse, theme change, menu, quit) |

## 11. Open problems

| # | Problem | Evidence / next step |
|---|---|---|
| P1 | **No Linux build has been run.** `UsbLinux.cpp` and `AudioLinux.cpp` were only syntax-checked against stub headers written from the kernel's definitions. | Build with `make` on Linux (glibc and musl), then `make check-static`, `bin/rtl-probe`, `bin/tuiradio --headless 10`. |
| P2 | Static glibc and `getaddrinfo`: a host *name* for `--tcp` needs glibc's NSS libraries at run time. | Use an IP address, or build with musl. |
| P3 | R828D crystal: webrtlsdr uses 28.8 MHz for every R828D; librtlsdr uses 16 MHz on non-V4 R828D boards (e.g. Astrometa), which would mistune. | Test a Blog V4 and an R828D board; port librtlsdr's crystal choice if needed. |
| P4 | Control transfers are retried on every failure (webrtlsdr only on stalls); probing 0x34 on an R828D costs ~150 ms at open. | Cosmetic. |
| P5 | rtl_tcp not tested against a server; its gain list is the R820T table. | Test with `rtl_tcp`. |
| P6 | R82xx IF bandwidth not set from the sample rate (as in webrtlsdr; the E4000's is, `Tuner::setBandwidth`). | Port librtlsdr's `r82xx_set_bandwidth`. |
| P7 | RDS sync in the browser version: its RdsDecoder counts repaired blocks as good when deciding to drop sync, so after a false sync (about a third of random words look repairable) it can stay on the wrong bit. Fixed here (clean = 2, repaired = 1, bad = 0; drop below an average of 0.7). | Report the fix upstream. |
| P11 | `noiseDbfs()` in WFM reads a few dB high on strong stations (its own outer sidebands fall in the measured bins). | Fine for the SNR display; refine with a wider exclusion. |
| P12 | No GCC build yet of the DSP (clang only). | Part of P1. |
| P20 | VARA: no live off-air test yet; the AUTO check's IQ path is verified on synthetic signals only (the shipped recordings carry their receiver's 3 kHz noise passband, which IQ made from them shows as a block of its own). | Record VARA off air (a Winlink RMS) and run AUTO and the live decoder on it. |
| P21 | VARA: what the reference cannot read stays unread — levels it never saw on air, connected-mode details (docs/VARA-HF.md §12.2). Seeds learned from level 2 frames alone can leave level 1's table unsettled (five candidates; the smallest seeding number is used, as the reference does). | More recordings, other levels. |
| P8 | The terminal sends ~0.5 MB/s at 160x46 truecolor. | Fine locally and on a LAN; for slow links `--256`, a smaller window; a "low bandwidth" mode (slower waterfall, 15 fps) is a candidate. |
| P9 | `Plot` y labels are a fixed 7 columns; the waterfall leaves that gutter empty. | Cosmetic. |
| P10 | ~~No settings file~~ | Fixed in phase 2 (D13). |
| P13 | ~~RTTY re-locked at 75 Bd after a gap of AGC-amplified noise~~ (the JS kept measuring pulse lengths on noise). Fixed: the pair counts only while the two tone filters hold ≥ 25 % of the power; history cleared when it goes; speed changes need two agreeing measurements; characters read from the start of an over on the known tones; start bits need 0.8 bit of mark before; tone moves smoothed. | Fixed 2026-11-25 (E15, E17). |
| P14 | CW and RTTY lose the first characters after a pause (speed learning), as the JS does. | By design for now; a look-back re-decode is possible. |
| P19 | No live APRS frame yet: none heard in 5 min on 144.800 MHz with the stick's antenna; automatic gain overloads there. | Outdoor VHF antenna; fixed gain (`-g 28`). |
| P20 | The time decoder's first "second ticks found" estimate through the radio can be off by up to ~0.4 s (AGC settling), and once WWV's minute marker came out 21 s off; the full time codes were right (E28). T only accepts a full code. | Hold the tick report until the tick profile is steady. |
| P21 | ACARS and AIS not yet received live (none in range in 3–4 min). | Outdoor antenna; a recording. |
| P22 | The Heard tab's columns are cut in the 34-column side panel. | A wider popup view. |
| P23 | FT4 reaches about −14 dB against WSJT-X's −17.5 dB; WSPR misses drifts beyond ±2 Hz (as the JS). | Tune the FT4 sync; a drift search. |
| P16 | AX25Toolkit has no LICENSE file; its code is used with its author's permission (D15). | Add a license to AX25Toolkit (GPL-2.0-or-later or compatible). |
| P17 | AX.25 9600 Bd needs flat discriminator audio at ≥ 38.4 kHz; the receiver's NFM audio is de-emphasised and 3 kHz wide. | A flat FM tap in the Receiver. |
| P18 | Time decoding was not tried on real HF signals (the stick has no HF input). | Test with direct sampling or an upconverter. |
| P24 | xHE-AAC (DRM's newer codec) is recognised but not played. | Port an xHE-AAC (USAC) decoder (Libxaac is in `licenses/`). |
| P25 | AUTO reads the demo's DSC station (short bursts) as weak LSB voice when it lands between bursts. | Listen again while bursts come and go; the browser version shares this. |
| P26 | DAB classic MP2, 24 kHz MP2, UEP and EEP-B checked only on the demo; the station list sorted by bytes, not locale; DAB `snrDb` uncapped on a noiseless signal; no slides/logos seen on the live 5A multiplex; ~3 gaps when switching stations of different rates. | More live multiplexes; cap the SNR. |
| P27 | DRM not tried live (no HF input); hierarchical 64-QAM, UEP and CELP/HVXC unsupported (as the browser version). | Upconverter or direct sampling. |
| P28 | Codecs, filters and DAB/DRM not built with GCC (P1); FAAD2/RNNoise bit-exactness depends on floating-point contraction. | The tests check levels as well as bits. |
| P31 | Linux-only code changed in the review (`AudioLinux.cpp` fork/execv, `UsbLinux.cpp`) is only syntax-checked (P1). | Build and run on Linux. |
| P32 | DNS (`getaddrinfo`) has no timeout for rtl_tcp and SDRconnect host names; a `--wav` path is opened as given (an existing regular file truncated; links, FIFOs and devices refused); `RtlSdr::error_` written and read on different threads. | Resolve with a timeout; refuse existing WAV files; guard the error text. |
| P33 | Decoder settings passed by the program are trusted in places (e.g. `TimeDecoder` at 1e9 Hz would allocate ~8 GB); the DRM FAC/SDC and the full DAB OFDM chain were reviewed but not fuzzed end to end; slow fuzz targets (AAC, signal-level DSP) had fewer iterations. | Range-check every decoder's settings; longer fuzz runs; fuzz the OFDM front ends. |
| P30 | `Ui::tick()`/`app()` exist for tests only; a dedicated test seam (a fake Radio) would let interface tests run without the demo band's real time. | Interface over an abstract radio. |
| P29 | SDRconnect tested only against a mock server (75 checks); the upconverter, band survey and backup/restore not tried on hardware. | An SDRplay RSP with SDRconnect; an upconverter. |
| P34 | The HackRF fix (D35) is checked on a simulated board only: the HackRF was not on the USB bus when it was made. | Gustavo: listen on the HackRF at the default LNA 16 / VGA 24 and with Auto gain; `hackrf-probe` for the rate. |
| P35 | At 20 MS/s the sample queue drops blocks in the first second (47 with no decoder, 93 with DAB), then none; probably the IQ history (up to 800 MB at 20 MS/s) allocated as the DSP starts. | Allocate the history before streaming, or in steps. |
| P36 | The demo multiplex upsampled with `dsp::Resampler` (2.048 → 2.4/3/10/20 MS/s) is acquired badly by the DAB receiver (FIC 0–44 %), while the same rates made by an exact rational filter decode at 100 %; and any band-limited stream starts with a wrong first lock that the receiver drops after ~3 s (the direct, unfiltered demo locks at once). | Measure `dsp::Resampler`'s upsampling (phase interpolation, P = 128); look at the DAB receiver's first lock on a filtered null symbol. |
| P37 | rtl_tcp and SDRconnect take any sample rate locally (D41 covers the RTL-SDR stick and the HackRF): switching from a HackRF at 20 MS/s to an rtl_tcp server hands it 20 MS/s; the server refuses it, but the program keeps counting the samples as 20 MS/s (wrong timing, no crash: the rate is above 0). Fix when wanted: refuse rates above 3.2 MS/s for rtl_tcp, and take SDRconnect's reported rate. | 2026-11-30 |
| P38 | **ADS-B has not heard a real aircraft.** Every check is on published frames, the encoder's IQ (box-averaged pulses) and the demo band (point-sampled through 8-bit IQ). Real receivers see band-limited, multipath and overlapping (garbled) replies; the Viterbi's pulse model below 3 MS/s is the box model. | Record 1090 MHz with an RTL-SDR at 2.4 MS/s (`Save IQ` or baseband recording) near an airport; compare with dump1090 on the same file; tune the thresholds and the slicer. |
| P39 | ADS-B limits: no DF24 (Comm-D), no Comm-B registers but BDS 2,0, no TIS-B/ADS-R distinction beyond CF, surface positions only local (from a fix or the receiver), DF11 replies with an interrogator code ignored (E73), no aircraft database (type, registration, operator), the demo traffic loops every 60 s (the aircraft jump back). | Add as needed; an aircraft database would be a data file like the map. |
| P40 | The map is equirectangular about its centre: right near the centre, stretched east–west towards the poles at world views. | A projection choice in `MapView` if wanted. |
| P41 | **SpeedX has not been heard on the air by TUIRadio.** Checked on SpeedX's own transmitter's audio and IQ with noise (E77–E79), not on a radio, multipath or an FM channel's pre-/de-emphasis. | Run two `speedx` stations (or a HackRF) and listen with a stick. |
| P42 | SpeedX datagrams are rebuilt only from a session's start; sessions joined later show codewords and slots but no datagrams. SpeedX's KISS, sessions with authentication (local `Auth.cpp`, not yet on `main`), and its newer ACK hold field (byte 10) are not shown. | Track SpeedX's `main` (move the submodule) and show what it adds. |
| P43 | SpeedX's receiver is slower than real time on busy channels with floor bursts (E79): the monitor falls behind and, past 30 s, drops audio (said in the status). Turning *Floor levels* off makes it light, but then F0–F4 bursts (floor CALLs) are not heard. | SpeedX's floor decode is now about 6x faster (SpeedX `8cec8c2`): measure the lag on the demo again; a second worker if it is still behind. |
| P15 | Calibration needs ≥ 10 dB SNR and several seconds; FM stations can be a few tens of Hz off (0.3 ppm at 100 MHz). | Average two stations; a time signal (WWV 10 MHz) needs HF. |

## 12. Plan: the next phases

| Phase | Content |
|---|---|
| 2 | **Built (2026-11-25):** text decoders on the audio: CW, RTTY, PSK31/63/125, NAVTEX, DSC, Hellschreiber; memories, logbook, labels, settings file; scan; frequency calibration; the code split into reusable libraries |
| 3 | **Built (2026-11-25):** weather fax, SSTV, time signals (CHU, WWV, RWM) and the clock; AX.25/APRS (from phase 4); full mouse use |
| 4 | **Built (2026-11-25):** ACARS, VDL2, AIS, FT8/FT4/WSPR with the Heard list (the band survey is left for phase 5) |
| 5 | **Built (2026-11-25):** DAB/DAB+ and DRM with AAC/MP2 codecs in C++11 (xHE-AAC left, P24), AUTO, Signal Monitor, filters and the AI voice cleaner, alerts, likely bands, band survey, replay, IQ saving, snapshots, setup, backup, upconverter, SDRconnect |

## 13. Glossary

**IQ**: complex baseband samples (in-phase, quadrature). **u8 IQ**: the stick's format, unsigned bytes I, Q
around 127.5. **dBFS**: decibels relative to full scale. **Span**: the bandwidth seen at once, equal to the sample
rate. **Dial**: the tuned frequency. **Centre**: the stick's tuned frequency (middle of the span). **DC spike**:
the stick's artefact at the centre. **WFM/NFM**: wide/narrow FM. **SAM**: synchronous AM. **SSB**: USB/LSB.
**RDS**: Radio Data System (PI programme id, PS station name, RT radio text, PTY programme type). **Pilot**: the
19 kHz tone that marks FM stereo. **usbfs**: Linux's user-space USB interface. **URB**: a USB request block.
**ALSA**: Linux's sound interface. **Cell**: one character position in the terminal. **Braille / quadrant / half
block**: Unicode characters used to draw 2x4, 2x2 and 1x2 pixels per cell. **DAB/DAB+**: Digital Audio
Broadcasting (MP2 / HE-AAC), an ensemble (multiplex) of stations in 1.5 MHz. **DRM**: Digital Radio Mondiale,
digital AM-band broadcasting. **FIC/FAC/SDC**: the channels that describe the multiplex. **AU**: an AAC access
unit. **DLS**: DAB's now-playing text. **MOT**: the slideshow carriage. **SBR/PS**: HE-AAC's high band and
parametric stereo. **RNNoise**: a small neural network that separates voice from noise.
