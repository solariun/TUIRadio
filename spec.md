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
| 2026-12-26 | **The world maps flat or as the turning globe** (D80, R31, §6t), asked by Gustavo: "in the views that use the world map give the option to use the rotating globe you made or the flat one". ADS-B, FT8 / FT4 and GNSS: a button in the map's corner, key `o`, *View > World map as a globe*; each screen keeps its own. The globe shows what the map shows (rings, markers, trails, names) with day and night. Also: with no receiver place and no aircraft yet the ADS-B map no longer jumps back to the whole world every frame; the GNSS map shows the world until the first fix (it was empty). `test_decoder_input` still counted 39 decoders since GSM came: 40, of them 21 on IQ. |
| 2026-12-26 | **GSM** (D79, R29.9, §6r.4, §6s), asked by Gustavo ("make the GSM one"), who had listed it with LTE, 5G and pagers: decoder `GSM` (`--decoder gsm`): every cell in 3.7 MHz, with network, area, cell, colour code and each System Information in hex; four GSM bands in the Observatory, whose cells count for the clock too. Only what the network tells every telephone. Closes P61. |
| 2026-12-26 | **The signal decoders in database grids, with their bytes** (D78, §6s), asked by Gustavo: "in the BLE panel I would like a view of the devices found, and a sub-panel where I see in real time, like `hexdump -C`, hex and ASCII, all the packets"; "the same for the new decoders LTE, satellites, pagers"; "a table in Graphicx like a DB grid, use it for the pager messages too"; "the name for every column and name or counts for all the rows". Bluetooth, LTE, 5G, pagers, SiriusXM, TETRA, P25 and DMR have a grid and, where there are bytes, a hex and character view; the Observatory's and the emergency panel's lists are grids. D75's "Bluetooth addresses and names are never shown" ends at his request: on the screen only, never written. |
| 2026-12-26 | **The Observatory's waterfall stands right under its wave** (§6r.2; reported by Gustavo with a picture): it took the frame's whole width while the wave starts after 7 columns of dB labels, so a carrier was in two places. Same indent as the main view (`test_observatory`, five widths). |
| 2026-12-26 | **The Observatory's wave stands still no more** (§6r.2; reported by Gustavo: "the waterfall works but the wave works for less than a second and freezes"): from a band's second visit on it showed the average of the last sweep, which changes once a sweep. Now it is the live spectrum, as the waterfall is, and its axis holds the highest burst. `test_observatory`: 1 032 of 1 032 spectra left the old wave still, 0 the new. On the air: a whole tour of the 32 bands within reach in about 5 min 20 s. |
| 2026-12-26 | **The Observatory, eight decoders, the crisis watch and the satellites' orbits** (D75–D77, §6r, §6p), asked by Gustavo with a link to esp32-space-observatory (Keven Crick, GPL-3.0): "understand what it does and put it into TUIRadio in a panel only for it, and if there are decoders add them too"; then "add all you can, so that others in other areas can use it", "the animations and the signals, everything … rich and complete", pagers and police / fire radio "and everything useful in a moment of crisis and emergency", "also in the emergency panel". **What changed:** decoders **LTE, NR (5G), BLE, SDARS, PAGER, TETRA, P25, DMR** with the encoders their tests need; `Observatory`, `SignalBook`, `ObservatoryPanel`, `SkyModel`, `SkyGlobe`, `Orbits`; the toolbar's **Observatory** button (key `u`); **Crisis watch** in the emergency panel and eight new channels. **Fixed on the way:** a narrow IQ decoder tuned beside the centre of a HackRF at 4 MS/s or more was deaf, because the baseband filter was set to the channel's width (AIS, VDL2, D-STAR and LoRa had it too); an aircraft in an emergency could sit below the ADS-B table's last visible row (now first). **Moved:** the decoders' own views (ADS-B, TV, FT8, pictures) from the Decoder menu, which had grown past the screen, to the View menu. **Reviews:** correctness (16 findings, all fixed, §6r.7) and security (§6r.8). |
| 2026-12-17 | **One minimal view everywhere: the DVB-T2 strip** (D72, §6p), asked by Gustavo with a screenshot of the DVB-T2 strip: "this minimal waterfall + waves from DVB-T2 must be the default for minimal waterfall on all decoder or modes, if it gets minimal that is what it must be". **Before:** with Tones on, the strip over a big view (FT8 / FT4 dashboard and map, JS8) had no sound (it stayed in the audio panel); the band view at its least squeezed the spectrum to one row (the band plan and the axis, no trace); Tones on in a window too short for the audio panel showed no sound at all. **Now:** every strip is `[ band 3/4 | sound 1/4 ]` (the sound unless `v` hides it), the spectrum keeps the strip's 4 rows in the band view too, the band view's least is the strip's 9 rows (`kMinBandRows` = `kStripRows`), and wherever the audio panel is not shown under the band view (Tones on or off) the band view carries the sound in its right quarter. Tests: `test_emergency` (Tones on, a short window: the sound in the band view's quarter and the spectrum's trace kept; FT8 dashboard with Tones on: the strip carries the sound; its axis labels round and apart: the narrow quarter had run them together, `0 5001k1.5k…`), `test_tone_waterfall` (bar 2 dragged up 4, not 6: the band view's least is now 9 rows; the big panel has no audio panel under the tone waterfall). |
| 2026-12-18 | **A live constellation in the tone waterfall** (D74, §6o), asked by Gustavo ("please add a live constellation at the far right of that as the default for that panel"; the tone, chosen over the RF channel). The sound mixed down at the decoder's tone (or the strongest one), averaged over a symbol, drawn as density dots with a short trail at the tone waterfall's right end. New: `AudioAnalyzer::recent`, `dsp::toneConstellation`, `Radio::toneIq`. |
| 2026-12-18 | **Old HackRF firmware is warned about** (D73, E100), asked by Gustavo after his HackRF One kept landing TV 33 2.857 MHz off ("if I put the 570 and just slightly move to 570.000.100 it shift offset totally out"). The cause was the board (firmware 2024.02.1), not TUIRadio: proved with a probe that retuned it thousands of times while measuring where the channel really landed; firmware 2026.01.3 cured it (E100). New: `HackRf::firmwareAdvice`, `Source::advice`, `Radio::sourceAdvice`; the headline in the status bar while that receiver is in use, the whole text as a notice once per receiver (start, any switch, reconnect), and a `warning:` line in `--headless` / `--server`. Tests: `test_hackrf` (versions older, equal, newer, unparsable, cut short, a huge year; the simulated board on 2024.02.1 warned), `test_ui_layout` (a receiver with advice switched in: the notice shown; a later notice replaces it and the headline stays in the status bar; back on the demo band the headline goes; the check fails with the interface's call removed). |
| 2026-12-18 | **Screenshots on a bigger terminal**, asked by Gustavo: "make it bigger in relation with number of lines and cols, update it all". `tools/screenshots.cpp` takes the pictures on 240 x 70 cells (`kShotCols` x `kShotRows`, was 160 x 50; GNSS 160 x 46; `narrow.png` stays 80 x 30 on purpose); every crop is found on the screen instead of fixed cells (a panel by its title, a menu under its label, the spectrum between the control bar and the waterfall, the audio spectrum above the tones panel's rule), so a layout change no longer cuts a picture (the old device-menu.png showed the frequency display: its crop had drifted). `Options::findDevices` off now also keeps plugged-in USB receivers out of the Device menu and Settings (it already kept them out of the decoder's offer): regenerating with a HackRF plugged in put its serial number in device-menu.png. All 17 pictures regenerated, D72's strips included. |
| 2026-12-18 | **rtl_tcp clients cannot turn the antenna power on** (D71 revised, R25.4), asked by Gustavo ("Block it by default"). The server ignores command 0x0e with a non-zero value unless started with `--server-bias-tee` (new; not saved); a client's off is always honoured. Tests: `test_server` (on refused by default, off honoured, on with the opt-in). |
| 2026-12-15 | **All antenna-power switches ask first** (D71, R6q.20), asked by Gustavo ("Yes, all ask"). The GNSS header's Bias-tee toggle and the Source section's Bias T now show the warning and *Power on* / *Keep off* before turning the bias-tee on, like the Settings field (one `askBiasTee`); off stays immediate; `--bias-tee` unchanged. Tests: `test_ui_layout` (the header toggle asks, Keep off leaves it off, Power on turns it on; the Source Bias T asks outside GNSS, with no GNSS sentence). |
| 2026-12-15 | **GNSS options in Settings** (D70, R6q.20), asked by Gustavo. Settings > Decoder: gnss now holds the NMEA output, the orbit file (RINEX), *Fix as locator*, antenna power (bias-tee) with its warning and a confirmation before it turns on, *Use the fix*, and the rough place used for coarse time, beside Deep search; each command-line option shows there and can be changed while GNSS runs (NMEA reopened, orbits merged and the receiver restarted hot). New: `gnss::mergeEphemerides`, `app::readOrbitFile`, `GnssDecoder::addOrbits`, `GnssLink::setNmea` / `setLocatorFromFix`. **Found in review and fixed:** text fields report every key, so typing would have opened `tcp:1`, `tcp:10` … and re-read the orbit file per key (now typed values are only saved; **Apply GNSS** applies them); *Power on* answered after GNSS stopped would have left DC on (now refused); the orbit file could be a FIFO or a device that blocks the interface (now opened without blocking and refused unless a regular file, checked on the open file). Tests: `test_gnss` 82 → 83, `test_gnss_app` 42 → 48, `test_ui_layout` 251 → 256; each failed with its piece disabled (the Settings fields, the stop guard, the FIFO and folder refusals, the running decoder's orbits). |
| 2026-12-15 | **GNSS weak signals** (D69, §6q.7, R6q.14–R6q.19, E98–E99), asked by Gustavo. Phase 0, the probe (`bin/gnss-probe`): his HackRF on a VHF/UHF antenna showed no satellite above ~21 dB-Hz, and three real problems: the long-search threshold underflowed (every PRN "found"), the code drift smeared long searches, the HackRF's DC spike correlated with every code. Fixed: log-space threshold, drift compensation, per-row CFAR, a DC blocker; the HackRF's gain stages for GPS; Deep search 10 ms coherent, several PRNs per collection; a noise floor from codes nobody sends (the real 4 s search's 42 "finds" were noise); weak tracking by frequency lock with energy bit sync and differential bits; a coarse-time fix from codes and orbits (`--gnss-ephemeris FILE`, RINEX 2/3, read as hostile input; the station's locator as the rough place). Simulator: a fix at 23 dB-Hz in 7.6 s where there was none below ~30 (E99). His recording still shows no satellite above ~19 dB-Hz (E98): the antenna is the limit now. New: `gnss/Rinex`, `gnss/CoarseTime`, `tools/gnss-probe`, `--gnss-ephemeris`. Tests: `test_gnss` 64 → 82, `test_gnss_e2e` 26 → 29, `test_security_gnss` 9 → 17, `test_gnss_app` 35 → 42; each fix's test failed before it (drift: 229 chips off; coarse time: no fix; stop: 15.2 s). ASan + UBSan clean. |
| 2026-12-15 | **GNSS: antenna power off by default** (D63 revised), asked by Gustavo after the first real-hardware run (a HackRF on a VHF/UHF antenna with its own amplifier): "make the antenna power off as default". Starting GNSS no longer switches the bias-tee on; the header says so when it is off, `--bias-tee` or the header toggle switch it on, and the state from before GNSS comes back at the stop. `--gnss-no-bias-tee` removed (nothing left to stop). Tests: `test_ui_layout` (GNSS leaves it off; the toggle; on at the stop put back off), the help. |
| 2026-12-15 | **GNSS: GPS L1 C/A positioning** (D62–D68, §6q), asked by Gustavo: "a complete GNSS positioning, with visual accuracy for the satellites and all graphical and visual elements to make it really rich and useful"; design shown (hardware, scope, chain, screen, proof) and confirmed: "Yes, build it". **What changed:** `src/gnss/` (new library: C/A codes, FFT acquisition with Gamma threshold and squared-signal Doppler refinement, three-stage carrier tracking, LNAV, orbits, Klobuchar and troposphere, Hatch smoothing, weighted LSQ PVT with chi-square RAIM, DOP / CEP / 2DRMS, warm and hot starts from `gnss.ini`, NMEA, interference excision, `SkySimulator`); `dec::GnssDecoder` (`Kind::Gnss`, `--decoder gnss`); `Radio`: the refusal of a receiver that cannot tune the channel (R6q.13), `gnssView()` / `gnssStore()`, `setBiasTee` now says whether the receiver has one; `app::GnssPanel` (the screen), `app::NmeaOut` (PTY / TCP), `app::GnssLink` (NMEA, gnss.ini, locator; the interface and headless); `Ui`: the GNSS screen (p), bias-tee on and back, *Use the GNSS fix as my position*; `Store`: `gnss.ini` a config file; options `--gnss-nmea`, `--gnss-set-locator`, `--gnss-no-bias-tee`; channels list row and note. Graphicx: `PolarPlot`, `BarChart` bar colours and reference line, `Scatter` circles (its own changelog). **Found on the way:** Doppler bins off the 500 Hz grid aliased three satellites away; RAIM never fired (it tested the fix's own σ); inverted bits need no polarity search; the store accepted finite but impossible clock terms; junk IQ steered the first search; the band × guard asked 2.07 MS/s (resampling) → 1.7 MHz; one carrier near L1 gave 12 false channels → excision (D68). Tests: `test_gnss` (64), `test_gnss_e2e` (26), `test_security_gnss` (9), `test_gnss_app` (32) new; `test_decoder_input` 32 → 37; `test_ui_layout` +9 GNSS checks; Graphicx `test_export` 122 → 141. E92–E96, P53–P56. |
| 2026-12-12 | **Emergency panel: channels by the receiver's reach; the strip carries the sound** (D61 revised, §6p), from Gustavo's screenshot on an IC-7300MK2: channels 6 and 7 (156.800, 121.500) were not marked. **Cause:** the radio tunes up to 74.8 MHz, so the dial stopped at its edge, no row matched the dial and the log said TUNE 156.800 all the same. **Fix:** `emergency::reachableFirst`: the channels the receiver tunes first, keys 1-9 theirs; the rest dimmed at the bottom, "(beyond this receiver)", refused with a message; the list made again when the receiver changes. **Asked with it:** the band strip over the emergency panel, and the strip as the minimal view everywhere with the sound in its right quarter when no tone waterfall is shown; Tones off in a short window, the band view takes that form (§6p). Tests: `test_emergency` 60 → 65 (the reach order, 6 marks its row, the strip with the sound over the panel, the band view's quarter in a short window, the audio panel when there is room); `test_ui_layout` 239 (the TV strip's trace-cell floor 20 → 15: the band has 3 of the strip's 4 parts). |
| 2026-12-12 | **The emergency panel** (D61, §6p), asked by Gustavo: "look to Flrig EMCOMM, understand how its receiver works and adds the emergency mode … if the button on a visually easy accessible top way, it starts a emergency panel, with all the things needed … make it easier for desperate moments"; research (public pages: ARRL NBEMS, w1hkj.org fldigi / flmsg help, flmsg's `wrap.cxx` and `crc16.h` read on GitHub, IARU R1 emergency frequencies, 47 CFR 97.401, NWS) and the design approved ("Yes, build it"). **What changed:** `src/app/Emergency.*` (channels by region, region from the locator, CRC-16/MODBUS, `WrapScanner`, `LineGatherer`, `RateLimit`, the log and forms files, ICS-213); `Ui`: the red **EMERGENCY** toolbar button (key `E`, Tools menu), the panel in the body's place (big UTC clock and REC light, channels on `1`–`9`, big received text, UTC log, ICS-213 form on `M`, Region button), recording started into the Recorder's folder or `emergency/`, `startRecording()` split out of `toggleRecording()`, the toolbar indices as named constants, the toolbar's Help button removed so it fits one row at 160 (Help: F1, h, ?, View); `Radio::takeDecoderText(out, raw)`; demo: a PSK125 station on 14.300 MHz sending a wrapped ICS-213. Graphicx: `Toolbar::alert` (its own changelog). **Found on the way:** the PSK decoder reads at the tone's frequency (DecoderPlan's shift), so the emergency flow is tune, then AUTO. **Review (independent, before tests passed):** the checksum fed shown text (`\r` → `?`: CRLF forms always damaged) → raw bytes; a flood of tiny blocks could fill the disk → no checksum or empty body = not a form, 20 a minute; a quadratic scan on many markers → one pass; text missed with the decoder panel hidden → fed anyway; FT8/JS8 lines logged twice → once; a cut inside a character at exactly 200 bytes; checksum from `[WRAP:fn `; reset on tune; ICS-213 message lines kept; Esc asks before discarding a typed form. Tests: `test_emergency` new (60 checks; 15 failed before the interface was built), `test_ui_layout` 238 → 239 (EMERGENCY first and red, the toolbar one row at 160; the panel's channel keys counted as the list's mouse), Graphicx `test_core` 69 → 74. README (a feature row, keys, mouse, files), `--help`. P51 (MT63, Olivia …). E90. |
| 2026-12-12 | **Release binaries: `make delivery`, `env.sh`, and CI on a `v*` tag** (D60, §1.2, §1.3), asked by Gustavo: "I want you to have a way to have a ci to create native static binary for linux x86 and arm, mac", then "have a env.sh to also install everything needed to also do it from my terminal with make delivery where those files will not have debug and also the -o3", "the ci would only trigger that remotelly once a tag is created", "mac and linux locally"; his choice for Linux from a Mac: GCC cross toolchains, glibc; then, when Homebrew refused them (it wants Xcode 27 on macOS 27, his Xcode.app is 26.4.1), a direct download. `make delivery` builds `delivery/tuiradio-{macos-universal,linux-x86_64,linux-arm64}` with `-O3 -DNDEBUG`, no `-g`, stripped, checked (Linux: `file` says statically linked; macOS: `otool -L` lists only `/usr/lib` and `/System`), plus `SHA256SUMS`. `env.sh` installs the toolchains (macOS: messense's GCC 15.2 `x86_64-unknown-linux-gnu` / `aarch64-unknown-linux-gnu` release tarballs, SHA-256 pinned, into `toolchains/`; apt on Debian/Ubuntu: `g++`, the other architecture's cross `g++`, `file`). `.github/workflows/release.yml`: only on a pushed `v*` tag, three native runners (`ubuntu-24.04`, `ubuntu-24.04-arm`, `macos-15`) each run `./env.sh` and `make delivery` for their own target, then one job attaches the binaries and the checksums to the tag's GitHub release. `src/dtv/Dvbt2Fec.cpp` includes `<string>` (GCC stopped there: the first Linux build's only error). The Makefile gained `OPT` (was the default `CXXFLAGS`), `B` (object folder), `BIN` (where `tuiradio` goes), `TARGET_OS` and `HOSTCXX` (the generators run on the build machine). Evidence E89. |
| 2026-12-12 | **Decoder bar everywhere; the tone waterfall keeps its rows** (D58 revised, §6o), asked by Gustavo: "the default decoder panel can be resized vertically as well"; "the default size of the wave, waterfall and tone must be like this" (his 338 × 93 screen: tone waterfall about 12 rows of 75); "when resizing the default decode, the size of the tone is unchanged and only the wave + waterfall changes until the minimal size". The Tones-off screen's decoder panel gets a bar (`todayDecSplit`, one fraction with bar 2, `split_tone_decoder`); the tone waterfall's first size is 16 % (`kDefaultToneShare`) of the band view and itself, then kept in rows (`tone_rows`, bar 1); bar 2 and window changes move only the band view, down to its least. Tests: `test_tone_waterfall` 87 → 92 (first size 16 %; FT8 keeps the rows; bar 2 up 6 and to the top: only the band view; back; the Tones-off decoder bar and its shared size; `m` with the decoder bar). |
| 2026-12-12 | **Tone waterfall with any decoder or none, on by default** (D58 revised, §6o), asked by Gustavo: "make tones always available, and by default on". `toneOn()` = the Tones button and not over ADS-B, TV or a big picture (the decoder test removed); no slot lines without a decoder (`toneSlotSeconds` checks `decoderOn`: the last decoder's kind is kept after it stops). Tests: `test_tone_waterfall` 86 → 87 (no decoder: shown with bar 1 only, off: the screen as before; CW: shown with both bars; decoder off: it stays); `test_ui_layout`'s CW marker search starts under the toolbar (the lit Tones button has a `T` on the accent colour), 238 checks, 1 failed (the ADS-B timing check, as P45). |
| 2026-12-12 | **Tone waterfall: standard size, sizes that follow, a Tones button** (D58 revised, §6o), asked by Gustavo after seeing it. The decoder panel opens at its usual 33.4 % (`kDecoderPanelPercent`, now also the usual screen's constant); the tone waterfall at 30 % (`kDefaultToneShare`) of the band view and itself; bar 2 moves the audio panel and the band view and tone waterfall share the rest in proportion (plain `Splitter` fractions, kept as `split_tone_decoder` / `split_tone_band`; the rows model for the normal view removed); toolbar buttons **Waterfall** (key `Y`, the band waterfall: the spectrum takes its rows, in the band view and in every strip; `band_waterfall` kept) and **Tones** after AUTO (key `y`, View menu, `tone_waterfall` kept; lit while shown, greyed with other decoders); the big panel shows the strip over the view when Tones is off. The toolbar's item order moved Filters to index 7 (`F`). Tests: `test_tone_waterfall` 71 → 86 (the Waterfall button in the normal view and the strip: 6 checks) (the drags rewritten for proportions; the decoder panel's size against CW's; the button in the normal view and the big panel; the slot-line check waits 0.5 s past the slot, not 1 s, so the line is still inside a short tone waterfall); `test_ui_layout`'s `clickField` now picks the Settings field (a row with `[` after the label), not the toolbar's Tones. E87. |
| 2026-12-12 | **A rate the receiver does not deliver is reported** (D59, §5, closes P47): asked by Gustavo ("fix P47: warn when the stick delivers less than asked"). `Radio` compares the samples it receives each second with the rate in use; three seconds under 95 % (without queue drops) set `Snapshot::rateShort`: a notice and `RATE got/asked MS/s` in the status bar, `SHORT got/asked` in `--headless`. |
| 2026-12-11 | **A tone waterfall for FT8, FT4, JS8 and MTX; coloured decode lines** (D58, §6o), asked by Gustavo with a WSJT-X wide graph: "a special waterfall to show the tones … also the color highlight for FT8/4"; his layout: band view / bar 1 / tone waterfall / audio panel (6 rows) / bar 2 / decoder panel; in the big views (m, the dashboard, JS8's p) strip / bar / view / bar / tone waterfall. **What changed:** `src/dsp/ToneWaterfall.*` (rows from the sound in Radio's audio tap, 8192-point Hann FFTs half a window apart, a row each 0.1 s, the peak over the hop, a bounded queue); `src/app/ToneDecodes.*` (each decode's class, label, frequency, slot end; sanitised); `Radio::setToneWaterfall`, `takeToneRows`, `takeToneDecodes`; `FtxDecode::line`; `Js8Decoder::takeTextLines` (`Js8Line`); `Ui`: the tone panel (Graphicx `Waterfall` with marks and scale, the band's colormap and sliders), the decode lines coloured through `TextView::appendLine(line, Rgb)` (never markup), four splitters whose sizes are kept in rows (`syncToneBars`). Graphicx (its own changelog): `Waterfall` row marks and scale, `TextView` colour runs. **As built, beyond §6o's table:** windows half a window apart (not one a hop), a scale on top, the floor following the tone waterfall's own noise, JS8's slot = its first enabled speed, MTX rows only, and in a short window the order in which panes give rows (§6o "As built"). **Found on the way:** a refused drag stored the size held by the least, and a small window overwrote the sizes asked for (both fixed: asked and shown kept apart); at 160 × 50 the dashboard's charts lost their room to the tone waterfall: the tone waterfall and then the strip now give their rows first (to 3 and 6) so the big view keeps up to 14, but at 50 rows (with the audio panel and a 13-row decoder panel) the dashboard still gets 9 rows and its two charts none; `test_ui_layout`'s chart check moved to 160 × 60 (filters and summary still checked at 50); hiding `v` or a shorter decoder panel gives them back. Tests: `test_tone_waterfall` 71 (new), `test_ui_layout` 237 → 238 (the dashboard check split in two), Graphicx `test_ui` 206 → 240; E87. README (a feature row, the mouse row), `src/dsp/README.md`, `src/decoders/README.md`. No key added. |
| 2026-12-11 | **H.264 Main and High, progressive** (D57, §6n), asked by Gustavo: "now add H.264 Main/High CABAC"; choices: progressive Main + High this round, the context tables generated from FFmpeg's `h264_cabac.c` (downloaded with his yes). CABAC (engine shared with HEVC), B slices (spatial / temporal direct, bi-prediction, implicit / explicit weights), 8x8 transform, Intra 8x8, scaling matrices, POC-order output; interlace, 4:2:2 / 4:4:4, > 8 bits still refused with a reason. Closes P49: DATV's High profile CABAC pictures now show. Tests: `test_dtv h264` 5 → 20, `test_datvtv` 32 → 34; E86. |
| 2026-12-11 | **DATV (DVB-S / DVB-S2) reception, the TV channel badge and Space, and an LNB offset** (D54–D56, §6k–§6m), asked by Gustavo: "can we also add a DATV HDTV reception to our TUIRadio?" → "both, and for our DTV, please share the big panel between, and I want that when we switch to the big panel we also overlay in BIG LETTERS the channel number and the name of the channel in the top left, and we can use space to cycle between the available digital tv in that digital channel, always showing that overlay for about 5 secs on change as well and on big panel shown." Chosen: one DATV decoder that detects DVB-S or DVB-S2; symbol rate Auto plus the ham ladder; the badge's number is the LCN, else the service's position; a signed converter offset for LNBs (QO-100). **What changed:** `src/dtv/Datv*`, `Dvbs2Tables.*` (generated by `tools/dvbs2-tables.py` from gr-dtv, downloaded with Gustavo's yes), `Dvbt2Fec` (S2-only LDPC rates, BCH t = 8, damping 0.9 for small check degrees; DVB-T2 unchanged); `src/decoders/DatvTv.*` (`--decoder datv`), `TsPlayer.*` (the TS player and the overload policy `TvPace`, moved out of DVB-T2 and shared), `dec::TvDecoder` (Radio copies TvInfo and records TS for all three TV decoders alike), `Kind::Datv`, Settings › Decoder (Symbol rate, Standard), the QO-100 beacon in Channels; `src/app/TvBadge.*` from Graphicx widgets (`BigText::scale` added to Graphicx); `Radio`: the converter at every place the receiver is tuned (start, reconnect, sample rate), set before `start()` so a saved QO-100 dial survives a restart, and never moving a recording; `--lnb`. **Found and fixed on the way:** the badge first drew itself (refused by `check-no-render`); Auto stopped at 1 MS/s (now 1.5, at 4.8 MS/s); S2 locked on noise (same-PLS rule); fed directly by a HackRF, the search fell behind real time (the ceiling, the resting DVB-S search); the search log flooded the decoder text; a second Space soon after the first chose the same service again; names from the air could start a new log line. Tests: `test_datv` 115, `test_datvtv` 32, `test_tvbadge` 23, `test_server` 67 (D56: 12), `test_ui_layout` (D54); E85. Open: P49 (H.264 Main/High), P50 (no live DATV yet). |
| 2026-12-10 | **A network receiver runs from 0.5 MS/s to its server's device's top rate; the server decimates what the device cannot run** (D53, §6j), asked by Gustavo: "for the sample rate from network, I want to start on 500 k up to the maximum reported by the device connected at the server"; chosen: "Server decimates", "Beacon reports it". The beacon gains `rate_min` (500000) and `rate_max` (the device's top: a HackRF 20 MS/s, an MSi 10, an RTL-SDR 3.2); the client's Sample rate list is a ladder from 0.5 MS/s to `rate_max`. A rate the device cannot run (a HackRF below 2 MS/s, an RTL-SDR between 0.3 and 0.9) is served by running the device at the smallest whole multiple it can and decimating on the server. |
| 2026-12-10 | **The sample rate can be changed on a network receiver** (asked by Gustavo: "I want to change the sample rate even on the network server connection"). The server already obeyed rtl_tcp's rate command (0x02, 225 kHz … 20 MS/s) and the client sent it, but Settings › Sample rate listed rates only for `rtl:`, `hackrf:` and `msi:` receivers: a `tcp:` receiver showed its current rate alone, nothing to choose. Now a network receiver offers the same list as the receiver on the server: the HackRF list (2 … 20 MS/s) for a server whose beacon says 6 GHz, the MSi list for 2 GHz, the RTL list otherwise (a plain rtl_tcp server); the current rate is added when the list lacks it, as for every receiver. The lists moved from `Ui.cpp` to `app::sampleRateChoices(id, current, ranges)` (Source.h) so they are tested; `Radio::sampleRateRanges()` gives the receiver's ranges. `test_server` +checks: the three lists for a network receiver, and a rate chosen on the client (10 MS/s, then 2.4 MS/s) reaching the server's receiver. |
| 2026-12-10 | **The server's status line: dropped this round, its share, the total** (asked by Gustavo: "to the server status line add how much percentage was dropped, the actual dropped blocks in that round and the total"). The 10-second line (`--server`) ended in "N blocks dropped" (the total since start); it now ends in `dropped R of O (P %), T total`: R the blocks dropped in this round, O the blocks the server had for its clients in this round (one per block fed per client: with two clients a block counts twice), P = 100 · R / O with one decimal, T the total since start. A round with nothing for any client (no clients) shows `dropped 0 of 0 (-)`, never a made-up 0 %. `IqServer::blocksOffered()` (new) and `blocksDropped()` are 64-bit; `app::dropStatus(dropped, offered, total)` writes the text. `test_server` +checks: the text's edge cases, and a client that never reads fed 600 blocks: offered 600, at least 300 dropped, the percentage matching. |
| 2026-12-10 | **Panes resized with the mouse** ("I want to be able to resize vertically using mouse the band activity and message ... the settings and the upper panel, also port it on Graphics to be horizontal and vertical"). Graphicx gains `Splitter` and `split()` (both directions, on a cell or on a frame's border). Two bars here, both on the upper panel's bottom border (grip `═══`): the side bar's lists over **Settings** (`sideSplit`, 1/3 by default, lists ≥ 8 rows, Settings ≥ 10), and JS8's **band activity** over the messages (`js8Split`, 0.6; in the narrow JS8 layout, over call activity and the messages). Each place is saved after a drag (`split_side`, `split_js8`, 0.05-0.95, else the default). `test_ui_layout` 229 → 234 (JS8 narrow and wide, side bar, both saved). README mouse row, docs/JS8.md. |
| 2026-12-10 | **FreeDV, receive only** ("port the FreeDV to decode digital freedv voice"). Two sub-agent ports from codec2 (LGPL-2.1, commit 310777b1): `src/codecs/Codec2.*` (3200 … 1300, 700C; codebooks generated by `tools/codec2-cbgen.cpp` into `Codec2Codebooks.cpp`; byte-identical to the C in every mode, `test_codec2` 80) and `src/decoders/FreeDvModem.*` + `FreeDv{Fdmdv,Ofdm,Coding,Tables}.cpp` (1600 FDMDV, 700D / 700E OFDM + LDPC, varicode text; Rx and Tx frame-for-frame identical to the C, `test_freedv_modem` 63). New `dec::Kind::FreeDv` ("FREEDV", aliases FDV, FREE-DV, FREEDV1600/700D/700E; audio USB 3 kHz) `FreeDvDecoder`: input resampled to 8 kHz, 40 ms pieces; Auto runs the three receivers and locks on the first giving 3 clean frames in a row (each modem's sync flag also fires on the other modes), only it until 2 s out of sync; frames to speech as freedv_api (700D / E: errors or trial sync = silence; squelch by SNR 1600 2 / 700D −2 / 700E +1 dB), 48 kHz `hasAudio`; text lines, sync / lost lines, status mode · SNR · offset · clean %. Squelch off: the band while not in sync. App: FreeDV calling frequencies, Settings > Decoder (mode, squelch), menu, help; DATA on with it. Docs `docs/FreeDV.md`, README, decoders README. Tests: `test_freedv` (31: each mode locks in Auto and names itself, callsign, speech envelope vs Codec 2 ≥ 0.95 (0.98 measured), time kept, ±40 Hz, manual mode, noise silent, squelch off, robustness; clean under ASan/UBSan), `test_decoder_input` 29 kinds. New `dec::hasOwnSound(Kind)` (DAB, DRM, ISDB-T, DVB-T2, FreeDV) is the one list Radio uses to play a decoder's sound in place of the receiver's; `test_decoder_input` checks it against every decoder's `hasAudio()` (FreeDV had been missing: both sounds played). Live: 16 min on 7.177 / 3.625 / 14.236 MHz on the IC-7300 heard no FreeDV (no lock, silence). JS8 retested live through Radio + ICOM + DATA: 7 frames in 15 min, the same 7 an offline decode of the same audio finds. 2020 / 2020B / RADE not received (neural vocoders). |
| 2026-12-10 | **DATA mode** ("start adding the digital toggle mode in front of the modes, like ... ic-7300"; "all digital mode MUST enable it on enabling moment also to set the minimal sample rate if small and the correct bandwidth ... automatically"; "everything disabled must also be grayed in the settings, until the digital is toggled off"). `RadioSettings::dataMode`, `Radio::setDataMode`: `applyFilters` bypasses blanker, NR, hum, notch, voice cleaner, limiter (and its retune mute) and the audio high-pass, and opens USB / LSB to at least 3 kHz; the filter settings are kept. `Source::setRadioData`; ICOM: CI-V `1A 06 01 01` / `1A 06 00 00`, sent again after each mode change and on (re)connect. `Radio::applyAudioDecoderInput`: every audio decoder but CW turns DATA on when it starts, sets its filter width and raises the receiver's rate when it is below 2 x (filter + shift) x guard (via `planRate`, never lowered); `restoreDecoderInput` turns DATA back off when it was off before (DATA set by hand stays). UI: a **DATA** button before the mode buttons, key **0**, *Tune ▾ > DATA*; saved (`data_mode`, by hand only). While on, Settings' *Noise reduction* and *High pass* are disabled (gray) and the Filters menu items too. Tests: `test_ui_layout` (JS8 turns DATA on at 3 kHz, back off when it stops, 0 by hand stays). |
| 2026-12-10 | **JS8 (JS8Call), receive only** ("por the full JS8Call, including a real TUI to watch the messages"; tested on the IC-7300). New `dec::Kind::Js8` ("JS8", alias JS8CALL; audio USB 3 kHz). `src/decoders/Js8Modem.*`: the four speeds A Normal 15 s / B Fast 10 s / C Turbo 6 s / E Slow 30 s (FT8's Costas array for Normal, JS8Call's modified arrays for the rest), LDPC (174,87) with JS8Call's CRC-12, generator and BP (WSJT-X tables); engine at 12800 / 10240 S/s so symbols are radix-2: spectrogram Costas candidates, per-candidate decimation to 32 samples a symbol, fine sync, three soft-bit variants, BP, subtract, second pass. OSD tried and removed (false frames on live band noise, CRC-12 too weak). `src/decoders/Js8Message.*` (sub-agent port of varicode.cpp, Huffman, JSC with the 262,144-word dictionary in `data/js8/`, built into the library by `tools/js8-jscgen.cpp`; its `Submode` bitmask enum renamed `VaricodeSubmode` to free the name for the modem's). `src/decoders/Js8.*` `Js8Decoder`: two rings, period ends per speed on the corrected clock, messages put together by speed + offset (±10 Hz) from first to last frame (3 periods apart: a new one; 4 silent: ended unfinished), band activity, stations (grid, distance from the locator), `Js8View` for the screen. App: JS8 dials (JS8Call's list), Settings > Decoder (speeds, deep, band, my call, my groups), `Radio::js8View()`, the **JS8 screen** (p): band activity, call activity, messages (to me highlighted; a station picked filters its conversation, Enter: all). Docs: `docs/JS8.md`, README, decoders README, credits. Tests: `test_js8` (37: code, every speed, thresholds Normal −19 / Fast −16 / Turbo −13 / Slow −22 dB, no false decodes on noise, a 48 kHz end-to-end with four messages and two speeds, robustness), `test_js8_message` (97), `test_decoder_input` 28 kinds. |
| 2026-12-10 | **ADS-B dashboard** ("I want also a default dashboard like that in the image when using ADSB ... apart from the video": elfRadio's Sydney airspace monitor). The ADS-B screen keeps the map, table and events and gains, from ADS-B data only (no on-line routes, schedules or ATC audio): a card for the selected aircraft or else the nearest (callsign in `BigText`, operator, country from `icaoCountry`, category, squawk meaning, altitude ft / m, speed kt / km/h, vertical rate ft/min / m/s, track and compass point, phase, distance and bearing, closest approach, signal); airspace counts (total, on the map, airborne, ground, climbing, descending, level, military, emergency, helicopters, msgs/s); *coming up*, the aircraft passing within 25 km in the next hour, by ETA, selectable. Wide: map over table + events + airspace, card and coming up down the right (30 %, 42-58 columns); narrow (< 130): the three panels in a row under the map. New `src/decoders/AdsbInfo.*` (pure functions): `adsbAirline` / `adsbDesignator` (about 150 ICAO airline designators, sorted, binary search), `adsbMilitary` (callsign prefixes, US block ADF7C8-AFFFFF), `adsbPhase`, `adsbSquawkMeaning`, `adsbEmergency`, `adsbHelicopter`, `adsbClosestApproach` (flat earth). `Radio::adsbMessageRate()`. Selection from map, table or coming up goes through one `selectAdsb`. Tests: `test_decoders_adsb` +15 (74). |
| 2026-12-09 | **MTX decoder** (D51, R28, §6i, E82, P46): asked by Gustavo ("rename unlimited to MTX and add the decoder to our TUIRadio from the submodule"). MTX, his multi-tone data modem (the former "Unlimited HS", now github.com/solariun/MTX, MIT), added as the submodule `external/MTX`; its modem, streaming receiver and link framing (`src/mtx/*.cpp`) built as `build/lib/libmtx.a` (`make` checks the submodule; `MTX=path`), nothing of MTX changed. `src/decoders/Mtx.*` (`dec::MtxDecoder`, `Kind::Mtx`, "MTX", also parsed from "multitone"): the audio resampled to the profile's rate (ssb, nfm 8 kHz; wfm 24 kHz), `mtx::StreamReceiver`, and every frame's line (mode, sender id, codewords good, SNR, offset, clock) with what it carries: the link report (who hears whom at what SNR), the link frames (AX.25 read with `ax25ParseFrame`, APRS too; else printable bytes; optional hex) or the on-air test pattern's ID line ("MTX TEST DE ..."). `planDecoder`: ssb (USB 3 kHz) below 30 MHz, nfm (NFM 12.5 kHz) above; Settings > Decoder: profile (wfm: NFM 25 kHz), link frames in hex. Channels: none yet. Menu "MTX (multi-tone data modem)". Tests: `test_mtx` 19; `test_decoder_input` counts 27 kinds; `test_files` lets MTX, like SpeedX, have no channels. Whole suite: every program passes but `test_ui_layout`'s two AUTO VARA checks, P45 (they fail and pass the same way on the code before this change).
| 2026-12-09 | **The submodule update says so; Graphicx does the same** ("so tuiradio and also graphics must run and only have UPDATE=0 to avoid on make"). TUIRadio's `make` already ran `git submodule sync --recursive` and `git submodule update --init --recursive` first (2026-12-08), silently; it now prints one line saying so (and that `make UPDATE=0` skips it). Graphicx's Makefile gains the same step and `UPDATE=0`; the Graphicx submodule moves to that commit (which also brings its Gauge change). |
| 2026-12-09 | **Fitipower FC0013 tuner** (D52) — Gustavo's new stick ("I have a new RTL-SDR dongle … please port it and make it work"; "port it entirely, same as the MSi": no library, TUIRadio's own code): `0bda:2832` "Generic RTL2832U", serial 77771111153705700, refused until now ("unsupported tuner chip"). Found by reading every I2C address through the RTL2832U's repeater: the tuner answers at 0xc6 with 0xa3 at register 0 (an FC0013; 0xa0 is the stick's empty EEPROM). New `src/rtlsdr/FC0013.{h,cpp}` (`detail::FC0013`), a port of librtlsdr's `tuner_fc0013.c` and its `fc0013_*` glue in `librtlsdr.c` (GPL-2.0-or-later, Hans-Frieder Vogt, Fitipower, Steve Markgraf), value for value: the init table, the VHF tracking filter, the VHF / UHF selection, the multiplier and VCO choice, the fractional-N PLL (integer arithmetic as in C), the 6 MHz filter librtlsdr always asks for, VCO calibration and re-selection, the LNA gain table (23 steps, −9.9 to 19.7 dB), automatic gain (the chip's AGC, a fixed IF gain). A zero-IF tuner, as the E4000: both ADCs, no inversion, offset tuning available (on by default). Probed after the R82xx and the E4000 (librtlsdr probes it right after the E4000: only one chip answers on a stick). The RTL2832U is the same chip as on every stick: up to 3.2 MS/s, whatever the tuner. **Gain on this stick** (measured with Gustavo's amplified VHF/UHF antenna at 99.4 MHz): librtlsdr's fixed IF gain (0x0a) clips the RTL2832U's ADC at every LNA step from +5.8 dB up (38–56 % of the samples at the rails) and the chip's AGC settles at ~30 % clipping, whatever the LNA; register 0x13 is the IF gain (about 2 dB a step). Additions (Gustavo: "Steps + software auto"): 5 steps below librtlsdr's 23 (−29.2, −25.2, −21.2, −18.0, −14.0 dB: the lowest LNA code with the IF gain 0x00 … 0x08, measured), and automatic gain by RtlSdr's own control (`Tuner::softwareAutoGain`: measured on the USB thread, written from its own thread woken by a condition variable; −26 … −12 dBFS, 6 dB down at once on clipping, 4 dB up when quiet; it starts at −9.9 dB). **Automatic gain is now a value of its own** (Gustavo: "Real dB, new auto flag"): `app::kAutoGain` (−1000) and `app::isAutoGain()` replace "any gain below 0 is automatic" in every source, the network server (rtl_tcp command 0x04 as a signed int, −50 … 100 dB), the command line (`--gain -50 … 120` or `auto`), the interface and the settings (saved as `gain=auto`; an older file's `gain=-1` reads as automatic). Real negative gains are gains: the FC0013's ten steps below 0 dB, and the E4000's −1 dB step, left out until now. |
| 2026-12-09 | **Every decoder states its input; the core delivers exactly that** (D48–D50, §6h) — asked by Gustavo with an MSi2500 on an amplified VHF/UHF antenna: "the code allow for the decoder to request from the bandwidth, so it would get the data always on the same length; if the sample rate is below, set it to the next one most suitable; if not allowed, say it can not be initialized … set the channel to where it wants it and the modulation … apply it to all decoders", and "enhance the sample decoding to digital to be resilient and powerful … low-CPU". **Before:** the interface forced a rate for three decoders (ADS-B 2.4, ISDB-T 2.031746, DVB-T2 9.142857 MS/s), every IQ decoder converted the stick's samples itself with its own limits (DVB-T2 refused outside 9.14–20.1 MS/s), and the audio decoders' modulation lived in `DecoderPlan`. **Now:** `dec::InputSpec` (`Decoder::input(dialHz)`): IQ or audio, the modulation (mode, filter, dial shift) for audio, the channel's centre, the bandwidth needed, the exact rate and the block length, and whether the receiver's DC may fall inside the channel. `app::planRate` chooses the receiver's rate (never lowered: a faster receiver keeps its wide view; raised to the next rate it can run when too low, the exact rate when it can run it; refused with the reason when it cannot) and the hardware filter; `dsp::ChannelFeed` turns the receiver's IQ into the decoder's input: DC and I/Q-imbalance correction, the channel mixed to 0 Hz, half-band ÷2 stages, one polyphase resampler to the exact rate (none when the rates match), the decoder's clock error fed back, level and clipping, fixed blocks. All 26 decoders declare their input. |
| 2026-12-08 | **MSi2500 / MSi001 driver: MSI.SDR boards and the SDRplay RSP1** ("I have a new receiver connected, msi sdr, please create the drive for that"). New library `src/msisdr` (`libtuiradio-msisdr`, `msisdr::MsiSdr`): USB `1df7:2500` and `2040:d300`, 100 kHz–2 GHz, 1.3–10 MS/s (14-bit samples up to 6.048 MS/s, 8-bit above), LNA 0/24 dB, mixer 0/19 dB, IF 0–59 dB, the MSi001's IF filters (200 kHz–8 MHz; automatic: the widest at or below the rate unless it keeps under 60 % of the span, then the next up), ppm correction; the MSi2500's vendor requests and the MSi001's registers as the Linux kernel's msi2500 / msi001 drivers describe them (own code). The LO fraction's denominator is searched for the closest fit and the residual turned out of the samples. Samples come 16-bit to the library's user, unsigned 8-bit to the app. `usb::Device` gains `setAltSetting()`, `startIsoStream()` (isochronous IN, one callback per packet: IOKit ReadIsochPipeAsync scheduled frame by frame; usbfs ISO URBs) and `reset()` (re-enumerate / USBDEVFS_RESET); on macOS an unclaimed vendor device that publishes no interfaces gets its configuration set again. A board that starts but stays silent (seen on the MSI.SDR clone, cleared only by a bus reset) is restarted, then reset and reopened, then reported ("unplug it and plug it in again"). App: `MsiSource` (`msi:` ids, the Device menu, `--msi N`, `--list`, chosen at start after RTL-SDR and HackRF), its stages in Settings as *LNA gain*, *IF gain*, *Mixer (+19 dB)* (`GainStageLimits` gains the two names), *Auto gain* is TUIRadio's (level checked 4 times a second: -6 dB on clipping, ±2 dB towards -30 dBFS), its rate list 1.536–10 MS/s. `bin/msi-probe`, `tests/test_msisdr.cpp` (register words worked by hand from the kernel's formulas, the stream format, a session and the silent-board recovery on a fake board: 39 checks). **Live (macOS, MSI.SDR clone):** 2–10 MS/s with no sample skipped after start-up, true rate within 0.25 %; FM stations in the right place (not mirrored) and demodulated by TUIRadio; a 9535.000 kHz shortwave carrier exact; the reset path forced once and streaming again. Not checked: Linux, an RSP1. |
| 2026-12-08 | **Automatic submodule update in the Makefile** ("add to all make files that use submodules automatic git submodule update and recursively update, and add UPDATE=0 to avoid it"): every `make` first runs `git submodule sync --recursive` and `git submodule update --init --recursive` from the repository root (only in a git checkout: `.git` exists, a directory or a file); offline or on any failure it prints one warning to stderr and builds with the submodules as they are. `make UPDATE=0` skips it. Being recursive, it also fetches SpeedX's own submodules (AX25Toolkit, Graphicx), which TUIRadio does not use. Mentioned in the Makefile's usage comment and the README's build section. |
| 2026-12-08 | **The LCD's middle bar thin again; fax / SSTV picture big (m) and its pixel style (s).** ("I am hating this new LCD bulged center, please fix it"; "also on FAX and SSTV add a tougle to see the image in a larger pannel, that can be shared between both decoder UI. using [m] to elnlerge it, aos add the [s] to change the type of the randering, cycling between the available modes on Graphicx".) The dial's middle segment is as thin as the top and bottom ones (Graphicx SegmentDisplay). While the weather fax or SSTV decoder runs, **m** (action `picture.big`, before *Next mode*) moves the picture view up under the spectrum strip, in place of the spectrum and waterfall, and hides the decoder panel (one picture view, so no copy); m again puts it back. **s** (`picture.style`, before *Squelch down*) cycles Graphicx's pixel modes: half, quadrants, braille, ASCII, dots (`RasterView::mode`). Both are stored (`picture_big`, `picture_pixels`) and shared by the two decoders; the panel title starts with `[m - big]` / `[m - small]` and `[s - <style>]`; both in the Decoder menu. test_ui_layout: m / s on SSTV (the mode and squelch untouched), the cycle and its wrap, FAX sharing the big view, m back, the hints gone with the decoder (216 checks, 0 failed). |
| 2026-12-08 | **Dots: a spectrum trace and a TV picture style in braille dots alone.** ("can we port this kind of imaging rendering like that with dots ?" with a fastfetch logo; "also add that to the tuiradio main wave type".) *Settings > Display > Trace* gains **Dots** (stored as `trace=dots`): the line over a halftone of braille dots, denser and brighter higher up, the background left as it is (Graphicx `Plot::Style::Dots`). *Decoder ▾ > TV picture: pixel style* cycles on to **dots** (`tv_pixels=dots`): the picture as dithered braille dots over the panel (Graphicx `PixelMode::Dots`). Graphicx tests cover both (clean under ASan + UBSan); test_ui_layout passes. |
| 2026-12-08 | **ICOM: the passband shading with a decoder on; the spectrum axis at narrow spans.** ("I have a 5khz spam on the icom and it sits far far off", "it was happen while I had a decoder on, the RTTY".) With a decoder on, the shading was drawn at the dial minus the decoder's audio shift (RTTY: 1.5 kHz). That shift moves only an SDR's own receiver; a transceiver demodulates at its own dial, so a 3 kHz LSB band sat at 7.0555-7.0585 MHz in place of 7.057-7.060. `Radio::transceiver()` (Source::audioSource); the passband and the decoder's tone marker leave the shift out for one. The spectrum's frequency labels take as many decimals as their spacing needs (a 5 kHz scope: 7.0575, 7.0583, 7.0592 ... in place of 7.058, 7.058, 7.059). Checked in the ICOM simulator (RTTY on, 5 kHz); test_icom 110/0, test_ui_layout 208/0. |
| 2026-12-07 | **SWR dial removed; the LCD, the menu bar, Settings [-] / [+], Display under Radio, [match], steps on the grid.** ("undo the swr, make the lcd display looks right and at the menu, make a side to side background color to make it look like a menu", "also have skip a line between the lcd and the menu, to make it easier to click", "also move display sub tab at settings bellow radio", "add a callapce all and expand all at the top right of the setting pannel [-][+]", "the step should have a [match] button … matches that of the bandwith", "on step moving, also mode reference on that, like if it is 1k, move always 1.333. 1.334, 1.335".) **SWR:** the dial, `Source::swr` / `Radio::swr`, `IcomSource`'s `15 12` polling, `icom::meterToSwr`, the simulator's SWR and their tests are gone (Graphicx's `Gauge::setNoValue` stays). **LCD:** a glass row under the digits as over them; "MHz" on the glass, after the digits on the last row (Graphicx `SegmentDisplay::unit`; the separate unit label gone). **Menu:** the toolbar is one colour from side to side (Graphicx `Toolbar::bar`), from the screen's left edge, with a blank row above it under the tall dial (the space the other panels get counts it). **Settings:** Display right after Radio; **[-]** / **[+]** on the panel's top border at the right fold / open every section (Graphicx `Form::sectionTitles`, `Button::padded`), kept across rebuilds as a click on one title is. **Step:** **[match]** beside it (Graphicx `Button::solid`) makes the step the bandwidth exactly (the Step spin shows it; saved as `step_match`; any other step choice clears it). ←/→, Shift+←/→, the wheel and the Freq arrows go to the next multiple of the step above / below (`stepped(n)`): with 1 kHz, 1.333.600 → 1.334.000 / 1.333.000, where before the dial plus one step was rounded to the nearest multiple (1.333.600 + 1 kHz → 1.335.000). Tests: test_ui_layout (the blank row, the toolbar's colour side to side, the grid steps, [match] and its 150 kHz grid, [-] / [+], Display's place), test_icom (the SWR checks removed). Docs: README (keys, the Settings panel and its table order), docs/ICOM.md (SWR removed). |
| 2026-12-07 | **ICOM SWR dial; the big FT8 / FT4 map's hint and colour legend; two test races fixed.** ("also add that circular dial for the SWR at the top right", "and the value at the center bottom of the circular dial", "at the FT8 mini map add [m - full] and at the full [m - mini]", "ft8/ft4 full map, if the color mean something add the legend at the top left".) **SWR:** `Source::swr()` (NaN by default; Radio pass-through); `IcomSource` polls `15 12` every 0.25 s while TUNE runs and keeps the reading (`icom::meterToSwr`: 0 = 1.0, 48 = 1.5, 80 = 2.0, 120 = 3.0, then 1/40 per step); a 0 (no carrier) never replaces a reading, and a reading above 0 that comes just after the TUNE ended still counts. Ui: a Graphicx `Gauge` at the header's top right after the S-meter (12 columns, shown with an ATU and the big dial), 1 … 3, warn 1.5, bad 2.0, the value under the hub ("SWR 1.4", "SWR 3+", "SWR -" before a TUNE; Graphicx `Gauge::setNoValue`). **Map:** the title starts "FT8 map [m - full]" / "[m - mini]" (the key first, so a narrow panel's "…" never cuts it); the big map has a legend at its top left inside the frame (a Graphicx `StatusBar` over the map in an `overlay()`): "SNR dB", −24 / −15 / −5 / +5 / +10 in the markers' own Turbo colours (`ft8SnrColor`, shared with the markers), "dim = older slot". **Races:** `IcomSource::stop()` sets `stopping_` before putting the radio's REF back, so work() no longer raises it again from the restored level's empty sweeps (test_icom failed "the radio's own put back" in 3 of 6 runs; 0 of 16 after). Tests: test_icom (meterToSwr points; ATU SWR 1.5 read and kept; sim `swrReading`), test_ui_layout (the [m - …] hints, the legend in the big map only, the map-title match updated). Docs: README (FT8 m and legend, the SWR dial), docs/ICOM.md (SWR, `15 12`). |
| 2026-12-07 | **ICOM scope: the dashed waterfall fixed** ("icom, glitch on the tuiRadio waterfall" → the dashed stripes). Measured on the IC-7300MK2: its scope REF level was -9.5 dB, under which the radio draws everything as 0 (87 % of a sweep 0, mean level 1.2 of 160), so the spectrum was a flat line and weak signals flickered through as dashes; at +10 dB nothing was 0 (mean 30). `IcomSource` now reads the REF (`27 19 00`) and keeps it where the noise floor shows: +2.5 dB while over 25 % of a sweep is 0, -2.5 dB while the top clips (> 1 %) with little at 0, ±20 dB at most; the levels shown have it taken out (0.5 dB a level, measured: +10 dB raised the mean 21 levels), so signals stay put; the radio's own REF is put back on disconnect. Also found live: a radio just connected ignored the scope commands and kept sweeping as the last session left it (span 200 kHz, REF unread), so the span is sent again while the sweeps show another width and the REF asked again until it answers. The REF was set back to -9.5 dB after the measurements. Tests: test_icom +5 (the simulator models the REF: raised from -9.5 to the floor, a signal's level unchanged, put back at the end; a radio deaf for 1.5 s after connecting gets the width and REF again). Not yet watched in the app on the real radio (it was in use). |
| 2026-12-07 | **FT8 / FT4 map big (m); the frequency prompt starts with the dial.** ("o painel de map para ft8/ft4 quando ativo, se apertar o m toggle no painel total como o do dashboard, mas o map grande, mantendo o mini wav + waterfall"; "on click for enter the channel, please already add the current channel, so it can be edited".) While FT8 / FT4 shows, **m** puts the stations' map in place of the spectrum, the spectrum and waterfall a strip above it as the dashboard does (p), the decoded text kept below and its small map hidden; m again goes back; one full view at a time (m and p switch each other off); remembered (`ftx_map`). The action comes before *Next mode* in the key order, so m is the next mode whenever FT8 / FT4 is not showing; it is also in the Decoder menu. A click on the dial (or f / Enter) opens the prompt with the dial as shown (`1.840.000`, read back as Hz) to edit. Found on the way: Graphicx's `TextInput::setText` kept the old scroll, so a prompt reused after a long text showed empty (Graphicx 2026-12-07). Tests: test_ui_layout +4 (the prompt shows the dial; m: the map above, the mode unchanged; m again: back). The VARA AUTO check failed on this machine while three other programs held the CPU (it failed the same way with the prefill removed). |
| 2026-12-07 | **ICOM: Scope span** ("let me change the radio sample rate"). For a transceiver the Settings row *Sample rate* (its sound's fixed rate) becomes *Scope span*: 5 kHz … 1 MHz, the radio's centre-mode widths ±2.5 … ±500 kHz (`Source::scopeSpans / scopeSpan / setScopeSpan`, Radio pass-throughs; ICOM sends `27 15 00` + half span at once, and on every scope request). Kept in the store (`scope_span`) and applied when a transceiver becomes the receiver. Not tried on the real radio (another TUIRadio held its session); the scope itself was verified live before. Tests: test_icom +4 (8 widths, 100 kHz sent as ±50 kHz, the sweeps follow, an unknown width refused). |
| 2026-12-07 | **Bigger LCD dial, list and band-plan backgrounds, a Tools menu, the ICOM band scope.** ("make the LCD digits bigger and with distinct digits like in the image", "in the band place, the default background must be the same dim color of the theme and not black", "on the menu, put label log calibrate set-clock replay SaveIQ Settings theme in a single menu structure to clean up the menu line".) The dial is 5 rows high with separate segments (Graphicx `SegmentDisplay` 2026-12-07) when the window is at least 130 x 40 (digits 5 columns wide, 6 from 170), else 3 rows; the header grows with it, the modes, lights and S-meter centred beside it. The Bands / Memories / Log … list rows have the panel's colour, not black (Graphicx `ListBox`); the band plan strip has a dim theme tone where no band is (and with none in view), not the plot's black. The toolbar's occasional buttons moved into one **Tools ▾** menu (Settings, Setup, Theme · Label, Log, Calibrate, Set clock, Survey · Replay, Save IQ, Save picture, Snapshot); Scan, Record, Help and Quit stay buttons; keys unchanged. **ICOM band scope** ("ICOM device has a really low sample rate … it is like the waterfall is always zoomed", "the wave for icom is also WRONG, this wave form is always there"): the spectrum was the radio's sound, only as wide as its filter, so the filter's shape showed as the same bump on every band. Now the radio's own scope is turned on and asked for once it answers (CI-V `27 10 01`, `27 14 00 00` centred, `27 15 00` ±500 kHz, `27 11 01` data out). Its sweeps (`27 00`: one piece on the network, 11 on USB) are assembled by `IcomSource` (`Source::takeScope`, `ScopeFrame`) and shown as the spectrum and waterfall, 1 MHz around the dial (`Snapshot::spectrumCenterHz / spectrumSpanHz`; the zoom works inside it). Without sweeps for 2 s (no scope: NG) it falls back to the sound. Not yet verified on the real radio (another TUIRadio held its one network session); built to ICOM's CI-V reference. Tests: test_icom +5 (the simulator sends sweeps: the commands, a whole sweep of 475, the peak's frequency, the Radio's spectrum is the scope; the sound's spectrum checked on a radio without one); test_ui_layout follows the taller header and the Tools menu. |
| 2026-12-07 | **ICOM: IC-7300MK2 over the network, AUTO, TUNE; the dial as an LCD.** ("icom ic-7300mk2 192.168.1.42 … not connecting", "it is IC-7300MKII not the IC-7300", "add the AUTO for auto discovery", "a way to trigger tuner in a really visible way … add a button", "make the big number like a digital … old LCD".) **Cause:** the IC-7300MK2 has CI-V Transceive off as it comes, so it sent no CI-V until asked, while the client waited for CI-V data before "streaming" and the source asked nothing until then; and the profile's IC-7300 address (94) is not the MK2's (B6). **Fixes:** `IcomLan` asks the radio's frequency once a second (first 0.3 s after the CI-V stream opens) until any CI-V arrives; on a network link the CI-V address the radio reports wins unless the profile sets one; the model table has the IC-7300MK2 (B6; "MKII" read as "MK2"). **AUTO:** `model = AUTO` and `civ = AUTO` are written for an empty model / address (and read back); the Model choice's first entry is "AUTO (the radio says which)"; on USB an unknown radio is found by asking `00`, then each known model's address, and a model's usual address silent for 2 s is dropped for the same search; the address that answers names the radio. **TUNE:** `Source::hasTuner / startTuner / tunerState`; the ICOM source sends `1C 01 02` and polls `1C 01` until the radio says done (NG within 1 s: refused); a **⚡ TUNE ATU** button in the control bar for ICOM radios only, lit as **TUNING…** while the radio tunes; status lines on start / done / refused; docs say plainly this transmits a carrier (TUIRadio transmitted nothing before). **Header:** the frequency is a Graphicx `SegmentDisplay` (new, Graphicx 2026-12-07): dark segments on grey-green glass with ghost segments and points, four MHz digits always from 130 columns (wider digits from 160). Verified live: an AUTO profile connects to the IC-7300MK2 at 192.168.1.42 ("ICOM IC-7300MK2", 7.077 MHz, S9+10, sound); TUNE not pressed live (it transmits). Tests: test_icom +8 (a quiet IC-7300MK2 simulator under an IC-7300 profile; ATU start / done / refused; MK2 names; AUTO in the file); the LAN read-back check waits for the right reply (the client's own asks may be queued). |
| 2026-12-07 | **DVB-T2: less CPU (FEC and picture).** ("make it cheaper on CPU".) Measured on the live HackRF and two 12 s recordings at 570 MHz (gain 40: MER 24.4, every block decoded; gain 30: MER 23, near the cliff). **LDPC** (`Dvbt2Fec`): each edge's passes fused (the variables read and written in place, no gathered copy, no separate subtract / scatter); the messages not cleared per block (the first iteration does not read them); near threshold min-sum settles tens of checks short where BCH already fixes the rest, so BCH is tried whenever under 1/150 of the checks are unsatisfied, and a block whose unsatisfied checks fell by under 2 % in ten iterations (from iteration 16) gets one last try and stops. **BCH**: syndromes from the set bits, no allocations, a split test (Lambda divides x^(2^m) - x, by m squarings) that turns most words beyond t away in microseconds, and the error positions by Berlekamp's trace algorithm instead of the Chien search over every position (3 errors 0.22 → 0.04 ms, a failed word 0.52 → 0.04 ms). Demapping without a division per cell. **HEVC SAO**: the CTB interior's edge offset without per-sample checks or branches (vectorized). Results: the receiver 17 % less CPU on the good signal (22.9 → 19.0 s for 12 s, transport stream byte-identical), 17 % less on the marginal one (159.6 → 132.8 s; one more block decoded); LDPC + BCH per block 1.05 → 0.78 ms; the picture decoder 8 % faster (85 → 92 pictures/s of 1080p, every picture's MD5 unchanged). Tried and dropped: 16-bit fixed-point LDPC (1.4x per iteration, but 256QAM's LLRs need more range: 51 instead of 90 of 200 marginal blocks). Also found: at gain 30 on this antenna every block runs 30 iterations and 60 % fail (13x the CPU of a good signal) — the gain matters more than any code change. Tests: make test; BCH every rate / size / 0..t+3 errors exact. |
| 2026-12-06 | **DVB-T2: no more packet bursts on a strong signal; back at the next frame after a loss; an overload policy.** ("find out why the DVB-T2 receiver loses transport-stream packets in bursts on a strong signal"; "when it loses it, it never really recovers"; "it has to figure out a way to drop, and smart algorithm to know when to drop and start a new".) Found from 40 s of IQ recorded on the HackRF at 570 MHz (Digitenne 32K 1/8 PP2, 256QAM 3/5, MER 24 dB): no frame or timing was lost; every CC error came from LDPC/BCH failures in groups where the channel dipped, because each pilot carrier's channel was the last raw pilot, whose noise went into every cell interpolated from it (about 1.4 dB of the 2–3 dB margin). **Dvbt2Rx**: each pilot carrier's channel is now smoothed over time (`kPilotSmooth` 0.35, about five pilots) against a phase line over the carriers (common phase and the timing drift's slope, from the two halves of the continual pilots), so a clock not yet measured does not smear it; replayed, the recording went from 87 bad FEC blocks and 396 CC errors to 0 and 0, and with noise added 7317 → 124 bad of 7503; the simulated Digitenne multiplex's cliff moved from ~19.9 to ~19.1 dB. After "lost the frame timing" the search starts just after the frame's P1, not where the next was due (a dropped block made it come early, one more frame lost). `setFecIterations(n)`; `restart()` (samples skipped: search the next P1 with offset, clock and frame shape kept). The frame's cell layout is made once per shape. **LDPC** (`Dvbt2Fec`) gives up when its unsatisfied checks stop falling (iteration 6 or 12): a block of noise took 30 iterations, so a frame broken by lost samples cost fifteen good ones and fed the "decoder behind" spiral; it now takes 6. `bbScramble` from a table made once. **Dvbt2Tv overload policy** (`pace()`): each block's timestamp gives how long it waited in the radio's queue; at 0.25 / 0.5 / 0.8 / 1.2 s behind (or above 90 % of real time, after the first 3 s): pictures nothing refers to skipped, picture paused (restarted at the next random access point), FEC cut to 12 iterations, then blocks thrown away until under 0.2 s behind and the receiver restarted at the next P1; one stage down per 3 s caught up. Said in the log and the TV's rows ("Computer: busy (… s behind, … % of real time): …"). A converter clipping more than 1 sample in 10000 (and none beyond full scale) is said too ("Gain: too high … lower it (g)"). Checked live on the HackRF at 570 MHz: 75 s, 1.45 M packets, 0 CC errors, no timing loss, MER 24.4 dB (before: ~700 errors in 30 s); 90 s with 12 busy loops on 8 cores for 25 s: 0 samples dropped by the radio, the stages up to skipping, relocked each time, the picture back after, 0 CC errors once the load ended. Tests: test_dtv t2 (Digitenne at 19.5 dB: lost ~1 block in 5 with raw pilots, now none; LDPC on noise given up early at every rate of both sizes; recovery after 16384 samples lost mid-frame — one frame —, a frame and a half lost, 40 ms without signal; the TV 1.5 s behind: blocks thrown away, said, back 66 ms (two 8K frames) after, every stage undone after; a clipping converter said, a clean signal not); clean under ASan and UBSan. |
| 2026-12-06 | **TV: no automatic scan; only n scans.** ("dTV disable auto searching unless the scan is pressed, the default is scan disabled".) ISDB-T and DVB-T2 no longer start a scan of every channel by themselves after 8 s of silence on the start channel (that also moved the dial away from where the user put it); the status still says "No DVB-T2 / ISDB-T signal on TV n" after 4 s and the TV screen "n scans every channel; Left / Right change channel". A scan runs only from **n** or *Scan* (n again stops it); one that finds nothing says a UHF antenna is needed and stays where it ended. Removed from Ui: `kTvAutoScanSeconds`, `tvAutoScan`, `tvAutoScanDone`, `tvStartedAt`, `tvStartHz`, `tvEverLocked`. Tests: test_ui_layout (a silent ISDB-T channel says n scans, is still on its channel after 10 s, n starts the scan). Docs: docs/DVB-T2.md, docs/ISDB-T.md. |
| 2026-12-06 | **The DVB-T2 picture: TUIRadio's own HEVC (H.265) decoder.** ("I can hear the audio but I am not seeing video"; "HEVC picture decoder for DVB-T2 TV"; "The idea is not to have any external dependency away from my own repos".) **`dtv::hevc::Decoder`** (libtuiradio-dtv, `src/dtv/Hevc*`, written from ITU-T H.265, no libraries): Main and Main 10, 4:2:0, up to 8192x4352 (larger, deeper or other chroma formats refused with `lastRefusal()`); Annex B with PTS, VPS / SPS / PPS (scaling lists, VUI colour), slice headers (short- and long-term RPS with inter-RPS prediction, list modification, weighted prediction, entry points); CABAC slice data: SAO, coding / transform quadtrees, PCM, transquant bypass, transform skip, sign hiding, intra (35 modes, filtering, constrained intra), inter (merge, AMVP, TMVP, 8- / 4-tap interpolation, weighted bi-prediction); tiles, WPP, slices, dependent slice segments; deblocking and SAO with the slice / tile rules; POC, DPB with bumping (C.5.2), output in display order, cropping; concealment from the nearest picture, missing references made up, start at the first IRAP, RASL of a starting CRA skipped. `setThreads(n)`: a picture's tiles in parallel; `setSkipNonReference(true)`: the non-reference pictures of the top temporal sub-layer skipped (only those: lower-layer ones may be references for higher layers); `toRgb` (BT.709 / 601, limited / full range, scaled). **Dvbt2Tv** decodes the chosen service's HEVC (or H.264) on a worker thread (two tile threads on 8+ cores, one below), RGB at most 640 wide, shown at its PTS against the sound's clock (as IsdbtTv); more than 40 PES waiting turns skipping on (off below 8; TV row "Picture: the computer is behind"), 400 starts over at the next IRAP. `hasVideo()` true; `TvInfo::videoRefusal` gives the reason a format is not shown. Headless: the status line counts TV pictures shown (`picture 640x360 #n, k shown`) and the last one is saved as a PNG. Checked: bit-exact with FFmpeg on seven x265 clips and on 305 pictures of a Digitenne recording (NPO 1, 1080p50, tiles), on 1 and 4 threads; live on the HackRF at 570 MHz NPO 1 shown with its sound; a 30 s live recording: 1170 of 1405 pictures identical to FFmpeg, every difference from a picture the reception broke until the next random access point (the receiver loses packets in bursts at 23 dB MER, as before this change). About 85 pictures/s of 1080p on one M2 core. FFmpeg and x265 were used offline only, to make the clips and their MD5s: not linked, not needed to build or test. Tests: test_dtv hevc (7 clips × 1 / 2 threads by per-picture MD5, skipping, joining mid-stream, 60 damaged copies, noise, RGB), test_dtv t2 (the end-to-end multiplex now carries an HEVC clip: pictures shown at their PTS, 176x144, "HEVC 176x144"), test_security_decoders (garbage slices with tiles / WPP / wild entry points on 1 and 4 threads, refused sizes / bit depths / tile layouts, 300 mutated clips); clean under ASan, UBSan and TSan. Docs: docs/DVB-T2.md (The picture), src/dtv/README.md, README. |
| 2026-12-06 | **ICOM radios from the Device menu; the profiles file as an API; the TV picture always in sight; the channel follows the dial.** ("On the TUI devices I need an ICOM network panel where I can add, edit, click to connect and delete, and it will write that ini"; "make the INI an API"; "auto-select the channel if I change manually"; "when the big panel is not open, show the video in a panel like the FT8 small map"; "I can hear the audio but I am not seeing video".) **`icom::ProfileStore`** (libtuiradio-icom): `list`, `get`, `add`, `update` (rename too), `remove`; each call reads `icom.ini` as it is on disk and each change writes it at once (atomic, 0600, folder made 0700), so two TUIRadios or a hand edit never undo each other; `add` / `update` refuse an unusable profile (`problem()`) or a taken name. Settings > ICOM radios now saves and deletes through it. **Device ▾ > ICOM radios...**: the saved radios (address or serial port, model; the one in use ticked "connected"), picked → Connect / Edit / Delete / Back (no password shown); Edit and **New radio...** open the fields in Settings > ICOM radios, focused (narrow windows: the Settings panel in the spectrum's place); Delete asks first, then back to the list. **TV**: the small TV panel beside the services in the radio's view (p), with the picture or why there is none; the picture's place on the TV screen says why it is empty ("Picture: HEVC. TUIRadio cannot show HEVC pictures yet: sound only.", encrypted, sound-only service, searching); the DVB-T2 receiver reports Locked between frames too (it went through its Signalling state at every frame's P2, so the screen often said "reading its signalling" while decoding: live on a HackRF at 570 MHz now locked 30 s of 30, NPO 1, MER 23.7 dB); tuned by hand anywhere inside a channel, the TV title, the small panel and the channels list (▸, selected, scrolled to) name the channel; `dvbtChannelNear` / `isdbtChannelNear` return the nearest channel within the distance. Tests: test_icom (the store: add, folder made, 0600, a taken name and an unusable profile refused, a second store's change kept, rename, remove: 86 checks), test_ui_layout (the Device menu's ICOM radios: list, Edit, Delete asked, back to the empty list, New radio; the small TV panel with the picture; channel 35 by hand in the title and list; the empty picture's reason: 188 checks). Docs: README, docs/ICOM.md, docs/DVB-T2.md, src/icom/README.md. |
| 2026-12-06 | **Every decoder at any sample rate: 20 MS/s (a HackRF) as well as 2.048 (a stick).** ("If the user changes the sampling to 20 MS/s the TUI must be resilient, the decoder must work … apply that logic to ALL decoders".) Found and fixed: (1) **PSK** never chose a speed at 20 MS/s: `PskAutoDecoder`'s scores faded by 0.995 *per call*, and at 20 MS/s a block of the stick's is 0.8 ms (~39 samples of sound, ~1200 calls a second); now 0.995 per 8 ms of sound (what it was tuned on), so the choice is the same for pieces of 384, 39 or 1 samples. (2) **Radio**: audio decoders get their sound gathered to pieces of 10 ms or more (stamped with the first sample's time), whatever the rate. (3) **Receiver**: above 4 MS/s a stage 0 (short FIR, decimation to ~2 MS/s, stop band from where aliases would reach stage 1's pass band) before stage 1; stage 1 then works from ~2 MS/s as for a stick (at 20 MS/s stage 1 had 1350 taps for WFM and 4095, capped, so ~64 dB, for the narrow modes); the DSP thread's FIR time a third, WFM at 20 MS/s 83 % → 58 % of real time on this machine. (4) **Queues**: the demo / file source keeps ~0.5 s of blocks and the network source ~1 s whatever the rate (64 blocks of 16384 were 52 ms at 20 MS/s: any hiccup dropped samples; 160 × 32 KB were 0.13 s). (5) **Demo band**: `DemoSource::setWorkers` (one helper per ~5 MS/s, cores − 2 at most; the samples identical with any number), the envelope stations rotated 8 samples at a time from step powers (no table lookups) and made in 2048-sample pieces: 20 MS/s from ~10 to ~17–19.6 MS/s with three other programs using whole cores; the demo DAB multiplex resampled to the demo's rate (it was there only at 2.048 MS/s), its rotation a recurrence. Checked: new **test_rates** (the whole Radio on the demo band, made as fast as the Radio takes it: CW, RTTY 45 and 50, PSK31, PSK63, NAVTEX, DSC, AX.25, ACARS, VDL2, AIS, ADS-B, Hell, SpeedX, DRM, DAB, ISDB-T, each at 2.048 and 20 MS/s: 34 checks), test_decoders_psk (the speed choice in pieces of 384 / 39 / 1), test_decoders_lora (SF9 at 20 MS/s), test_decoders_dstar (20 MS/s, +6 MHz), test_dtv (DVB-T2 at 20 MS/s, the channel 5 MHz off the centre: locked, MER 39.6 dB, NPO 1's sound); live at 20 MS/s on the demo: WFM stereo with RDS (0 drops), FT8 decodes, DRM locked (100 % audio frames), DAB ensemble and stations. The slot modes (FT8, FT4, WSPR) and time signals follow the computer's clock, so they are checked live, not in test_rates. `--help` lists isdbt and dvbt2. `makeDemoSource(rate, centre, realTime)` (false: not paced, for tests). |
| 2026-12-06 | **The TV made simple; the spectrum and waterfall always in view; `p` for the full views.** ("The TUI exists to make it simple for them".) DVB-T2 / ISDB-T: starting the decoder off a channel goes to the channel last locked (saved per standard, `tv_channel_dvbt2` / `tv_channel_isdbt`); "Searching for DVB-T2 on TV 33 (570.000 MHz)", after 4 s with nothing "No DVB-T2 signal on …"; never locked after 8 s on the start channel at a usable rate: the scan starts by itself ("Nothing on this channel: looking on every TV channel for you"), and if nothing is found it goes back, with the UHF-antenna hint (470–790 / 470–806 MHz); the TV screen while searching says what it does and asks for a UHF antenna. DVB-T2 on a receiver that can't do ~9 MS/s: if a HackRF is plugged in, a dialog offers to switch to it ("Use the HackRF" / "Not now"); otherwise a message says it needs about 9 million samples a second, such as a HackRF One; the decoder status "DVB-T2 needs a receiver of about 9 MS/s, such as a HackRF (Device menu)" and the reason as a TV signal row. Full views (the flight map, the FT8 dashboard, the TV screen) keep a strip of the spectrum (4 rows) and waterfall above them (9 rows); the full-view key is now **`p`** (was `P`), again for the radio view. `Options::findDevices` (false in tests: no USB probing). Tests: test_ui_layout (the HackRF offer / message, the saved channel, "No ISDB-T signal on TV 20" then the automatic scan, `p` in every full view, the strip above the flight map and the TV screen). Docs: README (keys), docs/DVB-T2.md, docs/ISDB-T.md. |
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
| D50 | **The conversion from the receiver to the decoder is one shared, cheap and resilient stage.** `dsp::ChannelFeed`, once per decoder: (1) the receiver's DC removed and its I/Q imbalance corrected blind (Gram–Schmidt on smoothed second moments: a few multiplies a sample, identity on a balanced receiver); (2) the channel mixed to 0 Hz by a rotating phasor renormalised every block (no sine per sample); (3) half-band ÷2 stages while the rate stays at least 2 × the need (half their taps are zero); (4) one polyphase windowed-sinc resampler for the last fractional step, skipped when the rate is already exact; (5) the decoder's measured clock error (ppm), when it has one, trims the resampler's ratio, so a cheap stick's crystal is corrected once for everything after; (6) peak, level and clipping per block for the status bar and the gain hint; (7) the output cut into the decoder's fixed blocks. Buffers are grown once and kept. *Rejected:* keeping a converter in each decoder (11 copies with 11 sets of limits and bugs; DVB-T2's refused the MSi's 9.14 MS/s when the board landed a few hertz under); `dsp::Resampler` alone from the receiver's rate (one long filter at the full input rate: several times the CPU of half-bands first); a CIC front end (droop to correct, poor alias rejection for wide OFDM channels). | Gustavo (2026-12-09): "resilient and powerful … low-CPU". |
| D51 | **MTX is linked, not ported, as SpeedX is (D47).** MTX is Gustavo's own modem: its modem, streaming receiver and link framing come from its repository as the submodule `external/MTX`, built as `libmtx` (only `src/mtx`, not its PC layer, tools or tests). TUIRadio adds the listener: resampling, the frame lines, and reading the payload as MTX's link layer and on-air test write it. Audio only (MTX has no IQ profile); its receiver runs on the caller's thread, being much lighter than SpeedX's floor search. *Rejected:* a thread and queue as SpeedX has (not needed at E82's cost); reading MTX's frames with a copy of its code (it would drift). | Gustavo (2026-12-09): "rename unlimited to MTX and add the decoder to our TUIRadio from the submodule". |
| D52 | **The FC0013 is ported, not linked** (Gustavo, 2026-12-09: "we must have no dependency other than from my github … port it entirely, same as the MSi"). librtlsdr's source is read and translated into a `detail::Tuner`, keeping its tables, bit operations and integer arithmetic exactly, with its authors and licence named in the file; nothing of librtlsdr is built or linked. The parts librtlsdr leaves out are left out too (no bandwidth setting: `fc0013_set_bw` does nothing; the filter fixed at the 6 MHz librtlsdr asks for); additions are marked as additions. *Rejected:* linking librtlsdr (a dependency, and two USB stacks); writing the driver from memory (register values that cannot be checked). **Automatic gain is a value, not a sign.** With real negative gains (the FC0013) "below 0 = automatic" no longer holds: `kAutoGain` (−1000, far below any gain; `isAutoGain(x)`: x ≤ −500 or NaN) is automatic everywhere, real gains run from −50 dB (`kMinGainDb`) up. *Rejected:* showing the FC0013's steps shifted so the lowest reads 0 dB (the dB shown would not be the chip's); leaving the negative steps unreachable (manual would start at +5.8 dB, which clips a strong antenna). One case reads differently: a manual E4000 gain of exactly −1.0 dB saved by this version reads back as automatic (the old files' −1). | Gustavo (2026-12-09). |
| D53 | **The server, not the device, sets the lowest network rate.** A network receiver offers 0.5 MS/s up to the top rate its server's device reports (beacon `rate_max`); a rate the device cannot run is made on the server: the device at the smallest whole multiple N of the rate it can run (at most 64), the IQ low-passed and kept one sample in N before it is sent (§6j). Why: the same list works on every device, and a low rate also cuts the network load (P48: a slow link drops less at 0.5 MS/s than at 2). The beacon carries the range, so a new device type needs no guess on the client. *Rejected:* offering only the rates the device runs (a HackRF's list would start at 2 MS/s: what Gustavo did not want); a fractional resampler on the server (any rate, but costlier and not needed: the ladder's rates all have a whole multiple on every device); guessing the device from its top frequency (the old way, kept only for servers older than this). | Gustavo, 2026-12-10 |
| D54 | **Every digital TV decoder shares one big panel, and the big panel names the channel in big letters.** ISDB-T, DVB-T2 and DATV draw into the same panel (`p`); on entering it, and whenever the service shown changes (Space, the Services list, a retune, the decoder's own choice), a badge in the picture's top-left corner shows the channel number and the service's name in big letters for `kTvBadgeSeconds` (5 s). The number is the logical channel number the multiplex broadcasts (DVB NIT), else the service's position 1…N in the multiplex. **Space** in the big panel steps to the next service with a picture (all services when none has one), wrapping; outside the big panel Space stays Mute. *Rejected:* a badge always on (covers the picture); the RF channel number (it does not tell the services of one multiplex apart); the raw service_id (4170 means nothing to a viewer); Space as next service everywhere (Mute is Space's job in the radio's view and must stay reachable). | Gustavo, 2026-12-11; number rule chosen: "LCN, else position". |
| D55 | **DATV is one decoder that tells DVB-S from DVB-S2 by itself.** The receiver looks for DVB-S2's frame header (SOF and PLS, correlated differentially so a carrier offset does not hide it); when none is found, DVB-S by the Viterbi and sync-byte search over the code rates, phase ambiguities and spectral inversion. **The symbol rate is found, or forced**: Auto (the default) measures the occupied bandwidth, snaps it to the ham ladder (25k, 33k, 66k, 125k, 250k, 333k, 500k, 1M, 1.5M, 2M symbols/s) and confirms it by lock, trying the neighbours when it does not lock; a forced rate skips the search. The error correction is the library's (`Fec.h`: DVB-S is DVB-T's chain; `Dvbt2Fec.h`: DVB-S2's LDPC / BCH), the missing DVB-S2 parity tables taken, numbers only, from GNU Radio gr-dtv (GPL-3.0-or-later) as DVB-T2's were (Gustavo approved the download). The transport stream, sound and picture are DVB-T2's player, shared. *Rejected:* two decoders (the user would have to know the mode before tuning); manual rate only (most ham receivers do it, but newcomers do not know the rate of what they see on the waterfall); a library (leansdr, GPL-3: a dependency). | Gustavo, 2026-12-11: "One, auto-detect", "Auto + ham ladder". |
| D56 | **The frequency converter's offset is signed: positive an HF upconverter, negative an LNB (a downconverter).** A positive offset (Ham It Up 125 MHz) is added below 65 MHz, as before. A negative offset −LO (a QO-100 LNB at 9750 MHz) is applied to every dial frequency above LO: the dial shows 10 491.5 MHz while the receiver tunes 741.5 MHz; the dial's range becomes the receiver's range shifted up by LO. Saved under the same key (`upconverter`), now signed; `--lnb FREQ` sets −FREQ. *Rejected:* a second, separate LNB setting (two offsets that could both be on); applying the LNB below LO (the image of a high-side mix: inverted spectrum, not what a Ku LNB gives). | Gustavo, 2026-12-11: "Yes, generalise offset". |
| D57 | **H.264 Main and High, progressive, in TUIRadio's own decoder.** Asked by Gustavo ("now add H.264 Main/High CABAC") after DATV (D55): many DATV encoders send High profile with CABAC (P49), which the Baseline decoder refused. Added to `dtv::h264::Decoder`: CABAC (the arithmetic engine shared with HEVC, the H.264 syntax and its 1024 contexts), B slices (spatial and temporal direct, bi-prediction, implicit and explicit weights), the 8x8 transform and Intra 8x8 with its reference filter, scaling matrices (SPS and PPS, fall-backs A and B), `transform_size_8x8_flag`; 4:2:0, 8 bits, frames only. Output order now follows POC with B pictures (`max_num_reorder_frames` / DPB size). Refused with a reason, as before: interlace (field pictures, MBAFF), 4:2:2 / 4:4:4, more than 8 bits, SP / SI, FMO / ASO. *Context tables:* generated by `tools/h264-cabac-tables.py` from FFmpeg's `libavcodec/h264_cabac.c` (LGPL-2.1, downloaded with Gustavo's yes; numbers only, the values of ITU-T H.264 Tables 9-12 … 9-33). *Proof:* x264 clips (CABAC, B pyramids, 8x8, weighted prediction, custom matrices, several slices) decode bit-exactly to ffmpeg's `framemd5`; damaged copies decode without a crash, under ASan + UBSan. *Rejected:* interlace in the same round (Gustavo: "Progressive Main+High"; DATV encoders send progressive; it is as much work again); a second H.264 decoder for High beside the Baseline one (one decoder, one set of tests, CAVLC and CABAC share everything after the residuals); FFmpeg as a library (the project takes no dependencies); typing the tables from memory. |
| D58 | **A tone waterfall for FT8, FT4, JS8 and MTX, with edges the mouse drags, and coloured decodes.** Asked by Gustavo, with a WSJT-X wide graph as the picture: "a special waterfall to show the tones … also the color highlight for FT8/4". His choices: the colours follow the current waterfall theme; above the decoder panel ("it would short a bit the big waterfall, but that's okay"); resizable from both sides; in the big panel (FTx map, FTx dashboard, JS8) the tone waterfall goes to the bottom only and the band waterfall stays a small strip at the top, both resizable; highlights CQ / to my call / 73 on FT8, FT4 and JS8, the caller written on the tone waterfall at its tone, a line at every slot. Gustavo then placed it: right under the band waterfall, the audio panel fixed under it, the decoder panel's bar moving both together. *Rejected:* replacing the audio spectrum with it (Gustavo: above the decoder panel); taking rows from the UI's frame (rows would depend on the frame rate: they are made where the audio is, at a fixed hop); markup tags for the colours (text from the air could carry tags: the colour is a field, the text stays as it is). **Revised 2026-12-12** (Gustavo, after seeing it: "make the tone waterfall standard, and we can expand it using the mouse. also make the decode standard panel to the original size. when we resize the decoder panel vertically, we resize both tone and waterfall + wave alike"; "add a button to toggle any waterfall highly visible and accessible in the top options"): the decoder panel opens at its usual third of the radio area (as every other decoder's); the tone waterfall opens at a standard 30 % of the band view and itself and bar 1 widens it; bar 2 moves the audio panel and the band view and the tone waterfall share what is left in the same proportion; a toolbar button **Tones** (key `y`, lit while the tone waterfall is on screen) shows or hides it, and beside it **Waterfall** (key `Y`, lit while shown) the band waterfall, the spectrum taking its rows (Gustavo: "Add band waterfall too"). *Rejected:* the earlier rows model (bar 2 traded rows with the tone waterfall only, the band view fixed: Gustavo wants both to follow); one button for both waterfalls (each is wanted alone: the tone waterfall without the band's, or the reverse); hiding the band spectrum with its waterfall (it is the radio's main view and the tuning target). **Revised again 2026-12-12** (Gustavo: "make tones always available, and by default on"): the tone waterfall with any decoder or none, the Tones button always enabled; with no decoder there is no decoder panel and so no bar 2. *Rejected:* keeping it to the four tone modes (Gustavo wants the sound's picture everywhere: SSB, CW, RTTY and the rest have tones too). **Revised a third time 2026-12-12** (Gustavo, from his live screen): the tone waterfall keeps its rows (16 % at first) and bar 2 moves only the band view, down to its least; the decoder panel has a bar with Tones off too, one size with bar 2. *Rejected:* bar 2 sharing its rows with the tone waterfall in proportion (the morning's rule: Gustavo wants the tone waterfall to stay put); a separate size for the Tones-off bar (the panel would jump when Tones is switched). |
| D59 | **A short rate is warned about, not corrected** (Gustavo, 2026-12-12: "fix P47: warn when the stick delivers less than asked"). The measure is the DSP's own count of samples per second, compared with the rate in use; a stick that delivers less is told to the operator, who chooses a lower rate. *Rejected:* lowering the rate by itself (D49: the rate is never lowered behind the operator's back); a table of known stick limits (unknowable per stick: the same chip delivers 3.2 MS/s on another board); judging on one window (the first after a start is always short). | Gustavo (2026-12-12). |
| D60 | **Release binaries come from one recipe, `make delivery`, run on Gustavo's machine or by CI when a `v*` tag is pushed.** Targets: `macos-universal` (arm64 + x86_64 slices built by Apple clang with `-arch`, `-mmacosx-version-min=11.0`, joined by `lipo`), `linux-x86_64` and `linux-arm64` (GCC, `-static`, glibc, D6). Flags: `-O3 -DNDEBUG`, no `-g`, then `strip`; each binary is checked before it counts (Linux: `file` says statically linked; macOS: `otool -L` shows only `/usr/lib/` and `/System/`), and `delivery/SHA256SUMS` lists them. Each target builds in its own folder (`delivery/build/<target>`), so a delivery never touches the everyday `build/` and `bin/`. The text generators (`bin/embed`, `bin/js8-jscgen`) are built with `HOSTCXX` because they run during the build, also when `CXX` is a cross compiler. `env.sh` installs what `make delivery` needs: on macOS the Xcode command-line tools check and the GCC 15.2 cross toolchains `x86_64-unknown-linux-gnu` and `aarch64-unknown-linux-gnu` that messense/homebrew-macos-cross-toolchains publishes, downloaded from its GitHub release v15.2.0, checked against the SHA-256 values its Homebrew formulas pin, unpacked into `toolchains/` (gitignored); on Debian/Ubuntu (apt) `build-essential`, `file`, `git` and the other architecture's `g++-<arch>-linux-gnu`. CI (`.github/workflows/release.yml`) runs only on a pushed `v*` tag: each target on its own native runner (`ubuntu-24.04`, `ubuntu-24.04-arm`, `macos-15`) runs `./env.sh` and `make delivery DELIVERY_TARGETS=<its target>`, prints `--version`, uploads the binary; a last job creates the tag's release with `gh` and attaches the three binaries and `SHA256SUMS`. Actions are pinned by commit, the token is read-only except `contents: write` in the release job, and the checkout keeps no credentials. *Rejected:* zig with musl (one package, and it would close P2, but D10 records it declined and Gustavo chose the GCC cross toolchains on 2026-12-12); Docker on the Mac (not installed, a daemon for a compiler); the same toolchains through Homebrew (`brew install messense/macos-cross-toolchains/…`: refused while Xcode.app is older than macOS, as on Gustavo's Mac on 2026-12-12, and it pulls in guile and python for gdb; the formula only unpacks the same tarball); QEMU emulation in CI (slow; GitHub has native arm64 runners); Alpine containers in CI (GitHub's JavaScript actions do not run in Alpine on arm64); CI on every push or pull request (Gustavo: "only … once a tag is created"); a third-party release action (one more supplier with write access; `gh` is already on the runners); a universal binary in one compile with `-arch arm64 -arch x86_64` (clang accepts it, `-MMD` included, and the compile time is about the same; two builds and `lipo` keep `macos-arm64` and `macos-x86_64` as targets of their own, each stripped and checked like the Linux ones); macOS x86_64 on the Intel runner (the arm64 runner's clang builds the same slice; one runner fewer). | Gustavo (2026-12-12): "a ci to create native static binary for linux x86 and arm, mac", "with make delivery where those files will not have debug and also the -o3", "the ci would only trigger that remotelly once a tag is created", "mac and linux locally". |
| D61 | **An emergency panel behind one red button, receive side of NBEMS.** Asked by Gustavo: "look to Flrig EMCOMM, understand how its receiver works and adds the emergency mode … if the button on a visually easy accessible top way, it starts a emergency panel, with all the things needed … make it easier for desperate moments"; design shown and approved (2026-12-12: "Yes, build it"). The toolbar's first item, always red (Graphicx `Toolbar::alert`), key `E`; the panel takes the body's place: big UTC clock, locator and region, REC light, the region's emergency/calling channels on `1`…`9`, the decoded text in big letters, a UTC log written as it happens, flmsg wrapped forms found and checked (CRC-16), an ICS-213 to copy a message by hand; recording starts by itself; leaving changes nothing (§6p). *Rejected:* a dialog (too small, and it stops tuning); a page of the main area only (the side lists are clutter under stress); the button last on the toolbar (it wraps out of sight in a narrow window) or in the header (a second kind of click target); the accent colour (lit buttons use it already: the red must mean emergency); restoring the frequency on leaving (a surprise in the middle of traffic); stopping the recording on leaving (lost sound); AUTO on every tune (most channels are voice, and AUTO may switch the mode away); channels from the band plans (no emergency tag, uneven coverage); MT63 and Olivia in this round (each is a modem port: P51). | Gustavo, 2026-12-12 |
| D62 | **GNSS is one decoder kind with its own library**, `libtuiradio-gnss` (`src/gnss/`, no app dependency, D11): GPS L1 C/A (+ QZSS ranging, SBAS shown), its own acquisition, tracking, navigation data, orbits and PVT (§6q). It takes the main area like ADS-B (D46). Asked by Gustavo: "a complete GNSS positioning, with visual accuracy for the satellites and all graphical and visual elements to make it really rich and useful"; design shown and confirmed (2026-12-15: "Yes, build it"). *Rejected:* porting GNSS-SDR or RTKLIB (D5: no third-party code; GNSS-SDR needs GNU Radio); a separate program (Gustavo wants it inside TUIRadio). | 2026-12-15 |
| D63 | **GNSS leaves the antenna power (bias-tee) off unless asked** (revised 2026-12-15 by Gustavo after the first real-hardware run: "make the antenna power off as default"). Starting GNSS does not touch it; the header shows it (a Toggle: click to switch; a receiver without one says so) and, when it is off, says *antenna power off: an active GPS antenna needs it*; `--bias-tee` turns it on from the start. When GNSS stops, the state from before GNSS is put back (a power switched on in the GNSS screen does not outlive it). The dial goes to 1575.42 MHz. *Why:* 3.3–5 V DC up the coax is only safe on an antenna built for it; the antenna on the receiver is often not a GPS puck (Gustavo's first run: a VHF/UHF antenna with its own amplifier), and one that is a DC short (a loop, a folded dipole, a whip with a coil to ground) would take it straight. *Rejected:* switching it on at the start (the first design: a GPS puck hears nothing without it, but the risk to other antennas is not worth a click saved; the header tells what to do); keeping it on after GNSS (DC into an HF antenna). | 2026-12-15 |
| D64 | **The Doppler search follows what is known of the receiver's clock**: ±10 kHz by default; ±80 kHz for the first satellite on a receiver whose drift is unknown; then the drift (learned from the first satellite, saved per device) narrows every search to ±1.5 kHz around the predicted Doppler. *Rejected:* always ±80 kHz (8× slower search); asking the operator for the ppm (`--ppm` is honoured but not needed). | 2026-12-15 |
| D65 | **Tracking runs on the decoder thread, acquisition on a worker of its own**, woken by a condition variable; a gap in the decoder's input (dropped blocks, counted) is bridged by advancing code and carrier at their rates, not by losing every satellite. *Rejected:* tracking on the DSP thread (12 channels × 3 correlators at 2 MS/s would stall the sound); acquisition inline (a cold 32-satellite search takes about half a second and would starve the loops). | 2026-12-15 |
| D66 | **A fix is checked before it is shown, and shared only when asked**: converged, PDOP ≤ 20, height −500 m … 20 km; NMEA on localhost by default; the locator and map centre move only on *Use as my position* or `--gnss-set-locator`. *Rejected:* feeding the fix automatically (a spoofed or broken fix would silently move the station, D31). | 2026-12-15 |
| D67 | **The proof is a synthetic sky in the tests**: `gnss::SkySimulator` makes L1 C/A IQ for a known receiver position from real-shaped Keplerian ephemerides, with the right delay, Doppler, full LNAV subframes with parity and white noise at a chosen C/N0; the receiver must find the position within the tolerance stated in E92. *Rejected:* recorded sky IQ in the repository (megabytes, one place and time, not a known truth). | 2026-12-15 |
| D68 | **Narrowband interference is cut before the receiver** (R6q.12): a weighted overlap-add FFT excision (2048-sample sqrt-Hann frames, bins 10 dB over the median zeroed), the 1 ms delay it adds taken out of the receiver's time. Found on the demo: its stations near L1 gave 12 false channels, and one carrier at the noise's level does the same to every C/A receiver (the code's 1 kHz lines). *Rejected:* no defence (real sticks have spurs too); IIR notches (an estimated frequency 50 Hz off leaves a strong carrier only ~16 dB down); non-overlapped block FFT (rectangular leakage of a +30 dB carrier still gave 12 false channels, measured). | 2026-12-15 |
| D69 | **Weak signals: listen longer, not differently** (asked by Gustavo after E97/E98: "figure out a way to enhance the decoder to work with the conditions I have now"; all phases asked: "Build all phases"). Measure first (`gnss-probe`), then: a DC blocker and the HackRF's gain stages (R6q.14–15), long searches done right (R6q.16), 10 ms coherent Deep search with two bit sets (R6q.17), slower loops past bit sync (R6q.18), a coarse-time fix with orbits from a RINEX file (R6q.19). Tracking a weak signal locks to its frequency, not its
phase (R6q.18): the planned slower PLL (10 Hz on 10 ms sums) was dropped before it was built, because a phase
lock needs ≈ 25 dB-Hz however slow the loop, and the receiver needs only the code and the frequency. *Rejected:*
20 ms coherent (the HackRF's crystal drifts out of a sub-bin); a full bit-edge search per 20 ms (×20 the cost for ≈ 1 dB); downloading orbits (TLS is a dependency); vector tracking (a different receiver, and it needs a fix first). | 2026-12-15 |
| D70 | **Every GNSS option is in Settings > Decoder: gnss, and antenna power asks first there** (asked by Gustavo: "those options for command line must be also available at the Decoder: GNSS options, and everything I could use for it", "including the Bias-tee and a disclaimer about it putting power in the antenna"). The fields reuse the decoder-controls table (D39: saved as `dec_*`, Auto never applied); the four that act outside the decoder (NMEA output, RINEX orbits, Fix as locator, Antenna power) are applied by the interface (R6q.20). Antenna power is a check with a warning always shown and a confirmation before it turns on, never saved (D63). *Rejected:* a separate GNSS dialog (a second place to look; Settings already holds every decoder's options); saving the antenna power (D63: DC into whatever antenna is on next); restarting GNSS for every change (only the orbit file needs a new receiver, and that restart is hot). | 2026-12-15 |
| D71 | **Every switch that turns the antenna power on asks first** (asked by Gustavo, 2026-12-15: "Yes, all ask", for the GNSS header's Bias-tee toggle and the Source section's *Bias T*, after D70 made the Settings field ask). One function, `askBiasTee`, behind the three: switching on shows the warning (R6q.20) and *Power on* / *Keep off*; the switch stays off until *Power on*; switching off is at once. Asked while GNSS runs, the warning adds *Put back as it was when GNSS stops* and *Power on* after GNSS stopped is refused (D63); asked outside GNSS it is the plain warning. `--bias-tee` stays without a question (typed on purpose, on the command line). *Rejected:* asking only in Settings (the header toggle sits one click from the satellites and is the one a newcomer reaches first); a question that remembers *Power on* for the run (a different antenna can be connected between two clicks). *The server* (revised 2026-12-18, asked by Gustavo: "Block it by default", "block rtl_tcp bias-tee by default"): an `rtl_tcp` client of the program's server (`--server`, or *Device > Share this receiver*) **cannot turn the antenna power on** (command 0x0e with a value other than 0 is ignored, `IqServer`, R25.4) unless the server was started with `--server-bias-tee`; a client's *off* (0x0e 0) is always honoured. *Why:* there is no one at the server to ask, rtl_tcp has no password, and SDR++, GQRX and SDR# send the bias-T state on connect, so any client on the network could put DC on whatever antenna the server has; *off* can only remove the DC. *Rejected:* refusing *off* too (it never harms an antenna; a client that powered an amplifier on an opted-in server must be able to turn it off); no opt-in at all (a remote site with an active antenna, fed through the coax, needs its client to power it: the owner types the flag knowing the antenna); a per-client question in the interface (a headless `--server` has no interface, and a question on someone else's click is the same risk); saving the opt-in in the shared settings (D63: never saved, typed per run). | 2026-12-15 |
| D72 | **The minimal view is the DVB-T2 strip, in every mode** (Gustavo, 2026-12-17, with a screenshot of it: "if it gets minimal that is what it must be"). The strip is the spectrum's 4 rows (band plan, trace, axis) over the band waterfall, and the sound's spectrum in its right quarter: `[ band 3/4 | sound 1/4 ]`. It is the same over every big view (TV, ADS-B, GNSS, a big picture, the emergency panel, and now the FT8 / FT4 dashboard and map and JS8 with Tones on), and the band view at its least takes that form: the spectrum never under 4 rows, the band view never under 9 (the strip's), the sound on its right whenever the audio panel is not under it. The sound's spectrum is one widget: where a strip carries it, the audio panel under it hides (levels and scope with it). `v` hides the sound everywhere. *Replaces* D61 revised's "only where no tone waterfall shows the sound". *Rejected:* the band view taking the strip form, and hiding the audio panel, whenever it is at its least (the rows the audio panel gives back make the band view more than its least, so the two would flip every frame); a second sound spectrum in the strip (the same picture twice on one screen). | 2026-12-17 |
| D73 | **A HackRF on firmware older than 2026.01.3 is warned about** (asked by Gustavo, 2026-12-18: "Yes, add the warning", after E100). On firmware 2024.02.1 his HackRF One sometimes landed **2.857 MHz off** after a retune or a rate change: the picture rotated by -2.857 MHz (wrapped round the span) and DVB-T2 lost lock, more often as the board warmed (1 in 800 tunes cold, up to 118 in 800 warm); the firmware wrote the same registers on good and bad tunes, and no lock bit the computer can read showed it. Firmware **v2026.01.3** ("Fix mixer frequency lock failures") cured it: 0 in 4000 tunes, cold to warm. The driver reads the firmware version at open (`HackRf::firmwareVersion`); `HackRf::firmwareAdvice(version)` gives a warning for a version `YYYY.MM.N` older than 2026.01.3 and nothing for anything else (`git-…`, `local-…`: a build from source, newer or not, cannot be told). `Source::advice()` carries it as "headline: details". The interface shows the **headline in the status bar**, after the receiver's name in the warning colour, for as long as that receiver is in use, and **the whole text as a notice** (20 s) once per receiver: at start, after a switch by any path (Device menu, a decoder's offer, the server) and after a reconnect; it watches the receiver in use each frame, so no path can miss it. `--headless` and `--server` print it as a `warning:` line. *Why the status bar too:* Graphicx keeps one notice, and the next one replaces it at once (at start the decoder's own notices come within a second). *Rejected:* checking a lock bit after each tune and tuning again (none of the RFFC5071 readback or the cached MAX2837 registers differs on a bad tune, E100); always sending a tune twice (back to back it did not help, 27 bad in 800; a re-send after ~30 ms fixed about 80 %, not all); refusing old firmware (the board works, the fault is intermittent and the user may not be able to flash it now); detecting the rotated spectrum (works only on a strong known signal). | 2026-12-18 |
| D74 | **The tone waterfall has a live constellation at its right end, by default** (asked by Gustavo, 2026-12-18: "on the tone waterfall, please add a live constellation at the far right of that as the default for that panel"; he chose *the tone* over the RF channel and the decoder's symbols). The constellation is the **sound mixed down at one tone**: the decoder's tone when a decoder reports one (`DecoderStatus::toneHz`: PSK, CW, HELL, the FSK mark), else the strongest tone of the sound's spectrum; averaged over one symbol (the decoder's baud, else 10 ms), normalised to the average magnitude, and drawn as I/Q dots in the theme's accent colour (Graphicx `Scatter`; density colouring was tried and rejected: with few dots per spot the colormap's low end is too dark to see) with the last frames kept as a trail. The mixer's phase follows the **absolute sample index** of the sound (`AudioAnalyzer` counts every frame pushed), so a steady tone stays in one place from frame to frame instead of jumping. What each mode looks like (checked with Gustavo, who kept the one view for all modes, 2026-12-18): BPSK two clusters (QPSK four; dots every half symbol, so some fall between them at the phase flips; a tone error of 1 Hz turns the picture a quarter turn in 0.25 s), RTTY and other FSK a turning spot from the mark with a lump in the middle from the space, CW a spot while keyed, MFSK (FT8, JS8) and voice a blob. *Rejected for now:* a view per mode (the RTTY crossed-ellipse tuning scope for FSK, symbol-centre sampling for PSK): one view, kept general so it can be reused. It takes the right end of the tone waterfall's row (square on screen: twice as many columns as rows) whenever the row is wide enough, and goes when it is not. *Rejected:* the RF channel's IQ (needs a new tap in the receiver, and the panel shows the sound, not the channel); only a decoder's own symbols (most modes on this panel have none: the box would be empty); a phase that restarts every frame (a steady tone would spin from frame to frame). | 2026-12-18 |
| D75 | **What esp32-space-observatory decodes becomes ordinary TUIRadio decoders, written again in C++11** (Gustavo, 2026-12-26). LTE, 5G NR, Bluetooth LE advertising and SiriusXM's carriers after it; PAGER, TETRA, P25 and DMR added for emergencies. Each states its input (D48) and works alone from the Decoder menu, `--decoder` and the library; what it knows is a typed view (`Decoder::view()`, gathered by `Radio::signalViews`), not text to parse again. A receiver too slow for LTE's 15.36 MS/s is asked for less (`Decoder::narrower`: 7.68, 3.84, 1.92). **Limits held on purpose:** receive only; broadcast and signalling sent in the clear only; no key, no decryption, no voice codec (an encrypted call is reported as encrypted); SiriusXM's programmes are not touched; Bluetooth addresses and names are never written (shown since D78). *Rejected:* running its Python and C tools (a dependency and foreign code to trust); its ESP32 hardware path (TUIRadio has receivers); reading anything addressed to one telephone. | 2026-12-26 |
| D78 | **What a signal decoder heard is a grid of records with their bytes beside it** (Gustavo, 2026-12-26). One panel (`SignalPanel`) for eight decoders: a Graphicx `DataGrid` (named columns, a name or number for every row, keyed rows, so a selection survives the refresh) and a `hexdump -C` view: every Bluetooth packet, each cell's SIB1 when new or changed, each page's characters. Selecting a row filters the bytes; scrolling up holds them. Bluetooth senders are listed with address, kind of address, name, maker and service. **Privacy:** packets, addresses and names live in memory only, bounded (256 senders, 512 packets), end with the decoder, a silent sender after 2 minutes; they never enter `takeText`, so no log, headless output or emergency log has them; the Observatory keeps only makers and services. *Rejected:* a panel for each decoder (eight times the same); a hash in place of the address (two lines of one device could not be told apart by eye); drawing in the application (D30). | 2026-12-26 |
| D79 | **GSM: the broadcast channel of every cell in 3.7 MHz, and nothing else** (Gustavo, 2026-12-26: "the same for LTE, satellites, pagers, GSM, 5G"). Kind `GSM`: each 200 kHz channel is looked at for the frequency correction burst, then its synchronisation burst (station colour, frame number) and System Information in frames 2 to 5 of the 51-multiframe (network, area, cell, barred). **Limits held on purpose:** the paging and access grant channels (which carry telephones' identities), traffic, SMS and anything ciphered are neither demodulated nor kept; no key, no A5. A cell is shown only when two synchronisation bursts agree or a block passes its 40-bit check. Written from the 3GPP documents (45.002, 45.003, 45.004, 44.018), no foreign code. *Rejected:* gr-gsm or airprobe (dependencies, and they read much more); one channel at a time (the user would have to know which channel carries the broadcast). | 2026-12-26 |
| D80 | **One map, two forms** (Gustavo, 2026-12-26). The Graphicx `MapView` stays the one place that holds home, rings, markers, trails and selection; `SkyGlobe::follow` draws the same map on the Observatory's globe, and `WorldView` holds both with the button that changes them. Flat is the default; each screen's form is saved by itself, since a near map (ADS-B) and a far one (FT8) are read differently. The Observatory's own sky stays a globe: its satellites have heights. *Rejected:* a second globe with its own markers (two places to keep in step); one setting for every screen. | 2026-12-26 |
| D76 | **The Observatory is a tour of one receiver, decided by a model without radio or screen** (`obs::Observatory`: given time, rate and spectra it returns orders). The table has every region's bands, also those that cannot be heard at the test site, so that anybody can use it; the region is the emergency panel's. A visit sweeps the band, then stays on a carrier with its decoder. The tour measures the receiver's clock on mobile cells (their frequency is known to parts in 10⁸) and corrects it while it runs. Everything the user had comes back at the end, except what they changed meanwhile. *Rejected:* a fixed list of frequencies (the strongest carrier of a band differs by town); keeping the measured correction for good without asking (it is said, Settings > PPM keeps it); touring a receiver somebody else uses over the network (refused). | 2026-12-26 |
| D77 | **Satellites from orbits fetched only when asked** (the Orbits button). SGP4 / SDP4 in `Orbits.*`; the elements come from celestrak.org through the system's `curl` (no shell, fixed https addresses, nothing about the user in them), or from a file put there by hand. TUIRadio still opens no connection by itself. A file under 2 hours old is not asked for again: CelesTrak renews every 2 hours and shuts out who asks more. *Rejected:* a TLS library (D6); shipping orbits (stale within a week); fetching at start. **Open:** `SkyGlobe` computes the globe's picture in the application and shows it in a Graphicx `ImageView`; D30's intent (all drawing in Graphicx) would have it be a Graphicx widget (P57). | 2026-12-26 |
| D49 | **The receiver's rate is never lowered for a decoder; only raised when it is too low.** The decoder needs `bandwidth × 1.15` (room for the anti-alias filters). At or above that the rate stays (a HackRF at 20 MS/s keeps its 20 MHz view while DVB-T2 runs: the core reads only the 7.8 MHz it needs). Below it, the rate becomes the decoder's exact rate if the receiver can run it (no resampling at all), else the lowest rate the receiver can run above the need; a receiver that cannot reach the need does not start the decoder and says why ("DVB-T2 needs 9.0 MS/s; the RTL-SDR reaches 3.2 MS/s"), with the offer of a receiver that can, if one is plugged in. A hardware baseband filter (HackRF, MSi) is set to the narrowest that holds the bandwidth; rate and filter come back when the decoder stops. Each source states the rates it can run (`Source::sampleRateRanges`). *Rejected:* dropping to the exact rate always (Gustavo: "it will not drop … it will only sample the part it needs"); rates hard-coded per decoder in the interface (three special cases, the rest unguarded). | Gustavo (2026-12-09). |
| D48 | **A decoder says what it needs; the program provides it.** `dec::InputSpec Decoder::input(double dialHz) const`: `iq` (complex samples) or audio; for audio the modulation (`mode`, `filterHz`, `shiftHz`, what `DecoderPlan` held); `channelHz` (the centre it wants, e.g. DVB-T2 snaps the dial to the TV channel); `bandwidthHz` (the spectrum it needs); `rate` (the exact rate it is given, S/s) and `block` (samples per call: the data always the same length); `dcInside` (the receiver's DC may sit in the channel: DAB, DVB-T2, ADS-B — else the receiver is tuned beside it when there is room). `processIq` then always receives `block` samples at `rate`, already centred: `centerHz` = `channelHz`. Decoders keep accepting other rates for programs that use the library directly. *Rejected:* a fixed list of rates in the program (every new decoder a new special case); the decoder tuning the receiver itself (decoders stay free of receiver code and run on files and tests). | Gustavo (2026-12-09): "apply it to all decoders". |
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
| D10 | **No Linux cross-compiler was installed** (`brew install zig` declined by Gustavo, 2026-11-25). Since D60 `env.sh` installs GCC cross compilers on request. | Linux code is syntax-checked against stub headers only until a Linux build is run (P1). |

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
| `src/rtlsdr/FC0013.h/.cpp` | Fitipower FC0013 tuner ("Generic RTL2832U" sticks): zero IF, 22 MHz–1.1 GHz, a port of librtlsdr's (D52) |
| `src/dsp/Receiver.h` | public DSP API: `convertU8`, `ReceiverConfig`, `RdsInfo`, `Receiver`, `SpectrumAnalyzer`, `DemoSource` |
| `src/dsp/Mode.h` | `dsp::Mode`, `modeName`, `parseMode`, `defaultBandwidth` (on their own: the decoders' `InputSpec` names a mode, D48) |
| `src/dsp/ChannelFeed.*` | `dsp::ChannelFeed`: a channel cut out of any IQ rate, cleaned, at an exact rate in fixed blocks (D50, §6h) |
| `src/dsp/Receiver.cpp`, `Filters.*`, `Fft.*`, `Rds.*`, `Spectrum.cpp`, `DemoSource.cpp`, `DspCommon.h` | the DSP (§6) |
| `src/audio/AudioOutput.h/.cpp` | `audio::AudioOutput`, `FrameRing`, the null output |
| `src/audio/AudioMac.cpp`, `AudioLinux.cpp` | AudioQueue; ALSA ioctls + pipe fallback |
| `src/app/Source.*` | `SampleQueue`; RTL, rtl_tcp, file and demo sources |
| `src/app/Radio.*` | the engine: DSP thread, tuning, snapshot, WAV recording; the decoders' input (§6h) |
| `src/app/RatePlan.*` | `app::planRate`, `planFilter`, `rateWords`: the receiver's rate and filter for a decoder (D49, §6h) |
| `src/app/Ui.*` | the terminal interface |
| `src/dsp/ToneWaterfall.*`, `src/app/ToneDecodes.*` | the tone waterfall's rows and each decode's colour and label (D58, §6o) |
| `src/app/Observatory.*`, `SignalBook.*`, `ObservatoryPanel.*` | the Observatory (D76, §6r): the band table and the tour; what the decoders heard; the screen |
| `src/app/SignalPanel.*`, `tests/test_signal_panel.cpp` | the signal decoders' panel (D78, §6s): grids, hex view; the grid of pages, calls and alarms |
| `src/app/SkyModel.*`, `SkyGlobe.*`, `Orbits.*` | the satellites (D77, §6r.5): the orbits' file and its fetching; the globe; TLE / OMM reading, SGP4 / SDP4, look angles, Doppler, passes |
| `src/app/WorldView.*`, `tests/test_worldview.cpp` | a world map, flat or the globe (D80, §6t) |
| `src/app/Emergency.*` | the emergency panel's logic: channels, region, CRC-16, flmsg wrap scanner, log and form files (D61, §6p) |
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
| `tests/test_tone_waterfall.cpp` | the tone waterfall: rows, classes, the screen (`--dump` prints it) |
| `tests/test_emergency.cpp` | the emergency panel: channels, region, CRC-16, wrap scanner, files, the screen |
| `tests/test_lte.cpp`, `test_nr.cpp`, `test_pager_ble.cpp`, `test_landmobile.cpp`, `test_sdars.cpp`, `test_orbits.cpp`, `test_observatory.cpp`, `ObservatoryDemo.h` | the decoders of D75 on made-up signals; the orbits against published vectors, the fetch with a `curl` of its own; the tour, the book, the screen and the whole program in an invented world |
| `tests/test_channel_feed.cpp`, `tests/test_decoder_input.cpp` | the decoder input contract: the feed's accuracy and throughput; the rate plan, the table, the Radio with fake receivers (§6h) |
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
| `src/decoders/Lte*`, `Nr*` | LTE and 5G NR cells (D75, §6r.4): physical layer (`*Phy`), receiver (`*Rx`), decoder, encoders for the tests |
| `src/decoders/Gsm*`, `tests/test_gsm.cpp` | GSM cells (D79): receiver (`GsmRx`), decoder, encoders for the tests |
| `src/decoders/Ble*`, `Sdars*`, `Pager*` | Bluetooth LE advertising, SiriusXM's carriers, POCSAG / FLEX pagers, with their encoders (D75) |
| `src/decoders/Tetra.*`, `P25.*`, `Dmr.*`, `LandMobile*` | the land mobile monitors, what they share, their encoders (D75) |
| `src/decoders/SpeedX.h/.cpp`, `external/SpeedX` | the SpeedX monitor (§6g); SpeedX itself (submodule, MIT) built as `libspeedx` |
| `src/decoders/Mtx.h/.cpp`, `external/MTX` | the MTX monitor (§6i); MTX itself (submodule, MIT) built as `libmtx` |
| `tests/data/` | codec reference streams and hashes, the live DAB log |
| `external/Graphicx` | git submodule, MIT |
| `Makefile`, `README.md`, `spec.md`, `.gitignore` | build, user guide, this file |
| `env.sh` | installs what `make delivery` needs (macOS: cross toolchains into `toolchains/`; apt on Debian/Ubuntu; D60) |
| `.github/workflows/release.yml` | on a pushed `v*` tag: `make delivery` on three native runners, binaries and `SHA256SUMS` attached to the release (D60) |
| `LICENSE`, `licenses/` | GPL-3.0 text; notices of FAAD2, pl_mpeg, Dream, RNNoise, ft8_lib, Journaline, webrtlsdr, signals, vara-by-ear, SpeedX (MIT), MTX (MIT), esp32-space-observatory (GPL-3.0-only), Sionna (Apache-2.0) |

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
| `make delivery` | release binaries (D60): `delivery/tuiradio-<target>` for each of `DELIVERY_TARGETS` (macOS default `macos-universal linux-x86_64 linux-arm64`, Linux default `linux-x86_64 linux-arm64`; also `macos-arm64`, `macos-x86_64`), `-O3 -DNDEBUG`, stripped, checked static, and `delivery/SHA256SUMS`. A missing compiler stops it with "run ./env.sh". |
| `make clean` | removes `build/`, `bin/` and `delivery/` (not `toolchains/`) |
| Variables | `GRAPHICX=path` (default `external/Graphicx`), `STATIC=0` (Linux dynamic), `CXX`, `OPT` (default `-O2`), `B` (objects, default `build`), `BIN` (where `tuiradio` goes, default `bin`), `TARGET_OS` (`Darwin` / `Linux`, default the build machine's), `AR` (default `ar`), `HOSTCXX` (the generators' compiler, default `c++`), `DELIVERY_TARGETS`, `MACOS_MIN` (default `11.0`), `CXX_LINUX_x86_64`, `CXX_LINUX_arm64` |

### 1.3 Release binaries (D60)

**In plain words.** One command, `make delivery`, makes the files people download: one Mac program that runs on Apple
silicon and Intel Macs, and one Linux program for each of PC (x86_64) and ARM (arm64, e.g. a Raspberry Pi 4/5 with a
64-bit system), each a single file with nothing else to install. Gustavo runs it on his Mac after `./env.sh` once;
GitHub runs the same command when a version tag (`v1.2.3`) is pushed, and puts the files on that version's release
page.

```mermaid
flowchart LR
  tag["git push origin v1.2.3"] --> wf["release.yml<br/>(only on tags v*)"]
  wf --> l64["ubuntu-24.04<br/>./env.sh; make delivery<br/>DELIVERY_TARGETS=linux-x86_64"]
  wf --> la["ubuntu-24.04-arm<br/>./env.sh; make delivery<br/>DELIVERY_TARGETS=linux-arm64"]
  wf --> mac["macos-15 (arm64)<br/>./env.sh; make delivery<br/>DELIVERY_TARGETS=macos-universal"]
  l64 --> rel["release job<br/>SHA256SUMS, gh release create"]
  la --> rel
  mac --> rel
  rel --> page["GitHub release v1.2.3:<br/>tuiradio-linux-x86_64<br/>tuiradio-linux-arm64<br/>tuiradio-macos-universal<br/>SHA256SUMS"]
```

```mermaid
flowchart TB
  d["make delivery"] --> g["bin/embed, bin/js8-jscgen<br/>(HOSTCXX: run on this machine)"]
  g --> a["delivery/build/macos-arm64<br/>clang -arch arm64"]
  g --> x["delivery/build/macos-x86_64<br/>clang -arch x86_64"]
  g --> l["delivery/build/linux-x86_64<br/>x86_64 g++ -static"]
  g --> r["delivery/build/linux-arm64<br/>aarch64 g++ -static"]
  a --> s1["strip, codesign -"] --> u["lipo → tuiradio-macos-universal<br/>check: otool -L only /usr/lib, /System"]
  x --> s2["strip, codesign -"] --> u
  l --> s3["strip → tuiradio-linux-x86_64<br/>check: file = statically linked"]
  r --> s4["strip → tuiradio-linux-arm64<br/>check: file = statically linked"]
  u --> sum["SHA256SUMS"]
  s3 --> sum
  s4 --> sum
```

**Exact rules.**

| Item | Rule |
|---|---|
| Compiler per target | `macos-*`: `c++ -arch <arch>` (Apple clang, macOS host only). `linux-x86_64`: `CXX_LINUX_x86_64`, `linux-arm64`: `CXX_LINUX_arm64`; defaults: on macOS `toolchains/<triple>/bin/<triple>-g++` with the triples `x86_64-unknown-linux-gnu` / `aarch64-unknown-linux-gnu`; on an x86_64 Linux `g++` / `aarch64-linux-gnu-g++`; on an arm64 Linux `x86_64-linux-gnu-g++` / `g++` |
| Flags | `OPT=-O3 -DNDEBUG` (no `-g`; `CXXFLAGS` / `LDFLAGS` from the environment are cleared, so a `-g` there cannot leak in); macOS adds `-mmacosx-version-min=$(MACOS_MIN)` (11.0, the first macOS on Apple silicon); Linux links `-static` (D6) |
| Archiver | Linux: the compiler's own `ar` (`…-g++` → `…-ar`): Apple's `ar`/`ranlib` write no symbol index GNU `ld` can read for ELF objects |
| Strip, sign | Linux: the compiler's own `strip` (`…-g++` → `…-strip`); macOS: `strip` per slice, then an ad-hoc signature (`codesign --force --sign -`: `strip` leaves the x86_64 slice unsigned, and Apple silicon runs only signed code), `lipo`, `codesign --verify`. Not a Developer ID signature and not notarised: a browser download carries the quarantine flag (README) |
| Check | Linux: `file` must say `statically linked`; macOS: every `otool -L` line must be in `/usr/lib/` or `/System/`; otherwise `make delivery` fails |
| Output | `delivery/tuiradio-<target>` and `delivery/SHA256SUMS` (`shasum -a 256`); objects in `delivery/build/<target>` |
| CI trigger | `push: tags: ['v*']` only; nothing runs on branches or pull requests |
| CI rights | workflow default `contents: read`; only the release job has `contents: write`; `persist-credentials: false`; actions pinned to full commit SHAs |
| CI release | `gh release create <tag> --verify-tag --generate-notes` with the binaries and `SHA256SUMS`; if the release already exists, `gh release upload --clobber` |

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
backup can only restore `settings.ini`, `clock.txt` and `gnss.ini` (2026-12-15, D63). R25.4 Network peers cannot hang the program or exhaust its
memory. A network peer cannot put DC on the antenna: the server ignores an rtl_tcp client's
bias-tee *on* (0x0e, non-zero) unless started with `--server-bias-tee`; *off* is honoured (D71). R25.5 No shell sees data from outside.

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

**R28 MTX (D51).** R28.1 Every MTX profile: ssb (USB audio), nfm (an FM radio's audio), wfm (an FM radio's flat data
port), audio at any rate from 8 kHz. R28.2 Each frame once: mode, sender id (the header's seq byte), codewords good of
all, SNR, frequency offset, clock error. R28.3 Its payload read as MTX's link layer writes it: the link report, the link
frames (AX.25 read as AX.25), or the on-air test pattern's ID line. R28.4 MTX's code used unchanged from its repository.

**R29 Decoders of D75.** R29.1 LTE: every cell in 13 MHz around the dial: carrier, cell number, SNR, frequency offset,
MIB (bandwidth, antennas, frame), SIB1 (networks, area, cell). R29.2 NR: every SS block in 13 MHz: the same from MIB
and SIB1. R29.3 No cell is shown that a wrong-identity control does not refuse. R29.4 BLE: CRC-checked advertising
tallied by type, maker and service, every sender and every packet for the screen (D78), open drone Remote ID with its
position; no address or name in its text. R29.5 SDARS: a
carrier is shown only when its symbol line and fourth-power line stand and the control has neither. R29.6 PAGER:
POCSAG 512 / 1200 / 2400 and FLEX 1600 / 3200 / 6400 at once, either polarity, up to two wrong bits a word corrected.
R29.7 TETRA, P25, DMR: network, calls (group, caller, emergency, encrypted) from signalling in the clear. R29.8 Every
one bounded in memory and time whatever is received. R29.9 GSM: every cell in 3.7 MHz around the dial: carrier and channel
number, colour code, SNR, frequency offset, frame number, System Information (network, area, cell, barred, each message's
bytes). Shown only when two synchronisation bursts agree on colour and time, or a block passes its 40-bit check. Nothing
sent to a telephone (paging, access grants) is demodulated, kept or shown.

**R30 The Observatory (D76, D77).** R30.1 One screen (key `u`): every band's card, the band visited, cells, pagers and
calls, networks, Bluetooth, 2.4 GHz channels, satellite radio, constellation, log, globe. R30.2 Tour, Hold, Pause, Next,
Auto, Crisis, Orbits. R30.3 The user's dial, mode, filter, rate, gain, mute, FFT and clock come back at its end; what the
user changed meanwhile stays. R30.4 No band outside the receiver's reach is visited; a decoder it is too slow for is not
asked again. R30.5 No connection is opened unless Orbits is pressed. R30.6 The emergency panel's Crisis watch runs the
same tour on the safety, pager, mobile, air and sea bands and writes what is urgent into the emergency log.

**R31 World maps (D80).** R31.1 ADS-B, FT8 / FT4 (small and big) and GNSS: flat (default) or the globe, by the button in the
map's corner, key `o` or the View menu; each screen's form is kept (`adsb_globe`, `ftx_globe`, `gnss_globe`). R31.2 Both
forms show the same home, rings, markers, names, trails and selection, and a click on a marker does the same. R31.3 A
change of form keeps the place in the middle and the width of ground seen; a globe that only turned by itself moves nothing.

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
three IF filters set to the sample rate, gain = LNA + mixer in librtlsdr's 14 steps (-1…42 dB; all offered since D52), automatic = the
chip's LNA and mixer AGC with IF stage 1 at -3 dB (an addition, E54); the tuning error of the fractional PLL
(≤ 220 Hz at R 2) is left to the DSP's carrier tracking. **R82xx** gain: webrtlsdr's model, steps of 3.5·k and 3.5·k+2.3
dB from 0 to 52.5 dB (`gains()`), not librtlsdr's 29-entry table. Direct sampling (`setDirectSampling`) takes
effect only below 28.8 MHz and never on a Blog V4, which has its own HF input: below 28.8 MHz the V4 selects its
HF input and upconverter (GPIO 5), 28.8–250 MHz the VHF input, above that UHF. The R82xx bandwidth is the
initialisation value, not changed with the sample rate (P6). Control calls are serialised; the sample callback
must not call `stop()` or `close()`. **FC0013** (D52): Fitipower, I2C 0xc6, id 0xa3 at register 0; zero IF as the E4000 (both ADCs, no inversion, offset tuning
along librtlsdr's: 1.7 × half the rate, on by default); PLL `f_vco = f × multi` (multi 96 … 2 by frequency, VCO high band from
3.06 GHz), `xdiv = round(f_vco / (xtal / 2))`, pm = xdiv / 8, am = xdiv − 8 pm (am < 2: +8, pm −1; pm > 31 folded into am),
refused when am > 15 or pm < 11; the fraction `xin` in kHz as librtlsdr; VHF filter below 300 MHz, UHF above; the VHF tracking
filter by frequency; VCO calibration (0x0e 0x80, 0x00) and re-selection by its read-back; gain: LNA codes by librtlsdr's
table (23 steps, −9.9 … 19.7 dB), manual mode bit 3 of 0x0d, IF gain fixed at 0x0a; range 22 MHz – 1.1 GHz (the chip's).
**Sample rates** (`RtlSdr::supportsRate`): 225 001–300 000 and 900 001–3 200 000 S/s, as librtlsdr; any
other is refused and the rate in use is kept (D41).

**A rate asked for but not delivered** (D59, closes P47): an RTL2832U accepts any rate up to
3.2 MS/s, but some sticks deliver fewer samples than asked (the FC0013 stick: 2.22 MS/s at 3.2),
with no error and no drops counted. `Radio`'s DSP thread already counts the samples of each 1 s
window (`sampleRateMeasured`); a window is **short** when it delivered under 95 % of the rate in use
(`kShortRatio`) and no block was dropped from the sample queue in it (drops mean the DSP fell
behind: P48's problem, not the receiver's). Three short windows in a row (`kShortWindows`: the
first window after a start or a pause is short by itself) set `Snapshot::rateShort`; one window at
95 % or more clears it. The interface then says once "the receiver delivers 2.22 of the 3.20 MS/s
asked: choose a lower rate" and shows `RATE 2.22/3.20 MS/s` in the status bar while it lasts;
`--headless` adds `SHORT 2.22/3.20` to its line. Any source is watched (a stick, a HackRF, an MSi
board, a network receiver whose link is too slow); a recording or the demo are paced and so never short.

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

## 6i. MTX (as built, D51)

`dec::MtxDecoder` (`src/decoders/Mtx.h/.cpp`) listens to MTX, the multi-tone modem of `external/MTX` (MIT): FT8's
Costas sync over 72–115 OFDM carriers, 14 modes from multi-group 8-FSK to 1024-QAM with LDPC. **Input**: audio only;
`input()` says USB 3 kHz for ssb, NFM 12.5 kHz for nfm, NFM 25 kHz for wfm (a 9600 data port's flat audio to 5.6 kHz);
any rate from 8 kHz is resampled (`dsp::detail::Resampler`) to the profile's rate (8 kHz, 8 kHz, 24 kHz). Rates
outside 8 kHz–1 MHz, empty or null input are ignored. **Receiver**: `mtx::StreamReceiver` on the caller's thread (it
decodes each frame once it is complete; well under real time on the profiles' rates, E82). **Frames**
(`MtxFrameInfo`): start time (seconds of input, or Unix after `setTimestamp`), mode and its name, the sender id (the
header's seq byte: the station's id under MTX's ordered access), codewords good / all, SNR, offset, clock ppm.
**Payload**: when the first codeword decoded and the payload begins `MTX TEST DE `, the on-air test pattern (its ID
line shown); otherwise `mtx::unpack_frames` (link frames before the first bad codeword) and its link report (sender,
the stations it hears and at what SNR). Link frames are the AX.25 frames MTX's KISS modem carries, without the KISS
command byte: `ax25ParseFrame` reads them (monitor line, APRS); others as printable bytes (120 at most), hex optional
(256 bytes at most). Bounds: 2000 frames kept, 64 link-frame lines per frame, text ≤ 256 KB; text through `safeText`.
`clockErrorPpm()`: the last frame's clock error (NaN before one decodes). **Program**: `planDecoder` ssb below 30 MHz,
nfm above; Settings > Decoder: profile (Auto, SSB, NFM, WFM), link frames in hex; no channel list yet; menu name
"MTX (multi-tone data modem)", tab "MTX".

## 6j. Network sample rates and the decimating server (as built, D53)

**In plain words.** A TUIRadio client connected to a TUIRadio server can choose any rate from 0.5 MS/s up to what the server's receiver can do. When the receiver cannot run the rate asked for (a HackRF cannot go below 2 MS/s), the server runs it faster, by a whole factor, and throws away the extra samples after a filter that keeps only the band the client asked for. The client cannot tell the difference, and the network carries only what the client asked for.

```mermaid
flowchart LR
  C[client asks 0.5 MS/s] -->|rtl_tcp 0x02| P{planServerRate}
  P -->|device runs it| D1[device at 0.5]
  P -->|it cannot| D2[device at 0.5 x N = 2 MS/s, N = 4]
  D2 --> F[low-pass at 0.4 x 0.5 MHz, keep 1 in 4]
  D1 --> Q[client queues]
  F --> Q
```

**Rules.**

| Item | Rule |
|---|---|
| Beacon | `rate_min=500000`, `rate_max=` the highest rate of the device's `sampleRateRanges()`; a beacon without them (an older server) is read as before (the device guessed by its top frequency); a plain rtl_tcp server (no beacon, `--tcp`) gets the RTL-SDR's list |
| Client list | `sampleRateChoices("tcp:…")`: the ladder 0.5, 1, 1.024, 1.536, 2, 2.048, 2.4, 2.56, 2.88, 3.2, 4, 5, 6, 8, 10, 12.5, 16, 20 MS/s, kept where inside the receiver's ranges, plus the current rate |
| Plan | `planServerRate(want, ranges)`: the device runs `want` when a range holds it (N = 1); else the smallest N in 2 … 64 with `want x N` in a range; else refused (the rate command ignored, as an out-of-range one is). `want` below 225001 is refused by the server as before |
| Decimator | `IqDecimator`: u8 I/Q → float (centred at 127.5) → `FirDecimator` with `designLowPass(device rate, 0.4 x out, 0.5 x out, 60 dB)` → u8 (rounded, clamped); N = 1 passes the bytes as they are |
| Staying in step | the IQ tap now gives each block's device rate; the server decimates only while that rate is the one it planned for. When the device rate changes any other way (the server's own interface, a decoder), N goes back to 1 and the clients get the device's rate as it is |
| Status | the beacon's and the status line's rate is the rate sent to the clients; while decimating the line adds the device's: `0.500 MS/s (device 2.000 MS/s / 4)` |

## 6k. The TV big panel's channel badge and Space (D54)

**In plain words.** When you open the big TV picture (`p`), or the programme changes, the picture's top-left corner shows the channel's number and name in big letters for five seconds, then gets out of the way. In the big picture, Space goes to the next programme of the same multiplex.

```mermaid
flowchart LR
  P[p: big panel on] --> B[badge 5 s]
  S[Space] --> N[next service with a picture] --> C{service shown changed?}
  L[Services list / retune / decoder's choice] --> C
  C -->|yes| B
  B -->|5 s| H[hidden]
```

| Item | Rule |
|---|---|
| Decoders | ISDB-T, DVB-T2, DATV: the same panel (`tvPanel`), the same badge and keys |
| Badge text | `NUMBER  NAME`: NUMBER the service's LCN when broadcast, else its 1-based position in the decoder's service list; NAME the service name ("Service N" until the SDT gives it); printable characters only, cut to the width |
| Size | the biggest that fits within 70 % of the picture's width and 35 % of its height (the picture's place from the last frame's layout, `TvBadge::setArea`), trying in order: 5x7 font doubled in half blocks, 5x7 in half blocks, 5x7 in quadrants, 3x5 in quadrants; when even the last does not hold the name, the name is cut (never inside a UTF-8 character) and the number kept; not even the number: not shown. The number in the theme's accent, the name in its text colour, on the panel's colour |
| Drawn by | Graphicx widgets only (`make check-no-render`: `src/app` paints nothing): a borderless `Panel` (its frame cells the margin) framing a row of two `BigText`s; the doubled size is `BigText::scale` = 2, added to Graphicx for this (its changelog 2026-12-11). *Rejected:* the badge as its own widget painting an image (the first version; the gate refused it, rightly: every pixel of TUIRadio comes from Graphicx) |
| When | `kTvBadgeSeconds` = 5 s from: entering the big panel (key `p`, or a TV decoder started with the big panel saved on); a change of the badge's text (a new service, or its name or number first known) |
| Space | in the big panel only: the next service whose `dec::Service::video` is set, wrapping; every service when none has a picture; nothing when there are none. The choice is marked selected at once so a second Space goes one further even before the decoder reports. Elsewhere Space is Mute |

## 6l. DATV: DVB-S and DVB-S2 (D55)

**In plain words.** Radio amateurs send television as DVB-S or its successor DVB-S2: one carrier, usually QPSK, from 25 000 to 2 000 000 symbols a second, on 70 cm, 23 cm, 13 cm and the QO-100 satellite. TUIRadio finds the carrier, its symbol rate and whether it is DVB-S or DVB-S2, corrects the errors, and hands the transport stream to the same player as DVB-T2.

```mermaid
flowchart LR
  IQ[IQ] --> SR{symbol rate: Auto or forced}
  SR --> DEM[matched filter, timing, carrier]
  DEM --> D{S2 frame header?}
  D -->|yes| S2[PL descramble, demap, LDPC, BCH, BB frames]
  D -->|no| S1[Viterbi, de-interleave, RS, de-randomise]
  S2 --> TS[TS packets]
  S1 --> TS
  TS --> PL[TV player: services, sound, picture, badge]
```

| Item | Rule |
|---|---|
| Decoder | `dec::DatvDecoder` (`src/decoders/DatvTv.*`), `--decoder datv` (also `dvbs`, `dvbs2`, `dvb-s`, `dvb-s2`); a `dec::TvDecoder`, as ISDB-T and DVB-T2 are now (`tv()`, `setKeepTs`, `takeTs`): Radio copies its TvInfo and records its TS through that one interface |
| Input | Auto: a `kDatvAutoBandHz` channel (2.025 MHz = 1.5 MS/s × 1.35) delivered at `kDatvAutoRate` = 4.8 MS/s, centred on the dial: the receiver must run only 2.33 MS/s for it, so an RTL-SDR at 2.4 MS/s qualifies (the program interpolates), and 1.5 MS/s gets 3.2 samples a symbol (the receiver needs ≥ 2.2): Auto finds 25 kS/s … 1.5 MS/s, the QO-100 beacon included. *Rejected:* 1.35 MHz at 2.4 MS/s (the first version: Auto then stopped at 1 MS/s and never locked the beacon, the one DATV preset; found by the review). 2 MS/s needs the rate set. A rate set: that rate × 1.35 at `DatvRx::preferredSampleRate(rate)`; 2 MS/s needs a HackRF or an MSi. The IQ arriving off the dial is mixed to it |
| Settings › Decoder | *Symbol rate*: Auto, 25 kS/s … 2 MS/s (the ladder); *Standard*: Auto, DVB-S, DVB-S2 |
| Player | `dec::TsPlayer` (`src/decoders/TsPlayer.*`), moved out of DVB-T2 unchanged except one addition: when no service has sound, the first with a picture is played (DATV often sends a picture alone). The overload policy is shared the same way (`dec::TvPace`) |
| Screen | the TV big panel (`p`), its badge and Space (§6k); no channel plan: the arrows tune by the step and `n` scans the band; the Channels tab lists the QO-100 beacon (10 491.5 MHz, with an LNB, D56) |

**The receiver** (`dtv::datv::DatvRx`, `src/dtv/Datv*.{h,cpp}`, `Dvbs2Tables.*` generated by `tools/dvbs2-tables.py` from gr-dtv's `dvb_ldpc_bb_impl.cc`):

| Item | Rule |
|---|---|
| Input rate | best 4 × SR; works from about 2.2 × SR; cut down inside to 4–8 samples a symbol |
| Auto symbol rate | an averaged FFT finds the signal's width and centre; the width snapped to the ladder; up to 3 ladder rates tried, nearest first; one counts only once it locks; a failed trial goes back to the spectrum. A rate set skips all of this |
| Pull-in | carrier ±SR/4 by the loops, the whole input band by the FFT search; clock ±200 ppm tested, 2 % by design |
| DVB-S | every code rate found by trying them (the best two candidates of each rate also get the sync test) |
| DVB-S2 | PL header (MODCOD, short/normal, pilots), every MODCOD QPSK … 32APSK, dummy frames, null-packet deletion, roll-off from the BBHEADER; below 5 dB MER pilot frames take their phase from the pilots |
| Shared with DVB-T2 | `LdpcCode` (a new constructor for the S2-only rates; BCH t = 8 for normal 8/9, 9/10; damping 0.9 for codes whose checks have ≤ 6 inputs, else 0.75 as before: DVB-T2 unchanged) |
| Broken input | impulses blanked, the AGC's step clipped; NaN, infinite and huge samples become zero |
| Lock | DVB-S2: two PL headers one frame apart **with the same PLS code** (CCM; before this rule a header after the first was taken whatever it said, and noise locked twice in 40 s); DVB-S: the rate's sync bytes |
| Search ceiling | `DatvRx::setMaxSymbolRate`: the decoder sets Auto's 1.5 MS/s (none when a rate is set). No rate above it is tried, and a hump in the spectrum wider than 1.75 × it is no DATV signal here (a HackRF fed directly shows its own band edges as a 3.3 MHz hump; tried as 2 MS/s DVB-S it ran at a third of real time) |
| Search cost | DVB-S's search (92 short Viterbi screens, ~14 long sync tests an attempt: ~19 Viterbi symbols per symbol of signal) rests after a failed attempt so it takes at most `kSearchShare` = ¼ of real time (at most 2 s of signal skipped; the rest kept across trials). The first attempt is at once: a signal there locks as fast as before. *Rejected:* fewer hypotheses (the sync test of the best two of each rate is what fixed the 1/2-versus-7/8 confusion below 4.5 dB) |
| Log while searching | one line per `kSearchLogSeconds` = 10 s of signal (an empty band repeated two a second); lock, loss and header lines always |
| Not handled | ISSY (said in `why`), GSE, several input streams (one ISI kept), VCM/ACM changes frame to frame (untested; the lock rule above needs two frames of the same MODCOD) |

Measured limits and CPU: E85.

## 6m. Frequency converters: upconverter and LNB (D56)

**In plain words.** A converter in front of the SDR moves the signal to a frequency the SDR can hear. An HF upconverter adds its oscillator (3.6 MHz becomes 128.6 MHz); a satellite LNB subtracts its own (10 491.5 MHz becomes 741.5 MHz). TUIRadio shows you the real frequency and tunes the SDR to the converted one.

```mermaid
flowchart LR
  A[dial 10491.5 MHz] -->|offset -9750 MHz| B[SDR tunes 741.5 MHz]
  C[dial 3.6 MHz] -->|offset +125 MHz, below 65 MHz only| D[SDR tunes 128.6 MHz]
```

| Item | Rule |
|---|---|
| Offset | signed, Hz; saved as `upconverter`; `--upconverter FREQ` sets +FREQ, `--lnb FREQ` sets −FREQ; Settings › Offset mode: None, Custom (signed MHz, −30 000 … +6 000: a negative value is an LNB), SpyVerter 120 MHz, Ham It Up 125 MHz, LNB 9750 MHz (QO-100, Ku) |
| Limits | `kMaxLnbHz` 30 GHz, `kMaxUpconverterHz` 6 GHz, `kUpconverterTopHz` 65 MHz; an offset outside them, or not finite, is none |
| Upconverter (> 0) | hardware = dial + offset for dial < 65 MHz; else dial |
| LNB (< 0) | hardware = dial + offset for dial > −offset; the dial's range is the receiver's range + LO |

## 6n. H.264 Main and High (D57)

**In plain words.** A video picture is cut into 16 x 16 macroblocks. Each is predicted, from the picture itself (intra) or from pictures already decoded (inter), and the difference is sent as a few numbers. Baseline H.264 packs those numbers with variable-length codes (CAVLC) and predicts only from the past (P pictures). Main and High pack them with an arithmetic coder (CABAC), which squeezes about 10–15 % more and so is what encoders choose; they also predict from the past *and* the future at once (B pictures), and High adds 8 x 8 blocks for smooth areas and per-stream weighting of the frequencies (scaling matrices). The decoder learns each of these and keeps everything else: the same parsing of parameter sets, the same reconstruction, the same deblocking, the same tests.

```mermaid
flowchart LR
  A[slice data] --> B{entropy_coding_mode}
  B -->|0| C[CAVLC: as before]
  B -->|1| D[CABAC: engine shared with HEVC<br/>1024 contexts, H.264 syntax]
  C --> E[macroblock: type, prediction,<br/>8x8 or 4x4 transform, coefficients]
  D --> E
  E --> F{intra / inter}
  F -->|intra 4x4 / 8x8 / 16x16| G[prediction + inverse transform<br/>scaling matrices]
  F -->|P / B| H[motion: L0, L1, bi, direct<br/>weighted prediction]
  H --> G
  G --> I[deblocking: 8x8 edges too]
  I --> J[DPB: output in POC order]
```

| Item | Rule |
|---|---|
| Profiles | Baseline, Main, Extended without SP/SI/data partitioning, High; progressive (`frame_mbs_only_flag` = 1), 4:2:0, 8 bits |
| Refused (a reason in `lastRefusal`, the service listed with it) | field pictures and MBAFF, 4:2:2 / 4:4:4 (High 4:2:2, High 4:4:4), bit depth over 8, SP / SI slices, FMO / ASO, data partitioning |
| CABAC | the H.264 engine (9.3.1.2, 9.3.3.2) on the HEVC decoder's tables 9-52 / 9-53 (identical in the two standards); contexts 0 … 1023 initialised from Tables 9-12 … 9-33 by `cabac_init_idc` and SliceQP |
| B slices | `direct_spatial_mv_pred_flag` both ways, `direct_8x8_inference`, co-located from the first L1 picture, bi-prediction rounding, implicit weights (POC distances) and explicit ones (`pred_weight_table` for L1 too) |
| High | `transform_8x8_mode_flag`, `transform_size_8x8_flag`, Intra 8x8 (nine modes, reference sample filtering), 8x8 inverse transform and dequantisation, `seq_scaling_matrix` / `pic_scaling_matrix` with fall-back rules A and B, the deblocking filter's 8x8 edges (`transform_size_8x8_flag` skips the inner 4x4 edges) |
| Output | the DPB bumps in POC order; a picture leaves when `max_num_reorder_frames` (VUI, else the DPB size for the level) newer ones are in |

| Code | `H264CabacEngine.*` (the arithmetic decoder, moved out of the HEVC decoder: HEVC's `Cabac` now derives from it, still bit-exact), `H264Cabac.*` (H.264's syntax elements: binarisations and context selection), `H264CabacTables.*` (generated by `tools/h264-cabac-tables.py`), `H264Slice.cpp` (macroblocks, CAVLC and CABAC, P / B partitions, direct, weights, 8x8 residuals); `H264Recon.cpp` gains the 8x8 transform, Intra 8x8 and the B / 8x8 deblocking strengths |
| Reorder depth | `max_num_reorder_frames` when the VUI gives it; else 0 for Baseline (profile 66) or POC type 2; else the DPB size from the level |
| ASO | decoded, not refused (decoding does not depend on slice order); no clip has it |
| Not covered by a clip (written from the standard, unproven) | I_PCM inside CABAC, explicit weights in B slices (L1), `direct_8x8_inference_flag` = 0, long-term references in B; `kLast8x8` typed from the standard (the 8x8 CABAC clips being bit-exact is strong evidence, not a table check) |

Measured: E86.


## 6o. The tone waterfall and coloured decodes (D58)

**In plain words.** FT8, FT4, JS8 and MTX send a few tones at a time inside the 3 kHz of a voice channel. The band waterfall at the top shows the whole radio band, so a 50 Hz wide FT8 signal is a hair there. The tone waterfall shows only the sound, 0 to 3 kHz across the screen, fine enough (about 6 Hz a column of FFT) that every signal is a stripe of its own and, widened, its tones show. Each decode writes its caller's callsign on its stripe, in the colour of its line below: green for a CQ, red for a call to you, dim for a goodbye. Its colours are the waterfall theme's, and its edges are bars the mouse drags.

```mermaid
flowchart TB
  subgraph normal["Normal view (FT8 / FT4 / JS8 / MTX on)"]
    direction TB
    A[band spectrum + waterfall: still the biggest] --- S1{{drag bar 1}}
    S1 --- C[TONE WATERFALL 0-3 kHz<br/>callsigns, slot lines]
    C --- B[audio panel: spectrum, levels, wave<br/>always 6 rows]
    B --- S2{{drag bar 2}}
    S2 --- D[decoder panel: coloured decode lines<br/>a third of the area, as any decoder]
  end
  T([toolbar: Tones button, key y]) -. shows / hides .-> C
  T -. shows / hides .-> G
  W([toolbar: Waterfall button, key Y]) -. shows / hides the band waterfall .-> A
  W -. in the strip too .-> E
  subgraph big["Big panel (m map, FTx dashboard, JS8 p)"]
    direction TB
    E[band strip, small] --- S3{{drag bar}}
    S3 --- F[the big view: map / dashboard / JS8]
    F --- S4{{drag bar}}
    S4 --- G[TONE WATERFALL]
  end
```

| Item | Rule |
|---|---|
| Shown | with any decoder or none (revised 2026-12-12, Gustavo: "make tones always available, and by default on") while the toolbar's **Tones** button is on (the default; key `y`, also in the View menu; lit while on); not over the screens that replace the radio's (ADS-B, TV, a big fax / SSTV picture). Off: the screen as before. Callsigns, colours and slot lines come only from FT8, FT4 and JS8; with any other decoder or none the rows alone |
| Where | normal view: right under the band waterfall (which gives up some rows), then the audio panel, then the decoder panel; big panel: at its bottom, and only there |
| Size, normal view | (revised 2026-12-12, Gustavo: "the default size of the wave, waterfall and tone must be like this" with his 338 × 93 screen; "when resizing the default decode, the size of the tone is unchanged and only the wave + waterfall changes until the minimal size") The decoder panel opens at its usual size (`kDecoderPanelPercent`, 33.4 % of the radio area). The tone waterfall first gets `kDefaultToneShare` (16 %: his screen, about 12 of 75 rows) of the band view and itself, in rows, and keeps those rows from then on (`tone_rows`). Bar 1 (the band waterfall's lower edge) changes them. Bar 2 (the decoder panel's upper edge, a fraction) and a window change move only the band view: the tone waterfall and the audio panel (6 rows) keep theirs, and bar 2 stops where the band view is at its least. With Tones off the decoder panel has the same bar, with the same size (one stored fraction, `split_tone_decoder`: a drag on either moves both). Least sizes: band view 6, tone waterfall 3, decoder panel 5 |
| Size, big panel | the band strip's lower edge and the tone waterfall's upper edge; the big view takes the rest |
| Kept | each bar's place in the settings (normal view: `tone_rows`, the tone waterfall's rows; `split_tone_decoder`, the decoder panel's share, Tones on or off; big panel: `tone_strip_rows`, `tone_big_rows`); the Tones button (`tone_waterfall`), the Waterfall button (`band_waterfall`) |
| Band waterfall | the toolbar's **Waterfall** button (key `Y`, View menu; lit while shown; every view, any decoder or none) hides the band waterfall: in the band view the spectrum takes its rows, in a strip (big panels, ADS-B, TV, pictures) the spectrum fills the strip; the bars and every other pane keep their places |
| Width | 0 Hz to the audio panel's span (the filter, as the audio spectrum), a frequency scale on top |
| Rows | made in the audio path, not by the screen: an FFT of `kToneFftSize` (8192: 5.9 Hz at 48 kHz) each `kToneHopSeconds` (0.1 s), Hann window, the peak of the hop's FFTs kept; at most `kMaxToneRows` waiting for the screen |
| Colours | the theme's colormap (the band waterfall's), the same floor and range sliders |
| Slot lines | FT8 every 15 s, FT4 7.5 s, JS8 its speed's period; a thin line across the row |
| Labels | each decode: the caller (or the first word of free text) at its frequency, on the row of its slot's end, in its line's colour |
| Line colours | CQ (also QRZ): the theme's `good`; to my call (`setMyCall`): `bad`; RR73 / 73 / RRR: `dim`; others: text. JS8: CQ / heartbeat `good`, directed to my call `bad` |
| Drawn by | Graphicx: `Waterfall` gains row marks (a line, labels that scroll with their row); `TextView` gains a line colour that is not markup (D58: text from the air is never parsed) |

**As built (2026-12-11).** Where the build differs from or adds to the table above (reported to Gustavo):

| Item | As built |
|---|---|
| Rows | each 8192-point window starts half a window after the last (4096 samples: 11.7 FFTs a second at 48 kHz, 23.4 at 96 kHz); a row each 0.1 s is the peak, bin by bin, of the windows that ended in its hop (one or two), so a 4 ms burst anywhere in a hop reaches its row or the next at 48 and 96 kHz. One FFT a hop (as the table first said) leaves 15 ms of each hop unseen at 96 kHz (the window is 85 ms there) and weights a hop's edges by Hann's ends |
| Level | dBFS as the audio panel (`AudioAnalyzer`): a full-scale sine's bin 0 dB; the floor follows the tone waterfall's own noise (its 20th percentile, slowly), offset by the WF floor slider as the band waterfall's floor sits from the band's noise; the range slider as is |
| Scale | Graphicx `Waterfall::showScale`: 0, 500, 1k, 1.5k ... to the span on the top row (an addition: §6o asked for a scale, the widget had none) |
| Slot | JS8: the period of the first speed enabled in Settings (Normal 15 s, Fast 10 s, Turbo 6 s, Slow 30 s); MTX: no slot lines, no labels, no colours (its decoder gives none); its rows only |
| Sizes | normal view (revised 2026-12-12): the tone waterfall in rows (`tone_rows`; none kept: 16 % of the first room it is given), bar 2 a Graphicx `Splitter` fraction (`split_tone_decoder`, shared with the Tones-off decoder bar); before each frame bar 1's fraction is set from the rows and bar 2's least from the band view's least plus the tone waterfall and audio rows, the layout measured again. `split_tone_band` (one day's fraction) is no longer read. Big panel: kept in rows (`tone_strip_rows`, `tone_big_rows`); what is asked is kept apart from what is shown, so a small window never overwrites the sizes asked for; a drag the least sizes refuse changes nothing |
| Short windows | normal view: the audio panel goes first (as the usual screen), then the band view, tone waterfall and decoder panel to their least (6, 3, 5). Big panel: the tone waterfall gives rows first (to 3), then the strip (to 6), keeping the big view at 14 rows (the dashboard's filters, summary and two charts), then the big view (to 6) |
| Timestamps | rows carry the PC clock (when the hop's last sample went to the speaker); the screen puts them on the corrected clock to place slot lines and labels |

Measured: E87.


**The live constellation (D74).** At the tone waterfall's right end, a square box shows the sound as I/Q dots at one tone, so the eye sees the modulation as well as the frequency.

```mermaid
flowchart LR
  A[the sound being played] --> B[AudioAnalyzer::recent: the last 0.25 s<br/>and its first sample's absolute index]
  B --> C[mix down at the tone<br/>decoder's toneHz, else the strongest peak]
  C --> D[average over one symbol<br/>decoder's baud, else 10 ms]
  D --> E[normalise; keep the last frames as a trail]
  E --> F[Scatter: 'constellation 1000 Hz']
```

| Rule | Value |
|---|---|
| Tone | the decoder's `toneHz` when above 0; else the spectrum's strongest bin between 100 Hz and the span's top; no sound: the box shows nothing |
| Average | one symbol: `rate / baud` samples when the decoder reports a baud, else 10 ms; one dot every half average |
| Phase | `2π f n / rate` with `n` the sample's absolute index (continuous across frames) |
| Scale | dots divided by their mean magnitude; range ±1.6 |
| Trail | the last `kToneIqFrames` (8) frames' dots, one colour |
| Size | `kToneIqColumns` (24) columns after a `kToneIqGap` (1) column gap, the row's height; only when the tone waterfall keeps `kToneIqMinWaterfall` (60) columns beside it |
| Title | `constellation <tone> Hz` |

Measured: E101.

## 6p. The emergency panel (D61)

**In plain words.** In a disaster you want to hear help, not to hunt through menus. The red **EMERGENCY** button,
first on the toolbar (key `E`), turns the screen into one calm panel. It shows a big UTC clock, your locator and
region, and a big REC light. A numbered list holds the emergency and calling frequencies for your region: press
`1`…`9`, or click a row, and the radio goes there in the right mode with the squelch open. Whatever a decoder
reads is shown in big letters. Everything is written down for you, with the UTC time: each tune, each decoded
line, each note (`L`), and each form that arrives over the air. Recording starts by itself. `E` or `Esc` takes you
back to the normal screen, and the recording and the log carry on.

The idea comes from W1HKJ's NBEMS suite (flrig, fldigi, flmsg, flamp), the digital emcomm tools ARRL describes.
TUIRadio takes the receive side: RxID's "what mode is this?" (here AUTO, `A`), everything received saved to disk
(fldigi's `textout.txt`), and flmsg's wrapped forms, found in the text and checked by their checksum.

```mermaid
flowchart LR
  B["EMERGENCY (toolbar, red, key E)"] --> P[the panel takes the body's place]
  P --> R[recording starts; the emergency log opens]
  P --> K["1–9 / click: tune, mode, filter, squelch open"]
  K --> A["A: AUTO picks the decoder"]
  A --> T[decoded text in big letters]
  T --> L[(emergency log, UTC)]
  T --> W{"[WRAP:beg] … [WRAP:end]?"}
  W -->|CRC-16 matches| F[form saved, shown ✔]
  W -->|does not match| X[saved as damaged ✖]
  N["L note · M ICS-213"] --> L
  P -->|"E / Esc"| Back[normal screen; REC and the log go on]
```

```
 EMERGENCY │ Device │ Decoder │ AUTO │ Waterfall │ Tones │ Tune │ …        (the button in the theme's red)
┌ EMERGENCY ───────────────────────────────────────────────────────────────┐
│  14:32:07 UTC (big)          GF49qa · Region 2 (Auto)       ● REC        │
├ Channels: 1–9 or a click ───────────┬ Received (big) ────────────────────┤
│ 1  14.300.000 USB  20 m CoA, MM net │  CQ EMCOMM DE …                    │
│ 2   7.060.000 LSB  40 m CoA         │  PSK31 · 14.300.000 USB            │
│ …                                   ├ Log (UTC) ─────────────────────────┤
│                                     │ 14:31:02 TUNE 14.300.000 USB …     │
├─────────────────────────────────────┴────────────────────────────────────┤
│ 1–9 tune · A what is this? · L note · M ICS-213 · R record · E/Esc back  │
└──────────────────────────────────────────────────────────────────────────┘
```

| Item | Rule |
|---|---|
| Button | the toolbar's first item, `Toolbar::alert("emergency")` (Graphicx): the theme's `bad` colour always, inverted while the panel is shown; key `E`; Tools menu too. The toolbar's other indices follow from named constants (`kToolbarDevice` 1, `kToolbarDecoder` 2, `kToolbarFilters` 8) |
| Panel | replaces the whole body (main area and side bar); the header, dial, toolbar, RDS line and status bar stay. The band strip (spectrum and waterfall, 9 rows) over it, the sound's spectrum in the strip's right quarter, as over every big view; not in windows under 40 rows (`kEmergencyStripMinRows`) or while the ICS-213 is typed. Narrow windows: the channels over the received text and the log |
| Session | opening the panel starts the emergency session; it lasts until the program quits. It hears the decoder whether or not the decoder panel is shown; a tune clears a half-heard block and writes the pending line. Leaving the panel (`E`, `Esc`, the button) changes nothing: frequency, mode, recording and log stay as they are |
| Recording | on opening, the sound (never the baseband) recorder starts if nothing is recording, named as `R` names it, into the Recorder's folder when one was chosen (not the default `.`), else `<Store::directory()>/emergency` (a known, writable place); logged as `REC`; `R` stops it as always; leaving does not |
| Channels | `emergency::channels(region)`: the built-in table filtered by region, in a fixed order (most useful first). `1`…`9` tune the first nine shown; a click (or Enter on the list) tunes any. The receiver's reach decides the order (`emergency::reachableFirst`, between `kMinDialHz` and `Radio::maxFrequency()`): the channels it tunes first, numbered `1`…`9`; the rest at the bottom, dimmed, "(beyond this receiver)", unnumbered; picking one says so and leaves the dial (an IC-7300 stops at 74.8 MHz: 156.800 would have left the dial at its edge, no row marked and a wrong TUNE in the log). The list is made again when the receiver changes |
| Tune | the dial, the mode, the mode's default filter, squelch fully open, DATA off; a running decoder stops unless the channel names one (APRS: AX.25). Not AUTO: most of these channels are voice, and AUTO is `A` away |
| Region | Auto (default) = from the locator: R2 west of 30° W; R1 from 30° W to 60° E, and east of 60° E north of 50° N; else R3 (approximate: borders follow longitude, not countries). No locator = All. The region text is a button: Auto → R1 → R2 → R3 → All, saved as `emergency_region` |
| Big text | the decoder's last lines in Graphicx `BigText` (Font3x5, quadrants: 2 columns and 3 rows a character), wrapped to the panel; `kEmergencyBigLines` rows |
| Log | `<Store::directory()>/emergency/emergency-YYYYMMDD.log` (UTC date), appended and flushed a line at a time: `YYYY-MM-DD HH:MM:SSZ TAG text`, tags `OPEN`, `TUNE`, `RX`, `NOTE`, `FORM`, `ICS213`, `REC`. Received text passes `dec::safeText` (no newlines, no control bytes); an `RX` line holds at most `kEmergencyRxLine` bytes (longer text is cut into lines) |
| Note (`L`) | the existing Log entry (logbook) and, in the session, a `NOTE` line with its text |
| Forms | `emergency::WrapScanner` reads the received text for flmsg's wrap: `[WRAP:beg]`, `[WRAP:lf]` or `[WRAP:crlf]`, `[WRAP:fn NAME]`, the body, `[WRAP:chksum XXXX]`, `[WRAP:end]`. The checksum is CRC-16/MODBUS (init 0xFFFF, reflected polynomial 0xA001, no final XOR, the bytes as unsigned), 4 upper-case hex digits, over the text from `[WRAP:fn ` to just before `[WRAP:chksum ` (flmsg `wrap.cxx`; noise between the line-end marker and `[WRAP:fn ` does not count); on a mismatch, again with every `\r` before `\n` removed (flmsg does the same). The scanner reads the decoder's own bytes (`Radio::takeDecoderText(out, &raw)`: the shown text has `\r` and bad bytes replaced, which would break every CRLF form), in one pass: each `[WRAP:end]` closes the last `[WRAP:beg]` before it, the buffer cut once (hostile text full of markers costs time in proportion to its length). A block without `[WRAP:chksum` or with an empty body is noise, not saved; at most `kMaxFormsPerWindow` (20) are saved per `kFormWindowSeconds` (60), the rest counted in one `FORM` line. A block is saved to `<directory>/emergency/forms/` as `YYYYMMDD-HHMMSS-NAME` (`dec::safeName(NAME)`, `form` when empty; `-damaged` added when the checksum does not match), never over another file. A body starting `[b64:start]` is flmsg's compressed form: saved, marked "compressed (open it in flmsg)". At most `kWrapMaxBytes` (64 KiB) between `[WRAP:beg]` and `[WRAP:end]`; more drops the block |
| ICS-213 (`M`) | a form in the big text's place: Incident, To, From, Subject, Date and Time (filled in, UTC), Message, Approved by, Reply; Save writes `<directory>/emergency/forms/YYYYMMDD-HHMMSS-ICS213.txt` (the labels and values, one a line, the values through `dec::safeText`; the message keeps its line breaks) and logs `ICS213`; Cancel closes it; Esc asks first when anything was typed ("Discard this message?") |
| Keys | only while the panel is shown (else the keys are what they were): `1`…`9` (instead of the mode keys), `M` (instead of Save a memory), `Esc` (back; with the form open, closes the form); always: `E`, `A`, `L`, `R`, the arrows, Space. The panel's actions are registered first, enabled only while it is shown, so their keys win there and pass to the old actions elsewhere |
| Safe defaults | nothing is ever deleted or overwritten; recording and the log need no action; entering and leaving never retune |

**Channels (built in).** Sources: IARU Centres of Activity for emergency traffic (iaru-r1.org, "±20 kHz, not a
channel"), ARRL band plan (146.520, 446.000), 47 CFR 97.401 (5167.5 kHz), NWS (NOAA Weather Radio), ITU/USCG
(maritime, aviation).

| Order | Frequency | Mode | What | Region |
|---|---|---|---|---|
| 1 | 14.300 MHz | USB | 20 m CoA; Maritime Mobile net | all |
| 2 | 7.110 / 7.060 MHz | LSB | 40 m CoA | R1, R3 / R2 |
| 3 | 3.760 / 3.750 / 3.600 MHz | LSB | 80 m CoA | R1 / R2 / R3 |
| 4 | 145.500 / 146.520 MHz | NFM | 2 m FM calling | R1 / R2 |
| 5 | 433.500 MHz / 162.550 MHz | NFM | 70 cm calling / NOAA WX1 | R1 / R2 |
| 6 | 156.800 MHz | NFM | Marine ch 16 | all |
| 7 | 121.500 MHz | AM | Aviation distress | all |
| 8 | 27.065 MHz | AM | CB ch 9 | all |
| 9 | 18.160 MHz | USB | 17 m CoA | all |
| then | 21.360 USB (15 m CoA, all); 7.240, 7.275, 3.985 LSB (R2); 446.000 NFM (R2); NOAA WX2–WX7 162.400, .475, .425, .450, .500, .525 NFM (R2); 144.800 (R1) / 144.390 (R2) NFM APRS (AX.25); 5.1675 USB Alaska (R2); 2.182, 4.125, 6.215, 8.291, 12.290, 16.420 MHz USB maritime distress (all); 446.00625 NFM PMR446 ch 1 (R1); 462.675 NFM GMRS/FRS 20 (R2) |

**Decoders EMCOMM uses, against TUIRadio's.** Have: PSK31/63/125, RTTY 45/50/75, CW, FT8, FT4, JS8, VARA HF,
AX.25/APRS, FreeDV, DSC, NAVTEX, WEFAX, SSTV, Hell. Missing: MT63 (NBEMS's VHF default), Olivia, Contestia,
MFSK, THOR, PSK-R (P51).

| Code | `src/app/Emergency.*` (no drawing: the channel table, the region, CRC-16, `WrapScanner`, `LineGatherer`, the log and form files); `Ui.cpp` (the panel's widgets and layout, the actions; `startRecording()` split out of `toggleRecording()`); Graphicx `Toolbar::alert` |
|---|---|
| Demo | a PSK125 station on 14.300 MHz (its tone 1 kHz up, as a USB operator on the channel hears it): "CQ EMCOMM de TUIRADIO" and a short ICS-213-like file wrapped as flmsg wraps it (`ics213-demo.k2s`); `A` (AUTO) finds it, the panel saves the form ✔ |

**As built (2026-12-12).** Where the build adds to the table above: the received big text is the newest lines that fit, `listening...` before any; the channel list marks the channel the dial is on; a click on a list row tunes it (select or activate); the line under the big text gives the decoder, the dial, the mode and S/N; the toolbar's **Help** button made room for EMERGENCY (Help stays on F1, `h`, `?` and *View ▾*), so the toolbar still fits one row at 160 columns (with it, Quit wrapped onto a second row and the screen below lost a row); the panel's ICS-213 is also in *Tools ▾* (greyed outside the panel). The PSK decoder's dial is the tone's own frequency (DecoderPlan's 1 kHz shift), so a PSK station heard at 1 kHz on 14.300 USB is read at 14.301 after AUTO: the flow is tune, then `A`.

**The strip carries the sound (2026-12-12, D61 revised; 2026-12-17, D72: in every mode).** The band strip (the spectrum's 4 rows: band plan, trace, axis; the band waterfall under them) is the minimal view, and it is the same everywhere: `[ band, 3 parts | sound spectrum, 1 part ]` (`kStripBandParts`, `kStripAudioParts`): over the emergency panel, the flight map, the TV screen, a big picture, the GNSS screen, and the big views (FT8 / FT4 dashboard and map, JS8), Tones on or off. The band view at its least is that strip: the spectrum keeps 4 rows (`kStripSpectrumRows`), the band view 9 (`kMinBandRows` = `kStripRows`), and when the audio panel is not under it (Tones off: a window under `kTodayAudioMinRows`, 18 rows; Tones on: no room for it under the tone waterfall) the sound is on its right. The sound's spectrum is one widget, so it is never drawn twice: the audio panel hides while a strip on the screen carries it. `v` hides the sound everywhere, as before.

```mermaid
flowchart LR
  B{"big view or screen?"} -->|yes| S["strip: [ band 3/4 | sound 1/4 ]; audio panel hidden"]
  B -->|no| R{"audio panel fits under the band view?"}
  R -->|yes| N["band view over it (tone waterfall between, Tones on)"]
  R -->|no| Q["band view: [ band 3/4 | sound 1/4 ]"]
```

| Part | Rows | Holds |
|---|---|---|
| spectrum | 4, never fewer | band plan bar, trace with dB labels, frequency axis |
| band waterfall | the rest (5 in a strip) | the band over time (`Y` hides it: the spectrum takes its rows) |
| sound (right quarter) | the same rows | the audio spectrum, 0 to the filter's edge |

The sound's frequency axis keeps a label every 6 columns at least (`kAudioTickColumns`): in a narrow quarter it shows fewer labels, a divisor of the round divisions so each label stays a multiple of the round step (3.5 kHz in a quarter: `0 … 3.5k`; 6 kHz: `0 2k 4k 6k`). The tone waterfall's scale keeps the full round divisions (`audioSpanTicks`).


**What D75 adds (2026-12-26).** *Channels:* 169.650 MHz pagers (R1, PAGER), 769.24375 MHz 7CALL50 (R2, P25), 155.7525 and
453.2125 MHz VCALL10 / UCALL40 (R2, NFM), 518 kHz NAVTEX, 2187.5 and 8414.5 kHz DSC, 162.000 MHz AIS (all); a channel's
decoder starts with it. *Crisis watch* (the button beside the region): the Observatory's tour (§6r) over the crisis
bands, in this panel; **Pagers, calls, alarms** shows what was heard, urgent in red, and the networks' line says how many
mobile, TETRA, P25 and DMR networks are on the air (none left is news in itself). While a session is open each alert is
written to the emergency log: **pager texts can hold personal details, and the log is a file on this computer** (mode
0600, never sent). The tour mutes the receiver, so the recording is silent meanwhile: said, and logged (`WATCH`). A tune,
a decoder or a note works as before; tuning pauses the watch.


Measured: E90.

## 6q. GNSS: GPS L1 C/A positioning (D62–D67)

**In plain words.** Every GPS satellite sends on the same frequency, 1575.42 MHz. Each one repeats its own
1023-chip pattern (its C/A code) every millisecond, and over it a slow 50 bit/s message that says where the
satellite is and what time it is. The signal arrives about 20 dB *below* the noise. You find it only by
multiplying the samples by the right code, at the right delay and the right Doppler shift, and adding up.
TUIRadio's receiver does this in five steps, all in its own C++11 code (`libtuiradio-gnss`, `src/gnss/`):

1. **Search** (acquisition): for each satellite, every code delay at once through FFTs, one Doppler bin after
   another; several milliseconds are added together so weak satellites stand out.
2. **Follow** (tracking): a delay-locked loop keeps the code aligned to a few metres; a frequency-locked loop
   pulls the carrier in, then a phase-locked loop holds it; lock detectors and C/N0 say how well.
3. **Read** (navigation data): find the 20 ms bit edges and the 6 s subframes, check the parity, decode the
   orbit (ephemeris), the clock, the ionosphere model and UTC.
4. **Measure** (pseudoranges): the time each signal left its satellite, against the receiver's own clock, is a
   distance plus the receiver's unknown clock offset.
5. **Solve** (PVT): with four or more satellites, weighted least squares gives position, velocity and time; DOP
   says how good the geometry is, the residuals say how good the measurements are.

GNSS is one more decoder kind (`--decoder gnss`, the decoder menu's *GNSS*). Like ADS-B it takes the main area:
sky plot, C/N0 bars, satellite table, acquisition heatmap, tracking scopes, position panel, position scatter
with accuracy circles, and the map. **P** gives the usual screen back.

### 6q.1 Hardware

| Receiver | GNSS | Rate | Bias-tee |
|---|---|---|---|
| RTL-SDR R820T / R820T2 / R828D (Blog V3, V4) | **yes** | 2.048 MS/s | `setBiasTee` (Blog V3/V4; other sticks have none) |
| RTL-SDR E4000 | **yes** (its gap, 1.1–1.25 GHz, is below L1) | 2.048 MS/s | none |
| RTL-SDR FC0012 / FC0013 | **no**: the tuner stops near 1.1 GHz | — | — |
| HackRF One | **yes** | 2.048 MS/s (its baseband filter 1.75 MHz) | antenna port 3.3 V (`setAntennaPower`) |
| MSi2500 / MSi001 | **yes** (L band, to 2 GHz) | 2.048 MS/s | **none**: power the antenna yourself (an inline bias-tee) |
| rtl_tcp / TUIRadio server | if the far stick reaches L1 | 2.048 MS/s | rtl_tcp command `0x0e` |
| SDRconnect (SDRplay RSP) | if the RSP reaches L1 | 2.048 MS/s | not forwarded |
| ICOM transceivers | **no**: their top is 74.8 / 470 MHz | — | — |
| IQ file (`--file`) | **yes**, if recorded at 1575.42 MHz, 2.048 MS/s | the file's | — |

A receiver whose top frequency (with its converter) is below 1575.42 MHz refuses GNSS, saying so: *"GNSS
cannot start on RTL-SDR …: it tunes up to 1100.00 MHz and the signal is on 1575.42 MHz."* (R6q.13). The
GPS signal needs an **active antenna** (an LNA in the antenna, powered up the coax) for any real use: the
bias-tee (antenna power) stays **off unless asked** (D63): the header's **Bias-tee** toggle or `--bias-tee`
switch it on; the state from before GNSS is put back when it stops.

### 6q.2 Scope of this step (D62)

| Signal | Here | Why |
|---|---|---|
| GPS L1 C/A, PRN 1–32, LNAV | **yes**: acquired, tracked, decoded, in the fix | the task |
| QZSS L1 C/A, PRN 193–202 | **yes**, ranging | same code family and LNAV format; visible in Asia-Pacific only |
| SBAS L1, PRN 120–158 | **acquired, tracked, shown**; corrections not applied (P54) | same codes; its 250 sps rate-½ FEC messages are another decoder |
| Galileo E1 | later (P53) | BOC(1,1) needs ≥ 4 MS/s, 4 ms codes with a secondary code, I/NAV with Viterbi FEC |
| GLONASS L1OF | later (P55) | FDMA 1598–1606 MHz (outside a 2.048 MS/s window at L1), PZ-90, its own message |

### 6q.3 Signal chain

```mermaid
flowchart LR
  SDR["SDR at 1575.42 MHz\n2.048 MS/s\n(bias-tee if asked)"] --> CF["ChannelFeed (D50)\nstraight through:\nthe stick's own rate"]
  CF --> CLEAN["hostile samples → 0\n(D31)"]
  CLEAN --> EXC["Excision (R6q.12)\nWOLA FFT, carriers and\nspurs cut, 1 ms delay"]
  EXC --> TRK["Tracking channels ×12\nE/P/L correlators\nDLL + FLL → PLL\nlock, C/N0"]
  EXC --> SNAP1["1 ms snapshots\n(K blocks)"]
  SNAP1 --> ACQ["Acquisition worker\nFFT code search ×\n500 Hz Doppler bins\nGamma threshold\n+ squared-signal refine"]
  ACQ -- "PRN, code phase,\nDoppler" --> TRK
  TRK -- "prompt I (1 ms)" --> NAV["LNAV\nbit sync, preamble,\nparity, subframes"]
  NAV --> EPH["ephemeris, almanac,\nKlobuchar, UTC\n(range-checked)"]
  TRK -- "code phase,\ncarrier phase" --> MEAS["Hatch-smoothed\npseudoranges,\ncarrier range rate\nevery 100 ms"]
  EPH --> MEAS
  MEAS --> PVT["weighted LSQ PVT\niono + tropo\nchi-square RAIM\nDOP, CEP, 2DRMS"]
  PVT --> VIEW["immutable View\n(the screen)"]
  PVT --> OUT["NMEA (PTY / TCP)\nlocator (opt-in)"]
  EPH --> STORE["gnss.ini: almanac,\nephemeris, last fix,\ndrift per stick"]
  STORE -. "warm / hot start" .-> ACQ
```

```mermaid
stateDiagram-v2
  [*] --> Search
  Search --> PullIn: Gamma test passed
  PullIn --> Track: 5 ms FLL for 300 ms, PLL holding
  Track --> BitSync: one 20 ms edge bin ≥ 20 and ≥ 3× the next, within 6 s
  BitSync --> Frame: a preamble whose 10 words all pass parity
  Frame --> Ephemeris: subframes 1, 2, 3 with one IODE
  Ephemeris --> Used: in the fix (above the mask, not dropped by RAIM)
  Used --> Ephemeris: dropped by RAIM / below the mask
  Track --> Search: lock < 0.2 or C/N0 < 25 dB-Hz for 1 s
  BitSync --> Search
  Frame --> Search
  Ephemeris --> Search
```

Threads (D65): the decoder thread (D18) cleans, excises and tracks every channel and runs the 100 ms PVT
epoch; an acquisition worker searches when asked (a condition variable, no polling) and hands results back
through a mutex-guarded queue; the screen reads only the immutable View the decoder publishes (four a
second). NMEA's listener thread waits in `poll()` on its socket and a wake pipe.

### 6q.4 Exact rules

**R6q.1 Input.** `iqInput(1575.42 MHz, 1.7 MHz, 2.048 MS/s, 20480, dcInside = true)`. The band is 1.7 MHz,
not the code's ±1.023 MHz main lobe, so that band × `kInputGuard` (1.15) ≤ 2.048 MS/s and the stick's own
2.048 MS/s passes the ChannelFeed without resampling (it costs about 0.3 dB of correlation). The receiver runs
at exactly 2.048 MS/s (2048 samples a millisecond, radix-2 FFTs, D5); any other rate stops it with the status
*"GNSS needs exactly 2.048 MS/s"*. Starting GNSS tunes the dial to 1575.42 MHz.

**R6q.2 Codes.** C/A Gold codes from G1 = 1 + x³ + x¹⁰ and G2 = 1 + x² + x³ + x⁶ + x⁸ + x⁹ + x¹⁰ with the
IS-GPS-200 phase taps for PRN 1–32, the G2 delays of IS-GPS-200 / ICD-QZSS for PRN 193–202 and of the SBAS
standard (RTCA DO-229) for PRN 120–158.

**R6q.3 Acquisition.** For each Doppler bin f (every 500 Hz, the grid aligned to multiples of 500 Hz so a
satellite never falls between two bins' alias): the K 1-ms blocks are mixed by −f, multiplied in the frequency
domain by the conjugate of the code's FFT, back-transformed, |·|² summed over K. Default K = 10; *Deep search*
K = 40. Detection: the peak ÷ the mean of the grid against the Gamma(K) threshold for a false-alarm
probability of 10⁻⁴ per search (`kDefaultPfa`). A found satellite's Doppler is then refined: the K blocks with
the code wiped off are squared (removing the 50 bit/s BPSK) and searched coherently at 2f over ±240 Hz in 4 Hz
steps, the peak interpolated by a parabola; measured error 1.5 Hz median at 45 dB-Hz, 4.4 Hz median / 13 Hz
p90 at 36 dB-Hz (K = 10). Window: ±10 kHz by default; ±80 kHz for the first satellite on an unknown clock;
±1.5 kHz around the predicted Doppler on a warm start (D64). Satellites already in a channel are not searched.

**R6q.4 Tracking.** Early, prompt and late at ±0.5 chip, every loop updated each millisecond. DLL: normalised
early-minus-late envelope, first order, 2 Hz, carrier aided. Carrier, three stages: (1) an optional 1 ms FLL
pull-in (`pullInMs`, default 0: off); (2) a second-order FLL at 2 Hz on 5 ms sums (cross × dot of consecutive
sums) for 300 ms, its integrator reset at its start; (3) a third-order PLL (Costas atan(Q/I)) at 15 Hz from
then on, no FLL assist. Lock: the PLL's cos 2Δφ estimate on 10 ms coherent sums aligned to the bit edges,
smoothed, over 200 ms; ≥ 0.5 locked, < 0.2 lost. C/N0 by the moments method (M2M4) over 200 ms. A channel
with C/N0 below 25 dB-Hz or out of lock for 1 s (after a 1 s grace) returns to Search. A gap in the input
(dropped decoder blocks, counted) advances code and carrier by the predicted rates and bumps the channel's
continuity counter (R6q.6).

**R6q.5 Navigation data.** Bit sync: a 20-bin histogram of prompt sign changes, accepted when the best bin has
at least 20 changes and three times the second, within 6 s. Words: 30 bits, parity per IS-GPS-200 §20.3.5.2
(D29*, D30* from the previous word). Inverting every bit, D29* and D30* included, gives the same data and the
same parity, so no polarity search is needed (the PLL's half-cycle ambiguity is harmless). Frame: a preamble
10001011 whose subframe's ten words all pass parity. TOW from the HOW; subframes 1–3 give the ephemeris and
clock (IODC's low byte = IODE of subframes 2 and 3); subframe 4 page 18 the Klobuchar α/β and UTC; subframes 4
and 5 the almanac. 10-bit weeks are read into the era around week 2560 (2019-04 to 2038-11). Every field is
checked against its legal range before use; a subframe out of range is dropped and counted (D31).

**R6q.6 Measurements.** Transmit time t_tx = TOW of the next subframe − 6 s + bits since it × 20 ms + whole
milliseconds + code phase / 1.023 Mcps. The receiver's time starts as the first satellite's t_tx + 75 ms and is
steered by the solved clock bias when it passes 1 ms. Pseudorange ρ = c · (t_rx − t_tx), Hatch-smoothed with
the carrier phase over 100 epochs (10 s); the smoothing restarts when code and carrier disagree by more than
50 m or the channel's continuity counter changed. Range rate from the carrier-phase change between epochs.
The receiver's clock offset is first learnt only from a channel in bit sync (a false acquisition never gets
there, so it cannot steer every later search).

**R6q.7 Corrections.** Satellite position from the broadcast ephemeris (IS-GPS-200 Table 20-IV, Kepler solved to
1e-12), Earth rotation over the signal's flight; satellite clock af0 + af1·Δt + af2·Δt² + relativistic
F·e·√A·sin E − T_GD; Klobuchar ionosphere (IS-GPS-200 Figure 20-4); troposphere 2.47 m / (sin el + 0.0121)
scaled by exp(−h / 8.5 km).

**R6q.8 PVT.** At least four satellites with ephemeris above the elevation mask (default 10°; any elevation
while no fix exists). Weight w = sin²(el) · 10^((C/N0 − 45) / 10), clamped to [0.05, 1]. Gauss–Newton from the
last fix (else the Earth's centre), at most 10 iterations, stops under 1 mm. Velocity and clock drift from the
range rates. DOP from (HᵀH)⁻¹ in east-north-up. σ from the weighted residuals (5 m with no redundancy).
CEP ≈ 0.59 · (σ_E + σ_N), 2DRMS = 2 · √(σ_E² + σ_N²), from the covariance (approximate, said so). Integrity
(RAIM-lite): with five or more satellites, Σ w·r² / σ₀² (σ₀ = 5 m, `priorSigma`) is tested against the
chi-square limit for n − 4 degrees of freedom (Wilson–Hilferty, z = 3.09: 10⁻³ false alarms); on failure the
satellite with the largest √w·|r| is dropped and the fix solved again, at most twice. A fix is published only
if it converged, PDOP ≤ 20 and the height is between −500 m and 20 km (D66).

**R6q.9 Starts.** Cold: no data; PRNs searched in sequence. Warm: almanac younger than 7 days, last fix and the
stick's drift known: satellites predicted above −5° are searched first, ±1.5 kHz around their predicted
Doppler (every third pass also the others). Hot: ephemeris younger than 4 h as well: the fix follows as soon as
each satellite's TOW is read. All of it in `<config>/gnss.ini` (`Store::writeConfigFile`, 0600, write-then-rename,
D13), saved every 30 s while there is something worth keeping and when GNSS stops; read as hostile text (D31):
every field bounded by the message's own field ranges, NaN-safe. The drift is kept per receiver
(`Source::deviceId`): another stick starts with an unknown clock.

**R6q.10 Outputs.** NMEA 0183 GGA, RMC, GSA, GSV, VTG and ZDA once a second of the receiver's samples, talker
GP, with checksums, to a pseudo-terminal (`--gnss-nmea pty`: its `/dev` path is printed; nobody reading
drops the old sentences) or a TCP listener (`--gnss-nmea tcp:PORT` on 127.0.0.1, `tcp:ADDRESS:PORT` on another
address by choice; at most 4 clients; nothing read from them; a client that does not keep up is dropped).
*Use the GNSS fix as my position* (or `--gnss-set-locator`, the first fix) puts the fix's 6-character locator
into the station's locator: the map centre, distances and reports (D66). Headless (`--headless N --decoder
gnss`) does the same: events printed, NMEA, gnss.ini, the locator.

**R6q.11 Recording.** The receiver's raw IQ, as the baseband recorder already writes it (`.cu8`: the Recorder's
*Baseband (IQ .cu8)*, or *Save IQ*), holds a GNSS session at 2.048 MS/s; `--file NAME --center 1575.42M --rate 2048000
--decoder gnss` plays it back through the whole chain (E95).

**R6q.12 Interference.** Before acquisition and tracking, narrowband interference is cut (`gnss::Excision`):
frames of 2048 samples, half overlapping, sqrt-Hann windowed (the two windows sum to exactly 1); the power
spectrum averaged over about 32 frames; bins more than 10 dB over the median, ±2 bins, are zeroed (at most 10 %
of the bins, the strongest); inverse FFT, overlap-add. The output lags the input by exactly 2048 samples
(1 ms); the Receiver dates its samples that much earlier, so time and position are unchanged (E96). A C/A
code has spectral lines every 1 kHz, so one carrier at the noise's level otherwise correlates with every PRN
and gives a dozen false channels (the demo's stations near L1 did, E96); GPS itself is ~20 dB under the noise
and never stands out. The header shows *interference cut: N bins (X dB)*.

**R6q.13 Refusal.** A decoder whose input has a fixed channel above what the receiver tunes (`dialTop()`:
the source's top plus a converter) is refused with both frequencies named (D49's refusal path: the decoder
off, the reason in the snapshot, the rate untouched).

**R6q.14 DC blocker.** Before the excision, the front end's DC offset is removed by a one-pole high-pass
(time constant `kDcSeconds` = 10 ms, corner ≈ 16 Hz; `ReceiverOptions::dcBlock`, on). A zero-IF receiver's DC
spike (the HackRF's: 2–3 LSB, E98) correlates with every C/A code through the code's 1 kHz spectral lines, and
would otherwise show as a satellite on every PRN; the GPS signal, spread over 2 MHz, loses ≈ 10⁻⁵ of its power.

**R6q.15 HackRF gain for GPS.** When GNSS starts on a HackRF, its gain stages are set for a weak signal: RF
amplifier on (+14 dB, a lower noise figure), LNA 32 dB, VGA 50 dB (measured, E98: noise ≈ 7.5 LSB rms, no
clipping; at the default LNA 16 / VGA 24 the noise is under 1 LSB and the 8-bit converter loses the weak
signal). The previous stages (or auto gain) come back when GNSS stops; a change made during GNSS stands until
then. Other receivers are left as they are (not measured).

**R6q.16 Long searches.** (a) *Threshold*: the Gamma(K) tail is computed in log space (series below K + 1, a
continued fraction above), so a search of K in the thousands has a right threshold (K = 1000, 327 680 cells,
pfa 10⁻⁴: 1.208; the earlier direct sum underflowed to 1.000 and found every PRN). (b) *Code drift*: the
sample clock and the mixer share one crystal, so at Doppler f the code peak slides by f / L1 × n samples per
1 ms block; block k is moved back by round(k × that) before it is added (at −28 kHz over 1.5 s: 3 of 4
satellites at 25 dB-Hz found, 0 of 4 without). (c) *Per-row CFAR*: each Doppler row's peak is compared with
that row's own mean over all code phases, not the grid's: a narrowband leftover (a spur under the excision's
10 dB) correlates with a code at every lag alike and raises one row's floor, while a satellite is one lag.
(d) *Reference floor*: real noise is not white over seconds (the HackRF's: bursts, slow gain wander), and over
4 s it put all 42 PRNs at 1.14–1.18 against a white-noise threshold of 1.101, with per-row CFAR too (E98). So
the same samples are also searched with Gold codes of the same family that no system sends (`kReferenceFirst`
1001…1008: G2 delays 3, 10, 20, 30, 40, 50, 60, 70, in none of GPS / SBAS / QZSS's tables; |R| ≤ 65 of 1023
against every GPS code, checked by test). A satellite counts only if its excess over the threshold, (m − 1) /
(thr − 1), is at least `kReferenceMargin` (1.5) times the highest of the last `kReferenceKeep` (4) reference
codes'. On E98's recording the reference codes reached 1.157: all 42 "finds" were noise, and are refused. The
receiver applies it in Deep search (each round of searches starts with one reference code); `gnss-probe scan`
always (`--references N`, default 4).

**R6q.17 Weak search (Deep search).** *Deep search* switches acquisition to `Acquisition::deepSearch`: T_c =
10 ms coherent × up to `weakMs` (1000) ms. The 1 ms correlations of each 500 Hz row (code drift applied) are
added coherently over each 10 ms block at sub-bins every 1 / (2 T_c) = 50 Hz across ±250 Hz; two sets are
kept, the even and the odd 10 ms blocks, because a 50 bit/s bit edge falls in the same half of every 20 ms (one
set is always clean); each set's |·|² is summed non-coherently and the better set is the result. Detection as
R6q.16 (c), with K = weakMs / 20 and twice the cells. The Doppler window is what R6q.3 / D64 give; a wide
window costs time (±80 kHz is about 10 s per PRN on one core), a narrow one (±1.5 kHz, a known clock) 0.2 s.
Since a second of sky costs a second of waiting but a search costs only CPU, one Deep search collection is
searched for as many PRNs as there are free channels, plus the round's reference code (normal searches stay one
PRN per collection). Only narrow windows (a predicted Doppler) are batched: on a wide one a PRN goes alone,
since a find applied minutes after its samples would have a stale Doppler and code phase. A running search
gives up when the receiver stops (`Acquisition::setCancel`; a stop took 15 s before, 0.01 s now). At 23 dB-Hz this took 8 of 8 satellites in 7.6 s where one PRN per second held 2 in 30 s
(E99).

**R6q.18 Weak tracking.** A channel started from Deep search (`Channel::start(…, weak = true)`) never needs
the carrier's phase, which a weak signal cannot give:
- From the start a **first-order FLL** (`weakFllHz` 1 Hz; gain 4 Bₙ;
  no rate integrator to wander on a noisy discriminator; a ground receiver's Doppler rate, < 1 Hz/s, leaves
  < 0.1 Hz) on 5 ms sums, then on 10 ms sums aligned to the bits' halves once bit sync is known; the
  discriminator is atan(cross / dot) of two consecutive sums, blind to a bit flip between them.
- A **non-coherent DLL** (`weakDllHz` 0.5 Hz, (|E| − |L|) / (|E| + |L|)) on the same sums, carrier-aided.
- **Energy bit sync**: for each of the 20 possible bit starts, |sum of 20 ms|² is added over `weakBitSyncMs`
  (6 s); the start with the most energy (≥ `weakBitSyncRatio` 1.1 × the median) is the bit edge (a window
  holding no edge adds up coherently). No phase lock is needed.
- **Differential bits**: a bit is told by whether it flipped (the sign of the dot of two 20 ms sums); LNAV
  parity does not mind the polarity, so the subframes decode as R6q.5.
- **C/N0** by moments (M2M4) on the 5 / 10 ms sums; **lost** below `weakLossCn0` (16 dB-Hz) for `weakLossMs`
  (3 s), after `kWeakGraceMs` (5 s) for the estimate to settle.
- Its pseudo-range counts (`Channel::usable()`) once past bit sync with C/N0 over the loss level, unsmoothed
  (no carrier phase to smooth with); the range rate comes from the FLL's frequency. A gap in the input
  clears the weak sums and bit sync (no sum spans a gap). A find starts a weak channel only if its search
  was a Deep search (the flag travels with the result, not the current setting).

Measured on the simulator (E99): held at 20, 22 and 27 dB-Hz (code ≤ 0.075 chip, Doppler ≤ 4.2 Hz after 20 s),
subframes read at 27 dB-Hz; a channel on an absent satellite is dropped in 10 s. The phase-locked loops of
R6q.4 stay for channels from the normal search.

**R6q.19 Fix without the navigation message (coarse time).** (`gnss/CoarseTime.h`, `gnss/Rinex.h`.)
- *When*: an epoch with fewer than four satellites whose transmit time was read from the message, but five or
  more tracked (phase locked, or weak past bit sync) with a usable orbit, a time (the computer's clock, or a
  fix) and a rough place (the last fix from `gnss.ini`, else the station's locator).
- *Orbits*: what `gnss.ini` keeps, and `--gnss-ephemeris FILE`: a RINEX 2.xx (type N) or 3.xx (N, system G,
  J or M) navigation file. It is untrusted input: at most `kRinexMaxBytes` (8 MiB), `kRinexMaxLines`
  (162 000) lines of at most 256 printable characters, `kRinexMaxRecords` (20 000) records, a version of 1–9;
  a line cut short is refused (never read as zeros); every number parses whole and is finite; every
  orbit passes the store's range check (`ephemerisPlausible`, R6q.8's ranges); a bad record is skipped, never
  half used. GPS and QZSS (J01 = PRN 193) records are read, others skipped. For each PRN the healthy orbit
  whose toe is nearest to now, within 4 hours, replaces the stored one.
- *Solve* (van Diggelen, *A-GPS*, 2009): each code phase gives the transmit time modulo 1 ms; the strongest
  satellite takes the value nearest its predicted transmit time, every other one keeps the predicted
  difference to it (right while the place is within 150 km); then least squares on five unknowns: x, y, z,
  the clock bias and the time error, whose column is each satellite's range rate. Accepted when it converges
  with a height of −1 to 20 km, within 150 km of the guess, a time error under 120 s, and (six or more
  satellites) residuals under 300 m; else not shown. No ionosphere or troposphere: ~10–20 m vertical.
- *Shown* as "3D fix (coarse time: codes and stored orbits)" in the screen's header until a normal fix takes
  over. NMEA is unchanged (GGA quality 1, GSA 3D).
- Measured (E99): 5 satellites, clock 45 s off, guess 60 km away: 0.6 m horizontal, 8.8 m vertical, time
  within 1.1 ms; a guess 500 km away is refused; end to end at 23 dB-Hz (no message read): a fix in 7.6 s,
  within 10 m horizontally.

**R6q.20 Settings > Decoder: gnss** (D70). While GNSS runs, the Settings panel's decoder section holds every
GNSS option, the command line's included, so nothing needs a restart from a terminal:

| Field | Values | Command line | Saved | Changed while GNSS runs |
|---|---|---|---|---|
| Deep search (weak) | Auto / On / Off | — | `dec_gnss_deep` | at once (R6q.17) |
| NMEA output | `pty`, `tcp:PORT`, `tcp:ADDRESS:PORT`; empty = none | `--gnss-nmea` | `dec_gnss_nmea` | on **Apply GNSS**: the open output closed, the new one opened and said; a target `parseNmeaTarget` refuses is said and nothing opens |
| RINEX orbits | a path; empty = none | `--gnss-ephemeris` | `dec_gnss_eph` | on **Apply GNSS**: read with R6q.19's caps; its orbits merged per PRN into what the receiver knows, the receiver restarted hot; what was found or why not, said |
| Fix as locator | Auto / On / Off (Auto = the command line's flag) | `--gnss-set-locator` | `dec_gnss_setloc` | from the next fix |
| Antenna power | a check (the bias-tee) | `--bias-tee` | never (D63) | **on only after a confirmation** that says what it does (below); off at once; put back when GNSS stops (D63) |
| Use the fix | a button | — | — | the *Use the GNSS fix as my position* action: the fix's locator becomes the station's now |

Under the fields, always shown: the **antenna power warning** — *"Antenna power (the bias-tee) puts 3.3–5 V DC on the antenna
connector. Only for an active GPS antenna or an amplifier built to be fed through the coax: it can damage one
that is not, and a DC-short antenna (loop, folded dipole, grounded whip) takes it straight. Put back as it
was when GNSS stops."* — and the **rough place** coarse time uses (R6q.19): *"Rough place: locator XX (Setup or --locator)"*,
or *"No rough place: set your locator (Setup) for coarse time"*. Turning the power on asks "Antenna power" with
the same warning, *Power on* / *Keep off*; *Keep off* (or Esc) leaves it off. A receiver without a bias-tee says so.
The same question guards the other two switches (D71): the GNSS header's **Bias-tee** toggle and the Source
section's **Bias T** (outside GNSS without the *put back* sentence); each stays off until *Power on*.

*Apply GNSS:* a text field reports every key typed, so typing only saves; the button applies the NMEA output
and the orbit file if they differ from what the running GNSS uses (a partial port such as `tcp:1` or a partial
path is never opened). The choices apply at once.

```mermaid
flowchart LR
  T["Antenna power\nchecked"] --> Q{"confirm:\nwarning +\nTurn it on?"}
  Q -->|Keep off / Esc| OFF["stays off"]
  Q -->|Power on| R{"GNSS still\nrunning?"}
  R -->|no| OFF
  R -->|yes| ON["bias-tee on\n(put back at the stop, D63)"]
  U["Antenna power\nunchecked"] --> OFF2["off at once"]
```

*Precedence:* a value given on the command line is the run's value and the field shows it; editing the field
replaces it for the rest of the run and is saved (the command line wins again at the next start, if given).
Saved values are untrusted text (D31): the NMEA target goes through `parseNmeaTarget`, the orbit file through
`readRinexFile` (opened without blocking, refused unless a regular file, checked on the open file: a FIFO or a
device would block the interface) and `parseRinexNav` (8 MiB, R6q.19), each time it is used.

### 6q.5 The screen (D65)

All Graphicx widgets (D30, `make check-no-render`), in `app::GnssPanel`:

```
╭─ GNSS ───────────────────────────────────────────────────────────────────────────────────────────────╮
│ 3D fix, 8 satellites | 12 tracked | searching PRN 21 | hot start | 214 subframes | interference cut… │  header
│╭ Sky ────────────╮╭ C/N0 dB-Hz ───────────────────────╮╭ Position ───────────────────────────────╮│
││ PolarPlot: rings ││ BarChart, a colour per state,     ││ Fix, Latitude, Longitude, Height,       ││
││ 30°/60°, 10° mask││ ┈ line at 35 dB-Hz                ││ Locator, Speed, Heading, DOP (H V P T G),││
││ ● used ● data    │╰───────────────────────────────────╯│ Accuracy (CEP, 2DRMS, σ), UTC, GPS time, ││
││ ○ predicted      │╭ Satellites (Table) ───────────────╮│ TTFF, Clock (the stick's ppm)            ││
││ a click selects  ││ PRN State C/N0 El Az Doppler Code ││ [Use as my position] [ ] Deep search     ││
│╰──────────────────╯│ Lock Resid  (a click selects)     │╰──────────────────────────────────────────╯│
│╭ Acquisition ─────╮╭ Scopes ──────────────────╮╭ Fixes ──────╮ WorldView: the fix, its trail        │
││ Heatmap code ×   ││ prompt I/Q Scatter, E/P/L ││ Scatter E/N, │ (15 min), centred on the first fix   │
││ Doppler (24 rows)││ bars, DLL Sparkline       ││ CEP + 2DRMS  │                                      │
│╰──────────────────╯╰───────────────────────────╯╰──────────────╯                                      │
╰──────────────────────────────────────────────────────────────────────────────────────────────────────╯
```

Below 140 columns the parts are `Tabs`: *Sky* (sky, C/N0), *Signals* (table, heatmap, scopes), *Position*
(position panel, scatter), *Map*. **p** toggles the radio's view; the spectrum stays as a strip above.
Colours by state: used = good, frame / ephemeris = accent, tracking = text, searching / pull-in = warn,
predicted = dim. Graphicx gained a general `PolarPlot`, a colour per `BarChart` bar plus a reference line, and
circles in `Scatter` (§9).

### 6q.6 Limits (stated, P53–P56)

Measured on the simulator (E92–E94): acquisition 50 % detection at about 36 dB-Hz (K = 10) and 32.5 dB-Hz
(Deep search, K = 40); tracking from a start within 15 Hz holds down to 30–32 dB-Hz (32: 10/10, 30: 6/10;
from 40 Hz off, 34 dB-Hz 6/10); data needs about 30 dB-Hz. A real outdoor sky with an active antenna gives
40–50 dB-Hz; indoors and with a passive antenna it mostly will not work. Cold start 21 s on the simulator (a
frame every 30 s; the first subframe 1–3 decides); hot start 9.6 s. Single frequency, code only (Hatch
smoothed), no SBAS corrections: about 3–5 m horizontal (95 %) expected under open sky; sub-metre on the
simulator, which has no multipath. Pedestrian and car dynamics (the 15 Hz PLL). GPS and QZSS in the fix only.
**Not yet measured on a real antenna** (P56; E97–E98: a VHF/UHF antenna indoors shows no satellite above ≈ 19 dB-Hz). Measured: E92–E96, E99. The throughput is about 1.6× real time on one core of an Apple
M-class CPU (the simulator included).

### 6q.7 Weak signals (D69, R6q.14–R6q.19)

**In plain words.** A GPS satellite is about 20 dB under the noise even in the open; behind a wall, through an
antenna not made for 1575 MHz, it can be 20 dB weaker still. The receiver can listen longer to pull it out:
add up more milliseconds before deciding, follow it with slower, quieter loops, and work out the position
without waiting 30 s for each satellite's orbit, taking the orbits from a file. Each step is tried first
offline on a recording (`bin/gnss-probe`) and proven on the simulator.

```mermaid
flowchart LR
  IQ["IQ 2.048 MS/s"] --> DC["DC blocker\nR6q.14"] --> EX["interference cut\nR6q.12"]
  EX --> ACQ["acquisition\nR6q.3 / R6q.16"]
  EX --> WACQ["Deep search: 10 ms coherent ×\nup to 1 s, two bit sets\nR6q.17"]
  ACQ --> TRK["tracking\nR6q.4 / R6q.18"]
  WACQ --> TRK
  TRK --> NAV["read the message\n(~30 dB-Hz)"] --> PVT["fix\nR6q.9"]
  TRK --> CT["coarse time fix:\ncode phases + orbits from a file\nR6q.19"]
  F["--gnss-ephemeris FILE\n(RINEX nav)"] --> CT
```

| Simulator (E99) | Before | With Deep search (R6q.16–R6q.19) |
|---|---|---|
| Find | 36 dB-Hz at 50 % (K = 10), 32.5 (K = 40) | 21 dB-Hz found (10 ms × 2 s); 23 dB-Hz: 8 of 8 (1 s) |
| Keep | 30–32 dB-Hz (phase lock) | 20, 22, 27 dB-Hz held (frequency lock) |
| Read the message | ~30 dB-Hz | 27 dB-Hz (differential bits) |
| Fix | needs the message: none at 27 dB-Hz in 30 s | 27 dB-Hz: 7.6 s; 23 dB-Hz (coarse time): 7.6 s; within 10 m H |

```mermaid
flowchart TB
  S["same samples, 1 s"] --> P["search PRN a, b, c …"]
  S --> R["search a code nobody sends
(the noise floor)"]
  P --> D{"excess ≥ 1.5 × the floor's
and over Gamma(K)?"}
  R --> D
  D -->|yes| W["weak channel: FLL + DLL
energy bit sync, differential bits"]
  D -->|no| N["not found; next round"]
  W --> C{"4 transmit times read?"}
  C -->|yes| F["normal fix (R6q.9)"]
  C -->|no, ≥ 5 tracked + orbits| CT["coarse-time fix (R6q.19)"]
```

**The probe.** `bin/gnss-probe record FILE S [--amp --lna --vga]` records a HackRF on L1 (antenna power off
unless `--antenna-power`); `scan FILE [--ms K] [--coherent 10] [--references N]` searches every GPS and QZSS PRN
over ±40 kHz the way the receiver does (DC blocker, excision, drift, per-row CFAR, the reference floor) and
prints each PRN's margin and C/N0, or the weakest C/N0 that search could have found; `simulate FILE S CN0`
writes a simulated sky to check it, and its orbits to FILE.nav (RINEX 3) for `--gnss-ephemeris`.

**Limits.** The HackRF's crystal (±20 ppm, no TCXO) is the floor of long coherent integration (its drift over
10 ms is a few Hz, inside one 50 Hz sub-bin; 20 ms would not be); an external 10 MHz reference on CLKIN raises
it. A wide Doppler window makes Deep search slow (R6q.17). Coarse time needs orbits from outside: TUIRadio
does not download them (TLS would be a dependency, D62).

## 6r. The Observatory (D75–D77)

**In plain words.** One receiver cannot hear everything at once, but it can look at one band after another. The
Observatory does that by itself: some seconds of FM, the emergency services, the pagers, the mobile networks, aircraft,
Bluetooth, satellites, and round again. One screen keeps what was found: who sends, on what frequency, how strong, how
long ago. It is a way to see at a glance which networks are alive, which matters most when some of them are not. The
**Observatory** button (key `u`) opens it; `u` or `Esc` closes it and gives the radio back as it was.

The idea, the arrangement of the screen and the methods of four decoders come from
[esp32-space-observatory](https://github.com/Keven-Crick/esp32-space-observatory) by Keven Crick (GPL-3.0-only). That
project uses an ESP32 as its radio, C and Python programs and a web page; here it is C++11 in one program, on any
receiver TUIRadio has. The files that follow its code keep its licence (GPL-3.0-only), so the program as a whole is under
GPL version 3.

```mermaid
flowchart LR
  UI["Ui: each frame"] -->|spectrum| OBS["Observatory<br/>bands, tour"]
  OBS -->|"order: tune, decoder"| RADIO[Radio]
  RADIO -->|"signalViews()"| BOOK["SignalBook<br/>cells, pages, calls, makers"]
  BOOK -->|"heard, clock error"| OBS
  SKY["SkyModel<br/>orbits, who is up"] --> PANEL
  OBS --> PANEL[ObservatoryPanel]
  BOOK --> PANEL
  BOOK -->|urgent| EMG["emergency panel, log"]
```

### 6r.1 The bands

`Observatory.cpp`'s table: 55 bands from 87.5 MHz to 5.85 GHz, each with its regions, group, decoder and how the carrier is
picked. The region is the emergency panel's (by the locator, or chosen); without one all are visited. Bands beyond the
receiver's reach are left out.

| Pick | Carrier | Bands |
|---|---|---|
| none | swept only | FM, air, weather satellites, radiosondes, 406 MHz beacons, ISM, L and S band, Iridium, Wi-Fi at 5 GHz |
| fixed | the one given | AIS 162.0, P2000 169.65, ADS-B 1090, GNSS 1575.42, Starlink direct to cell 1992.5, SiriusXM, BLE (its three channels in turn) |
| strongest | the strongest carriers on the band's raster, by power over 20 kHz, the next ones at the next visit | pagers, TETRA, P25, DMR |
| block | the next 12 MHz of the band's occupied blocks (the decoder finds the carriers in 13 MHz itself); for GSM the next 3.5 MHz of its 3.7 | LTE, 5G, GSM |

### 6r.2 The tour

| Rule | Value |
|---|---|
| Sweep | tunings 75 % of the span apart; 0.2 s to settle, 4 spectra kept (average and highest); 2 s without a spectrum, or a clock set back: go on; planned again if the rate changes |
| Stay | 5 s (7 when something is heard); narrow channels 4 / 9 s; pagers 14 s; GNSS 20 s; up to 3 carriers a visit |
| Order | bands in turn; while the receiver's clock is unknown an LTE band first |
| Hold / Pause / Next | one band again and again (swept anew every 60 s) / the dial is the user's / the next band now. Tuning or choosing a decoder by hand pauses; Crisis while paused stays paused |
| Rate | a board that reaches 8 MS/s or more is raised, to 16 MS/s at most, for the tour (not while shared); FFT at least 8192 |
| Too slow | a decoder the receiver refuses is marked: its band is only swept from then on, without a question to the user |
| Shared | with clients connected the tour does not start; one that connects ends it |
| End | dial, mode, filter, squelch, gain, rate, FFT, mute, clock as before, except what the user changed during the tour; quitting in the middle saves the user's, not the tour's |

The band looked at is drawn **live**: the bright wave is the last spectrum received, as fast as the waterfall's rows, on
every visit and also while a decoder listens; dim behind it the last sweep's highest, a line at its floor. What the
receiver does not cover at that moment keeps the last value seen, or the sweep's average. The axis holds the highest seen
in this look, so a burst is not cut. The waterfall starts after the wave's dB labels: a frequency has one column in both.

### 6r.3 The clock

A cell's carrier is exact to parts in 10⁸, so its offset is the receiver's error. Five offsets of read cells (MIB
decoded; satellites left out) that agree within 1 ppm give the median; it is subtracted, 3 s of samples are thrown away,
and it is measured again. The value is kept per receiver (`clock_ppm:<id>`) for the next tour. At the end the user is told
the figure when it differs by more than 0.7 ppm from theirs. TETRA and other narrow decoders need this: at 400 MHz 10 ppm is
4 kHz.

### 6r.4 The decoders

| Kind | Input (D48) | What it shows | Does not |
|---|---|---|---|
| LTE | IQ 15.36 MS/s, 13.3 MHz (or 7.68, 3.84, 1.92) | FDD and TDD cells; MIB, SIB1; Starlink's "direct to cell" the same way | anything sent to one telephone |
| NR | IQ 15.36 MS/s | SS blocks at 15 and 30 kHz; MIB, SIB1 | SIB1 at another spacing than its block or mapping type B; 15 kHz blocks above 3 GHz; blocks off the raster |
| GSM | IQ 4.333 MS/s, 3.7 MHz (or 2.167, 1.083), the receiver's centre between two channels | cells: colour code, frame number, System Information 1 to 4, 7, 8, 9, 13 and their parts | paging, access grants, traffic, SMS, anything ciphered (D79); a second cell on the same channel |
| BLE | IQ 4 MS/s on 2402 / 2426 / 2480 | packets by type, maker, service; senders with address, name, level; every packet's bytes; drones' Remote ID | extended advertising's data (other channels), connections |
| SDARS | IQ 7.68 MS/s | six carriers: found or not, MER, offset, constellation | the programmes (encrypted) |
| PAGER | IQ 48 kS/s, 20 kHz | POCSAG and FLEX: address, function, text or numbers | |
| TETRA | IQ 72 kS/s, 25 kHz | network, colour code, slots, calls in the clear, emergency priority | voice, encrypted signalling |
| P25 | IQ 48 kS/s, 14 kHz | NAC, trunking control channel, groups, callers, emergency | voice, phase 2 |
| DMR | IQ 48 kS/s, 14 kHz | colour code, both slots, groups, callers, emergency | voice, data, talker alias |

GSM's receiver (`GsmRx.h`): a filter bank by FFT to two samples a symbol; the correction burst's tone (offset, time); the
synchronisation burst's 64 known symbols give a five-tap channel by least squares, a max-log MAP equaliser of 16 states soft
bits, then Viterbi and parity; frames 2 to 5 of each 51 the same way with their 26 known symbols. Blocks of 1.2 s: System
Information 3 comes at least every 0.95 s.

LTE, NR and GSM work on blocks in a thread of their own; samples that come meanwhile are dropped (a cell does not go away). In
every LTE and NR search a cell found is tried again under wrong identities: one that also "decodes" there is noise and is not shown.

### 6r.5 The satellites

`satellites.tle` in the configuration folder, read at start; **Orbits** fetches it (seven groups: Starlink direct to cell,
stations, weather, amateur, Iridium NEXT, GNSS, geostationary). `curl -q --fail --proto =https --max-filesize 8 MiB`,
10 s to connect, 40 s an address, no shell; into a private new file (never through a link), which replaces the old one only
if orbits were read from it, and not if it holds fewer after an error. Not asked twice within 5 minutes, nor when the file
is under 2 hours old. The globe turns, zooms (wheel) and is dragged; satellites above the horizon are bright and listed
with elevation, azimuth and distance; one that a decoder just heard has a beam. Heights are drawn compressed.

### 6r.6 The screen

| Columns | Shown |
|---|---|
| 200 and more | everything: cards, band, sky; cells, alerts, networks, overhead; Doppler, constellation, Bluetooth, 2.4 GHz, satellite radio, log |
| 120 to 199 | cards and the band stay, the rest are tabs |
| under 120 | all tabs |

Everything received is shown through `dec::safeText` and never as markup. `SignalBook` lives in memory only and is
bounded; only the emergency log is written, while its session is open (§6p).

### 6r.7 What the correctness review changed

A decoder that ends a moment after it is told to no longer moves a centre set meanwhile (`Radio::dialAtCenter_`); a refused
decoder asks nothing during a tour; the rate given back is the user's, not one a decoder had raised
(`Radio::userSampleRate`); what the user changed during a tour stays; GNSS antenna power, NMEA and a TS recording end when
the tour takes the receiver; old clock samples are dropped at a start and while paused; the band survey ends when a tour
starts; no tour on a shared receiver in use; the muted recording is said and logged; a clock set back does not stop a sweep;
a network's changed name does not repeat its calls; late views of the last decoder are not taken for the new one's.

### 6r.8 Security

Every input is an unknown transmitter's (D31). A review with fuzzing (ASan, UBSan: 5 million inputs to the LTE and 5G
message readers and codes, 212 000 to the orbit reader, thousands of whole signals to each receiver) found six problems,
all fixed; the first two could be caused from the air:

| Found | Now | Test |
|---|---|---|
| **P25: a crash** when a sync lies on the first samples after a start | no unit is read before the first sample kept | `test_landmobile` (begun at each of 200 samples; the old code crashes) |
| **TETRA: an endless loop** when a sync burst began just before the first sample kept | the search goes on past that burst | `test_landmobile` (24 delays, 90 starts; the old code hangs) |
| An orbit file with old resonant orbits stopped the screen for seconds | half-day and one-day orbits over 60 days old are not placed | `test_orbits` |
| One drone filled all 64 places, one a minute | its hash keeps for the session; gone after 10 minutes | `test_pager_ble` |
| A POCSAG page that never ends grew for ever | bad words count towards the limit too | `test_pager_ble` |
| One false cell could set the clock correction kept for later | kept only when two cells or more agree | `test_observatory` |

An orbits answer with under half the satellites of the file here does not replace it. `test_security_decoders` feeds the
nine decoders impossible samples, lengths and rates. **Left as is:** a `curl` older than 8.4 does not hold
`--max-filesize` to answers that do not say their length (the 40 s limit and the reader's own limits remain).

Measured: E102–E105. Limits: P57–P60.

## 6s. The signal decoders' panel (D78)

`SignalPanel` is the decoder panel of BLE, GSM, LTE, NR, PAGER, SDARS, TETRA, P25 and DMR (`PageSignals` in `Ui`).

| Decoder | A row is | Bytes beside it |
|---|---|---|
| BLE | a sender: address, kind (public, static, private, one-time), name, maker, service, level, packets, last type, since, ago | every packet with a good checksum: header and payload, without whitening and checksum |
| LTE | a cell: carrier, number, SNR, width, FDD / TDD, network, area, station / cell, barred, offset, times heard, ago | its SIB1 when new or changed |
| NR | a cell: SS block, number, SNR, spacing, beam, network, area, identity, barred, offset, times heard, ago | its SIB1 |
| GSM | a cell: carrier, channel number, colour code, SNR, network, area, cell, barred, offset, times heard, ago | each different System Information once (23 bytes) |
| PAGER | a message: time, address, system, type, about, words lost, text (wrapped); urgent in red | its characters as decoded (not the code words) |
| SDARS | a carrier, named: state, MER, symbol rate, offset, clock, its two lines | the decoder's lines |
| TETRA, P25, DMR | a call: time, to, from, kind, slot, state, carrier, length, detail; emergencies in red | the decoder's lines |

- Two ways: `BleDecoder::takePackets` → `Radio::takeBlePackets` (at most 512 wait) for the packets; `Radio::signalViews`
  for the rest. The grid is filled 4 times a second, the bytes every frame.
- Grid and bytes side by side from 120 columns (16 bytes a line from 170, else 8), one over the other below. Columns
  of least use go first when it is narrow.
- A selected row shows only its bytes (Esc or a second click: all). Scrolled up, the view stands still and what comes
  waits; at the end again it is there. The last 512 records can be looked back at.
- The Observatory's cells, networks, satellites overhead and alerts, and the emergency panel's alerts, are the same grid.
- A phone changes its Bluetooth address about every 15 minutes: then it is another row, and more rows than phones.
- **Security:** names pass `safeText`; the hex view prints 0x20 to 0x7E only; tables, queues and text are bounded
  whatever is sent (700 invented senders in `test_pager_ble`).

Measured: E106, E107.

## 6t. The world maps: flat or a globe (D80)

`WorldView` = a `MapView`, a `SkyGlobe` that follows it, a button. The globe's land mask is made when it is first asked for.

- **Coming down.** The globe starts with the whole earth (12 000 km high) and comes down in 2 s to the map's width; a wheel
  or drag ends that. A new place (`show`) is approached the same way. Nearest: 150 km high.
- **Turning.** 3 degrees a second while more than 9 000 km high, still when nearer; it waits 8 s after a drag or a click.
- **Near** (under about 3 700 km) the coast and border lines themselves are drawn: the mask's dots are 20 km.
- **On the ground:** rings are true circles of distance; trails and FT8's great circles are not cut at the date line; what is
  behind the earth is hidden; a marker's line points along its heading; at most 48 names, the selected and the highlighted first.
- **Mouse only:** drag turns, wheel zooms, click selects. The flat map keeps its keys (arrows, + / -, Home).
- Day and night are the real ones for the computer's clock.

Measured: E108.

## 6h. The decoder input contract (as built, D48–D50)

**In plain words.** Every decoder tells the program what it needs: where the channel is, how wide it is, and the
exact sample rate and block length it wants. The program makes the receiver fast enough (only faster, never
slower), points it so the channel fits, cuts that channel out of whatever the receiver sends, cleans it (DC,
I/Q balance, clock error), and hands it over in identical blocks. A decoder never sees the receiver's rate.

```mermaid
flowchart LR
    D["decoder.input(dial)<br/>channel · bandwidth · exact rate<br/>block · modulation · dcInside"] --> P["app::planRate<br/>keep if rate ≥ 1.15 × bandwidth<br/>else exact rate or next one up<br/>else refuse with the reason"]
    P -->|refused| X["decoder not started<br/>message + offer of a faster receiver"]
    P --> T["Radio: rate, baseband filter,<br/>centre (DC beside the channel<br/>unless dcInside or no room)"]
    S["receiver IQ, any rate"] --> F["dsp::ChannelFeed<br/>DC + I/Q fix → mix to 0 Hz →<br/>half-band ÷2 → polyphase → exact rate<br/>→ level / clip → fixed blocks"]
    T --> F
    F --> Q["decoder.processIq(block, rate,<br/>channelHz, dialHz)"]
    Q -. "clockErrorPpm()" .-> F
```

**Exact rules.**

1. **R6h.1 The contract.** `dec::InputSpec`: `iq` (bool); `mode`, `filterHz`, `shiftHz` (audio decoders: the
   receiver's demodulator, as `DecoderPlan` held them; 0 = the mode's default filter); `channelHz` (IQ: the centre to
   cut out; ≤ 0 = the dial); `bandwidthHz` (IQ: the width needed, > 0); `rate` (the exact output rate, S/s; audio:
   48000); `block` (samples per call, ≥ 1); `dcInside` (bool); `centerOnDial` (bool, audio: as DecoderPlan); `rates`
   (IQ: other exact rates it reads too; `dec::exactRate` gives it the highest of {rate, rates} at or below the
   receiver's rate, else the lowest). The table is one function in the decoder library, `dec::inputFor(kind, dial)`
   (Decoder.cpp), which is every decoder's default `input()`; LoRa / Meshtastic (their bandwidth in use; Meshtastic
   "Auto": 500 kHz) and SpeedX (an SDR profile: IQ) override it from their settings. `planDecoder()` takes mode,
   filter, shift and centring from it. `dec::kindTitle` names a kind for people ("DVB-T2", "ADS-B").

   | Kind | Exact rate | Band kept | Channel | DC inside |
   |---|---|---|---|---|
   | DVB-T2 | 64/7 = 9.142857 MS/s | 7.62 MHz | the European channel within 150 kHz of the dial | yes |
   | ISDB-T | 512/63/8 = 1.015873 MS/s | 450 kHz | the Brazilian channel within 150 kHz | no |
   | DAB | 2.048 MS/s | 1.54 MHz | the DAB channel near the dial | yes |
   | ADS-B | 4 MS/s, also 2.048 and 2.4 | 1.75 MHz | 1090 MHz | yes |
   | GNSS | 2.048 MS/s only | 1.7 MHz | 1575.42 MHz (refused when the receiver tops out below it, R6q.13) | yes |
   | VDL2 | 2.048 MS/s | 350 kHz | 136.8125 MHz (the middle of its 10 channels) | no |
   | AIS | 240 kS/s | 64 kHz | 162.000 MHz (both channels) | no |
   | LoRa / Meshtastic | 4 × BW (125 / 250 kHz; Auto 500) | 1.5 × BW | the dial | no |
   | DRM | 48 kS/s | 34 kHz | the dial (DRM's reference carrier) | no |
   | D-STAR | 48 kS/s | 16 kHz | the dial | no |
   | SpeedX (SDR profile) | r_p (96, 144, 252 kS/s) | r_p / 2 | dial + r_p / 4 | no |

   Blocks: 16384 (DVB-T2, ADS-B), 8192 (DAB, ISDB-T, VDL2, LoRa), 4096 (AIS), 2048 (DRM, D-STAR, SpeedX), 1024 (audio).
   Audio: CW in CW; RTTY, NAVTEX, DSC USB 3 kHz shift 1.5 kHz; PSK, Hell, Time USB 3 kHz shift 1 kHz; Fax USB 3 kHz
   shift 1.9 kHz; SSTV NFM 12.5 kHz above 30 MHz, LSB below 10 MHz, else USB; AX.25 NFM 12.5 kHz above 30 MHz, else
   USB; ACARS AM; FT8, FT4, WSPR, VARA USB 3 kHz; SpeedX (audio profiles) NFM 12.5 kHz above 30 MHz, else USB; MTX the same (wfm: NFM 25 kHz).
2. **R6h.2 The need.** IQ: `need = bandwidthHz × 1.15`. `app::planRate(spec, ranges, current)` → {ok, rate,
   reason}: current ≥ need → current (D49); else `spec.rate` when ≥ need and inside a range; else the lowest of
   `spec.rates` ≥ need inside a range; else the lowest rate of any range ≥ need (a range's minimum when need is below
   it); none → not ok, the reason names the need and the highest rate the receiver reaches ("needs 8.763 MS/s for
   its 7.62 MHz channel; this receiver reaches 3.2 MS/s"). Audio decoders need nothing of the receiver's rate.
3. **R6h.3 Ranges.** `Source::sampleRateRanges()`: RTL-SDR and rtl_tcp 225 001–300 000 and 900 001–3 200 000;
   HackRF 2–20 MS/s; MSi 1.3–10 MS/s; a TUIRadio server whose receiver tunes to 6 GHz (a HackRF) 2–20 MS/s, to
   2 GHz (an MSi) 1.3–10 MS/s; every other source (files, the demo band, SDRconnect, ICOM) only its current rate.
4. **R6h.4 Filter.** A source with baseband filters gets the narrowest ≥ `bandwidthHz` (else its widest) while the
   decoder runs; the previous filter and rate come back when the decoder stops or changes.
5. **R6h.5 Centre.** IQ: with `dcInside`, or when `bandwidthHz / 2 + rate / 4 > 0.45 × rate` (no room beside DC),
   the receiver is centred on `channelHz`; else the usual quarter span below.
6. **R6h.6 The feed** (`dsp::ChannelFeed::setup(inRate, spec)`, `process(iq, n, centerHz, emit)`), per input block:
   non-finite samples → 0; DC: mean per block, smoothed (time constant 0.2 s), subtracted; I/Q: E[I²], E[Q²], E[IQ]
   smoothed (0.5 s), Q' = (Q − (E[IQ]/E[I²])·I)·√(E[I²]/E[Q1²]) (skipped while E[I²] or E[Q1²] is below 1e-12);
   mixing by −(channelHz − centerHz); half-band stages (Kaiser, 70 dB, transition from bandwidth/2 to the folding
   point) while rate/2 ≥ 1.15 × max(rate_out, bandwidth); a polyphase resampler (64 phases, linear between phases,
   Kaiser 70 dB, pass bandwidth/2) when rate ≠ `spec.rate` (relative difference > 1e-9), its ratio times
   (1 + ppm·1e-6) for the clock correction (|ppm| ≤ 300, moved by at most 1 ppm a call; the resampler also runs on
   an exact rate while |ppm| ≥ 0.5); blocks of exactly `spec.block`. Statistics per second: peak, RMS dBFS, the share
   of samples with |I| or |Q| ≥ 0.99 (clipping). **The clock correction** (Radio): once a second the decoder's
   `clockErrorPpm()` — what it still measures on the corrected stream — moves the correction by a quarter of it
   (an integrator: the decoder's own tracking stays in charge of the fast changes). DVB-T2 reports
   `Dvbt2Status::clockPpm` while locked; the others report none (NaN: no correction).
7. **R6h.7 Audio decoders.** The receiver's decoder audio, resampled to `spec.rate` when it differs, in blocks of
   `spec.block`.
8. **R6h.8 Who calls it.** `Radio::setDecoder` asks the decoder's `input(dial)`, plans (R6h.2), applies rate, filter
   and centre, or refuses (`Snapshot::decoderRefused` with the reason, `decoderRefusals` counting; the decoder is
   then off) — on the decoder thread when it creates the decoder, under the Radio's lock; the decoder thread runs the
   feed; every block asks `input()` again (a dial change moves the channel; a band grown past the rate — LoRa set to
   500 kHz — plans again). A recording (not tunable) is never re-centred. The rate, filter and centring the input set
   are given back when the decoder stops or changes; a new receiver (`switchSource`) is planned afresh. The interface
   shows a refusal and offers a plugged-in receiver fast enough (HackRF to 20 MS/s, MSi to 10, RTL-SDR to 3.2), the
   headless mode prints it, and its status line shows the feed (`feed 20->9.14286 MS/s /2 resampled clock +1.0 ppm`). **The queue** between the DSP and decoder threads keeps ~2 s; a decoder that falls that far
   behind loses the whole backlog at once (one clean gap), not the oldest block each time (a gap every few blocks,
   which kept OFDM decoders from ever locking when the input ran faster than they could follow).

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
and trail, setCenter, setSpanKm, setHome, setRings, onSelect; since v0.15.0, Graphicx `bff3bb9`), and for GNSS
(§6q, 2026-12-15) `charts.h` `PolarPlot` (markers by azimuth / elevation with label, colour, filled, trail;
rings, mask, selected, onSelect), `Scatter::Circle` (rings with labels, counted in the fitted range) and
`BarChart::Bar` colours with `BarChart::reference`, and `datagrid.h` `DataGrid` (§6s). A Graphicx change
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
| E81 | The decoder input contract (D48–D50, §6h), macOS, M4 | **`test_channel_feed` 18 checks:** from 9.142857, 10, 12.5 and 20 MS/s to exactly 64/7 MS/s, every block exactly 8192 samples, the sample count within 2 of the rates' ratio, an in-band tone within 0.2 dB, a neighbour that would fold onto the band 81 dB (12.5 MS/s) and 89 dB (20 MS/s) down; a 1 dB / 5° I/Q imbalance's image from −22.8 to −51.4 dB, DC to −86.5 dB; a 100 ppm clock trim gives 95 ppm fewer samples; equal rates pass through. Throughput (one core): DVB-T2 from 20 MS/s 51 MS/s (39 % of a core at 20 MS/s), from 10 MS/s 47 MS/s (21 %), at its exact rate 223 MS/s (4 %); DAB from 20 MS/s 133 MS/s (15 %); AIS from 2.4 MS/s 150 MS/s (2 %). **`test_decoder_input` 29 checks:** the rate plan (kept at or above the need; raised to the exact rate, to a listed rate, to the need; refused with the reason), the filter, `exactRate`, every kind declares a rate and a block and every IQ band fits its rate, the audio decoders keep DecoderPlan's modulation / filter / shift, and the Radio with fake receivers — ADS-B raises an RTL-SDR from 1.024 to 2.048 MS/s and gives 1.024 back, DVB-T2 is refused on it ("DVB-T2 cannot start on …: it needs 8.763 MS/s for its 7.62 MHz channel; this receiver reaches 3.2 MS/s"), DVB-T2 on a 20 MS/s board keeps 20 MS/s and sets the 8 MHz filter (given back), a recording keeps its dial. **`test_rates` 34 / 34** at 2.048 and 20 MS/s (before: 34 / 34; two failed on the first try and were fixed: ADS-B's band at 2.0 MHz refused a 2.048 MS/s stick — now 1.75; ISDB-T in the test's faster-than-real-time run lost every few blocks — the queue now drops its backlog in one gap). **Old vs new, the demo band in real time, 6 s each** (same harness on `287d8fc` and on this change): ISDB-T MER 26.1 → 26.1 dB (2.048 MS/s), 36.0 → 35.9 (20); DAB FIC 68 → 68 %, 100 → 100 %; AIS 6 → 6 messages; VDL2 2 → 2; DRM MER 22 → 22, 31 → 32 dB; ADS-B 6.7 → 6.7 msg/s and 6 → 6 positions at 2.048 MS/s, 5.9 → 7.2 msg/s and 4 → 6 positions at 20 MS/s (one exact 4 MS/s rate gave 3.8 msg/s from a 2.048 stick: hence `InputSpec::rates`). CPU at 20 MS/s within ±7 % (ISDB-T 232 → 237 %, VDL2 276 → 259 %, ADS-B 228 → 257 % — it now reads 4 MS/s instead of 2.5). **DVB-T2** (`dvbt2-testfile`, 8 s, resampled by an exact 35/32 and 35/16 filter, the channel 1.5 MHz / 3 MHz off centre), `--file … --decoder dvbt2 --headless 9`: 9.142857 MS/s MER 27.4–27.6 dB old, 27.4–27.5 new; 10 MS/s (an MSi's top rate) 27.4–27.5 / 27.4–27.5; 20 MS/s 27.3–27.6 / 27.5; NOS Journaal playing in all six. Found by it and fixed: the first build re-centred a recording too, moving its dial off the signal. **The clock correction**: the same multiplex resampled by 20001/20000 and played as 9.142857 MS/s (a receiver whose clock runs 50 ppm fast): the trim climbs +1.0, +12.6, +21.9 … +44.9 ppm over 9 s (a quarter of what DVB-T2 still measures, each second), DVB-T2 locked throughout, MER 26.2–27.2 dB. **Live**, Gustavo's MSi2500 on the amplified VHF/UHF antenna, 570 MHz, started at 2.048 MS/s: raised to exactly 9.142857 MS/s (the MSi runs it: no rate conversion), DVB-T2 32K 1/8 PP2 256-QAM 3/5 locked within the first second, MER 25.6–26.8 dB over 25 s, the transport stream locked, NPO 1 (HEVC) "Pauw & De Wit" with its picture (640 × 360, decoded and shown); 183 samples lost in the first second (the start-up loss of P35), none after. **`test_ui_layout`** 220 checks: the DVB-T2 section rewritten for D49 — on the demo band (2.048 MS/s) the decoder is not started and the message says what it needs; with a test receiver of 2–20 MS/s the decoder runs at exactly 64/7 MS/s, its screen, channel title and Left / Right work, and 2.048 MS/s comes back when it stops. Two AUTO checks (the demo VARA station) failed in three runs with this change and also with the code before it (`287d8fc`, run the same day), and passed in the final full run (`make test`: all 36 programs pass): P45. |
| E82 | MTX monitor (D51, §6i), macOS, M4 | `test_mtx` 19 checks, 0 failed: MTX's own `Modulator` and `pack_frames`; ssb at 48 kHz with noise at 25 dB: a 16QAM-1/2 link frame (sender 7: its link report "hears 3 at 18.5 dB", an AX.25 UI frame read as `N0CALL-1>APRS,WIDE1-1: >MTX link test` with APRS status, 200 other bytes) and a QPSK-1/2 on-air test frame (its ID line), both with every codeword, SNR 24.5–24.7 dB; the same at 44.1 kHz; nfm and wfm 64QAM-2/3 frames at 48 kHz, 30 dB, every codeword; 6 s of noise: nothing; NaN, Inf, rates 0, −5, NaN and a null pointer harmless. Cost: the test's ~45 s of audio in 1.9 s of CPU. |
| E83 | FC0013 (D52), live, macOS, Gustavo's amplified VHF/UHF antenna | **The stick:** `0bda:2832` Generic RTL2832U, serial 77771111153705700; before: "unsupported tuner chip"; an I2C scan through the repeater: 0xc6 answers 0xa3 at register 0 (FC0013), 0xa0 an empty EEPROM. **The port against librtlsdr's own C code** (scratch: `tuner_fc0013.c` compiled with I2C stubs, TUIRadio's driver on a simulated RTL2832U, every I2C write logged): 1070 of 1070 cases identical — the init, 956 frequencies from 20 MHz to 1.2 GHz (including 949.63 MHz, where both find no valid PLL setting), every gain from −11.9 to 22 dB. **`rtl-probe`:** tuner FC0013, 8,192,000 bytes in 2.02 s (4.064 MB/s, expected 4.096). **Gain at 99.4 MHz, share of samples at the rails:** librtlsdr's way (IF 0x0a fixed) 0 % only at −9.9 dB, 38–56 % at every step from +5.8 dB, the chip's AGC 30 %; the new low steps −31.6, −27.7, −23.7, −20.4, −16.4 dBFS (evenly ~4 dB apart), none clipping; the new automatic gain −12.4 dBFS, none clipping. **FM, VERONICA 99.4 MHz (RDS PI 83E1):** automatic gain, `--ppm -116`: channel −12.1 dBFS over a −35 dBFS floor, stereo, RDS PS "VERONICA" and RadioText (63–86 groups in 6–8 s), carrier within 0.4 ppm; manual `-g -14` −7.3 / −29.5 dBFS, `-g -29.2` −22.1 / −44.6 dBFS, both stereo and RDS, no overload. **The stick's crystal:** −116.5 ppm at 99.4, −116.3 at 94.0 (GLOW FM), −115.2 at 88.2 MHz (the same in ppm: the crystal, not the driver). **Rates (8 s each):** 2.4, 2.56 and 2.88 MS/s delivered exactly, nothing dropped, RDS decoded; 3.2 MS/s delivers only 2.22 MS/s (P47). **Tests:** `test_rtlsdr` 53 (FC0013: golden PLL registers from the comparison, probe and open on a simulated stick, librtlsdr's init values, 28 steps, the −21.2 and 18.4 dB register codes, the automatic gain fed clipping samples: 6 dB down; quiet ones: 4 dB up twice); `test_server` 29 (automatic gain over the network: `kAutoGain`), `test_reconnect` 39, `test_hackrf` 45, `test_msisdr` 39; `test_security_app` 77 (`--gain -51` refused: below −50 dB; `-5` is a gain now); `test_ui_layout` 220, the gain checks passing, only P45's two AUTO checks failing in one run; full `make test`: 36 programs, all pass after the `test_security_app` change. Found in review and fixed: the control's step list was re-copied while the USB thread read it (now set once at `open()`). |
| E84 | Network rates and the decimating server (D53, §6j), macOS, M4, the HackRF One | `test_server` 55 checks, 0 failed: the beacon's `rate_min` / `rate_max` back; the client's list 0.5 … 20 MS/s (18 rates) for a HackRF server, 0.5 … 3.2 (10) for an RTL-SDR one, an older server's and a plain rtl_tcp's lists as before; the plan (HackRF 0.5 = 2 / 4, 1.024 = 2.048 / 2, 10 as it is, 25 refused; RTL-SDR 0.5 = 1 / 2, 0.25 as it is); the decimator from 2 MS/s by 4: a quarter of the samples, a tone at +50 kHz within 0.01 dB of its level, one at +600 kHz (folding onto +100 kHz) 43 dB down (the 60 dB filter, limited by the 8-bit samples' own noise). **Live:** a server on the HackRF and a network client asking 0.5, 1.024 and 8 MS/s: the status line `0.500 MS/s (device 2.000 MS/s / 4)` at 0.5 MB/s out, `1.024 MS/s (device 2.048 MS/s / 2)`, `8.000 MS/s`; the client measured 0.500, 1.026 and 8.000 MS/s; 0 blocks dropped on either side. |
| E85 | DATV (D54–D56, §6k–§6m), macOS, M4 (10 cores) | **`test_datv` 114 checks, 0 failed** (also under ASan + UBSan; `s2` and `hostile` under TSan). Error-free at Es/N0: DVB-S 1/2 2.5 dB, 3/4 5.0, 7/8 6.5; S2 QPSK 1/4 −1.0 dB (−2 dB: 38 of 39 frames; standard −2.35), QPSK 1/2 1.5 (1.0), QPSK 3/4 short 4.5 (4.03 normal), QPSK 9/10 6.5 (6.42), 8PSK 2/3 7.5 (6.62), 16APSK 3/4 11.0 (10.21), 32APSK 4/5 short 14.5 (13.64 normal). Lock: DVB-S 0.06–0.16 s (0.39 at 66 kS/s), S2 0.05–0.32 s, 25 kS/s Auto 0.7 s. Faster than real time (preferred rate, 1 / 4 workers): 333 kS/s DVB-S 1/2 10.2× / 10.2×, S2 QPSK 1/2 10.2× / 10.5×, 1 MS/s 8PSK 2/3 4.4× / 5.2×, 2 MS/s S2 QPSK 3/4 3.0× / 3.0×, 2 MS/s DVB-S 3/4 1.5× / 1.5× (the Viterbi on one thread). **`test_datvtv` 30, 0 failed:** two H.264 services muxed, modulated, noise, into `DatvDecoder` at 4.8 MS/s on Auto: DVB-S2 QPSK 3/4 1 MS/s, DVB-S2 QPSK 4/5 1.5 MS/s (as QO-100's beacon; MER 35.3 dB) and DVB-S 3/4 500 kS/s all lock; both services named from the SDT, 320 × 240 pictures, Space's choice plays (DVB-S: first pictures at 9.1 s of signal, two cards sharing ~690 kbit/s; the second service 5.7 s later, its next IDR). The decoder alone (`processIq`, one FEC worker) runs 3.0–3.1× faster than real time at 4.8 MS/s. **False locks:** `test_datv hostile`, 40 s of shaped noise: 2 locks before the same-PLS rule, 0 after; live (HackRF through `tuiradio --server`, 437 MHz, nothing on the air): 2 in 90 s before, 0 in 90 s after; the log 4 lines a second before the throttle, 22 lines in 90 s after. **Live on the HackRF directly** (437 MHz, 9.14 MS/s to 4.8): first it fell behind, through every overload stage to signal skipped, 23 restarts in 40 s (its band edges tried as 2 MS/s DVB-S; DVB-S's search on noise: 0.29× real time at 1.5 MS/s, 0.72× at 500 kS/s, Auto 0.27×). After the ceiling and the resting search: no overload in 40 s, 6 log lines, DSP ≤ 29 %; on noise at 4.8 MS/s DVB-S 2.9× (1.5 MS/s) and 3.3× (500 kS/s), Auto 1.83×, DVB-S2 2.2×; `test_datvtv`'s hump check 0.42× before, 1.9× after. Locked signals unchanged: 3.0–3.7× real time. **`test_tvbadge` 24, `test_server` 64 (D56: 9), `test_ui_layout` 237 (D54 badge drawn, gone after 6 s, Space does not mute), `test_dtv` 125, `test_security_decoders` 78: 0 failed.** |
| E86 | H.264 Main and High (D57, §6n), macOS, M4 | **`test_dtv h264` 20 checks, 0 failed** (5 before): 13 new x264 / VideoToolbox clips (`tests/data/dtv/h264-clips.sh`) bit-exact to ffmpeg's `framemd5`, every reference regenerated with ffmpeg and compared again by hand: Main CABAC P (24/24 pictures), B pyramid + spatial direct + implicit weights (30/30), temporal direct (24/24), High 8x8 + Intra 8x8 (24/24), fade with explicit P / implicit B weights (30/30), default and custom scaling matrices (20/20, 20/20), 4 slices a picture (20/20), CAVLC with B (24/24; the old decoder 1/24), CAVLC High 8x8 (20/20), 202 × 134 cropped (20/20), Portsdown-style High without B (20/20), VideoToolbox High with B (16/16); the old decoder refused all but one. The three Baseline clips still exact; HEVC 18/18 after the engine moved; an interlaced clip refused ("interlaced video (field pictures / MBAFF)"). Damaged: 160 copies of 8 Main / High clips, 3636 pictures, no crash, slowest 0.026 s; ASan + UBSan: h264 20/20, hevc 18/18, and 4800 damaged copies (106,721 pictures) with no report. Speed, one thread, frames/s, before / after: 320 × 240 CAVLC 2782 / 2750, 2127 / 2076, 2531 / 2557; 1280 × 720 Baseline 269 / 271; 1280 × 720 High CABAC 205 (no B), 173 (3 B). **`test_datvtv` 34, 0 failed:** the Portsdown-style High CABAC clip, sent over and over as an encoder does, through DVB-S2 QPSK 1/2 333 kS/s: 20 of 20 pictures shown, each byte for byte the decoder's own. `test_dtv` 140, `test_security_decoders` 78: 0 failed. |
| E87 | Tone waterfall and coloured decodes (D58, §6o), macOS, M4 | **`test_tone_waterfall` 92 checks, 0 failed** (71 at first; latest rules: the tone waterfall's first size 16 % then kept in rows, bar 2 only the band view, the Tones-off decoder bar sharing its size): rows at the 0.1 s hop at 48 and 96 kHz; FT8 tones 6.25 Hz apart separate; a 4 ms burst at any of 20 places in a hop reaches its row or the next (weakest −38 dBFS at 48 kHz, −32 at 96 kHz); colours per message type (CQ `good`, to me `bad`, RR73 / 73 / RRR `dim`, others text; JS8 CQ / heartbeat / directed); each label at its frequency's column (TT1CQ x 45, TT2ME 61, TT3BY 77, TT4OT 29 at 160 x 50); a hostile callsign with tag and escape bytes shown literally; the bars (revised 2026-12-12: the decoder panel within a row of CW's; the tone waterfall 30 % ±1 row of the band view and itself; bar 2 up 6: the decoder panel 6 taller, the band view and the tone waterfall both shorter with their proportion within 0.07; bar 1 up 2: only the tone waterfall and band view change; a window 20 rows taller: all three taller; the audio panel stays 6 rows; the Tones button lit, off hides the tone waterfall and both bars, on brings them back where they were; the same in the big panel `m`; the Waterfall button lit, off: the band view's last row is the spectrum's, the bars and the tone waterfall unmoved, the strip in `m` the spectrum alone); the big panel (m map, dashboard, JS8 p) with it at the bottom only; sizes kept. CPU: 0.65 ms per second of sound (0.065 % of a core, 703 FFTs of 8192). **`test_ui_layout` 238, 0 failed** alone; in the full run one check failed under load (the same timing-dependent kind as P45; not this change's widgets). Graphicx `make test`: every program 0 failures (test-ui 240). `make check-no-render`: clean. **Live (IC-7300MK2, FT8 80 m): pending**, run by Gustavo from his Terminal (the Claude app has no local-network access yet). |
| E88 | Short rate reported (D59), macOS | **Test** (`test_reconnect`, 42 checks): a receiver declared at 2.048 MS/s that delivers 69 % of it (1.41 MS/s, the FC0013 stick's 2.22 of 3.2) is reported short within 5 s; one delivering all of it never is. *Before* (the decision switched off): the first check fails, 1 of 42. **Live, HackRF One** (the FC0013 stick was not plugged in that day): 3.2 MS/s delivered 3.198–3.202 MS/s and 2.88 MS/s 2.878–2.882 MS/s for 8 s each, no SHORT, so no false alarm on a receiver that delivers. Not yet seen live on the FC0013 stick at 3.2 MS/s. **Full `make test`:** 46 programs, all pass; in `test_ui_layout` (238 checks, the demo band) the warning never fired once (probed). |
| E89 | Release binaries (D60, §1.3), macOS 27.2 on an M-series Mac (10 cores), Apple clang 21, GCC 15.2 cross (messense v15.2.0) | **`./env.sh`:** Homebrew route first: refused ("Your Xcode (26.4.1) … is too outdated"), hence the direct download: both tarballs' SHA-256 equal to the formulas' pins (aarch64 0f224db3…, x86_64 04746819…), unpacked in 7 s; each cross `g++` links a static C++ program with a thread; a second run skips both ("already in toolchains/"). **`make delivery` on macOS only:** 42 s (`-j10`), 0 warnings; `tuiradio-macos-universal` 22.4 MB (x86_64 + arm64; the slices 10.7 / 11.6 MB stripped, 12.3 MB unstripped arm64, symbols 19 154 → 353), `minos 11.0` on both slices, `otool -L`: IOKit, CoreFoundation, AudioToolbox, CoreAudio, libc++, libSystem only; `--version` runs natively and under Rosetta (`arch -x86_64`). The x86_64 slice was unsigned after `strip` (`codesign -v`: "not signed at all"), hence the ad-hoc `codesign`; now both slices `Signature=adhoc`. **First Linux builds ever (P1),** all three targets from a clean copy of `76148f6`: *before*, two failures: (1) the archives made with Apple's `ar` ("archive member … not a mach-o file": no symbol index for GNU `ld`), fixed by `AR` = the cross `ar`; (2) `src/dtv/Dvbt2Fec.cpp:99`: `std::string` without `#include <string>` ("has initializer but incomplete type"; clang's headers bring it in, libstdc++'s do not): fixed with Gustavo's yes (the include added; `Dvbt2Fec.cpp` compiles on both GCC cross compilers and clang, `test_dtv` 140 checks, 0 failed). *After*, with that include: `make delivery` 66 s, rc 0; `tuiradio-linux-x86_64` 15.9 MB (27.3 MB unstripped), `ELF 64-bit LSB executable, x86-64, … statically linked, for GNU/Linux 3.2.0, stripped`; `tuiradio-linux-arm64` 13.2 MB (24.0 MB), `ARM aarch64, … statically linked, for GNU/Linux 3.7.0, stripped`; the linker's glibc notes for `getaddrinfo` and `getpwuid` (P2). GCC's warnings, 133 over both architectures (never seen on clang): 64 `-Wignored-qualifiers` in `AacCfft.cpp`, 14 `AacPsDec.cpp`, 8 `UsbLinux.cpp`, 8 `Navtex.cpp`, the rest 1–4 per file (`-Wmaybe-uninitialized`, `-Wformat-truncation`, `-Warray-bounds` in `IcomSource.cpp:351`, a GCC false positive on `vector::push_back`). The Linux binaries were not run (no Linux machine here); CI runs `--version` on each native runner. The universal binary from the clean copy has the same SHA-256 as the one from the working tree (fbc5aa86…): the same sources give the same file. **`make` / `make check-static` after the Makefile change:** nothing rebuilt, the same compile line (`c++ -O2 -std=c++11 …`), `otool -L` unchanged; `CXXFLAGS=-g make delivery` compiles without `-g`. **`actionlint` 1.7.12:** 0 errors (its shellcheck pass not run: shellcheck not installed). **CI itself:** not run yet: it starts at the first pushed `v*` tag. |
| E90 | Emergency panel (D61, §6p), macOS, M4 | **`test_emergency` 60 checks, 0 failed** (before the interface: 15 failed, every interface check): channels per region (14.300 first everywhere; 145.500 R1 / 146.520 R2; R2's first nine hold NOAA WX1 and 121.5); the region of Amsterdam, Moscow, Novosibirsk (R1), São Paulo, Honolulu, New York (R2), Sydney, Tokyo, Delhi (R3); CRC-16/MODBUS check value 0x4B37; the wrap found one character at a time, damaged, CRLF, lower-case checksum, cut off, over 64 KiB, compressed, without checksum, noise before `[WRAP:fn`; **64 KiB of markers in one feed: 0.3 ms, 2,185 blocks, none a form, 1,010 bytes kept**; 20 forms a minute; lines at 200 bytes, never inside a character, flushed after 5 s; the log (UTC file, control bytes gone, never through a symbolic link), forms (a hostile name stays in the folder, never over another file); the interface at 160 × 50 on the demo: the button first and red, inverted while open, `E` opens the panel (clock and REC drawn, Region 2 from GG66, the side lists gone), recording on, `1` tunes 14.300 USB with the squelch open, the log's OPEN / REC / TUNE, **`A` (AUTO) finds the demo's PSK125 and its wrapped ICS-213 is saved with a good checksum** (about 25 s of air), `M` form saved, the region button, narrow window (100 × 40) layout, leaving with `E` and `Esc` keeps the dial and the recording. **`test_ui_layout` 239, 0 failed**; `test_tone_waterfall` 92, 0 failed; Graphicx `make test` every program 0 failures (test_core 74). `make check-no-render`: clean. **Full `make test`: exit 0**, 48 programs, every one 0 failed but `test_ui_layout` 239 / 1 under the full run's load: the ADS-B 7700 timing check (P45's kind, not this change's widgets; 0 failed alone, and 1 of 2 runs alone). **Live:** not on the air (no emergency traffic to receive); the panel was checked on the demo band only. |
| E91 | Emergency panel revised (D61 revised), macOS, M4 | **`test_emergency` 65, 0 failed**: an IC-7300's reach (24 kHz–74.8 MHz) puts 12 of R1's 18 channels first, 145.500 after; on the demo `6` tunes 156.800 and its row stays marked; at 160 × 50 the strip sits on the panel's top border with the sound's `2k` label at column 130 (the right quarter); Tones off at 160 × 50 the sound is in the audio panel (column 46), at 160 × 30 in the band view's right quarter (column 108, the side lists to its right). Before the fix, the same flow on Gustavo's IC-7300MK2 left the dial at 74.800.000 with no row marked (his screenshot). `test_ui_layout` 239, 0 failed; `test_tone_waterfall` 92, 0 failed. Full `make test`: exit 0, no FAIL in any program; `make check-no-render` clean. Live: not yet re-checked on the IC-7300. |
| E92 | GNSS units (§6q), macOS, M4 | **`test_gnss` 64 checks, 0 failed**: the C/A octal table and the Gold property; LNAV parity with 1- and 2-bit errors, inverted words, the finder, round trips; Maidenhead (W1AW FN31pr, São Paulo GG66qk47); orbits (vis-viva); Klobuchar and troposphere; **acquisition**: 8 satellites at 45 dB-Hz all found, no false alarm on noise, ±80 kHz at 25 ppm; **50 % detection at about 36 dB-Hz (K = 10) and 32.5 dB-Hz (K = 40)** (40 dB-Hz K = 10: 29/30; 34 dB-Hz K = 40: 29/30); refined Doppler 1.5 Hz median at 45 dB-Hz, 4.4 Hz median / 13 Hz p90 at 36; **tracking** from 0.25 chip and 15 Hz off holds at 32, 40, 50 dB-Hz (32: 10/10, 30: 6/10; 40 Hz off: 34 dB-Hz 6/10), mean Doppler within 0.5 Hz, C/N0 within 1.5 dB; **PVT** exact within 1 mm, noisy fixes inside 2DRMS ≥ 95 %, DOP by hand, a 300 m outlier dropped by RAIM, 3 satellites no fix; store; NMEA (the textbook GGA *47); **excision**: white noise passes bit-exact 2048 samples late (worst 5e-7), a carrier 40 dB over the noise cut by 114 dB with 43 bins (2 %), the spread signal's correlation 0.94 (0.3 dB). |
| E93 | GNSS end to end on the simulator (D67), macOS, M4 | **`test_gnss_e2e` 26 checks, 0 failed**, São Paulo (GG66qk47), 8 satellites at 45 dB-Hz, a 1.5 ppm clock, ionosphere on: **cold start TTFF 21.1 s, error E −0.26 / N −0.06 / U −0.18 m, GPS time 0.7 ns, speed 0.003 m/s, drift 1.500 ppm**; the store saved and read back; **hot start 6 minutes later with the computer's clock 0.4 s off: TTFF 9.6 s (limit 10: tight), H 0.68 m, U −1.21 m, 1.8 ns**; **the same hot start with three carriers 20–40 dB over the noise: TTFF 9.6 s, H 0.69 m, U −1.62 m; without the excision: no fix at all.** About 1.6× real time including the simulator. |
| E94 | GNSS hostile input (D31), macOS, M4, ASan + UBSan | **`test_security_gnss` 9 checks, 0 failed, at scale 50**: 100 M random bits gave 0 subframes; 1 M flipped real subframes, 200 ephemerides still accepted (flips parity cannot see), all sane; 10 M random pages: 115,444 ephemerides, 2,008,017 almanacs, 54,198 iono/UTC accepted, every one finite; 1 M store mutations and 250 k random stores, nothing non-finite or impossible let in; an oversized store refused whole; 1 M PVT sets with NaN / inf / zero / duplicates, never a non-finite valid fix; 0.5 s of NaN / inf / 3e38 samples, then 6 satellites tracked within 6 s; NMEA under extreme values always checksummed and under 120 characters. No sanitizer report. Re-run after the excision (scale 5) with `test_gnss` and `test_gnss_e2e` under the sanitizers: 64 / 9 / 26, 0 failed, no report. |
| E95 | GNSS in the application, macOS, M4 | **`test_gnss_app` 32, 0 failed**: the decoder refuses 2.4 MS/s with its reason, tracks 4 satellites in 4 s and says so; the screen from a known view (sky markers, bars with the 35 dB-Hz line, the table's order, locator GG66qk47, DOP, CEP 2.4 / 2DRMS 5.9 m, TTFF, scatter circles, map trail and centre, the 24-row heatmap, the scopes, a click selecting PRN 12); NMEA: targets parsed and 9 bad ones refused, TCP on 127.0.0.1 with 4 clients at most, every sentence checksummed, a gone client dropped, the port freed; the PTY: 2000 sends with nobody reading never block, a later reader gets fresh sentences. **`test_decoder_input` 37, 0 failed**: an R820T stick gets exactly 2.048 MS/s (no resampling) centred on L1; an FC0013 (1.1 GHz) is refused: *"it tunes up to 1100.00 MHz and the signal is on 1575.42 MHz"*. **The real binary on a recording**: a simulated sky written as `.cu8` (2.048 MS/s, 50 s), `tuiradio --file sky.cu8 --center 1575.42M --rate 2048000 --decoder gnss --headless 50 --gnss-nmea tcp:41555`: *"First fix in 21.1 s (cold start): −23.550523, −46.633301, … GG66qk47, 8 satellites, HDOP 1.1"*, feed 2.048 → 2.048 MS/s, 336 NMEA lines received by `nc`, GGA `2333.03125,S,04637.99868,W`. |
| E96 | GNSS on the demo and the interface, macOS, M4 | Before the excision the demo (no GPS signal, but stations near 1575 MHz) showed **12 satellites tracked**; the receiver alone reproduced it: one carrier at the noise's level, 9–12 false channels; at +30 and +40 dB, 12 and 11. With the excision (D68): **0 false channels** for carriers at 0, +10, +30 and +40 dB, and 0 on pure noise; time and position unchanged (E93's 0.7 ns: the 1 ms delay taken out). **`test_ui_layout`**: the dial to L1, the bias-tee on, the header's Bias-tee toggle switches it, the sky and C/N0 drawn, *0 tracked* with *interference cut* on the demo, the Position and Signals tabs, p both ways, the bias-tee back off at the stop and when switching straight to ADS-B: **`test_ui_layout` 250, 0 failed**. **Found by this test:** after the GNSS tabs were clicked and GNSS stopped, Left / Right no longer tuned (DVB-T2's channel steps failed): Graphicx gave keys to a focused widget the layout had hidden; fixed there (Graphicx `test_core` 74 → 75, failing before the fix). `test_security_app` 78 (gnss.ini a config file, 0600, in backups). ASan + UBSan on `test_gnss_app` (the panel, NMEA, the decoder): 32, 0 failed, no report (container-overflow off: libgraphicx not instrumented, a known false positive). `make check-no-render` clean. |
| E101 | The tone's constellation (D74), macOS, M4 (`test_tone_waterfall`, re-run 2026-12-26) | 95 checks, 0 failed: at the right end of the tone waterfall's row, on the strongest tone with its frequency in the title, none in a narrow window. |
| E102 | The decoders of D75 on made-up signals (2026-12-26; `test_lte`, `test_nr`, `test_pager_ble`, `test_landmobile`, `test_sdars`) | all pass (297 checks). NR, 20 cells each: MIB / SIB1 read at −5 dB 20 / 20, −6 dB 20 / 18, −7 dB 16 / 1 (15 kHz); 19 / 19, 17 / 15, 14 / 0 (30 kHz); a search takes 0.3–0.7 s for a 100 ms block on an M4. |
| E103 | Live, HackRF One, VHF/UHF antenna indoors, Europe (2026-12-26) | **Read on the air:** LTE cells of three operators with SIB1; 5G cells with 15 kHz blocks (MIB and SIB1); TETRA networks (identity, slots; their calls are encrypted); FLEX pages, urgent ones marked; Bluetooth LE packets (hundreds in 12 s); a DMR carrier. LTE offsets after the clock correction 0.0 kHz (the board: ≈ −10.5 ppm). After the tour the dial, rate and mute were as before. **Not heard here, so on made-up signals only:** 5G at 30 kHz, Starlink direct to cell, SiriusXM, P25, DMR voice calls and Tier III, TETRA calls in the clear. No real identity, position or page text is kept in this repository. |
| E106 | The signal decoders' panel (2026-12-26; `test_signal_panel`, `test_pager_ble`) | 34 checks and the Bluetooth ones pass: every sender with name, maker, service; every packet byte for byte on three channels; one row's bytes; held while scrolled; 8 decoders at 6 sizes. A place with 200 devices and 45 packets a second: 0.4 ms a picture at 220 x 60. Live, HackRF One, 20 s each: 13 senders and their packets on 2402 MHz at about 39 a second, none dropped; an LTE cell with its SIB1 again at each change; no page came in 25 s, so the pager grid is proven on made-up messages only. |
| E107 | GSM (2026-12-26; `test_gsm`, `test_signal_panel`) | **Made-up cells:** all eight colour codes; 12 of 12 found from 0 dB SNR on, every block read from 3 dB (44 of 60 at 1 dB); clock errors to ±25 ppm, echoes to 3.5 symbols, 4.333 / 2.167 / 1.083 MS/s, a cell 20 dB under one 400 kHz away; offset within 25 Hz. Silence, noise, carriers, correction tones alone and impossible samples: no cell. Marked paging and access grants never come out, even in the broadcast block's place. A 1.2 s block takes 0.14 s (Apple silicon). ASan and UBSan clean. **On the air**, HackRF One, VHF/UHF antenna indoors, Europe: 18 cells in one pass over 925 to 961 MHz, 15 with their network, area and cell; in the program 7 cells of an operator in 20 s with their messages in the grid, nothing dropped. The clock error measured on them (+9.9 ppm) is the one LTE cells at 806 MHz give. 947 to 961 MHz gave none at either of two gains, and 1805 to 1880 MHz none. |
| E108 | The world maps as a globe (2026-12-26; `test_worldview`) | 34 checks pass: both forms, place and width kept there and back, a marker 101 km east and 89 km north drawn at 100 and 91 km, clicks, wheel, drag, hidden side, impossible places and headings, sizes from 1 x 1 to 300 x 100, the three screens of the program, each form saved and read again. A frame at 100 x 40 with 300 aircraft and 120 000 trail points: 4.2 ms near, 3.6 ms far (M4). |
| E104 | The Observatory, the book, the program (2026-12-26; `test_observatory`) | all pass (43 checks): the band table, the tour, carriers, the clock, a slow receiver, a clock set back, the screen at three sizes, and the whole program on the demo band: opened, closed, dial, mode, filter, rate, mute, FFT and clock back; a correction made meanwhile kept. |
| E105 | Orbits (2026-12-26; `test_orbits`) | 66 checks pass: SGP4 / SDP4 against the published verification vectors, passes, the globe, and the fetch with a `curl` of the test's own (found in the second folder of `PATH`, refused, received, too soon). The seven real addresses answered 200; later the same day the server answered 503, which the program reports. A fetch from the Orbits button then brought 1 538 satellites, on the globe and in the Overhead table. |
| E100 | HackRF tuning glitch and firmware 2026.01.3 (D73), live, macOS, M4 (2026-12-18) | HackRF One r10, VHF/UHF antenna, TV 33 (570 MHz, DVB-T2). *In TUIRadio, while shifted:* dial, `Radio::center_` and the board's frequency all 570 MHz at 10 MS/s (lldb on a `-g` build), the spectrum rotated by -2.857 MHz with TV 33's lower edge wrapped to the right, the decoder unlocked; the same 570 MHz sent again by lldb: centred at once. *Probe* (scratch tool on the driver: random retunes 569.999–570.001 MHz and rate changes 9.143/10/16/20 MS/s while streaming, auto gain on, TV 33's upper band against its lower band after each step; bad = about -25 dB, good = -3 dB). **Firmware 2024.02.1:** 10/300, 7/800, 1/800, 27/800, 35/800, 100/800, 105/800, 118/800 bad (rising as the board warmed, about 2 % to 15 % per 100 tunes over ten minutes); every RFFC5071 and MAX2837 register the firmware keeps identical on good and bad tunes (only the gain register moved, with the auto gain); the RFFC5071 readback (READSEL 0001) `0x01c9`, its lock bit 0 on good and bad; sent twice back to back no better; sent again ~30 ms after a bad tune: 26 of 27 fixed in one run, about 80 % in the warm runs. **Firmware 2026.01.3** (flashed by Gustavo, `hackrf_spiflash`), the same probe, 5 x 800 back to back from cold: **0 bad in 4000**, the worst step -5.3 dB. |
| E97 | GNSS on real hardware, first run, macOS, M4 (2026-12-15) | HackRF One (firmware 2024.02.1) on a **VHF/UHF antenna with its own amplifier**, not a GPS antenna; antenna power off; indoors, headless 180 s. **The real path works:** the HackRF at 9.143 MS/s, resampled to exactly 2.048 MS/s for GNSS, **0 gaps, 0 drops** in 180 s, DSP 7–9 %, level −32.6 dBFS, noise −69.5 dBFS steady (no interferer cut). **No satellite tracked** (0 in 180 s; the once-a-second status showed 80 different PRNs being searched: GPS, QZSS, SBAS), as expected: the antenna is linear and built for 30–1000 MHz, its amplifier for VHF/UHF. Positioning on the real sky is still open (P56): it needs an active GPS antenna outdoors. |
| E98 | GNSS weak-signal probe, real HackRF (2026-12-15) | `gnss-probe record` 30 s, the same VHF/UHF antenna indoors, antenna power off, HackRF amp on, LNA 32, VGA 50 (R6q.15): level −26.7 dBFS, clipping 0.001 %, the DC spike 7.7 dB under the total (at VGA 30 the noise was ≈ 0.9 LSB: too low for the 8-bit converter). `scan`: 1 ms × 1 s, 0 of 42 PRNs (finds down to ≈ 23 dB-Hz); 1 ms × 4 s, all 42 over the white-noise threshold at 1.14–1.18 vs 1.101 — and the codes nobody sends at 1.157: noise, refused by the reference floor (R6q.16 d), 0 of 42; Deep search 10 ms × 2 s, 0 of 42 (finds down to ≈ 19 dB-Hz; best PRN 9 at −0.1 dB). Before the fixes of R6q.14/16, the threshold underflowed (every PRN "found") and the DC spike made a peak on every code. **No GPS signal above ≈ 19 dB-Hz reaches this antenna at this spot**: a GPS antenna (or this one outdoors) is the next step. |
| E99 | GNSS weak signals on the simulator (2026-12-15; `test_gnss`, `test_gnss_e2e`) | Long search at K = 4000: threshold 1.1010 (was 1.000). 26 dB-Hz over 1.5 s on a crystal 18 ppm off: found, code within 0.05 chip; without the drift compensation 229 chips off and not found. Deep search 10 ms × 2 s: 21 dB-Hz found, Doppler within 27 Hz, a reference code on the same samples not found. Weak tracking: 20 / 22 / 27 dB-Hz held, code ≤ 0.075 chip, Doppler ≤ 4.2 Hz; 4 subframes in 40 s at 27 dB-Hz from differential bits; an absent satellite dropped in 10 s. Coarse time: 5 satellites, clock 45 s off, place 60 km off: 0.6 m H, 8.8 m V, 1.1 ms; 8 satellites 0.5 m, 11.6 m, 0.4 ms; place 500 km off: refused. End to end (8 satellites, hot start from the store): 27 dB-Hz with Deep search, a fix in 7.6 s (21.6 s before coarse time and batching), 2.4–6.6 m H after 30 s over runs (without Deep search: no fix in 30 s); 23 dB-Hz, no stored fix, the place from a guess 50 km off: a coarse-time fix in 7.6 s, 1.4–8.3 m H, 18–25 m V (without coarse time: no fix; one PRN per collection: 2 of 8 held in 30 s). Code review (independent): 8 defects fixed — stale batched finds on wide windows, a minutes-long stop (15.2 s → 0.01 s, tested), a cut RINEX line read as zeros, a blank-line memory blow-up (415 MB), an int overflow on a huge version, a 32-bit time overflow, the weak flag taken from the setting not the search, weak pseudo-ranges carrier-smoothed; each RINEX one has a test. |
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
| P1 | **No Linux build has been run.** `UsbLinux.cpp` and `AudioLinux.cpp` were only syntax-checked against stub headers written from the kernel's definitions. | Build with `make` on Linux (glibc and musl), then `make check-static`, `bin/rtl-probe`, `bin/tuiradio --headless 10`. The first `v*` tag runs D60's CI, the first Linux builds (x86_64 and arm64, GCC); `./env.sh` + `make delivery` on the Mac cross-compiles both (E89): they build, link statically and pass `file` (`src/dtv/Dvbt2Fec.cpp` lacked `#include <string>`, which GCC needs: added); 133 GCC warnings to clear (P12); not yet run on a Linux machine. |
| P2 | Static glibc and `getaddrinfo`: a host *name* for `--tcp` needs glibc's NSS libraries at run time. `getpwuid` too (E89): the user's home folder from the password database. | Use an IP address, or build with musl. |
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
| P44 | The decoder input contract is confirmed live only for DVB-T2 on the MSi2500 (E81); the other IQ decoders on a real receiver are not checked yet (on the demo band and in files they decode as before). The decoders still keep their own converters for programs that call them at other rates (at their exact rate they pass straight through: no cost in TUIRadio). In a faster-than-real-time test an OFDM decoder now locks later (ISDB-T 1.8 s instead of 0.2 s: its own pacing no longer skips input before the conversion); in real time it locks as before. Only DVB-T2 reports a clock error so far. | 2026-12-09 |
| P45 | `test_ui_layout`: "AUTO: the demo VARA station found … started on its dial" and "… confirmed it" fail on 2026-12-09 with the code before the decoder input contract too (`287d8fc`): AUTO keeps choosing the recording's second VARA-like signal 750 Hz off the beacons (7.10425 MHz) in all ten tries, intermittently (passed in the baseline and the final run the same day, failed in three runs between). The demo VARA recording's timing against the tries, not the radio: to be made deterministic. | 2026-12-09 |
| P46 | **MTX has not been heard on the air by TUIRadio.** Checked on MTX's own transmitter's audio with noise (E82), not on a radio. The wfm profile needs flat audio to 5.6 kHz: TUIRadio's NFM demodulator at 25 kHz is assumed to give it (no de-emphasis), not measured. MTX has no channel list yet. | Run `integration/on_air_test.sh` of MTX on a transceiver and listen with a stick; measure the NFM path's audio response. |
| P47 | ~~The FC0013 stick (serial 77771111153705700) asked for 3.2 MS/s delivers only 2.22 MS/s and nothing reports it~~ **Closed 2026-12-12 (D59, E88):** a rate not delivered is now reported (notice, `RATE got/asked` in the status bar, `SHORT` in `--headless`); the operator chooses the lower rate. (no drops are counted: the samples never reach the computer); 2.88 MS/s is its highest clean rate. Its crystal is 116 ppm off (`--ppm -116`, or the calibration). | Measure the delivered rate against the asked one and warn (any RTL-SDR); offer 2.88 MS/s as this stick's top. |
| P48 | **"blocks dropped" on the server is the client's link, not the receiver** (Gustavo, 2026-12-10: a HackRF One served at 2.048 MS/s, a client at 192.168.1.249 on 1090 MHz: 303 → 3,588 blocks dropped, 0.7–1.2 MB/s out). rtl_tcp sends 8-bit I/Q, 2 bytes a sample: 2.048 MS/s needs 4.1 MB/s (33 Mbit/s) to every client; the client took a quarter of it, so the server's per-client queue (120 blocks of 32 KB, ~1 s) overflowed by ~90 blocks/s. *Measured* the same day on one Mac over loopback (demo source, `--server -r 2.048`, a `--tcp` client on 1090 MHz, 25 s): 4.1 MB/s out, 0 blocks dropped on the server, 0 on the client, DSP 16 %: the server, the protocol and the client keep up. The client reads in its own thread into its own queue (`TcpSource::loop`), so a slow decoder does not slow the socket. A link that carries less than the rate drops on the server whatever the rate; since 2026-12-10 the status line shows each round's share (`dropped R of O (P %)`), so a link at a quarter of the rate reads about 75 %. | Wired Ethernet, or 5 GHz Wi-Fi close to the access point; a lower rate does not help once the link is below 4 MB/s (the HackRF's lowest is 2 MS/s). A reduced stream (the server tuning and decimating to the client's band, or 4-bit samples) would need a protocol beyond rtl_tcp: not done. |
| P15 | Calibration needs ≥ 10 dB SNR and several seconds; FM stations can be a few tens of Hz off (0.3 ppm at 100 MHz). | Average two stations; a time signal (WWV 10 MHz) needs HF. |
| P49 | ~~DATV: H.264 Main / High not decoded~~ **Closed 2026-12-11 (D57, E86):** progressive Main and High decode bit-exactly; High CABAC through DVB-S2 shows every picture the decoder alone gives. Interlaced H.264 (fields, MBAFF) stays refused. |
| P50 | DATV: no live off-air signal yet. 2026-12-11, the HackRF with Gustavo's outside antenna, `--decoder datv` 5 s each on 436–438 MHz, 1240–1300 MHz every 2 MHz and 2390–2400 MHz: no DATV anywhere (narrow carriers only), and no false lock; QO-100 needs a dish and an LNB. Verified on the modulator in `src/dtv/DatvTx` through the decoder (`test_datvtv`, `test_datv`); the 8PSK / APSK constellations only against that modulator. | A recording of a real DVB-S2 signal (QO-100 beacon) through `--iq-file`. |
| P51 | **The NBEMS modes MT63, Olivia, Contestia, MFSK, THOR and PSK-R are not decoded** (D61): MT63-2000L is NBEMS's VHF default and Olivia 8/500 its HF one, so an emergency net in those modes is heard but not read. | Port MT63 and Olivia next (each a modem of its own, with tests from fldigi-compatible signals). |
| P53 | **Galileo E1 is not received** (D62): BOC(1,1) needs at least 4 MS/s and a 4 MHz band, its 4 ms codes carry a secondary code, its I/NAV message needs a Viterbi decoder. | A 4.096 MS/s path (HackRF, MSi2500) and E1-B/C codes, then I/NAV. |
| P54 | **SBAS corrections are not applied**: SBAS satellites are acquired, tracked and shown, but their 250 sps rate-½ messages (fast and long-term corrections, ionospheric grid) are not decoded. | An SBAS message decoder (Viterbi) and the corrections in the PVT. |
| P55 | **GLONASS L1OF is not received**: FDMA 1598–1606 MHz is outside a 2.048 MS/s window at L1; PZ-90 frame and its own message. | A second channel at 1602 MHz (HackRF at 8+ MS/s, or a second tuning). |
| P56 | **GNSS not yet measured on a real sky.** E97 ran the real HackRF path (clean) but on a VHF/UHF antenna: no satellite. Every positioning number in E92–E96 is from the simulator (white noise, no multipath, no front-end filter, no real oscillator wander) and the app's real paths (the ChannelFeed, a file played back, the demo). Expected outdoors with an active antenna on an R820T stick: 40–50 dB-Hz, a cold fix in 30–60 s, 3–5 m (95 %). | A recording or a live run with an active antenna (Gustavo's), compared with a phone's fix. |
| P57 | **The globe is drawn in the application** (`SkyGlobe` makes its picture; `make check-no-render` passes, D30's intent does not). | A globe widget in Graphicx. |
| P58 | **Decoders of D75 not proven on the air** (no such signals at the test site, E103): 5G at 30 kHz, Starlink direct to cell, SiriusXM, P25, DMR voice and Tier III, TETRA calls in the clear. Readings of the standards to confirm there: P25's emergency alarm against a denial (same opcode), TETRA's security class and priority 15, Tier III layouts. | Recordings or a run in another region. |
| P59 | **LTE and 5G public warnings are not read** (SIB10–12, SIB6–8: NL-Alert, WEA, ETWS). | The scheduling in SIB1, then those blocks: broadcast to everybody, so within D75's limits. |
| P61 | **GSM decoder: done** (D79, E107). Left: of two cells on one channel only the first found is read; 850, 1800 and 1900 MHz are not proven on the air; its SNR figure ends near 20 dB (the equaliser's own error). | Another region, a recording. |
| P60 | **P25 phase 2 and simulcast are not decoded.** | A TDMA receiver; an equaliser. |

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
**MIB / SIB1**: what a mobile cell broadcasts to every telephone: its frame and width; its network, area and number.
**SS block**: 5G's synchronisation signals with the MIB. **D2C**: direct to cell, satellites that ordinary telephones
hear. **POCSAG / FLEX**: the two pager systems. **P2000**: the Dutch fire and ambulance pagers. **TETRA / P25 / DMR**:
digital radio of police, fire services and companies. **ARFCN**: a GSM
channel's number. **BSIC**: a GSM cell's colour code, two digits (network, station). **System Information**: what a GSM cell tells
every telephone, 23 bytes a message. **SDARS**: North America's satellite radio (SiriusXM). **TLE**: two
lines with a satellite's orbit; **SGP4 / SDP4**: the theory that moves it. **ppm**: a clock's error in millionths.
