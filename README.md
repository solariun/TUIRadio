# TUIRadio

A software-defined radio receiver for the text terminal, in strict C++11, on
**Linux and macOS**: one static binary (`tuiradio`), its own RTL-SDR driver (no
librtlsdr, no libusb), its own DSP, decoders and audio codecs (no third-party
libraries), and a full mouse-and-keyboard interface drawn with
[Graphicx](https://github.com/solariun/Graphicx). Every part is also a reusable
static library.

TUIRadio grew out of a C++ port of [OFFgrid-SDR](https://github.com/solariun/offgrid-sdr),
diddy-boy's browser receiver: its signal chain, decoders and demo signals are where
much of this code comes from (see *Credits*), but TUIRadio is its own program.

![TUIRadio on the demo band: FM with RDS, spectrum, waterfall, audio panel, side panel and the control bar](docs/img/main.png)

## Screenshots

All pictures are the real interface on the demo band, on a 240 x 70 terminal (`make screenshots`
makes them again, offscreen; a receiver plugged in is not listed, so no serial number shows).

| | |
|---|---|
| ![RTTY decoder printing text](docs/img/rtty.png) | ![DAB+ station list with its slide](docs/img/dab.png) |
| **Decoders:** RTTY on 41 m, the text as it is decoded | **DAB/DAB+:** the ensemble's stations, the programme text and the slide |
| ![An 80-column window](docs/img/narrow.png) | ![The Device menu](docs/img/device-menu.png) ![The Radio menu](docs/img/radio-menu.png) |
| **Any window size:** at 80 columns the toolbar and the control bar wrap, nothing is lost | **Menus:** the Device menu (choose the receiver) and the Radio menu (each action with its key) |

![The VARA HF decoder panel: timeline, decoded beacons, the selected frame's tone trace and the spectrogram](docs/img/vara.png)

**VARA HF:** the timeline of frames (data, callsign, control, tuning tone), what each carried, the selected frame's tones (or its constellation), and the last look's spectrogram.

![The ADS-B flight map: aircraft around the receiver with their trails, the aircraft table and the events](docs/img/adsb.png)

**ADS-B:** aircraft on 1090 MHz placed live on the built-in world map (arrows by track, colour by altitude, trails, range rings round the receiver), a dashboard (the nearest or selected aircraft's card, the airspace in numbers, what passes near you next), the aircraft table and the events; here the demo band's six aircraft around Schiphol.

![The GNSS screen: sky plot, C/N0 bars, satellite table, position panel, acquisition heatmap, tracking scopes, fixes and map](docs/img/gnss.png)

**GNSS:** a GPS receiver of TUIRadio's own (no GNSS library): where each satellite is in the sky, how strong it comes in, what each tracking channel is doing, the last search's code × Doppler map, the prompt I/Q and early / prompt / late scopes, and the position with its locator, DOP, CEP and 2DRMS; here a simulated sky over São Paulo, 21 s after a cold start.

![The Observatory: a card for each band, the band being visited, the globe with its satellites, mobile cells, alerts, radio networks and more](docs/img/observatory.png)

**The Observatory:** one receiver that visits every band of your region in turn, and one screen for all it finds: mobile cells, pagers, police and fire networks, Bluetooth, satellites overhead. Here an invented world, so that no real cell, message or place is shown.

![The emergency panel: clock, channels, the received text in big letters, the log](docs/img/emergency.png)

**Emergency:** one red button, and a calm screen: the clock, your region's channels, what is received in big letters, the log.

## What it does

| | |
|---|---|
| **Sources** | RTL-SDR sticks (R820T, R820T2, R828D, RTL-SDR Blog V4, the Elonics E4000 of the Nooelec NESDR SMArt XTR, and the Fitipower FC0013 of "Generic RTL2832U" sticks, 22 MHz–1.1 GHz, with gain down to −29.2 dB and an automatic gain that never clips) the **HackRF One** (1 MHz–6 GHz) and **MSi2500 boards** (the MSI.SDR clones and the first SDRplay RSP1: 100 kHz–2 GHz, 14-bit samples up to 6 MS/s, 8-bit up to 10), each through our own driver; the **Device ▾** menu (first in the toolbar, or I) lists what is plugged in and switches while running; a receiver (RTL-SDR, HackRF, MSi2500, SDRconnect, rtl_tcp) that fails, is unplugged or is not there yet is **reopened every 5 seconds** (the program keeps running, the status bar says so, and the radio carries on where it was); `rtl_tcp` servers; **SDRplay RSPs through SDRconnect** (`--sdrconnect host[:port]`); raw IQ recordings (`.cu8`, rtl_sdr's output); a demo band with simulated stations; a frequency converter in front of the receiver: an HF upconverter (`--upconverter 125M`) or a satellite **LNB** (`--lnb 9750M` for QO-100: the dial shows 10 491.5 MHz while the receiver tunes 741.5 MHz) |
| **Network server** | any receiver shared on the network (*Device > Share this receiver*, or `--server` with no interface, to leave running): rtl_tcp protocol, so TUIRadio **and** SDR++, GQRX, SDR#, OpenWebRX connect to it; announced every 2 s, and *Device > Network servers* lists what it hears (name, receiver, frequency, rate, clients) to pick and connect |
| **Modes** | WFM with stereo and **RDS** (station name, programme type, radio text, clock), NFM, AM, SAM (synchronous AM), USB, LSB, CW |
| **Display** | big frequency, mode buttons, status lights (stereo, RDS, squelch, overload, recording, mute), S-meter with peak hold and level history, spectrum (braille plot with the passband shaded), waterfall (half blocks, 9 colormaps), band list (it follows the dial: the band you are in is highlighted), controls, RDS line, status line |
| **Controls** | tuning by step / typed frequency / mouse click, step sizes 1 Hz to 1 MHz, 41 bands, volume, mute, squelch, RF gain or auto, filter width, zoom x1-x32, waterfall floor and range (auto floor), stereo/mono, bias-tee, direct sampling, ppm correction |
| **Decoders** | CW (speed learned), RTTY (shift, speed and polarity found, or **tuned by hand**: drag **S** / **M** on the audio spectrum, or set tones, shift, speed and polarity in *Settings > Decoder*), PSK31/63/125 (speed picked, AFC), NAVTEX (whole messages), DSC (ships' calls), Hellschreiber (picture); in a panel under the waterfall, or printed with `--headless` |
| **Pictures** | weather fax (60–240 LPM, automatic slant) and SSTV (Martin M1/M2, Scottie S1/S2, PD90, PD120) drawn in the panel as they arrive and saved as PNG (`tuiradio-FAX-…png`, `tuiradio-SSTV-…png`) when each one ends; **m** shows the picture big under a strip of the spectrum (m again: back in the panel), **s** cycles the pixel style: half blocks (best colour), quadrants, braille, ASCII, dots (both remembered, shared by fax and SSTV; the panel's title shows `[m - big] [s - half]`) |
| **Time and clock** | CHU, WWV/WWVH and RWM: the time and the computer clock's error (±2.5 ms); **T** (or *Set clock*) corrects the clock shown in the header (marked •), kept with its learned drift in `clock.txt` |
| **AX.25 / APRS** | packet radio at 1200 Bd (VHF, e.g. APRS 144.800 / 144.390 MHz in NFM), 300 Bd (HF) and 9600 Bd: every frame with its path, and APRS positions (also Mic-E and compressed), weather, messages, status, objects, items and telemetry in plain words; built on [AX25Toolkit](https://github.com/solariun/AX25Toolkit) |
| **Aviation** | ACARS (AM, 131.550 / 131.725 MHz …) and VDL2 (every channel 136.6–137 MHz at once): registrations, flights, labels, message text, aircraft countries |
| **ADS-B / Mode S** | aircraft on 1090 MHz (`--decoder adsb`): every Mode S reply and ADS-B squitter (DF0/4/5/11/16/17/18/20/21), callsigns, positions (CPR, global and from the receiver), altitudes (25 ft and Gillham), speeds, tracks, vertical rates, squawks, emergencies; a **live flight map** (the world's coastlines, borders and lakes built in, from Natural Earth) with the aircraft as arrows, their trails, range rings and a scale, pan and zoom by mouse and keys; an aircraft table; see [ADS-B](#ads-b-flight-map) |
| **GNSS (GPS)** | your position from the GPS satellites at 1575.42 MHz (`--decoder gnss`), all its own code: L1 C/A search, tracking, the navigation message, orbits, ionosphere and troposphere, a least-squares fix with integrity check; sky plot, signal bars, satellite table, scopes, position with Maidenhead locator, speed, heading, DOP, CEP / 2DRMS, TTFF, the map; warm and hot starts; NMEA out over a PTY or TCP (gpsd, chart plotters); the antenna power (bias-tee) for an active antenna, off until you switch it on; see [GNSS](#gnss-gps-position) |
| **SpeedX** | Gustavo's open HF/VHF data protocol ([SpeedX](https://github.com/solariun/SpeedX), MIT; `--decoder speedx`), heard as a third station: every burst's header (source and destination stations, level, SNR, frequency offset), its codewords, the short bursts (ACKs, CALL / ACCEPT / RESET / BYE with callsigns), and the datagrams the link carries rebuilt from its slots (with IR-HARQ increments), AX.25 frames among them read as AX.25 / APRS; every profile: HF-2750 (USB, floor levels too), FM voice and FM data (an FM radio's audio), SDR-25/50/100 (the stick's IQ); see [SpeedX](#speedx) |
| **MTX** | Gustavo's multi-tone data modem ([MTX](https://github.com/solariun/MTX), MIT; `--decoder mtx`): every frame heard (mode from 8-FSK to 1024-QAM, the sender, codewords decoded, SNR, frequency offset, clock error) and what it carries: the link report (who hears whom), AX.25 frames read as AX.25 / APRS, or the MTX on-air test pattern; profiles ssb (USB), nfm and wfm (an FM radio's audio); see [MTX](#mtx) |
| **Ships** | AIS on both channels at once (dial 162.000 MHz): positions, names, call signs, destinations, ETAs, sizes; `!AIVDM` sentences |
| **LoRa** | LoRa from the IQ (`--decoder lora`), the dial on the channel: any spreading factor 7–12 found at once (or one set), 7.8–500 kHz, CR 4/5–4/8, explicit header, CRC; **LoRa APRS** (433.775 MHz, SF12/125k, sync 0x12) printed as APRS; LoRaWAN's channels (sync 0x34) — the dial picks the parameters. Decodes to about −18 dB SNR at SF12 |
| **Meshtastic** | the LoRa mesh (`--decoder meshtastic`): LongFast by default or any preset (or every preset at once), packets **decrypted** with the default key (and your channel keys, base64): text messages, positions (distance and bearing), node names, telemetry, traceroutes, routing; nodes shown by name once heard. The *Meshtastic* channel tab lists the LongFast slot of every region (906.875 MHz US, 869.525 MHz EU …) |
| **D-STAR** | digital voice (`--decoder dstar`), GMSK 4800 bps from the IQ, the dial on the channel: the header (MY / UR / RPT1 / RPT2, Viterbi-corrected, CRC), the 20-character message, GPS and **D-PRS** positions, the end of each over, a last-heard list; joins mid-over from the slow data. (The voice is AMBE, a closed codec: not played.) |
| **FT8, FT4, WSPR** | the weak-signal modes, by the corrected clock (their timings also keep the clock right): every message, caller's country, distance and bearing (`--locator`), WSPR power and the stick's frequency error; the **Heard** tab sums up who you hear, band by band; beside the decoded FT8 / FT4 text a **zoomable world map** (wheel or + / −, drag to pan, Home: your locator) marks every station heard in the last 30 minutes with a locator (given, or remembered from an earlier message), coloured by signal, with a great-circle line from you to the latest slot's stations; a click on one says its locator, SNR, distance and bearing. Every decoded line ends with **what the message means** in plain words (→ G4OGR calls distant stations only (CQ DX), from IO91 · K1OGS to G4OGR: roger (R), you are -8 dB · …: CQ, QRZ, CQ DX / POTA / SOTA / TEST / continents, replies, reports, R, RRR, RR73, 73; *Decoder > Explain messages* turns it off). **p** opens the **FT8 / FT4 dashboard** under a strip of the spectrum and waterfall, which stay in sight (the decoder panel and its map keep their size; **p** again: the full spectrum); **m** shows the **map big** in the same place (its title says **[m - full]** / **[m - mini]**; a legend at its top left: SNR −24 … +10 dB by colour, dimmed = heard before the last slot): every station heard, **most heard first** (or farthest, nearest, best signal, latest), filtered by **distance** (under 500 km … over 10 000 km, DX over 3000 km), top 10 / 25 / 50 / 100, mode, band and the last 15 min … 6 h (all saved); columns call, country, locator, km, bearing, times heard, best and last SNR, bands, mode, last heard (UTC), a header click sorts; beside it the totals, the most heard and the farthest, and charts of the stations by distance and by direction; a row picked is highlighted on the map; the list scrolls (wheel, keys, or the scroll bar on its right). **m** shows the **map big** in the same place, the spectrum and waterfall a strip above it and the decoded text below (**m** again: back; while FT8 / FT4 shows, m is the map, not the next mode) |
| **Tone waterfall** | with any decoder or none (on by default; FT8, FT4, JS8 add callsigns and slot lines), a second, fine waterfall of the **sound** (0 Hz to the audio panel's span, a frequency scale on top, about 5.9 Hz a column of FFT) sits right under the band waterfall, the audio panel under it and the decoder panel below: every FT8 signal is a stripe of its own and its tones show. Each decode writes its **caller** (or the first word of free text) on its stripe, on the row where its slot ended, and a thin line marks the start of each slot (FT8 15 s, FT4 7.5 s, JS8 its speed's period). Its colours are the band waterfall's (the theme's colormap, or the one **c** picked; the WF floor and range sliders move it too). **Decode lines in colour** (FT8, FT4, JS8): a CQ / QRZ (JS8: CQ, heartbeat) in the theme's *good* colour, a call to your callsign (*Settings > Decoder > My call*) in *bad*, RR73 / 73 / RRR *dim*, the rest plain; the colour is never taken from the text, so nothing received can change how it is shown. It opens small (16 % of the band view and itself; the decoder panel at its usual size), keeps its rows, and the mouse widens it. The toolbar's **Tones** button (key **y**; lit while it is shown) hides or shows it. In the big views (**m** map, **p** dashboard, JS8's screen) the band is a strip at the top and the tone waterfall goes to the bottom. Its rows are made from the sound itself, ten a second, whatever the screen's speed (about 0.07 % of one core). **Live constellation** at its right end (when the window leaves the waterfall 60 columns): the sound mixed down at one tone (the decoder's tone for PSK, CW, HELL and the FSK mark, else the strongest tone), averaged over a symbol and drawn as bright I/Q dots with a short trail; its title names the tone (`constellation 1000 Hz`). A steady carrier is one point, BPSK two clusters (QPSK four); RTTY and other FSK a turning spot (mark) with a lump in the middle (space); CW a spot while keyed; MFSK (FT8, JS8) and voice a blob |
| **Observatory** | the toolbar's **Observatory** (key **u**): the receiver tours up to 51 bands from 87.5 MHz to 5.85 GHz by itself and one screen keeps what it finds: see [The Observatory](#the-observatory) |
| **Emergency panel** | one red **EMERGENCY** button, first on the toolbar (key **E**), turns the screen into a calm panel for stressful moments (idea from W1HKJ's NBEMS suite: flrig, fldigi, flmsg): a **big UTC clock**, your locator and IARU region, a big **REC** light; the region's **emergency and calling channels** (IARU centres of activity 3.760 / 7.110 / 14.300 / 18.160 / 21.360 and their Region 2 and 3 neighbours, 145.500 / 146.520 FM calling, NOAA Weather, marine ch 16, 121.5 aviation, CB 9, APRS, maritime distress …) on keys **1–9** or a click: the right mode and filter, squelch fully open; **A** (AUTO) finds what a signal is; the decoded text in **big letters**; a **UTC log** of every tune, received line, note (**L**) and form, written as it happens; **flmsg forms** sent over the air (`[WRAP:beg]` … `[WRAP:end]`) found, checked by their checksum and saved (✔ / ✖ damaged); **M** copies a message into an **ICS-213** form; recording starts by itself. **E** or **Esc** goes back: nothing is retuned, the log and recording go on. The region is worked out from your locator (*Region: Auto* button: R1, R2, R3, All). Not yet decoded: MT63, Olivia (NBEMS modes, next); channels this receiver cannot tune are listed dimmed at the bottom; the band strip (with the sound in its right quarter) on top |
| **DAB / DAB+** | digital radio in Band III, at any sample rate from 1.8 to 20 MS/s (an RTL-SDR's 2.048 or 2.4, a HackRF's 2 to 20; checked live at 2, 8, 10 and 20 MS/s): the ensemble, its stations (choose with **j / k** or a click), the sound (DAB+ HE-AAC and classic DAB MP2), the now-playing text, slideshow pictures and station logos; ← / → step the channels (5A … 13F) |
| **ISDB-T TV** | Brazil's digital television (ISDB-Tb; also Japan and most of Latin America), the **one-seg** programme from a 6 MHz channel's central segment, at 2.03 MS/s (an RTL-SDR or a HackRF; `--decoder isdbt`): the **TV picture** (H.264, 320x240, own decoder, bit-exact) drawn on the screen and its **sound** (AAC / HE-AAC v2), the services (**j / k**), the station and network names, now / next from the programme guide, the station's clock, and the signal: mode, guard, modulation, code rate, MER, bit errors, Reed-Solomon corrections, a constellation; **← / →** step the channels (TV 7–51), **n** scans them all, **p** swaps the TV screen (with the spectrum and waterfall as a strip above it) and the usual one. See [docs/ISDB-T.md](docs/ISDB-T.md) |
| **DVB-T2 TV** | Europe's digital television (the Netherlands' Digitenne, Germany, the UK ...), a whole 8 MHz multiplex: the decoder needs about 8.8 MS/s and gets exactly 64/7 = 9.142857 MS/s whatever the receiver runs at (a HackRF or an MSi2500 / SDRplay RSP1, local or through a TUIRadio server on wired Ethernet; `--decoder dvbt2`): every **service** by its channel number, TV or radio, **encrypted** ones marked; now / next, the network and the station's clock; the **picture** (HEVC / H.265 HD, TUIRadio's own decoder) and **sound** (AAC / HE-AAC, MPEG Layer II) of free-to-air services; the signal (FFT, guard, pilots, modulation, code rate, MER, offsets, LDPC iterations, FEC blocks) and a constellation; *View ▾ > Record TS* saves the multiplex as `.ts`. **← / →** step the channels (5–12, 21–48), **n** scans them. Checked live on five Dutch multiplexes. See [docs/DVB-T2.md](docs/DVB-T2.md) |
| **DATV** | Amateur digital TV, **DVB-S and DVB-S2** (QPSK and 8PSK / 16APSK / 32APSK, short and normal frames, pilots; `--decoder datv`): the standard, the symbol rate (25 kS/s … 2 MS/s, the hams' ladder) and the code rate are found by themselves, or set in *Settings › Decoder*; Auto finds 25 kS/s … 1.5 MS/s (the QO-100 beacon included) from any receiver running 2.4 MS/s or more, an RTL-SDR too; 2 MS/s needs the rate set, and 8 MS/s from a HackRF or an MSi. Every service named from the SDT, the **picture** (HEVC / H.265 and H.264 Baseline, Main and High: CABAC, B pictures, 8x8; interlaced H.264 is refused with the reason) and the sound through the same player as DVB-T2; the signal (MER, offset, LDPC iterations or the BER before Viterbi, FEC, packets) and a constellation; *Record TS*. QO-100 (10 491.5 MHz) with an LNB: `--lnb 9750M` |
| **VARA HF** | the Winlink modem's frames read by ear, with no VARA software (a C++11 port of vara-by-ear): every level of the 500, 2300 and 2750 Hz modes (tone-shift, PSK, OFDM), the generator seeds learned from the air, beacons (callsign, grid square, services), CQ callsign frames, control frames named, Morse IDs and the tuning tone, compressed text expanded, connected transmissions and the files sent in them saved; a panel with a timeline, the frames' tones and constellations and a spectrogram; `--vara-decode FILE` decodes a recording. The protocol is written up in [docs/VARA-HF.md](docs/VARA-HF.md) |
| **DRM** | Digital Radio Mondiale on shortwave and medium wave: every mode and bandwidth, the station's name, language and programme, AAC sound, text messages, slideshow pictures, Journaline (xHE-AAC stations are named but not yet played) |
| **AUTO** | **A** (or *AUTO*) listens about 2 s near the dial and says what the signal is (CW, RTTY, NAVTEX, DSC, PSK31, Hell, fax, SSTV, FT8, WWV, WSPR, DRM, VARA HF, AM, SSB voice to within a few Hz, NFM; DAB, airband, AIS, APRS, ACARS by frequency), then tunes, sets the mode and starts the decoder |
| **Clean-up filters** | **F** (or *Filters ▾*): noise blanker (clicks, ignition), noise reduction (low / medium / high), hum filter (50 / 60 Hz), auto notch (whistles), the **AI voice cleaner** (RNNoise, light … full), limiter with a short mute after each retune; for AM, SAM, USB, LSB (blanker and hum also CW) |
| **Signal Monitor** | **O** watches the signal you are on (up to 8 at once, measured all the time from the stick's samples): level, S/N, how often and how long it transmits ("every 10.0 s"), occupancy, fades, drift, optionally followed as it drifts; the *Monitor* tab lists them (Enter tunes, Del stops), *Monitor ▾* saves a CSV log |
| **Audio panel** | the sound you hear, measured: its spectrum (to 16 kHz in WFM, the passband in SSB/AM/CW), a 20 ms waveform (it follows the sound's size; red when clipping) and left/right level meters in dBFS; in step with the speakers (the sound card's queue is allowed for); **v** or *View ▾* shows / hides it |
| **Spectrum extras** | *View ▾*: peak hold, averaging, **new-signal alerts** (a signal where there was none for 2 minutes is announced and marked "new") |
| **Likely bands open** | the *Heard* tab starts with the HF bands probably open now (ham and broadcast), from your locator (*Setup*) and the time of day |
| **Band survey** | *Survey*: FT8 on every band from 80 m to 10 m in turn, so the Heard tab shows which bands are open |
| **Replay, IQ, snapshot** | *Replay* plays the last 20 s again (tune around in it); *Save IQ* writes them as a `.cu8` recording (`--file` plays it); *Snapshot* saves the spectrum and waterfall as a PNG |
| **Backup** | `--backup FILE` / `--restore FILE`: the settings, memories, labels and clock in one file |
| **Mouse** | everything, every key included: a toolbar under the header (**EMERGENCY** (red, the emergency panel), Device ▾, Decoder ▾, AUTO, Observatory, Waterfall (the band waterfall on/off), Tones (the tone waterfall on/off), Tune ▾, Radio ▾, Filters ▾, Monitor ▾, View ▾, Memory ▾, Tools ▾ (Emergency, ICS-213, Emergency region · Settings, Setup, Theme · Label, Log, Calibrate, Set clock, Survey · Replay, Save IQ, Save picture, Snapshot), Scan, Record, Quit (Help: F1, h, ?, *View ▾*); it wraps onto a second row in narrow windows; each menu item shows its key), OK / Cancel in prompts, the tabs, lists, sliders and check boxes; click the frequency to type one, the wheel over it tunes; click on the spectrum or waterfall to tune; click the decoder panel's title to change decoder; drag the border with the `═══` grip to resize the side bar's lists against Settings, or JS8's band activity against its messages; the bar over the tone waterfall trades rows between the band view and the tone waterfall, and the bar over the decoder panel (there with Tones off too, one size) moves the audio panel and the tone waterfall together: only the band view grows or shrinks, down to its least; in the big views, the band strip's bar and the tone waterfall's bar (all kept for the next start) |
| **Memories, labels, log** | named memories (frequency, mode, filter); your own labels drawn on the spectrum; a logbook (`logbook.csv`: UTC time, frequency, mode, level, SNR, station, notes) |
| **Scan** | the current band in its channel steps, or the memories; stops on a signal, goes on 2 s after it ends |
| **Calibration** | K on a station of known frequency (FM broadcast, a time signal): the stick's error in ppm is measured and corrected |
| **Settings** | kept between runs in `~/.config/tuiradio/settings.ini` (`--fresh` ignores them) |
| **Recording** | the sound to a 16-bit stereo WAV (R key or `--wav`) |
| **Themes** | amber (the default), orange, lime, green, cyan, vfd, blue, violet, rose, mono, light |

Not yet: playing xHE-AAC (DRM's newest codec; such stations are named and their
text and pictures shown).

### The Observatory

**In plain words.** A receiver hears one piece of the radio world at a time. The Observatory moves it for you: some
seconds of each band, the right decoder where there is one, and round again. The screen keeps what was found and how long
ago. The idea, the arrangement and several decoders' methods come from
[esp32-space-observatory](https://github.com/Keven-Crick/esp32-space-observatory) by Keven Crick.

| Part of the screen | Shows |
|---|---|
| Bands | a card for each band your receiver reaches: its spectrum, how full it is, what was heard. A click stays on it |
| The band visited | the live spectrum over the last sweep's highest and floor, the carrier being decoded, a waterfall that starts with the earlier visits |
| Mobile cells | GSM, LTE and 5G: frequency, number, network, area, strength |
| Pagers, calls, alarms | pager messages, radio calls; what is urgent in red |
| Radio networks | TETRA, P25 and DMR: name, calls, how many encrypted |
| Sky, Overhead | the turning globe and the satellites above you (**Orbits** fetches their orbits; the locator says where you are) |
| Direct to cell | Starlink satellites that telephones hear: Doppler against time |
| Bluetooth, 2.4 GHz | makers of the devices around; the quietest Wi-Fi channel |
| Satellite radio, constellation, New here | SiriusXM's carriers (North America), the last decoder's symbols, the log of what is new |

**Buttons:** *Tour*, *Hold* (stay on this band), *Pause* (the dial is yours), *Next*, *Auto* (region 1, 2, 3 or by your
locator), *Crisis* (only safety, pagers, aircraft, ships and mobile networks), *Orbits*. `u` or `Esc` goes back, with
the dial, mode, rate, sound and gain as they were. The receiver is muted while it tours.

* It works with any receiver; bands beyond its reach are left out. A HackRF One reaches all of them. LTE and 5G want
  15.36 MS/s; LTE makes do with less (an RTL-SDR at 1.92 MS/s reads the cell, not its network), 5G does not. GSM wants
  5 MS/s for all of its 3.7 MHz; an RTL-SDR reads half of that at a time.
* It measures your receiver's clock on mobile cells, corrects it while it tours and tells you the figure:
  *Settings > PPM correction* keeps it.
* **Orbits** is the only thing in TUIRadio that goes to the internet, and only when you press it: the system's `curl`
  asks celestrak.org for public orbits, at most every 2 hours. Without a connection, put a TLE file in
  `~/.config/tuiradio/satellites.tle`.
* On a small window the parts become tabs (everything at once from 200 columns).

**What it does not do.** It only receives. It reads what is broadcast to everybody or signalled in the clear; it never
decrypts, holds no keys and decodes no voice of these networks: an encrypted call is shown as encrypted (most European
police and fire networks are). Bluetooth addresses and names are shown while the Bluetooth
decoder runs and never written to disk. **Rules differ by country:** in some, reading
or passing on pager messages or radio traffic not meant for you is an offence. Check yours.

### Decoders

Press **d** and pick one (or `--decoder NAME`). As in OFFgrid-SDR, the dial
then shows the **signal's own frequency**: type the listed frequency (14.071 for
PSK31, 518k for NAVTEX, 8414.5k for DSC) and the receiver sits below it in USB so the
tones land where the decoder listens (1.5 kHz for RTTY/NAVTEX/DSC, 1 kHz for PSK and
Hell; CW uses the CW mode). A green marker on the spectrum shows where the decoder
expects the signal. **D** switches the decoder off.

Try them with no hardware: `bin/tuiradio --demo -f 7.355M --decoder rtty` (also
7.312M RTTY, 7.275M CW, 14.071M PSK31, 7.0425M PSK63, 518k NAVTEX, 8414.5k DSC,
14.0635M Hell, 7.880M fax, 14.230M SSTV, 7.850M CHU and 10M WWV time signals,
144.800M APRS, 131.55M ACARS, 136.8M VDL2, 162M AIS, 14.074M FT8, 14.080M FT4,
14.0956M WSPR, 14.110M SpeedX, 223.936M DAB (channel 12A: "TUIRadio DAB" with a DAB+ and a classic
station), 11.7M DRM ("TUIRadio" with sound, text, a picture and Journaline) and
11.75M DRM xHE ("TUIRadio X"), 7.105M VARA HF (a real recording of three stations'
beacons), 1090M ADS-B (six aircraft around Schiphol on the flight map, one squawking
7700), 473.143M ISDB-T (TV channel 14: "TUIRadio TV", a test card with a clock, its
programme guide and the station's clock)). Or tune anywhere and press **A**.

**Networks and emergencies** (IQ; the same decoders the Observatory uses, each also by itself):

| `--decoder` | Reads | Try |
|---|---|---|
| `lte` | 4G cells: network, area, cell, bandwidth, frequency offset; Starlink's direct to cell too | 796M, 806M, 816M (Europe); 751M (US) |
| `nr` | 5G cells: the same | 773M (Europe, band n28); 634.5M (US) |
| `gsm` | GSM (2G) cells: network, area, cell, colour code and every System Information message in hex; nothing sent to a phone | 926.8M, 937M, 947.4M (Europe, Asia); 881.4M (Americas) |
| `pager` | POCSAG 512 / 1200 / 2400 and FLEX 1600 / 3200 / 6400 at once: fire and ambulance alerts, hospitals | 169.65M (Netherlands, P2000); 152.0075M, 929.6625M (US) |
| `tetra` | TETRA: network, slots, calls sent in the clear, emergency priority | 390–395M, 420–430M (Europe) |
| `p25` | P25 phase 1, trunked or not: groups, callers, emergency | 769–775M, 851–861M (US) |
| `dmr` | DMR, both slots: colour code, groups, callers, emergency | 430–440M, 450–470M, 446.103M |
| `ble` | Bluetooth LE advertising: the devices and every packet in hex, drones' Remote ID | 2402M, 2426M, 2480M |
| `sdars` | SiriusXM's satellite carriers: there or not, and how clean (the programmes are encrypted) | 2330.207M (North America) |

The side list has a tab with the known channels of each. TETRA needs your receiver's clock right to about 2 kHz: set
*Settings > PPM correction* (the Observatory measures it). Proven on the air: GSM at 900 MHz, LTE, 5G at 15 kHz spacing, FLEX, TETRA's
network signalling, Bluetooth; so far only on made-up signals: P25, DMR calls, 5G at 30 kHz, direct to cell and SiriusXM.

Each of these shows a grid of what it heard, like a database program's: every column has its title, every row its
number or name. Click a title to sort (again: the other way; a third time: as it came), scroll with the wheel. Beside it,
or under it in a small window, are the bytes as `hexdump -C` shows them, hex and characters: every Bluetooth packet as it
comes, what each cell broadcasts (SIB1, System Information), each page. **Click a row** to see only its bytes, `Esc` or another click for all; scroll up in
the bytes to hold them, back to the end to go on. A phone changes its Bluetooth address about every quarter of an hour, so
it can take more than one row.

![Bluetooth: the devices and their packets (made up)](docs/img/signals-BLE.png)

![Pagers: the messages and their characters (made up)](docs/img/signals-PAGER.png)

Decoders run on a thread of their own, so a heavy decode (an FT8 or WSPR slot,
up to about a second of work) never interrupts the sound or the display.

Each decoder sets the radio as OFFgrid-SDR does (`src/app/DecoderPlan.h`):
FAX USB 1.9 kHz below; SSTV on the frequency in USB (LSB below 10 MHz, NFM above
30 MHz); TIME USB 1 kHz below, the station picked from the frequency; AX.25 in NFM
at 1200 Bd above 30 MHz, in USB at 300 Bd below.

### VARA HF

VARA is the modem Winlink stations use on HF. TUIRadio reads its frames by ear (no VARA
software): `--decoder vara` (or *Decoder ▾ > VARA*, or **A** on a VARA signal) puts the
radio in USB with the dial where VARA users quote it, the signal centred 1.5 kHz above.

* **Seeds.** VARA scrambles its tables with two generator states. The decoder learns them
  from the first two tone-shift frames it hears (a beacon is enough) and keeps them in the
  settings (`vara_seeds`), so the next start decodes at once; `--vara-seeds` gives them.
* **Phrase list.** Compressed text uses a list of 515 phrases. It is learned once, at first
  use, from the lesson recording shipped in `data/vara` (about 10 s) and kept as
  `vara-phrases.bin` in the settings folder.
* **Live, online.** The decoder runs on `modem::LiveReceiver`, the API of
  [VARA-Modem](https://github.com/solariun/VARA-Modem): the last 8 s are examined every
  2 s on a thread of their own, and each frame is reported once, about 2 s after it
  ends (control frames once what follows them is known).
* **AUTO** recognises a flat block 500, 2300 or 2750 Hz wide with sharp edges alone on the
  noise, tunes to it and starts the decoder; VARA is confirmed when a frame is decoded or the
  seeds are learned (within 90 s, else plain USB).
* **Recordings.** `tuiradio --vara-decode rec.flac` (WAV or FLAC, any rate) prints what a
  recording holds and exits; *Decode a recording…* in the Settings panel does the same into
  the decoder panel.

The panel (pictured above): a timeline of the last two minutes in four lanes (data, CQ
callsign frames, control frames, tuning tone and Morse; click a frame to select it), the
decoded text, the selected frame's tone trace (tone-shift levels) or constellation (PSK,
OFDM), and the last look's spectrogram from 0 to 3 kHz (while the seeds are being learned,
the seed search's histogram instead).

Every option is on the command line, in `settings.ini` and in the Settings panel's
**VARA** section:

| Option | Settings panel | What it does |
|---|---|---|
| `--vara-levels 1-3,7` | Levels | the levels to look for (1–17; fewer is faster) |
| `--vara-bw 500,2300` | Bandwidths | the modes (500, 2300, 2750 Hz) |
| `--vara-seeds c04586,007286` | Seeds, *Forget seeds* | the generator states (skip learning; forget to learn again) |
| `--vara-receiver loop` | OFDM receiver | OFDM frames plain demodulation cannot read: give up (plain), retry with the trellis demodulator, or let it exchange beliefs with the decoder (loop) |
| `--vara-no-control` | Control frames | skip control frames, CQ callsign frames, Morse and the tuning tone |
| `--vara-window 24` | Window (s) | live: the seconds examined at a time (4–120) |
| `--vara-threads 0` | Threads | cores for the seed and control searches (0 = all) |
| `--vara-raw` | Raw bytes | also every frame's bytes and every control frame's tones |
| `--vara-brief` | Brief | one line per frame, without its contents |
| `--vara-phrases FILE` | Phrase list, *Learn phrases again* | the phrase list file |
| `--vara-lessons FILE` | Lessons | the recording the phrase list is learned from |
| `--vara-save FOLDER` | Save to | write each connected transmission's data, the files sent in it and the broadcasts |
| `--vara-decode FILE` | *Decode a recording…* | decode a recording and print it |

### ADS-B flight map

ADS-B is how aircraft say who and where they are: every second or so each one sends its
callsign, position, altitude and speed on 1090 MHz, and answers the radar with Mode S
replies. The quickest way: the side list's **Bands** tab (**b**) > *ADS-B* (Air & sea) tunes
1090 MHz and starts the decoder. `--decoder adsb` (or *Decoder ▾ > ADSB*) starts it but tunes
nothing for you: type **1090M** (or run `bin/tuiradio -f 1090M --decoder adsb`). It needs
samples: with no receiver ("RECEIVER LOST") the map stays empty — plug in the stick, or pick
*Demo band* under *Settings > Source > Device*. The decoder centres the stick exactly on
1090 MHz and, when the rate is lower, sets **2.4 MS/s** on an RTL-SDR or **4 MS/s** on a
HackRF; any rate from 2 MS/s works (2 and 2.048 MS/s need a stronger signal: two samples a
bit are ambiguous half a sample off). Use an antenna for 1090 MHz (a 6.9 cm whip over a
ground plane does) and the most RF gain that does not light the overload lamp.

The **flight map** takes the screen, with the spectrum and waterfall kept as a strip above
it (**p** or *View ▾ > ADS-B flight map* switches between it and the usual screen; the
events then go to the decoder panel):

* **The map**: coastlines, land borders and lakes of the whole world (Natural Earth 1:50m,
  public domain, built into the program: nothing is downloaded), with each aircraft as an
  arrow pointing along its track, its callsign and altitude (flight level above 18,000 ft)
  and speed beside it, coloured by altitude (blue low to red high, grey on the ground, red
  and bold in an emergency), and its trail. Range rings every round distance around the
  receiver (**+**) and a scale bar at the bottom left.
  **Mouse:** the wheel zooms where the pointer is, a drag pans, a click on an aircraft
  selects it (its row too). **Keys** (after a click on the map): arrows pan, **+** / **-**
  zoom, **Home** goes back to the receiver.
  **As a globe:** **o** or the button in the map's corner shows the same aircraft, trails and
  rings on the turning earth with its day and night side (drag turns it, the wheel zooms); again:
  flat. The FT8 / FT4 and GNSS maps have it too, each screen keeps its own.
* **The table**: Flight (callsign), ICAO address, squawk, altitude (ft), speed (kt), track,
  vertical rate (ft/min), distance (km), seconds since last heard, messages; click a column's
  title to sort, a row to select the aircraft and centre the map on it.
* **The events**: a line when an aircraft is first heard, gives its callsign or category,
  its first position (with distance and bearing), changes squawk, or declares an emergency
  (7500, 7600, 7700, or the emergency status message).
* **The title** sums up: aircraft, how many are on the map, messages a second, the
  receiver's position.
* **The dashboard** down the right and beside the events, worked out from ADS-B alone
  (nothing is looked up on line, so no routes or schedules):
  * **One aircraft's card**: the one selected (map, table or *coming up*), else the
    nearest. Its callsign in big letters; the operator from the callsign's ICAO
    designator (about 150 airlines built in; military prefixes and the US military address
    block say "military"); the country of registration from the ICAO address; category;
    squawk and what it means (VFR, emergency, radio failure, hijack); altitude in ft and m;
    speed in kt and km/h; vertical rate in ft/min and m/s; track with its compass point;
    phase (on the ground, climbing, descending, level); distance and bearing from you;
    where and when it passes closest if it keeps its course; signal and messages.
  * **Airspace**: aircraft, on the map, airborne, on the ground, climbing, descending,
    level, military, emergencies, helicopters, messages a second.
  * **Coming up**: the aircraft that will pass within 25 km of the receiver in the next
    hour, soonest first: altitude, distance now, closest distance, minutes. Click one to
    select it and centre the map on it.

  On a narrow terminal (under 130 columns) the card, airspace and coming up sit in a row
  under the map.

**The receiver's position** gives distances, bearings and range rings, and lets one
position frame place an aircraft at once (CPR local decoding; otherwise an even and an odd
frame within 10 s are needed). It is taken from *Settings > Decoder > Receiver lat / lon*
(decimal degrees, north and east positive) or, when those are empty, from your locator
(*Setup* or `--locator`: the middle of its square).

**Settings > Decoder** (while ADS-B runs; all saved, Auto = the default):

| Setting | What it does |
|---|---|
| Receiver lat, Receiver lon | where the antenna is (decimal degrees) |
| Local from home | decode a single position frame from the receiver's position (default on; valid within 180 NM) |
| Threshold (dB) | how far the preamble's pulses must stand above the noise (default 6; lower finds weaker aircraft and wastes more time on noise) |
| Mend one bit | repair one wrong bit in DF17/18 frames by their CRC (default on) |
| Every message | one line per message in the events instead of only the events |
| Raw AVR lines | each message also as dump1090's raw line (`*8D4840D6202CC371C32CE0576098;`) |
| Forget after (s) | an aircraft not heard for this long leaves the table and map (default 300) |
| Trail (points) | positions kept per aircraft (default 400, one a second at most) |

`--headless` prints the events. The library alone: `dec::AdsbDecoder` (`src/decoders/Adsb.h`;
`feedAvr()` also reads dump1090's raw lines). How it works — the demodulator, CPR, Gillham
altitudes, the map's format — is in [docs/ADS-B.md](docs/ADS-B.md).

### GNSS (GPS position)

**In plain words.** Every GPS satellite sends on 1575.42 MHz, about 20 dB *under* the noise:
you cannot see it on the spectrum. Each one repeats its own 1023-chip code every millisecond,
with a slow 50 bit/s message on top (where the satellite is, what time it is). TUIRadio finds
each satellite by multiplying the samples by its code at every delay and Doppler, follows it,
reads its message, measures how long its signal took to arrive, and from four or more of those
works out where you are and what time it is.

```mermaid
flowchart LR
  ANT["active antenna\n(bias-tee power)"] --> SDR["RTL-SDR / HackRF / MSi2500\n1575.42 MHz, 2.048 MS/s"]
  SDR --> CUT["cut carriers\nand spurs"]
  CUT --> FIND["search\n(code × Doppler)"]
  FIND --> FOLLOW["follow\n(DLL, FLL, PLL)"]
  FOLLOW --> READ["read the message\n(orbits, clock, time)"]
  READ --> SOLVE["solve: position,\nspeed, time"]
  SOLVE --> SCREEN["the GNSS screen"]
  SOLVE --> NMEA["NMEA: PTY / TCP"]
  SOLVE --> LOC["your locator\n(when asked)"]
```

**What you need.** An **active GPS antenna** (a puck with an LNA, powered up the coax) with
a clear view of the sky; indoors it mostly will not work. A receiver that tunes 1575.42 MHz:

| Receiver | GNSS | Antenna power |
|---|---|---|
| RTL-SDR with R820T / R820T2 / R828D (Blog V3, V4), E4000 | yes | the stick's bias-tee (Blog V3/V4) |
| HackRF One | yes | its antenna port's 3.3 V |
| MSi2500 / SDRplay RSP1 | yes | none: an inline bias-tee |
| RTL-SDR with FC0012 / FC0013, ICOM transceivers | **no**: they stop below L1 (TUIRadio says so) | — |

**Using it.** *Decoder ▾ > GNSS* (or `--decoder gnss`) tunes to 1575.42 MHz and shows the
GNSS screen (**p** toggles it with the usual one).

**Antenna power is off unless you switch it on.** An active GPS antenna needs 3.3–5 V up the
coax (the header's **Bias-tee** toggle, *Settings > Decoder: GNSS > Antenna power*, or
`--bias-tee`). It is not switched on by itself: on
an antenna not built for it, one that is a DC short (a loop, a folded dipole, a whip with a coil
to ground), the DC would go straight into it. The header says *antenna power off* while it is;
when GNSS stops, the power goes back to what it was before. **Every switch that turns it on asks
first** (the header's Bias-tee, the Settings field, and *Source > Bias T*): the warning below, then
*Power on* / *Keep off*; turning it off is at once. Only `--bias-tee` does not ask (you typed it).

The screen:

* **Sky**: each satellite where it is (north up, zenith in the middle, rings at 30° and 60°,
  the 10° mask dotted); filled when in a channel, hollow when only predicted. A click picks it.
* **C/N0 dB-Hz**: one bar per channel, coloured by state (green: in the fix; accent: data read;
  yellow: searching); the dotted line at 35 dB-Hz is about where a satellite stops being usable.
* **Satellites**: PRN, state (SEARCH, PULL, TRACK, BIT, FRAME, EPH, USED, ALM), C/N0,
  elevation, azimuth, Doppler, code phase, lock, residual.
* **Position**: latitude, longitude, height, **locator**, speed, heading, DOP, CEP and 2DRMS
  (the radius holding 50 % and ~95 % of fixes), UTC, GPS time, time to first fix, and your
  stick's clock error in ppm (a free calibration). **Use as my position** makes the fix's
  locator the station's (the map centre, distances, reports). **Deep search** is the
  weak-signal receiver (below).
* **Acquisition**: the last search as a picture (code phase across, Doppler up): a satellite
  is the one bright spot. **Scopes**: the selected satellite's prompt I/Q (two dots when
  locked: the data bits), early / prompt / late bars (equal E and L: centred on the code), and
  the code loop's error. **Fixes**: the last fixes around their mean, with the CEP and 2DRMS
  circles. **Map**: the fix and its trail.
* The header says what the receiver does now, and *interference cut* when it found and
  removed a carrier or a spur near L1 (one alone would otherwise look like a dozen satellites).

Below 140 columns the parts are tabs (*Sky*, *Signals*, *Position*, *Map*).

**First fix.** From nothing (cold start) a fix takes about 30–60 s under open sky: each
satellite's orbit is sent every 30 s. What was learnt is kept in `gnss.ini` (orbits, the
last fix, the stick's clock error), so the next start is warm or hot: a fix in about 10 s.

**For other programs.** `--gnss-nmea pty` makes a pseudo-terminal that looks like a serial GPS
(its path is printed: give it to gpsd or a chart plotter); `--gnss-nmea tcp:10110` serves the
same sentences on 127.0.0.1 port 10110 (`tcp:0.0.0.0:10110` to the network, by choice). GGA,
RMC, GSA, GSV, VTG and ZDA, once a second. `--gnss-set-locator` makes the first fix your
locator. Headless works too:

```bash
tuiradio --decoder gnss --headless 600 --gnss-nmea tcp:10110 --gnss-set-locator
```

**Settings > Decoder: GNSS.** While GNSS runs, every option is in the Settings panel too, and
can be changed without restarting (a value given on the command line shows there; editing it
replaces it and is saved):

| Field | Does | Command line |
|---|---|---|
| Deep search (weak) | the weak-signal receiver (below) | — |
| NMEA output | `pty`, `tcp:PORT` or `tcp:ADDRESS:PORT`; empty: none | `--gnss-nmea` |
| RINEX orbits | a navigation file for coarse time (below) | `--gnss-ephemeris` |
| **[ Apply GNSS ]** | opens the NMEA output and reads the orbit file you typed | — |
| Fix as locator | the next fix becomes your locator | `--gnss-set-locator` |
| Antenna power | the bias-tee: asks first, with the warning below; never saved | `--bias-tee` |
| **[ Use the fix ]** | the fix's locator becomes the station's now | — |

```mermaid
flowchart LR
  C["Antenna power\nchecked"] --> Q{"warning:\nTurn it on?"}
  Q -->|Keep off| OFF["off"]
  Q -->|Power on| ON["on until GNSS stops,\nthen as it was"]
```

Under them: the antenna-power warning (3.3–5 V DC on the connector: only for an active GPS
antenna or an amplifier built to be fed through the coax) and the rough place coarse time
uses (your locator, from Setup or `--locator`).

**Weak signals (Deep search).** A satellite is far under the noise even in the open; behind
a wall, or on an antenna not built for 1575 MHz, it is weaker still. Deep search listens longer:

```mermaid
flowchart LR
  A["1 s of sky"] --> B["10 ms coherent sums\nevery free channel's PRN\n+ a code nobody sends"]
  B --> C["found only above\nthe noise floor"]
  C --> D["frequency lock,\nbits by their flips"]
  D --> E{"message read?"}
  E -->|yes| F["normal fix"]
  E -->|no| G["coarse-time fix:\ncodes + orbits"]
```

| On the simulator | Normal | Deep search |
|---|---|---|
| Finds a satellite at | ~36 dB-Hz | ~21 dB-Hz |
| Keeps it at | ~30 dB-Hz | ~20 dB-Hz |
| First fix (8 satellites, hot) | none at 27 dB-Hz | 7.6 s at 27 dB-Hz; 7.6 s at 23 dB-Hz (coarse time) |

The coarse-time fix needs no message at all, only the codes, the satellites' orbits and a rough
time and place. The orbits come from `gnss.ini` or from a RINEX navigation file you download
elsewhere (an IGS daily *BRDC* file, version 2 or 3: TUIRadio downloads nothing); the time from
the computer's clock; the place from the last fix or your `--locator`:

```bash
tuiradio --decoder gnss --gnss-ephemeris brdc3490.26n --locator GG66qk
```

The header then says *3D fix (coarse time…)*. On a HackRF, GNSS sets its gain stages for a weak
signal (amp on, LNA 32, VGA 50 dB) and puts them back at the stop.

**Is any satellite there? `gnss-probe`.** `make tools` builds `bin/gnss-probe`, which records a
HackRF on L1 and searches the recording offline, PRN by PRN, with the receiver's own search:

```bash
bin/gnss-probe record sky.cu8 30
bin/gnss-probe scan sky.cu8 --ms 2000 --coherent 10
```

It prints each PRN's margin over the threshold and over codes nobody sends (the real noise
floor), its C/N0 if found, and the weakest signal that search could have found. `simulate`
writes a simulated sky (and its orbits, `FILE.nav`) to check it against.

**Recordings.** The Recorder set to *Baseband (IQ .cu8)* (Settings > Recorder; **R** records), or *Save IQ* (the last 20 s), keeps the stick's raw IQ; play it back with
`--file NAME --center 1575.42M --rate 2048000 --decoder gnss`.

**Limits.** GPS (and Japan's QZSS) in the fix; SBAS satellites are tracked and shown but their
corrections are not applied; no Galileo or GLONASS yet. Single frequency, code only: about
3–5 m (95 %) expected under open sky; a coarse-time fix is 10–20 m (no ionosphere
correction). Every positioning number so far is from a simulated sky (spec E92–E96, E99); on
a real HackRF with a VHF/UHF antenna indoors no satellite showed above ≈ 19 dB-Hz (spec E97–E98):
a GPS antenna is still needed (spec P56). How it works, rule by rule, is spec §6q.

### SpeedX

[SpeedX](https://github.com/solariun/SpeedX) is an open data protocol and modem for HF and
VHF (OFDM levels 2–14 from BPSK 1/4 to 256QAM 7/8, floor levels F0–F4 down to −15 dB,
LDPC with incremental redundancy, a link layer that carries datagrams — AX.25 frames from
a KISS client — between many stations on one channel). TUIRadio listens to it as a third
station would: `--decoder speedx` or *Decoder ▾ > SPEEDX*. SpeedX's own receiver code is
used as it is (the submodule `external/SpeedX`).

| Profile | What to receive | The radio |
|---|---|---|
| **HF-2750** (default below 30 MHz) | an SSB transceiver's SpeedX: 54 carriers 200–2900 Hz, OFDM and floor bursts | USB 3 kHz, the dial on the station's dial frequency |
| **FM voice** (default above 30 MHz) | through an FM radio's microphone: 450–2850 Hz | NFM 12.5 kHz on the channel |
| **FM data** | through a 9600 data port: 300–5800 Hz | NFM on the channel (wider audio helps) |
| **SDR-25 / SDR-50 / SDR-100** | a HackRF running SpeedX with no transceiver: complex baseband 2–27, 3–53 or 5–105 kHz above its frequency | any mode: the decoder takes the stick's IQ; the dial on the station's frequency |

The decoder panel prints a line per burst — the time, `SOURCE>DESTINATION`, its kind (data,
ACK, broadcast, control; short bursts marked), the level (`L7 16QAM 1/2`, `F2 BPSK 1/16`),
the SNR and frequency offset SpeedX measured, and what it carried — and under it each
datagram rebuilt (`datagram 300 bytes N0CALL>N1CALL: …`; an AX.25 frame as its monitor line
and APRS meaning). Stations are named by the callsign their CALL or ACCEPT gave, else by
their 12-bit hash (`#A3F`).

* **Datagrams** are rebuilt from the start of a session: hear the CALL / ACCEPT (or a
  stream's slot 0). Data heard in the middle of a session shows its codewords and slots,
  but its datagrams cannot be cut out of the stream without its beginning.
* **Increments** (IR-HARQ): a codeword that failed is kept, as SpeedX's own receiver keeps
  it, and completed by the increments that follow it.

**Settings > Decoder** (while SpeedX runs): **Profile** (Auto: by frequency, or any of the
six), **Floor levels** (HF-2750: look for F0–F4 bursts too; default on), **Every burst**
(off: only datagrams and control messages), **Datagrams in hex**.

* **Try it:** `bin/tuiradio --demo -f 14.110M --decoder speedx` — two demo stations, N0TUI
  and N1TUI, open a session, exchange an APRS position, a text and a reply, broadcast a CQ
  and say goodbye, every 33 seconds.
* **Its own pace.** SpeedX's receiver can spend seconds on one burst (a floor burst's
  search below the noise), so it runs on a thread of its own with up to 30 s of sound
  queued; on a busy channel the lines come late, and the decoder's status says how far
  behind it is (`12 s behind`). With *Floor levels* off it keeps up easily, but floor
  bursts (SpeedX's CALLs at weak signals) are then not heard.

### JS8

TUIRadio receives **JS8**, the mode of [JS8Call](https://github.com/js8call/js8call):
`--decoder js8` or *Decoder ▾ > JS8 (JS8Call messages)*, in USB on a JS8 dial (side list,
**JS8** tab). It listens to the Normal, Fast, Turbo and Slow speeds at once, by the corrected
clock, and puts each message together from its frames. **p** shows JS8Call's main window, read
only, under a strip of the spectrum and waterfall:
* **band activity:** the text heard at each offset;
* **call activity:** the stations heard, with grid and distance;
* **messages:** each message as *from → to: text*. Messages to your call or groups (Settings)
  are highlighted. Pick a station to see its conversation only.

It does not transmit. Details: [docs/JS8.md](docs/JS8.md).

### FreeDV

TUIRadio receives **FreeDV** digital voice: `--decoder freedv` or *Decoder ▾ > FreeDV*, in USB on a
FreeDV calling frequency (side list, **FreeDV** tab: 3.625, 3.643, 5.4035, 7.177, 14.236, 18.118,
21.313, 24.933, 28.330 MHz). It listens for **1600**, **700D** and **700E** at once, follows the
mode that gives clean frames, and plays the speech in place of the radio's sound. When nothing is
in sync it is silent; with *Squelch* off you hear the band. The decoder panel shows the mode, SNR,
frequency offset and the share of clean frames, plus the sender's text (usually its callsign).
DATA goes on as it starts. FreeDV 2020 and RADE are not received: they need neural vocoders
(LPCNet, RADE) that are not ported. Details: [docs/FreeDV.md](docs/FreeDV.md).

### MTX

[MTX](https://github.com/solariun/MTX) is a multi-tone data modem: FT8's Costas sync
stretched over every tone of the channel at once (72 to 115 OFDM carriers), 14 modes from
FT8-like 8-FSK to 1024-QAM with LDPC, and a KISS modem that carries AX.25 and TCP/IP between
stations taking turns on one channel. TUIRadio listens to it: `--decoder mtx` or
*Decoder ▾ > MTX*. MTX's own receiver code is used as it is (the submodule `external/MTX`).

| Profile | What to receive | The radio |
|---|---|---|
| **ssb** (default below 30 MHz) | an SSB transceiver's MTX: 72 carriers 359–2609 Hz | USB 3 kHz, the dial on the station's dial frequency |
| **nfm** (default above 30 MHz) | through an FM radio's microphone and speaker: 86 carriers 328–3016 Hz | NFM 12.5 kHz on the channel |
| **wfm** | through an FM radio's 9600 data port: 115 carriers 258–5648 Hz | NFM 25 kHz on the channel (flat audio to 5.6 kHz) |

The decoder panel prints a line per frame — the time, the mode (`64QAM-5/6`), the sender
(`from #3`: the station's id in MTX's turn-taking), the codewords decoded (`5/5`), the SNR,
frequency offset and clock error MTX measured — and under it what the frame carried: the
**link report** (`link report from 3: hears 1 at 18.5 dB`), each **AX.25 frame** as its
monitor line and APRS meaning, other link frames as text, or the **test pattern** of MTX's
on-air test (`test pattern: MTX TEST DE N0CALL ssb 64QAM-5/6 #9`). Codewords that failed
are counted; link frames after the first failed codeword are not shown (their lengths are
lost with it).

**Settings > Decoder** (while MTX runs): **Profile** (Auto: by frequency, or ssb, nfm,
wfm), **Link frames in hex**. MTX has not been heard on the air by TUIRadio yet (spec P46).

### Files

| File | Contents |
|---|---|
| `~/.config/tuiradio/settings.ini` | the last frequency, mode, volume, theme, ppm …, the memories, the labels, each band's last frequency (plain text; written on exit) |
| `~/.config/tuiradio/logbook.csv` | the log, one line per entry, for any spreadsheet |
| `~/.config/tuiradio/emergency/emergency-YYYYMMDD.log` | the emergency log (UTC): `2026-12-12 14:31:02Z TUNE 14.300.000 USB …`, `RX`, `NOTE`, `FORM`, `ICS213`, `REC`, `WATCH`; appended a line at a time. With *Crisis watch* it also holds the alerts heard, pager texts included, which can name people: it stays on this computer |
| `~/.config/tuiradio/satellites.tle` | satellites' orbits (TLE), fetched by the Observatory's *Orbits* or put there by hand |
| `~/.config/tuiradio/emergency/forms/` | forms received over the air (`YYYYMMDD-HHMMSS-name`, `-damaged` when the checksum fails) and ICS-213 messages copied by hand; never over another file. The emergency recording goes beside the log unless the Recorder has a folder |
| `~/.config/tuiradio/clock.txt` | the clock correction, its source and history (the PC clock's drift) |
| `~/.config/tuiradio/gnss.ini` | what the GNSS receiver learnt (orbits, almanac, ionosphere, UTC, the last fix, each stick's clock error): the next start is warm or hot; read as untrusted text |
| `tuiradio-FAX-…png`, `tuiradio-SSTV-…png`, `tuiradio-DAB-…png`, `tuiradio-…wav` | pictures and recordings, in the directory tuiradio was started from |
| `tuiradio-…cu8`, `tuiradio-snapshot-…png`, `tuiradio-monitor-…csv` | saved IQ (*Save IQ*), screen pictures (*Snapshot*), the Signal Monitor's log |
| `~/.config/tuiradio/vara-phrases.bin` | VARA's text-compression phrase list, learned at first use from `data/vara/lessons.flac` |
| `data/maps/world-50m.bin` | the world map the ADS-B screen draws (Natural Earth, public domain), built into the program; `tools/mapgen.cpp` makes it ([data/maps/README.md](data/maps/README.md)) |
| `data/vara/` (installed: `share/tuiradio/vara/`) | the VARA recordings: the lessons the phrase list is learned from, and the demo band's beacons (`TUIRADIO_DATA=dir` points elsewhere) |

`$XDG_CONFIG_HOME` moves them, and `TUIRADIO_CONFIG=dir` overrides the directory.

## Build

```bash
git clone https://github.com/solariun/TUIRadio.git
cd TUIRadio
git submodule update --init   # Graphicx and SpeedX (SpeedX's own submodules are not needed)
make
```

Only a C++11 compiler and `make` are needed: no libraries. (`git clone --recursive` works
too; it also fetches SpeedX's own submodules, which TUIRadio does not use.) Every `make` first fetches / updates the submodules (`git submodule update --init --recursive`); `make UPDATE=0` skips that.

- **Linux:** the binary is **fully static** (`-static`): copy `bin/tuiradio` to any
  Linux of the same CPU architecture. USB uses the kernel's usbfs and sound the
  kernel's ALSA interface directly. Needs the kernel headers that come with every
  compiler setup (`linux-libc-dev` on Debian/Ubuntu, `linux-headers` on Alpine).
  `make STATIC=0` links dynamically. A glibc static build warns that `getaddrinfo`
  needs glibc's NSS at run time: that only affects `--tcp` with a host *name*
  (an IP address always works); building with musl (Alpine) avoids it.
- **macOS:** Apple does not ship a static C library, so no Mac program can be
  100% static. `bin/tuiradio` links only libraries that are part of macOS itself
  (libSystem, libc++, IOKit, CoreFoundation, AudioToolbox); nothing to install.
  `make check-static` shows the list.

### Download, or build the release binaries yourself

Each version tag (`v1.2.3`) gets ready-made binaries on its
[GitHub release](https://github.com/solariun/TUIRadio/releases), built by CI
(`.github/workflows/release.yml`, which runs only when a `v*` tag is pushed):

| File | For |
|---|---|
| `tuiradio-linux-x86_64` | any 64-bit PC Linux, fully static |
| `tuiradio-linux-arm64` | any 64-bit ARM Linux (Raspberry Pi 4/5 on a 64-bit system, ...), fully static |
| `tuiradio-macos-universal` | macOS 11 or later, Apple silicon and Intel |
| `SHA256SUMS` | `shasum -a 256 -c SHA256SUMS` checks the downloads |

```bash
chmod +x tuiradio-*
xattr -d com.apple.quarantine tuiradio-macos-universal   # macOS, after a browser download (the binary is not notarised)
```

The same files from your own terminal (macOS: all three; Linux: both Linux ones):

```bash
./env.sh          # once: installs the compilers (macOS: GCC cross toolchains into toolchains/; apt on Debian/Ubuntu)
make delivery     # delivery/tuiradio-* and delivery/SHA256SUMS
```

`make delivery` builds with `-O3 -DNDEBUG`, no debug information, strips each binary
and refuses one that is not static (Linux) or links anything outside macOS (Mac).
`make delivery DELIVERY_TARGETS=linux-arm64` builds just one (`macos-universal`,
`macos-arm64`, `macos-x86_64`, `linux-x86_64`, `linux-arm64`); `./env.sh linux-arm64`
installs just what that one needs. On a Mac the Linux binaries come from GCC cross
compilers (glibc, as on the CI's Ubuntu runners), so the `getaddrinfo` note above applies.

`make tools` builds `bin/rtl-probe`, `bin/hackrf-probe` and `bin/msi-probe` (find a stick or a
board, stream 2 s, report the rate) and `bin/dvbt2-testfile` (a DVB-T2 multiplex with
sound as an IQ file, to try the DVB-T2 decoder with no antenna:
[docs/DVB-T2.md](docs/DVB-T2.md)); `make test` runs every test.
`bin/tuiradio --list` shows every RTL-SDR stick, HackRF and MSi2500 board; `--device N`,
`--hackrf N` or `--msi N` picks one. Without one of those, TUIRadio opens the stick or
board used last (saved by serial as `device`, with its sample rate) when it is
plugged in; else the first RTL-SDR stick, else the first HackRF, else the first MSi2500
board. A sample rate
a stick cannot run (a HackRF's 20 MS/s on an RTL-SDR) is refused and the stick
stays at its own. A rate a receiver accepts but does not deliver (some sticks asked for 3.2 MS/s
send 2.22) is reported: a notice and `RATE got/asked MS/s` in the status bar; choose a lower rate. `-g DB` takes -50 to 120 dB (a gain may be negative: an FC0013 stick
goes down to -29.2 dB; its `-g auto` is TUIRadio's own control, which never clips the
ADC). On a HackRF, `-g DB` is split over LNA, VGA and amplifier, and `-g auto`
turns on the driver's software gain control. An MSi2500 board's gain is three stages too
(LNA 24 dB, mixer 19 dB, IF 0–59 dB); the board has no gain control of its own, so TUIRadio's
*Auto gain* looks at the level four times a second and moves the total (6 dB down at once
when it clips, 2 dB at a time towards -30 dBFS otherwise).

### HackRF: firmware 2026.01.3 or newer

On older HackRF firmware the board can **tune 2.857 MHz off** after a retune or a sample-rate
change: the whole spectrum shifts (a DVB-T2 channel drawn too low, wrapped round the edge) and
decoders lose lock; it comes and goes, more often as the board warms. It is a fault of the
board's mixer locking, fixed in firmware **v2026.01.3** ("Fix mixer frequency lock failures";
measured: 1–118 bad tunes in 800 on 2024.02.1, 0 in 4000 on 2026.01.3, spec E100). TUIRadio reads
the firmware version when it opens the board: on an older one the status bar shows
`HackRF firmware … is older than 2026.01.3` and a notice says why (`--headless` and `--server`
print a `warning:` line). To update, download the release from
[github.com/greatscottgadgets/hackrf/releases](https://github.com/greatscottgadgets/hackrf/releases),
then press the board's RESET button after flashing:

```bash
hackrf_spiflash -w firmware-bin/hackrf_one_usb.bin
hackrf_info
```

`hackrf_info` should then show `Firmware Version: 2026.01.3` or newer.

### Linux: give your user the stick

```bash
echo 'blacklist dvb_usb_rtl28xxu' | sudo tee /etc/modprobe.d/rtl-sdr-blacklist.conf
echo 'SUBSYSTEM=="usb", ATTRS{idVendor}=="0bda", ATTRS{idProduct}=="2838", TAG+="uaccess"' | sudo tee /etc/udev/rules.d/70-rtlsdr.rules
echo 'SUBSYSTEM=="usb", ATTRS{idVendor}=="1d50", ATTRS{idProduct}=="6089", TAG+="uaccess"' | sudo tee /etc/udev/rules.d/70-hackrf.rules
echo 'blacklist msi2500' | sudo tee /etc/modprobe.d/blacklist-msi2500.conf
echo 'SUBSYSTEM=="usb", ATTRS{idVendor}=="1df7", ATTRS{idProduct}=="2500", TAG+="uaccess"' | sudo tee /etc/udev/rules.d/70-msi2500.rules
sudo udevadm control --reload-rules && sudo udevadm trigger
```

Then unplug and replug the stick. `TAG+="uaccess"` gives the stick to the user
logged in at the machine; on a headless system use `GROUP="plugdev", MODE="0660"`
and add yourself to that group instead. TUIRadio never needs root. (`tuiradio` also detaches the TV driver by itself
when it can.) Sound: `tuiradio` opens the ALSA device directly; when PipeWire or
PulseAudio already owns it (the usual desktop), it plays through `pw-cat`,
`pacat` or `aplay` instead. `--audio hw:1,0` or `--audio pipe:COMMAND` chooses.

## Use

```bash
bin/tuiradio                          # first stick, 100 MHz WFM
bin/tuiradio -f 94.0 --theme vfd      # a station, another look
bin/tuiradio -f 7.1M -m lsb --direct 2   # 40 m on a stick without the V4's HF input
bin/tuiradio --tcp 192.168.1.20:1234  # an rtl_tcp server
bin/tuiradio --file capture.cu8 --center 145.8M --rate 2.048
bin/tuiradio --demo                   # no hardware: simulated stations
bin/tuiradio --headless 10 -f 94.0    # no interface: one status line per second
```

`tuiradio --help` lists every option.

### The Settings panel

The side bar's **Settings** panel has the receiver's options in sections, like SDR++'s
side bar (click a section's title to fold it; **[-]** / **[+]** at the panel's top right fold
or open them all; **,** or *View ▾ > Settings* shows it in place of the spectrum in narrow
windows). Display comes right under Radio:

![The Settings panel: Source and Radio sections](docs/img/settings.png)
![The Frequency Manager and Band Plan sections](docs/img/frequency-manager.png)
![The Display section: theme, color map, trace and trace color](docs/img/display.png)
![The spectrum with the band plan strip and a bookmark](docs/img/bandplan.png)
![The same spectrum with Trace: ASCII](docs/img/trace-ascii.png)
![RTTY: the Decoder section](docs/img/rtty-decoder.png)
![RTTY: S and M on the audio spectrum](docs/img/rtty-audio.png)

| Section | Options |
|---|---|
| **Source** | only what the current receiver has. Every receiver: device (and *Refresh devices*), sample rate, PPM correction, **IQ correction** (removes the DC offset), **Invert IQ** (puts a mirrored spectrum right), offset mode and MHz (SpyVerter, Ham It Up, the QO-100 Ku LNB at 9750 MHz, or a custom one: a negative offset is an LNB). **RTL-SDR:** direct sampling (off / I / Q), gain, tuner AGC, bias-T, **offset tuning** (E4000: moves the DC spike out of the band), **RTL AGC** (the RTL2832U's digital AGC). **HackRF:** **baseband filter** (Auto or 1.75–28 MHz), **LNA gain** (0–40 dB, steps of 8), **VGA gain** (0–62 dB, steps of 2), **Amp** (+14 dB), **Auto gain** (the driver's software control), bias-T (antenna power). **MSi2500:** IF filter (Auto or 200 kHz–8 MHz) as *Baseband filter*, **LNA gain** (0 / 24 dB), **IF gain** (0–59 dB), **Mixer** (+19 dB), **Auto gain** (TUIRadio's). The HackRF keeps its own gain (default LNA 16, VGA 24, amp off, as SDR++), so switching receivers never carries one board's gain to the other |
| **Radio** | mode (WFM, NFM, AM, SAM, USB, LSB, CW, **DSB**, **RAW**), bandwidth, snap interval (the tuning step), de-emphasis (none / 50 / 75 µs), squelch, noise reduction, **high pass** (300 Hz), **low pass** (WFM 15 kHz), stereo, **decode RDS**, volume |
| **Display** | **theme** and **color map** (also t and c), zoom, waterfall floor and range, **trace color** (*Theme*, the default, follows the theme; or a colour of your own for the spectrum's line and glow only), **trace** of the spectrum (the sound's spectrum below is always a thin line) (*Shaded*, the default: a thin dotted line over a soft glow of the theme's colour, brighter for stronger signals, as on a radio's display; *Line*: the dots alone; *Filled*; *ASCII*: the line in plain characters `' - _ |` over the same glow, for terminals or fonts without braille; *ASCII line*: those characters alone; *Dots*: the line over a halftone of braille dots, denser and brighter higher up, as a fastfetch logo. *Line*, *ASCII line* and *Dots* leave the background as it is), hide the DC spike |
| **Frequency Manager** | named lists of bookmarks, as SDR++'s: choose, *New list*, *Rename list*, *Delete list*, *On spectrum* (draw this list's bookmarks), the list's bookmarks (*Add here*, *Edit*, *Remove*, *Apply* tunes to one), **Import / Export in SDR++'s own JSON** (a list export, or SDR++'s `frequency_manager_config.json` with every list), *Bookmark names* at the top, bottom or off |
| **Band Plan** | SDR++'s 21 band plans (built in) or your own (`~/.config/tuiradio/bandplans/*.json`), drawn as a coloured strip with the band names along the spectrum (amateur red, aviation green, broadcast blue, marine cyan, military yellow); plan, position (top / bottom), on / off, the plan's country and author |
| **Decoder** | while a decoder runs, its controls; **Auto** everywhere by default (what the decoder finds), anything can be set by hand, saved, and *Reset to Auto* puts it back. **CW:** tone, filter width, tone filter, speed 5–60 WPM, sensitivity (Weak for faint signals). **PSK:** tone (anywhere now), AFC, PSK31/63/125, squelch (Normal / Weak / Off). **NAVTEX / DSC:** space tone (mark 170 Hz above), polarity. **HELL:** tone, speed trim (straightens a slanted picture). **FAX:** LPM, auto slant, slant, centre, invert, *Start now* / *Stop* / *Shift*. **SSTV:** tone offset, slant tracking, force a mode and *Start mode now* (a picture whose VIS was missed). **TIME:** station. **AX.25:** speed, slicers, tone offset. **FT8 / FT4:** deep decoding, passes, band, my call. **WSPR:** search range, effort. **JS8:** speeds (Normal, Fast, Turbo, Slow), deep decoding, band, my call, my groups ([JS8](#js8)). **FreeDV:** mode (Auto, 1600, 700D, 700E), squelch ([FreeDV](#freedv)). **VDL2:** messages only. **AIS:** NMEA in text. **SpeedX:** profile, floor levels, every burst, hex ([SpeedX](#speedx)). **LoRa:** spreading factor (or search SF7–12), bandwidth, sync word, payload in hex. **Meshtastic:** modem preset (LongFast … ShortTurbo, or every preset), channel key (base64, beside the default key), payload in hex. **D-STAR:** slow data in hex. **ADS-B:** receiver position, local decoding, threshold, bit repair, every message, raw lines, forget time, trail length ([ADS-B](#ads-b-flight-map)). **GNSS:** deep search ([GNSS](#gnss-gps-position)). The tone decoders' frequencies are marked on the audio spectrum (T, S/M, B/W, Y/L) and dragged to tune. **RTTY:** Tones (Auto / Manual / **Auto + lock**: the two peaks found in the audio and the dial moved to follow them, the pair centred so the dial reads the signal's frequency), Mark and Space (Hz), Shift (Auto, 170 … 850 Hz), Speed (Auto, 45.45 … 300 baud), Polarity (Auto / Normal / Reverse), *Grab signal* (the pair found becomes Manual, to fine-tune), *Reset to Auto*. The markers **S** and **M** on the audio spectrum show the two tones; drag one to move it, drag between them to move both; dragging one past the other flips the polarity, and the panel follows |
| **VARA** | levels, bandwidths, seeds (*Forget seeds*), OFDM receiver, control frames, window, threads, raw bytes, brief, phrase list (*Learn phrases again*), lessons, *Decode a recording…*, save folder (see [VARA HF](#vara-hf)) |
| **Recorder** | audio (WAV) or **baseband** (raw IQ `.cu8`, plays back with `--file`), the folder, and the **name template** (`$t` type, `$f` frequency, `$h $m $s` time, `$d $M $y` date; never a path); *Start / stop* (also R and *Record*) |

Everything is saved with the other settings (except bias-T, which powers the antenna: switching it on asks first, with a warning).

### Keys and mouse

Every key also has something to click. The everyday controls are always on
screen, at every window width, in the **control bar** under the toolbar (the
bottom row here):

![The header, the toolbar and the control bar](docs/img/controlbar.png)

Click ◀ or ▶ (or turn the mouse wheel over a box) to change it; *Gain* below
its lowest step is automatic. The toolbar's menus list every other action
with its key.

| Key | Does | Mouse |
|-----|------|-------|
| ← / → | tune one step (Shift: ten) on the step's grid: with 1 kHz, 1.333.600 goes up to 1.334.000 and down to 1.333.000; with DAB, ISDB-T or DVB-T2, the next / previous channel | *Freq* ◀ ▶; *Tune ▾*; click or drag on the spectrum or waterfall; the wheel over them or over the frequency |
| ↑ / ↓ | larger / smaller step | *Step* ◀ ▶ (**[match]** beside it: the step = the bandwidth); *Tune ▾* |
| PgUp / PgDn | ±1 MHz | *Tune ▾* |
| Enter or f | type a frequency (`94.0`, `7074k`, `145.8M`, `1090 MHz`) | click the frequency; *Tune ▾* |
| 1 … 9, m | WFM, NFM, AM, SAM, USB, LSB, CW, DSB (both sidebands), RAW (the channel's I and Q as left and right); next mode | the mode buttons; *Tune ▾* |
| 0 | **DATA**, as a transceiver's USB-D: the sound as it is for a digital mode. The clean-up filters and the audio high-pass are bypassed (grayed out in Settings and the Filters menu until DATA is off), SSB opens to at least 3 kHz, and an ICOM goes into its own data mode. Every digital decoder (all but CW) turns DATA on as it starts, with its bandwidth and a high enough sample rate, and turns it back off when it stops if it was off before; DATA set by hand stays. | the **DATA** button before the modes; *Tune ▾* |
| b | the side list: Bands, Memories, Log, Heard, Monitor tabs, and while a decoder runs a tab named after it with **the channels known to carry it** (FT8 dials, fax and NAVTEX stations, APRS by region, ACARS channels, DRM broadcast bands, Winlink segments for VARA...; Enter tunes there) (← → change tab, ↑ ↓ Enter) | click a tab or a line; *View ▾* |
| Tab / Esc | move through the side controls / give the keys back to tuning | (keyboard focus only) |
| + / -, space | volume, mute (in the TV big panel space is the next programme instead) | *Vol* ◀ ▶, *Mute*; the Volume slider; *Radio ▾* |
| space (TV big panel) | ISDB-T, DVB-T2, DATV: the next programme with a picture in this channel, wrapping; the channel badge (number and name in big letters, top left) shows for 5 s on every change and whenever the big panel opens | *View ▾ > Next TV programme*; *Services* |
| g / G, a | RF gain down / up, automatic gain | *Gain* ◀ ▶ (below the lowest: auto); the RF gain slider, Auto gain box; *Radio ▾* |
| s / S | squelch down / up | *Squelch* ◀ ▶; the Squelch slider; *Radio ▾* |
| w / W | filter narrower / wider | *Filter* ◀ ▶; the Filter slider; *Radio ▾* |
| z / Z | zoom the spectrum and waterfall in / out | the Zoom slider; *View ▾* |
| [ ] { } | waterfall floor, waterfall range | the WF floor / range sliders; *View ▾* |
| t, c | next theme, next waterfall colors | *Theme*; *View ▾* |
| v | the audio panel (the sound's spectrum, waveform and L/R levels); every band strip (big views, the emergency panel, the TV, the flight map, the FT8 / FT4 dashboard and map, JS8) and a band view with no room for the audio panel under it (Tones on or off) carry the sound's spectrum in their right quarter instead: one minimal view everywhere, `[ spectrum + waterfall \| sound ]`, the spectrum never under 4 rows | *View ▾* |
| y | the tone waterfall (the sound's own waterfall) on or off | the toolbar's **Tones**, *View ▾* |
| E | the **emergency panel** (on / off) | the toolbar's red **EMERGENCY**, *Tools ▾* |
| u | the **Observatory** (on / off); Esc closes it too | the toolbar's **Observatory**, *Tools ▾* |
| *Crisis watch* (in the emergency panel) | the receiver looks at pagers, police and fire networks, aircraft, ships and mobile networks in turn; what is urgent is shown in red and written to the emergency log | the button beside *Region* |
| 1 … 9, M, Esc (in the emergency panel) | tune emergency channel 1 … 9; an ICS-213 message form; back to the normal screen (the log and recording go on) | click a channel; *Region* button; *Save* / *Cancel* on the form |
| Y | the band waterfall on or off (the spectrum takes its rows) | the toolbar's **Waterfall**, *View ▾* |
| R | record the sound to `tuiradio-DATE-TIME.wav` | *Record* |
| d / D | decoder menu / decoder off | *Decoder ▾* (*Off*); click the decoder panel's title |
| m | FT8 / FT4 showing: the map big / beside the text; otherwise the next mode | *View ▾ > FT8 / FT4 map, big*; the mode buttons |
| p | ADS-B: the flight map / the usual screen; GNSS: the GNSS screen / the usual screen; ISDB-T, DVB-T2, DATV: the TV screen / the usual screen; JS8: the JS8 screen (band activity, call activity, messages) / the usual screen; FT8 / FT4: the dashboard / the spectrum (a full view keeps the spectrum and waterfall as a strip above it) | *View ▾ > ADS-B flight map* or *TV picture*; on the map: wheel, drag, click; arrows, + / -, Home |
| o | ADS-B, FT8 / FT4, GNSS: the world map flat / as the turning globe (each screen keeps its own) | the **Globe** / **Flat** button in the map's corner; *View ▾ > World map as a globe*; on the globe: drag, wheel, click |
| M, Del | save a memory here (named after the RDS station when there is one) / delete the selected memory | *Memory ▾* |
| l | label this frequency on the spectrum (empty text removes it) | *Label* |
| L | log what you hear (with your notes) | *Log* |
| n / N | scan this band / the memories (Esc or any tuning key stops); with ISDB-T or DVB-T2, n scans the TV channels | *Scan*; *Memory ▾* |
| K | calibrate on a station of known frequency | *Calibrate* |
| T | set the clock from the time decoder's last full time code | *Set clock* |
| A | AUTO: find out what the signal near the dial is, and set everything for it | *AUTO* |
| F | the clean-up filters | *Filters ▾* |
| O, Del | watch this signal (Signal Monitor) / stop watching the selected one (Monitor tab) | *Monitor ▾* |
| j / k | DAB, DRM, ISDB-T, DVB-T2: next / previous station | click the station; *Tune ▾* |
| F1, h, ? | help | *Help*; *View ▾* |
| q | quit | *Quit* |

The side panel (sliders, lists) needs a window at least 90 columns wide; below
that the control bar and the menus still have every one of its actions. `--no-mouse` leaves the
mouse to the terminal (text selection).

### ICOM transceivers

An ICOM radio can be TUIRadio's receiver, over its **network remote** (IC-705, IC-7610,
IC-7300MK2, IC-9700, IC-R8600, IC-905, IC-7851; the original IC-7300 through an RS-BA1 / wfserver server) or its
**USB cable** (CI-V on the radio's serial port, sound from its USB audio). Add it in
*Device ▾ > ICOM radios...* (also *Settings > ICOM radios*):

* a name;
* network or USB;
* for the network: the address, the radio's Network User name and password (shown as dots);
* for USB: the serial port and baud rate;
* the model and CI-V address: **AUTO** by default (the radio is asked which it is).

Then press *Connect to it*. *Device ▾ > ICOM radios...* lists the saved radios: pick one
for **Connect**, **Edit** or **Delete**, or **New radio...**. Profiles can be edited, saved, deleted and picked again later,
and each one also appears in *Settings > Source > Device* and the *Device* menu. They are
kept only on this computer, in `icom.ini` (readable by you alone, not in `--backup`).

The radio demodulates and TUIRadio:

* shows the radio's own band scope (up to ±500 kHz around the dial; *Settings > Source > Scope span*) as the spectrum and waterfall (a radio without a scope: its sound's spectrum);
* plays it;
* feeds it to the decoders (FT8 straight from the rig);
* tunes the radio and sets its mode;
* follows its dial when you turn it;
* shows its S-meter in the status bar.

TUIRadio transmits only when you press **⚡ TUNE ATU** in the control bar: the radio's
antenna tuner runs, as with its own TUNE key, sending a low carrier for a few seconds. Details, the protocol and the radio's settings are in
[docs/ICOM.md](docs/ICOM.md).

### Network server

Any receiver TUIRadio opens (RTL-SDR, HackRF, SDRconnect, a file, the demo band) can be
shared on the local network, and found from other computers.

**Leave a server running** (no interface, no sound, no DSP: a Raspberry Pi serves a HackRF):

```bash
tuiradio --hackrf 0 --server
```

```bash
tuiradio --server --server-name shack-pi --server-port 1234 --server-clients 4
```

It prints a line every 10 s (receiver, frequency, rate, clients, MB/s) and one when a client
comes or goes, reopens the receiver when it is unplugged and plugged back, and stops on
Ctrl-C (or SIGTERM: run it under systemd or launchd). `--server-bind ADDRESS` serves on one
address only.

**Antenna power over the network.** A client cannot switch the server's antenna power
(bias-tee: 3.3–5 V DC on the connector) **on**: SDR++, GQRX and SDR# send their bias-T setting
when they connect, and rtl_tcp has no password, so anyone on the network could put DC on
whatever antenna the server has. A client's *off* is always honoured. `--server-bias-tee`
lets clients switch it on; use it only when the server's antenna is built to be fed through
the coax (an active GPS antenna, a mast-head amplifier). It is never saved.

**From the interface:** *Device > Share this receiver on the network* serves the receiver you
are using, as well as showing it (status bar: `SHARED :1234 · N clients`); it is shared
again at the next start until you turn it off.

**Connect:** *Device > Network servers...* opens a list of the servers announced on the
network (every 2 s, on UDP 41235): name, receiver, frequency, sample rate and clients; it
stays fresh while open. Highlight one (↑ ↓) and press Enter (or click it). *Type an
address* reaches a server the announcements do not (another subnet: `host:1234`), as does
`--tcp host:1234`. While connected, *Settings > Source > Device* shows it as `Network: host:port`, and *Sample rate* offers 0.5 MS/s up to the top rate of the receiver on the server (its announcement says it: a HackRF 20 MS/s, an MSi 10, an RTL-SDR 3.2). A rate the receiver cannot run itself (a HackRF below 2 MS/s, an RTL-SDR between 0.3 and 0.9) is made by the server: it runs the receiver at a whole multiple and sends one sample in N after a filter, and its status line says so (`0.500 MS/s (device 2.000 MS/s / 4)`). A low rate also needs less of the network: 0.5 MS/s is 1 MB/s. The client rides out a jittery network (Wi-Fi stalls of 100–250 ms are common): a 4 MB socket buffer, a queue of about a second of samples, and a jitter buffer of sound (0.4 s to start) held level by playing a fraction of a percent faster or slower instead of dropping blocks; if it ever runs dry, the cushion is laid again at once and made deeper (up to 1 s). The server keeps up to about 1.5 s per client and a 4 MB send buffer; its status line (`--server`, every 10 s) ends in `dropped R of O (P %), T total`: the blocks dropped in those 10 s, of the blocks it had for its clients, their share, and the total since start. Each sample is 2 bytes, so 2.048 MS/s needs 4.1 MB/s (33 Mbit/s) to every client: a share that stays high means the link is slower than the rate (spec P48). Without the interface, `tuiradio --discover` listens 3 s and prints the servers heard (address, name, receiver, frequency, rate, clients).

The protocol is rtl_tcp's, so SDR++, GQRX, SDR#, OpenWebRX and `rtl_tcp` clients use a
TUIRadio server too (as an RTL-SDR on port 1234), and TUIRadio connects to a plain
`rtl_tcp`. A client's frequency becomes the receiver's centre; with several clients the
last one to tune wins. rtl_tcp has no password: serve on a network you trust.

### Over SSH

Everything is text, so it works over SSH. With a slow link use `--256` (shorter
color codes) and a smaller terminal window; the waterfall scrolls at 15 rows a
second and only changed cells are sent (about 0.5 MB/s at 160x46 in truecolor).

## Reusable libraries

The program is ten static libraries (and SpeedX's, from its submodule) plus its interface; each library works on its
own (no dependency on the program, the terminal or each other, except that the
decoders use the DSP library's FFT and the codecs, and both drivers use the USB layer). `make libs` builds them, `make install
PREFIX=…` installs them with their headers, and each directory has a README:

| Library | What it is |
|---|---|
| [`libtuiradio-usb`](src/rtlsdr/README.md) | USB without libusb (Linux usbfs, macOS IOKit; bulk and isochronous), for the three drivers |
| [`libtuiradio-rtlsdr`](src/rtlsdr/README.md) | the RTL-SDR driver: R820T/R820T2/R828D, E4000 and FC0013 tuners behind one tuner interface |
| [`libtuiradio-hackrf`](src/hackrf/README.md) | the HackRF One driver (no libhackrf) |
| [`libtuiradio-msisdr`](src/msisdr/README.md) | the MSi2500 / MSi001 driver: MSI.SDR, SDRplay RSP1 (no libmirisdr) |
| [`libtuiradio-dsp`](src/dsp/README.md) | demodulators, RDS, spectrum, demo band, the clean-up filters and RNNoise voice cleaner, AUTO, the Signal Monitor, propagation guide, peak hold and alerts |
| [`libtuiradio-decoders`](src/decoders/README.md) | CW, RTTY, PSK, NAVTEX, DSC, Hell, weather fax, SSTV, time signals (+ clock correction), AX.25/APRS, ACARS, VDL2, AIS, ADS-B / Mode S, FT8, FT4, WSPR, JS8 (JS8Call), FreeDV (1600, 700D, 700E), DAB/DAB+, DRM, VARA HF, GSM, LTE and 5G cells, Bluetooth LE advertising, SiriusXM carriers, POCSAG / FLEX pagers, TETRA, P25, DMR, callsign/locator tools, the Heard list, and their signal generators |
| [`libtuiradio-gnss`](src/gnss/README.md) | a GPS L1 C/A receiver: codes, acquisition, tracking, LNAV, orbits, ionosphere / troposphere, PVT with integrity, interference excision, NMEA, the store, and a sky simulator for tests |
| [`libtuiradio-dtv`](src/dtv/README.md) | digital TV: an ISDB-T one-seg receiver (OFDM, TMCC, de-interleavers, Viterbi, Reed-Solomon) and a DVB-T2 receiver (P1, L1, pilots, rotated constellations, LDPC / BCH with worker threads), their modulators for tests, MPEG transport stream and PSI/SI tables (ISDB and DVB: Annex A text, channel numbers, CA), a DVB-S / DVB-S2 receiver for amateur TV (symbol-rate search, PL header, LDPC / BCH, Viterbi), an H.264 decoder (Baseline, Main and High, progressive: CAVLC and CABAC, B slices, 8x8 transforms, scaling matrices), an HEVC Main / Main 10 decoder (tiles on threads), LATM / ADTS audio framing |
| [`libtuiradio-codecs`](src/codecs/README.md) | AAC (LC, HE-AAC, HE-AAC v2, DRM) and MPEG Layer II decoders, ports of FAAD2 and pl_mpeg; the Codec 2 speech codec |
| [`libtuiradio-audio`](src/audio/README.md) | sound output (no sound libraries), and a WAV and FLAC reader |
| [`libtuiradio-sdrconnect`](src/sdrconnect/README.md) | an SDRconnect client (WebSocket, own code) for SDRplay receivers |
| [`libtuiradio-icom`](src/icom/README.md) | ICOM transceivers: CI-V, the network remote client (login, CI-V and receive audio over UDP), USB serial, sound capture, the profiles file |
| `libspeedx` | [SpeedX](https://github.com/solariun/SpeedX)'s physical layer, link-layer formats and streaming receiver (MIT), built from `external/SpeedX` |

`make examples` builds two small programs that use them: `example-fm-radio` (an FM
radio with RDS in ~100 lines: driver + DSP + audio) and `example-decode` (decode a
WAV file with any decoder).

## Layout of the code

```
src/usb/      USB without libusb: UsbLinux.cpp (usbfs ioctls), UsbMac.cpp (IOKit)
src/hackrf/   the HackRF driver: HackRf (public class; the firmware's vendor requests)
src/msisdr/   the MSi2500 / MSi001 driver: MsiSdr (public class; register words, isochronous stream)
src/rtlsdr/   the RTL-SDR driver: Rtl2832u (demodulator chip), Tuner (the tuner contract), R82xx and
              E4000 (tuners), RtlSdr (public class)
src/dsp/      signal processing: FFT, filters, demodulators, RDS, spectrum, demo band; AudioFilters,
              VoiceCleaner (RNNoise), AutoMode, SignalMonitor, Propagation, SpectrumTools
src/decoders/ decoders: Cw, Rtty, Psk, Navtex (+DSC), Hell, Fax, Sstv, Time (+Clock), Ax25 (+APRS;
              ax25/ = AX25Toolkit's modem, HDLC, frames), Acars, Vdl2, Ais, Adsb, SpeedX, Ft8/Ftx, Wspr, Dab, Drm,
              Lte, Nr, Ble, Sdars, Pager, Tetra, P25, Dmr (+LandMobile),
              vara/ (VARA HF: VaraCore, VaraFsk, VaraPsk, VaraOfdm, VaraControl, VaraPayload,
              VaraPhrases, Vara); encoders for tests and the demo
src/codecs/   AAC (FAAD2 port), MP2 (pl_mpeg port) and Codec 2 (codec2 port)
src/sdrconnect/  WebSocket and the SDRconnect client
src/audio/    sound out: AudioMac.cpp (AudioQueue), AudioLinux.cpp (ALSA ioctls / pipe); AudioFile (WAV, FLAC)
src/app/      the program: Source (stick, rtl_tcp, file, demo), Radio (engine), Ui (the screen, composed from
              Graphicx widgets, layouts and actions; it draws nothing itself), Store (settings, memories,
              labels, log), Bands, Options, WorldMap (the built-in map), WorldView (flat or a globe), Observatory, SignalBook,
              ObservatoryPanel, SignalPanel, SkyModel, SkyGlobe, Orbits (SGP4), Emergency, main
tools/        rtl-probe, hackrf-probe, msi-probe, dvbt2-testfile, screenshots, embed, mapgen (the world map from Natural Earth), codec2-cbgen (Codec 2's codebooks)
examples/     fm-radio.cpp, decode.cpp (the libraries on their own)
tests/        test_dsp, test_filters, test_analysis, test_audio, test_codecs, test_codec2, test_sdrconnect,
              test_decoders_{fsk,psk,picture,time,ax25,aviation,ais,adsb,ftx,wspr,dab,drm}, test_vara, test_speedx,
              test_{lte,nr,pager_ble,landmobile,sdars,orbits,observatory},
              test_ui_layout (the whole screen, offscreen), test_rates (every decoder with a demo station
              at 2.048 and 20 MS/s through the whole Radio)
data/vara/    VARA recordings: lessons.flac (the phrase list), sample.flac (the demo's beacons)
data/maps/    world-50m.bin: the world map (Natural Earth 1:50m coastlines, borders, lakes)
docs/         VARA-HF.md (the VARA HF protocol, as far as it is known), ADS-B.md (the 1090 MHz receiver
              and the map), img/ (the README's pictures)
external/Graphicx   the terminal graphics and widget library (git submodule): every widget, layout,
              menu, dialog and picture export TUIRadio shows
external/SpeedX     the SpeedX protocol (git submodule, MIT): its modem and link, used by the SpeedX decoder
spec.md       the specification: requirements, design, decisions, evidence, open problems
CONTRIBUTING.md     how to change TUIRadio
```

## Security

Anyone with a transmitter can send TUIRadio crafted signals, so everything it
receives is treated as hostile (spec D31):

- Every decoder and codec bounds what it reads and allocates; they were fuzzed
  with ~195 million hostile inputs under the address and undefined-behaviour
  sanitizers.
- Text from the air (station names, radio text, messages) never reaches the
  terminal, a file name, a CSV field or a log with control characters.
  Slideshow pictures are size-checked and decoded with strict limits.
- Files are written atomically or as new files, never through symlinks:
  settings at 0600 in a 0700 directory, and saved pictures, CSV and IQ never
  overwrite. `--restore` only restores `settings.ini`, `clock.txt` and `gnss.ini`.
- rtl_tcp and SDRconnect peers are timed out and cannot exhaust memory.
- No shell ever sees received data.
- Nothing is sent to the internet, except when you press *Orbits*: `curl` then
  asks fixed celestrak.org addresses for public orbits, with nothing about you.
- Bluetooth addresses, names and packets are on the screen only, while the
  decoder runs: never stored or logged.

Options are range-checked: `--rate` must be 8 kS/s to 20 MS/s, and bad
numbers are errors. Report security problems privately to the maintainer
through GitHub.

## Credits and license

TUIRadio is free software under the **GNU GPL, version 3** (`LICENSE`). Its own code is
GPL-3.0-or-later; the files that follow esp32-space-observatory are GPL-3.0-only, as their
headers say, so the program as a whole is under version 3.
It is derived from [OFFgrid-SDR](https://github.com/solariun/offgrid-sdr) by diddy-boy
(GPL-3.0-or-later): the RDS decoder, the SAM demodulator, the clean-up filters,
AUTO, the Signal Monitor, the decoders' designs, the DAB and DRM receivers, the
band plan, the look and the demo signals are ported from it, and each source file
says what it took. The AX.25 modem, HDLC and frames come from
[AX25Toolkit](https://github.com/solariun/AX25Toolkit) (after Dire Wolf,
GPL-2.0-or-later). The RTL-SDR driver follows
[webrtlsdr](https://github.com/jtarrio/webrtlsdr) and
[signals](https://github.com/jtarrio/signals) by Jacobo Tarrio (Apache-2.0),
which follow librtlsdr (GPL-2.0-or-later). The AAC decoder ports
[FAAD2](https://github.com/knik0/faad2) (GPL-2.0-or-later), the MP2 decoder
[pl_mpeg](https://github.com/phoboslab/pl_mpeg) (MIT), the FreeDV speech codec and the FreeDV
1600/700D/700E modems (FDMDV, OFDM, LDPC, Golay, varicode)
[Codec 2](https://github.com/drowe67/codec2) by David Rowe VK5DGR and contributors (LGPL-2.1,
which allows its use in this GPL-3.0-or-later program), the voice cleaner
[RNNoise](https://github.com/xiph/rnnoise) (BSD-3-Clause), DRM follows
[Dream](https://sourceforge.net/projects/drm/) (GPL-2.0-or-later), the VARA HF decoder is a C++11
port of [vara-by-ear](https://github.com/whatthebaud/vara-by-ear) by whatthebaud (MIT), whose
recordings are also used (`data/vara/lessons.flac`, `data/vara/sample.flac`); their notices are in
`licenses/`. The ADS-B decoder follows "The 1090 MHz Riddle" by Junzi Sun (its worked
examples are the tests' vectors). The ISDB-T receiver's carrier tables were extracted by a script
from [gr-isdbt](https://github.com/git-artes/gr-isdbt) (GPL-3.0-or-later, the ARTES group,
Universidad de la República), the DVB-T2 tables (LDPC, P1, pilots, interleavers) from
[GNU Radio gr-dtv](https://github.com/gnuradio/gnuradio/tree/main/gr-dtv) (GPL-3.0-or-later), the H.264 CAVLC tables converted from
[h264bsd](https://github.com/oneam/h264bsd) (BSD), the H.264 CABAC context tables (the numbers of ITU-T H.264 Tables 9-12 … 9-33) extracted by `tools/h264-cabac-tables.py` from [FFmpeg](https://ffmpeg.org)'s `libavcodec/h264_cabac.c` (LGPL-2.1), and the DVB-S2 LDPC tables by `tools/dvbs2-tables.py` from gr-dtv; no code of any of them is used. The H.264 Main / High test clips were made with x264 and VideoToolbox and checked with FFmpeg, neither of which is used or needed. The HEVC decoder is written from ITU-T H.265; its test clips were made once with x265 and checked with FFmpeg, neither of which is used or needed. The ICOM network remote follows the packet layouts worked out by [wfview](https://wfview.org)
(GPL-3.0) and [kappanhang](https://github.com/nonoo/kappanhang) (MIT), written again here. The JS8 decoder follows [JS8Call](https://github.com/js8call/js8call) (GPL-3.0, Jordan Sherer KN4CRD): its message layer and JSC dictionary are ported from it, and its LDPC (174,87) tables are those of WSJT-X (GPL-3.0, Joe Taylor K1JT and the WSJT team). The world map is made with [Natural Earth](https://www.naturalearthdata.com)
(public domain). The Observatory's idea and arrangement, and the methods of the LTE, 5G, Bluetooth and SiriusXM decoders, the look of the globe and the search for passes, are after [esp32-space-observatory](https://github.com/Keven-Crick/esp32-space-observatory) by Keven Crick (GPL-3.0-only), written again here; its 5G tables are those of [NVIDIA Sionna](https://github.com/NVlabs/sionna) (Apache-2.0). Orbits come from [CelesTrak](https://celestrak.org) when asked for, and SGP4 follows Hoots and Roehrich and Vallado et al. The SpeedX decoder links [SpeedX](https://github.com/solariun/SpeedX) by Gustavo
Campos (MIT, `external/SpeedX`). Graphicx is MIT.
