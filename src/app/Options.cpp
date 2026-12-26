// ============================================================================
//  TUIRadio - a terminal software-defined radio receiver, in C++11.
//  Based on OFFgrid-SDR by diddy-boy (https://github.com/solariun/offgrid-sdr).
//  SPDX-License-Identifier: GPL-3.0-or-later
// ----------------------------------------------------------------------------
//  File:   src/app/Options.cpp
//  Layer:  Application (command line)
//
//  What this file does
//  -------------------
//  Command-line parsing and the --help text.  Every option is documented in
//  usage(); keep the two in step (and the README's option table).
//
//  Contributing
//  ------------
//  Numbers are parsed strictly (the whole text, finite: no atof/atoi, which
//  turn "abc" into 0 and "1e999" into inf) and sanitize() clamps every
//  setting, from the command line or settings.ini, to a range the radio
//  can use: nothing downstream should ever see NaN, inf or a rate of 0.
// ============================================================================
#include "Options.h"
#include "NmeaOut.h"

#include <climits>
#include <cmath>
#include <cstdlib>

#include "Bands.h"

namespace app {

Options::Options()
    : source(SourceKind::Rtl),
      device(0),
      sourceGiven(false),
      fileCenter(100e6),
      sampleRate(2048000),
      gainGiven(false),
      theme("amber"),
      trueColor(true),
      mouse(true),
      audio(true),
      list(false),
      help(false),
      version(false),
      headlessSeconds(0),
      fresh(false),
      upconverter(0) {}

namespace {

// The whole text as a finite number.
bool number(const std::string& text, double& out) {
    if (text.empty()) return false;
    char* end = 0;
    double v = std::strtod(text.c_str(), &end);
    if (!end || end == text.c_str() || *end != '\0' || !std::isfinite(v)) return false;
    out = v;
    return true;
}
bool integer(const std::string& text, int& out) {
    double v;
    if (!number(text, v) || v != std::floor(v) || v < INT_MIN || v > INT_MAX) return false;
    out = static_cast<int>(v);
    return true;
}
double clampTo(double v, double lo, double hi, double fallback) {
    if (!std::isfinite(v)) return fallback;
    return v < lo ? lo : (v > hi ? hi : v);
}
int clampTo(int v, int lo, int hi) { return v < lo ? lo : (v > hi ? hi : v); }

}  // namespace

void sanitize(Options& o) {
    RadioSettings d;  // the defaults, for what is not even a number
    RadioSettings& r = o.radio;
    r.frequency = clampTo(r.frequency, 1e3, 6e9, d.frequency);
    r.bandwidth = clampTo(r.bandwidth, 0, 10e6, 0);
    r.volume = clampTo(r.volume, 0, 2, d.volume);
    r.squelchDb = clampTo(r.squelchDb, -200, 0, d.squelchDb);
    if (!isAutoGain(r.gainDb)) r.gainDb = clampTo(r.gainDb, kMinGainDb, 120, d.gainDb);  // (a HackRF reaches 116 dB; an FC0013 goes to -29.2)
    r.ppm = clampTo(r.ppm, -1000, 1000, 0);
    r.stageLna = clampTo(r.stageLna, 0, 40);
    r.stageVga = clampTo(r.stageVga, 0, 62);
    r.basebandFilterHz = clampTo(r.basebandFilterHz, 0, 28e6, 0);
    r.deemphasisUs = clampTo(r.deemphasisUs, 0, 1000, d.deemphasisUs);
    r.directSampling = clampTo(r.directSampling, 0, 2);
    r.noiseReduction = clampTo(r.noiseReduction, 0, 3);
    r.voiceCleaner = clampTo(r.voiceCleaner, 0, 4);
    r.humFilterHz = r.humFilterHz == 50 || r.humFilterHz == 60 ? r.humFilterHz : 0;
    r.decoderShift = clampTo(r.decoderShift, -1e6, 1e6, 0);
    if (r.fftSize < 256 || r.fftSize > 65536 || (r.fftSize & (r.fftSize - 1))) r.fftSize = d.fftSize;
    o.sampleRate = clampTo(o.sampleRate, kMinSampleRate, kMaxSampleRate, 2048000);
    o.fileCenter = clampTo(o.fileCenter, 0, 6e9, 100e6);
    o.upconverter = clampTo(o.upconverter, -kMaxLnbHz, kMaxUpconverterHz, 0);  // (signed, D56)
    o.headlessSeconds = clampTo(o.headlessSeconds, 0, 1e9, 0);
    if (o.device < 0) o.device = 0;
}

const char* versionString() { return "tuiradio 0.6.0 (C++11 terminal radio, based on OFFgrid-SDR 2.5)"; }

std::string parse(int argc, char** argv, Options& o) {
    bool freqGiven = false;
    for (int i = 1; i < argc; ++i) {
        std::string a = argv[i];
        bool hasValue = i + 1 < argc;
        std::string v = hasValue ? argv[i + 1] : std::string();
        if (a == "-h" || a == "--help") o.help = true;
        else if (a == "-V" || a == "--version") o.version = true;
        else if (a == "--list") o.list = true;
        else if (a == "--demo") {
            o.source = SourceKind::Demo;
            o.sourceGiven = true;
        }
        else if (a == "--device" && hasValue) {
            o.source = SourceKind::Rtl;
            o.sourceGiven = true;
            if (!integer(v, o.device) || o.device < 0) return "--device: a stick number from --list: " + v;
            ++i;
        } else if (a == "--hackrf" && hasValue) {
            o.source = SourceKind::HackRf;
            o.sourceGiven = true;
            if (!integer(v, o.device) || o.device < 0) return "--hackrf: a board number from --list: " + v;
            ++i;
        } else if (a == "--msi" && hasValue) {
            o.source = SourceKind::Msi;
            o.sourceGiven = true;
            if (!integer(v, o.device) || o.device < 0) return "--msi: a board number from --list: " + v;
            ++i;
        } else if (a == "--tcp" && hasValue) {
            o.source = SourceKind::Tcp;
            o.sourceGiven = true;
            o.tcp = v;
            ++i;
        } else if (a == "--sdrconnect" && hasValue) {
            o.source = SourceKind::SdrConnect;
            o.sourceGiven = true;
            o.sdrconnect = v;
            ++i;
        } else if (a == "--file" && hasValue) {
            o.source = SourceKind::File;
            o.sourceGiven = true;
            o.file = v;
            ++i;
        } else if (a == "--center" && hasValue) {
            if (!parseFrequency(v, o.fileCenter)) return "--center: not a frequency: " + v;
            ++i;
        } else if ((a == "-f" || a == "--freq") && hasValue) {
            if (!parseFrequency(v, o.radio.frequency)) return "--freq: not a frequency: " + v;
            freqGiven = true;
            ++i;
        } else if ((a == "-m" || a == "--mode") && hasValue) {
            if (!dsp::parseMode(v, o.radio.mode)) return "--mode: one of wfm, nfm, am, sam, usb, lsb, cw, dsb, raw";
            ++i;
        } else if ((a == "-r" || a == "--rate") && hasValue) {
            if (!parseFrequency(v, o.sampleRate)) return "--rate: not a rate: " + v;  // "2.4" = 2.4 MS/s
            if (o.sampleRate < kMinSampleRate || o.sampleRate > kMaxSampleRate) return "--rate: from 8 kS/s to 20 MS/s: " + v;
            ++i;
        } else if ((a == "-g" || a == "--gain") && hasValue) {
            o.gainGiven = true;
            if (v == "auto") o.radio.gainDb = kAutoGain;
            else if (!number(v, o.radio.gainDb) || o.radio.gainDb < kMinGainDb || o.radio.gainDb > 120) return "--gain: dB from -50 to 120, or auto: " + v;
            ++i;
        } else if (a == "--ppm" && hasValue) {
            if (!number(v, o.radio.ppm) || std::fabs(o.radio.ppm) > 1000) return "--ppm: from -1000 to 1000: " + v;
            ++i;
        } else if (a == "--bias-tee") o.radio.biasTee = true;
        else if (a == "--direct" && hasValue) {
            if (!integer(v, o.radio.directSampling) || o.radio.directSampling < 0 || o.radio.directSampling > 2) return "--direct: 0, 1 or 2";
            ++i;
        } else if (a == "--squelch" && hasValue) {
            if (!number(v, o.radio.squelchDb)) return "--squelch: dBFS, e.g. -60: " + v;
            ++i;
        } else if (a == "--volume" && hasValue) {
            double pct;
            if (!number(v, pct) || pct < 0 || pct > 200) return "--volume: from 0 to 200: " + v;
            o.radio.volume = pct / 100.0;
            ++i;
        } else if (a == "--deemph" && hasValue) {
            if (!number(v, o.radio.deemphasisUs) || o.radio.deemphasisUs < 0 || o.radio.deemphasisUs > 1000) return "--deemph: 50 or 75";
            ++i;
        } else if (a == "--mono") o.radio.stereo = false;
        else if (a == "--fft" && hasValue) {
            int n = 0;
            if (!integer(v, n) || n < 256 || n > 65536 || (n & (n - 1))) return "--fft: a power of two from 256 to 65536";
            o.radio.fftSize = n;
            ++i;
        } else if (a == "--theme" && hasValue) {
            o.theme = v;
            ++i;
        } else if (a == "--colormap" && hasValue) {
            o.colormap = v;
            ++i;
        } else if (a == "--256") o.trueColor = false;
        else if (a == "-t" || a == "--truecolor") o.trueColor = true;
        else if (a == "--no-mouse") o.mouse = false;
        else if (a == "--no-audio") o.audio = false;
        else if (a == "--server") o.server = true;
        else if (a == "--server-bias-tee") o.serverBiasTee = true;
        else if (a == "--discover") o.discover = true;
        else if (a == "--server-port" && hasValue) {
            if (!integer(v, o.serverPort) || o.serverPort < 1 || o.serverPort > 65535) return "--server-port: 1-65535: " + v;
            ++i;
        } else if (a == "--server-clients" && hasValue) {
            if (!integer(v, o.serverClients) || o.serverClients < 1 || o.serverClients > 32) return "--server-clients: 1-32: " + v;
            ++i;
        } else if (a == "--server-name" && hasValue) {
            if (v.empty() || v.size() > 64) return "--server-name: 1-64 characters";
            o.serverName = v;
            ++i;
        } else if (a == "--server-bind" && hasValue) {
            o.serverBind = v;
            ++i;
        }
        else if (a == "--audio" && hasValue) {
            o.audioDevice = v;
            ++i;
        } else if (a == "--headless" && hasValue) {
            if (!number(v, o.headlessSeconds) || o.headlessSeconds <= 0) return "--headless: seconds, more than 0: " + v;
            ++i;
        } else if (a == "--record-ts" && hasValue) {
            o.recordTs = v;
            ++i;
        } else if (a == "--decoder" && hasValue) {
            dec::Kind k;
            if (!dec::parseKind(v, k)) return "--decoder: cw, rtty, psk, navtex, dsc, hell, fax, sstv, time, ax25, acars, vdl2, ais, ft8, ft4, wspr, dab, drm, vara, adsb, speedx, lora, meshtastic, dstar, isdbt, dvbt2, mtx, js8, freedv, datv, gnss, lte, nr, ble, sdars, pager, tetra, p25, dmr";
            o.decoder = v;
            ++i;
        } else if (a.compare(0, 7, "--vara-") == 0) {
            // The VARA HF decoder's settings (VaraOptions.h).
            std::string error;
            dec::vara::VaraOptions& va = o.vara;
            if (a == "--vara-no-control") va.control = false;
            else if (a == "--vara-raw") va.raw = true;
            else if (a == "--vara-brief") va.brief = true;
            else if (!hasValue) return a + ": needs a value (see --help)";
            else {
                bool ok = true;
                if (a == "--vara-levels") ok = dec::vara::parseLevels(v, va.levels, error);
                else if (a == "--vara-bw") ok = dec::vara::parseBandwidths(v, va.bandwidths, error);
                else if (a == "--vara-seeds") ok = va.haveSeeds = dec::vara::parseSeeds(v, va.tableSeed, va.whiteSeed, error);
                else if (a == "--vara-receiver") ok = dec::vara::parseReceiver(v, va.receiver, error);
                else if (a == "--vara-window") {
                    ok = number(v, va.window) && va.window >= 6 && va.window <= 60;
                    error = "the window is from 6 to 60 seconds: " + v;
                }
                else if (a == "--vara-phrases") va.phrases = v;
                else if (a == "--vara-lessons") va.lessons = v;
                else if (a == "--vara-save") va.saveFolder = v;
                else if (a == "--vara-threads") {
                    ok = integer(v, va.threads) && va.threads >= 0 && va.threads <= 256;
                    error = "threads from 0 (all) to 256: " + v;
                }
                else if (a == "--vara-decode") o.varaDecode = v;
                else return "unknown option " + a + " (see --help)";
                if (!ok) return a + ": " + error;
                ++i;
            }
        } else if (a == "--gnss-nmea" && hasValue) {
            bool pty = false;
            std::string address, error;
            int port = 0;
            if (!parseNmeaTarget(v, pty, address, port, error)) return "--gnss-nmea: " + error;
            o.gnssNmea = v;
            ++i;
        } else if (a == "--gnss-ephemeris" && hasValue) {
            o.gnssEphemeris = v;
            ++i;
        } else if (a == "--gnss-set-locator") {
            o.gnssSetLocator = true;
        } else if (a == "--locator" && hasValue) {
            o.locator = v;
            ++i;
        } else if (a == "--upconverter" && hasValue) {
            if (!parseFrequency(v, o.upconverter)) return "--upconverter: a frequency, e.g. 125M";
            ++i;
        } else if (a == "--lnb" && hasValue) {
            double lo = 0;
            if (!parseFrequency(v, lo) || !(lo > 0)) return "--lnb: the LNB's oscillator, e.g. 9750M";
            o.upconverter = -lo;  // (D56: a negative offset is an LNB)
            ++i;
        } else if (a == "--backup" && hasValue) {
            o.backup = v;
            ++i;
        } else if (a == "--restore" && hasValue) {
            o.restore = v;
            ++i;
        } else if (a == "--fresh") {
            o.fresh = true;
        } else if (a == "--wav" && hasValue) {
            o.wav = v;
            ++i;
        } else {
            return "unknown option: " + a + " (see --help)";
        }
    }
    // Without --freq, a band's start frequency fitting the mode.
    if (!freqGiven && o.source == SourceKind::File) o.radio.frequency = o.fileCenter;
    return std::string();
}

std::string usage() {
    return std::string(versionString()) +
           "\n\n"
           "A software-defined radio receiver for the terminal: RTL-SDR sticks (own driver, no\n"
           "librtlsdr), rtl_tcp servers, IQ recordings and a demo band; spectrum, waterfall,\n"
           "WFM stereo with RDS, NFM, AM, SAM, USB, LSB and CW.\n"
           "\n"
           "Usage: tuiradio [options]\n"
           "\n"
           "Source (default: the receiver used last if it is plugged in, else the first RTL-SDR\n"
           "stick, else the first HackRF, else the first MSi2500 board; the Device menu switches\n"
           "while running)\n"
           "  --list                  list the RTL-SDR sticks, HackRF and MSi2500 boards and exit\n"
           "  --device N              use RTL-SDR stick N (from --list)\n"
           "  --hackrf N              use HackRF board N (from --list; 1 MHz-6 GHz, 2-20 MS/s)\n"
           "  --msi N                 use MSi2500 board N (MSI.SDR, SDRplay RSP1; 100 kHz-2 GHz,\n"
           "                          1.3-10 MS/s)\n"
           "  --tcp HOST[:PORT]       an rtl_tcp server (port 1234 by default)\n"
           "  --sdrconnect HOST[:PORT]  an SDRplay RSP through SDRconnect (port 5454 by default)\n"
           "  --file PATH             raw unsigned 8-bit IQ (rtl_sdr output), looped\n"
           "  --center FREQ           the recording's centre frequency (with --file)\n"
           "  --demo                  simulated stations, no hardware needed\n"
           "\n"
           "Radio\n"
           "  -f, --freq FREQ         dial frequency: 100.3, 7074k, 145.8M, 1090MHz (default 100 MHz)\n"
           "  -m, --mode MODE         wfm, nfm, am, sam, usb, lsb, cw, dsb, raw (default wfm)\n"
           "  -r, --rate RATE         sample rate, e.g. 2.048 or 2400000 (default 2.048 MS/s)\n"
           "  -g, --gain DB|auto      tuner gain, -50 to 120 dB (default auto; an FC0013 stick\n"
           "                          goes down to -29.2; a HackRF: LNA 16 + VGA 24 dB, DB split\n"
           "                          over its stages, auto = its software control)\n"
           "  --ppm N                 frequency correction in ppm\n"
           "  --bias-tee              power an active antenna through the coax\n"
           "  --direct 0|1|2          direct sampling for HF below 28.8 MHz (2 = Q branch)\n"
           "  --squelch DB            mute below this channel level (dBFS)\n"
           "  --volume PCT            0-200 (default 80)\n"
           "  --deemph US             FM de-emphasis: 50 (Europe, default) or 75 (Americas)\n"
           "  --mono                  WFM in mono\n"
           "  --fft N                 spectrum resolution, power of two (default 2048)\n"
           "\n"
           "Display and sound\n"
           "  --theme NAME            amber, orange, lime, green, cyan, vfd, blue, violet, rose,\n"
           "                          mono, light (default amber; t cycles)\n"
           "  --colormap NAME         waterfall colors: classic, turbo, inferno, viridis, ice,\n"
           "                          grey, amber, green, hot (default: the theme's; c cycles)\n"
           "  -t, --truecolor         24-bit colors (default)\n"
           "  --256                   xterm 256-color palette (older terminals, slow links)\n"
           "  --no-mouse              don't capture the mouse\n"
           "  --no-audio              no sound\n"
           "  --audio DEV             Linux: hw:CARD,DEV (ALSA) or pipe:COMMAND\n"
           "\n"
           "Network server (any receiver above, shared over the network)\n"
           "  --server                no interface: serve the receiver (rtl_tcp protocol, so SDR++,\n"
           "                          GQRX, SDR# ... connect too) and announce it every 2 s; runs until\n"
           "                          stopped (Ctrl-C).  In the interface: Device > Share this receiver\n"
           "  --server-port N         TCP port (default 1234)\n"
           "  --server-clients N      at most N clients at once (default 4)\n"
           "  --server-name NAME      the name clients see (default the computer's name)\n"
           "  --server-bind ADDRESS   only on this address (default every interface)\n"
           "  --server-bias-tee       let a client switch the antenna power (bias-tee, 3.3-5 V DC on\n"
           "                          the connector) on; without it a client's on is ignored, its\n"
           "                          off honoured.  Only for an antenna built to be fed that way\n"
           "  --discover              list the servers announced on the network (listens 3 s) and exit\n"
           "\n"
           "Other\n"
           "  --headless SECONDS      no interface: print the signal, RDS and status each second\n"
           "  --record-ts FILE        with --headless and --decoder isdbt / dvbt2: write the\n"
           "                          transport stream (all of the multiplex) to FILE\n"
           "  --wav FILE              record the sound to a WAV file (also R in the interface)\n"
           "  --decoder NAME          start a decoder (d in the interface): cw, rtty, psk, navtex,\n"
           "                          dsc, hell, fax, sstv, time, ax25, acars, vdl2, ais, ft8, ft4,\n"
           "                          wspr, dab, drm, vara, adsb, speedx, lora, meshtastic,\n"
           "                          dstar, isdbt, dvbt2, mtx, js8, freedv, datv, gnss, lte, nr, ble, sdars,\n"
           "                          pager, tetra, p25, dmr; with --headless the text is printed\n"
           "\n"
           "GNSS (--decoder gnss: GPS L1 C/A positioning at 1575.42 MHz; an RTL-SDR (R820T/R828D),\n"
           "HackRF or MSi2500 with an active GPS antenna; FC0012/FC0013 sticks cannot tune it)\n"
           "  --gnss-nmea TARGET      NMEA 0183 once a second: pty (a pseudo-terminal, its path is\n"
           "                          printed: gpsd or a chart plotter opens it), tcp:PORT (on\n"
           "                          127.0.0.1; 10110 is usual) or tcp:ADDRESS:PORT\n"
           "  --gnss-ephemeris FILE   orbits from a RINEX 2/3 navigation file (an IGS daily BRDC\n"
           "                          file, downloaded elsewhere): with the computer's clock and\n"
           "                          --locator, a coarse-time fix from the codes alone, for a\n"
           "                          signal too weak to read the satellites' message\n"
           "  --gnss-set-locator      the first fix becomes the station's locator\n"
           "                          (the antenna power stays off unless --bias-tee or the GNSS\n"
           "                          screen's Bias-tee toggle, which asks first: only for an\n"
           "                          antenna built for it)\n"
           "  While GNSS runs, Settings > Decoder: GNSS holds these too (NMEA output, RINEX orbits,\n"
           "  Fix as locator, Antenna power: asks first), changed without a restart\n"
           "\n"
           "VARA HF decoder (--decoder vara; also the Settings panel's VARA section)\n"
           "  --vara-decode FILE      decode a recording (WAV or FLAC, any rate; USB audio with the\n"
           "                          signal centred on 1500 Hz) and print what it holds, then exit\n"
           "  --vara-levels LIST      levels to look for, e.g. 1-3,7 (default 1-17)\n"
           "  --vara-bw LIST          bandwidths: 500,2300,2750 (default all three)\n"
           "  --vara-seeds T,W        the table and whitening generator states in hex (an earlier\n"
           "                          decode printed them): skips learning them from the air\n"
           "  --vara-receiver MODE    OFDM frames plain demodulation cannot read: plain (give up),\n"
           "                          trellis (retry), loop (also exchange beliefs; default)\n"
           "  --vara-no-control       skip control frames, CQ callsign frames, Morse and tuning tone\n"
           "  --vara-window SECONDS   live: audio examined at a time, 6-60 (default 8; a look\n"
           "                          every quarter of it, at least every 2 s)\n"
           "  --vara-phrases FILE     the text-compression phrase list (default: learned once from\n"
           "                          data/vara/lessons.flac into the settings folder)\n"
           "  --vara-lessons FILE     the lesson recording to learn the phrase list from\n"
           "  --vara-raw              also show every frame's bytes and every control frame's tones\n"
           "  --vara-brief            one line per frame, without its contents\n"
           "  --vara-save FOLDER      save what was received: transmissions, files sent, broadcasts\n"
           "  --vara-threads N        cores for the seed and control searches (default 0 = all)\n"
           "  --fresh                 ignore the saved settings (~/.config/tuiradio/settings.ini)\n"
           "  --upconverter FREQ      an HF upconverter's oscillator (e.g. 125M): below 65 MHz the\n"
           "                          stick is tuned at frequency + FREQ (kept)\n"
           "  --lnb FREQ              an LNB's oscillator (QO-100: 9750M): above FREQ the receiver\n"
           "                          is tuned at frequency - FREQ; 10491.5M is heard at 741.5M (kept)\n"
           "  --backup FILE           copy the settings (memories, labels, clock...) to FILE and exit\n"
           "  --restore FILE          take the settings from FILE (made by --backup), then start\n"
           "  --locator GRID          your Maidenhead locator (e.g. JO21): distances and bearings for\n"
           "                          FT8/FT4/WSPR, the Heard list, AIS and APRS (kept)\n"
           "  -V, --version           version\n"
           "  -h, --help              this text\n"
           "\n"
           "Keys (F1 in the program shows them all)\n"
           "  Left/Right tune by the step   Up/Down step size   PgUp/PgDn 1 MHz\n"
           "  Enter or f type a frequency   1-9 WFM NFM AM SAM USB LSB CW DSB RAW   b bands\n"
           "  +/- volume  space mute  g/G gain (a auto)  s/S squelch  z/Z zoom\n"
           "  [ ] waterfall floor  { } waterfall range  t theme  c colors  R record  q quit\n"
           "  d decoder  M memory  l label  L log  n/N scan band/memories  K calibrate\n"
           "  E EMERGENCY panel: 1-9 emergency channels, A what is this?, L note,\n"
           "    M ICS-213 form, E/Esc back (a UTC log and recording run by themselves);\n"
           "    Crisis watch: pagers, police and fire networks, aircraft, ships, mobile\n"
           "    networks looked at in turn, what is urgent shown in red and logged\n"
           "  u the Observatory: every band of your region visited in turn, on one screen\n"
           "    (cells, pagers, radio networks, Bluetooth, satellites); u/Esc back.\n"
           "    Its Orbits button fetches satellites' orbits from celestrak.org with curl;\n"
           "    nothing else goes to the internet\n"
           "  Mouse: click the spectrum or waterfall to tune, wheel to step.\n";
}

}  // namespace app
