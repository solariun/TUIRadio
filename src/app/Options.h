// ============================================================================
//  TUIRadio - a terminal software-defined radio receiver, in C++11.
//  Based on OFFgrid-SDR by diddy-boy (https://github.com/solariun/offgrid-sdr).
//  SPDX-License-Identifier: GPL-3.0-or-later
// ----------------------------------------------------------------------------
//  File:   src/app/Options.h
//  Layer:  Application (command line)
//
//  What this file does
//  -------------------
//  app::Options: everything that can be set on the command line, parsed by
//  parse() and documented by usage() (tuiradio --help).
// ============================================================================
#ifndef TUIRADIO_APP_OPTIONS_H
#define TUIRADIO_APP_OPTIONS_H

#include <string>

#include "Radio.h"
#include "../decoders/vara/VaraOptions.h"

namespace app {

enum class SourceKind { Rtl, HackRf, Tcp, File, Demo, SdrConnect, Msi };

struct Options {
    Options();

    SourceKind source;
    int device;              // --device N (RTL-SDR index) / --hackrf N (HackRF index) / --msi N
    bool sourceGiven;        // a source named on the command line (it wins over savedDevice)
    std::string savedDevice; // the receiver used last (settings "device", D42), "" = none
    std::string tcp;         // --tcp host[:port]
    std::string sdrconnect;  // --sdrconnect host[:port] (SDRplay RSP via SDRconnect)
    std::string file;        // --file path.cu8
    double fileCenter;       // --center Hz (file's centre frequency)
    double sampleRate;       // --rate Hz
    RadioSettings radio;     // --freq, --mode, --gain, --ppm, --bias-tee ...
    bool gainGiven;          // --gain on the command line (a HackRF then splits it over its stages)

    std::string theme;       // --theme
    std::string colormap;    // --colormap ("" = the theme's)
    bool trueColor;          // default true; --256 for xterm-256 colors
    bool mouse;              // default true; --no-mouse
    bool audio;              // default true; --no-audio
    std::string audioDevice; // --audio hw:0,0 | pipe:<cmd>

    bool list;               // --list
    bool help, version;
    double headlessSeconds;  // --headless N: no interface, print status lines
    std::string wav;         // --wav out.wav: record the demodulated sound
    std::string recordTs;    // --record-ts FILE: with --headless and a TV decoder, the transport stream
    std::string decoder;     // --decoder cw|rtty|psk|navtex|dsc|hell
    bool fresh;              // --fresh: ignore the saved settings
    std::string locator;     // --locator GRID (e.g. JO21): distances and bearings
    // GNSS (--decoder gnss, D63-D66)
    std::string gnssNmea;        // --gnss-nmea pty | tcp:PORT | tcp:ADDRESS:PORT ("" = none)
    bool gnssSetLocator = false; // --gnss-set-locator: the first fix becomes the station's locator
    std::string gnssEphemeris;   // --gnss-ephemeris FILE: a RINEX 2/3 navigation file (R6q.19; "" = none)
    double upconverter;      // the converter offset, signed (D56): --upconverter HZ (> 0), --lnb HZ (< 0: -LO); 0 = none
    std::string backup;      // --backup FILE: copy the settings there and exit
    std::string restore;     // --restore FILE: settings from FILE, then start
    // The VARA HF decoder (--vara-...); see decoders/vara/VaraOptions.h.
    dec::vara::VaraOptions vara;
    std::string varaDecode;  // --vara-decode FILE: decode a recording (WAV or FLAC) and exit
    // The network server (Server.h): --server runs one with no interface (until stopped).
    bool server = false;
    bool discover = false;       // --discover: list the servers announced on the network, exit
    // The interface may look for USB receivers to offer (DVB-T2 on a stick too
    // slow for it: "use the HackRF?").  Off in the interface tests (no
    // hardware found, whatever is plugged in).
    bool findDevices = true;
    int serverPort = 1234;       // --server-port
    int serverClients = 4;       // --server-clients
    std::string serverName;      // --server-name ("" = the host's name)
    std::string serverBind;      // --server-bind ADDRESS ("" = every interface)
    bool serverBiasTee = false;  // --server-bias-tee: a client may switch the antenna power on (D71; never saved)
};

// Sample rates any source may be asked for (each source narrows it).
const double kMinSampleRate = 8000;
const double kMaxSampleRate = 20e6;

// Parses argv into opts.  Returns "" or an error message.
std::string parse(int argc, char** argv, Options& opts);
// Clamps every number (saved settings and command line) into a usable
// range: finite, rates within kMin/kMaxSampleRate, volume 0..2 ...
void sanitize(Options& opts);
std::string usage();
const char* versionString();

}  // namespace app

#endif
