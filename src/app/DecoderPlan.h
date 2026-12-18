// ============================================================================
//  TUIRadio - a terminal software-defined radio receiver, in C++11.
//  Based on OFFgrid-SDR by diddy-boy (https://github.com/solariun/offgrid-sdr).
//  SPDX-License-Identifier: GPL-3.0-or-later
// ----------------------------------------------------------------------------
//  File:   src/app/DecoderPlan.h
//  Layer:  Application (how the radio is set for each decoder)
//
//  What this file does
//  -------------------
//  app::planDecoder(kind, frequency): the mode, filter, dial shift and
//  decoder settings for listening with a decoder at a frequency.  The mode,
//  filter, shift and centring come from what the decoder declares
//  (dec::inputFor, D48, spec 6h); here only its settings for the place
//  (TIME's station, LoRa's parameters, SpeedX's profile, AX.25's speed).
//  As the browser version (modeShift, sstvSb, the AX.25 speeds):
//    CW                CW mode, no shift
//    RTTY/NAVTEX/DSC   USB, 3 kHz, dial 1.5 kHz below the signal
//    PSK, HELL         USB, 3 kHz, dial 1 kHz below
//    FAX               USB, 3 kHz, dial 1.9 kHz below
//    SSTV              on the listed frequency: LSB below 10 MHz (40/80/160 m),
//                      NFM above 30 MHz (e.g. the ISS 145.800), USB between
//    AX.25             above 30 MHz: NFM 12.5 kHz, 1200 Bd (APRS 144.800 /
//                      144.390); below: USB, 300 Bd, dial on the listed dial
//    TIME              USB, dial 1 kHz below the station; the station from
//                      the frequency (CHU, WWV, RWM)
//    ACARS             AM on the channel (131.550, 131.725, 131.825 ...)
//    VDL2              IQ: the stick's span covers 136.6-137 MHz (dial 136.8)
//    AIS               IQ: both channels (dial 162.000, between them)
//    FT8, FT4, WSPR    USB, 3 kHz, the dial on the listed frequency
//    DAB               the stick centred on the channel (2.048 MS/s): the
//                      1.536 MHz ensemble must fit; sound from the decoder
//    DRM               AM, the dial on the DRM centre; sound from the decoder
//    SPEEDX            below 30 MHz USB 3 kHz, profile HF-2750; above, NFM
//    MTX               below 30 MHz USB 3 kHz, profile ssb; above, NFM 12.5 kHz, profile nfm
//                      12.5 kHz, profile fm-voice (Settings > Decoder: any profile)
//    ADSB              IQ: the stick centred exactly on 1090 MHz (the decoder
//                      gets 4 MS/s from any rate of 2.0125 MS/s and up, 6h)
//  The interface (Ui) and the headless mode (main) both use it.
// ============================================================================
#ifndef TUIRADIO_APP_DECODERPLAN_H
#define TUIRADIO_APP_DECODERPLAN_H

#include <functional>
#include <string>
#include <vector>

#include "../decoders/vara/VaraOptions.h"

#include "../decoders/Decoder.h"
#include "../dsp/Receiver.h"

namespace gnss {
struct StoreData;
struct Ephemeris;
}

namespace app {

struct DecoderPlan {
    dsp::Mode mode;
    double bandwidth;   // 0 = the mode's default
    double shift;       // Hz the receiver sits below the dial
    std::function<void(dec::Decoder&)> setup;  // decoder settings (may be empty)
    bool centerOnDial;  // the stick centred exactly on the dial (DAB)
};

DecoderPlan planDecoder(dec::Kind kind, double hz);

// The VARA HF decoder's settings, given to it when it starts (plan.setup)
// or while it runs (Radio::decoderCommand): its options and where the
// phrase list is kept (the settings folder).
std::function<void(dec::Decoder&)> varaSetup(const dec::vara::VaraOptions& options, const std::string& settingsFolder);

// GNSS (D63): what the receiver learnt last time (gnss.ini in the settings
// folder, read now), handed to the decoder when it starts, with the
// receiver's identity (a hot start trusts the stick's clock error only on
// the same stick); `first` runs before it.  saveGnssStore writes gnss.ini.
// R6q.19: `ephemerisFile` (--gnss-ephemeris; "" none), a RINEX 2/3
// navigation file, adds the orbits nearest to now; `locator` (the
// station's, "" none) gives the rough place for coarse time.  `note` says
// what the file gave, or why it gave nothing ("" when no file).
std::function<void(dec::Decoder&)> gnssSetup(const std::string& deviceId, const std::string& ephemerisFile, const std::string& locator,
                                             std::function<void(dec::Decoder&)> first, std::string& note);
bool saveGnssStore(const gnss::StoreData& d);
// R6q.20: a RINEX navigation file's orbits nearest to now (untrusted input,
// R6q.19's caps); `note` says what it gave or why not.  False if unreadable.
bool readOrbitFile(const std::string& path, std::vector<gnss::Ephemeris>& near, std::string& note);

}  // namespace app

#endif
