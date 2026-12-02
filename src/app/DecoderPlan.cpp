// ============================================================================
//  TUIRadio - a terminal software-defined radio receiver, in C++11.
//  Based on OFFgrid-SDR by diddy-boy (https://github.com/solariun/offgrid-sdr).
//  SPDX-License-Identifier: GPL-3.0-or-later
// ----------------------------------------------------------------------------
//  File:   src/app/DecoderPlan.cpp
//  Layer:  Application (how the radio is set for each decoder)
//
//  What this file does
//  -------------------
//  Implementation of DecoderPlan.h (the table is in the header comment).
// ============================================================================
#include "DecoderPlan.h"

#include "../decoders/Ax25.h"
#include "../decoders/Time.h"
#include "../decoders/SpeedX.h"
#include "../decoders/vara/Vara.h"

namespace app {

DecoderPlan planDecoder(dec::Kind kind, double hz) {
    DecoderPlan p;
    p.mode = dsp::Mode::USB;
    p.bandwidth = 3000;
    p.shift = 0;
    p.centerOnDial = false;
    switch (kind) {
        case dec::Kind::Cw:
            p.mode = dsp::Mode::CW;
            p.bandwidth = 0;
            break;
        case dec::Kind::Rtty:
        case dec::Kind::Navtex:
        case dec::Kind::Dsc: p.shift = 1500; break;
        case dec::Kind::Psk:
        case dec::Kind::Hell: p.shift = 1000; break;
        case dec::Kind::Time: {
            p.shift = 1000;
            dec::TimeStation st;
            if (dec::TimeDecoder::stationForFrequency(hz, st)) {
                p.setup = [st](dec::Decoder& d) {
                    if (dec::TimeDecoder* t = dynamic_cast<dec::TimeDecoder*>(&d)) t->setStation(st);
                };
            }
            break;
        }
        case dec::Kind::Fax: p.shift = 1900; break;
        case dec::Kind::Sstv:
            if (hz > 30e6) {
                p.mode = dsp::Mode::NFM;
                p.bandwidth = 12500;
            } else if (hz < 10e6) {
                p.mode = dsp::Mode::LSB;
            }
            break;
        case dec::Kind::Acars:  // AM, on the channel (131.550, 131.725 ... MHz)
            p.mode = dsp::Mode::AM;
            p.bandwidth = 0;
            break;
        case dec::Kind::Vdl2:   // IQ: every channel 136.6-137 MHz in the span
            p.mode = dsp::Mode::AM;
            p.bandwidth = 0;
            break;
        case dec::Kind::Ais:    // IQ: both channels; the dial between them (162.000)
            p.mode = dsp::Mode::NFM;
            p.bandwidth = 0;
            break;
        case dec::Kind::Ft8:
        case dec::Kind::Ft4:
        case dec::Kind::Wspr: break;  // USB, 3 kHz, the dial on the listed frequency
        case dec::Kind::Dab:
            p.mode = dsp::Mode::WFM;
            p.bandwidth = 0;
            p.centerOnDial = true;
            break;
        case dec::Kind::Drm:
            p.mode = dsp::Mode::AM;
            p.bandwidth = 20000;
            break;
        case dec::Kind::Adsb:   // IQ: the stick centred on 1090 MHz (the pulses spread ~1 MHz each side)
            p.mode = dsp::Mode::AM;
            p.bandwidth = 0;
            p.centerOnDial = true;
            break;
        case dec::Kind::SpeedX: {
            // HF: USB, the dial as SpeedX stations give it (the band 200-2900 Hz above);
            // VHF / UHF: an FM radio's audio (fm-voice), NFM.  The profile can be set by hand
            // (Settings > Decoder), the SDR ones taking the IQ with the dial on the station.
            const bool vhf = hz > 30e6;
            if (vhf) {
                p.mode = dsp::Mode::NFM;
                p.bandwidth = 12500;
            } else {
                p.bandwidth = 3000;
            }
            const std::string profile = vhf ? "fm-voice" : "hf2750";
            p.setup = [profile](dec::Decoder& d) {
                if (dec::SpeedxDecoder* x = dynamic_cast<dec::SpeedxDecoder*>(&d)) x->setProfile(profile);
            };
            break;
        }
        case dec::Kind::Vara:
            // USB, the dial as VARA users give it (the signal centred 1500 Hz
            // above), wide enough for the 2750 Hz levels.
            p.bandwidth = 3000;
            break;
        case dec::Kind::Ax25: {
            const bool vhf = hz > 30e6;
            if (vhf) {
                p.mode = dsp::Mode::NFM;
                p.bandwidth = 12500;
            }
            const int baud = vhf ? 1200 : 300;
            p.setup = [baud](dec::Decoder& d) {
                if (dec::Ax25Decoder* a = dynamic_cast<dec::Ax25Decoder*>(&d)) a->setBaud(baud);
            };
            break;
        }
    }
    return p;
}

std::function<void(dec::Decoder&)> varaSetup(const dec::vara::VaraOptions& options, const std::string& folder) {
    return [options, folder](dec::Decoder& d) {
        if (dec::vara::VaraDecoder* v = dynamic_cast<dec::vara::VaraDecoder*>(&d)) {
            v->setSettingsFolder(folder);
            v->setOptions(options);
        }
    };
}

}  // namespace app
