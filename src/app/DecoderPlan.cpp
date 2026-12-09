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

#include <cmath>

#include "../decoders/Ax25.h"
#include "../decoders/Lora.h"
#include "../decoders/Time.h"
#include "../decoders/SpeedX.h"
#include "../decoders/Mtx.h"
#include "../decoders/vara/Vara.h"

namespace app {

namespace {
// LoRaWAN's uplink / downlink channels in the common regional plans (EU868, EU433, US915,
// AU915, AS923, IN865): the LoRa decoder searches every SF there with LoRaWAN's sync word.
bool loraWanChannel(double hz) {
    const double eu[] = {868.1e6, 868.3e6, 868.5e6, 867.1e6, 867.3e6, 867.5e6, 867.7e6, 867.9e6, 869.525e6,
                         433.175e6, 433.375e6, 433.575e6, 923.2e6, 923.4e6, 865.0625e6, 865.4025e6, 865.985e6};
    for (size_t i = 0; i < sizeof(eu) / sizeof(eu[0]); ++i)
        if (std::fabs(hz - eu[i]) < 5e3) return true;
    // US915 / AU915: 64 uplink channels 200 kHz apart from 902.3 / 915.2 MHz, 8 wide ones, 8 downlinks
    const double bases[] = {902.3e6, 915.2e6, 923.3e6};
    const int counts[] = {64, 64, 8};
    for (int b = 0; b < 3; ++b) {
        const double k = (hz - bases[b]) / (b == 2 ? 600e3 : 200e3);
        if (k > -0.05 && k < counts[b] - 0.95 && std::fabs(k - std::floor(k + 0.5)) < 0.03) return true;
    }
    return false;
}
}  // namespace

DecoderPlan planDecoder(dec::Kind kind, double hz) {
    // The modulation, filter, dial shift and centring: what the decoder
    // declares (D48, dec::inputFor).  Here only its settings for where it is.
    const dec::InputSpec in = dec::inputFor(kind, hz);
    DecoderPlan p;
    p.mode = in.mode;
    p.bandwidth = in.filterHz;
    p.shift = in.shiftHz;
    p.centerOnDial = in.iq ? in.dcInside : in.centerOnDial;
    switch (kind) {
        case dec::Kind::Time: {
            dec::TimeStation st;
            if (dec::TimeDecoder::stationForFrequency(hz, st)) {
                p.setup = [st](dec::Decoder& d) {
                    if (dec::TimeDecoder* t = dynamic_cast<dec::TimeDecoder*>(&d)) t->setStation(st);
                };
            }
            break;
        }
        case dec::Kind::SpeedX: {
            // HF: the profile HF-2750 (USB); VHF / UHF: an FM radio's audio
            // (fm-voice, NFM).  Settings > Decoder: any profile.
            const std::string profile = hz > 30e6 ? "fm-voice" : "hf2750";
            p.setup = [profile](dec::Decoder& d) {
                if (dec::SpeedxDecoder* x = dynamic_cast<dec::SpeedxDecoder*>(&d)) x->setProfile(profile);
            };
            break;
        }
        case dec::Kind::Mtx: {
            // HF: the profile ssb (USB); VHF / UHF: nfm (an FM radio's audio).
            // wfm (a 9600 data port's flat audio) only from Settings > Decoder.
            const std::string profile = hz > 30e6 ? "nfm" : "ssb";
            p.setup = [profile](dec::Decoder& d) {
                if (dec::MtxDecoder* x = dynamic_cast<dec::MtxDecoder*>(&d)) x->setProfile(profile);
            };
            break;
        }
        case dec::Kind::Lora: {
            // The parameters by where it is: LoRa APRS (433.775 MHz) is SF12 /
            // 125 kHz / sync 0x12; LoRaWAN's channels any SF 7-12 at 125 kHz with
            // sync 0x34; anywhere else any SF and any sync word at 125 kHz (the
            // Settings panel sets them by hand).
            int sf = 0, sync = -1;
            if (std::fabs(hz - 433.775e6) < 15e3) {
                sf = 12;
                sync = 0x12;
            } else if (loraWanChannel(hz)) {
                sync = 0x34;
            }
            p.setup = [sf, sync](dec::Decoder& d) {
                if (dec::LoraDecoder* l = dynamic_cast<dec::LoraDecoder*>(&d)) {
                    l->setSpreadingFactor(sf);
                    l->setBandwidth(dec::LoraDecoder::kDefaultBandwidth);
                    l->setSyncWord(sync);
                }
            };
            break;
        }
        case dec::Kind::Ax25: {
            const int baud = hz > 30e6 ? 1200 : 300;  // 1200 Bd AFSK in NFM above 30 MHz; 300 Bd in USB below
            p.setup = [baud](dec::Decoder& d) {
                if (dec::Ax25Decoder* a = dynamic_cast<dec::Ax25Decoder*>(&d)) a->setBaud(baud);
            };
            break;
        }
        default: break;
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
