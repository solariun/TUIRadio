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
        case dec::Kind::Isdbt:  // IQ: the dial on the TV channel; the stick a quarter of its rate below
            p.mode = dsp::Mode::WFM;  // (the segment clear of its DC spike); the decoder plays the sound
            p.bandwidth = 0;
            break;
        case dec::Kind::Dvbt2:  // IQ: the stick on the channel's centre (7.6 MHz of 9.14 MS/s leaves no
            p.mode = dsp::Mode::WFM;  // room to move it; the receiver erases the carriers on its DC)
            p.bandwidth = 0;
            p.centerOnDial = true;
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
        case dec::Kind::Lora: {
            // IQ: the dial ON the LoRa channel (the decoder mixes it down itself; the
            // stick's own DC spike stays off the channel).  The parameters by where it is:
            // LoRa APRS (433.775 MHz) is SF12 / 125 kHz / CR 4/5 / sync 0x12; LoRaWAN's
            // channels any SF 7-12 at 125 kHz with sync 0x34; anywhere else any SF and
            // any sync word at 125 kHz (the Settings panel sets them by hand).
            p.mode = dsp::Mode::NFM;
            p.bandwidth = 0;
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
                    l->setBandwidth(125e3);
                    l->setSyncWord(sync);
                }
            };
            break;
        }
        case dec::Kind::Meshtastic:  // IQ: the dial on the region's LongFast slot (906.875, 869.525 MHz ...)
            p.mode = dsp::Mode::NFM;
            p.bandwidth = 0;
            break;
        case dec::Kind::Dstar:  // IQ: GMSK 4800 bps, the dial ON the channel; NFM to hear it (the voice is AMBE)
            p.mode = dsp::Mode::NFM;
            p.bandwidth = 12500;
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
