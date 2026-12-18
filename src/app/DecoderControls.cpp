// ============================================================================
//  TUIRadio - a terminal software-defined radio receiver, in C++11.
//  SPDX-License-Identifier: GPL-3.0-or-later
// ----------------------------------------------------------------------------
//  File:   src/app/DecoderControls.cpp
//  Layer:  Application (Settings > Decoder, D39)
//
//  What this file does
//  -------------------
//  Implements DecoderControls.h: the controls of every decoder but RTTY
//  (§8b), as tables, and their application through each decoder's setters.
// ============================================================================
#include "DecoderControls.h"

#include <algorithm>
#include <cmath>
#include <cstdio>
#include <cstdlib>

#include "../decoders/Adsb.h"
#include "../decoders/Ais.h"
#include "../decoders/Ax25.h"
#include "../decoders/Cw.h"
#include "../decoders/DatvTv.h"
#include "../decoders/Fax.h"
#include "../decoders/Ft8.h"
#include "../decoders/Dstar.h"
#include "../decoders/Hell.h"
#include "../decoders/Lora.h"
#include "../decoders/Navtex.h"
#include "../decoders/Psk.h"
#include "../decoders/SpeedX.h"
#include "../decoders/Mtx.h"
#include "../decoders/Js8.h"
#include "../decoders/FreeDv.h"
#include "../decoders/Gnss.h"
#include "../decoders/Sstv.h"
#include "../decoders/Time.h"
#include "../decoders/Vdl2.h"
#include "../decoders/Wspr.h"

namespace app {

namespace {

// Choices whose values are On / Off (index 0 = Auto: the decoder's default).
const double kOn = kChoiceOn, kOff = kChoiceOff;
// NAVTEX / DSC: mark is this far above space (the standard shift).
const double kNavtexShift = 170;
// FAX: black and white this far each side of the centre; the default centre.
const double kFaxDeviation = 400, kFaxCentre = 1900;
const int kFaxNudge = 10;  // Shift left / right: a nudge of the picture, in pixels
// SSTV: the sync and leader tones (nominal), moved by the tone offset.
const double kSstvSync = 1200, kSstvLeader = 1900;
// AX.25 AFSK tone pairs: 1200 Bd (Bell 202) and HF 300 Bd.
const double kAx1200Space = 2200, kAx1200Mark = 1200, kAx300Low = 1600, kAx300High = 1800;
const double kAxHfBaud = 300;
// WSPR: Fano effort (delta, cycles); the decoder's default is 2.4 / 4000.
const double kFanoDelta = 2.4;
const int kFanoMore = 20000, kFanoMost = 60000;

DecoderControl choice(const std::string& key, const std::string& label, const std::vector<std::string>& options,
                      const std::vector<double>& values) {
    DecoderControl c;
    c.type = DecoderControl::Choice;
    c.key = key;
    c.label = label;
    c.options = options;
    c.values = values;
    c.min = c.max = c.step = 0;
    c.zeroIsAuto = false;
    return c;
}

DecoderControl onOff(const std::string& key, const std::string& label) {
    return choice(key, label, {"Auto", "On", "Off"}, {0, kOn, kOff});
}

DecoderControl number(const std::string& key, const std::string& label, int min, int max, int step, bool zeroIsAuto) {
    DecoderControl c;
    c.type = DecoderControl::Number;
    c.key = key;
    c.label = label;
    c.min = min;
    c.max = max;
    c.step = step;
    c.zeroIsAuto = zeroIsAuto;
    return c;
}

DecoderControl text(const std::string& key, const std::string& label) {
    DecoderControl c = number(key, label, 0, 0, 0, false);
    c.type = DecoderControl::Text;
    return c;
}

DecoderControl button(const std::string& key, const std::string& label) {
    DecoderControl c = number(key, label, 0, 0, 0, false);
    c.type = DecoderControl::Button;
    return c;
}

// A value set (not Auto), or 0.
double get(const DecoderValues& v, const std::string& key) {
    std::map<std::string, double>::const_iterator i = v.numbers.find(key);
    return i == v.numbers.end() || !std::isfinite(i->second) ? 0 : i->second;
}

}  // namespace

std::vector<DecoderControl> decoderControls(dec::Kind kind) {
    std::vector<DecoderControl> c;
    switch (kind) {
        case dec::Kind::Cw:
            c.push_back(number("cw_tone", "Tone (Hz)", 0, 3000, 10, true));
            c.push_back(choice("cw_filter", "Filter width", {"Auto", "100 Hz", "150 Hz", "250 Hz", "500 Hz", "1000 Hz"},
                               {0, 100, 150, 250, 500, 1000}));
            c.push_back(onOff("cw_tonefilter", "Tone filter"));
            c.push_back(choice("cw_wpm", "Speed (WPM)",
                               {"Auto", "5", "10", "12", "15", "18", "20", "25", "30", "35", "40", "50", "60"},
                               {0, 5, 10, 12, 15, 18, 20, 25, 30, 35, 40, 50, 60}));
            c.push_back(choice("cw_sens", "Sensitivity", {"Auto", "Normal", "Weak"}, {0, 1, 2}));
            break;
        case dec::Kind::Psk:
            c.push_back(number("psk_tone", "Tone (Hz)", 0, 3000, 10, true));
            c.push_back(onOff("psk_afc", "AFC"));
            c.push_back(choice("psk_speed", "PSK speed", {"Auto", "PSK31", "PSK63", "PSK125"}, {0, 31.25, 62.5, 125}));
            c.push_back(choice("psk_squelch", "Squelch level", {"Auto", "Normal", "Weak", "Off"}, {0, 1, 2, 3}));
            break;
        case dec::Kind::Navtex:
        case dec::Kind::Dsc:
            c.push_back(number("nav_space", "Space tone (Hz)", 0, 3000, 5, true));
            c.push_back(choice("nav_polarity", "Polarity", {"Auto", "Normal", "Reverse"}, {0, 1, 2}));
            break;
        case dec::Kind::Hell:
            c.push_back(number("hell_tone", "Tone (Hz)", 0, 3000, 10, true));
            c.push_back(number("hell_trim", "Speed trim (ppm)", -20000, 20000, 100, false));
            break;
        case dec::Kind::Fax:
            c.push_back(choice("fax_lpm", "LPM", {"Auto", "60", "90", "120", "240"}, {0, 60, 90, 120, 240}));
            c.push_back(onOff("fax_autoslant", "Auto slant"));
            c.push_back(number("fax_slant", "Slant (ppm)", -5000, 5000, 10, false));
            c.push_back(number("fax_center", "Centre (Hz)", 0, 2800, 10, true));
            c.push_back(onOff("fax_invert", "Invert"));
            c.push_back(button("fax_start", "Start now"));
            c.push_back(button("fax_stop", "Stop"));
            c.push_back(button("fax_left", "Shift left"));
            c.push_back(button("fax_right", "Shift right"));
            break;
        case dec::Kind::Sstv: {
            c.push_back(number("sstv_offset", "Tone offset (Hz)", -300, 300, 5, false));
            c.push_back(onOff("sstv_slant", "Slant tracking"));
            std::vector<std::string> modes(1, "Auto (VIS)");
            std::vector<double> idx(1, 0);
            const std::vector<std::string> names = dec::SstvDecoder::modeNames();
            for (size_t i = 0; i < names.size(); ++i) {
                modes.push_back(names[i]);
                idx.push_back(static_cast<double>(i + 1));
            }
            c.push_back(choice("sstv_mode", "Force mode", modes, idx));
            c.push_back(button("sstv_start", "Start mode now"));
            break;
        }
        case dec::Kind::Time:
            c.push_back(choice("time_station", "Station", {"Auto", "CHU", "WWV", "RWM"}, {0, 1, 2, 3}));
            break;
        case dec::Kind::Ax25:
            c.push_back(choice("ax_baud", "AX.25 speed", {"Auto", "1200", "300 (HF)", "9600"}, {0, 1200, 300, 9600}));
            c.push_back(choice("ax_slicers", "Slicers", {"Auto", "1", "2", "3", "4", "5"}, {0, 1, 2, 3, 4, 5}));
            c.push_back(number("ax_offset", "Tone offset (Hz)", -500, 500, 5, false));
            break;
        case dec::Kind::Ft8:
        case dec::Kind::Ft4:
            c.push_back(onOff("ft_deep", "Deep decoding"));
            c.push_back(choice("ft_passes", "Passes", {"Auto", "1", "2", "3"}, {0, 1, 2, 3}));
            c.push_back(number("ft_lo", "Band low (Hz)", 0, 3000, 50, true));
            c.push_back(number("ft_hi", "Band high (Hz)", 0, 3000, 50, true));
            c.push_back(text("ft_mycall", "My call"));
            c.push_back(onOff("ft_explain", "Explain messages"));
            break;
        case dec::Kind::Datv: {  // (D55: Auto finds both; a value set skips the search)
            std::vector<std::string> names(1, "Auto");
            std::vector<double> rates(1, 0);
            const std::vector<double>& ladder = dec::datvSymbolRates();
            for (size_t i = 0; i < ladder.size(); ++i) {
                char b[32];
                if (ladder[i] >= 1e6) std::snprintf(b, sizeof b, "%g MS/s", ladder[i] / 1e6);
                else std::snprintf(b, sizeof b, "%g kS/s", ladder[i] / 1e3);
                names.push_back(b);
                rates.push_back(ladder[i]);
            }
            c.push_back(choice("datv_sr", "Symbol rate", names, rates));
            c.push_back(choice("datv_std", "Standard", {"Auto", "DVB-S", "DVB-S2"}, {0, 1, 2}));
            break;
        }
        case dec::Kind::FreeDv:
            c.push_back(choice("fdv_mode", "FreeDV mode", {"Auto", "1600", "700D", "700E"}, {0, 1, 2, 3}));
            c.push_back(onOff("fdv_squelch", "Squelch"));
            break;
        case dec::Kind::Js8:
            c.push_back(onOff("js8_normal", "Normal (15 s)"));
            c.push_back(onOff("js8_fast", "Fast (10 s)"));
            c.push_back(onOff("js8_turbo", "Turbo (6 s)"));
            c.push_back(onOff("js8_slow", "Slow (30 s)"));
            c.push_back(onOff("js8_deep", "Deep decoding"));
            c.push_back(number("js8_lo", "Band low (Hz)", 0, 3000, 50, true));
            c.push_back(number("js8_hi", "Band high (Hz)", 0, 3000, 50, true));
            c.push_back(text("js8_mycall", "My call"));
            c.push_back(text("js8_groups", "My groups (@JS8NET ...)"));
            break;
        case dec::Kind::Wspr:
            c.push_back(number("wspr_lo", "Search low (Hz)", 0, 2900, 50, true));
            c.push_back(number("wspr_hi", "Search high (Hz)", 0, 2900, 50, true));
            c.push_back(choice("wspr_effort", "Effort", {"Auto", "More", "Most"}, {0, 1, 2}));
            break;
        case dec::Kind::Vdl2:
            c.push_back(onOff("vdl_msgonly", "Messages only"));
            break;
        case dec::Kind::Ais:
            c.push_back(onOff("ais_nmea", "NMEA in text"));
            break;
        case dec::Kind::SpeedX:
            c.push_back(choice("speedx_profile", "Profile", {"Auto", "HF-2750", "FM voice", "FM data", "SDR-25", "SDR-50", "SDR-100"},
                               {0, 1, 2, 3, 4, 5, 6}));
            c.push_back(onOff("speedx_floor", "Floor levels"));
            c.push_back(onOff("speedx_bursts", "Every burst"));
            c.push_back(onOff("speedx_hex", "Datagrams in hex"));
            break;
        case dec::Kind::Mtx:
            c.push_back(choice("mtx_profile", "Profile", {"Auto", "SSB (HF USB)", "NFM (FM radio audio)", "WFM (FM data port)"}, {0, 1, 2, 3}));
            c.push_back(onOff("mtx_hex", "Link frames in hex"));
            break;
        case dec::Kind::Lora:
            c.push_back(choice("lora_sf", "Spreading factor", {"Auto", "Search 7-12", "SF6", "SF7", "SF8", "SF9", "SF10", "SF11", "SF12"},
                               {0, 100, 6, 7, 8, 9, 10, 11, 12}));
            c.push_back(choice("lora_bw", "LoRa bandwidth", {"Auto", "62.5 kHz", "125 kHz", "250 kHz", "500 kHz"}, {0, 62.5e3, 125e3, 250e3, 500e3}));
            c.push_back(choice("lora_sync", "Sync word", {"Auto", "Any", "0x12 private", "0x34 LoRaWAN", "0x2B Meshtastic"},
                               {0, 1000, 0x12, 0x34, 0x2B}));
            c.push_back(onOff("lora_hex", "Payload in hex"));
            break;
        case dec::Kind::Meshtastic: {
            std::vector<std::string> names(1, "Auto (LongFast)");
            std::vector<double> idx(1, 0);
            names.push_back("Every preset");
            idx.push_back(100);
            const std::vector<dec::MeshPreset>& p = dec::meshPresets();
            for (size_t i = 0; i < p.size(); ++i) {
                names.push_back(p[i].name);
                idx.push_back(static_cast<double>(i + 1));
            }
            c.push_back(choice("mesh_preset", "Modem preset", names, idx));
            c.push_back(text("mesh_key", "Channel key (base64)"));
            c.push_back(onOff("mesh_hex", "Payload in hex"));
            break;
        }
        case dec::Kind::Dstar:
            c.push_back(onOff("dstar_raw", "Slow data in hex"));
            break;
        case dec::Kind::Gnss:
            c.push_back(onOff("gnss_deep", "Deep search (weak)"));
            // R6q.20: applied by the interface (outside the decoder), not here
            c.push_back(text("gnss_nmea", "NMEA output"));
            c.push_back(text("gnss_eph", "RINEX orbits"));
            c.push_back(onOff("gnss_setloc", "Fix as locator"));
            break;
        case dec::Kind::Adsb:
            c.push_back(text("adsb_lat", "Receiver lat"));
            c.push_back(text("adsb_lon", "Receiver lon"));
            c.push_back(onOff("adsb_home", "Local from home"));
            c.push_back(number("adsb_thr", "Threshold (dB)", 0, 20, 1, true));
            c.push_back(onOff("adsb_fix", "Mend one bit"));
            c.push_back(onOff("adsb_all", "Every message"));
            c.push_back(onOff("adsb_raw", "Raw AVR lines"));
            c.push_back(number("adsb_forget", "Forget after (s)", 0, 3600, 30, true));
            c.push_back(number("adsb_trail", "Trail (points)", 0, 2000, 50, true));
            break;
        default:  // RTTY (its own), ACARS, DAB, DRM: they find everything themselves
            break;
    }
    return c;
}

void applyDecoderControls(dec::Kind kind, const DecoderValues& v, dec::Decoder& d) {
    switch (kind) {
        case dec::Kind::Cw:
            if (dec::CwDecoder* x = dynamic_cast<dec::CwDecoder*>(&d)) {
                if (get(v, "cw_tone") > 0) x->setFixedTone(get(v, "cw_tone"));
                if (get(v, "cw_filter") > 0) x->setFilterWidth(get(v, "cw_filter"));
                if (get(v, "cw_tonefilter") > 0) x->setToneFilter(get(v, "cw_tonefilter") == kOn);
                if (get(v, "cw_wpm") > 0) x->setFixedWpm(get(v, "cw_wpm"));
                if (get(v, "cw_sens") > 0) x->setSensitivity(static_cast<int>(get(v, "cw_sens")) - 1);
            }
            break;
        case dec::Kind::Psk:
            if (dec::PskAutoDecoder* x = dynamic_cast<dec::PskAutoDecoder*>(&d)) {
                if (get(v, "psk_tone") > 0) x->setToneHz(get(v, "psk_tone"));
                if (get(v, "psk_afc") > 0) x->setAfc(get(v, "psk_afc") == kOn);
                if (get(v, "psk_speed") > 0) x->setFixedSpeed(get(v, "psk_speed"));
                if (get(v, "psk_squelch") > 0) x->setSquelch(static_cast<int>(get(v, "psk_squelch")) - 1);
            }
            break;
        case dec::Kind::Navtex:
        case dec::Kind::Dsc:
            if (dec::NavtexDecoder* x = dynamic_cast<dec::NavtexDecoder*>(&d)) {
                if (get(v, "nav_space") > 0) x->setManualSpace(get(v, "nav_space"));
                if (get(v, "nav_polarity") > 0) x->setPolarity(static_cast<int>(get(v, "nav_polarity")));
            }
            break;
        case dec::Kind::Hell:
            if (dec::HellDecoder* x = dynamic_cast<dec::HellDecoder*>(&d)) {
                if (get(v, "hell_tone") > 0) x->setToneHz(get(v, "hell_tone"));
                if (get(v, "hell_trim") != 0) x->setSpeedTrim(get(v, "hell_trim"));
            }
            break;
        case dec::Kind::Fax:
            if (dec::FaxDecoder* x = dynamic_cast<dec::FaxDecoder*>(&d)) {
                const int lpm = static_cast<int>(get(v, "fax_lpm"));
                if (lpm > 0 && x->lpm() != lpm) x->setLpm(lpm);  // (it restarts the picture: only when it changes)
                if (get(v, "fax_autoslant") > 0) x->setAutoSlant(get(v, "fax_autoslant") == kOn);
                if (get(v, "fax_slant") != 0) x->setSlantPpm(get(v, "fax_slant"));
                if (get(v, "fax_center") > 0) x->setCenterHz(get(v, "fax_center"));
                if (get(v, "fax_invert") > 0) x->setInvert(get(v, "fax_invert") == kOn);
            }
            break;
        case dec::Kind::Sstv:
            if (dec::SstvDecoder* x = dynamic_cast<dec::SstvDecoder*>(&d)) {
                x->setToneOffset(get(v, "sstv_offset"));
                if (get(v, "sstv_slant") > 0) x->setSlantTracking(get(v, "sstv_slant") == kOn);
            }
            break;
        case dec::Kind::Time:
            if (dec::TimeDecoder* x = dynamic_cast<dec::TimeDecoder*>(&d)) {
                const char* names[] = {"", "CHU", "WWV", "RWM"};
                const int i = static_cast<int>(get(v, "time_station"));
                if (i > 0 && i <= 3) x->setStation(std::string(names[i]));
            }
            break;
        case dec::Kind::Ax25:
            if (dec::Ax25Decoder* x = dynamic_cast<dec::Ax25Decoder*>(&d)) {
                if (get(v, "ax_baud") > 0) x->setBaud(static_cast<int>(get(v, "ax_baud")));
                if (get(v, "ax_slicers") > 0) x->setSlicers(static_cast<int>(get(v, "ax_slicers")));
                x->setToneOffset(get(v, "ax_offset"));
            }
            break;
        case dec::Kind::Ft8:
        case dec::Kind::Ft4:
            if (dec::FtxDecoder* x = dynamic_cast<dec::FtxDecoder*>(&d)) {
                if (get(v, "ft_deep") > 0) x->setDeep(get(v, "ft_deep") == kOn);
                if (get(v, "ft_explain") > 0) x->setExplain(get(v, "ft_explain") == kOn);
                if (get(v, "ft_passes") > 0) x->setMaxPasses(static_cast<int>(get(v, "ft_passes")));
                if (get(v, "ft_lo") > 0 && get(v, "ft_hi") > get(v, "ft_lo")) x->setBand(get(v, "ft_lo"), get(v, "ft_hi"));
                std::map<std::string, std::string>::const_iterator call = v.texts.find("ft_mycall");
                if (call != v.texts.end() && !call->second.empty()) x->setMyCall(call->second);
            }
            break;
        case dec::Kind::Datv:
            if (dec::DatvDecoder* x = dynamic_cast<dec::DatvDecoder*>(&d)) {
                x->setSymbolRate(get(v, "datv_sr"));
                const int st = static_cast<int>(get(v, "datv_std"));
                x->setStandard(st == 1 ? dtv::datv::Standard::DvbS : st == 2 ? dtv::datv::Standard::DvbS2 : dtv::datv::Standard::Auto);
            }
            break;
        case dec::Kind::FreeDv:
            if (dec::FreeDvDecoder* x = dynamic_cast<dec::FreeDvDecoder*>(&d)) {
                const int m = static_cast<int>(get(v, "fdv_mode"));
                if (m >= 0 && m <= 3 && m != x->modeChoice()) x->setMode(static_cast<dec::FreeDvDecoder::ModeChoice>(m));
                if (get(v, "fdv_squelch") > 0) x->setSquelch(get(v, "fdv_squelch") == kOn);
            }
            break;
        case dec::Kind::Js8:
            if (dec::Js8Decoder* x = dynamic_cast<dec::Js8Decoder*>(&d)) {
                x->setSubmodes(js8Submodes(v));
                if (get(v, "js8_deep") > 0) x->setDeep(get(v, "js8_deep") == kOn);
                if (get(v, "js8_lo") > 0 && get(v, "js8_hi") > get(v, "js8_lo")) x->setBand(get(v, "js8_lo"), get(v, "js8_hi"));
                std::map<std::string, std::string>::const_iterator call = v.texts.find("js8_mycall");
                if (call != v.texts.end() && !call->second.empty()) x->setMyCall(call->second);
                std::map<std::string, std::string>::const_iterator groups = v.texts.find("js8_groups");
                if (groups != v.texts.end()) {
                    std::vector<std::string> g;
                    std::string w;
                    for (std::size_t i = 0; i <= groups->second.size(); ++i) {
                        const char ch = i < groups->second.size() ? groups->second[i] : ' ';
                        if (ch == ' ' || ch == ',') {
                            if (!w.empty()) g.push_back(w);
                            w.clear();
                        } else {
                            w += ch;
                        }
                    }
                    x->setMyGroups(g);
                }
            }
            break;
        case dec::Kind::Wspr:
            if (dec::WsprDecoder* x = dynamic_cast<dec::WsprDecoder*>(&d)) {
                if (get(v, "wspr_lo") > 0 && get(v, "wspr_hi") > get(v, "wspr_lo"))
                    x->setSearchRange(get(v, "wspr_lo"), get(v, "wspr_hi"));
                const int e = static_cast<int>(get(v, "wspr_effort"));
                if (e > 0) x->setFano(kFanoDelta, e == 1 ? kFanoMore : kFanoMost);
            }
            break;
        case dec::Kind::Vdl2:
            if (dec::Vdl2Decoder* x = dynamic_cast<dec::Vdl2Decoder*>(&d))
                if (get(v, "vdl_msgonly") > 0) x->setMessagesOnly(get(v, "vdl_msgonly") == kOn);
            break;
        case dec::Kind::Ais:
            if (dec::AisDecoder* x = dynamic_cast<dec::AisDecoder*>(&d))
                if (get(v, "ais_nmea") > 0) x->setNmeaInText(get(v, "ais_nmea") == kOn);
            break;
        case dec::Kind::SpeedX:
            if (dec::SpeedxDecoder* x = dynamic_cast<dec::SpeedxDecoder*>(&d)) {
                static const char* const kNames[7] = {"", "hf2750", "fm-voice", "fm-data", "sdr-25", "sdr-50", "sdr-100"};
                const int p = static_cast<int>(get(v, "speedx_profile"));
                if (p >= 1 && p <= 6) x->setProfile(kNames[p]);
                if (get(v, "speedx_floor") > 0) x->setFloor(get(v, "speedx_floor") == kOn);
                if (get(v, "speedx_bursts") > 0) x->setBurstLines(get(v, "speedx_bursts") == kOn);
                if (get(v, "speedx_hex") > 0) x->setHexDump(get(v, "speedx_hex") == kOn);
            }
            break;
        case dec::Kind::Mtx:
            if (dec::MtxDecoder* x = dynamic_cast<dec::MtxDecoder*>(&d)) {
                static const char* const kNames[4] = {"", "ssb", "nfm", "wfm"};
                const int p = static_cast<int>(get(v, "mtx_profile"));
                if (p >= 1 && p <= 3) x->setProfile(kNames[p]);
                if (get(v, "mtx_hex") > 0) x->setHexDump(get(v, "mtx_hex") == kOn);
            }
            break;
        case dec::Kind::Lora:
            if (dec::LoraDecoder* x = dynamic_cast<dec::LoraDecoder*>(&d)) {
                const int sf = static_cast<int>(get(v, "lora_sf"));
                if (sf > 0) x->setSpreadingFactor(sf == 100 ? 0 : sf);
                if (get(v, "lora_bw") > 0) x->setBandwidth(get(v, "lora_bw"));
                const int sync = static_cast<int>(get(v, "lora_sync"));
                if (sync > 0) x->setSyncWord(sync == 1000 ? -1 : sync);
                if (get(v, "lora_hex") > 0) x->setHexInText(get(v, "lora_hex") == kOn);
            }
            break;
        case dec::Kind::Meshtastic:
            if (dec::LoraDecoder* x = dynamic_cast<dec::LoraDecoder*>(&d)) {
                const int p = static_cast<int>(get(v, "mesh_preset"));
                const std::vector<dec::MeshPreset>& ps = dec::meshPresets();
                if (p == 100) x->setMeshPreset("Auto");
                else if (p >= 1 && p <= static_cast<int>(ps.size())) x->setMeshPreset(ps[static_cast<size_t>(p - 1)].name);
                std::map<std::string, std::string>::const_iterator k = v.texts.find("mesh_key");
                if (k != v.texts.end() && !k->second.empty()) x->addMeshKey(k->second);  // (beside the default key)
                if (get(v, "mesh_hex") > 0) x->setHexInText(get(v, "mesh_hex") == kOn);
            }
            break;
        case dec::Kind::Dstar:
            if (dec::DstarDecoder* x = dynamic_cast<dec::DstarDecoder*>(&d))
                if (get(v, "dstar_raw") > 0) x->setSlowDataRaw(get(v, "dstar_raw") == kOn);
            break;
        case dec::Kind::Gnss:
            if (dec::GnssDecoder* x = dynamic_cast<dec::GnssDecoder*>(&d))
                if (get(v, "gnss_deep") > 0) x->setDeepSearch(get(v, "gnss_deep") == kOn);
            break;
        case dec::Kind::Adsb:
            if (dec::AdsbDecoder* x = dynamic_cast<dec::AdsbDecoder*>(&d)) {
                // the receiver's position, typed as decimal degrees (north and east positive)
                std::map<std::string, std::string>::const_iterator la = v.texts.find("adsb_lat"), lo = v.texts.find("adsb_lon");
                if (la != v.texts.end() && lo != v.texts.end() && !la->second.empty() && !lo->second.empty()) {
                    char* e1 = 0;
                    char* e2 = 0;
                    const double lat = std::strtod(la->second.c_str(), &e1), lon = std::strtod(lo->second.c_str(), &e2);
                    if (e1 && !*e1 && e2 && !*e2) x->setHome(lat, lon);  // (setHome refuses what is not a place)
                }
                if (get(v, "adsb_home") > 0) x->setLocalFromHome(get(v, "adsb_home") == kOn);
                if (get(v, "adsb_thr") > 0) x->setThresholdDb(get(v, "adsb_thr"));
                if (get(v, "adsb_fix") > 0) x->setFixErrors(get(v, "adsb_fix") == kOn);
                if (get(v, "adsb_all") > 0) x->setAllMessagesInText(get(v, "adsb_all") == kOn);
                if (get(v, "adsb_raw") > 0) x->setRawInText(get(v, "adsb_raw") == kOn);
                if (get(v, "adsb_forget") > 0) x->setForgetSeconds(get(v, "adsb_forget"));
                if (get(v, "adsb_trail") > 0) x->setTrailLength(static_cast<std::size_t>(get(v, "adsb_trail")));
            }
            break;
        default:
            break;
    }
}

std::function<void(dec::Decoder&)> decoderButton(dec::Kind kind, const std::string& key, const DecoderValues& v) {
    if (kind == dec::Kind::Fax) {
        if (key == "fax_start") return [](dec::Decoder& d) { if (dec::FaxDecoder* x = dynamic_cast<dec::FaxDecoder*>(&d)) x->startNow(); };
        if (key == "fax_stop") return [](dec::Decoder& d) { if (dec::FaxDecoder* x = dynamic_cast<dec::FaxDecoder*>(&d)) x->stop(); };
        if (key == "fax_left")
            return [](dec::Decoder& d) { if (dec::FaxDecoder* x = dynamic_cast<dec::FaxDecoder*>(&d)) x->shift(-kFaxNudge); };
        if (key == "fax_right")
            return [](dec::Decoder& d) { if (dec::FaxDecoder* x = dynamic_cast<dec::FaxDecoder*>(&d)) x->shift(kFaxNudge); };
    }
    if (kind == dec::Kind::Sstv && key == "sstv_start") {
        const int i = static_cast<int>(get(v, "sstv_mode"));
        const std::vector<std::string> names = dec::SstvDecoder::modeNames();
        if (i < 1 || i > static_cast<int>(names.size())) return std::function<void(dec::Decoder&)>();
        const std::string mode = names[static_cast<size_t>(i - 1)];
        return [mode](dec::Decoder& d) { if (dec::SstvDecoder* x = dynamic_cast<dec::SstvDecoder*>(&d)) x->startMode(mode); };
    }
    return std::function<void(dec::Decoder&)>();
}

std::vector<AudioMarker> audioMarkers(dec::Kind kind, const DecoderValues& v, const dec::Status& s) {
    std::vector<AudioMarker> m;
    switch (kind) {
        case dec::Kind::Cw:
        case dec::Kind::Psk:
        case dec::Kind::Hell: {
            const std::string key = kind == dec::Kind::Cw ? "cw_tone" : kind == dec::Kind::Psk ? "psk_tone" : "hell_tone";
            const double hz = get(v, key) > 0 && kind != dec::Kind::Psk ? get(v, key) : s.toneHz > 0 ? s.toneHz : get(v, key);
            if (hz > 0) m.push_back(AudioMarker{"T", hz, key, 0});
            break;
        }
        case dec::Kind::Navtex:
        case dec::Kind::Dsc: {
            const double space = get(v, "nav_space") > 0 ? get(v, "nav_space") : s.toneHz > 0 ? s.toneHz - kNavtexShift : 0;
            if (space > 0) {
                m.push_back(AudioMarker{s.inverted ? "M" : "S", space, "nav_space", 0});
                m.push_back(AudioMarker{s.inverted ? "S" : "M", space + kNavtexShift, "nav_space", kNavtexShift});
            }
            break;
        }
        case dec::Kind::Fax: {
            const double c = get(v, "fax_center") > 0 ? get(v, "fax_center") : kFaxCentre;
            m.push_back(AudioMarker{"B", c - kFaxDeviation, "fax_center", -kFaxDeviation});
            m.push_back(AudioMarker{"W", c + kFaxDeviation, "fax_center", kFaxDeviation});
            break;
        }
        case dec::Kind::Sstv: {
            const double o = get(v, "sstv_offset");
            m.push_back(AudioMarker{"Y", kSstvSync + o, "sstv_offset", kSstvSync});
            m.push_back(AudioMarker{"L", kSstvLeader + o, "sstv_offset", kSstvLeader});
            break;
        }
        case dec::Kind::Ax25: {
            const double o = get(v, "ax_offset");
            const double baud = get(v, "ax_baud") > 0 ? get(v, "ax_baud") : s.baud;
            const bool hf = baud == kAxHfBaud;
            const double lo = hf ? kAx300Low : kAx1200Mark, hi = hf ? kAx300High : kAx1200Space;
            m.push_back(AudioMarker{hf ? "S" : "M", lo + o, "ax_offset", lo});
            m.push_back(AudioMarker{hf ? "M" : "S", hi + o, "ax_offset", hi});
            break;
        }
        default:
            break;
    }
    return m;
}

double clampDecoderValue(dec::Kind kind, const std::string& key, double value) {
    const std::vector<DecoderControl> c = decoderControls(kind);
    for (size_t i = 0; i < c.size(); ++i)
        if (c[i].key == key && c[i].type == DecoderControl::Number) {
            const double step = c[i].step > 0 ? c[i].step : 1;
            // (0 means Auto there: a drag never lands on it; the lowest real value is one step)
            const double lo = c[i].zeroIsAuto && c[i].min <= 0 ? step : c[i].min;
            const double v = std::floor(value / step + 0.5) * step;
            return std::max(lo, std::min(static_cast<double>(c[i].max), v));
        }
    return value;
}

unsigned js8Submodes(const DecoderValues& v) {
    static const char* const kKeys[dec::js8::kSubmodes] = {"js8_normal", "js8_fast", "js8_turbo", "js8_slow"};
    unsigned mask = 0;
    for (int i = 0; i < dec::js8::kSubmodes; ++i)
        if (get(v, kKeys[i]) != kOff) mask |= 1u << i;   // (Auto: on)
    return mask;
}

}  // namespace app
