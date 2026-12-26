// ============================================================================
//  tuiradio-decoders - reusable C++11 decoders for radio text and picture
//  modes (part of TUIRadio, https://github.com/solariun/TUIRadio).
//  SPDX-License-Identifier: GPL-3.0-or-later
// ----------------------------------------------------------------------------
//  File:   src/decoders/Decoder.cpp
//  Layer:  Library libtuiradio-decoders
//
//  What this file does
//  -------------------
//  The factory and names of Decoder.h: makeDecoder(kind) returns the
//  decoder of that kind with its default settings.  Also the helpers for
//  untrusted data: safeText(), safeName(), imageWithinLimits().
//
//  Contributing
//  ------------
//  A new decoder: a Kind value in Decoder.h, its name in kNames below (same
//  order), a line in makeDecoder(), and its own header + source file.
//  Everything a decoder reads from the air is hostile: text it hands out
//  goes through safeText() (names through safeName()), pictures through
//  imageWithinLimits(); keep those helpers total (any bytes in, no
//  out-of-range read, bounded work).
// ============================================================================
#include "Decoder.h"

#include <algorithm>
#include <cctype>
#include <limits>

#include "Acars.h"
#include "Adsb.h"
#include "Ais.h"
#include "Ax25.h"
#include "Cw.h"
#include "Dab.h"
#include "Drm.h"
#include "vara/Vara.h"
#include "Fax.h"
#include "Ft8.h"
#include "Dstar.h"
#include "Hell.h"
#include "IsdbtTv.h"
#include "Dvbt2Tv.h"
#include "DatvTv.h"
#include "Lora.h"
#include "Navtex.h"
#include "Psk.h"
#include "Rtty.h"
#include "SpeedX.h"
#include "Mtx.h"
#include "Js8.h"
#include "FreeDv.h"
#include "Gnss.h"
#include "Gsm.h"
#include "Lte.h"
#include "Nr.h"
#include "Ble.h"
#include "Sdars.h"
#include "Pager.h"
#include "Tetra.h"
#include "P25.h"
#include "Dmr.h"
#include "Sstv.h"
#include "Time.h"
#include "Vdl2.h"
#include "Wspr.h"

namespace dec {

InputSpec iqInput(double channelHz, double bandwidthHz, double rate, std::size_t block, bool dcInside) {
    InputSpec s;
    s.iq = true;
    s.mode = dsp::Mode::RAW;
    s.filterHz = 0;
    s.channelHz = channelHz;
    s.bandwidthHz = bandwidthHz;
    s.rate = rate;
    s.block = block;
    s.dcInside = dcInside;
    return s;
}

InputSpec audioInput(dsp::Mode mode, double filterHz, double shiftHz) {
    InputSpec s;
    s.mode = mode;
    s.filterHz = filterHz;
    s.shiftHz = shiftHz;
    return s;
}

namespace {

// Exact rates and the bands they keep (spec 6h R6h.1; each decoder's own
// file says why).
const double kDabRate = 2048000;               // DAB's own rate (Dab.h)
const double kDabBand = 1.54e6;                // 1.536 MHz ensemble
const double kTvIsdbtRate = 512e6 / 63.0 / 8.0;  // ISDB-T one-seg, 1.015873 MS/s
const double kTvIsdbtBand = 450e3;             // one segment (429 kHz) and its edges
const double kDvbt2Rate = 64e6 / 7;            // DVB-T2, 8 MHz channels: 9.142857 MS/s
const double kDvbt2Band = 7.62e6;              // 7.61 MHz occupied (+-3.81 MHz)
const double kAdsbRate = 4e6;                  // each bit's halves compared directly from 3 MS/s (D44)
const double kAdsbAlso[] = {2.048e6, 2.4e6};   // a stick's own rates read better than interpolated to 4
const double kAdsbBand = 1.75e6;               // the pulses main lobe (2.0125 MS/s needed: a stick at 2.048 qualifies)
const double kAisRate = 240000;                // both channels, 25 kHz either side of 162.000
const double kAisBand = 64e3;
const double kVdl2Rate = 2048000;              // its CIC /4 needs the 10 channels un-aliased (> 1.4 MS/s)
const double kVdl2Center = 136.8125e6;         // the middle of 136.650 ... 136.975 MHz
const double kVdl2Band = 350e3;
const double kNarrowRate = 48000;              // DRM, D-STAR
const double kDrmBand = 34e3;                  // +-17 kHz around the reference carrier (the 20 kHz modes)
const double kDstarBand = 16e3;                // the 3 kHz channel and its +-3.5 kHz pull-in
const double kCellularRate = 15.36e6;          // LTE's and 5G's own: 1024 bins of 15 kHz
const double kCellularBand = 13.3e6;           // (x kInputGuard: all the rate leaves)
const double kBleRate = 4e6, kBleBand = 2e6;   // 4 samples a bit
const double kSdarsRate = 7.68e6, kSdarsBand = 6.6e6;
const double kPagerBand = 20e3;                // 25 kHz channels, +-4.8 kHz deviation, a stick's error
const double kTetraRate = 72000, kTetraBand = 25e3;  // 4 samples a symbol
const double kLandMobileBand = 14e3;           // 12.5 kHz channels
const std::size_t kWideBlock = 16384, kMidBlock = 8192, kNarrowBlock = 2048;

}  // namespace

bool hasOwnSound(Kind kind) {
    return kind == Kind::Dab || kind == Kind::Drm || isTvKind(kind) || kind == Kind::FreeDv;
}

bool isTvKind(Kind kind) { return kind == Kind::Isdbt || kind == Kind::Dvbt2 || kind == Kind::Datv; }

InputSpec inputFor(Kind kind, double hz) {
    InputSpec s;  // audio, USB 3 kHz, no shift, 48000 S/s, blocks of 1024
    switch (kind) {
        case Kind::Cw: return audioInput(dsp::Mode::CW, 0, 0);
        case Kind::Rtty:
        case Kind::Navtex:
        case Kind::Dsc: return audioInput(dsp::Mode::USB, 3000, 1500);
        case Kind::Psk:
        case Kind::Hell:
        case Kind::Time: return audioInput(dsp::Mode::USB, 3000, 1000);
        case Kind::Fax: return audioInput(dsp::Mode::USB, 3000, 1900);
        case Kind::Sstv:
            if (hz > 30e6) return audioInput(dsp::Mode::NFM, 12500, 0);  // (the ISS on 145.800)
            return audioInput(hz < 10e6 ? dsp::Mode::LSB : dsp::Mode::USB, 3000, 0);
        case Kind::Ax25:  // 1200 Bd AFSK in NFM above 30 MHz; 300 Bd in USB below
            return hz > 30e6 ? audioInput(dsp::Mode::NFM, 12500, 0) : audioInput(dsp::Mode::USB, 3000, 0);
        case Kind::Acars: return audioInput(dsp::Mode::AM, 0, 0);
        case Kind::Ft8:
        case Kind::Ft4:
        case Kind::Js8:
        case Kind::FreeDv:
        case Kind::Wspr:
        case Kind::Vara: return audioInput(dsp::Mode::USB, 3000, 0);
        case Kind::SpeedX:  // (an SDR profile asks for IQ: SpeedxDecoder::input)
            return hz > 30e6 ? audioInput(dsp::Mode::NFM, 12500, 0) : audioInput(dsp::Mode::USB, 3000, 0);
        case Kind::Mtx:  // ssb below 30 MHz, nfm above (MtxDecoder::input: wfm wants NFM 25 kHz)
            return hz > 30e6 ? audioInput(dsp::Mode::NFM, 12500, 0) : audioInput(dsp::Mode::USB, 3000, 0);
        case Kind::Vdl2:
            s = iqInput(kVdl2Center, kVdl2Band, kVdl2Rate, kMidBlock, false);
            s.mode = dsp::Mode::AM;
            s.filterHz = 0;
            return s;
        case Kind::Ais:
            s = iqInput(kAisCenter, kAisBand, kAisRate, kNarrowBlock * 2, false);
            s.mode = dsp::Mode::NFM;
            s.filterHz = 0;
            return s;
        case Kind::Adsb:
            s = iqInput(kAdsbFrequency, kAdsbBand, kAdsbRate, kWideBlock, true);
            s.rates.assign(kAdsbAlso, kAdsbAlso + sizeof kAdsbAlso / sizeof kAdsbAlso[0]);
            s.mode = dsp::Mode::AM;
            s.filterHz = 0;
            return s;
        case Kind::Dab: {
            DabChannel ch;
            s = iqInput(dabChannelNear(hz, ch) ? ch.hz : hz, kDabBand, kDabRate, kMidBlock, true);
            s.mode = dsp::Mode::WFM;
            s.filterHz = 0;
            return s;
        }
        case Kind::Drm:  // the dial on DRM's reference carrier (k = 0), not the band's middle
            s = iqInput(hz, kDrmBand, kNarrowRate, kNarrowBlock, false);
            s.mode = dsp::Mode::AM;
            s.filterHz = 20000;
            return s;
        case Kind::Dstar:
            s = iqInput(hz, kDstarBand, kNarrowRate, kNarrowBlock, false);
            s.mode = dsp::Mode::NFM;
            s.filterHz = 12500;
            return s;
        case Kind::Lora:
        case Kind::Meshtastic:  // (the bandwidth in use: LoraDecoder::input)
        {
            // (values, not the constexpr members themselves: no odr-use in C++11)
            const double mesh = LoraDecoder::kMeshBandwidth, lora = LoraDecoder::kDefaultBandwidth;
            const double bw = kind == Kind::Meshtastic ? mesh : lora;
            s = iqInput(hz, bw * 1.5, bw * 4, kMidBlock, false);
            s.mode = dsp::Mode::NFM;
            s.filterHz = 0;
            return s;
        }
        case Kind::Isdbt: {
            TvChannel ch;
            s = iqInput(isdbtChannelNear(hz, ch) ? ch.hz : hz, kTvIsdbtBand, kTvIsdbtRate, kMidBlock, false);
            s.mode = dsp::Mode::WFM;
            s.filterHz = 0;
            return s;
        }
        case Kind::Dvbt2: {
            TvChannel ch;
            s = iqInput(dvbtChannelNear(hz, ch) ? ch.hz : hz, kDvbt2Band, kDvbt2Rate, kWideBlock, true);
            s.mode = dsp::Mode::WFM;
            s.filterHz = 0;
            return s;
        }
        case Kind::Datv: return datvInput(hz, 0);  // (Auto; the decoder's own input() follows its setting)
        case Kind::Gnss: return iqInput(gnss::kL1Hz, kGnssBand, kGnssRate, kGnssBlock, true);  // (Gnss.h: the DC is harmless)
        // The band leaves the resampler its guard inside the rate (Lte.h).
        case Kind::Lte:
        case Kind::Nr: return iqInput(hz, kCellularBand, kCellularRate, kWideBlock, true);
        case Kind::Ble: return iqInput(bleChannelNear(hz), kBleBand, kBleRate, kWideBlock, false);
        case Kind::Sdars: return iqInput(hz, kSdarsBand, kSdarsRate, kWideBlock, true);
        case Kind::Pager: return iqInput(hz, kPagerBand, kNarrowRate, kNarrowBlock, false);
        case Kind::Tetra: return iqInput(hz, kTetraBand, kTetraRate, kNarrowBlock, false);
        case Kind::P25:
        case Kind::Dmr: return iqInput(hz, kLandMobileBand, kNarrowRate, kNarrowBlock, false);
        case Kind::Gsm: return GsmDecoder::inputAt(hz, 0);
    }
    return s;
}

double exactRate(const InputSpec& spec, double receiverRate) {
    const double kSame = 1;  // S/s
    double best = 0, lowest = spec.rate;
    std::vector<double> all(spec.rates);
    all.push_back(spec.rate);
    for (size_t i = 0; i < all.size(); ++i) {
        lowest = std::min(lowest, all[i]);
        if (all[i] <= receiverRate + kSame && all[i] > best) best = all[i];
    }
    return best > 0 ? best : lowest;
}

double Decoder::clockErrorPpm() const { return std::numeric_limits<double>::quiet_NaN(); }

namespace {
const char* const kNames[] = {"CW", "RTTY", "PSK", "NAVTEX", "DSC", "HELL", "FAX", "SSTV", "TIME", "AX25",
                              "ACARS", "VDL2", "AIS", "FT8", "FT4", "WSPR", "DAB", "DRM", "VARA", "ADSB", "SPEEDX", "LORA", "MESHTASTIC", "DSTAR", "ISDBT", "DVBT2", "MTX", "JS8", "FREEDV", "DATV", "GNSS", "LTE", "NR", "BLE", "SDARS", "PAGER", "TETRA", "P25", "DMR", "GSM"};
const int kCount = 40;
}  // namespace

const char* kindName(Kind kind) {
    int i = static_cast<int>(kind);
    return i >= 0 && i < kCount ? kNames[i] : "?";
}

const char* kindTitle(Kind kind) {
    static const char* const kTitles[] = {"CW",  "RTTY", "PSK", "NAVTEX", "DSC",  "Hell", "Fax",    "SSTV",   "Time",       "AX.25",  "ACARS",  "VDL2",  "AIS",
                                          "FT8", "FT4",  "WSPR", "DAB",   "DRM",  "VARA", "ADS-B",  "SpeedX", "LoRa",       "Meshtastic", "D-STAR", "ISDB-T", "DVB-T2", "MTX", "JS8", "FreeDV", "DATV", "GNSS", "LTE", "5G NR", "Bluetooth LE", "SiriusXM", "Pager", "TETRA", "P25", "DMR", "GSM"};
    const int i = static_cast<int>(kind);
    return i >= 0 && i < static_cast<int>(sizeof kTitles / sizeof kTitles[0]) ? kTitles[i] : "?";
}

bool parseKind(const std::string& name, Kind& kind) {
    std::string up;
    for (size_t i = 0; i < name.size(); ++i) up += static_cast<char>(std::toupper(static_cast<unsigned char>(name[i])));
    if (up == "HELLSCHREIBER" || up == "FELDHELL") up = "HELL";
    if (up == "PSK31" || up == "PSK63" || up == "PSK125") up = "PSK";
    if (up == "AX.25" || up == "APRS" || up == "PACKET") up = "AX25";
    if (up == "WEFAX" || up == "RADIOFAX") up = "FAX";
    if (up == "VDL" || up == "VDLM2") up = "VDL2";
    if (up == "DAB+" || up == "DABPLUS") up = "DAB";
    if (up == "VARAHF" || up == "VARA-HF" || up == "VARA HF") up = "VARA";
    if (up == "ADS-B" || up == "MODES" || up == "MODE-S" || up == "MODE S" || up == "1090") up = "ADSB";
    if (up == "SPEED-X" || up == "SPEED X") up = "SPEEDX";
    if (up == "MULTITONE" || up == "MULTI-TONE" || up == "UNLIMITED-HS" || up == "UNLIMITEDHS") up = "MTX";
    if (up == "JS8CALL") up = "JS8";
    if (up == "FDV" || up == "FREE-DV" || up == "FREEDV1600" || up == "FREEDV700D" || up == "FREEDV700E") up = "FREEDV";
    if (up == "ISDB-T" || up == "ISDB-TB" || up == "ISDBTB" || up == "ONESEG" || up == "ONE-SEG" || up == "1SEG" || up == "TV") up = "ISDBT";
    if (up == "DVB-T2" || up == "T2") up = "DVBT2";
    if (up == "DVB-S" || up == "DVBS" || up == "DVB-S2" || up == "DVBS2" || up == "S2") up = "DATV";
    if (up == "MESH" || up == "MESHTASTIC" || up == "LONGFAST") up = "MESHTASTIC";
    if (up == "D-STAR" || up == "D STAR" || up == "DV") up = "DSTAR";
    if (up == "AFSK" || up == "AFSK1200") up = "AX25";
    if (up == "GPS" || up == "GPS L1" || up == "L1" || up == "GNSS L1") up = "GNSS";
    if (up == "4G" || up == "LTE-FDD" || up == "LTE-TDD" || up == "D2C" || up == "STARLINK") up = "LTE";
    if (up == "2G" || up == "BCCH") up = "GSM";
    if (up == "5G" || up == "5GNR" || up == "5G NR") up = "NR";
    if (up == "BLUETOOTH" || up == "BLUETOOTH LE" || up == "BTLE") up = "BLE";
    if (up == "SIRIUSXM" || up == "SIRIUS" || up == "XM") up = "SDARS";
    if (up == "POCSAG" || up == "FLEX" || up == "P2000" || up == "PAGING") up = "PAGER";
    if (up == "C2000") up = "TETRA";
    if (up == "APCO25" || up == "APCO-25" || up == "PROJECT25") up = "P25";
    for (int i = 0; i < kCount; ++i) {
        if (up == kNames[i]) {
            kind = static_cast<Kind>(i);
            return true;
        }
    }
    return false;
}

namespace {
void putUtf8(std::string& o, unsigned cp) {
    if (cp < 0x80)
        o += static_cast<char>(cp);
    else if (cp < 0x800) {
        o += static_cast<char>(0xc0 | (cp >> 6));
        o += static_cast<char>(0x80 | (cp & 63));
    } else if (cp < 0x10000) {
        o += static_cast<char>(0xe0 | (cp >> 12));
        o += static_cast<char>(0x80 | ((cp >> 6) & 63));
        o += static_cast<char>(0x80 | (cp & 63));
    } else {
        o += static_cast<char>(0xf0 | (cp >> 18));
        o += static_cast<char>(0x80 | ((cp >> 12) & 63));
        o += static_cast<char>(0x80 | ((cp >> 6) & 63));
        o += static_cast<char>(0x80 | (cp & 63));
    }
}
}  // namespace

std::string safeText(const std::string& s, bool keepNewlines) {
    std::string o;
    o.reserve(s.size());
    const std::size_t n = s.size();
    std::size_t i = 0;
    while (i < n) {
        const unsigned c = static_cast<unsigned char>(s[i]);
        if (c < 0x80) {
            ++i;
            if (c == '\n' && keepNewlines)
                o += '\n';
            else if (c == '\n' || c == '\t' || c == '\r' || c == '\v' || c == '\f')
                o += ' ';
            else if (c >= 0x20 && c != 0x7f)
                o += static_cast<char>(c);
            continue;
        }
        const int len = (c >> 5) == 6 ? 2 : (c >> 4) == 14 ? 3 : (c >> 3) == 30 ? 4 : 0;
        unsigned cp = len == 2 ? (c & 31) : len == 3 ? (c & 15) : (c & 7);
        bool ok = len > 0 && i + static_cast<std::size_t>(len) <= n;
        for (int k = 1; ok && k < len; ++k) {
            const unsigned d = static_cast<unsigned char>(s[i + static_cast<std::size_t>(k)]);
            ok = (d >> 6) == 2;
            cp = (cp << 6) | (d & 63);
        }
        if (ok) ok = !((len == 2 && cp < 0x80) || (len == 3 && cp < 0x800) || (len == 4 && (cp < 0x10000 || cp > 0x10ffff)) ||
                       (cp >= 0xd800 && cp < 0xe000));
        if (!ok) {
            putUtf8(o, 0xfffd);
            ++i;
            continue;
        }
        if (cp >= 0x80 && cp < 0xa0) {   // C1 controls: dropped
            i += static_cast<std::size_t>(len);
            continue;
        }
        o.append(s, i, static_cast<std::size_t>(len));
        i += static_cast<std::size_t>(len);
    }
    return o;
}

std::string safeName(const std::string& s) {
    std::string t = safeText(s, false);
    for (std::size_t i = 0; i < t.size(); ++i)
        if (t[i] == '/' || t[i] == '\\') t[i] = '_';
    std::size_t a = 0;
    while (a < t.size() && (t[a] == '.' || t[a] == ' ')) ++a;
    t.erase(0, a);
    if (t.size() > 128) {
        std::size_t cut = 128;
        while (cut > 0 && (static_cast<unsigned char>(t[cut]) & 0xc0) == 0x80) --cut;   // (a whole character)
        t.resize(cut);
    }
    return t;
}

bool imageWithinLimits(const std::vector<unsigned char>& b, const std::string& mime, int* wOut, int* hOut) {
    if (wOut) *wOut = 0;
    if (hOut) *hOut = 0;
    if (b.size() > kMaxImageBytes) return false;
    long w = -1, h = -1;
    const std::size_t n = b.size();
    if (mime == "image/png") {
        // signature (8), IHDR length (4), "IHDR" (4), width (4), height (4)
        static const unsigned char sig[8] = {0x89, 'P', 'N', 'G', 13, 10, 26, 10};
        if (n < 24) return false;
        for (int i = 0; i < 8; ++i)
            if (b[static_cast<std::size_t>(i)] != sig[i]) return false;
        if (b[12] != 'I' || b[13] != 'H' || b[14] != 'D' || b[15] != 'R') return false;
        const unsigned long uw = (static_cast<unsigned long>(b[16]) << 24) | (static_cast<unsigned long>(b[17]) << 16) | (b[18] << 8) | b[19];
        const unsigned long uh = (static_cast<unsigned long>(b[20]) << 24) | (static_cast<unsigned long>(b[21]) << 16) | (b[22] << 8) | b[23];
        if (uw > 0x7fffffffUL || uh > 0x7fffffffUL) return false;
        w = static_cast<long>(uw);
        h = static_cast<long>(uh);
    } else if (mime == "image/jpeg") {
        // the markers up to the frame header (SOF0..SOF15 but DHT, JPG, DAC)
        if (n < 4 || b[0] != 0xff || b[1] != 0xd8) return false;
        std::size_t i = 2;
        while (i + 4 <= n) {
            if (b[i] != 0xff) return false;
            const int m = b[i + 1];
            if (m == 0xff) {   // (fill bytes)
                ++i;
                continue;
            }
            if (m == 0xd8 || m == 0x01 || (m >= 0xd0 && m <= 0xd7)) {   // (no length)
                i += 2;
                continue;
            }
            if (m == 0xd9 || m == 0xda) return false;   // (image data before a frame header)
            const std::size_t len = (static_cast<std::size_t>(b[i + 2]) << 8) | b[i + 3];
            if (len < 2) return false;
            if (m >= 0xc0 && m <= 0xcf && m != 0xc4 && m != 0xc8 && m != 0xcc) {
                if (i + 9 > n) return false;
                h = (b[i + 5] << 8) | b[i + 6];
                w = (b[i + 7] << 8) | b[i + 8];
                break;
            }
            i += 2 + len;
        }
        if (w < 0) return false;
    } else
        return true;
    if (w <= 0 || h <= 0 || w > kMaxImageSide || h > kMaxImageSide || w * h > kMaxImagePixels) return false;
    if (wOut) *wOut = static_cast<int>(w);
    if (hOut) *hOut = static_cast<int>(h);
    return true;
}

std::vector<Kind> allKinds() {
    std::vector<Kind> k;
    for (int i = 0; i < kCount; ++i) k.push_back(static_cast<Kind>(i));
    return k;
}

std::unique_ptr<Decoder> makeDecoder(Kind kind) {
    switch (kind) {
        case Kind::Cw: return std::unique_ptr<Decoder>(new CwDecoder());
        case Kind::Rtty: return std::unique_ptr<Decoder>(new RttyDecoder());
        case Kind::Psk: return std::unique_ptr<Decoder>(new PskAutoDecoder());
        case Kind::Navtex: return std::unique_ptr<Decoder>(new NavtexDecoder());
        case Kind::Dsc: return std::unique_ptr<Decoder>(new DscDecoder());
        case Kind::Hell: return std::unique_ptr<Decoder>(new HellDecoder());
        case Kind::Fax: return std::unique_ptr<Decoder>(new FaxDecoder());
        case Kind::Sstv: return std::unique_ptr<Decoder>(new SstvDecoder());
        case Kind::Ax25: return std::unique_ptr<Decoder>(new Ax25Decoder());
        case Kind::Time: return std::unique_ptr<Decoder>(new TimeDecoder());
        case Kind::Acars: return std::unique_ptr<Decoder>(new AcarsDecoder());
        case Kind::Vdl2: return std::unique_ptr<Decoder>(new Vdl2Decoder());
        case Kind::Wspr: return std::unique_ptr<Decoder>(new WsprDecoder());
        case Kind::Ais: return std::unique_ptr<Decoder>(new AisDecoder());
        case Kind::Ft8: return std::unique_ptr<Decoder>(new Ft8Decoder());
        case Kind::Ft4: return std::unique_ptr<Decoder>(new Ft4Decoder());
        case Kind::Dab: return std::unique_ptr<Decoder>(new DabDecoder());
        case Kind::Drm: return std::unique_ptr<Decoder>(new DrmDecoder());
        case Kind::Vara: return std::unique_ptr<Decoder>(new vara::VaraDecoder());
        case Kind::Adsb: return std::unique_ptr<Decoder>(new AdsbDecoder());
        case Kind::SpeedX: return std::unique_ptr<Decoder>(new SpeedxDecoder());
        case Kind::Mtx: return std::unique_ptr<Decoder>(new MtxDecoder());
        case Kind::Js8: return std::unique_ptr<Decoder>(new Js8Decoder());
        case Kind::FreeDv: return std::unique_ptr<Decoder>(new FreeDvDecoder());
        case Kind::Lora: return std::unique_ptr<Decoder>(new LoraDecoder(Kind::Lora));
        case Kind::Meshtastic: {
            LoraDecoder* m = new LoraDecoder(Kind::Meshtastic);
            m->setMeshPreset("LongFast");
            m->addMeshKey("AQ==");
            return std::unique_ptr<Decoder>(m);
        }
        case Kind::Dstar: return std::unique_ptr<Decoder>(new DstarDecoder());
        case Kind::Isdbt: return std::unique_ptr<Decoder>(new IsdbtDecoder());
        case Kind::Dvbt2: return std::unique_ptr<Decoder>(new Dvbt2Decoder());
        case Kind::Datv: return std::unique_ptr<Decoder>(new DatvDecoder());
        case Kind::Gnss: return std::unique_ptr<Decoder>(new GnssDecoder());
        case Kind::Lte: return std::unique_ptr<Decoder>(new LteDecoder());
        case Kind::Nr: return std::unique_ptr<Decoder>(new NrDecoder());
        case Kind::Ble: return std::unique_ptr<Decoder>(new BleDecoder());
        case Kind::Sdars: return std::unique_ptr<Decoder>(new SdarsDecoder());
        case Kind::Pager: return std::unique_ptr<Decoder>(new PagerDecoder());
        case Kind::Tetra: return std::unique_ptr<Decoder>(new TetraDecoder());
        case Kind::P25: return std::unique_ptr<Decoder>(new P25Decoder());
        case Kind::Dmr: return std::unique_ptr<Decoder>(new DmrDecoder());
        case Kind::Gsm: return std::unique_ptr<Decoder>(new GsmDecoder());
    }
    return std::unique_ptr<Decoder>();
}

}  // namespace dec
