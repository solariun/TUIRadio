// ============================================================================
//  TUIRadio - a terminal software-defined radio receiver, in C++11.
//  SPDX-License-Identifier: GPL-3.0-or-later
// ----------------------------------------------------------------------------
//  File:   src/dtv/Latm.cpp
//  Layer:  Library libtuiradio-dtv
//
//  LOAS / LATM and ADTS framing (ISO/IEC 14496-3 1.6.2, 1.7; 13818-7 6.2).
//  See Latm.h.
// ============================================================================
#include "Latm.h"

#include <algorithm>
#include <cstdio>

namespace dtv {

namespace {

// Bit reader over n bits; past the end it reads zeros and sets err.
struct Br {
    const std::uint8_t* p;
    std::size_t bits, pos;
    bool err;
    Br(const std::uint8_t* d, std::size_t nbits, std::size_t start) : p(d), bits(nbits), pos(start), err(false) {}
    unsigned u(int k) {
        unsigned v = 0;
        for (int i = 0; i < k; ++i, ++pos) {
            v <<= 1;
            if (pos >= bits) {
                err = true;
                continue;
            }
            v |= (p[pos >> 3] >> (7 - (pos & 7))) & 1u;
        }
        return v;
    }
    unsigned latmValue() {  // LatmGetValue()
        const unsigned n = u(2);
        unsigned v = 0;
        for (unsigned i = 0; i <= n; ++i) v = (v << 8) | u(8);
        return v;
    }
    std::size_t left() const { return pos < bits ? bits - pos : 0; }
};

// Bits [from, from + n) of p into whole bytes (the last padded with zeros).
std::vector<std::uint8_t> copyBits(const std::uint8_t* p, std::size_t from, std::size_t n) {
    std::vector<std::uint8_t> out((n + 7) / 8, 0);
    if (!(from & 7)) {
        std::copy(p + from / 8, p + from / 8 + n / 8, out.begin());
        if (n & 7) out[n / 8] = static_cast<std::uint8_t>(p[from / 8 + n / 8] & (0xff00 >> (n & 7)));
        return out;
    }
    for (std::size_t i = 0; i < n; ++i) {
        const std::size_t b = from + i;
        if ((p[b >> 3] >> (7 - (b & 7))) & 1u) out[i >> 3] |= static_cast<std::uint8_t>(0x80u >> (i & 7));
    }
    return out;
}

const int kRates[13] = {96000, 88200, 64000, 48000, 44100, 32000, 24000, 22050, 16000, 12000, 11025, 8000, 7350};

int objectType(Br& b) {
    const int t = static_cast<int>(b.u(5));
    return t == 31 ? 32 + static_cast<int>(b.u(6)) : t;
}
int samplingRate(Br& b) {
    const unsigned i = b.u(4);
    if (i == 15) return static_cast<int>(b.u(24));
    return i < 13 ? kRates[i] : 0;
}

}  // namespace

std::string AudioConfig::describe() const {
    const char* name = ps ? "HE-AAC v2" : sbr ? "HE-AAC" : objectType == 2 ? "AAC-LC" : "AAC";
    char out[96];
    const char* ch = channels == 1 ? "mono" : channels == 2 ? "stereo" : 0;
    if (ch) std::snprintf(out, sizeof out, "%s %g kHz %s", name, sampleRate / 1000.0, ps ? "stereo" : ch);
    else std::snprintf(out, sizeof out, "%s %g kHz %d channels", name, sampleRate / 1000.0, channels == 7 ? 8 : channels);
    return out;
}

int parseAudioSpecificConfig(const std::uint8_t* p, std::size_t bits, std::size_t startBit, AudioConfig& out) {
    Br b(p, bits, startBit);
    AudioConfig c;
    c.objectType = objectType(b);
    c.sampleRate = samplingRate(b);
    c.channels = static_cast<int>(b.u(4));
    if (c.objectType == 5 || c.objectType == 29) {
        c.sbr = true;
        c.ps = c.objectType == 29;
        c.sampleRate = samplingRate(b);  // the output (extension) rate
        c.objectType = objectType(b);
        if (c.objectType == 22) b.u(4);
    }
    switch (c.objectType) {
    case 1:
    case 2:
    case 3:
    case 4:
    case 6:
    case 7:
    case 17:
    case 19:
    case 20:
    case 21:
    case 22:
    case 23: {  // GASpecificConfig
        b.u(1);  // frameLengthFlag
        if (b.u(1)) b.u(14);  // dependsOnCoreCoder: coreCoderDelay
        const bool ext = b.u(1) != 0;
        if (c.channels == 0) return -1;  // program_config_element: not on air
        if (c.objectType == 6 || c.objectType == 20) b.u(3);
        if (ext) {
            if (c.objectType == 22) b.u(16);
            if (c.objectType == 17 || c.objectType == 19 || c.objectType == 20 || c.objectType == 23) b.u(3);
            b.u(1);  // extensionFlag3
        }
        break;
    }
    default: return -1;
    }
    if (c.objectType >= 17 && c.objectType <= 27) {
        const unsigned ep = b.u(2);
        if (ep >= 2) return -1;
    }
    if (b.err || !c.sampleRate) return -1;
    out = c;
    return static_cast<int>(b.pos - startBit);
}

// ---------------------------------------------------------------------------
void LatmParser::reset() {
    buf_.clear();
    asc_.clear();
    units_.clear();
    cfg_ = AudioConfig();
    haveConfig_ = synced_ = false;
    stats_ = LatmStats();
    refusal_ = "";
}

void LatmParser::dropPending() {
    buf_.clear();
    synced_ = false;
}

void LatmParser::feed(const std::uint8_t* p, std::size_t n) {
    buf_.insert(buf_.end(), p, p + n);
    std::size_t i = 0;
    while (i + 3 <= buf_.size()) {
        if (buf_[i] != 0x56 || (buf_[i + 1] & 0xe0) != 0xe0) {
            if (synced_) {
                synced_ = false;
                ++stats_.syncLosses;
            }
            ++i;
            continue;
        }
        const std::size_t len = static_cast<std::size_t>((buf_[i + 1] & 0x1f) << 8 | buf_[i + 2]);
        if (i + 3 + len > buf_.size()) break;  // wait for the rest
        if (!synced_) {  // a sync word alone is weak: the next frame's must follow
            const std::size_t next = i + 3 + len;
            if (next + 2 > buf_.size()) break;
            if (buf_[next] != 0x56 || (buf_[next + 1] & 0xe0) != 0xe0) {
                ++i;
                continue;
            }
            synced_ = true;
        }
        ++stats_.frames;
        if (!element(&buf_[i + 3], len)) ++stats_.badFrames;
        i += 3 + len;
    }
    buf_.erase(buf_.begin(), buf_.begin() + static_cast<std::ptrdiff_t>(i));
    if (buf_.size() > 65536) buf_.erase(buf_.begin(), buf_.end() - 8192);
    while (units_.size() > 64) units_.pop_front();
}

bool LatmParser::takeUnit(std::vector<std::uint8_t>& au) {
    if (units_.empty()) return false;
    au.swap(units_.front());
    units_.pop_front();
    return true;
}

bool LatmParser::element(const std::uint8_t* p, std::size_t n) {
    Br b(p, n * 8, 0);
    if (!b.u(1)) {  // useSameStreamMux == 0: StreamMuxConfig
        const int version = static_cast<int>(b.u(1));
        const int versionA = version ? static_cast<int>(b.u(1)) : 0;
        if (versionA) return (refusal_ = "LATM audioMuxVersionA 1"), false;
        if (version) b.latmValue();  // taraBufferFullness
        const bool sameTimeFraming = b.u(1) != 0;
        const int subFrames = static_cast<int>(b.u(6));
        const int programs = static_cast<int>(b.u(4)) + 1;
        const int layers = static_cast<int>(b.u(3)) + 1;
        if (programs != 1 || layers != 1) return (refusal_ = "LATM with several programs or layers"), false;
        if (!sameTimeFraming) return (refusal_ = "LATM without the same time framing"), false;
        // useSameConfig is absent for the first layer of the first program.
        AudioConfig cfg;
        std::vector<std::uint8_t> asc;
        if (version == 0) {
            const int len = parseAudioSpecificConfig(p, n * 8, b.pos, cfg);
            if (len < 0) return (refusal_ = "an AudioSpecificConfig AAC cannot take"), false;
            asc = copyBits(p, b.pos, static_cast<std::size_t>(len));
            b.pos += static_cast<std::size_t>(len);
        } else {
            const std::size_t len = b.latmValue();
            if (len > b.left()) return false;
            const int used = parseAudioSpecificConfig(p, b.pos + len, b.pos, cfg);
            if (used < 0) return (refusal_ = "an AudioSpecificConfig AAC cannot take"), false;
            asc = copyBits(p, b.pos, len);
            b.pos += len;
        }
        const int flt = static_cast<int>(b.u(3));
        if (flt != 0) return (refusal_ = "LATM frame length type other than 0"), false;
        b.u(8);  // latmBufferFullness
        otherData_ = b.u(1) != 0;
        otherDataBits_ = 0;
        if (otherData_) {
            if (version) {
                otherDataBits_ = b.latmValue();
            } else {
                unsigned esc;
                do {
                    otherDataBits_ <<= 8;
                    esc = b.u(1);
                    otherDataBits_ += b.u(8);
                } while (esc && !b.err && otherDataBits_ < (1u << 24));
            }
        }
        crc_ = b.u(1) != 0;
        if (crc_) b.u(8);
        if (b.err) return false;
        muxVersion_ = version;
        numSubFrames_ = subFrames;
        frameLengthType_ = flt;
        cfg_ = cfg;
        if (asc != asc_ || !haveConfig_) {
            asc_ = asc;
            ++generation_;
            ++stats_.configs;
        }
        haveConfig_ = true;
        refusal_ = "";
    } else if (!haveConfig_) {
        return false;  // the configuration comes later
    }
    for (int s = 0; s <= numSubFrames_; ++s) {
        std::size_t len = 0;
        unsigned t;
        do {
            t = b.u(8);
            len += t;
        } while (t == 255 && !b.err);
        if (b.err || len * 8 > b.left()) return false;
        if (len) {
            units_.push_back(copyBits(p, b.pos, len * 8));
            ++stats_.units;
        }
        b.pos += len * 8;
    }
    return true;
}

// ---------------------------------------------------------------------------
void AdtsSplitter::feed(const std::uint8_t* p, std::size_t n) {
    buf_.insert(buf_.end(), p, p + n);
    std::size_t i = 0;
    while (i + 7 <= buf_.size()) {
        if (buf_[i] != 0xff || (buf_[i + 1] & 0xf6) != 0xf0) {
            ++i;
            continue;
        }
        const std::size_t len = static_cast<std::size_t>((buf_[i + 3] & 3) << 11 | buf_[i + 4] << 3 | buf_[i + 5] >> 5);
        if (len < 7) {
            ++i;
            continue;
        }
        if (i + len > buf_.size()) break;
        frames_.push_back(std::vector<std::uint8_t>(buf_.begin() + static_cast<std::ptrdiff_t>(i),
                                                    buf_.begin() + static_cast<std::ptrdiff_t>(i + len)));
        i += len;
    }
    buf_.erase(buf_.begin(), buf_.begin() + static_cast<std::ptrdiff_t>(i));
    if (buf_.size() > 65536) buf_.clear();
    while (frames_.size() > 64) frames_.pop_front();
}

bool AdtsSplitter::takeFrame(std::vector<std::uint8_t>& frame) {
    if (frames_.empty()) return false;
    frame.swap(frames_.front());
    frames_.pop_front();
    return true;
}

}  // namespace dtv
