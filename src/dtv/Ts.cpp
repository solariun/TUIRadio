// ============================================================================
//  TUIRadio - a terminal software-defined radio receiver, in C++11.
//  SPDX-License-Identifier: GPL-3.0-or-later
// ----------------------------------------------------------------------------
//  File:   src/dtv/Ts.cpp
//  Layer:  Library libtuiradio-dtv
//
//  The transport-stream demultiplexer, the SI tables and the muxer (Ts.h).
// ============================================================================
#include "Ts.h"
#include "Fec.h"

#include <algorithm>

namespace dtv {

namespace {

const std::size_t kMaxSection = 4096 + 3;
const std::size_t kMaxPes = 4u << 20;  // a PES this big is nonsense: dropped

inline unsigned be16(const std::uint8_t* p) { return static_cast<unsigned>(p[0]) << 8 | p[1]; }
inline unsigned bcd(std::uint8_t b) { return (b >> 4) * 10u + (b & 0x0fu); }
inline std::uint8_t toBcd(unsigned v) { return static_cast<std::uint8_t>((v / 10) << 4 | (v % 10)); }

long long readTimestamp(const std::uint8_t* p) {
    return (static_cast<long long>((p[0] >> 1) & 7) << 30) | (static_cast<long long>(p[1]) << 22) |
           (static_cast<long long>(p[2] >> 1) << 15) | (static_cast<long long>(p[3]) << 7) | (p[4] >> 1);
}

void writeTimestamp(std::uint8_t prefix, long long t, std::vector<std::uint8_t>& out) {
    out.push_back(static_cast<std::uint8_t>(prefix << 4 | ((t >> 29) & 0x0e) | 1));
    out.push_back(static_cast<std::uint8_t>(t >> 22));
    out.push_back(static_cast<std::uint8_t>(((t >> 14) & 0xfe) | 1));
    out.push_back(static_cast<std::uint8_t>(t >> 7));
    out.push_back(static_cast<std::uint8_t>(((t << 1) & 0xfe) | 1));
}

void putUtf8(unsigned cp, std::string& out) {
    if (cp < 0x80) {
        out += static_cast<char>(cp);
    } else if (cp < 0x800) {
        out += static_cast<char>(0xc0 | (cp >> 6));
        out += static_cast<char>(0x80 | (cp & 0x3f));
    } else if (cp < 0x10000) {
        out += static_cast<char>(0xe0 | (cp >> 12));
        out += static_cast<char>(0x80 | ((cp >> 6) & 0x3f));
        out += static_cast<char>(0x80 | (cp & 0x3f));
    } else {
        out += static_cast<char>(0xf0 | (cp >> 18));
        out += static_cast<char>(0x80 | ((cp >> 12) & 0x3f));
        out += static_cast<char>(0x80 | ((cp >> 6) & 0x3f));
        out += static_cast<char>(0x80 | (cp & 0x3f));
    }
}

// ISO 8859-15's eight differences from 8859-1.
unsigned latin9(std::uint8_t b) {
    switch (b) {
    case 0xa4: return 0x20ac;
    case 0xa6: return 0x0160;
    case 0xa8: return 0x0161;
    case 0xb4: return 0x017d;
    case 0xb8: return 0x017e;
    case 0xbc: return 0x0152;
    case 0xbd: return 0x0153;
    case 0xbe: return 0x0178;
    default: return b;
    }
}

// ISO 8859-9's six differences from 8859-1 (Turkish).
unsigned latin5(std::uint8_t b) {
    switch (b) {
    case 0xd0: return 0x011e;
    case 0xdd: return 0x0130;
    case 0xde: return 0x015e;
    case 0xf0: return 0x011f;
    case 0xfd: return 0x0131;
    case 0xfe: return 0x015f;
    default: return b;
    }
}

// ISO 6937 (EN 300 468 Annex A table 00, the DVB default): 0xa0..0xff
// (0: none; 0xc1..0xcf are the diacritics, which come before their letter).
// 0xa4 is the euro sign, as broadcasters use it.
const std::uint16_t kIso6937[96] = {
    0x00A0, 0x00A1, 0x00A2, 0x00A3, 0x20AC, 0x00A5, 0x0023, 0x00A7,
    0x00A4, 0x2018, 0x201C, 0x00AB, 0x2190, 0x2191, 0x2192, 0x2193,
    0x00B0, 0x00B1, 0x00B2, 0x00B3, 0x00D7, 0x00B5, 0x00B6, 0x00B7,
    0x00F7, 0x2019, 0x201D, 0x00BB, 0x00BC, 0x00BD, 0x00BE, 0x00BF,
    0x0000, 0x0000, 0x0000, 0x0000, 0x0000, 0x0000, 0x0000, 0x0000,
    0x0000, 0x0000, 0x0000, 0x0000, 0x0000, 0x0000, 0x0000, 0x0000,
    0x2015, 0x00B9, 0x00AE, 0x00A9, 0x2122, 0x266A, 0x00AC, 0x00A6,
    0x0000, 0x0000, 0x0000, 0x0000, 0x215B, 0x215C, 0x215D, 0x215E,
    0x2126, 0x00C6, 0x0110, 0x00AA, 0x0126, 0x0000, 0x0132, 0x013F,
    0x0141, 0x00D8, 0x0152, 0x00BA, 0x00DE, 0x0166, 0x014A, 0x0149,
    0x0138, 0x00E6, 0x0111, 0x00F0, 0x0127, 0x0131, 0x0133, 0x0140,
    0x0142, 0x00F8, 0x0153, 0x00DF, 0x00FE, 0x0167, 0x014B, 0x00AD,
};

struct Composed {
    std::uint8_t mark;
    char base;
    std::uint16_t cp;
};
const Composed kComposed[] = {
    {0xC1, 'A', 0x00C0},
    {0xC1, 'E', 0x00C8},
    {0xC1, 'I', 0x00CC},
    {0xC1, 'O', 0x00D2},
    {0xC1, 'U', 0x00D9},
    {0xC1, 'a', 0x00E0},
    {0xC1, 'e', 0x00E8},
    {0xC1, 'i', 0x00EC},
    {0xC1, 'o', 0x00F2},
    {0xC1, 'u', 0x00F9},
    {0xC2, 'A', 0x00C1},
    {0xC2, 'E', 0x00C9},
    {0xC2, 'I', 0x00CD},
    {0xC2, 'O', 0x00D3},
    {0xC2, 'U', 0x00DA},
    {0xC2, 'Y', 0x00DD},
    {0xC2, 'a', 0x00E1},
    {0xC2, 'e', 0x00E9},
    {0xC2, 'i', 0x00ED},
    {0xC2, 'o', 0x00F3},
    {0xC2, 'u', 0x00FA},
    {0xC2, 'y', 0x00FD},
    {0xC2, 'C', 0x0106},
    {0xC2, 'c', 0x0107},
    {0xC2, 'L', 0x0139},
    {0xC2, 'l', 0x013A},
    {0xC2, 'N', 0x0143},
    {0xC2, 'n', 0x0144},
    {0xC2, 'R', 0x0154},
    {0xC2, 'r', 0x0155},
    {0xC2, 'S', 0x015A},
    {0xC2, 's', 0x015B},
    {0xC2, 'Z', 0x0179},
    {0xC2, 'z', 0x017A},
    {0xC3, 'A', 0x00C2},
    {0xC3, 'E', 0x00CA},
    {0xC3, 'I', 0x00CE},
    {0xC3, 'O', 0x00D4},
    {0xC3, 'U', 0x00DB},
    {0xC3, 'a', 0x00E2},
    {0xC3, 'e', 0x00EA},
    {0xC3, 'i', 0x00EE},
    {0xC3, 'o', 0x00F4},
    {0xC3, 'u', 0x00FB},
    {0xC3, 'C', 0x0108},
    {0xC3, 'c', 0x0109},
    {0xC3, 'G', 0x011C},
    {0xC3, 'g', 0x011D},
    {0xC3, 'H', 0x0124},
    {0xC3, 'h', 0x0125},
    {0xC3, 'J', 0x0134},
    {0xC3, 'j', 0x0135},
    {0xC3, 'S', 0x015C},
    {0xC3, 's', 0x015D},
    {0xC3, 'W', 0x0174},
    {0xC3, 'w', 0x0175},
    {0xC3, 'Y', 0x0176},
    {0xC3, 'y', 0x0177},
    {0xC4, 'A', 0x00C3},
    {0xC4, 'N', 0x00D1},
    {0xC4, 'O', 0x00D5},
    {0xC4, 'a', 0x00E3},
    {0xC4, 'n', 0x00F1},
    {0xC4, 'o', 0x00F5},
    {0xC4, 'I', 0x0128},
    {0xC4, 'i', 0x0129},
    {0xC4, 'U', 0x0168},
    {0xC4, 'u', 0x0169},
    {0xC5, 'A', 0x0100},
    {0xC5, 'a', 0x0101},
    {0xC5, 'E', 0x0112},
    {0xC5, 'e', 0x0113},
    {0xC5, 'I', 0x012A},
    {0xC5, 'i', 0x012B},
    {0xC5, 'O', 0x014C},
    {0xC5, 'o', 0x014D},
    {0xC5, 'U', 0x016A},
    {0xC5, 'u', 0x016B},
    {0xC6, 'A', 0x0102},
    {0xC6, 'a', 0x0103},
    {0xC6, 'G', 0x011E},
    {0xC6, 'g', 0x011F},
    {0xC6, 'U', 0x016C},
    {0xC6, 'u', 0x016D},
    {0xC7, 'C', 0x010A},
    {0xC7, 'c', 0x010B},
    {0xC7, 'E', 0x0116},
    {0xC7, 'e', 0x0117},
    {0xC7, 'G', 0x0120},
    {0xC7, 'g', 0x0121},
    {0xC7, 'I', 0x0130},
    {0xC7, 'Z', 0x017B},
    {0xC7, 'z', 0x017C},
    {0xC8, 'A', 0x00C4},
    {0xC8, 'E', 0x00CB},
    {0xC8, 'I', 0x00CF},
    {0xC8, 'O', 0x00D6},
    {0xC8, 'U', 0x00DC},
    {0xC8, 'a', 0x00E4},
    {0xC8, 'e', 0x00EB},
    {0xC8, 'i', 0x00EF},
    {0xC8, 'o', 0x00F6},
    {0xC8, 'u', 0x00FC},
    {0xC8, 'y', 0x00FF},
    {0xC8, 'Y', 0x0178},
    {0xCA, 'A', 0x00C5},
    {0xCA, 'a', 0x00E5},
    {0xCA, 'U', 0x016E},
    {0xCA, 'u', 0x016F},
    {0xCB, 'C', 0x00C7},
    {0xCB, 'c', 0x00E7},
    {0xCB, 'G', 0x0122},
    {0xCB, 'K', 0x0136},
    {0xCB, 'k', 0x0137},
    {0xCB, 'L', 0x013B},
    {0xCB, 'l', 0x013C},
    {0xCB, 'N', 0x0145},
    {0xCB, 'n', 0x0146},
    {0xCB, 'R', 0x0156},
    {0xCB, 'r', 0x0157},
    {0xCB, 'S', 0x015E},
    {0xCB, 's', 0x015F},
    {0xCB, 'T', 0x0162},
    {0xCB, 't', 0x0163},
    {0xCD, 'O', 0x0150},
    {0xCD, 'o', 0x0151},
    {0xCD, 'U', 0x0170},
    {0xCD, 'u', 0x0171},
    {0xCE, 'A', 0x0104},
    {0xCE, 'a', 0x0105},
    {0xCE, 'E', 0x0118},
    {0xCE, 'e', 0x0119},
    {0xCE, 'I', 0x012E},
    {0xCE, 'i', 0x012F},
    {0xCE, 'U', 0x0172},
    {0xCE, 'u', 0x0173},
    {0xCF, 'C', 0x010C},
    {0xCF, 'c', 0x010D},
    {0xCF, 'D', 0x010E},
    {0xCF, 'd', 0x010F},
    {0xCF, 'E', 0x011A},
    {0xCF, 'e', 0x011B},
    {0xCF, 'L', 0x013D},
    {0xCF, 'l', 0x013E},
    {0xCF, 'N', 0x0147},
    {0xCF, 'n', 0x0148},
    {0xCF, 'R', 0x0158},
    {0xCF, 'r', 0x0159},
    {0xCF, 'S', 0x0160},
    {0xCF, 's', 0x0161},
    {0xCF, 'T', 0x0164},
    {0xCF, 't', 0x0165},
    {0xCF, 'Z', 0x017D},
    {0xCF, 'z', 0x017E},
};

unsigned compose6937(std::uint8_t mark, std::uint8_t base) {
    for (std::size_t i = 0; i < sizeof kComposed / sizeof kComposed[0]; ++i)
        if (kComposed[i].mark == mark && static_cast<std::uint8_t>(kComposed[i].base) == base) return kComposed[i].cp;
    return base;  // a pair we do not have: the letter alone
}

}  // namespace

bool isVideoStream(std::uint8_t t) { return t == StreamMpeg2Video || t == StreamH264 || t == StreamHevc || t == 0x01; }
bool isAudioStream(std::uint8_t t) {
    return t == StreamMpeg1Audio || t == StreamMpeg2Audio || t == StreamAacAdts || t == StreamAacLatm || t == StreamAc3;
}

const char* streamName(const EsInfo& e) {
    switch (e.type) {
    case 0x01: return "MPEG-1 video";
    case StreamMpeg2Video: return "MPEG-2 video";
    case StreamMpeg1Audio: return "MPEG-1 audio";
    case StreamMpeg2Audio: return "MPEG-2 audio";
    case StreamAacAdts: return "AAC (ADTS)";
    case StreamAacLatm: return "AAC (LATM)";
    case StreamH264: return "H.264";
    case StreamHevc: return "HEVC";
    case StreamAc3: return "AC-3";
    case 0x87: return "E-AC-3";
    case 0x05: return "private sections";
    case 0x06:
        switch (e.dvbTag) {
        case 0x6a: return "AC-3";
        case 0x7a: return "E-AC-3";
        case 0x7c: return "AAC";
        case 0x59: return "subtitles";
        case 0x56: return "teletext";
        default: return "private data";
        }
    case 0x0b: case 0x0c: case 0x0d: return "data (DSM-CC)";
    default: return "other";
    }
}

std::uint16_t Service::videoPid() const {
    for (std::size_t i = 0; i < streams.size(); ++i)
        if (isVideoStream(streams[i].type)) return streams[i].pid;
    return 0;
}
std::uint16_t Service::audioPid() const {
    for (std::size_t i = 0; i < streams.size(); ++i)
        if (isAudioStream(streams[i].type)) return streams[i].pid;
    return 0;
}
std::uint8_t Service::videoType() const {
    for (std::size_t i = 0; i < streams.size(); ++i)
        if (isVideoStream(streams[i].type)) return streams[i].type;
    return 0;
}
std::uint8_t Service::audioType() const {
    for (std::size_t i = 0; i < streams.size(); ++i)
        if (isAudioStream(streams[i].type)) return streams[i].type;
    return 0;
}

// ---------------------------------------------------------------------------
std::string siText(const std::uint8_t* p, std::size_t n, int defaultTable) {
    std::string out;
    if (!n) return out;
    std::size_t i = 0;
    int table = defaultTable;  // without a selector: ISO 8859-15 (ISDB), ISO 6937 (DVB)
    bool ucs2 = false, utf8 = false;
    if (p[0] < 0x20) {
        if (p[0] >= 0x01 && p[0] <= 0x0b) {
            table = 4 + p[0];
            i = 1;
        } else if (p[0] == 0x10 && n >= 3) {
            table = p[2];
            i = 3;
        } else if (p[0] == 0x11) {
            ucs2 = true;
            i = 1;
        } else if (p[0] == 0x15) {
            utf8 = true;
            i = 1;
        } else {
            i = 1;  // a table we do not have: shown as Latin
        }
    }
    if (utf8) {
        for (; i < n; ++i)
            if (p[i] >= 0x20 || p[i] == '\n') out += static_cast<char>(p[i]);
        return out;
    }
    if (ucs2) {
        for (; i + 1 < n; i += 2) {
            const unsigned cp = be16(p + i);
            if (cp == 0xe08a) out += '\n';
            else if (cp >= 0x20 && (cp < 0xe080 || cp > 0xe09f) && (cp < 0xd800 || cp > 0xdfff)) putUtf8(cp, out);
        }
        return out;
    }
    for (; i < n; ++i) {
        const std::uint8_t b = p[i];
        if (b == 0x8a) out += '\n';
        else if (b < 0x20 || (b >= 0x7f && b < 0xa0)) continue;  // control and emphasis codes
        else if (table == kTextIso6937 && b >= 0xa0) {
            if (b >= 0xc1 && b <= 0xcf) {  // a diacritic: on the next letter
                if (i + 1 < n && p[i + 1] >= 0x20 && p[i + 1] < 0x7f) putUtf8(compose6937(b, p[++i]), out);
            } else if (kIso6937[b - 0xa0]) {
                putUtf8(kIso6937[b - 0xa0], out);
            }
        } else putUtf8(table == 15 ? latin9(b) : table == 9 ? latin5(b) : b, out);
    }
    return out;
}

std::string toLatin9(const std::string& s) {
    std::string out;
    for (std::size_t i = 0; i < s.size();) {
        const unsigned char c = static_cast<unsigned char>(s[i]);
        unsigned cp = '?';
        std::size_t len = 1;
        if (c < 0x80) cp = c;
        else if ((c & 0xe0) == 0xc0 && i + 1 < s.size()) { cp = (c & 0x1fu) << 6 | (s[i + 1] & 0x3f); len = 2; }
        else if ((c & 0xf0) == 0xe0 && i + 2 < s.size()) { cp = (c & 0x0fu) << 12 | (s[i + 1] & 0x3f) << 6 | (s[i + 2] & 0x3f); len = 3; }
        else if ((c & 0xf8) == 0xf0) len = 4;
        i += len;
        unsigned char b = '?';
        if (cp < 0x100 && latin9(static_cast<std::uint8_t>(cp)) == cp) b = static_cast<unsigned char>(cp);
        else
            for (unsigned k = 0xa0; k < 0x100; ++k)
                if (latin9(static_cast<std::uint8_t>(k)) == cp) b = static_cast<unsigned char>(k);
        out += static_cast<char>(b);
    }
    return out;
}

long long mjdBcdTime(const std::uint8_t* p) {
    const unsigned mjd = be16(p);
    if (mjd == 0xffff) return -1;
    const long long days = static_cast<long long>(mjd) - 40587;  // 1970-01-01 is MJD 40587
    return days * 86400 + bcd(p[2]) * 3600 + bcd(p[3]) * 60 + bcd(p[4]);
}

void timeToMjdBcd(long long t, std::uint8_t* p) {
    long long days = t / 86400, sec = t % 86400;
    if (sec < 0) { sec += 86400; --days; }
    const unsigned mjd = static_cast<unsigned>(days + 40587);
    p[0] = static_cast<std::uint8_t>(mjd >> 8);
    p[1] = static_cast<std::uint8_t>(mjd);
    p[2] = toBcd(static_cast<unsigned>(sec / 3600));
    p[3] = toBcd(static_cast<unsigned>(sec / 60 % 60));
    p[4] = toBcd(static_cast<unsigned>(sec % 60));
}

// ---------------------------------------------------------------------------
TsDemux::TsDemux() : textTable_(15) { reset(); }

void TsDemux::reset() {
    pids_.clear();
    psiPids_.clear();
    pesPids_.clear();
    partialPids_.clear();
    services_.clear();
    lcns_.clear();
    scrambledPids_.clear();
    tsid_ = 0;
    networkName_.clear();
    clock_ = 0;
    clockOffset_ = 0;
    clockValid_ = false;
    generation_ = 0;
    stats_ = TsStats();
    carry_.clear();
    sync_ = false;
    lostCounted_ = false;
    const std::uint16_t fixed[] = {0x0000, 0x0010, 0x0011, 0x0012, 0x0014, 0x0027};
    psiPids_.insert(fixed, fixed + 6);
}

const Service* TsDemux::service(std::uint16_t id) const {
    std::map<std::uint16_t, Service>::const_iterator it = services_.find(id);
    return it == services_.end() ? 0 : &it->second;
}

void TsDemux::subscribe(std::uint16_t pid, bool partial) {
    pesPids_.insert(pid);
    if (partial) partialPids_.insert(pid);
    else partialPids_.erase(pid);
}

void TsDemux::unsubscribeAll() {
    for (std::set<std::uint16_t>::const_iterator it = pesPids_.begin(); it != pesPids_.end(); ++it) {
        PidState& st = pids_[*it];
        st.pes.clear();
        st.pesOpen = false;
    }
    pesPids_.clear();
    partialPids_.clear();
}

void TsDemux::feed(const std::uint8_t* p, std::size_t n) {
    carry_.insert(carry_.end(), p, p + n);
    std::size_t i = 0;
    while (carry_.size() - i >= kTsPacket) {
        // In step, a 0x47 is enough; otherwise the next packet's 0x47 must
        // be there too (waiting for it if it has not arrived).
        const bool here = carry_[i] == 0x47;
        bool next = sync_;
        if (!next) {
            if (i + kTsPacket >= carry_.size()) break;
            next = carry_[i + kTsPacket] == 0x47;
        }
        if (here && next) {
            feedPacket(&carry_[i]);
            i += kTsPacket;
            sync_ = true;
        } else {
            if (sync_ || !lostCounted_) ++stats_.resyncs;
            sync_ = false;
            lostCounted_ = true;
            ++i;
        }
    }
    if (sync_) lostCounted_ = false;
    carry_.erase(carry_.begin(), carry_.begin() + static_cast<std::ptrdiff_t>(i));
}

void TsDemux::feedPacket(const std::uint8_t* p) {
    ++stats_.packets;
    if (p[0] != 0x47) return;
    if (p[1] & 0x80) {
        ++stats_.teiPackets;
        return;
    }
    const bool start = (p[1] & 0x40) != 0;
    const std::uint16_t pid = static_cast<std::uint16_t>((p[1] & 0x1f) << 8 | p[2]);
    if (pid == 0x1fff) return;
    if ((p[3] & 0xc0) && !scrambledPids_.count(pid)) {  // transport_scrambling_control
        scrambledPids_.insert(pid);
        markScrambled();
    }
    const bool psi = psiPids_.count(pid) != 0, pes = pesPids_.count(pid) != 0;
    if (!psi && !pes) return;
    const unsigned afc = (p[3] >> 4) & 3u, cc = p[3] & 0x0fu;
    std::size_t off = 4;
    if (afc & 2u) off += 1 + static_cast<std::size_t>(p[4]);
    if (!(afc & 1u) || off >= kTsPacket) return;
    PidState& st = pids_[pid];
    if (st.cc >= 0) {
        if (static_cast<int>(cc) == st.cc) return;  // a duplicate packet
        if (static_cast<int>(cc) != ((st.cc + 1) & 0x0f)) {
            ++stats_.ccErrors;
            st.sec.clear();
            if (st.pesOpen && pes && partialPids_.count(pid)) pesDone(pid, st, true);
            st.pes.clear();
            st.pesOpen = false;
        }
    }
    st.cc = static_cast<int>(cc);
    if (psi) sectionBytes(pid, st, p + off, kTsPacket - off, start);
    else pesBytes(pid, st, p + off, kTsPacket - off, start);
}

void TsDemux::sectionBytes(std::uint16_t pid, PidState& st, const std::uint8_t* p, std::size_t n, bool start) {
    if (start) {
        const std::size_t ptr = p[0];
        if (1 + ptr > n) {
            st.sec.clear();
            return;
        }
        if (!st.sec.empty()) {
            st.sec.insert(st.sec.end(), p + 1, p + 1 + ptr);
            if (st.sec.size() >= 3) {
                const std::size_t len = 3 + ((st.sec[1] & 0x0fu) << 8 | st.sec[2]);
                if (st.sec.size() >= len) section(pid, &st.sec[0], len);
            }
        }
        st.sec.assign(p + 1 + ptr, p + n);
    } else {
        if (st.sec.empty()) return;  // in the middle of a section we lost
        st.sec.insert(st.sec.end(), p, p + n);
    }
    while (st.sec.size() >= 3) {
        if (st.sec[0] == 0xff) {  // stuffing: nothing more in this packet
            st.sec.clear();
            break;
        }
        const std::size_t len = 3 + ((st.sec[1] & 0x0fu) << 8 | st.sec[2]);
        if (len > kMaxSection) {
            st.sec.clear();
            break;
        }
        if (st.sec.size() < len) break;
        std::vector<std::uint8_t> one(st.sec.begin(), st.sec.begin() + static_cast<std::ptrdiff_t>(len));
        st.sec.erase(st.sec.begin(), st.sec.begin() + static_cast<std::ptrdiff_t>(len));
        section(pid, &one[0], len);
    }
}

void TsDemux::section(std::uint16_t pid, const std::uint8_t* s, std::size_t n) {
    const std::uint8_t tid = s[0];
    const bool syntax = (s[1] & 0x80) != 0;
    if (syntax || tid == 0x73) {
        if (n < (syntax ? 12u : 7u) || crc32Mpeg(s, n) != 0) {
            ++stats_.crcErrors;
            return;
        }
    }
    if (tid == 0x00 && pid == 0x0000 && syntax) onPat(s, n);
    else if (tid == 0x02 && syntax) onPmt(s, n);
    else if (tid == 0x42 && pid == 0x0011 && syntax) onSdt(s, n);
    else if (tid == 0x40 && pid == 0x0010 && syntax) onNit(s, n);
    else if (tid == 0x4e && (pid == 0x0012 || pid == 0x0027) && syntax) onEit(s, n);
    else if ((tid == 0x70 || tid == 0x73) && pid == 0x0014) onTime(s, n, tid == 0x73);
}

void TsDemux::onPat(const std::uint8_t* s, std::size_t n) {
    tsid_ = static_cast<std::uint16_t>(be16(s + 3));
    for (std::size_t i = 8; i + 4 <= n - 4; i += 4) {
        const std::uint16_t prog = static_cast<std::uint16_t>(be16(s + i));
        const std::uint16_t pid = static_cast<std::uint16_t>(be16(s + i + 2) & 0x1fff);
        if (!prog) continue;  // the NIT's PID
        Service& sv = services_[prog];
        if (sv.id != prog || sv.pmtPid != pid) {
            sv.id = prog;
            sv.pmtPid = pid;
            ++generation_;
        }
        psiPids_.insert(pid);
    }
    if (!lcns_.empty()) applyLcns();
}

void TsDemux::onPmt(const std::uint8_t* s, std::size_t n) {
    const std::uint16_t prog = static_cast<std::uint16_t>(be16(s + 3));
    std::map<std::uint16_t, Service>::iterator it = services_.find(prog);
    if (it == services_.end()) return;  // not (yet) in the PAT
    const std::size_t end = n - 4;
    if (end < 12) return;
    std::vector<EsInfo> streams;
    const std::uint16_t pcr = static_cast<std::uint16_t>(be16(s + 8) & 0x1fff);
    const std::size_t pil = be16(s + 10) & 0x0fffu;
    bool caProg = false;
    for (std::size_t d = 12; d + 2 <= std::min(end, 12 + pil); d += 2 + s[d + 1])
        if (s[d] == 0x09) caProg = true;
    std::size_t i = 12 + pil;
    while (i + 5 <= end) {
        EsInfo es;
        es.type = s[i];
        es.pid = static_cast<std::uint16_t>(be16(s + i + 1) & 0x1fff);
        const std::size_t dl = be16(s + i + 3) & 0x0fffu;
        std::size_t d = i + 5;
        const std::size_t dend = std::min(end, d + dl);
        while (d + 2 <= dend) {
            const std::size_t len = s[d + 1];
            if (d + 2 + len > dend) break;
            if (s[d] == 0x0a && len >= 3) es.language.assign(reinterpret_cast<const char*>(s + d + 2), 3);
            else if (s[d] == 0x09) es.ca = true;
            else if (s[d] == 0x6a || s[d] == 0x7a || s[d] == 0x7c || s[d] == 0x59 || s[d] == 0x56) {
                if (!es.dvbTag) es.dvbTag = s[d];
            }
            d += 2 + len;
        }
        streams.push_back(es);
        i = d > dend ? d : dend;
    }
    Service& sv = it->second;
    bool ca = caProg;
    for (std::size_t k = 0; k < streams.size(); ++k) ca = ca || streams[k].ca;
    bool same = sv.hasPmt && sv.pcrPid == pcr && sv.streams.size() == streams.size() && sv.caPmt == ca;
    for (std::size_t k = 0; same && k < streams.size(); ++k)
        same = sv.streams[k].pid == streams[k].pid && sv.streams[k].type == streams[k].type &&
               sv.streams[k].dvbTag == streams[k].dvbTag && sv.streams[k].language == streams[k].language;
    if (!same) {
        sv.streams = streams;
        sv.pcrPid = pcr;
        sv.hasPmt = true;
        sv.caPmt = ca;
        ++generation_;
        markScrambled();
    }
}

void TsDemux::onSdt(const std::uint8_t* s, std::size_t n) {
    const std::size_t end = n - 4;
    std::size_t i = 11;
    while (i + 5 <= end) {
        const std::uint16_t sid = static_cast<std::uint16_t>(be16(s + i));
        const bool freeCa = (s[i + 3] & 0x10) != 0;
        const std::size_t dl = be16(s + i + 3) & 0x0fffu;
        std::size_t d = i + 5;
        if (services_.count(sid) && services_[sid].freeCa != freeCa) {
            services_[sid].freeCa = freeCa;
            ++generation_;
        }
        const std::size_t dend = std::min(end, d + dl);
        while (d + 2 <= dend) {
            const std::size_t len = s[d + 1];
            if (d + 2 + len > dend) break;
            if (s[d] == 0x48 && len >= 3) {
                const std::uint8_t* q = s + d + 2;
                const std::size_t pl = q[1];
                if (2 + pl + 1 <= len) {
                    const std::size_t nl = q[2 + pl];
                    if (3 + pl + nl <= len) {
                        Service& sv = services_[sid];
                        const std::string prov = siText(q + 2, pl, textTable_), name = siText(q + 3 + pl, nl, textTable_);
                        if (sv.id != sid || sv.name != name || sv.provider != prov || sv.type != q[0]) {
                            sv.freeCa = freeCa;
                            sv.id = sid;
                            sv.type = q[0];
                            sv.provider = prov;
                            sv.name = name;
                            ++generation_;
                        }
                    }
                }
            }
            d += 2 + len;
        }
        i = dend;
    }
}

void TsDemux::onNit(const std::uint8_t* s, std::size_t n) {
    const std::size_t end = n - 4;
    if (end < 10) return;
    const std::size_t dl = be16(s + 8) & 0x0fffu;
    std::size_t d = 10;
    const std::size_t dend = std::min(end, d + dl);
    while (d + 2 <= dend) {
        const std::size_t len = s[d + 1];
        if (d + 2 + len > dend) break;
        if (s[d] == 0x40) {
            const std::string name = siText(s + d + 2, len, textTable_);
            if (name != networkName_) {
                networkName_ = name;
                ++generation_;
            }
        }
        d += 2 + len;
    }
    // the transport streams: their services' logical channel numbers
    // (descriptor 0x83, EICTA / NorDig: service_id, visible, 10-bit LCN)
    std::size_t t = 10 + dl;
    if (t + 2 > end) return;
    const std::size_t tend = std::min(end, t + 2 + (be16(s + t) & 0x0fffu));
    t += 2;
    while (t + 6 <= tend) {
        const std::uint16_t tsid = static_cast<std::uint16_t>(be16(s + t));
        const std::size_t tl = be16(s + t + 4) & 0x0fffu;
        std::size_t e = t + 6;
        const std::size_t eend = std::min(tend, e + tl);
        while (e + 2 <= eend) {
            const std::size_t len = s[e + 1];
            if (e + 2 + len > eend) break;
            if (s[e] == 0x83)
                for (std::size_t k = 0; k + 4 <= len; k += 4) {
                    const std::uint8_t* q = s + e + 2 + k;
                    lcns_[static_cast<std::uint32_t>(tsid) << 16 | be16(q)] = static_cast<int>(be16(q + 2) & 0x03ffu);
                }
            e += 2 + len;
        }
        t = eend;
    }
    applyLcns();
}

void TsDemux::applyLcns() {
    for (std::map<std::uint16_t, Service>::iterator it = services_.begin(); it != services_.end(); ++it) {
        std::map<std::uint32_t, int>::const_iterator l = lcns_.find(static_cast<std::uint32_t>(tsid_) << 16 | it->first);
        const int lcn = l == lcns_.end() ? -1 : l->second;
        if (it->second.lcn != lcn) {
            it->second.lcn = lcn;
            ++generation_;
        }
    }
}

void TsDemux::markScrambled() {
    for (std::map<std::uint16_t, Service>::iterator it = services_.begin(); it != services_.end(); ++it) {
        Service& sv = it->second;
        bool seen = false;
        for (std::size_t k = 0; k < sv.streams.size() && !seen; ++k)
            seen = scrambledPids_.count(sv.streams[k].pid) != 0 &&
                   (isVideoStream(sv.streams[k].type) || isAudioStream(sv.streams[k].type));
        if (sv.scrambledSeen != seen) {
            sv.scrambledSeen = seen;
            ++generation_;
        }
    }
}

void TsDemux::onEit(const std::uint8_t* s, std::size_t n) {
    const std::uint16_t sid = static_cast<std::uint16_t>(be16(s + 3));
    const int secNum = s[6];
    if (secNum > 1) return;
    const std::size_t end = n - 4;
    Event e;
    std::size_t i = 14;
    if (i + 12 <= end) {
        e.id = static_cast<std::uint16_t>(be16(s + i));
        e.start = mjdBcdTime(s + i + 2);
        e.duration = static_cast<int>(bcd(s[i + 7]) * 3600 + bcd(s[i + 8]) * 60 + bcd(s[i + 9]));
        const std::size_t dl = be16(s + i + 10) & 0x0fffu;
        std::size_t d = i + 12;
        const std::size_t dend = std::min(end, d + dl);
        while (d + 2 <= dend) {
            const std::size_t len = s[d + 1];
            if (d + 2 + len > dend) break;
            if (s[d] == 0x4d && len >= 5) {
                const std::uint8_t* q = s + d + 2;
                const std::size_t nl = q[3];
                if (4 + nl + 1 <= len) {
                    const std::size_t tl = q[4 + nl];
                    e.name = siText(q + 4, nl, textTable_);
                    if (5 + nl + tl <= len) e.text = siText(q + 5 + nl, tl, textTable_);
                    e.valid = true;
                }
            }
            d += 2 + len;
        }
        if (e.start >= 0) e.valid = true;
    }
    Service& sv = services_[sid];
    sv.id = sid;
    Event& slot = secNum == 0 ? sv.present : sv.following;
    if (slot.id != e.id || slot.name != e.name || slot.start != e.start || slot.valid != e.valid) {
        slot = e;
        ++generation_;
    }
}

void TsDemux::onTime(const std::uint8_t* s, std::size_t n, bool tot) {
    if (n < 8) return;
    const long long t = mjdBcdTime(s + 3);
    if (t < 0) return;
    clock_ = t;
    clockValid_ = true;
    if (!tot || n < 14) return;
    const std::size_t dl = be16(s + 8) & 0x0fffu;
    std::size_t d = 10;
    const std::size_t dend = std::min(n - 4, d + dl);
    while (d + 2 <= dend) {
        const std::size_t len = s[d + 1];
        if (d + 2 + len > dend) break;
        if (s[d] == 0x58 && len >= 13) {
            const std::uint8_t* q = s + d + 2;
            const int minutes = static_cast<int>(bcd(q[4]) * 60 + bcd(q[5]));
            clockOffset_ = (q[3] & 1) ? -minutes : minutes;
        }
        d += 2 + len;
    }
}

void TsDemux::pesBytes(std::uint16_t pid, PidState& st, const std::uint8_t* p, std::size_t n, bool start) {
    if (start) {
        if (st.pesOpen) pesDone(pid, st);
        st.pes.assign(p, p + n);
        st.pesOpen = true;
    } else {
        if (!st.pesOpen) return;
        st.pes.insert(st.pes.end(), p, p + n);
        if (st.pes.size() > kMaxPes) {
            st.pes.clear();
            st.pesOpen = false;
            return;
        }
    }
    if (st.pes.size() >= 6) {
        const std::size_t len = be16(&st.pes[4]);
        if (len && st.pes.size() >= 6 + len) pesDone(pid, st);
    }
}

void TsDemux::pesDone(std::uint16_t pid, PidState& st, bool partial) {
    st.pesOpen = false;
    const std::vector<std::uint8_t>& b = st.pes;
    if (b.size() < 9 || b[0] != 0 || b[1] != 0 || b[2] != 1) return;
    Pes pes;
    pes.pid = pid;
    pes.partial = partial;
    pes.streamId = b[3];
    std::size_t end = b.size();
    const std::size_t len = be16(&b[4]);
    if (len) end = std::min(end, 6 + len);
    std::size_t at = 6;
    const std::uint8_t sid = b[3];
    if (sid != 0xbc && sid != 0xbe && sid != 0xbf && sid != 0xf0 && sid != 0xf1 && sid != 0xff && sid != 0xf2 && sid != 0xf8) {
        const std::uint8_t flags = b[7];
        const std::size_t hl = b[8];
        if (9 + hl > end) return;
        if ((flags & 0x80) && hl >= 5) pes.pts = readTimestamp(&b[9]);
        if ((flags & 0xc0) == 0xc0 && hl >= 10) pes.dts = readTimestamp(&b[14]);
        at = 9 + hl;
    }
    pes.data = b.empty() ? 0 : &b[0] + at;
    pes.size = end - at;
    if (partial) {
        if (!pes.size) return;
        ++stats_.partialPes;
    }
    if (pesHandler_) pesHandler_(pes);
    st.pes.clear();
}

// ---------------------------------------------------------------------------
std::vector<std::uint8_t> TsMux::section(std::uint8_t tableId, std::uint16_t idExt, std::uint8_t version,
                                         std::uint8_t secNum, std::uint8_t lastSecNum,
                                         const std::vector<std::uint8_t>& body) {
    const std::size_t len = 5 + body.size() + 4;
    std::vector<std::uint8_t> s;
    s.push_back(tableId);
    s.push_back(static_cast<std::uint8_t>(0xb0 | (len >> 8)));
    s.push_back(static_cast<std::uint8_t>(len));
    s.push_back(static_cast<std::uint8_t>(idExt >> 8));
    s.push_back(static_cast<std::uint8_t>(idExt));
    s.push_back(static_cast<std::uint8_t>(0xc1 | (version & 0x1f) << 1));
    s.push_back(secNum);
    s.push_back(lastSecNum);
    s.insert(s.end(), body.begin(), body.end());
    const std::uint32_t crc = crc32Mpeg(&s[0], s.size());
    for (int k = 3; k >= 0; --k) s.push_back(static_cast<std::uint8_t>(crc >> (8 * k)));
    return s;
}

namespace {
void put16(std::vector<std::uint8_t>& v, unsigned x) {
    v.push_back(static_cast<std::uint8_t>(x >> 8));
    v.push_back(static_cast<std::uint8_t>(x));
}
void putText(std::vector<std::uint8_t>& v, const std::string& utf8) {
    const std::string t = toLatin9(utf8).substr(0, 255);
    v.push_back(static_cast<std::uint8_t>(t.size()));
    v.insert(v.end(), t.begin(), t.end());
}
}  // namespace

std::vector<std::uint8_t> TsMux::pat(std::uint16_t tsid, const std::vector<std::pair<std::uint16_t, std::uint16_t> >& programs) {
    std::vector<std::uint8_t> b;
    for (std::size_t i = 0; i < programs.size(); ++i) {
        put16(b, programs[i].first);
        put16(b, 0xe000u | programs[i].second);
    }
    return section(0x00, tsid, 0, 0, 0, b);
}

std::vector<std::uint8_t> TsMux::pmt(std::uint16_t program, std::uint16_t pcrPid, const std::vector<EsInfo>& streams) {
    std::vector<std::uint8_t> b;
    put16(b, 0xe000u | pcrPid);
    put16(b, 0xf000u);
    for (std::size_t i = 0; i < streams.size(); ++i) {
        b.push_back(streams[i].type);
        put16(b, 0xe000u | streams[i].pid);
        if (streams[i].language.size() == 3) {
            put16(b, 0xf000u | 6);
            b.push_back(0x0a);
            b.push_back(4);
            b.insert(b.end(), streams[i].language.begin(), streams[i].language.end());
            b.push_back(0);
        } else {
            put16(b, 0xf000u);
        }
    }
    return section(0x02, program, 0, 0, 0, b);
}

std::vector<std::uint8_t> TsMux::sdt(std::uint16_t tsid, std::uint16_t onid, const std::vector<SdtEntry>& services) {
    std::vector<std::uint8_t> b;
    put16(b, onid);
    b.push_back(0xff);
    for (std::size_t i = 0; i < services.size(); ++i) {
        std::vector<std::uint8_t> d;
        d.push_back(services[i].type);
        putText(d, services[i].provider);
        putText(d, services[i].name);
        put16(b, services[i].id);
        b.push_back(0xfc);
        put16(b, (services[i].freeCa ? 0x9000u : 0x8000u) | (d.size() + 2));  // running; free_CA_mode
        b.push_back(0x48);
        b.push_back(static_cast<std::uint8_t>(d.size()));
        b.insert(b.end(), d.begin(), d.end());
    }
    return section(0x42, tsid, 0, 0, 0, b);
}

std::vector<std::uint8_t> TsMux::nit(std::uint16_t nid, const std::string& name) {
    std::vector<std::uint8_t> d;
    putText(d, name);
    std::vector<std::uint8_t> b;
    put16(b, 0xf000u | d.size() + 1);
    b.push_back(0x40);
    b.insert(b.end(), d.begin(), d.end());
    put16(b, 0xf000u);
    return section(0x40, nid, 0, 0, 0, b);
}

std::vector<std::uint8_t> TsMux::eitPf(std::uint16_t sid, std::uint16_t tsid, std::uint16_t onid, int secNum, const Event& e) {
    std::vector<std::uint8_t> b;
    put16(b, tsid);
    put16(b, onid);
    b.push_back(1);
    b.push_back(0x4e);
    if (e.valid) {
        std::vector<std::uint8_t> d;
        d.push_back('p');
        d.push_back('o');
        d.push_back('r');
        putText(d, e.name);
        putText(d, e.text);
        put16(b, e.id);
        std::uint8_t t[5];
        timeToMjdBcd(e.start, t);
        b.insert(b.end(), t, t + 5);
        b.push_back(toBcd(static_cast<unsigned>(e.duration / 3600)));
        b.push_back(toBcd(static_cast<unsigned>(e.duration / 60 % 60)));
        b.push_back(toBcd(static_cast<unsigned>(e.duration % 60)));
        put16(b, (secNum == 0 ? 0x8000u : 0x2000u) | (d.size() + 2));
        b.push_back(0x4d);
        b.push_back(static_cast<std::uint8_t>(d.size()));
        b.insert(b.end(), d.begin(), d.end());
    }
    return section(0x4e, sid, 0, static_cast<std::uint8_t>(secNum), 1, b);
}

std::vector<std::uint8_t> TsMux::tdt(long long t) {
    std::vector<std::uint8_t> s(8);
    s[0] = 0x70;
    s[1] = 0x70;
    s[2] = 5;
    timeToMjdBcd(t, &s[3]);
    return s;
}

std::vector<std::uint8_t> TsMux::tot(long long t, int offsetMinutes) {
    std::vector<std::uint8_t> s(3);
    s[0] = 0x73;
    std::uint8_t tm[5];
    timeToMjdBcd(t, tm);
    s.insert(s.end(), tm, tm + 5);
    put16(s, 0xf000u | 15);
    s.push_back(0x58);
    s.push_back(13);
    s.push_back('B');
    s.push_back('R');
    s.push_back('A');
    const unsigned m = static_cast<unsigned>(offsetMinutes < 0 ? -offsetMinutes : offsetMinutes);
    s.push_back(static_cast<std::uint8_t>(0x02 | (offsetMinutes < 0 ? 1 : 0)));
    s.push_back(toBcd(m / 60));
    s.push_back(toBcd(m % 60));
    s.insert(s.end(), tm, tm + 5);  // time_of_change (none planned)
    s.push_back(toBcd(m / 60));
    s.push_back(toBcd(m % 60));
    const std::size_t len = s.size() - 3 + 4;
    s[1] = static_cast<std::uint8_t>(0x70 | (len >> 8));
    s[2] = static_cast<std::uint8_t>(len);
    const std::uint32_t crc = crc32Mpeg(&s[0], s.size());
    for (int k = 3; k >= 0; --k) s.push_back(static_cast<std::uint8_t>(crc >> (8 * k)));
    return s;
}

void TsMux::putSection(std::uint16_t pid, const std::vector<std::uint8_t>& sec, std::vector<std::uint8_t>& ts) {
    std::vector<std::uint8_t> payload(1, 0);  // pointer field
    payload.insert(payload.end(), sec.begin(), sec.end());
    for (std::size_t at = 0; at < payload.size(); at += 184) {
        ts.push_back(0x47);
        ts.push_back(static_cast<std::uint8_t>((at == 0 ? 0x40 : 0) | (pid >> 8 & 0x1f)));
        ts.push_back(static_cast<std::uint8_t>(pid));
        ts.push_back(static_cast<std::uint8_t>(0x10 | nextCc(pid)));
        const std::size_t m = std::min<std::size_t>(184, payload.size() - at);
        ts.insert(ts.end(), payload.begin() + static_cast<std::ptrdiff_t>(at), payload.begin() + static_cast<std::ptrdiff_t>(at + m));
        ts.insert(ts.end(), 184 - m, 0xff);
    }
}

void TsMux::putPes(std::uint16_t pid, std::uint8_t streamId, const std::uint8_t* es, std::size_t n, long long pts,
                   long long dts, long long pcr, std::vector<std::uint8_t>& ts) {
    std::vector<std::uint8_t> pes;
    pes.push_back(0);
    pes.push_back(0);
    pes.push_back(1);
    pes.push_back(streamId);
    const std::size_t hl = (pts >= 0 ? 5u : 0u) + (pts >= 0 && dts >= 0 ? 5u : 0u);
    const std::size_t total = 3 + hl + n;
    put16(pes, total <= 0xffff ? static_cast<unsigned>(total) : 0u);
    pes.push_back(0x80);
    pes.push_back(static_cast<std::uint8_t>(pts >= 0 ? (dts >= 0 ? 0xc0 : 0x80) : 0x00));
    pes.push_back(static_cast<std::uint8_t>(hl));
    if (pts >= 0) writeTimestamp(dts >= 0 ? 3 : 2, pts, pes);
    if (pts >= 0 && dts >= 0) writeTimestamp(1, dts, pes);
    pes.insert(pes.end(), es, es + n);

    std::size_t at = 0;
    bool first = true;
    while (at < pes.size()) {
        const bool withPcr = first && pcr >= 0;
        std::size_t afLen = withPcr ? 7 : 0;  // adaptation_field_length (bytes after it)
        bool af = withPcr;
        std::size_t room = 184 - (af ? 1 + afLen : 0);
        const std::size_t r = pes.size() - at;
        if (r < room) {
            std::size_t stuff = room - r;
            if (!af) {
                af = true;
                afLen = stuff - 1;  // stuff >= 1: the length byte itself, then flags + 0xff
            } else {
                afLen += stuff;
            }
            room = r;
        }
        ts.push_back(0x47);
        ts.push_back(static_cast<std::uint8_t>((first ? 0x40 : 0) | (pid >> 8 & 0x1f)));
        ts.push_back(static_cast<std::uint8_t>(pid));
        ts.push_back(static_cast<std::uint8_t>((af ? 0x30 : 0x10) | nextCc(pid)));
        if (af) {
            ts.push_back(static_cast<std::uint8_t>(afLen));
            std::size_t used = 0;
            if (afLen > 0) {
                ts.push_back(withPcr ? 0x10 : 0x00);
                used = 1;
                if (withPcr) {
                    const long long base = pcr / 300, ext = pcr % 300;
                    ts.push_back(static_cast<std::uint8_t>(base >> 25));
                    ts.push_back(static_cast<std::uint8_t>(base >> 17));
                    ts.push_back(static_cast<std::uint8_t>(base >> 9));
                    ts.push_back(static_cast<std::uint8_t>(base >> 1));
                    ts.push_back(static_cast<std::uint8_t>((base & 1) << 7 | 0x7e | (ext >> 8)));
                    ts.push_back(static_cast<std::uint8_t>(ext));
                    used += 6;
                }
            }
            ts.insert(ts.end(), afLen - used, 0xff);
        }
        ts.insert(ts.end(), pes.begin() + static_cast<std::ptrdiff_t>(at), pes.begin() + static_cast<std::ptrdiff_t>(at + room));
        at += room;
        first = false;
    }
}

void TsMux::putNull(std::vector<std::uint8_t>& ts) {
    ts.push_back(0x47);
    ts.push_back(0x1f);
    ts.push_back(0xff);
    ts.push_back(0x10);
    ts.insert(ts.end(), 184, 0xff);
}

}  // namespace dtv
