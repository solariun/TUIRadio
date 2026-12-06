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

}  // namespace

bool isVideoStream(std::uint8_t t) { return t == StreamMpeg2Video || t == StreamH264 || t == StreamHevc || t == 0x01; }
bool isAudioStream(std::uint8_t t) {
    return t == StreamMpeg1Audio || t == StreamMpeg2Audio || t == StreamAacAdts || t == StreamAacLatm || t == StreamAc3;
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
std::string siText(const std::uint8_t* p, std::size_t n) {
    std::string out;
    if (!n) return out;
    std::size_t i = 0;
    int table = 15;  // ISO 8859-15 (ABNT NBR 15603) unless told otherwise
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
        else putUtf8(table == 15 ? latin9(b) : b, out);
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
TsDemux::TsDemux() { reset(); }

void TsDemux::reset() {
    pids_.clear();
    psiPids_.clear();
    pesPids_.clear();
    services_.clear();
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

void TsDemux::subscribe(std::uint16_t pid) { pesPids_.insert(pid); }

void TsDemux::unsubscribeAll() {
    for (std::set<std::uint16_t>::const_iterator it = pesPids_.begin(); it != pesPids_.end(); ++it) {
        PidState& st = pids_[*it];
        st.pes.clear();
        st.pesOpen = false;
    }
    pesPids_.clear();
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
}

void TsDemux::onPmt(const std::uint8_t* s, std::size_t n) {
    const std::uint16_t prog = static_cast<std::uint16_t>(be16(s + 3));
    std::map<std::uint16_t, Service>::iterator it = services_.find(prog);
    if (it == services_.end()) return;  // not (yet) in the PAT
    const std::size_t end = n - 4;
    if (end < 12) return;
    std::vector<EsInfo> streams;
    const std::uint16_t pcr = static_cast<std::uint16_t>(be16(s + 8) & 0x1fff);
    std::size_t i = 12 + (be16(s + 10) & 0x0fffu);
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
            d += 2 + len;
        }
        streams.push_back(es);
        i = d > dend ? d : dend;
    }
    Service& sv = it->second;
    bool same = sv.hasPmt && sv.pcrPid == pcr && sv.streams.size() == streams.size();
    for (std::size_t k = 0; same && k < streams.size(); ++k)
        same = sv.streams[k].pid == streams[k].pid && sv.streams[k].type == streams[k].type;
    if (!same) {
        sv.streams = streams;
        sv.pcrPid = pcr;
        sv.hasPmt = true;
        ++generation_;
    }
}

void TsDemux::onSdt(const std::uint8_t* s, std::size_t n) {
    const std::size_t end = n - 4;
    std::size_t i = 11;
    while (i + 5 <= end) {
        const std::uint16_t sid = static_cast<std::uint16_t>(be16(s + i));
        const std::size_t dl = be16(s + i + 3) & 0x0fffu;
        std::size_t d = i + 5;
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
                        const std::string prov = siText(q + 2, pl), name = siText(q + 3 + pl, nl);
                        if (sv.id != sid || sv.name != name || sv.provider != prov || sv.type != q[0]) {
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
            const std::string name = siText(s + d + 2, len);
            if (name != networkName_) {
                networkName_ = name;
                ++generation_;
            }
        }
        d += 2 + len;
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
                    e.name = siText(q + 4, nl);
                    if (5 + nl + tl <= len) e.text = siText(q + 5 + nl, tl);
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

void TsDemux::pesDone(std::uint16_t pid, PidState& st) {
    st.pesOpen = false;
    const std::vector<std::uint8_t>& b = st.pes;
    if (b.size() < 9 || b[0] != 0 || b[1] != 0 || b[2] != 1) return;
    Pes pes;
    pes.pid = pid;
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
        put16(b, 0x8000u | (d.size() + 2));  // running, not scrambled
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
