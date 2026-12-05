// ============================================================================
//  tuiradio-decoders - reusable C++11 decoders for radio text and picture
//  modes (part of TUIRadio, https://github.com/solariun/TUIRadio).
//  SPDX-License-Identifier: GPL-3.0-or-later
// ----------------------------------------------------------------------------
//  File:   src/decoders/LoraMesh.cpp
//  Layer:  Library libtuiradio-decoders
//
//  What this file does
//  -------------------
//  Meshtastic on top of a LoRa packet (LoraInternal.h): the 16-byte radio
//  header, the channel key (default "AQ==" and those added), AES-CTR
//  decryption, a bounded protobuf reader, and the common messages (Data and
//  its payloads: text, position, node info, telemetry, traceroute, neighbour
//  info, routing, waypoint, map report) to one line of text.  Field numbers
//  from github.com/meshtastic/protobufs (mesh.proto, portnums.proto,
//  telemetry.proto, mqtt.proto), checked December 2026.
//
//  Contributing
//  ------------
//  Everything here comes from the air: every string goes through
//  safeText(), every length is bounded, the reader never reads past the end.
// ============================================================================
#include "LoraInternal.h"

#include <cmath>
#include <cstdarg>
#include <cstdio>
#include <cstring>

#include "Ax25.h"  // aprsDistance()
#include "Decoder.h"

namespace dec {
namespace lora {

// ------------------------------------------------------------ protobuf ---
bool PbReader::next(unsigned& field, unsigned& wire) {
    if (!ok_ || p_ >= end_) return false;
    const unsigned long long key = varint();
    if (!ok_) return false;
    field = static_cast<unsigned>(key >> 3);
    wire = static_cast<unsigned>(key & 7);
    if (field == 0 || key >> 3 > 0x1FFFFFFF) {
        ok_ = false;
        return false;
    }
    return true;
}

unsigned long long PbReader::varint() {
    unsigned long long v = 0;
    for (int s = 0; s < 70; s += 7) {
        if (p_ >= end_) {
            ok_ = false;
            return 0;
        }
        const u8 b = *p_++;
        if (s < 64) v |= static_cast<unsigned long long>(b & 0x7F) << s;
        if (!(b & 0x80)) return v;
    }
    ok_ = false;
    return 0;
}

unsigned PbReader::fixed32() {
    if (end_ - p_ < 4) {
        ok_ = false;
        p_ = end_;
        return 0;
    }
    const unsigned v = p_[0] | static_cast<unsigned>(p_[1]) << 8 | static_cast<unsigned>(p_[2]) << 16 |
                       static_cast<unsigned>(p_[3]) << 24;
    p_ += 4;
    return v;
}

unsigned long long PbReader::fixed64() {
    const unsigned long long lo = fixed32();
    const unsigned long long hi = fixed32();
    return lo | hi << 32;
}

bool PbReader::bytes(const u8*& d, std::size_t& n) {
    const unsigned long long len = varint();
    if (!ok_ || len > static_cast<unsigned long long>(end_ - p_)) {
        ok_ = false;
        return false;
    }
    d = p_;
    n = static_cast<std::size_t>(len);
    p_ += n;
    return true;
}

bool PbReader::skip(unsigned wire) {
    const u8* d;
    std::size_t n;
    switch (wire) {
        case 0: varint(); break;
        case 1: fixed64(); break;
        case 2: bytes(d, n); break;
        case 5: fixed32(); break;
        default: ok_ = false;
    }
    return ok_;
}

static void rawVarint(std::vector<u8>& o, unsigned long long v) {
    while (v >= 0x80) {
        o.push_back(static_cast<u8>(v | 0x80));
        v >>= 7;
    }
    o.push_back(static_cast<u8>(v));
}
void pbVarint(std::vector<u8>& o, unsigned field, unsigned long long v) {
    rawVarint(o, field << 3);
    rawVarint(o, v);
}
void pbSint(std::vector<u8>& o, unsigned field, long long v) {
    pbVarint(o, field, (static_cast<unsigned long long>(v) << 1) ^ static_cast<unsigned long long>(v >> 63));
}
void pbFixed32(std::vector<u8>& o, unsigned field, unsigned v) {
    rawVarint(o, field << 3 | 5);
    for (int i = 0; i < 4; ++i) o.push_back(static_cast<u8>(v >> (8 * i)));
}
void pbFloat(std::vector<u8>& o, unsigned field, float f) {
    unsigned v;
    std::memcpy(&v, &f, 4);
    pbFixed32(o, field, v);
}
void pbBytes(std::vector<u8>& o, unsigned field, const std::vector<u8>& v) {
    rawVarint(o, field << 3 | 2);
    rawVarint(o, v.size());
    o.insert(o.end(), v.begin(), v.end());
}
void pbString(std::vector<u8>& o, unsigned field, const std::string& s) {
    pbBytes(o, field, std::vector<u8>(s.begin(), s.end()));
}

// ---------------------------------------------------------------- keys ---
const u8 kMeshDefaultKey[16] = {0xd4, 0xf1, 0xbb, 0x3a, 0x20, 0x29, 0x07, 0x59,
                                0xf0, 0xbc, 0xff, 0xab, 0xcf, 0x4e, 0x69, 0x01};

bool meshExpandKey(const std::vector<u8>& psk, std::vector<u8>& key) {
    key.clear();
    if (psk.empty()) return true;
    if (psk.size() == 1) {
        if (psk[0] == 0) return true;  // index 0: no encryption
        key.assign(kMeshDefaultKey, kMeshDefaultKey + 16);
        key[15] = static_cast<u8>(key[15] + psk[0] - 1);
        return true;
    }
    if (psk.size() == 16 || psk.size() == 32) {
        key = psk;
        return true;
    }
    return false;
}

u8 meshChannelHash(const std::string& name, const std::vector<u8>& key) {
    u8 h = 0;
    for (std::size_t i = 0; i < name.size(); ++i) h ^= static_cast<u8>(name[i]);
    for (std::size_t i = 0; i < key.size(); ++i) h ^= key[i];
    return h;
}

void meshCrypt(const std::vector<u8>& key, unsigned id, unsigned sender, u8* data, std::size_t n) {
    if (key.empty()) return;
    Aes aes;
    if (!aes.setKey(&key[0], static_cast<int>(key.size()))) return;
    u8 iv[16] = {0};
    for (int i = 0; i < 4; ++i) {
        iv[i] = static_cast<u8>(id >> (8 * i));  // packet id as u64 LE (high half 0)
        iv[8 + i] = static_cast<u8>(sender >> (8 * i));
    }
    aesCtr(aes, iv, 4, data, n);
}

bool MeshState::addKey(const std::string& b64) {
    std::vector<u8> raw, key;
    if (!base64Decode(b64, raw) || !meshExpandKey(raw, key)) return false;
    for (std::size_t i = 0; i < keys_.size(); ++i)
        if (keys_[i].key == key) return true;
    if (keys_.size() >= 8) return false;
    Key k;
    k.key = key;
    keys_.push_back(k);
    return true;
}

void MeshState::setHome(double lat, double lon) {
    if (!(std::fabs(lat) <= 90) || !(std::fabs(lon) <= 180)) return;
    haveHome_ = true;
    homeLat_ = lat;
    homeLon_ = lon;
}

// --------------------------------------------------------------- text ---
namespace {

std::string fmt(const char* f, ...) {
    char b[256];
    va_list ap;
    va_start(ap, f);
    std::vsnprintf(b, sizeof b, f, ap);
    va_end(ap);
    return b;
}

std::string clean(const u8* p, std::size_t n, std::size_t maxBytes) {
    if (n > maxBytes) n = maxBytes;
    return safeText(std::string(reinterpret_cast<const char*>(p), n));
}

float asFloat(unsigned v) {
    float f;
    std::memcpy(&f, &v, 4);
    return f;
}

std::string join(const std::vector<std::string>& v, const char* sep) {
    std::string o;
    for (std::size_t i = 0; i < v.size(); ++i) {
        if (i) o += sep;
        o += v[i];
    }
    return o;
}

std::string utc(unsigned t) {
    const long days = static_cast<long>(t / 86400);
    const unsigned s = t % 86400;
    // days since 1970-01-01 to a civil date (Howard Hinnant's algorithm)
    long z = days + 719468;
    const long era = z / 146097;
    const long doe = z - era * 146097;
    const long yoe = (doe - doe / 1460 + doe / 36524 - doe / 146096) / 365;
    long y = yoe + era * 400;
    const long doy = doe - (365 * yoe + yoe / 4 - yoe / 100);
    const long mp = (5 * doy + 2) / 153;
    const long d = doy - (153 * mp + 2) / 5 + 1;
    const long m = mp < 10 ? mp + 3 : mp - 9;
    if (m <= 2) ++y;
    return fmt("%04ld-%02ld-%02ld %02u:%02u:%02uZ", y, m, d, s / 3600, (s / 60) % 60, s % 60);
}

const char* portName(unsigned p) {
    switch (p) {
        case 0: return "UNKNOWN";
        case 1: return "TEXT_MESSAGE";
        case 2: return "REMOTE_HARDWARE";
        case 3: return "POSITION";
        case 4: return "NODEINFO";
        case 5: return "ROUTING";
        case 6: return "ADMIN";
        case 7: return "TEXT_MESSAGE_COMPRESSED";
        case 8: return "WAYPOINT";
        case 9: return "AUDIO";
        case 10: return "DETECTION_SENSOR";
        case 11: return "ALERT";
        case 12: return "KEY_VERIFICATION";
        case 13: return "REMOTE_SHELL";
        case 32: return "REPLY";
        case 33: return "IP_TUNNEL";
        case 34: return "PAXCOUNTER";
        case 64: return "SERIAL";
        case 65: return "STORE_FORWARD";
        case 66: return "RANGE_TEST";
        case 67: return "TELEMETRY";
        case 68: return "ZPS";
        case 69: return "SIMULATOR";
        case 70: return "TRACEROUTE";
        case 71: return "NEIGHBORINFO";
        case 72: return "ATAK_PLUGIN";
        case 73: return "MAP_REPORT";
        case 74: return "POWERSTRESS";
        case 76: return "RETICULUM_TUNNEL";
        case 77: return "CAYENNE";
        case 256: return "PRIVATE";
        case 257: return "ATAK_FORWARDER";
        default: return "";
    }
}

const char* routingError(unsigned e) {
    switch (e) {
        case 0: return "none";
        case 1: return "NO_ROUTE";
        case 2: return "GOT_NAK";
        case 3: return "TIMEOUT";
        case 4: return "NO_INTERFACE";
        case 5: return "MAX_RETRANSMIT";
        case 6: return "NO_CHANNEL";
        case 7: return "TOO_LARGE";
        case 8: return "NO_RESPONSE";
        case 9: return "DUTY_CYCLE_LIMIT";
        case 32: return "BAD_REQUEST";
        case 33: return "NOT_AUTHORIZED";
        case 34: return "PKI_FAILED";
        case 35: return "PKI_UNKNOWN_PUBKEY";
        case 36: return "ADMIN_BAD_SESSION_KEY";
        case 37: return "ADMIN_PUBLIC_KEY_UNAUTHORIZED";
        case 38: return "RATE_LIMIT_EXCEEDED";
        case 39: return "PKI_SEND_FAIL_PUBLIC_KEY";
        default: return "";
    }
}

const char* roleName(unsigned r) {
    static const char* k[] = {"CLIENT", "CLIENT_MUTE", "ROUTER", "ROUTER_CLIENT", "REPEATER", "TRACKER", "SENSOR",
                              "TAK", "CLIENT_HIDDEN", "LOST_AND_FOUND", "TAK_TRACKER", "ROUTER_LATE", "CLIENT_BASE"};
    return r < sizeof(k) / sizeof(k[0]) ? k[r] : "";
}

const char* hwName(unsigned h) {
    switch (h) {
        case 0: return "unset";
        case 1: return "T-LoRa V2";
        case 4: return "T-Beam";
        case 5: return "Heltec V2.0";
        case 7: return "T-Echo";
        case 9: return "RAK4631";
        case 10: return "Heltec V2.1";
        case 12: return "T-Beam S3 Core";
        case 31: return "Station G2";
        case 37: return "Portduino";
        case 43: return "Heltec V3";
        case 44: return "Heltec WSL V3";
        case 48: return "Heltec Wireless Tracker";
        case 50: return "T-Deck";
        case 51: return "T-Watch S3";
        case 69: return "Heltec Mesh Node T114";
        case 71: return "SenseCAP T1000-E";
        case 255: return "private hardware";
        default: return "";
    }
}

std::string nodeId(unsigned id) {
    if (id == 0xFFFFFFFFu) return "^all";
    return fmt("!%08x", id);
}

// Repeated fixed32 (packed or not) / repeated int32.
void addFixed32s(PbReader& r, unsigned wire, std::vector<unsigned>& out) {
    if (wire == 5) {
        if (out.size() < 16) out.push_back(r.fixed32());
        else r.fixed32();
    } else if (wire == 2) {
        const u8* d;
        std::size_t n;
        if (!r.bytes(d, n)) return;
        for (std::size_t i = 0; i + 4 <= n && out.size() < 16; i += 4)
            out.push_back(d[i] | static_cast<unsigned>(d[i + 1]) << 8 | static_cast<unsigned>(d[i + 2]) << 16 |
                          static_cast<unsigned>(d[i + 3]) << 24);
    } else
        r.skip(wire);
}
void addInt32s(PbReader& r, unsigned wire, std::vector<int>& out) {
    if (wire == 0) {
        const int v = static_cast<int>(static_cast<unsigned>(r.varint()));
        if (out.size() < 16) out.push_back(v);
    } else if (wire == 2) {
        const u8* d;
        std::size_t n;
        if (!r.bytes(d, n)) return;
        PbReader s(d, n);
        while (!s.atEnd() && s.ok() && out.size() < 16) {
            const int v = static_cast<int>(static_cast<unsigned>(s.varint()));
            if (s.ok()) out.push_back(v);
        }
    } else
        r.skip(wire);
}

}  // namespace

std::string MeshState::nodeName(unsigned id) const {
    std::string s = nodeId(id);
    std::map<unsigned, MeshNode>::const_iterator it = nodes_.find(id);
    if (it != nodes_.end()) {
        if (!it->second.shortName.empty())
            s += " (" + it->second.shortName + ")";
        else if (!it->second.longName.empty())
            s += " (" + it->second.longName + ")";
    }
    return s;
}

std::string MeshState::where(double lat, double lon) const {
    std::string s = fmt("%.5f\xC2\xB0%c %.5f\xC2\xB0%c", std::fabs(lat), lat >= 0 ? 'N' : 'S', std::fabs(lon),
                        lon >= 0 ? 'E' : 'W');
    if (haveHome_) {
        double km, deg;
        aprsDistance(homeLat_, homeLon_, lat, lon, km, deg);
        s += km < 10 ? fmt(" \xC2\xB7 %.1f km, bearing %.0f\xC2\xB0", km, deg)
                     : fmt(" \xC2\xB7 %.0f km, bearing %.0f\xC2\xB0", km, deg);
    }
    return s;
}

bool meshDataPlausible(const u8* p, std::size_t n) {
    if (n < 2 || p[0] != 0x08) return false;
    PbReader r(p, n);
    unsigned f, w;
    bool havePort = false;
    while (r.next(f, w)) {
        bool good;
        switch (f) {
            case 1: {
                good = w == 0;
                const unsigned long long v = good ? r.varint() : 0;
                if (good && (v == 0 || v > 511)) return false;
                havePort = true;
                break;
            }
            case 3:
            case 9: good = w == 0 && (r.varint(), true); break;
            case 2:
            case 10: good = w == 2 && r.skip(2); break;
            case 4:
            case 5:
            case 6:
            case 7:
            case 8: good = w == 5 && (r.fixed32(), true); break;
            default: return false;
        }
        if (!good || !r.ok()) return false;
    }
    return r.ok() && havePort;
}

std::string MeshState::describe(const u8* p, std::size_t n) {
    if (n < 16) return fmt("short packet (%u bytes)", static_cast<unsigned>(n));
    if (n > 256) n = 256;
    const unsigned dest = p[0] | p[1] << 8 | p[2] << 16 | static_cast<unsigned>(p[3]) << 24;
    const unsigned from = p[4] | p[5] << 8 | p[6] << 16 | static_cast<unsigned>(p[7]) << 24;
    const unsigned id = p[8] | p[9] << 8 | p[10] << 16 | static_cast<unsigned>(p[11]) << 24;
    const unsigned flags = p[12], hash = p[13];
    const unsigned hopLimit = flags & 7, hopStart = (flags >> 5) & 7;
    std::string head = nodeName(from) + " \xE2\x86\x92 " + nodeName(dest) + ": ";
    std::vector<std::string> tail;
    if (hopStart) tail.push_back(fmt("hops %u/%u", hopStart >= hopLimit ? hopStart - hopLimit : 0, hopStart));
    if (flags & 8) tail.push_back("want ack");
    if (flags & 16) tail.push_back("via MQTT");
    tail.push_back(fmt("id %08x", id));

    const std::size_t len = n - 16;
    std::vector<u8> buf(p + 16, p + n);
    std::string body;
    bool done = false;
    static const char* names[] = {"LongFast", "LongSlow", "LongModerate", "LongTurbo", "MediumSlow",
                                  "MediumFast", "ShortSlow", "ShortFast", "ShortTurbo", "VeryLongSlow"};
    // keys whose channel hash matches a preset channel name first, then all
    for (int pass = 0; pass < 2 && !done; ++pass) {
        for (std::size_t k = 0; k < keys_.size() && !done; ++k) {
            bool match = false;
            for (std::size_t q = 0; q < sizeof(names) / sizeof(names[0]); ++q)
                if (meshChannelHash(names[q], keys_[k].key) == hash) match = true;
            if ((pass == 0) != match) continue;
            std::vector<u8> d(buf);
            if (!d.empty()) meshCrypt(keys_[k].key, id, from, &d[0], d.size());
            if (!d.empty() && meshDataPlausible(&d[0], d.size())) {
                body = describeData(from, &d[0], d.size());
                done = true;
            }
        }
    }
    if (!done) {
        if (hash == 0 && dest != 0xFFFFFFFFu)
            body = fmt("encrypted direct message (PKI, %u bytes)", static_cast<unsigned>(len));
        else
            body = fmt("encrypted (channel hash 0x%02x, no key, %u bytes)", hash, static_cast<unsigned>(len));
    }
    return head + body + " \xC2\xB7 " + join(tail, " \xC2\xB7 ");
}

std::string MeshState::describeData(unsigned from, const u8* p, std::size_t n) {
    PbReader r(p, n);
    unsigned f, w, port = 0, requestId = 0, replyId = 0, emoji = 0;
    const u8* pl = p;
    std::size_t pn = 0;
    bool wantResponse = false;
    while (r.next(f, w)) {
        if (f == 1 && w == 0)
            port = static_cast<unsigned>(r.varint());
        else if (f == 2 && w == 2)
            r.bytes(pl, pn);
        else if (f == 3 && w == 0)
            wantResponse = r.varint() != 0;
        else if (f == 6 && w == 5)
            requestId = r.fixed32();
        else if (f == 7 && w == 5)
            replyId = r.fixed32();
        else if (f == 8 && w == 5)
            emoji = r.fixed32();
        else
            r.skip(w);
    }
    std::vector<std::string> parts;
    PbReader q(pl, pn);
    switch (port) {
        case 1:
        case 32: {
            std::string t = clean(pl, pn, 480);
            parts.push_back((port == 32 ? "reply: " : (emoji ? "reaction: " : "text: ")) + t);
            break;
        }
        case 3:
        case 8:
        case 73: {
            bool haveLat = false, haveLon = false;
            int lat = 0, lon = 0, alt = 0;
            bool haveAlt = false;
            unsigned when = 0, sats = 0, speed = 0, track = 0, expire = 0, online = 0;
            bool haveSpeed = false;
            std::string name, desc, shortName, fw;
            unsigned role = 0, hw = 0;
            const unsigned fLat = port == 3 ? 1 : port == 8 ? 2 : 9, fLon = fLat + 1;
            while (q.next(f, w)) {
                if (f == fLat && w == 5) {
                    lat = static_cast<int>(q.fixed32());
                    haveLat = true;
                } else if (f == fLon && w == 5) {
                    lon = static_cast<int>(q.fixed32());
                    haveLon = true;
                } else if (port == 3 && f == 3 && w == 0) {
                    alt = static_cast<int>(static_cast<unsigned>(q.varint()));
                    haveAlt = true;
                } else if (port == 3 && f == 4 && w == 5)
                    when = q.fixed32();
                else if (port == 3 && f == 15 && w == 0) {
                    speed = static_cast<unsigned>(q.varint());
                    haveSpeed = true;
                } else if (port == 3 && f == 16 && w == 0)
                    track = static_cast<unsigned>(q.varint());
                else if (port == 3 && f == 19 && w == 0)
                    sats = static_cast<unsigned>(q.varint());
                else if (port == 8 && f == 4 && w == 0)
                    expire = static_cast<unsigned>(q.varint());
                else if (port == 73 && f == 11 && w == 0) {
                    alt = static_cast<int>(static_cast<unsigned>(q.varint()));
                    haveAlt = true;
                } else if (port == 73 && f == 13 && w == 0)
                    online = static_cast<unsigned>(q.varint());
                else if (port == 73 && f == 3 && w == 0)
                    role = static_cast<unsigned>(q.varint());
                else if (port == 73 && f == 4 && w == 0)
                    hw = static_cast<unsigned>(q.varint());
                else if (w == 2 && ((port == 8 && (f == 6 || f == 7)) || (port == 73 && (f == 1 || f == 2 || f == 5)))) {
                    const u8* d;
                    std::size_t dn;
                    if (!q.bytes(d, dn)) break;
                    const std::string s = clean(d, dn, 100);
                    if ((port == 8 && f == 6) || (port == 73 && f == 1))
                        name = s;
                    else if (port == 73 && f == 2)
                        shortName = s;
                    else if (port == 73 && f == 5)
                        fw = s;
                    else
                        desc = s;
                } else
                    q.skip(w);
            }
            if (port == 3)
                parts.push_back("position");
            else if (port == 8)
                parts.push_back("waypoint \"" + name + "\"" + (desc.empty() ? "" : " (" + desc + ")"));
            else {
                parts.push_back("map report: " + name + (shortName.empty() ? "" : " (" + shortName + ")"));
                if (hwName(hw)[0]) parts.push_back(hwName(hw));
                if (roleName(role)[0] && role) parts.push_back(roleName(role));
                if (!fw.empty()) parts.push_back("fw " + fw);
                if (online) parts.push_back(fmt("%u nodes online", online));
            }
            if (haveLat && haveLon && (lat || lon) && std::abs(lat / 1e7) <= 90 && std::abs(lon / 1e7) <= 180)
                parts.push_back(where(lat * 1e-7, lon * 1e-7));
            else if (port == 3)
                parts.push_back("no fix");
            if (haveAlt) parts.push_back(fmt("%d m", alt));
            if (sats) parts.push_back(fmt("%u sats", sats));
            if (haveSpeed) parts.push_back(fmt("%.0f km/h", speed * 3.6) + (track ? fmt(", %.0f\xC2\xB0", track * 1e-5) : ""));
            if (when) parts.push_back(utc(when));
            if (expire) parts.push_back("expires " + utc(expire));
            break;
        }
        case 4: {
            std::string id, ln, sn;
            unsigned hw = 0, role = 0;
            bool licensed = false;
            while (q.next(f, w)) {
                if (w == 2 && f >= 1 && f <= 3) {
                    const u8* d;
                    std::size_t dn;
                    if (!q.bytes(d, dn)) break;
                    (f == 1 ? id : f == 2 ? ln : sn) = clean(d, dn, f == 3 ? 16 : 64);
                } else if (f == 5 && w == 0)
                    hw = static_cast<unsigned>(q.varint());
                else if (f == 6 && w == 0)
                    licensed = q.varint() != 0;
                else if (f == 7 && w == 0)
                    role = static_cast<unsigned>(q.varint());
                else
                    q.skip(w);
            }
            if (q.ok() && (!ln.empty() || !sn.empty())) {
                if (nodes_.size() >= 2000 && nodes_.find(from) == nodes_.end()) nodes_.erase(nodes_.begin());
                nodes_[from].longName = ln;
                nodes_[from].shortName = sn;
            }
            parts.push_back("node info: " + (id.empty() ? std::string() : id + " ") + "\"" + ln + "\" (" + sn + ")");
            parts.push_back(hwName(hw)[0] ? std::string(hwName(hw)) : fmt("hw %u", hw));
            if (role) parts.push_back(roleName(role)[0] ? std::string(roleName(role)) : fmt("role %u", role));
            if (licensed) parts.push_back("licensed");
            break;
        }
        case 5: {
            unsigned err = 0;
            bool haveErr = false, route = false;
            while (q.next(f, w)) {
                if (f == 3 && w == 0) {
                    err = static_cast<unsigned>(q.varint());
                    haveErr = true;
                } else {
                    if (f == 1 || f == 2) route = true;
                    q.skip(w);
                }
            }
            if (haveErr && err == 0)
                parts.push_back("routing: ack");
            else if (haveErr)
                parts.push_back(std::string("routing: error ") + (routingError(err)[0] ? routingError(err) : fmt("%u", err).c_str()));
            else if (!haveErr && !route)
                parts.push_back("routing: ack");
            else
                parts.push_back("routing: route discovery");
            break;
        }
        case 67: {
            unsigned when = 0;
            while (q.next(f, w)) {
                if (f == 1 && w == 5) {
                    when = q.fixed32();
                    continue;
                }
                if (w != 2 || f < 2) {
                    q.skip(w);
                    continue;
                }
                const u8* d;
                std::size_t dn;
                if (!q.bytes(d, dn)) break;
                PbReader m(d, dn);
                unsigned g, x;
                if (f == 2) {
                    parts.push_back("telemetry (device)");
                    while (m.next(g, x)) {
                        if (g == 1 && x == 0) {
                            const unsigned b = static_cast<unsigned>(m.varint());
                            parts.push_back(b > 100 ? std::string("powered") : fmt("battery %u%%", b));
                        } else if (g >= 2 && g <= 4 && x == 5) {
                            const float v = asFloat(m.fixed32());
                            if (!std::isfinite(v)) continue;
                            parts.push_back(g == 2 ? fmt("%.2f V", v) : g == 3 ? fmt("ch util %.1f%%", v) : fmt("air tx %.1f%%", v));
                        } else if (g == 5 && x == 0) {
                            const unsigned long long u = m.varint();
                            parts.push_back(fmt("up %lluh%02llum", u / 3600, (u / 60) % 60));
                        } else
                            m.skip(x);
                    }
                } else if (f == 3) {
                    parts.push_back("telemetry (environment)");
                    while (m.next(g, x)) {
                        if (g >= 1 && g <= 3 && x == 5) {
                            const float v = asFloat(m.fixed32());
                            if (!std::isfinite(v)) continue;
                            parts.push_back(g == 1 ? fmt("%.1f \xC2\xB0" "C", v) : g == 2 ? fmt("%.0f%% RH", v) : fmt("%.1f hPa", v));
                        } else
                            m.skip(x);
                    }
                } else {
                    static const char* kinds[] = {"", "", "", "", "air quality", "power", "local stats", "health", "host"};
                    parts.push_back(std::string("telemetry (") + (f < 9 ? kinds[f] : "other") + ")");
                }
            }
            if (parts.empty()) parts.push_back("telemetry");
            if (when) parts.push_back(utc(when));
            break;
        }
        case 70: {
            std::vector<unsigned> to, back;
            std::vector<int> snrTo, snrBack;
            while (q.next(f, w)) {
                if (f == 1)
                    addFixed32s(q, w, to);
                else if (f == 3)
                    addFixed32s(q, w, back);
                else if (f == 2)
                    addInt32s(q, w, snrTo);
                else if (f == 4)
                    addInt32s(q, w, snrBack);
                else
                    q.skip(w);
            }
            std::vector<std::string> a, b;
            for (std::size_t i = 0; i < to.size(); ++i)
                a.push_back(nodeName(to[i]) + (i < snrTo.size() && snrTo[i] != -128 ? fmt(" %.1f dB", snrTo[i] / 4.0) : ""));
            for (std::size_t i = 0; i < back.size(); ++i)
                b.push_back(nodeName(back[i]) + (i < snrBack.size() && snrBack[i] != -128 ? fmt(" %.1f dB", snrBack[i] / 4.0) : ""));
            parts.push_back("traceroute: " + (a.empty() ? std::string("direct") : join(a, " \xE2\x86\x92 ")) +
                            (b.empty() ? "" : " \xC2\xB7 back: " + join(b, " \xE2\x86\x92 ")));
            break;
        }
        case 71: {
            unsigned node = 0, count = 0;
            std::vector<std::string> nb;
            while (q.next(f, w)) {
                if (f == 1 && w == 0)
                    node = static_cast<unsigned>(q.varint());
                else if (f == 4 && w == 2) {
                    const u8* d;
                    std::size_t dn;
                    if (!q.bytes(d, dn)) break;
                    ++count;
                    PbReader m(d, dn);
                    unsigned g, x, nid = 0;
                    float snr = 0;
                    while (m.next(g, x)) {
                        if (g == 1 && x == 0)
                            nid = static_cast<unsigned>(m.varint());
                        else if (g == 2 && x == 5)
                            snr = asFloat(m.fixed32());
                        else
                            m.skip(x);
                    }
                    if (nb.size() < 8) nb.push_back(nodeName(nid) + (std::isfinite(snr) ? fmt(" %.1f dB", snr) : ""));
                } else
                    q.skip(w);
            }
            parts.push_back(fmt("neighbours of %s: %u", nodeId(node ? node : from).c_str(), count) +
                            (nb.empty() ? "" : " (" + join(nb, ", ") + (count > nb.size() ? ", ..." : "") + ")"));
            break;
        }
        default: {
            const char* nm = portName(port);
            parts.push_back(nm[0] ? fmt("%s (port %u), %u bytes", nm, port, static_cast<unsigned>(pn))
                                  : fmt("port %u, %u bytes", port, static_cast<unsigned>(pn)));
        }
    }
    if (wantResponse) parts.push_back("wants response");
    if (requestId) parts.push_back(fmt("request %08x", requestId));
    if (replyId) parts.push_back(fmt("reply to %08x", replyId));
    return join(parts, " \xC2\xB7 ");
}

}  // namespace lora
}  // namespace dec
