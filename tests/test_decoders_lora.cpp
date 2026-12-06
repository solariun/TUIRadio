// ============================================================================
//  tuiradio-decoders - reusable C++11 decoders for radio text and picture
//  modes (part of TUIRadio, https://github.com/solariun/TUIRadio).
//  SPDX-License-Identifier: GPL-3.0-or-later
// ----------------------------------------------------------------------------
//  File:   tests/test_decoders_lora.cpp
//  Layer:  Tests (Library libtuiradio-decoders)
//
//  What this file does
//  -------------------
//  Self-checking test of the LoRa / Meshtastic receiver (Lora.h) against the
//  transmitter in LoraEncoders.h.  Prints PASS/FAIL per check, returns
//  nonzero on failure:
//    - AES-128 / AES-256 known answers (FIPS-197 C.1, C.3), AES-CTR (NIST
//      SP 800-38A F.5.1), base64, the whitening sequence, Hamming codes,
//      header checksum, interleaver, Gray mapping round trips; the default
//      Meshtastic key and the LongFast channel hash (8);
//    - IQ round trips: SF 7, 9, 12; 125/250/500 kHz; CR 4/5..4/8; LDRO on
//      and off; 2.4 MS/s and 1 MS/s (and 250 kS/s, 10 MS/s); the channel
//      300 kHz off centre, a carrier error of a few kHz, a fractional start
//      time, the matching crystal error; in noise;
//    - decode rate against SNR (in the LoRa bandwidth) for SF7 and SF12;
//    - SF search finds SF9 and SF12; a wrong sync word is rejected unless
//      "any"; a bad CRC is not shown as good;
//    - Meshtastic: text, position, node info, telemetry with the default
//      key; an unknown key reported as encrypted; Auto decodes MediumFast;
//      a 32-byte key; node names on later lines;
//    - LoRa APRS shows its TNC2 line;
//    - noise only: nothing; NaN / Inf / garbage: no harm;
//    - CPU at 2.4 MS/s, % of a core.
//
//  How it fits in
//  --------------
//  Built by the Makefile's bin/test_% rule:  make bin/test_decoders_lora
//
//  Contributing
//  ------------
//  Keep it deterministic (own noise generator, fixed seeds).
// ============================================================================
#include "decoders/Lora.h"
#include "decoders/LoraEncoders.h"
#include "decoders/LoraInternal.h"

#include <cmath>
#include <complex>
#include <cstdio>
#include <cstring>
#include <ctime>
#include <limits>
#include <string>
#include <vector>

using namespace dec;

namespace {

typedef std::complex<float> cf;
typedef std::vector<unsigned char> Bytes;

int g_failures = 0, g_checks = 0;

void check(bool ok, const std::string& name, const std::string& detail = "") {
    ++g_checks;
    if (!ok) ++g_failures;
    std::printf("%s  %s%s%s\n", ok ? "PASS" : "FAIL", name.c_str(), detail.empty() ? "" : "  -- ", detail.c_str());
}

std::string strf(const char* f, double a) {
    char b[256];
    std::snprintf(b, sizeof b, f, a);
    return b;
}

std::string hex(const unsigned char* p, std::size_t n) {
    std::string s;
    for (std::size_t i = 0; i < n; ++i) {
        char b[3];
        std::snprintf(b, sizeof b, "%02x", p[i]);
        s += b;
    }
    return s;
}

Bytes unhex(const char* h) {
    Bytes v;
    for (std::size_t i = 0; h[i] && h[i + 1]; i += 2) {
        unsigned x;
        std::sscanf(h + i, "%2x", &x);
        v.push_back(static_cast<unsigned char>(x));
    }
    return v;
}

// Deterministic Gaussian noise (xorshift + Box-Muller).
class Noise {
public:
    explicit Noise(unsigned long long seed) : s_(seed ? seed : 1), have_(false), spare_(0) {}
    double uniform() {
        s_ ^= s_ << 13;
        s_ ^= s_ >> 7;
        s_ ^= s_ << 17;
        return ((s_ >> 11) + 0.5) / 9007199254740992.0;
    }
    double gauss() {
        if (have_) {
            have_ = false;
            return spare_;
        }
        const double u = uniform(), v = uniform();
        const double r = std::sqrt(-2 * std::log(u));
        spare_ = r * std::sin(2 * 3.14159265358979 * v);
        have_ = true;
        return r * std::cos(2 * 3.14159265358979 * v);
    }

private:
    unsigned long long s_;
    bool have_;
    double spare_;
};

// Noise for an in-band SNR (dB) with a signal of amplitude 1.
void addNoise(std::vector<cf>& iq, double rate, double bw, double snrDb, unsigned long long seed) {
    Noise nz(seed);
    const double var = rate / (bw * std::pow(10.0, snrDb / 10));
    const double s = std::sqrt(var / 2);
    for (std::size_t i = 0; i < iq.size(); ++i)
        iq[i] += cf(static_cast<float>(s * nz.gauss()), static_cast<float>(s * nz.gauss()));
}

void feed(LoraDecoder& d, const std::vector<cf>& iq, double rate, double center, double dial) {
    const std::size_t blk = 65536;
    for (std::size_t at = 0; at < iq.size(); at += blk)
        d.processIq(&iq[at], std::min(blk, iq.size() - at), rate, center, dial);
}

struct Rx {
    std::string text;
    std::vector<LoraPacket> packets;
};

Rx receive(LoraDecoder& d, const std::vector<cf>& iq, double rate, double center, double dial) {
    feed(d, iq, rate, center, dial);
    Rx r;
    d.takeText(r.text);
    d.takePackets(r.packets);
    return r;
}

const double kCenter = 868.0e6;

// One packet in a buffer: `lead` seconds of silence first, then `tail`.
std::vector<cf> burst(const LoraTx& tx, const Bytes& payload, double rate, double offsetHz, double cfoHz,
                      double lead, double tail, double snrDb, unsigned long long seed, double fracSamples = 0.37) {
    std::vector<cf> iq;
    const double dial = kCenter + offsetHz;
    const double ppm = cfoHz / dial * 1e6;  // one crystal: carrier and clock
    loraAddIq(iq, rate, lead + fracSamples / rate, offsetHz + cfoHz, 1.0, ppm, tx, payload);
    iq.resize(iq.size() + static_cast<std::size_t>(tail * rate));
    if (snrDb < 99) addNoise(iq, rate, tx.bandwidth, snrDb, seed);
    return iq;
}

bool hasPayload(const Rx& r, const Bytes& p) {
    for (std::size_t i = 0; i < r.packets.size(); ++i)
        if (r.packets[i].crcOk && r.packets[i].payload == p) return true;
    return false;
}

Bytes textBytes(const std::string& s) { return Bytes(s.begin(), s.end()); }

}  // namespace

int main() {
    // ---------------------------------------------------------- AES ----
    {
        lora::Aes a;
        const Bytes k = unhex("000102030405060708090a0b0c0d0e0f"), pt = unhex("00112233445566778899aabbccddeeff");
        unsigned char ct[16];
        a.setKey(&k[0], 16);
        a.encrypt(&pt[0], ct);
        check(hex(ct, 16) == "69c4e0d86a7b0430d8cdb78070b4c55a", "AES-128 FIPS-197 C.1", hex(ct, 16));
        const Bytes k2 = unhex("000102030405060708090a0b0c0d0e0f101112131415161718191a1b1c1d1e1f");
        a.setKey(&k2[0], 32);
        a.encrypt(&pt[0], ct);
        check(hex(ct, 16) == "8ea2b7ca516745bfeafc49904b496089", "AES-256 FIPS-197 C.3", hex(ct, 16));
        const Bytes k3 = unhex("2b7e151628aed2a6abf7158809cf4f3c"), iv = unhex("f0f1f2f3f4f5f6f7f8f9fafbfcfdfeff");
        Bytes d = unhex("6bc1bee22e409f96e93d7e117393172aae2d8a571e03ac9c9eb76fac45af8e5130c81c46a35ce411");
        a.setKey(&k3[0], 16);
        lora::aesCtr(a, &iv[0], 4, &d[0], d.size());
        check(hex(&d[0], d.size()) == "874d6191b620e3261bef6864990db6ce9806f66b7970fdff8617187bb9fffdff5ae4df3edbd5d35e",
              "AES-128-CTR SP 800-38A F.5.1 (partial last block)", hex(&d[0], d.size()));
        Bytes b;
        check(lora::base64Decode("1PG7OiApB1nwvP+rz05pAQ==", b) && b == Bytes(lora::kMeshDefaultKey, lora::kMeshDefaultKey + 16),
              "base64: the Meshtastic default key");
        check(lora::base64Encode(b) == "1PG7OiApB1nwvP+rz05pAQ==", "base64 encode");
        check(!lora::base64Decode("AQ=*", b), "base64: garbage rejected");
        Bytes key;
        lora::base64Decode("AQ==", b);
        lora::meshExpandKey(b, key);
        check(key == Bytes(lora::kMeshDefaultKey, lora::kMeshDefaultKey + 16), "PSK AQ== expands to the default key");
        check(meshHash("LongFast", "AQ==") == 8, "LongFast channel hash = 8", strf("%.0f", meshHash("LongFast", "AQ==")));
        lora::base64Decode("Ag==", b);
        lora::meshExpandKey(b, key);
        check(key.size() == 16 && key[15] == 0x02, "PSK index 2: default key, last byte + 1");
    }
    // -------------------------------------------------------- coding ----
    {
        const unsigned char w16[] = {0xFF, 0xFE, 0xFC, 0xF8, 0xF0, 0xE1, 0xC2, 0x85,
                                     0x0B, 0x17, 0x2F, 0x5E, 0xBC, 0x78, 0xF1, 0xE3};
        bool ok = true;
        for (int i = 0; i < 16; ++i) ok = ok && lora::whitening(i) == w16[i];
        check(ok, "whitening sequence");
        ok = true;
        for (int cr = 1; cr <= 4; ++cr)
            for (unsigned n = 0; n < 16; ++n) {
                bool bad = false;
                ok = ok && lora::hammingDecode(lora::hammingEncode(n, cr), cr, bad) == n && !bad;
            }
        check(ok, "Hamming round trip, CR 4/5..4/8");
        ok = true;
        for (int cr = 3; cr <= 4; ++cr)
            for (unsigned n = 0; n < 16; ++n)
                for (int b = 0; b < 4 + cr; ++b) {
                    bool bad = false;
                    ok = ok && lora::hammingDecode(lora::hammingEncode(n, cr) ^ (1u << b), cr, bad) == n;
                }
        check(ok, "Hamming (7,4)/(8,4) correct any single bit");
        ok = true;
        for (unsigned n = 0; n < 16; ++n) {
            bool bad = false;
            lora::hammingDecode(lora::hammingEncode(n, 2) ^ 1u, 2, bad);
            ok = ok && bad;
        }
        check(ok, "Hamming (6,4) detects a single bit");
        int good = 0, total = 0;
        for (int len = 0; len < 256; len += 17)
            for (int cr = 1; cr <= 4; ++cr)
                for (int c = 0; c < 2; ++c) {
                    lora::u8 h[5];
                    lora::headerNibbles(len, cr, c != 0, h);
                    int l2, cr2;
                    bool c2;
                    ++total;
                    if (lora::parseHeader(h, l2, cr2, c2) && l2 == len && cr2 == cr && c2 == (c != 0)) ++good;
                    h[1] ^= 4;
                    if (lora::parseHeader(h, l2, cr2, c2)) --good;
                }
        check(good == total, "header nibbles and checksum");
        ok = true;
        for (int sf = 7; sf <= 12; ++sf)
            for (int red = 0; red < 2; ++red)
                for (unsigned v = 0; v < (1u << (red ? sf - 2 : sf)); v += 7)
                    ok = ok && lora::chirpToValue(lora::valueToChirp(v, sf, red != 0), sf, red != 0) == v;
        check(ok, "Gray mapping round trip (full and reduced rate)");
        ok = true;
        for (int sf = 7; sf <= 12; ++sf)
            for (unsigned v = 0; v < (1u << (sf - 2)); v += 5) {
                const unsigned c = lora::valueToChirp(v, sf, true);
                const unsigned n = 1u << sf;
                ok = ok && lora::chirpToValue((c + 1) % n, sf, true) == v && lora::chirpToValue((c + n - 1) % n, sf, true) == v;
            }
        check(ok, "reduced rate tolerates a ±1 bin error");
        ok = true;
        unsigned cw[12], vals[8], back[12];
        for (int sfa = 5; sfa <= 12; ++sfa)
            for (int len = 5; len <= 8; ++len) {
                for (int k = 0; k < sfa; ++k) cw[k] = (k * 37u + len) & ((1u << len) - 1);
                lora::interleave(cw, sfa, len, vals);
                lora::deinterleave(vals, sfa, len, back);
                for (int k = 0; k < sfa; ++k) ok = ok && back[k] == cw[k];
            }
        check(ok, "interleaver round trip");
        check(lora::ldroFor(11, 125e3) && lora::ldroFor(12, 125e3) && lora::ldroFor(12, 250e3) && !lora::ldroFor(11, 250e3) &&
                  !lora::ldroFor(10, 125e3),
              "LDRO rule: SF11/12 at 125 kHz, SF12 at 250 kHz");
    }

    // ---------------------------------------------------- round trips ----
    struct Case {
        int sf;
        double bw;
        int cr;
        double rate;
        double cfo;
        int ldro;
    };
    const Case cases[] = {{7, 125e3, 5, 2.4e6, 2500, -1},  {7, 250e3, 8, 1.0e6, -3100, -1}, {9, 125e3, 6, 2.4e6, 1800, -1},
                          {9, 500e3, 7, 2.4e6, -4200, -1}, {12, 125e3, 5, 1.0e6, 1200, -1}, {12, 250e3, 8, 2.4e6, -2700, -1},
                          {8, 125e3, 7, 1.0e6, 900, -1},    {11, 125e3, 6, 2.4e6, -1500, -1}, {10, 500e3, 5, 10e6, 3000, -1},
                          {7, 125e3, 5, 250e3, -1000, -1}, {9, 125e3, 6, 20e6, 2000, -1}};
    for (std::size_t c = 0; c < sizeof(cases) / sizeof(cases[0]); ++c) {
        const Case& k = cases[c];
        LoraTx tx;
        tx.sf = k.sf;
        tx.bandwidth = k.bw;
        tx.codingRate = k.cr;
        tx.ldro = k.ldro;
        const double off = k.rate >= 1e6 ? 300e3 : 50e3;
        Bytes pl = textBytes("Hello LoRa #");
        pl.push_back(static_cast<unsigned char>('0' + c));
        for (int i = 0; i < 9; ++i) pl.push_back(static_cast<unsigned char>(i * 29 + c));
        LoraDecoder d;
        d.setParams(k.sf, k.bw, k.cr, 0x12);
        const double snr = k.sf >= 10 ? -10 : 0;
        const std::vector<cf> iq = burst(tx, pl, k.rate, off, k.cfo, 0.05, 0.05, snr, 100 + c);
        const Rx r = receive(d, iq, k.rate, kCenter, kCenter + off);
        char name[200];
        std::snprintf(name, sizeof name, "round trip SF%d/%gk CR4/%d %s @%g MS/s, %+g kHz, %+.1f kHz carrier, SNR %g dB",
                      k.sf, k.bw / 1000, k.cr, (k.ldro == 1 || (k.ldro < 0 && lora::ldroFor(k.sf, k.bw))) ? "LDRO" : "",
                      k.rate / 1e6, off / 1000, k.cfo / 1000, snr);
        bool ok = r.packets.size() == 1 && hasPayload(r, pl);
        std::string det = r.text;
        if (!det.empty() && det[det.size() - 1] == '\n') det.erase(det.size() - 1);
        if (ok) {
            ok = std::fabs(r.packets[0].offsetHz - k.cfo) < k.bw / (1 << k.sf) && r.packets[0].codingRate == k.cr;
            det += strf(" (offset err %.0f Hz)", r.packets[0].offsetHz - k.cfo);
        }
        check(ok, name, det);
    }

    // ------------------------------------------------- decode rate ----
    {
        const int sfs[] = {7, 12};
        const double snrs[2][3] = {{0, -5, -8}, {-10, -15, -18}};
        int at[2][3];
        for (int a = 0; a < 2; ++a)
            for (int s = 0; s < 3; ++s) {
                LoraTx tx;
                tx.sf = sfs[a];
                const int trials = 10;
                int ok = 0;
                for (int t = 0; t < trials; ++t) {
                    Bytes pl = textBytes("rate test ");
                    pl.push_back(static_cast<unsigned char>('A' + t));
                    LoraDecoder d;
                    d.setParams(sfs[a], 125e3, 5, 0x12);
                    const double rate = 500e3;
                    const std::vector<cf> iq =
                        burst(tx, pl, rate, 100e3, 1000 + 300 * t, 0.02 + 0.001 * t, 0.02, snrs[a][s], 1000 + 31 * t + 7 * s, 0.1 * t);
                    if (hasPayload(receive(d, iq, rate, kCenter, kCenter + 100e3), pl)) ++ok;
                }
                at[a][s] = ok;
                char name[160];
                std::snprintf(name, sizeof name, "decode rate SF%d/125k at %+.0f dB SNR: %d/%d", sfs[a], snrs[a][s], ok, trials);
                check(s == 2 || ok >= 8, name);
            }
        check(at[1][1] >= at[0][1], "SF12 decodes deeper in noise than SF7");
    }

    // ------------------------------------------------------ SF search ----
    {
        LoraDecoder d;  // defaults: SF search, 125 kHz, any sync word
        LoraTx a, b;
        a.sf = 9;
        b.sf = 12;
        b.syncWord = 0x34;
        const Bytes p1 = textBytes("sf nine"), p2 = textBytes("sf twelve, LoRaWAN sync");
        std::vector<cf> iq;
        const double rate = 1e6;
        loraAddIq(iq, rate, 0.03, 200e3 + 700, 1, 0.8, a, p1);
        loraAddIq(iq, rate, 0.4, 200e3 - 900, 1, -1.0, b, p2);
        iq.resize(iq.size() + 50000);
        addNoise(iq, rate, 125e3, -3, 77);
        const Rx r = receive(d, iq, rate, kCenter, kCenter + 200e3);
        bool f9 = false, f12 = false;
        for (std::size_t i = 0; i < r.packets.size(); ++i) {
            if (r.packets[i].crcOk && r.packets[i].sf == 9 && r.packets[i].payload == p1) f9 = true;
            if (r.packets[i].crcOk && r.packets[i].sf == 12 && r.packets[i].payload == p2 && r.packets[i].syncWord == 0x34) f12 = true;
        }
        check(f9 && f12 && r.packets.size() == 2, "SF search (7-12) finds SF9 and SF12 (sync 0x34)", r.text);
        const Status s = d.status();
        check(s.mode.find("SF7-12") != std::string::npos && s.info.find("2 packets") != std::string::npos, "status: " + s.mode + " / " + s.info);
    }

    // ---------------------------------------------- sync word, CRC ----
    {
        LoraTx tx;
        tx.sf = 8;
        tx.syncWord = 0x34;
        const Bytes pl = textBytes("LoRaWAN-ish");
        const std::vector<cf> iq = burst(tx, pl, 1e6, 0, 500, 0.02, 0.02, 5, 5);
        LoraDecoder d;
        d.setParams(8, 125e3, 5, 0x12);
        const Rx r = receive(d, iq, 1e6, kCenter, kCenter);
        check(r.packets.empty(), "sync word 0x34 rejected when listening for 0x12", r.text);
        LoraDecoder any;
        any.setParams(8, 125e3, 5, -1);
        const Rx r2 = receive(any, iq, 1e6, kCenter, kCenter);
        check(hasPayload(r2, pl) && r2.text.find("sync 0x34") != std::string::npos, "sync word any: accepted, shown", r2.text);

        // a payload whose CRC field is corrupted: encode with a wrong byte after CRC
        LoraTx t2;
        t2.sf = 7;
        Bytes good = textBytes("crc check me");
        std::vector<int> sy = loraChirps(t2, good);
        // flip one payload chirp far enough to beat the Hamming code (CR 4/5 only detects)
        std::vector<cf> iq2;
        // build by hand: modify the data symbol list through a different payload with the same length but the
        // original CRC is impossible with the public API, so corrupt the IQ of one data symbol instead
        loraAddIq(iq2, 1e6, 0.01, 0, 1, 0, t2, good);
        const double ts = 128 / 125e3;
        const std::size_t s0 = static_cast<std::size_t>((0.01 + ts * (8 + 4.25 + 10)) * 1e6);
        for (std::size_t i = s0; i < s0 + static_cast<std::size_t>(ts * 1e6) && i < iq2.size(); ++i)
            iq2[i] = std::polar(1.0f, static_cast<float>(i * 0.37));  // a tone instead of the chirp
        iq2.resize(iq2.size() + 20000);
        LoraDecoder d3;
        d3.setParams(7, 125e3, 5, 0x12);
        const Rx r3 = receive(d3, iq2, 1e6, kCenter, kCenter);
        bool goodShown = false;
        for (std::size_t i = 0; i < r3.packets.size(); ++i)
            if (r3.packets[i].crcOk) goodShown = true;
        check(!goodShown && r3.text.find("CRC ERROR") != std::string::npos && r3.text.find("crc ok") == std::string::npos,
              "bad CRC not shown as good", r3.text);
        (void)sy;
    }

    // ------------------------------------------------------- APRS ----
    {
        LoraTx tx;
        tx.sf = 12;
        tx.codingRate = 5;
        tx.syncWord = 0x12;
        const std::string tnc2 = "EA4XYZ-7>APLRT1,WIDE1-1:!4023.70N/00341.70W>LoRa APRS test";
        const Bytes pl = loraAprsPayload(tnc2);
        LoraDecoder d;
        d.setParams(12, 125e3, 5, 0x12);
        const std::vector<cf> iq = burst(tx, pl, 2.4e6, -250e3, 2200, 0.05, 0.05, -12, 9);
        const Rx r = receive(d, iq, 2.4e6, 433.775e6 + 250e3, 433.775e6);
        check(r.text.find("APRS " + tnc2) != std::string::npos, "LoRa APRS (SF12/125k/CR4/5/0x12, -12 dB) shows TNC2", r.text);
    }

    // ------------------------------------------------- Meshtastic ----
    {
        const double rate = 2.4e6, dial = 869.525e6, center = 869.4e6;
        LoraDecoder d(Kind::Meshtastic);
        d.setMeshPreset("LongFast");
        d.setHome(53.48, -2.24);
        LoraTx tx;
        tx.sf = 11;
        tx.bandwidth = 250e3;
        tx.codingRate = 5;
        tx.syncWord = 0x2B;
        tx.preamble = 16;
        MeshTxHeader h;
        h.from = 0xa1b2c3d4;
        h.channelHash = meshHash("LongFast", "AQ==");
        std::vector<Bytes> pk;
        h.id = 0x11111111;
        pk.push_back(meshPacket(h, meshNodeInfo("!a1b2c3d4", "Alice Base", "ALI", 43, 2), "AQ=="));
        h.id = 0x22222222;
        pk.push_back(meshPacket(h, meshText("hello mesh \xF0\x9F\x93\xA1"), "AQ=="));
        h.id = 0x33333333;
        pk.push_back(meshPacket(h, meshPosition(53.5, -2.3, 120, 1764936000, 9), "AQ=="));
        h.id = 0x44444444;
        pk.push_back(meshPacket(h, meshDeviceTelemetry(87, 4.05f, 12.5f, 1.25f, 3 * 3600 + 720), "AQ=="));
        h.id = 0x55555555;
        pk.push_back(meshPacket(h, meshEnvironmentTelemetry(21.5f, 45, 1013.2f), "AQ=="));
        h.id = 0x66666666;
        h.channelHash = meshHash("Secret", "c2VjcmV0c2VjcmV0c2VjcmV0c2VjcmV0c2VjcmV0MTI=");
        pk.push_back(meshPacket(h, meshText("you cannot read this"), "c2VjcmV0c2VjcmV0c2VjcmV0c2VjcmV0c2VjcmV0MTI="));
        std::vector<cf> iq;
        double t = 0.05;
        for (std::size_t i = 0; i < pk.size(); ++i) {
            loraAddIq(iq, rate, t + 0.3 / rate, dial - center + 1700 - 300.0 * i, 1, 1700 / dial * 1e6, tx, pk[i]);
            t += loraAirtime(tx, pk[i].size()) + 0.03;
        }
        iq.resize(iq.size() + 100000);
        addNoise(iq, rate, tx.bandwidth, -6, 42);
        const Rx r = receive(d, iq, rate, center, dial);
        std::printf("%s", r.text.c_str());
        check(r.packets.size() == 6, strf("Meshtastic LongFast: %.0f packets of 6", r.packets.size()));
        check(r.text.find("node info: !a1b2c3d4 \"Alice Base\" (ALI) \xC2\xB7 Heltec V3 \xC2\xB7 ROUTER") != std::string::npos,
              "Meshtastic node info");
        check(r.text.find("!a1b2c3d4 (ALI) \xE2\x86\x92 ^all: text: hello mesh \xF0\x9F\x93\xA1") != std::string::npos,
              "Meshtastic text (default key), sender named from node info");
        check(r.text.find("position \xC2\xB7 53.50000\xC2\xB0N 2.30000\xC2\xB0W \xC2\xB7 4.5 km, bearing 299\xC2\xB0") != std::string::npos &&
                  r.text.find("120 m \xC2\xB7 9 sats \xC2\xB7 2025-12-05 12:00:00Z") != std::string::npos,
              "Meshtastic position, distance from home");
        check(r.text.find("telemetry (device) \xC2\xB7 battery 87% \xC2\xB7 4.05 V \xC2\xB7 ch util 12.5% \xC2\xB7 air tx 1.2% \xC2\xB7 up 3h12m") !=
                  std::string::npos,
              "Meshtastic device telemetry");
        check(r.text.find("telemetry (environment) \xC2\xB7 21.5 \xC2\xB0" "C \xC2\xB7 45% RH \xC2\xB7 1013.2 hPa") != std::string::npos,
              "Meshtastic environment telemetry");
        char enc[96];
        std::snprintf(enc, sizeof enc, "encrypted (channel hash 0x%02x, no key", meshHash("Secret", "c2VjcmV0c2VjcmV0c2VjcmV0c2VjcmV0c2VjcmV0MTI="));
        check(r.text.find(enc) != std::string::npos, "unknown key: reported as encrypted");
        check(r.text.find("Meshtastic LongFast \xC2\xB7 SNR") != std::string::npos && r.text.find("hops 0/3") != std::string::npos,
              "Meshtastic line: preset, SNR, hops");
        // the same packet, the key added (32 bytes = AES-256)
        check(d.addMeshKey("c2VjcmV0c2VjcmV0c2VjcmV0c2VjcmV0c2VjcmV0MTI=") && d.addMeshKey("c2VjcmV0c2VjcmV0c2VjcmV0c2VjcmV0c2VjcmV0MTI="),
              "addMeshKey: 32-byte key, idempotent");
        check(!d.addMeshKey("AAEC"), "addMeshKey: 3-byte key rejected");
        std::vector<cf> iq2;
        loraAddIq(iq2, rate, 0.02, dial - center, 1, 0, tx, pk[5]);
        iq2.resize(iq2.size() + 100000);
        addNoise(iq2, rate, tx.bandwidth, 0, 43);
        const Rx r2 = receive(d, iq2, rate, center, dial);
        check(r2.text.find("text: you cannot read this") != std::string::npos, "AES-256 channel key decrypts", r2.text);
        d.reset();
        check(d.addMeshKey("AQ==") && d.packetCount() == 0, "reset keeps keys, clears counts");
    }
    {
        // Auto: a MediumFast packet
        const double rate = 2.4e6, dial = 906.875e6, center = 907.0e6;
        LoraDecoder d(Kind::Meshtastic);
        check(d.setMeshPreset("Auto") && d.setMeshPreset("auto"), "setMeshPreset(\"Auto\") accepted");
        check(!d.setMeshPreset("Bogus"), "unknown preset rejected");
        LoraTx tx;
        tx.sf = 9;
        tx.bandwidth = 250e3;
        tx.syncWord = 0x2B;
        tx.preamble = 16;
        MeshTxHeader h;
        h.from = 0x0badcafe;
        h.id = 0x01020304;
        h.hopLimit = 2;
        h.channelHash = meshHash("MediumFast", "AQ==");
        const Bytes p = meshPacket(h, meshText("medium fast via auto"), "AQ==");
        std::vector<cf> iq;
        loraAddIq(iq, rate, 0.03, dial - center - 2500, 1, -2500 / dial * 1e6, tx, p);
        iq.resize(iq.size() + 100000);
        addNoise(iq, rate, tx.bandwidth, -3, 44);
        const Rx r = receive(d, iq, rate, center, dial);
        check(r.text.find("Meshtastic MediumFast") != std::string::npos &&
                  r.text.find("!0badcafe \xE2\x86\x92 ^all: text: medium fast via auto") != std::string::npos &&
                  r.text.find("hops 1/3") != std::string::npos,
              "Meshtastic Auto decodes MediumFast", r.text);
        check(d.status().mode == "Meshtastic Auto", "status mode: " + d.status().mode);
    }

    // ------------------------------------------------ noise, fuzz ----
    {
        LoraDecoder d;
        std::vector<cf> iq(2400000);
        addNoise(iq, 2.4e6, 125e3, -20, 99);
        const Rx r = receive(d, iq, 2.4e6, kCenter, kCenter);
        check(r.packets.empty() && r.text.empty(), "1 s of noise (SF search): nothing", r.text);
        LoraDecoder m(Kind::Meshtastic);
        m.setMeshPreset("Auto");
        const Rx r2 = receive(m, iq, 2.4e6, kCenter, kCenter);
        check(r2.packets.empty() && r2.text.empty(), "1 s of noise (Meshtastic Auto): nothing", r2.text);

        Noise nz(5);
        std::vector<cf> junk(500000);
        const float inf = std::numeric_limits<float>::infinity(), nan = std::numeric_limits<float>::quiet_NaN();
        for (std::size_t i = 0; i < junk.size(); ++i) {
            const double u = nz.uniform();
            junk[i] = u < 0.01 ? cf(nan, 1) : u < 0.02 ? cf(inf, -inf) : u < 0.03 ? cf(1e30f, -1e30f)
                                                                                : cf(static_cast<float>(nz.gauss() * 1e3), static_cast<float>(nz.gauss()));
        }
        LoraDecoder f;
        feed(f, junk, 1e6, kCenter, kCenter);
        feed(f, junk, 2.4e6, kCenter, kCenter + 1.5e6);  // outside the span
        feed(f, junk, 250e3, kCenter, kCenter);
        f.processIq(0, 100, 1e6, kCenter, kCenter);
        f.processIq(&junk[0], 100, nan, kCenter, kCenter);
        f.processIq(&junk[0], 100, 1e6, nan, kCenter);
        f.processIq(&junk[0], 100, 100, kCenter, kCenter);
        std::string t;
        f.takeText(t);
        check(true, "NaN / Inf / garbage / bad rates: no crash");
        // after the garbage a packet still decodes
        LoraTx tx;
        const Bytes pl = textBytes("after the junk");
        const std::vector<cf> iq3 = burst(tx, pl, 1e6, 0, 0, 0.01, 0.02, 10, 6);
        LoraDecoder g;
        g.setParams(7, 125e3, 5, 0x12);
        feed(g, junk, 1e6, kCenter, kCenter);
        const Rx r3 = receive(g, iq3, 1e6, kCenter, kCenter);
        check(hasPayload(r3, pl), "decodes after garbage");

        // random bytes as Meshtastic packets: no crash, safe text
        lora::MeshState ms;
        ms.addKey("AQ==");
        bool safe = true;
        for (int i = 0; i < 3000; ++i) {
            Bytes b(16 + static_cast<std::size_t>(nz.uniform() * 240));
            for (std::size_t j = 0; j < b.size(); ++j) b[j] = static_cast<unsigned char>(nz.uniform() * 256);
            if (i % 3 == 0 && b.size() > 18) {  // valid Data start, garbage payload
                Bytes dat(b.begin() + 16, b.end());
                dat[0] = 0x08;
                dat[1] = static_cast<unsigned char>(1 + nz.uniform() * 80);
                lora::meshCrypt(Bytes(lora::kMeshDefaultKey, lora::kMeshDefaultKey + 16), b[8] | b[9] << 8 | b[10] << 16 | b[11] << 24,
                                b[4] | b[5] << 8 | b[6] << 16 | b[7] << 24, &dat[0], dat.size());
                std::copy(dat.begin(), dat.end(), b.begin() + 16);
            }
            const std::string s = ms.describe(&b[0], b.size());
            if (s != safeText(s) || s.size() > 4000) safe = false;
        }
        check(safe, "3000 random Meshtastic packets: safe text, bounded");
    }

    // ----------------------------------------------------------- CPU ----
    {
        const double rate = 2.4e6, seconds = 10;
        Noise nz(81);
        std::vector<cf> blk(262144);
        for (std::size_t i = 0; i < blk.size(); ++i)
            blk[i] = cf(static_cast<float>(0.1 * nz.gauss()), static_cast<float>(0.1 * nz.gauss()));
        const char* names[] = {"LoRa SF12/125k", "LoRa SF7-12 search/125k", "Meshtastic LongFast", "Meshtastic Auto"};
        for (int k = 0; k < 4; ++k) {
            LoraDecoder d(k >= 2 ? Kind::Meshtastic : Kind::Lora);
            if (k == 0) d.setParams(12, 125e3, 5, 0x12);
            if (k == 3) d.setMeshPreset("Auto");
            const std::size_t total = static_cast<std::size_t>(seconds * rate);
            const std::clock_t t0 = std::clock();
            for (std::size_t done = 0; done < total; done += blk.size())
                d.processIq(&blk[0], blk.size(), rate, kCenter, kCenter + 400e3);
            const double cpu = double(std::clock() - t0) / CLOCKS_PER_SEC;
            char name[160];
            std::snprintf(name, sizeof name, "CPU: %s @2.4 MS/s: %.1fx real time (%.1f%% of a core)", names[k], seconds / cpu,
                          100 * cpu / seconds);
            check(k == 3 ? cpu < seconds * 0.6 : cpu < seconds * 0.3, name);
        }
    }

    std::printf("\n%d checks, %d failed\n", g_checks, g_failures);
    return g_failures ? 1 : 0;
}
