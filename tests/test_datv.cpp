// ============================================================================
//  TUIRadio - a terminal software-defined radio receiver, in C++11.
//  SPDX-License-Identifier: GPL-3.0-or-later
// ----------------------------------------------------------------------------
//  File:   tests/test_datv.cpp
//  Layer:  Tests
//
//  What this file does
//  -------------------
//  Self-checking test of the DATV part of the digital-TV library (src/dtv/
//  Datv*, DVB-S and DVB-S2):
//    - tables: every DVB-S2 LDPC code (normal and short) encodes random words
//      that satisfy every parity check (and a flipped bit breaks one); BCH
//      corrects t errors and refuses more; the 128 PL headers are a code of
//      distance 32 after the SOF; the Gold scrambling uses four values; the
//      constellations have unit energy; the bit interleaver is a permutation;
//    - DVB-S: DatvTx -> channel -> DatvRx at every code rate, with the
//      spectrum inverted (I / Q swapped) and the carrier turned 90 degrees,
//      carrier and clock offsets, noise: numbered packets back byte for byte;
//    - DVB-S2: the same for QPSK 1/4 ... 32APSK 4/5, short and normal frames,
//      pilots on and off, dummy frames, null-packet deletion, a Gold code;
//      near each mode's threshold;
//    - the symbol rate found from the spectrum for several ladder rates;
//      a carrier offset far beyond the loops (the FFT search); +-50 ppm;
//    - hostile input: noise, garbage PLS codes and BBHEADERs, cut frames,
//      NaNs: nothing crashes, nothing false comes out;
//    - restart() after lost samples.
//  ./bin/test_datv tables | dvbs | s2 | auto | hostile | bench runs one part
//  (bench: the real-time factors, not run by default).
// ============================================================================
#include "../src/dtv/Datv.h"
#include "../src/dtv/DatvRx.h"
#include "../src/dtv/DatvTx.h"

#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstdint>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <random>
#include <string>
#include <vector>

namespace {

using dtv::datv::Cf;
namespace dv = dtv::datv;

int failures = 0, checks = 0;

void check(bool ok, const std::string& what) {
    ++checks;
    if (!ok) ++failures;
    std::printf("%s  %s\n", ok ? "PASS" : "FAIL", what.c_str());
    std::fflush(stdout);
}

std::string fmt(const char* f, double a = 0, double b = 0, double c = 0, double d = 0) {
    char buf[256];
    std::snprintf(buf, sizeof buf, f, a, b, c, d);
    return buf;
}

const double kPi = 3.14159265358979323846;
const int kPacket = 188;
const int kTestPid = 0x100;

// ---------------------------------------------------------------- packets

// Packet n: PID 0x100, its number in bytes 4..7, then bytes from a
// generator seeded by the number (so a packet can be checked alone).
void makePacket(std::uint32_t n, std::uint8_t* p) {
    p[0] = 0x47;
    p[1] = static_cast<std::uint8_t>(kTestPid >> 8);
    p[2] = static_cast<std::uint8_t>(kTestPid & 0xFF);
    p[3] = static_cast<std::uint8_t>(0x10 | (n & 0x0F));
    p[4] = static_cast<std::uint8_t>(n >> 24);
    p[5] = static_cast<std::uint8_t>(n >> 16);
    p[6] = static_cast<std::uint8_t>(n >> 8);
    p[7] = static_cast<std::uint8_t>(n);
    std::mt19937 g(n * 2654435761u + 7);
    for (int i = 8; i < kPacket; ++i) p[i] = static_cast<std::uint8_t>(g());
}

void makeTs(std::uint32_t first, int count, std::vector<std::uint8_t>& ts) {
    ts.resize(static_cast<std::size_t>(count) * kPacket);
    for (int i = 0; i < count; ++i) makePacket(first + static_cast<std::uint32_t>(i), &ts[static_cast<std::size_t>(i) * kPacket]);
}

struct TsCheck {
    int good = 0;      // test packets intact
    int bad = 0;       // test packets damaged (no error flag)
    int flagged = 0;   // packets with transport_error_indicator
    int others = 0;    // null packets etc.
    int gaps = 0;      // numbers missing between good ones
    int misaligned = 0;
    long long firstGood = -1;  // the first good one's number
    long long last = -1;
};

TsCheck checkTs(const std::vector<std::uint8_t>& ts) {
    TsCheck c;
    if (ts.size() % kPacket) ++c.misaligned;
    for (std::size_t o = 0; o + kPacket <= ts.size(); o += kPacket) {
        const std::uint8_t* p = &ts[o];
        if (p[0] != 0x47) {
            ++c.misaligned;
            continue;
        }
        if (p[1] & 0x80) {
            ++c.flagged;
            continue;
        }
        const int pid = (p[1] & 0x1F) << 8 | p[2];
        if (pid != kTestPid) {
            ++c.others;
            continue;
        }
        const std::uint32_t n = static_cast<std::uint32_t>(p[4]) << 24 | static_cast<std::uint32_t>(p[5]) << 16 |
                                static_cast<std::uint32_t>(p[6]) << 8 | p[7];
        std::uint8_t want[kPacket];
        makePacket(n, want);
        if (std::memcmp(want, p, kPacket) != 0) {
            ++c.bad;
            continue;
        }
        ++c.good;
        if (c.firstGood < 0) c.firstGood = n;
        else if (static_cast<long long>(n) > c.last + 1) c.gaps += static_cast<int>(n - c.last - 1);
        c.last = n;
    }
    return c;
}

// ---------------------------------------------------------------- channel

struct Channel {
    double esN0Db = 99;     // per symbol
    double cfoHz = 0;
    double ppm = 0;         // the receiver's sample clock fast by this
    double leadSeconds = 0.02;  // noise before the signal
    bool conjugate = false;  // spectrum inverted
    double phase = 0;        // carrier phase (radians)
    unsigned seed = 1;
};

// Modulates `packets` numbered packets (and whatever the Tx adds) through
// the channel: the samples the receiver gets at cfg.sampleRate.
void transmit(dv::DatvTxConfig cfg, const Channel& ch, double seconds, std::vector<Cf>& out,
              long long* packetsSent = nullptr, int dropFrom = -1, int dropLen = 0) {
    const double fsRx = cfg.sampleRate;
    cfg.sampleRate = fsRx * (1 + ch.ppm * 1e-6);
    dv::DatvTx tx(cfg);
    const std::size_t total = static_cast<std::size_t>(seconds * fsRx);
    const double sps = fsRx / cfg.symbolRate;
    // enough packets for the whole time (the Tx sends nulls when short)
    const double bitsPerSym = cfg.standard == dv::Standard::DvbS ? 2.0 : 5.0;
    const int packets = static_cast<int>(seconds * cfg.symbolRate * bitsPerSym / (kPacket * 8)) + 64;
    std::vector<std::uint8_t> ts;
    makeTs(0, packets, ts);
    tx.push(&ts[0], ts.size());
    std::vector<Cf> sig;
    const std::size_t lead = static_cast<std::size_t>(ch.leadSeconds * fsRx);
    tx.generate(total > lead ? total - lead : 0, sig);
    if (packetsSent) *packetsSent = tx.packetsTaken();
    double ps = 0;
    for (std::size_t i = 0; i < sig.size(); ++i) ps += std::norm(sig[i]);
    ps = sig.empty() ? 1 : ps / sig.size();
    const double sigma2 = ps * sps / std::pow(10.0, ch.esN0Db / 10);
    std::mt19937 rng(ch.seed);
    std::normal_distribution<float> nd(0.f, static_cast<float>(std::sqrt(sigma2 / 2)));
    out.assign(lead, Cf(0, 0));
    out.insert(out.end(), sig.begin(), sig.end());
    const double w = 2 * kPi * ch.cfoHz / fsRx;
    for (std::size_t i = 0; i < out.size(); ++i) {
        Cf v = out[i];
        if (ch.conjugate) v = std::conj(v);
        v *= std::polar(1.f, static_cast<float>(std::fmod(w * static_cast<double>(i) + ch.phase, 2 * kPi)));
        out[i] = v + Cf(nd(rng), nd(rng));
    }
    if (dropFrom >= 0 && dropFrom < static_cast<int>(out.size()))
        out.erase(out.begin() + dropFrom, out.begin() + std::min<std::size_t>(out.size(), static_cast<std::size_t>(dropFrom + dropLen)));
}

struct RunResult {
    TsCheck ts;
    dv::DatvStatus st;
    double lockSeconds = -1;  // input time when the first packet came out
    double wallSeconds = 0;
    int locks = 0;  // "locked:" lines logged
};

RunResult receive(const std::vector<Cf>& x, double fs, double symbolRate, int workers = 1,
                  dv::Standard want = dv::Standard::Auto, int gold = 0, std::size_t chunk = 8192,
                  long restartAt = -1) {
    RunResult r;
    dv::DatvRx rx;
    rx.setSampleRate(fs);
    rx.setSymbolRate(symbolRate);
    rx.setStandard(want);
    rx.setGoldCode(gold);
    rx.setWorkers(workers);
    std::vector<std::uint8_t> ts;
    const auto t0 = std::chrono::steady_clock::now();
    for (std::size_t at = 0; at < x.size(); at += chunk) {
        if (restartAt >= 0 && at == static_cast<std::size_t>(restartAt)) rx.restart();
        rx.process(&x[at], std::min(chunk, x.size() - at));
        if (r.lockSeconds < 0) {
            rx.takeTs(ts);
            if (!ts.empty()) r.lockSeconds = static_cast<double>(at + chunk) / fs;
        }
    }
    rx.flush();
    r.wallSeconds = std::chrono::duration<double>(std::chrono::steady_clock::now() - t0).count();
    rx.takeTs(ts);
    r.ts = checkTs(ts);
    r.st = rx.status();
    std::vector<std::string> lines;
    rx.takeLog(lines);
    for (std::size_t i = 0; i < lines.size(); ++i) r.locks += lines[i].compare(0, 7, "locked:") == 0;
    if (std::getenv("DATV_LOG"))
        for (std::size_t i = 0; i < lines.size(); ++i) std::printf("    log: %s\n", lines[i].c_str());
    return r;
}

std::string describe(const RunResult& r) {
    char b[400];
    std::snprintf(b, sizeof b,
                  "good %d bad %d flagged %d gaps %d; %s %s, MER %.1f dB, CFO %+.0f Hz, rate %.0f, lock %.3f s%s%s",
                  r.ts.good, r.ts.bad, r.ts.flagged, r.ts.gaps, dv::standardLabel(r.st.standard),
                  r.st.codeRate.c_str(), r.st.mer, r.st.cfoHz, r.st.symbolRateMeasured, r.lockSeconds,
                  r.st.why.empty() ? "" : "; why: ", r.st.why.c_str());
    return b;
}

// Error-free: every packet after the first good one back, none damaged.
bool clean(const RunResult& r, int atLeast) {
    return r.ts.good >= atLeast && r.ts.bad == 0 && r.ts.gaps == 0 && r.ts.misaligned == 0 && r.ts.flagged == 0;
}

// ================================================================= tables

void testTables() {
    std::mt19937 rng(12345);
    const dv::S2Rate rates[] = {dv::S2Rate::R1_4, dv::S2Rate::R1_3, dv::S2Rate::R2_5, dv::S2Rate::R1_2,
                                dv::S2Rate::R3_5, dv::S2Rate::R2_3, dv::S2Rate::R3_4, dv::S2Rate::R4_5,
                                dv::S2Rate::R5_6, dv::S2Rate::R8_9, dv::S2Rate::R9_10};
    for (int sh = 0; sh < 2; ++sh)
        for (int ri = 0; ri < 11; ++ri) {
            const dv::S2Fec f = dv::s2Fec(sh != 0, rates[ri]);
            const std::string name = std::string(sh ? "short " : "normal ") + dv::s2RateName(rates[ri]);
            if (!f.valid) {
                check(sh && rates[ri] == dv::S2Rate::R9_10, "S2 " + name + ": no such code (short 9/10 only)");
                continue;
            }
            const dtv::t2::LdpcCode& c = dv::s2Ldpc(sh != 0, rates[ri]);
            const dtv::t2::Bch& b = dv::s2Bch(sh != 0, rates[ri]);
            bool ok = c.valid() && c.n() == f.nldpc && c.k() == f.kldpc && b.k() == f.kbch && b.n() == f.kldpc;
            std::vector<std::uint8_t> info(static_cast<std::size_t>(f.kbch)), bc(static_cast<std::size_t>(f.kldpc)),
                cw(static_cast<std::size_t>(f.nldpc));
            for (int w = 0; w < 3 && ok; ++w) {
                for (std::size_t i = 0; i < info.size(); ++i) info[i] = static_cast<std::uint8_t>(rng() & 1);
                b.encode(&info[0], &bc[0]);
                c.encode(&bc[0], &cw[0]);
                ok = c.check(&cw[0]);
                cw[rng() % cw.size()] ^= 1;
                ok = ok && !c.check(&cw[0]);
            }
            check(ok, "S2 LDPC " + name + ": random words satisfy every check, a flipped bit does not");
            // BCH: t errors corrected, t + 1 refused (or at least not "fixed" wrongly)
            std::vector<std::uint8_t> v(bc);
            std::vector<int> pos;
            while (static_cast<int>(pos.size()) < f.t) {
                const int p = static_cast<int>(rng() % v.size());
                if (std::find(pos.begin(), pos.end(), p) == pos.end()) pos.push_back(p);
            }
            for (std::size_t i = 0; i < pos.size(); ++i) v[static_cast<std::size_t>(pos[i])] ^= 1;
            const int fixed = b.decode(&v[0]);
            bool bok = fixed == f.t && v == bc;
            std::vector<std::uint8_t> v2(bc);
            for (int i = 0; i <= f.t; ++i) v2[static_cast<std::size_t>(i * 97 % v2.size())] ^= 1;
            const int r2 = b.decode(&v2[0]);
            bok = bok && (r2 < 0 || v2 != bc);
            check(bok, "S2 BCH " + name + fmt(" (t = %g): t errors fixed, t + 1 not mistaken", f.t));
            // LDPC decoding through a clean channel (LLRs of one sign)
            std::vector<float> llr(cw.size());
            c.encode(&bc[0], &cw[0]);
            for (std::size_t i = 0; i < cw.size(); ++i) llr[i] = cw[i] ? -2.f : 2.f;
            for (int e = 0; e < 40; ++e) llr[rng() % llr.size()] *= -0.3f;
            std::vector<std::uint8_t> out(cw.size());
            dtv::t2::LdpcCode::Work work;
            const int it = c.decode(&llr[0], &out[0], 30, work);
            check(it > 0 && out == cw, "S2 LDPC " + name + ": 40 weak wrong bits decoded");
        }
    // PL headers: the PLS part of any two codes differs in at least 32 of 64 bits
    int minDist = 64;
    std::vector<Cf> h(128 * 90);
    for (int c = 0; c < 128; ++c) dv::plHeader(c, &h[static_cast<std::size_t>(c) * 90]);
    for (int a = 0; a < 128; ++a)
        for (int b = a + 1; b < 128; ++b) {
            int d = 0;
            for (int k = 26; k < 90; ++k) d += std::abs(h[a * 90 + k] - h[b * 90 + k]) > 0.5f;
            minDist = std::min(minDist, d);
        }
    check(minDist == 32, fmt("PLS code: minimum distance %g (32)", minDist));
    bool sofSame = true;
    for (int c = 1; c < 128; ++c)
        for (int k = 0; k < 26; ++k) sofSame = sofSame && h[c * 90 + k] == h[k];
    check(sofSame, "PL header: the SOF is the same in every header");
    const std::vector<std::uint8_t>& scr = dv::plScrambling(0);
    int counts[4] = {0, 0, 0, 0};
    for (std::size_t i = 0; i < scr.size(); ++i) ++counts[scr[i] & 3];
    bool balanced = true;
    for (int k = 0; k < 4; ++k) balanced = balanced && std::abs(counts[k] - static_cast<int>(scr.size()) / 4) < static_cast<int>(scr.size()) / 40;
    check(balanced && scr.size() == 33192, fmt("PL scrambling: %g symbols, the four rotations equally often", scr.size()));
    check(dv::plScrambling(1) != scr, "PL scrambling: Gold code 1 differs from 0");
    // constellations
    bool unit = true;
    const dv::Modulation mods[] = {dv::Modulation::Qpsk, dv::Modulation::Psk8, dv::Modulation::Apsk16, dv::Modulation::Apsk32};
    for (int m = 0; m < 4; ++m)
        for (int ri = 0; ri < 11; ++ri) {
            std::vector<Cf> p;
            dv::s2Constellation(mods[m], rates[ri], p);
            double e = 0;
            for (std::size_t i = 0; i < p.size(); ++i) e += std::norm(p[i]);
            unit = unit && p.size() == (1u << dv::bitsPerSymbol(mods[m])) && std::fabs(e / p.size() - 1) < 1e-4;
            double dmin = 9;
            for (std::size_t i = 0; i < p.size(); ++i)
                for (std::size_t j = i + 1; j < p.size(); ++j) dmin = std::min(dmin, static_cast<double>(std::abs(p[i] - p[j])));
            unit = unit && dmin > 0.15;
        }
    check(unit, "constellations: 4 / 8 / 16 / 32 distinct points, unit mean energy");
    bool perm = true;
    for (int m = 0; m < 4; ++m) {
        std::vector<int> pos;
        dv::s2BitPositions(mods[m], dv::S2Rate::R3_5, 64800, pos);
        std::vector<int> seen(64800, 0);
        for (std::size_t i = 0; i < pos.size(); ++i) seen[static_cast<std::size_t>(pos[i])]++;
        perm = perm && std::count(seen.begin(), seen.end(), 1) == 64800;
    }
    check(perm, "bit interleaver: a permutation for every modulation");
    int frames = 0;
    for (int code = 0; code < 128; ++code) frames += dv::plsUsable(code);
    check(frames == 108, fmt("PLS codes usable: %g (28 MODCODs x 4 types, less 8 short 9/10, + 4 dummy)", frames));
    dv::Pls q;
    q.modcod = 1;
    q.pilots = true;
    check(dv::frameSymbols(q) == 33282, fmt("QPSK normal with pilots: %g symbols (33282)", dv::frameSymbols(q)));
    q.modcod = 28;
    q.pilots = false;
    q.shortFrame = true;
    check(dv::frameSymbols(q) == 90 + 36 * 90, fmt("32APSK short no pilots: %g symbols (3330)", dv::frameSymbols(q)));
}

// ================================================================== DVB-S

void testDvbs() {
    const double sr = 333000, fs = 1000000;  // 3.003 samples a symbol
    const dtv::CodeRate rates[] = {dtv::CodeRate::R1_2, dtv::CodeRate::R2_3, dtv::CodeRate::R3_4, dtv::CodeRate::R5_6,
                                   dtv::CodeRate::R7_8};
    for (int i = 0; i < 5; ++i) {
        for (int inv = 0; inv < 2; ++inv) {
            dv::DatvTxConfig c;
            c.standard = dv::Standard::DvbS;
            c.symbolRate = sr;
            c.sampleRate = fs;
            c.dvbsRate = rates[i];
            Channel ch;
            ch.esN0Db = 12;
            ch.cfoHz = inv ? -7000 : 20000;
            ch.conjugate = inv != 0;
            ch.phase = inv ? kPi / 2 + 0.3 : 0.4;
            ch.ppm = inv ? -50 : 50;
            ch.seed = 10 + i * 2 + inv;
            std::vector<Cf> x;
            transmit(c, ch, 0.6, x);
            const RunResult r = receive(x, fs, sr);
            const bool ok = clean(r, 60) && r.st.standard == dv::Standard::DvbS && r.st.codeRate == dtv::codeRateName(rates[i]);
            check(ok, std::string("DVB-S ") + dtv::codeRateName(rates[i]) + (inv ? " inverted, 90 deg, -7 kHz, -50 ppm: " : ", +20 kHz, +50 ppm: ") + describe(r));
        }
    }
}

// ================================================================= DVB-S2

struct S2Case {
    int modcod;
    bool shortFrame, pilots;
    double esN0;
};

void testS2() {
    const double sr = 333000, fs = 1000000;
    const S2Case cases[] = {{1, false, true, 1.0},  {4, false, false, 3.0}, {7, true, true, 6.0},   {11, false, true, 9.0},
                            {13, false, true, 9.5}, {14, true, false, 10.5}, {19, false, true, 13.0}, {25, true, true, 15.5}};
    for (std::size_t i = 0; i < sizeof cases / sizeof cases[0]; ++i) {
        const S2Case& k = cases[i];
        dv::ModCod mc;
        dv::modcodInfo(k.modcod, mc);
        dv::DatvTxConfig c;
        c.standard = dv::Standard::DvbS2;
        c.symbolRate = sr;
        c.sampleRate = fs;
        c.modcod = k.modcod;
        c.shortFrame = k.shortFrame;
        c.pilots = k.pilots;
        c.rollOff = i % 3 == 0 ? 0.35 : i % 3 == 1 ? 0.25 : 0.20;
        Channel ch;
        ch.esN0Db = k.esN0;
        ch.cfoHz = 20000;
        ch.ppm = i % 2 ? -50 : 50;
        ch.phase = 1.0 + i;
        ch.seed = 100 + static_cast<unsigned>(i);
        std::vector<Cf> x;
        transmit(c, ch, k.shortFrame ? 0.5 : 1.2, x);
        const RunResult r = receive(x, fs, sr);
        const std::string name = std::string("DVB-S2 ") + dv::modulationName(mc.mod) + " " + dv::s2RateName(mc.rate) +
                                 (k.shortFrame ? " short" : " normal") + (k.pilots ? " pilots" : "") +
                                 fmt(" ro %.2f, Es/N0 %.1f dB: ", c.rollOff, k.esN0);
        check(clean(r, 40) && r.st.standard == dv::Standard::DvbS2 && r.st.modcod == k.modcod, name + describe(r));
    }
}

// Features: dummy frames, null-packet deletion, a Gold code, workers.
void testS2Features() {
    const double sr = 250000, fs = 1000000;  // 4 samples a symbol: no decimation
    {
        dv::DatvTxConfig c;
        c.symbolRate = sr;
        c.sampleRate = fs;
        c.modcod = 6;  // QPSK 2/3
        c.shortFrame = true;
        c.pilots = true;
        c.dummyEvery = 3;
        c.nullDeletion = true;
        c.goldN = 1234;
        Channel ch;
        ch.esN0Db = 8;
        ch.cfoHz = -12000;
        ch.seed = 7;
        std::vector<Cf> x;
        // half the packets nulls: they are deleted, then put back
        dv::DatvTx probe(c);
        (void)probe;
        transmit(c, ch, 0.8, x);
        const RunResult r = receive(x, fs, sr, 1, dv::Standard::Auto, 1234);
        check(clean(r, 100) && r.st.dummyFrames > 0 && r.st.tsErrors == 0,
              fmt("DVB-S2 QPSK 2/3 short, dummy frames (%g seen), null deletion, Gold code 1234: ", r.st.dummyFrames) + describe(r));
        const RunResult w = receive(x, fs, sr, 1, dv::Standard::Auto, 0);
        check(w.ts.good == 0 && w.ts.bad == 0, "the same with Gold code 0 set: nothing (and nothing false): " + describe(w));
    }
    {
        // null packets interleaved with the test packets, deleted by the
        // transmitter: the receiver must put them back in place
        dv::DatvTxConfig c;
        c.symbolRate = sr;
        c.sampleRate = fs;
        c.modcod = 5;
        c.nullDeletion = true;
        dv::DatvTx tx(c);
        std::vector<std::uint8_t> ts;
        const int kPackets = 400;
        std::vector<std::uint8_t> one(kPacket);
        for (int i = 0; i < kPackets; ++i) {
            makePacket(static_cast<std::uint32_t>(i), &one[0]);
            ts.insert(ts.end(), one.begin(), one.end());
            for (int k = 0; k < i % 4; ++k) {  // 0 .. 3 nulls after each
                std::vector<std::uint8_t> nul(kPacket, 0xFF);
                nul[0] = 0x47;
                nul[1] = 0x1F;
                nul[2] = 0xFF;
                nul[3] = 0x10;
                ts.insert(ts.end(), nul.begin(), nul.end());
            }
        }
        tx.push(&ts[0], ts.size());
        std::vector<Cf> x(static_cast<std::size_t>(0.01 * fs), Cf(0, 0));
        tx.generate(static_cast<std::size_t>(0.6 * fs), x);
        dv::DatvRx rx;
        rx.setSampleRate(fs);
        rx.setSymbolRate(sr);
        rx.process(&x[0], x.size());
        rx.flush();
        std::vector<std::uint8_t> out;
        rx.takeTs(out);
        // between test packets i and i + 1 there must be i % 4 nulls
        int ok = 0, wrong = 0;
        long long prev = -1;
        int nulls = 0;
        for (std::size_t o = 0; o + kPacket <= out.size(); o += kPacket) {
            const int pid = (out[o + 1] & 0x1F) << 8 | out[o + 2];
            if (pid == 0x1FFF) {
                ++nulls;
                continue;
            }
            const long long n = static_cast<long long>(out[o + 4]) << 24 | out[o + 5] << 16 | out[o + 6] << 8 | out[o + 7];
            if (prev >= 0) {
                if (n == prev + 1 && nulls == static_cast<int>(prev % 4)) ++ok;
                else ++wrong;
            }
            prev = n;
            nulls = 0;
        }
        check(ok > 50 && wrong == 0, fmt("null-packet deletion: %g packets with their nulls back in place, %g wrong", ok, wrong));
    }
    {
        // workers: the same packets as inline
        dv::DatvTxConfig c;
        c.symbolRate = sr;
        c.sampleRate = fs;
        c.modcod = 13;
        c.pilots = true;
        Channel ch;
        ch.esN0Db = 12;
        ch.cfoHz = 5000;
        ch.seed = 3;
        std::vector<Cf> x;
        transmit(c, ch, 1.0, x);
        const RunResult a = receive(x, fs, sr, 1);
        const RunResult b = receive(x, fs, sr, 4);
        check(clean(a, 100) && clean(b, 100) && a.ts.good == b.ts.good && a.st.fecOk == b.st.fecOk,
              fmt("8PSK 2/3: 4 workers give what inline gives (%g / %g packets)", a.ts.good, b.ts.good));
        check(std::fabs(a.st.rollOff - 0.35) < 1e-9, fmt("roll-off read from the BBHEADER: %.2f", a.st.rollOff));
    }
}

// Offsets beyond the loops, sample-rate odd multiples, clock errors.
void testOffsets() {
    struct Case {
        dv::Standard std;
        double sr, fs, cfo, ppm;
        int modcod;
    };
    const Case cases[] = {{dv::Standard::DvbS2, 250000, 2000000, 400000, 0, 4},
                          {dv::Standard::DvbS, 250000, 2000000, -350000, 100, 0},
                          {dv::Standard::DvbS2, 333000, 800000, 60000, -200, 13},   // 2.4 samples a symbol
                          {dv::Standard::DvbS, 125000, 300000, 25000, 200, 0},
                          {dv::Standard::DvbS2, 1000000, 2400000, -150000, 50, 7}};
    for (std::size_t i = 0; i < sizeof cases / sizeof cases[0]; ++i) {
        const Case& k = cases[i];
        dv::DatvTxConfig c;
        c.standard = k.std;
        c.symbolRate = k.sr;
        c.sampleRate = k.fs;
        c.modcod = k.modcod ? k.modcod : 4;
        c.dvbsRate = dtv::CodeRate::R3_4;
        c.shortFrame = true;
        Channel ch;
        ch.esN0Db = k.modcod == 13 ? 12 : 8;
        ch.cfoHz = k.cfo;
        ch.ppm = k.ppm;
        ch.seed = 50 + static_cast<unsigned>(i);
        std::vector<Cf> x;
        transmit(c, ch, 0.8, x);
        const RunResult r = receive(x, k.fs, k.sr);
        check(clean(r, 40) && r.st.standard == k.std,
              fmt("%.0f S/s at %.2f samples a symbol, %+.0f kHz, %+.0f ppm: ", k.sr, k.fs / k.sr, k.cfo / 1e3, k.ppm) + describe(r));
    }
}

// The symbol rate from the spectrum (auto), at one sample rate.
void testAutoRate() {
    struct Case {
        dv::Standard std;
        double sr;
        int modcod;
        double seconds;
    };
    const double fs = 2400000;
    const Case cases[] = {{dv::Standard::DvbS2, 1000000, 13, 0.5}, {dv::Standard::DvbS, 500000, 0, 0.5},
                          {dv::Standard::DvbS2, 333333, 4, 0.8},  // (333 kS/s nominal: 1000 ppm off the ladder)
                          {dv::Standard::DvbS2, 125000, 7, 1.0},  {dv::Standard::DvbS, 66000, 0, 1.2},
                          {dv::Standard::DvbS2, 25000, 4, 3.0}};
    for (std::size_t i = 0; i < sizeof cases / sizeof cases[0]; ++i) {
        const Case& k = cases[i];
        dv::DatvTxConfig c;
        c.standard = k.std;
        c.symbolRate = k.sr;
        c.sampleRate = fs;
        c.modcod = k.modcod ? k.modcod : 4;
        c.shortFrame = true;
        c.dvbsRate = dtv::CodeRate::R2_3;
        Channel ch;
        ch.esN0Db = 9;
        ch.cfoHz = k.sr * 0.07;
        ch.ppm = 30;
        ch.seed = 70 + static_cast<unsigned>(i);
        std::vector<Cf> x;
        transmit(c, ch, k.seconds, x);
        const RunResult r = receive(x, fs, 0);
        const bool rateOk = std::fabs(r.st.symbolRateMeasured / k.sr - 1) < 2e-4;
        check(clean(r, 20) && r.st.standard == k.std && rateOk,
              fmt("auto rate: %.0f S/s at 2.4 MS/s found: ", k.sr) + dv::standardLabel(k.std) + " " + describe(r));
    }
}

// Lost samples: restart() and the packets come back.
void testRestart() {
    for (int st = 0; st < 2; ++st) {
        dv::DatvTxConfig c;
        c.standard = st ? dv::Standard::DvbS2 : dv::Standard::DvbS;
        c.symbolRate = 250000;
        c.sampleRate = 1000000;
        c.modcod = 13;
        c.pilots = true;
        c.dvbsRate = dtv::CodeRate::R5_6;
        Channel ch;
        ch.esN0Db = 12;
        ch.cfoHz = 3000;
        ch.seed = 90 + st;
        std::vector<Cf> x;
        const int cut = 600000;  // drop 0.1 s at 0.6 s (on a chunk boundary)
        const std::size_t chunk = 8192;
        const int from = static_cast<int>((cut / chunk) * chunk);
        transmit(c, ch, 1.6, x, nullptr, from, 100000);
        const RunResult r = receive(x, c.sampleRate, 0, 1, dv::Standard::Auto, 0, chunk, from);
        // the packets lost are those in the cut (and in flight): one gap
        check(r.ts.good > 150 && r.ts.bad == 0 && r.ts.gaps > 0 && r.st.state == dv::DatvStatus::Locked,
              std::string(st ? "DVB-S2" : "DVB-S") + ": samples dropped, restart(), relocked: " + describe(r));
    }
}

// Noise, garbage signalling, cut frames, NaNs: no crash, nothing false.
void testHostile() {
    const double fs = 1000000, sr = 250000;
    {
        std::vector<Cf> x(static_cast<std::size_t>(1.5 * fs));
        std::mt19937 rng(5);
        std::normal_distribution<float> nd(0.f, 1.f);
        for (std::size_t i = 0; i < x.size(); ++i) x[i] = Cf(nd(rng), nd(rng));
        const RunResult a = receive(x, fs, 0);
        const RunResult b = receive(x, fs, sr);
        check(a.ts.good + a.ts.bad + a.ts.others + a.ts.flagged == 0 && b.ts.good + b.ts.bad + b.ts.others + b.ts.flagged == 0 &&
                  a.st.state == dv::DatvStatus::Searching,
              "noise only (auto and set rate): no packets, searching; why: " + a.st.why + " / " + b.st.why);
    }
    {
        // Noise with a bump in it (as a receiver's band shape gives): the
        // spectrum search finds "a signal" and tries rates on it, over and
        // over; no trial may lock.  (Live: 2 false locks in 90 s of a
        // HackRF's noise before the second header had to carry the same PLS.)
        const double noiseSeconds = 40;
        const int bump = 5;  // moving average: a ~200 kHz hump at 1 MS/s
        std::vector<Cf> x(static_cast<std::size_t>(noiseSeconds * fs));
        std::mt19937 rng(77);
        std::normal_distribution<float> nd(0.f, 1.f);
        std::vector<Cf> line(bump);
        Cf sum;
        for (std::size_t i = 0; i < x.size(); ++i) {
            const Cf v(nd(rng), nd(rng));
            sum += v - line[i % bump];
            line[i % bump] = v;
            x[i] = sum + Cf(0.3f * nd(rng), 0.3f * nd(rng));
        }
        const RunResult r = receive(x, fs, 0);
        check(r.locks == 0 && r.ts.good + r.ts.bad + r.ts.others + r.ts.flagged == 0,
              "40 s of shaped noise (auto): never locked, no packets (" + std::to_string(r.locks) + " locks; why: " + r.st.why + ")");
    }
    {
        // a PLS code at random in every header (reserved MODCODs, wrong
        // frame sizes)
        dv::DatvTxConfig c;
        c.symbolRate = sr;
        c.sampleRate = fs;
        c.modcod = 7;
        std::mt19937 rng(9);
        c.tamperPls = [&rng](int& code) {
            if (rng() % 2) code = static_cast<int>(rng() % 128);
        };
        Channel ch;
        ch.esN0Db = 10;
        ch.seed = 11;
        std::vector<Cf> x;
        transmit(c, ch, 1.5, x);
        const RunResult r = receive(x, fs, sr);
        check(r.ts.bad == 0 && r.ts.misaligned == 0, "garbage PLS codes: nothing damaged out (" + describe(r) + ")");
    }
    {
        // BBHEADERs with garbage fields (their CRC right)
        dv::DatvTxConfig c;
        c.symbolRate = sr;
        c.sampleRate = fs;
        c.modcod = 7;
        c.shortFrame = true;
        std::mt19937 rng(13);
        c.tamperBb = [&rng](dtv::t2::BbHeader& h) {
            switch (rng() % 6) {
                case 0: h.dfl = static_cast<int>(rng() & 0xFFFF); break;
                case 1: h.syncd = static_cast<int>(rng() & 0xFFFF); break;
                case 2: h.upl = static_cast<int>(rng() & 0xFFFF); break;
                case 3: h.tsGs = static_cast<int>(rng() & 3); h.npd = true; break;
                case 4: h.issyi = true; h.sisMis = false; h.isi = static_cast<int>(rng() & 0xFF); break;
                default: break;
            }
        };
        Channel ch;
        ch.esN0Db = 12;
        ch.seed = 12;
        std::vector<Cf> x;
        transmit(c, ch, 1.0, x);
        const RunResult r = receive(x, fs, sr);
        check(r.ts.misaligned == 0 && r.st.fecOk > 15,
              "garbage BBHEADER fields: survived, packets whole (" + describe(r) + fmt(", %g CRC-8 errors counted)", r.st.tsErrors));
    }
    {
        // a signal cut into pieces with gaps, NaNs and huge values in its
        // first second, odd chunk sizes; clean after: it must decode then
        dv::DatvTxConfig c;
        c.symbolRate = sr;
        c.sampleRate = fs;
        c.modcod = 18;
        c.shortFrame = true;
        Channel ch;
        ch.esN0Db = 14;
        ch.seed = 14;
        std::vector<Cf> x;
        transmit(c, ch, 2.0, x);
        std::mt19937 rng(15);
        const std::size_t junk = static_cast<std::size_t>(fs);
        for (int k = 0; k < 40; ++k) {
            const std::size_t at = rng() % junk;
            const std::size_t len = rng() % 20000;
            x.erase(x.begin() + static_cast<std::ptrdiff_t>(at), x.begin() + static_cast<std::ptrdiff_t>(at + len));
        }
        for (int k = 0; k < 50; ++k) x[rng() % junk] = Cf(NAN, INFINITY);
        for (int k = 0; k < 50; ++k) x[rng() % junk] = Cf(1e30f, -1e30f);
        for (int k = 0; k < 50; ++k) x[rng() % junk] = Cf(3e9f, 3e9f);
        dv::DatvRx rx;
        rx.setSampleRate(fs);
        rx.setWorkers(3);
        std::size_t at = 0;
        while (at < x.size()) {
            const std::size_t n = std::min<std::size_t>(x.size() - at, rng() % 5000);
            rx.process(n ? &x[at] : &x[0], n);
            at += n;
        }
        rx.flush();
        std::vector<std::uint8_t> out;
        rx.takeTs(out);
        const TsCheck t = checkTs(out);
        if (std::getenv("DATV_LOG")) {
            std::vector<std::string> lines;
            rx.takeLog(lines);
            for (std::size_t i = 0; i < lines.size(); ++i) std::printf("    log: %s\n", lines[i].c_str());
            std::printf("    why: %s\n", rx.status().why.c_str());
        }
        check(t.misaligned == 0 && t.good > 100,
              fmt("cut signal, NaNs, 1e30s, odd pieces, 3 workers: survived, decodes after (%g good, %g damaged, %g flagged)", t.good,
                  t.bad, t.flagged));
    }
    {
        // degenerate calls
        dv::DatvRx rx;
        Cf one(1, 1);
        rx.process(&one, 1);
        rx.setSampleRate(1e6);
        rx.process(&one, 0);
        rx.process(&one, 1);
        rx.setSymbolRate(9e6);  // above the sample rate
        std::vector<Cf> x(300000, Cf(0.5f, -0.5f));
        rx.process(&x[0], x.size());
        rx.restart();
        rx.reset();
        rx.process(&x[0], x.size());
        check(true, "degenerate input (no rate, one sample, a symbol rate above the sample rate, DC): survived; why: " + rx.status().why);
    }
}

// The lowest Es/N0 (0.5 dB steps) at which a mode still decodes error-free.
void sweep(const char* name, dv::DatvTxConfig c, double from, double seconds) {
    double best = 99;
    for (double e = from; e > from - 8; e -= 0.5) {
        Channel ch;
        ch.esN0Db = e;
        ch.cfoHz = 10000;
        ch.seed = 200 + static_cast<unsigned>(e * 10 + 100);
        std::vector<Cf> x;
        long long sent = 0;
        transmit(c, ch, seconds, x, &sent);
        const RunResult r = receive(x, c.sampleRate, c.symbolRate, 4);
        if (!clean(r, 30)) break;
        best = e;
    }
    std::printf("  threshold  %-28s error-free down to Es/N0 %.1f dB\n", name, best);
}

void bench() {
    // thresholds
    struct M {
        const char* name;
        dv::Standard std;
        int modcod;
        dtv::CodeRate rate;
        bool shortFrame, pilots;
        double from;
    };
    const M ms[] = {{"DVB-S 1/2", dv::Standard::DvbS, 0, dtv::CodeRate::R1_2, false, false, 3.5},
                    {"DVB-S 3/4", dv::Standard::DvbS, 0, dtv::CodeRate::R3_4, false, false, 6},
                    {"DVB-S 7/8", dv::Standard::DvbS, 0, dtv::CodeRate::R7_8, false, false, 9},
                    {"S2 QPSK 1/4 normal pilots", dv::Standard::DvbS2, 1, dtv::CodeRate::R1_2, false, true, -1},
                    {"S2 QPSK 1/2 normal", dv::Standard::DvbS2, 4, dtv::CodeRate::R1_2, false, false, 3},
                    {"S2 QPSK 3/4 short pilots", dv::Standard::DvbS2, 7, dtv::CodeRate::R1_2, true, true, 6},
                    {"S2 QPSK 9/10 normal pilots", dv::Standard::DvbS2, 11, dtv::CodeRate::R1_2, false, true, 9},
                    {"S2 8PSK 2/3 normal pilots", dv::Standard::DvbS2, 13, dtv::CodeRate::R1_2, false, true, 9},
                    {"S2 8PSK 3/4 short", dv::Standard::DvbS2, 14, dtv::CodeRate::R1_2, true, false, 10.5},
                    {"S2 16APSK 3/4 normal pilots", dv::Standard::DvbS2, 19, dtv::CodeRate::R1_2, false, true, 13},
                    {"S2 32APSK 4/5 short pilots", dv::Standard::DvbS2, 25, dtv::CodeRate::R1_2, true, true, 16}};
    for (std::size_t i = 0; i < sizeof ms / sizeof ms[0]; ++i) {
        dv::DatvTxConfig c;
        c.standard = ms[i].std;
        c.symbolRate = 333000;
        c.sampleRate = 1000000;
        c.modcod = ms[i].modcod;
        c.dvbsRate = ms[i].rate;
        c.shortFrame = ms[i].shortFrame;
        c.pilots = ms[i].pilots;
        sweep(ms[i].name, c, ms[i].from, ms[i].std == dv::Standard::DvbS ? 1.0 : ms[i].shortFrame ? 0.8 : 1.6);
    }
    // real-time factors at the preferred input rate (4 samples a symbol)
    struct R {
        const char* name;
        dv::Standard std;
        double sr;
        int modcod;
        dtv::CodeRate rate;
    };
    const R rs[] = {{"DVB-S QPSK 1/2, 333 kS/s", dv::Standard::DvbS, 333000, 0, dtv::CodeRate::R1_2},
                    {"DVB-S2 QPSK 1/2, 333 kS/s", dv::Standard::DvbS2, 333000, 4, dtv::CodeRate::R1_2},
                    {"DVB-S2 8PSK 2/3, 1 MS/s", dv::Standard::DvbS2, 1000000, 13, dtv::CodeRate::R1_2},
                    {"DVB-S2 QPSK 3/4, 2 MS/s", dv::Standard::DvbS2, 2000000, 7, dtv::CodeRate::R1_2},
                    {"DVB-S QPSK 3/4, 2 MS/s", dv::Standard::DvbS, 2000000, 0, dtv::CodeRate::R3_4}};
    for (std::size_t i = 0; i < sizeof rs / sizeof rs[0]; ++i) {
        dv::DatvTxConfig c;
        c.standard = rs[i].std;
        c.symbolRate = rs[i].sr;
        c.sampleRate = dv::DatvRx::preferredSampleRate(rs[i].sr);
        c.modcod = rs[i].modcod;
        c.dvbsRate = rs[i].rate;
        c.pilots = true;
        Channel ch;
        ch.esN0Db = rs[i].modcod == 13 ? 11 : 8;
        ch.cfoHz = 0.03 * rs[i].sr;
        const double seconds = 3;
        std::vector<Cf> x;
        transmit(c, ch, seconds, x);
        for (int w = 1; w <= 4; w += 3) {
            const RunResult r = receive(x, c.sampleRate, rs[i].sr, w);
            std::printf("  speed      %-28s %d worker%s: %.2f s for %.0f s of signal: %.1fx real time (%s)\n", rs[i].name, w,
                        w > 1 ? "s" : " ", r.wallSeconds, seconds, seconds / r.wallSeconds, clean(r, 50) ? "clean" : "NOT CLEAN");
            const RunResult a = receive(x, c.sampleRate, 0, w);
            std::printf("  speed      %-28s %d worker%s, auto rate: %.2f s: %.1fx real time, lock after %.3f s (%s)\n", rs[i].name, w,
                        w > 1 ? "s" : " ", a.wallSeconds, seconds / a.wallSeconds, a.lockSeconds, clean(a, 50) ? "clean" : "NOT CLEAN");
        }
    }
}

}  // namespace

int main(int argc, char** argv) {
    const std::string part = argc > 1 ? argv[1] : "";
    if (part.empty() || part == "tables") testTables();
    if (part.empty() || part == "dvbs") testDvbs();
    if (part.empty() || part == "s2") {
        testS2();
        testS2Features();
    }
    if (part.empty() || part == "offsets") testOffsets();
    if (part.empty() || part == "auto") testAutoRate();
    if (part.empty() || part == "restart") testRestart();
    if (part.empty() || part == "hostile") testHostile();
    if (part == "bench") bench();
    std::printf("\n%d checks, %d failed\n", checks, failures);
    return failures ? 1 : 0;
}
