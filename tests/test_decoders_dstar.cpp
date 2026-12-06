// ============================================================================
//  tuiradio-decoders - reusable C++11 decoders for radio text and picture
//  modes (part of TUIRadio, https://github.com/solariun/TUIRadio).
//  SPDX-License-Identifier: GPL-3.0-or-later
// ----------------------------------------------------------------------------
//  File:   tests/test_decoders_dstar.cpp
//  Layer:  Tests (Library libtuiradio-decoders)
//
//  What this file does
//  -------------------
//  Self-checking test of the D-STAR receiver (Dstar.h) against the
//  transmitter in DstarEncoders.h.  Prints PASS/FAIL per check, returns
//  nonzero on failure:
//    - the encoder: CRC of a known string, header bytes, slow data blocks;
//    - round trips: 2.4 MS/s with the channel 250 kHz below centre and the
//      carrier 2 kHz high; 1.024 MS/s, 100 kHz above, 2 kHz low, inverted;
//      250 kS/s; 10 MS/s: every header field, the message, the GPS
//      position (with distance from setHome()), the D-PRS / APRS lines, the
//      end line, the last-heard list, the status while locked (SNR
//      estimate within 2 dB);
//    - joining mid-stream (no header heard): message, D-PRS and the header
//      from the slow data's repeat;
//    - header bits flipped (Viterbi corrects them); a bad CRC not shown;
//    - the share of headers / messages decoded at 6, 9, 12 dB SNR in 6 kHz;
//    - noise only: nothing; NaN / Inf / huge samples; hostile slow data
//      (escape sequences) made safe; raw slow data in hex; a rate / dial
//      change;
//    - CPU at 2.4 MS/s, % of a core.
//
//  How it fits in
//  --------------
//  Built by the Makefile as bin/test_decoders_dstar.
//
//  Contributing
//  ------------
//  Keep it deterministic (own noise generator, fixed seeds).
// ============================================================================
#include "decoders/Dstar.h"
#include "decoders/DstarEncoders.h"

#include <cmath>
#include <complex>
#include <cstdio>
#include <cstring>
#include <ctime>
#include <limits>
#include <string>
#include <vector>

namespace {

int g_failures = 0, g_checks = 0;

void check(bool ok, const std::string& name, const std::string& detail = "") {
    ++g_checks;
    if (!ok) ++g_failures;
    std::printf("%s  %s%s%s\n", ok ? "PASS" : "FAIL", name.c_str(), detail.empty() ? "" : "  -- ", detail.c_str());
}

bool has(const std::string& s, const std::string& what) { return s.find(what) != std::string::npos; }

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
        const double u = uniform(), v = uniform(), r = std::sqrt(-2 * std::log(u)), a = 6.283185307179586 * v;
        spare_ = r * std::sin(a);
        have_ = true;
        return r * std::cos(a);
    }

private:
    unsigned long long s_;
    bool have_;
    double spare_;
};

typedef std::complex<float> cf;

// Noise for an SNR (dB) in 6 kHz (the signal's amplitude is 1).
void addNoise(std::vector<cf>& iq, double snrDb, double rate, unsigned long long seed) {
    Noise nz(seed);
    const double s = std::sqrt(rate / 6000 / std::pow(10, snrDb / 10) / 2);
    for (std::size_t i = 0; i < iq.size(); ++i)
        iq[i] += cf(static_cast<float>(s * nz.gauss()), static_cast<float>(s * nz.gauss()));
}

struct Fed {
    Fed() : locked(false), snr(0) {}
    bool locked;
    double snr;
    dec::Status st;
};

// Feeds the decoder in chunks (as a program would); notes the status.
Fed feed(dec::DstarDecoder& d, const std::vector<cf>& iq, double rate, double center, double dial,
         std::size_t chunk = 65536) {
    Fed f;
    for (std::size_t i = 0; i < iq.size(); i += chunk) {
        const std::size_t n = std::min(chunk, iq.size() - i);
        d.processIq(&iq[i], n, rate, center, dial);
        const dec::Status s = d.status();
        if (s.locked && !f.locked) {
            f.locked = true;
            f.st = s;
        }
        if (s.locked) f.st = s;
        if (s.locked && i <= iq.size() / 2) f.snr = s.snrDb;   // (mid-transmission)
    }
    return f;
}

dec::DstarTx standardTx() {
    dec::DstarTx tx;
    tx.flags[0] = 0x40;
    tx.my = "M0ABC";
    tx.suffix = "ID51";
    tx.ur = "CQCQCQ";
    tx.rpt1 = "GB3XX  B";
    tx.rpt2 = "GB3XX  G";
    tx.message = "Hello from Bolton";
    tx.gps.push_back(dec::dstarNmea("GPRMC,123519,A,5328.500,N,00213.800,W,6.5,45.0,051226,,"));
    tx.gps.push_back(dec::dstarDprs("M0ABC-7>API51,DSTAR*:!5328.50N/00213.80W>Bolton mobile"));
    tx.frames = 150;
    return tx;
}

const char* kHeaderLine =
    "D-STAR MY M0ABC /ID51 \xE2\x86\x92 UR CQCQCQ via RPT1 GB3XX  B RPT2 GB3XX  G \xC2\xB7 flags 40 00 00 (repeater)";

std::vector<cf> makeIq(const dec::DstarTx& tx, double rate, double off, bool inv, double snrDb, unsigned long long seed,
                       double lead = 0.2, double tail = 0.3) {
    std::vector<cf> iq = dec::dstarModulate(dec::dstarBits(tx), rate, off, inv, lead, tail);
    if (snrDb < 99) addNoise(iq, snrDb, rate, seed);
    return iq;
}

// The full round trip checks.
void roundTrip(const std::string& tag, double rate, double chanOff, double carrier, bool inv, double snrDb) {
    const dec::DstarTx tx = standardTx();
    const double dial = 145.375e6, center = dial - chanOff;
    const std::vector<cf> iq = makeIq(tx, rate, chanOff + carrier, inv, snrDb, 1234);
    dec::DstarDecoder d;
    d.setHome(53.58, -2.43);
    const Fed f = feed(d, iq, rate, center, dial);
    std::string t;
    d.takeText(t);
    std::vector<dec::DstarHeader> h;
    d.takeHeaders(h);
    std::printf("---- %s ----\n%s", tag.c_str(), t.c_str());
    check(h.size() == 1, tag + ": one header", std::to_string(h.size()));
    if (!h.empty()) {
        const dec::DstarHeader& x = h[0];
        check(x.my == "M0ABC" && x.suffix == "ID51" && x.ur == "CQCQCQ" && x.rpt1 == "GB3XX  B" && x.rpt2 == "GB3XX  G" &&
                  x.flags[0] == 0x40 && x.flags[1] == 0 && x.flags[2] == 0 && !x.fromSlowData,
              tag + ": header fields exact");
    }
    check(has(t, kHeaderLine), tag + ": header line");
    check(has(t, "  message: Hello from Bolton\n"), tag + ": message");
    check(has(t, "  position: 53.4750\xC2\xB0N 2.2300\xC2\xB0W \xC2\xB7 12 km/h, course 45\xC2\xB0 \xC2\xB7 "), tag + ": GPS position");
    check(has(t, " km, bearing "), tag + ": distance / bearing from home");
    check(has(t, "  D-PRS: M0ABC-7>API51,DSTAR*:!5328.50N/00213.80W>Bolton mobile\n"), tag + ": D-PRS line (CRC right)");
    check(has(t, "  APRS ") && has(t, "Bolton mobile"), tag + ": APRS interpretation");
    check(has(t, "  end \xC2\xB7 3."), tag + ": end line (3.x s)");
    check(has(t, " \xC2\xB7 150 frames \xC2\xB7 BER est "), tag + ": 150 frames");
    check(d.headersBad() == 0 && d.headersOk() == 1 && d.transmissions() == 1, tag + ": counters");
    check(std::fabs(f.snr - snrDb) < 2, tag + ": SNR estimate within 2 dB", std::to_string(f.snr));
    check(f.locked && f.st.mode == "D-STAR DV" && has(f.st.info, "M0ABC") && f.st.inverted == inv, tag + ": status while locked",
          f.st.info + " snr " + std::to_string(f.snr));
    const std::vector<dec::DstarHeard> l = d.heard();
    check(l.size() == 1 && l[0].my == "M0ABC" && l[0].message == "Hello from Bolton" && l[0].hasPos &&
              std::fabs(l[0].lat - 53.475) < 1e-3 && std::fabs(l[0].lon + 2.23) < 1e-3 && l[0].transmissions == 1,
          tag + ": last heard");
    const dec::Status s = d.status();
    check(!s.locked, tag + ": unlocked after the end");
}

int countHeaders(const std::string& t) {
    int n = 0;
    for (std::size_t p = 0; (p = t.find("D-STAR MY", p)) != std::string::npos; ++p) ++n;
    return n;
}

}  // namespace

int main() {
    // ---- the encoder's pieces ----
    {
        const unsigned char s[] = "123456789";
        // CRC-16/X-25 of "123456789" is 0x906E (the D-STAR CRC is that CRC)
        check(dec::dstarCrc(s, 9) == 0x906E, "CRC: X.25 check value 906E");
        const dec::DstarTx tx = standardTx();
        const std::vector<unsigned char> h = dec::dstarHeaderBytes(tx);
        check(h.size() == 41 && h[0] == 0x40 && std::string(h.begin() + 3, h.begin() + 11) == "GB3XX  G" &&
                  std::string(h.begin() + 27, h.begin() + 35) == "M0ABC   " && std::string(h.begin() + 35, h.begin() + 39) == "ID51",
              "header bytes: layout");
        const std::vector<unsigned char> a = dec::dstarHeaderAirBits(&h[0]);
        check(a.size() == 660, "header: 660 bits on the air");
        const std::vector<unsigned char> b = dec::dstarSlowBlocks(tx);
        check(b.size() % 60 == 0 && b[0] == 0x40 && b[6] == 0x41 && b[24] == 0x35 && b[25] == '$', "slow data blocks");
        const std::vector<unsigned char> bits = dec::dstarBits(tx);
        check(bits.size() == 64 + 15 + 660 + 150 * 96 + 48, "transmission length", std::to_string(bits.size()));
    }

    // ---- round trips ----
    roundTrip("2.4 MS/s, -250 kHz, +2 kHz", 2.4e6, -250000, 2000, false, 20);
    roundTrip("1.024 MS/s, +100 kHz, -2 kHz, inverted", 1.024e6, 100000, -2000, true, 20);
    roundTrip("250 kS/s, +30 kHz, +1 kHz", 250000, 30000, 1000, false, 25);
    roundTrip("10 MS/s, -2 MHz, -1.5 kHz", 10e6, -2e6, -1500, false, 20);
    roundTrip("20 MS/s (a HackRF), +6 MHz, +1 kHz", 20e6, 6e6, 1000, false, 20);

    // ---- mid-stream ----
    {
        dec::DstarTx tx = standardTx();
        tx.frames = 320;
        const std::vector<unsigned char> all = dec::dstarBits(tx);
        const std::size_t from = dec::dstarFrameStart(tx, 26) + 37;
        const std::vector<unsigned char> part(all.begin() + from, all.end());
        const double rate = 1.024e6, dial = 439.5e6, center = dial + 200000;
        std::vector<cf> iq = dec::dstarModulate(part, rate, -200000 + 700, false, 0.1, 0.3);
        addNoise(iq, 18, rate, 99);
        dec::DstarDecoder d;
        feed(d, iq, rate, center, dial);
        std::string t;
        d.takeText(t);
        std::vector<dec::DstarHeader> h;
        d.takeHeaders(h);
        std::printf("---- mid-stream ----\n%s", t.c_str());
        check(has(t, "  message: Hello from Bolton\n"), "mid-stream: message");
        check(has(t, "  D-PRS: M0ABC-7>API51"), "mid-stream: D-PRS");
        check(h.size() == 1 && h[0].fromSlowData && h[0].my == "M0ABC" && h[0].rpt1 == "GB3XX  B",
              "mid-stream: header from the slow data");
        check(has(t, "(from slow data)"), "mid-stream: header line marked");
        check(has(t, "  end \xC2\xB7 "), "mid-stream: end");
    }

    // ---- header bits flipped: Viterbi ----
    {
        const dec::DstarTx tx = standardTx();
        std::vector<unsigned char> bits = dec::dstarBits(tx);
        const std::size_t h0 = dec::dstarHeaderStart(tx);
        for (int i = 0; i < 16; ++i) bits[h0 + 17 + i * 40] ^= 1;   // 16 spread errors
        const double rate = 2.4e6;
        std::vector<cf> iq = dec::dstarModulate(bits, rate, 50000, false, 0.1, 0.2);
        addNoise(iq, 30, rate, 5);
        dec::DstarDecoder d;
        feed(d, iq, rate, 145e6, 145e6 + 50000);
        std::vector<dec::DstarHeader> h;
        d.takeHeaders(h);
        std::string t;
        d.takeText(t);
        check(h.size() == 1 && h[0].my == "M0ABC" && !h[0].fromSlowData, "16 header bits flipped: decoded (Viterbi)");
        check(has(t, "BER est 0.") || has(t, "BER est 1.") || has(t, "BER est 2."), "flipped bits: BER est above 0",
              t.substr(t.rfind("  end")));
    }

    // ---- bad CRC ----
    {
        dec::DstarTx tx = standardTx();
        std::vector<unsigned char> hb = dec::dstarHeaderBytes(tx);
        hb[40] ^= 0x01;
        tx.headerBytes = hb;
        tx.message.clear();
        tx.gps.clear();
        tx.frames = 60;
        const double rate = 2.4e6;
        std::vector<cf> iq = makeIq(tx, rate, 0, false, 25, 7);
        dec::DstarDecoder d;
        feed(d, iq, rate, 145e6, 145e6);
        std::string t;
        d.takeText(t);
        check(!has(t, "D-STAR MY"), "bad CRC: no header line");
        check(d.headersBad() >= 1 && d.headersOk() == 0, "bad CRC: counted", std::to_string(d.headersBad()));
        check(has(d.status().info, "CRC fail"), "bad CRC: in the status", d.status().info);
    }

    // ---- SNR sweep ----
    {
        const double snrs[3] = {6, 9, 12};
        const int trials = 12;
        for (int si = 0; si < 3; ++si) {
            int hdr = 0, msg = 0;
            dec::DstarDecoder d;
            for (int k = 0; k < trials; ++k) {
                dec::DstarTx tx = standardTx();
                tx.gps.clear();
                tx.headerRepeat = false;
                tx.frames = 42;
                const double rate = 1.024e6, carrier = (k % 5 - 2) * 500.0;
                std::vector<cf> iq = makeIq(tx, rate, 60000 + carrier, false, snrs[si], 1000 + 37 * k + si, 0.15, 0.25);
                feed(d, iq, rate, 433e6, 433e6 + 60000);
                std::string t;
                d.takeText(t);
                std::vector<dec::DstarHeader> h;
                d.takeHeaders(h);
                if (h.size() == 1 && h[0].my == "M0ABC" && h[0].ur == "CQCQCQ") ++hdr;
                if (has(t, "message: Hello from Bolton")) ++msg;
            }
            char name[160];
            std::snprintf(name, sizeof name, "SNR %.0f dB in 6 kHz: headers %d/%d, messages %d/%d", snrs[si], hdr, trials, msg,
                          trials);
            const double need = si == 0 ? 0.4 : si == 1 ? 0.9 : 1.0;
            check(hdr >= need * trials, name);
        }
    }

    // ---- noise only ----
    {
        const double rate = 2.4e6;
        std::vector<cf> iq(static_cast<std::size_t>(rate * 2));
        dec::DstarDecoder d;
        std::string t;
        for (int s = 0; s < 10; ++s) {   // 20 s
            for (std::size_t i = 0; i < iq.size(); ++i) iq[i] = cf();
            addNoise(iq, 10, rate, 777 + s);
            feed(d, iq, rate, 145e6, 145e6 - 12500);
            d.takeText(t);
        }
        check(t.empty() && d.headersOk() == 0, "noise only, 20 s: nothing", t.substr(0, 200));
    }

    // ---- garbage, hostile data, raw ----
    {
        const double rate = 2.4e6;
        dec::DstarDecoder d;
        std::vector<cf> g(200000);
        const float nan = std::numeric_limits<float>::quiet_NaN(), inf = std::numeric_limits<float>::infinity();
        Noise nz(3);
        for (std::size_t i = 0; i < g.size(); ++i) {
            const int k = static_cast<int>(nz.uniform() * 4);
            g[i] = k == 0 ? cf(nan, nan) : k == 1 ? cf(inf, -inf) : k == 2 ? cf(3e38f, -3e38f) : cf(static_cast<float>(nz.gauss()), 0);
        }
        feed(d, g, rate, 145e6, 145e6);
        d.processIq(&g[0], g.size(), std::numeric_limits<double>::quiet_NaN(), 145e6, 145e6);
        d.processIq(&g[0], g.size(), rate, inf, 145e6);
        d.processIq(0, 100, rate, 145e6, 145e6);
        d.processIq(&g[0], 0, rate, 145e6, 145e6);
        d.processIq(&g[0], g.size(), -5, 145e6, 145e6);
        d.setSlowDataRaw(true);
        dec::DstarTx tx = standardTx();
        tx.my = "EV\x1b[2J";
        tx.message = "\x1b]0;pwn\x07\x1b[31mRED\x9b";
        tx.gps.clear();
        tx.gps.push_back(dec::dstarDprs("EVIL>API\x1b[5m:>status \x1b[2Jgone\x07"));
        tx.gps.push_back("free text \x1b[1m bold\x01");
        tx.frames = 110;
        std::vector<cf> iq = makeIq(tx, rate, 0, false, 25, 11);
        feed(d, iq, rate, 145e6, 145e6);
        std::string t;
        d.takeText(t);
        std::printf("---- hostile ----\n%s", t.c_str());
        bool clean = true;
        for (std::size_t i = 0; i < t.size(); ++i) {
            const unsigned char c = static_cast<unsigned char>(t[i]);
            if ((c < 0x20 && c != '\n') || c == 0x7F) clean = false;
        }
        check(countHeaders(t) == 1 && has(t, "message: "), "hostile: still decoded");
        check(clean, "hostile: no control characters in the text");
        check(has(t, "  slow data: 40 ") && has(t, "  slow data:"), "raw slow data in hex");
    }

    // ---- rate / dial change ----
    {
        dec::DstarDecoder d;
        dec::DstarTx tx = standardTx();
        tx.frames = 60;
        std::vector<cf> a = makeIq(tx, 2.4e6, 10000, false, 25, 21);
        feed(d, a, 2.4e6, 145e6, 145e6 + 10000);
        tx.my = "W1AW";
        std::vector<cf> b = makeIq(tx, 2.048e6, -300000, false, 25, 22);
        feed(d, b, 2.048e6, 430e6, 430e6 - 300000);
        std::vector<dec::DstarHeader> h;
        d.takeHeaders(h);
        check(h.size() == 2 && h[0].my == "M0ABC" && h[1].my == "W1AW", "rate and dial change: both decoded");
        const std::vector<dec::DstarHeard> l = d.heard();
        check(l.size() == 2 && l[0].my == "W1AW", "last heard: most recent first");
        feed(d, b, 2.048e6, 430e6, 431.5e6);
        check(has(d.status().info, "out of view"), "dial out of view reported", d.status().info);
    }

    // ---- CPU ----
    {
        const double rate = 2.4e6, seconds = 10;
        Noise nz(81);
        std::vector<cf> blk(262144);
        for (std::size_t i = 0; i < blk.size(); ++i)
            blk[i] = cf(static_cast<float>(0.1 * nz.gauss()), static_cast<float>(0.1 * nz.gauss()));
        dec::DstarDecoder d;
        const std::size_t total = static_cast<std::size_t>(seconds * rate);
        const std::clock_t t0 = std::clock();
        for (std::size_t done = 0; done < total; done += blk.size()) d.processIq(&blk[0], blk.size(), rate, 145e6, 145.3e6);
        const double cpu = double(std::clock() - t0) / CLOCKS_PER_SEC;
        char name[160];
        std::snprintf(name, sizeof name, "CPU: D-STAR @2.4 MS/s: %.1fx real time (%.1f%% of a core)", seconds / cpu,
                      100 * cpu / seconds);
        check(cpu < seconds / 5, name);
    }

    std::printf("\n%d checks, %d failed\n", g_checks, g_failures);
    return g_failures ? 1 : 0;
}
