// ============================================================================
//  TUIRadio - tests of the pager and Bluetooth LE decoders.
//  SPDX-License-Identifier: GPL-3.0-or-later
// ----------------------------------------------------------------------------
//  File:   tests/test_pager_ble.cpp
//
//  What it checks
//  --------------
//    - published values: POCSAG's sync and idle words are code words of the
//      BCH code; Bluetooth's sample advertising packet CRC and whitening;
//    - POCSAG 512 / 1200 / 2400 and FLEX 1600 / 3200 / 6400, two and four
//      levels, both polarities, off frequency, through noise;
//    - errors: up to two bits of a word corrected, never a wrong word shown
//      from noise; hostile text made safe;
//    - Bluetooth: every packet at a good level, makers and services, Remote
//      ID; no address and no name anywhere in the view or the text;
//    - pieces as whole, wrong rate, reset, NaN.
//  All synthetic: no recording from the air is in the repository.
// ============================================================================
#include "decoders/Ble.h"
#include "decoders/BleEncoders.h"
#include "decoders/Pager.h"
#include "decoders/PagerEncoders.h"

#include <cmath>
#include <cstdio>
#include <limits>
#include <random>

using namespace dec;

namespace {

int g_failures = 0;
void check(bool ok, const std::string& name, const std::string& detail = "") {
    if (!ok) ++g_failures;
    std::printf("%s  %s%s%s\n", ok ? "PASS" : "FAIL", name.c_str(), detail.empty() ? "" : "  -- ", detail.c_str());
}

typedef std::vector<std::complex<float> > Iq;

std::string hear(PagerDecoder& d, const Iq& x, std::size_t piece) {
    std::string t;
    for (std::size_t at = 0; at < x.size(); at += piece) d.processIq(&x[at], std::min(piece, x.size() - at), 48000, 0, 169.65e6);
    d.takeText(t);
    return t;
}

void words() {
    uint32_t a = 0x7CD215D8, b = 0x7A89C197;
    check(pagerFix(a) == 0 && pagerFix(b) == 0 && pagerWord(0x7A89C197 >> 11) == 0x7A89C197, "POCSAG's sync and idle are code words");
    std::mt19937 random(3);
    bool all = true;
    for (int i = 0; i < 20000; ++i) {
        const uint32_t good = pagerWord(random() & 0x1FFFFF);
        const int n = static_cast<int>(random() % 3);
        uint32_t w = good;
        const uint32_t first = random() % 32, second = (first + 1 + random() % 31) % 32;
        if (n > 0) w ^= 1u << first;
        if (n > 1) w ^= 1u << second;
        all &= pagerFix(w) == n && w == good;
    }
    check(all, "up to two wrong bits corrected, 20000 words");
}

void pagers() {
    const std::string kText = "A1 Test 12345 rit 0001 Teststraat Teststad";
    const int kRates[] = {512, 1200, 2400};
    for (int i = 0; i < 3; ++i)
        for (int inv = 0; inv < 2; ++inv) {
            std::vector<PagerCall> calls;
            calls.push_back(PagerCall(1234567, 3, kText));
            calls.push_back(PagerCall(2000002, 0, "0123 456-789", true));
            calls.push_back(PagerCall(8, 2, ""));
            PagerRadio r;
            r.offsetHz = inv ? -2500 : 1800;
            r.inverted = inv != 0;
            r.noise = 0.2f;
            PagerDecoder d;
            const std::string t = hear(d, pocsagIq(calls, kRates[i], r), 2048);
            const std::shared_ptr<const PagerView> v = d.view();
            check(v->messages.size() == 3 && v->messages[2].text == kText && v->messages[2].addresses[0] == 1234567 && v->messages[2].function == 3 &&
                      v->messages[1].text == "0123 456-789" && v->messages[1].type == "numeric" && v->messages[0].type == "tone" && v->messages[0].addresses[0] == 8 &&
                      v->messages[2].rate == kRates[i],
                  "POCSAG " + std::to_string(kRates[i]) + (inv ? ", inverted" : ""), std::to_string(v->messages.size()) + " messages");
        }
    const int kFlex[][2] = {{1600, 2}, {3200, 4}, {3200, 2}, {6400, 4}};
    for (int i = 0; i < 4; ++i) {
        std::vector<PagerCall> calls;
        calls.push_back(PagerCall(1420059, 0, "P 1 Test brand Teststraat Teststad 171234"));
        calls.push_back(PagerCall(1500001, 0, "0123456", true));
        PagerRadio r;
        r.deviationHz = 4800;
        r.offsetHz = 1500;
        r.noise = 0.1f;
        PagerDecoder d;
        hear(d, flexIq(calls, kFlex[i][0], kFlex[i][1], r), 4096);
        const std::shared_ptr<const PagerView> v = d.view();
        const bool two = v->messages.size() == 2;
        check(two && v->messages[1].text == calls[0].text && v->messages[1].addresses[0] == 1420059 && v->messages[0].text == "0123456" && v->messages[0].flex &&
                  v->messages[1].alert == AlertKind::Test,
              "FLEX " + std::to_string(kFlex[i][0]) + ", " + std::to_string(kFlex[i][1]) + " levels",
              std::to_string(v->messages.size()) + " messages" + (two ? ", " + v->messages[1].text + " / " + v->messages[0].text : ""));
    }
    bool urgent = false;
    check(pagerAlert("A1 Ambulance 12345", urgent) == AlertKind::Medical && urgent && pagerAlert("P 2 Dienstverlening", urgent) == AlertKind::Fire && !urgent &&
              pagerAlert("hello", urgent) == AlertKind::None,
          "what a message is about");

    std::vector<PagerCall> bad;
    bad.push_back(PagerCall(1234567, 3, "red \x1b[31m\x07 alert \x1b]0;title\x07 end of text"));
    PagerDecoder h;
    const std::string t = hear(h, pocsagIq(bad, 1200, PagerRadio()), 999);
    check(!h.view()->messages.empty() && t.find('\x1b') == std::string::npos && h.view()->messages[0].text.find('\x07') == std::string::npos, "escape sequences are made safe", t);

    // pieces as whole; noise; the wrong rate; NaN
    std::vector<PagerCall> calls(1, PagerCall(1234567, 3, kText));
    PagerRadio r;
    r.noise = 0.3f;
    const Iq x = pocsagIq(calls, 1200, r);
    PagerDecoder a, b;
    check(hear(a, x, x.size()) == hear(b, x, 77), "in pieces the same as whole");
    a.reset();
    check(a.view()->messages.empty() && a.view()->syncs == 0, "reset forgets");
    std::mt19937 random(11);
    std::normal_distribution<float> g(0.f, 1.f);
    Iq noise(48000 * 120);
    for (std::size_t i = 0; i < noise.size(); ++i) noise[i] = std::complex<float>(g(random), g(random));
    PagerDecoder n;
    hear(n, noise, 4096);
    check(n.view()->messages.empty(), "two minutes of noise: no message", std::to_string(n.view()->syncs) + " false syncs");
    PagerDecoder w;
    w.processIq(&x[0], x.size(), 44100, 0, 0);
    check(w.view()->syncs == 0 && !w.status().info.empty(), "44.1 kS/s is not decoded", w.status().info);
    noise.resize(4096);
    noise[7] = std::complex<float>(std::numeric_limits<float>::quiet_NaN(), std::numeric_limits<float>::infinity());
    w.processIq(&noise[0], noise.size(), 48000, 0, 0);
    check(!hear(w, x, 4096).empty(), "NaN and infinity leave no trace");
}

std::vector<unsigned char> bytes(const std::string& s) { return std::vector<unsigned char>(s.begin(), s.end()); }

// A page that never ends: message words, every fourth one beyond repair, no
// idle word.  Found by a security review: the bad ones passed the limit.
void endlessPage() {
    const int kBatches = 400, kWords = 16, kRadioRate = 48000, kBitRate = 2400;
    std::vector<int> bits(576);
    for (std::size_t i = 0; i < bits.size(); ++i) bits[i] = i % 2 == 0;
    std::mt19937 random(3);
    const auto put = [&](uint32_t v) {
        for (int b = 31; b >= 0; --b) bits.push_back(static_cast<int>(v >> b & 1));
    };
    for (int k = 0; k < kBatches; ++k) {
        put(0x7CD215D8);
        for (int i = 0; i < kWords; ++i) {
            if (!k && !i) put(pagerWord(12345u << 2 | 3));
            else if (i % 4 == 3) put(0xDEADBEEF ^ 0x15u * static_cast<uint32_t>(i));
            else put(pagerWord(1u << 20 | (random() & 0xFFFFF)));
        }
    }
    const std::size_t each = kRadioRate / kBitRate;
    Iq x(bits.size() * each + 3 * kRadioRate);
    double phase = 0;
    for (std::size_t i = 0; i < bits.size() * each; ++i) {
        phase += 2 * 3.14159265358979323846 * (bits[i / each] ? -4500 : 4500) / kRadioRate;
        x[i] = std::complex<float>(static_cast<float>(std::cos(phase)), static_cast<float>(std::sin(phase)));
    }
    PagerDecoder d;
    const std::string t = hear(d, x, 4096);
    std::size_t longest = 0;
    for (std::size_t i = 0; i < d.view()->messages.size(); ++i) longest = std::max(longest, d.view()->messages[i].text.size());
    const std::size_t kLongest = 2000;
    check(d.view()->syncs > static_cast<unsigned long long>(kBatches / 2) && longest < kLongest, "a page that never ends: kept short",
          std::to_string(longest) + " characters of " + std::to_string(kBatches) + " batches");
}

void bluetooth() {
    // CRC and whitening against another formulation (bit by bit, as drawn in
    // the Core Specification, Vol. 6 Part B 3.1.1 and 3.2)
    std::mt19937 random(1);
    bool same = true;
    for (int r = 0; r < 200; ++r) {
        std::vector<unsigned char> p(1 + random() % 40);
        for (std::size_t i = 0; i < p.size(); ++i) p[i] = static_cast<unsigned char>(random());
        uint32_t reg = 0x555555;  // position 0 in bit 0
        for (std::size_t i = 0; i < p.size(); ++i)
            for (int b = 0; b < 8; ++b) {
                const uint32_t in = (reg >> 23 & 1) ^ (p[i] >> b & 1);
                reg = (reg << 1 & 0xFFFFFF) ^ (in ? 0x00065Bu : 0);
            }
        uint32_t sent = 0;  // position 23 first
        for (int i = 0; i < 24; ++i) sent |= (reg >> (23 - i) & 1) << i;
        same &= sent == bleCrc(&p[0], p.size());
        for (int channel = 37; channel < 40; ++channel) {
            int s[7] = {1, channel >> 5 & 1, channel >> 4 & 1, channel >> 3 & 1, channel >> 2 & 1, channel >> 1 & 1, channel & 1};
            std::vector<unsigned char> q = p;
            for (std::size_t i = 0; i < q.size(); ++i)
                for (int b = 0; b < 8; ++b) {
                    const int out = s[6];
                    q[i] = static_cast<unsigned char>(q[i] ^ out << b);
                    const int last = s[6];
                    for (int k = 6; k > 0; --k) s[k] = s[k - 1];
                    s[0] = last;
                    s[4] ^= last;
                }
            std::vector<unsigned char> w = p;
            bleWhiten(&w[0], w.size(), channel);
            same &= w == q;
        }
    }
    check(same, "CRC-24 and whitening as the specification draws them");

    std::vector<std::vector<unsigned char> > pdus;
    for (int i = 0; i < 200; ++i) {
        std::vector<unsigned char> d;
        bleAd(d, 1, std::vector<unsigned char>(1, 6));
        if (i % 2) bleAd(d, 0xFF, bytes(std::string("\x4C\x00\x02\x15", 4)));
        else bleAd(d, 0x16, bytes(std::string("\x6F\xFD\x01\x02\x03", 5)));
        bleAd(d, 9, bytes("SecretName"));
        pdus.push_back(blePdu(i % 4 == 3 ? 4 : 0, static_cast<unsigned>(i % 25), d));
    }
    // a drone: Basic ID and Location, 52.0, 4.0
    std::vector<unsigned char> basic(25, 0), where(25, 0);
    basic[0] = 0x02;
    const std::string serial = "TEST0000000000000001";
    basic[1] = 0x12;
    std::copy(serial.begin(), serial.end(), basic.begin() + 2);
    where[0] = 0x12;
    where[1] = 0x20;
    where[3] = 40;
    const int lat = 520000000, lon = 40000000, height = (120 + 1000) * 2;
    for (int i = 0; i < 4; ++i) {
        where[5 + i] = static_cast<unsigned char>(lat >> (8 * i));
        where[9 + i] = static_cast<unsigned char>(lon >> (8 * i));
    }
    where[15] = height & 0xFF;
    where[16] = height >> 8;
    for (int k = 0; k < 2; ++k) {
        std::vector<unsigned char> v = bytes(std::string("\xFA\xFF\x0D\x01", 4)), d;
        const std::vector<unsigned char>& m = k ? where : basic;
        v.insert(v.end(), m.begin(), m.end());
        bleAd(d, 0x16, v);
        pdus.push_back(blePdu(2, 777, d));
    }
    for (int channel = 37; channel < 40; ++channel) {
        const double hz = channel == 37 ? 2402e6 : channel == 38 ? 2426e6 : 2480e6;
        const Iq x = bleIq(pdus, channel, 60e3 * (channel - 38), 0.08f, 500, 5);
        BleDecoder d;
        double t = 0;
        for (std::size_t at = 0; at < x.size(); at += 5000) {
            d.setTimestamp(t += 5000 / 4e6);
            d.processIq(&x[at], std::min<std::size_t>(5000, x.size() - at), 4e6, hz, hz);
        }
        d.setTimestamp(t + 61);
        const Iq quiet(20000);
        d.processIq(&quiet[0], quiet.size(), 4e6, hz, hz);
        const std::shared_ptr<const BleView> v = d.view();
        std::string text, all;
        d.takeText(text);
        for (std::map<std::string, unsigned long long>::const_iterator i = v->makers.begin(); i != v->makers.end(); ++i) all += i->first;
        for (std::map<std::string, unsigned long long>::const_iterator i = v->services.begin(); i != v->services.end(); ++i) all += i->first;
        const bool drone = v->drones.size() == 1 && v->drones.begin()->second.id == serial && std::fabs(v->drones.begin()->second.lat - 52) < 1e-6 &&
                           std::fabs(v->drones.begin()->second.altitudeM - 120) < 1 && v->drones.begin()->second.airborne;
        check(v->packets >= 200 && v->packets <= 202 && v->channel == channel && v->types[4] == 50 && v->makers.count("Apple") && v->services.count("Exposure Notification") &&
                  std::abs(v->senders - 26) <= 2 && drone,
              "Bluetooth channel " + std::to_string(channel), std::to_string(v->packets) + " of 202 packets, about " + std::to_string(v->senders) + " devices");
        check((all + text).find("Secret") == std::string::npos, "no device name in the text or the tallies");
        check(v->devices.size() == 26 && v->devices[1].name == "SecretName" && v->devices[1].maker == "Apple" && v->devices[1].packets == 8 && !v->devices[1].random &&
                  v->devices[2].service == "Exposure Notification" && v->devices[1].levelDb > -60 && v->devices[1].lastSeen >= v->devices[1].firstSeen,
              "every sender with its name, maker and service", std::to_string(v->devices.size()));
        std::vector<BlePacket> got;
        d.takePackets(got);
        bool exact = got.size() == v->packets;
        for (std::size_t i = 0, k = 0; exact && i < got.size(); ++i) {
            while (k < pdus.size() && pdus[k] != got[i].bytes) ++k;  // (in order; one may be lost to noise)
            exact = k++ < pdus.size() && got[i].channel == channel;
            uint64_t a = 0;
            for (int j = 7; j >= 2; --j) a = a << 8 | got[i].bytes[static_cast<std::size_t>(j)];
            exact = exact && got[i].address == a;
        }
        check(exact, "every packet, byte for byte", std::to_string(got.size()));
        d.takePackets(got = std::vector<BlePacket>());
        check(got.empty(), "each packet once");
    }
    {
        // the same drone for 80 minutes: one drone, not one a minute
        BleDecoder d;
        const Iq x = bleIq(std::vector<std::vector<unsigned char> >(pdus.end() - 2, pdus.end()), 37, 0, 0.08f, 500, 6);
        const Iq quiet(5000);
        for (int minute = 0; minute < 80; ++minute) {
            d.setTimestamp(1 + minute * 61.0);
            d.processIq(&x[0], x.size(), 4e6, 2402e6, 2402e6);
            d.processIq(&quiet[0], quiet.size(), 4e6, 2402e6, 2402e6);
        }
        check(d.view()->drones.size() == 1, "a drone heard for 80 minutes is one drone", std::to_string(d.view()->drones.size()));
    }
    {
        // invented senders without end: bounded, the longest silent go; a
        // name cannot carry control characters
        std::vector<std::vector<unsigned char> > many;
        for (unsigned i = 0; i < 700; ++i) {
            std::vector<unsigned char> ad;
            bleAd(ad, 9, bytes("\x1b[31mEvil\n"));
            many.push_back(blePdu(0, 1000 + i, ad));
            many.back()[0] |= 0x40;
        }
        BleDecoder d;
        const Iq x = bleIq(many, 38, 0, 0.05f, 300, 8);
        double t = 100;
        for (std::size_t at = 0; at < x.size(); at += 5000) {
            d.setTimestamp(t += 5000 / 4e6);
            d.processIq(&x[at], std::min<std::size_t>(5000, x.size() - at), 4e6, 2426e6, 2426e6);
        }
        const Iq quiet(20000);
        d.setTimestamp(t += 2);
        d.processIq(&quiet[0], quiet.size(), 4e6, 2426e6, 2426e6);
        std::vector<BlePacket> got;
        d.takePackets(got);
        const std::shared_ptr<const BleView> v = d.view();
        check(v->devices.size() == BleView::kMaxDevices && got.size() == BleDecoder::kMaxWaiting && got.back().bytes == many.back() && v->devices.back().address == got.back().address &&
                  v->devices.back().random && v->devices.back().name.find_first_of("\x1b\n") == std::string::npos && v->devices.back().name.find("Evil") != std::string::npos,
              "700 senders: tables bounded, the newest kept, names safe", std::to_string(v->devices.size()) + ", " + std::to_string(got.size()));
        d.setTimestamp(t += 200);
        d.processIq(&quiet[0], quiet.size(), 4e6, 2426e6, 2426e6);
        check(d.view()->devices.empty(), "silent for two minutes: gone");
        d.reset();
        d.takePackets(got = std::vector<BlePacket>());
        check(got.empty(), "a reset forgets the packets");
    }
    check(bleAddressText(0xC01122334455ull) == "C0:11:22:33:44:55" && std::string(bleAddressKind(0xC01122334455ull, true)) == "static" &&
              std::string(bleAddressKind(0x401122334455ull, true)) == "private" && std::string(bleAddressKind(0x001122334455ull, true)) == "one-time" &&
              std::string(bleAddressKind(0xC01122334455ull, false)) == "public",
          "addresses and their kinds");
    BleDecoder n;
    std::normal_distribution<float> g(0.f, 1.f);
    Iq noise(4000000);
    for (std::size_t i = 0; i < noise.size(); ++i) noise[i] = std::complex<float>(g(random), g(random));
    noise[5] = std::complex<float>(std::numeric_limits<float>::quiet_NaN(), 0);
    n.processIq(&noise[0], noise.size(), 4e6, 2402e6, 2402e6);
    n.setTimestamp(10);
    n.processIq(&noise[0], 60000, 4e6, 2402e6, 2402e6);
    check(n.view()->packets == 0, "noise alone: no packet", std::to_string(n.view()->badCrc) + " false starts");
    n.processIq(&noise[0], 1000, 2e6, 2402e6, 2402e6);
    check(n.status().info.find("4 MS/s") != std::string::npos, "2 MS/s is not decoded");
}

}  // namespace

int main() {
    words();
    pagers();
    endlessPage();
    bluetooth();
    std::printf("%s\n", g_failures ? "FAILED" : "all passed");
    return g_failures ? 1 : 0;
}
