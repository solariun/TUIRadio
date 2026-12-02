// ============================================================================
//  tuiradio-decoders - reusable C++11 decoders for radio text and picture
//  modes (part of TUIRadio, https://github.com/solariun/TUIRadio).
//  SPDX-License-Identifier: GPL-3.0-or-later
// ----------------------------------------------------------------------------
//  File:   tests/test_speedx.cpp
//  Layer:  Tests (Library libtuiradio-decoders + SpeedX)
//
//  What this file does
//  -------------------
//  Self-checking test of the SpeedX monitor (SpeedX.h) against SpeedX's own
//  transmitter (external/SpeedX: speedx::Modulator, sxlink::Engine, Phy):
//    - a whole conversation between two SpeedX link engines (N0CALL and
//      N1CALL, HF-2750): the CALL and ACCEPT at a floor level, data bursts,
//      ACKs, a broadcast, datagrams both ways (one of them an AX.25 UI frame
//      as a KISS client would send) — every burst the engines sent is put on
//      one stretch of 48 kHz audio with noise, and the monitor must report
//      the control messages with the callsigns, the ACKs, and every datagram
//      whole and in order, the AX.25 frame read as AX.25;
//    - the same audio at 44.1 kHz (the resampler);
//    - FM-data audio: one data burst, its header and datagram;
//    - SDR-25 and SDR-100 as the stick's IQ at 2.4 and 2 MS/s with the
//      station 200 kHz from the stick's centre: data and an ACK;
//    - noise alone gives nothing; NaN / Inf samples; absurd rates;
//    - the profile names; reset.
//
//  How it fits in
//  --------------
//  `make test` builds it with libtuiradio-decoders and libspeedx.
//
//  Contributing
//  ------------
//  Deterministic (fixed seeds).  SpeedX's code is not changed here.
// ============================================================================
#include "decoders/SpeedX.h"
#include "decoders/Ax25Encoders.h"
#include "dsp/Filters.h"

#include <cmath>
#include <complex>
#include <cstdio>
#include <limits>
#include <random>
#include <string>
#include <vector>

#include "link/Engine.h"
#include "link/Phy.h"
#include "speedx/Ofdm.h"

namespace {

int g_failures = 0, g_checks = 0;

void check(bool ok, const std::string& name, const std::string& detail = "") {
    ++g_checks;
    if (!ok) ++g_failures;
    std::printf("%s  %s%s%s\n", ok ? "PASS" : "FAIL", name.c_str(), detail.empty() ? "" : "  -- ", detail.c_str());
    std::fflush(stdout);
}

const double kRate = 48000;

double power(const std::vector<float>& a) {
    double p = 0;
    for (std::size_t i = 0; i < a.size(); ++i) p += static_cast<double>(a[i]) * a[i];
    return a.empty() ? 0 : p / a.size();
}

// Noise for an SNR in 2.5 kHz against a burst of power p (as SpeedX's tests).
void addNoise(std::vector<float>& a, double p, double snrDb, unsigned seed) {
    std::mt19937 rng(seed);
    std::normal_distribution<double> g(0, std::sqrt(p * 24000.0 / (2500.0 * std::pow(10.0, snrDb / 10))));
    for (std::size_t i = 0; i < a.size(); ++i) a[i] += static_cast<float>(g(rng));
}

std::vector<std::uint8_t> bytes(std::size_t n, unsigned seed) {
    std::mt19937 rng(seed);
    std::vector<std::uint8_t> v(n);
    for (std::size_t i = 0; i < n; ++i) v[i] = static_cast<std::uint8_t>(rng());
    return v;
}

void feed(dec::SpeedxDecoder& d, const std::vector<float>& a, double rate) {
    const std::size_t block = static_cast<std::size_t>(rate * 0.02);
    for (std::size_t at = 0; at < a.size(); at += block) d.process(&a[at], std::min(block, a.size() - at), rate);
    d.finish();  // (the receiver runs on its own thread)
}

// A data burst's one codeword carrying slot 0 of a stream that holds `datagram` (Engine's format).
speedx::Codeword slotZero(const std::vector<std::uint8_t>& datagram) {
    speedx::Codeword cw;
    cw.sequence = 0;
    cw.data.push_back(0);  // the slot's number & 0xFF
    std::vector<std::uint8_t> slot;
    slot.push_back(static_cast<std::uint8_t>(datagram.size() >> 8));
    slot.push_back(static_cast<std::uint8_t>(datagram.size()));
    slot.insert(slot.end(), datagram.begin(), datagram.end());
    slot.resize(static_cast<std::size_t>(sxlink::kSlotBytes), 0);
    cw.data.insert(cw.data.end(), slot.begin(), slot.end());
    return cw;
}

// Complex baseband at the profile's rate -> the stick's IQ at `rate`, the station `offset` Hz above the centre.
std::vector<std::complex<float> > toStick(const speedx::IQ& z, double zr, double rate, double offset, double noise, unsigned seed) {
    dsp::detail::Resampler rs;
    rs.setup(zr, rate, zr * 0.45, zr * 0.5, 60);
    std::vector<float> re(z.size()), im(z.size());
    for (std::size_t i = 0; i < z.size(); ++i) re[i] = z[i].real(), im[i] = z[i].imag();
    std::vector<float> ore(rs.maxOutput(z.size()) + 1), oim(rs.maxOutput(z.size()) + 1);
    const std::size_t n = rs.process(&re[0], &im[0], z.size(), &ore[0], &oim[0]);
    std::vector<std::complex<float> > out(n);
    std::mt19937 rng(seed);
    std::normal_distribution<double> g(0, noise);
    for (std::size_t i = 0; i < n; ++i) {
        const double ph = 2 * 3.14159265358979323846 * offset * static_cast<double>(i) / rate;
        const std::complex<double> v = std::complex<double>(ore[i], oim[i]) * std::polar(1.0, ph);
        out[i] = std::complex<float>(static_cast<float>(v.real() + g(rng)), static_cast<float>(v.imag() + g(rng)));
    }
    return out;
}

}  // namespace

int main() {
    // ---------------------------------------------------------- profiles
    {
        dec::SpeedxDecoder d;
        check(d.profile() == std::string(speedx::hf2750().name), "default profile HF-2750", d.profile());
        check(dec::speedxProfiles().size() == 6 && dec::speedxProfileIsIq("sdr-25") && !dec::speedxProfileIsIq("fm-data"), "profile names, SDR ones are IQ");
        check(!d.setProfile("nope") && d.setProfile("sdr-50") && d.wantsIq() && d.setProfile("hf2750") && !d.wantsIq(), "setProfile: known names only; wantsIq follows");
        std::unique_ptr<dec::Decoder> made = dec::makeDecoder(dec::Kind::SpeedX);
        dec::Kind k;
        check(made && made->kind() == dec::Kind::SpeedX && dec::parseKind("speedx", k) && k == dec::Kind::SpeedX && std::string(dec::kindName(k)) == "SPEEDX",
              "Kind::SpeedX: made, named, parsed");
    }
    // --------------------------------------------- a whole conversation (HF-2750)
    std::vector<float> air;
    std::vector<std::vector<std::uint8_t> > sent01, sent10, gotAt1, gotAt0;
    std::vector<std::uint8_t> broadcast;
    std::vector<unsigned char> ui;
    double airPower = 0;
    {
        ui = dec::ax25UiFrame("N0CALL-1", "APRS", std::vector<std::string>(1, "WIDE1-1"), ">SpeedX link test");
        sent01.push_back(std::vector<std::uint8_t>(ui.begin(), ui.end()));
        sent01.push_back(bytes(300, 1));
        sent01.push_back(bytes(40, 2));
        sent10.push_back(bytes(150, 3));
        const std::string cq = "CQ CQ de N0CALL SpeedX";
        broadcast.assign(cq.begin(), cq.end());
        const dec::SpeedxConversation c = dec::speedxConversation("N0CALL", "N1CALL", sent01, sent10, broadcast, 15, 3);
        air = c.audio;
        gotAt1 = c.gotByB;
        gotAt0 = c.gotByA;
        // the bursts' power (for the noise): the loud samples only
        double p = 0;
        std::size_t n = 0;
        for (std::size_t i = 0; i < air.size(); ++i)
            if (std::fabs(air[i]) > 1e-4f) p += static_cast<double>(air[i]) * air[i], ++n;
        airPower = n ? p / n : 0;
        check(c.delivered, "SpeedX's two link engines talked: every datagram delivered between them",
              std::to_string(c.bursts) + " bursts, " + std::to_string(c.seconds) + " s");
    }
    std::vector<float> noisy = air;
    addNoise(noisy, airPower, 15, 9);
    {
        dec::SpeedxDecoder d;
        feed(d, noisy, kRate);
        std::vector<dec::SpeedxBurstInfo> b;
        std::vector<dec::SpeedxDatagram> g;
        d.takeBursts(b);
        d.takeDatagrams(g);
        std::string text;
        d.takeText(text);
        int calls = 0, accepts = 0, acks = 0, data = 0, floorShorts = 0;
        for (std::size_t i = 0; i < b.size(); ++i) {
            if (b[i].what.find("CALL from N0CALL") != std::string::npos) ++calls;
            if (b[i].what.find("ACCEPT from N1CALL") != std::string::npos) ++accepts;
            if (b[i].kind == 1 && b[i].isShort && b[i].shortOk) ++acks;
            if (b[i].kind == 0 && !b[i].isShort) ++data;
            if (b[i].floor && b[i].isShort) ++floorShorts;
        }
        // (the CALL goes at a floor level; SpeedX answers a CALL heard well at a faster level, here an OFDM short burst)
        check(calls >= 1 && accepts >= 1 && floorShorts >= 1, "15 dB: CALL from N0CALL (a floor short burst) and ACCEPT from N1CALL",
              std::to_string(calls) + " calls, " + std::to_string(accepts) + " accepts");
        check(data >= 2 && acks >= 2, "15 dB: data bursts and their ACKs", std::to_string(data) + " data, " + std::to_string(acks) + " ACKs");
        std::vector<std::vector<std::uint8_t> > to1, to0;
        bool bc = false, ax = false;
        for (std::size_t i = 0; i < g.size(); ++i) {
            if (g[i].broadcast) bc = bc || g[i].bytes == broadcast;
            else if (d.stationName(g[i].destination) == "N1CALL") to1.push_back(g[i].bytes);
            else if (d.stationName(g[i].destination) == "N0CALL") to0.push_back(g[i].bytes);
            if (g[i].ax25 && g[i].text.find("N0CALL-1>APRS,WIDE1-1:") != std::string::npos) ax = true;
        }
        check(to1 == sent01, "15 dB: N0CALL's three datagrams to N1CALL, whole and in order", std::to_string(to1.size()) + " datagrams");
        check(to0 == sent10, "15 dB: N1CALL's datagram to N0CALL");
        check(bc, "15 dB: the broadcast");
        check(ax, "15 dB: the AX.25 UI frame read as AX.25 (its monitor line)", text.substr(0, 1500));
        check(text.find("N0CALL>N1CALL") != std::string::npos && text.find("CALL from N0CALL") != std::string::npos, "text: bursts named by callsign");
        check(d.status().info.find("N0CALL") != std::string::npos, "status: the stations", d.status().info);
    }
    // the same on the caller's thread (setThreaded(false)): the same datagrams
    {
        dec::SpeedxDecoder d;
        d.setThreaded(false);
        feed(d, noisy, kRate);
        std::vector<dec::SpeedxDatagram> g;
        d.takeDatagrams(g);
        check(g.size() == sent01.size() + sent10.size() + 1, "not threaded: the same five datagrams", std::to_string(g.size()));
    }
    // the same at 44.1 kHz (the decoder resamples to 48 kHz)
    {
        dsp::detail::Resampler rs;
        rs.setup(kRate, 44100, 3000, 22050, 60);
        std::vector<float> a(rs.maxOutput(noisy.size()) + 1);
        a.resize(rs.process(&noisy[0], 0, noisy.size(), &a[0], 0));
        dec::SpeedxDecoder d;
        feed(d, a, 44100);
        std::vector<dec::SpeedxDatagram> g;
        d.takeDatagrams(g);
        std::size_t to1 = 0;
        for (std::size_t i = 0; i < g.size(); ++i) to1 += !g[i].broadcast && d.stationName(g[i].destination) == "N1CALL" ? 1 : 0;
        check(to1 == sent01.size(), "44.1 kHz: the datagrams too", std::to_string(to1));
    }
    // ------------------------------------------------------------- FM data
    {
        speedx::Modulator m(speedx::fmData());
        speedx::Header h;
        h.level = 8;
        h.source = speedx::stationHash("N2CALL");
        h.destination = speedx::stationHash("N3CALL");
        h.flags = sxlink::kData;
        const std::vector<std::uint8_t> dgram = bytes(64, 11);
        std::vector<speedx::Codeword> cws(1, slotZero(dgram));
        h.codewords = 1;
        speedx::Audio a;
        std::string err;
        const bool made = m.burst(h, cws, a, err);
        std::vector<float> audio(static_cast<std::size_t>(kRate), 0.0f);
        audio.insert(audio.end(), a.begin(), a.end());
        audio.resize(audio.size() + static_cast<std::size_t>(kRate), 0.0f);
        addNoise(audio, power(a), 20, 12);
        dec::SpeedxDecoder d;
        d.setProfile("fm-data");
        feed(d, audio, kRate);
        std::vector<dec::SpeedxBurstInfo> b;
        std::vector<dec::SpeedxDatagram> g;
        d.takeBursts(b);
        d.takeDatagrams(g);
        check(made && b.size() == 1 && b[0].headerOk && b[0].level == 8 && b[0].source == h.source && b[0].codewordsOk == 1,
              "FM data: the burst, level 8, its source", err + " " + std::to_string(b.size()));
        check(g.size() == 1 && g[0].bytes == dgram, "FM data: the datagram (slot 0 starts the stream)");
    }
    // ------------------------------------------------------- SDR profiles: IQ
    {
        const char* names[2] = {"sdr-25", "sdr-100"};
        const double rates[2] = {2.4e6, 2.0e6};
        for (int k = 0; k < 2; ++k) {
            const speedx::Profile& p = *speedx::profileNamed(names[k]);
            speedx::Modulator m(p);
            speedx::Header h;
            h.level = 6;
            h.source = speedx::stationHash("N4CALL");
            h.destination = speedx::stationHash("N5CALL");
            h.flags = sxlink::kData;
            h.codewords = 1;
            const std::vector<std::uint8_t> dgram = bytes(90, 20 + k);
            speedx::IQ z, s;
            std::string err;
            bool ok = m.burstIQ(h, std::vector<speedx::Codeword>(1, slotZero(dgram)), z, err);
            speedx::Header ha = h;
            ha.source = h.destination;
            ha.destination = h.source;
            ha.flags = sxlink::kAck;
            ha.level = 2;
            ha.codewords = 0;
            ok = ok && m.shortBurstIQ(ha, sxlink::encodeAck(1, 0, 18.5), s, err);
            speedx::IQ all(static_cast<std::size_t>(0.5 * p.rate));
            all.insert(all.end(), z.begin(), z.end());
            all.resize(all.size() + static_cast<std::size_t>(0.4 * p.rate));
            all.insert(all.end(), s.begin(), s.end());
            all.resize(all.size() + static_cast<std::size_t>(1.0 * p.rate));
            const double dial = 433.5e6, centre = dial - 200e3;
            const std::vector<std::complex<float> > iq = toStick(all, p.rate, rates[k], dial - centre, 0.01, 30 + k);
            dec::SpeedxDecoder d;
            d.setProfile(names[k]);
            const std::size_t block = static_cast<std::size_t>(rates[k] * 0.02);
            for (std::size_t at = 0; at < iq.size(); at += block) d.processIq(&iq[at], std::min(block, iq.size() - at), rates[k], centre, dial);
            d.finish();
            std::vector<dec::SpeedxBurstInfo> b;
            std::vector<dec::SpeedxDatagram> g;
            d.takeBursts(b);
            d.takeDatagrams(g);
            const bool data = b.size() >= 1 && b[0].headerOk && b[0].kind == 0 && b[0].codewordsOk == 1;
            const bool ack = b.size() == 2 && b[1].isShort && b[1].shortOk && b[1].what.find("next slot 1") != std::string::npos;
            check(ok && data && ack, std::string(names[k]) + " as the stick's IQ at " + std::to_string(rates[k] / 1e6).substr(0, 3) + " MS/s, 200 kHz from the centre: the data burst and the ACK",
                  err + " " + std::to_string(b.size()) + " bursts" + (b.empty() ? "" : " SNR " + std::to_string(b[0].snrDb)));
            check(g.size() == 1 && g[0].bytes == dgram, std::string(names[k]) + ": the datagram");
        }
    }
    // ------------------------------------------------- noise and hostile input
    {
        std::vector<float> n(static_cast<std::size_t>(20 * kRate), 0.0f);
        addNoise(n, 0.02, 0, 77);
        dec::SpeedxDecoder d;
        feed(d, n, kRate);
        std::vector<dec::SpeedxBurstInfo> b;
        d.takeBursts(b);
        int headers = 0;
        for (std::size_t i = 0; i < b.size(); ++i) headers += b[i].headerOk ? 1 : 0;
        check(headers == 0, "20 s of noise: no burst", std::to_string(b.size()) + " reported");
        std::vector<float> bad(48000, std::numeric_limits<float>::quiet_NaN());
        for (std::size_t i = 0; i < bad.size(); i += 3) bad[i] = std::numeric_limits<float>::infinity();
        d.process(&bad[0], bad.size(), 48000);
        d.process(&bad[0], bad.size(), 1e300);
        d.process(&bad[0], bad.size(), -5);
        std::vector<std::complex<float> > biq(100000, std::complex<float>(std::numeric_limits<float>::quiet_NaN(), 1e38f));
        d.setProfile("sdr-25");
        d.processIq(&biq[0], biq.size(), 2.4e6, 433e6, 433.2e6);
        d.processIq(&biq[0], biq.size(), std::numeric_limits<double>::infinity(), 0, 0);
        d.finish();
        d.setProfile("hf2750");
        feed(d, noisy, kRate);
        std::vector<dec::SpeedxDatagram> g;
        d.takeDatagrams(g);
        check(g.size() >= sent01.size(), "NaN, Inf and absurd rates do no harm: the conversation still decodes after them");
        d.reset();
        check(d.burstCount() == 0 && d.stations().empty() && d.profile() == std::string(speedx::hf2750().name), "reset: forgets what was heard, keeps the profile");
    }
    std::printf("%d checks, %d failed\n", g_checks, g_failures);
    return g_failures ? 1 : 0;
}
