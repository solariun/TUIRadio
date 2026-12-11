// ============================================================================
//  TUIRadio - a terminal software-defined radio receiver, in C++11.
//  SPDX-License-Identifier: GPL-3.0-or-later
// ----------------------------------------------------------------------------
//  File:   tests/test_datvtv.cpp
//
//  DATV end to end (spec D55, §6l): a multiplex of two TV services (the
//  H.264 test card, as ISDB-T's demo sends it) muxed, modulated as DVB-S2
//  and as DVB-S, a little noise, into dec::DatvDecoder at the rate the
//  program would hand it (2.4 MS/s, Auto): it locks, names both services,
//  shows the picture, steps to the other service, and says what it receives
//  in the TV panel's rows.  Also: the input it asks for, Auto and set.
// ============================================================================
#include <chrono>
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <map>
#include <random>
#include <string>
#include <thread>
#include <vector>

#include "decoders/DatvTv.h"
#include "dtv/DatvTx.h"
#include "dtv/H264.h"
#include "dtv/IsdbtDemo.h"
#include "dtv/Ts.h"

namespace {

int g_checks = 0, g_failures = 0;
void check(bool ok, const std::string& what, const std::string& detail = std::string()) {
    ++g_checks;
    if (!ok) ++g_failures;
    std::printf("%s  %s%s%s\n", ok ? "PASS" : "FAIL", what.c_str(), detail.empty() ? "" : "  -- ", detail.c_str());
}

typedef std::complex<float> Cf;
const double kInputRate = dec::kDatvAutoRate;  // what Auto asks the program for
const std::size_t kBlock = 16384;          // the decoder's block (as the program sends it)
const double kSeconds = 20;                // of signal at most per case
const double kFps = 10;                    // the test card's pictures a second
const long long kPtsPerSecond = 90000;
const long long kPtsStart = 900000;
const long long kPtsPerFrame = 9000;   // 10 pictures a second
const std::uint16_t kTsid = 0x0101, kPmtPid[2] = {0x0100, 0x0110}, kVideoPid[2] = {0x0101, 0x0111};
const std::uint16_t kSid[2] = {1, 2};
const char* const kNames[2] = {"GB3TV Repeater", "Second Camera"};
const float kNoise = 0.02f;                // per I and Q (Es/N0 about 31 dB)
const unsigned kSeed = 1234;

// The multiplex's tables (PAT, PMT x 2, SDT, NIT, TDT).
void tables(dtv::TsMux& mux, long long unixNow, std::vector<std::uint8_t>& ts) {
    std::vector<std::pair<std::uint16_t, std::uint16_t> > progs;
    progs.push_back(std::make_pair(std::uint16_t(0), std::uint16_t(0x10)));
    for (int i = 0; i < 2; ++i) progs.push_back(std::make_pair(kSid[i], kPmtPid[i]));
    mux.putSection(0x0000, dtv::TsMux::pat(kTsid, progs), ts);
    std::vector<dtv::TsMux::SdtEntry> sv(2);
    for (int i = 0; i < 2; ++i) {
        std::vector<dtv::EsInfo> streams(1);
        streams[0].pid = kVideoPid[i];
        streams[0].type = dtv::StreamH264;
        mux.putSection(kPmtPid[i], dtv::TsMux::pmt(kSid[i], kVideoPid[i], streams), ts);
        sv[static_cast<std::size_t>(i)].id = kSid[i];
        sv[static_cast<std::size_t>(i)].type = 0x01;
        sv[static_cast<std::size_t>(i)].provider = "Test";
        sv[static_cast<std::size_t>(i)].name = kNames[i];
    }
    mux.putSection(0x0011, dtv::TsMux::sdt(kTsid, kTsid, sv), ts);
    mux.putSection(0x0010, dtv::TsMux::nit(kTsid, "DATV test"), ts);
    mux.putSection(0x0014, dtv::TsMux::tdt(unixNow), ts);
}

struct Result {
    bool locked = false;
    std::vector<dec::Service> services;
    int pictures = 0, width = 0, height = 0;
    dec::TvInfo tv;
    dec::Status status;
    bool switched = false;
    int picturesAfterSwitch = 0;
    double signalSeconds = 0, decodeSeconds = 0;
};

// Sends the multiplex through the standard given and decodes it.
Result run(const dtv::datv::DatvTxConfig& cfg) {
    Result r;
    dtv::datv::DatvTx tx(cfg);
    if (!tx.valid()) return r;
    dec::DatvDecoder d;
    d.setWorkers(1);
    dtv::TsMux mux;
    dtv::TestCardEncoder card[2];
    std::mt19937 rng(kSeed);
    std::normal_distribution<float> noise(0.0f, kNoise);
    const long long unixNow = 1765000000LL;
    long long picture = 0;
    double nextTables = 0;
    std::vector<std::uint8_t> ts, es;
    std::vector<Cf> iq;
    dec::Decoder::VideoFrame f;
    double t = 0;
    const double blockSeconds = kBlock / kInputRate;
    while (t < kSeconds) {
        ts.clear();
        if (t >= nextTables) {
            tables(mux, unixNow + static_cast<long long>(t), ts);
            nextTables += 0.5;
        }
        // Pictures for both services, ahead of their time as the demo does.
        while (picture / kFps <= t + 0.5) {
            for (int i = 0; i < 2; ++i) {
                es.clear();
                card[i].picture(picture, 43200 + picture / static_cast<long long>(kFps), es);
                const long long pts = kPtsStart + picture * static_cast<long long>(kPtsPerSecond / kFps);
                mux.putPes(kVideoPid[i], 0xe0, &es[0], es.size(), pts, pts, (pts - kPtsPerSecond / 2) * 300, ts);
            }
            ++picture;
        }
        if (!ts.empty()) tx.push(&ts[0], ts.size());
        iq.clear();
        tx.generate(kBlock, iq);
        for (std::size_t i = 0; i < iq.size(); ++i) iq[i] += Cf(noise(rng), noise(rng));
        const std::chrono::steady_clock::time_point d0 = std::chrono::steady_clock::now();
        d.processIq(&iq[0], iq.size(), kInputRate, 0, 0);
        r.decodeSeconds += std::chrono::duration<double>(std::chrono::steady_clock::now() - d0).count();
        t += blockSeconds;
        r.signalSeconds = t;
        while (d.takeVideoFrame(f, 0)) {
            ++(r.switched ? r.picturesAfterSwitch : r.pictures);
            r.width = f.width;
            r.height = f.height;
        }
        const dec::Status st = d.status();
        if (st.locked) r.locked = true;
        if (!r.switched && r.pictures >= 3) {
            r.services = d.services();
            r.tv = d.tv();
            r.status = st;
            if (r.services.size() == 2) {
                r.switched = d.selectService(kSid[1]);
                std::printf("      (first pictures, Space at %.1f s of signal)\n", t);
            }
        }
        if (r.switched && r.picturesAfterSwitch >= 3) {
            std::printf("      (the second service's pictures by %.1f s)\n", t);
            break;
        }
        std::this_thread::sleep_for(std::chrono::milliseconds(1));  // (the picture's thread)
    }
    return r;
}

void checkCase(const char* name, const dtv::datv::DatvTxConfig& cfg, const char* standard) {
    const std::chrono::steady_clock::time_point began = std::chrono::steady_clock::now();
    Result r = run(cfg);
    const double took = std::chrono::duration<double>(std::chrono::steady_clock::now() - began).count();
    const std::string n(name);
    check(r.locked, n + ": locked", r.status.info);
    check(r.services.size() == 2 && r.services[0].video && r.services[1].video, n + ": both services, each with a picture",
          std::to_string(r.services.size()));
    if (r.services.size() == 2)
        check((r.services[0].label == kNames[0] && r.services[1].label == kNames[1]) ||
                  (r.services[0].label.find(kNames[0]) != std::string::npos && r.services[1].label.find(kNames[1]) != std::string::npos),
              n + ": named from the SDT", r.services[0].label + " / " + r.services[1].label);
    check(r.pictures >= 3 && r.width == dtv::TestCardEncoder::kWidth && r.height == dtv::TestCardEncoder::kHeight,
          n + ": the test card's pictures (320 x 240)", std::to_string(r.pictures) + " at " + std::to_string(r.width) + "x" + std::to_string(r.height));
    check(r.tv.standard == "DATV" && r.tv.serviceId == kSid[0] && r.tv.serviceName == kNames[0] && r.tv.lcn < 0,
          n + ": the TV info: the first service shown, no LCN (the badge numbers it by position)", r.tv.serviceName);
    bool row = false;
    for (std::size_t i = 0; i < r.tv.signal.size(); ++i) row = row || r.tv.signal[i].second.find(standard) != std::string::npos;
    check(row, n + ": the panel's rows name the standard", standard);
    const bool s2 = std::string(standard) == "DVB-S2";
    check(r.status.mode.find(standard) != std::string::npos && (s2 || r.status.mode.find("DVB-S2") == std::string::npos),
          n + ": the status line names it (and not the other)", r.status.mode);
    check(r.switched && r.picturesAfterSwitch >= 3, n + ": the second service chosen (Space): its pictures", std::to_string(r.picturesAfterSwitch));
    std::printf("      (%s: %.1f s of signal; the decoder took %.2f s of it: %.1fx real time at %.1f MS/s; the whole test %.1f s)\n",
                name, r.signalSeconds, r.decodeSeconds, r.decodeSeconds > 0 ? r.signalSeconds / r.decodeSeconds : 0, kInputRate / 1e6, took);
}


// A High profile, CABAC clip (x264 as a Portsdown-style encoder sends: no B
// pictures) cut into access units: the parameter sets and SEI go with the
// picture after them.
std::vector<std::vector<std::uint8_t> > accessUnits(const std::vector<std::uint8_t>& es) {
    std::vector<std::size_t> starts, headers;  // each NAL's first byte (its start code's), and its header byte
    for (std::size_t i = 0; i + 3 < es.size(); ++i)
        if (es[i] == 0 && es[i + 1] == 0 && es[i + 2] == 1) {
            starts.push_back(i > 0 && es[i - 1] == 0 ? i - 1 : i);
            headers.push_back(i + 3);
        }
    std::vector<std::vector<std::uint8_t> > out;
    std::vector<std::uint8_t> cur;
    for (std::size_t k = 0; k < starts.size(); ++k) {
        const std::size_t a = starts[k], b = k + 1 < starts.size() ? starts[k + 1] : es.size();
        const int type = es[headers[k]] & 0x1f;
        cur.insert(cur.end(), es.begin() + static_cast<std::ptrdiff_t>(a), es.begin() + static_cast<std::ptrdiff_t>(b));
        if (type == 1 || type == 5) {  // (one slice a picture in this clip)
            out.push_back(cur);
            cur.clear();
        }
    }
    return out;
}

// The clip through DVB-S2 into the decoder: the pictures it shows, each
// compared with the same picture from the H.264 decoder alone.
void checkHighProfileClip() {
    std::FILE* f = std::fopen("tests/data/dtv/h264_datv.264", "rb");
    std::vector<std::uint8_t> es;
    if (f) {
        unsigned char b[4096];
        std::size_t n;
        while ((n = std::fread(b, 1, sizeof b, f)) > 0) es.insert(es.end(), b, b + n);
        std::fclose(f);
    }
    const std::vector<std::vector<std::uint8_t> > aus = accessUnits(es);
    // The reference: the decoder alone, RGB by PTS.
    std::map<long long, std::vector<std::uint8_t> > want;
    {
        dtv::h264::Decoder h;
        for (std::size_t i = 0; i < aus.size(); ++i) h.decode(&aus[i][0], aus[i].size(), kPtsStart + static_cast<long long>(i) * kPtsPerFrame);
        h.flush();
        dtv::h264::Picture p;
        while (h.takePicture(p)) dtv::h264::toRgb(p, want[p.pts]);
    }
    dtv::datv::DatvTxConfig c;
    c.standard = dtv::datv::Standard::DvbS2;
    c.symbolRate = 333e3;
    c.sampleRate = kInputRate;
    c.modcod = 4;  // QPSK 1/2
    c.pilots = true;
    dtv::datv::DatvTx tx(c);
    dec::DatvDecoder d;
    d.setWorkers(1);
    dtv::TsMux mux;
    std::mt19937 rng(kSeed);
    std::normal_distribution<float> noise(0.0f, kNoise);
    std::vector<std::uint8_t> ts;
    std::vector<Cf> iq;
    dec::Decoder::VideoFrame fr;
    int shown = 0, same = 0;
    std::size_t next = 0;
    double nextTables = 0;
    // (sent over and over, as an encoder never stops: the clip starts with an IDR)
    for (double t = 0; t < kSeconds && shown < static_cast<int>(aus.size()); t += kBlock / kInputRate) {
        ts.clear();
        if (t >= nextTables) {
            tables(mux, 1765000000LL, ts);
            nextTables += 0.5;
        }
        while (!aus.empty() && next / kFps <= t + 0.5) {
            const long long pts = kPtsStart + static_cast<long long>(next) * kPtsPerFrame;
            const std::vector<std::uint8_t>& au = aus[next % aus.size()];
            mux.putPes(kVideoPid[0], 0xe0, &au[0], au.size(), pts, pts, (pts - kPtsPerSecond / 2) * 300, ts);
            ++next;
        }
        if (!ts.empty()) tx.push(&ts[0], ts.size());
        iq.clear();
        tx.generate(kBlock, iq);
        for (std::size_t i = 0; i < iq.size(); ++i) iq[i] += Cf(noise(rng), noise(rng));
        d.processIq(&iq[0], iq.size(), kInputRate, 0, 0);
        while (d.takeVideoFrame(fr, 0)) {
            ++shown;
            const long long inClip = aus.empty() ? 0 : ((fr.pts - kPtsStart) / kPtsPerFrame) % static_cast<long long>(aus.size());
            std::map<long long, std::vector<std::uint8_t> >::const_iterator w = want.find(kPtsStart + inClip * kPtsPerFrame);
            same += w != want.end() && fr.width == dtv::TestCardEncoder::kWidth &&
                    std::vector<std::uint8_t>(fr.rgb.begin(), fr.rgb.end()) == w->second;
        }
        std::this_thread::sleep_for(std::chrono::milliseconds(1));
    }
    if (std::getenv("DATV_LOG")) {
        std::string tx2;
        d.takeText(tx2);
        std::printf("status: %s / %s\n%s", d.status().mode.c_str(), d.status().info.c_str(), tx2.c_str());
    }
    check(aus.size() == 20 && want.size() == 20, "the High profile CABAC clip: 20 pictures, decoded alone",
          std::to_string(aus.size()) + " / " + std::to_string(want.size()));
    check(shown >= 15 && same == shown, "High profile CABAC through DVB-S2 (P49): the pictures shown, each the decoder's own",
          std::to_string(same) + " of " + std::to_string(shown) + " shown");
}
}  // namespace

int main() {
    using namespace dtv::datv;
    // ---- the input DATV asks for
    {
        const dec::InputSpec a = dec::datvInput(437e6, 0);
        check(a.iq && std::fabs(a.bandwidthHz - 1.5e6 * dec::kDatvRollOffBand) < 1 && std::fabs(a.rate - 4.8e6) < 1 &&
                  a.bandwidthHz * dec::kInputGuard <= 2.4e6 && a.rate >= 2.2 * dec::kDatvAutoTopRate,
              "input: Auto asks 2.03 MHz (1.5 MS/s) at 4.8 MS/s; a 2.4 MS/s RTL-SDR qualifies; 3.2 samples a symbol");
        const dec::InputSpec b = dec::datvInput(437e6, 2e6);
        check(std::fabs(b.bandwidthHz - 2e6 * dec::kDatvRollOffBand) < 1 && b.rate >= b.bandwidthHz * dec::kInputGuard,
              "input: 2 MS/s set asks its 2.7 MHz at a rate that holds it", std::to_string(b.rate));
        const dec::InputSpec c = dec::datvInput(437e6, 125e3);
        check(c.rate < a.rate && c.rate >= c.bandwidthHz * dec::kInputGuard, "input: 125 kS/s set asks less", std::to_string(c.rate));
        dec::DatvDecoder d;
        d.setSymbolRate(333e3);
        check(std::fabs(d.input(437e6).bandwidthHz - 333e3 * dec::kDatvRollOffBand) < 1 && d.symbolRateSetting() == 333e3,
              "input: the decoder's own input follows its setting");
        d.setSymbolRate(-5);
        check(d.symbolRateSetting() == 0, "a nonsense rate is Auto");
        std::unique_ptr<dec::Decoder> made = dec::makeDecoder(dec::Kind::Datv);
        dec::Kind k;
        check(made && made->kind() == dec::Kind::Datv && dec::parseKind("dvb-s2", k) && k == dec::Kind::Datv && dec::isTvKind(k),
              "made by its kind; --decoder dvb-s2 is DATV; a TV decoder");
    }
    // ---- a receiver's own band shape: noise with a hump in it (a HackRF fed
    // directly shows a 3.3 MHz one).  Live, trying 2 MS/s DVB-S on such a
    // hump ran at a third of real time: now Auto never tries above what its
    // channel holds, a hump wider than that is not tried at all, and DVB-S's
    // search rests between attempts (kSearchShare).
    {
        const double humpSeconds = 8;
        std::mt19937 rng(9);
        std::normal_distribution<float> nd(0.0f, 1.0f);
        Cf prev;
        // (two taps: a hump about 2.4 MHz wide at 4.8 MS/s)
        std::vector<Cf> hump(static_cast<std::size_t>(humpSeconds * kInputRate));
        for (std::size_t i = 0; i < hump.size(); ++i) {
            const Cf v(nd(rng), nd(rng));
            hump[i] = v + prev + Cf(0.15f * nd(rng), 0.15f * nd(rng));
            prev = v;
        }
        // The decoder (Auto) tries it (it could be a 1.5 MS/s signal) and keeps up.
        dec::DatvDecoder d;
        d.setWorkers(1);
        double took = 0;
        std::string text;
        for (std::size_t at = 0; at + kBlock <= hump.size(); at += kBlock) {
            const std::chrono::steady_clock::time_point d0 = std::chrono::steady_clock::now();
            d.processIq(&hump[at], kBlock, kInputRate, 0, 0);
            took += std::chrono::duration<double>(std::chrono::steady_clock::now() - d0).count();
            d.takeText(text);
        }
        check(took < humpSeconds && text.find("locked") == std::string::npos,
              "noise with a hump, Auto: searched faster than real time, never locked", std::to_string(humpSeconds / took) + "x real time");
        // A ceiling below what the hump could be: not tried at all.
        dtv::datv::DatvRx rx;
        rx.setSampleRate(kInputRate);
        rx.setMaxSymbolRate(1e6);
        rx.setWorkers(1);
        for (std::size_t at = 0; at + kBlock <= hump.size(); at += kBlock) rx.process(&hump[at], kBlock);
        std::vector<std::string> lines;
        rx.takeLog(lines);
        bool notTried = false, tried = false;
        for (std::size_t i = 0; i < lines.size(); ++i) {
            notTried = notTried || lines[i].find("not tried") != std::string::npos;
            tried = tried || lines[i].find("a signal") != std::string::npos;
        }
        check(notTried && !tried && rx.status().why.find("hump") != std::string::npos,
              "a hump wider than the ceiling (1 MS/s x 1.75): never tried", rx.status().why);
    }
    // ---- DVB-S2, QPSK 3/4, 1 MS/s
    {
        DatvTxConfig c;
        c.standard = Standard::DvbS2;
        c.symbolRate = 1e6;
        c.sampleRate = kInputRate;
        c.modcod = 7;  // QPSK 3/4
        c.pilots = true;
        checkCase("DVB-S2 QPSK 3/4 1 MS/s", c, "DVB-S2");
    }
    // ---- DVB-S2 QPSK 4/5 1.5 MS/s, as QO-100's beacon: on Auto
    {
        DatvTxConfig c;
        c.standard = Standard::DvbS2;
        c.symbolRate = 1.5e6;
        c.sampleRate = kInputRate;
        c.modcod = 8;  // QPSK 4/5
        c.pilots = true;
        checkCase("DVB-S2 QPSK 4/5 1.5 MS/s", c, "DVB-S2");
    }
    // ---- DVB-S, 3/4, 500 kS/s
    {
        DatvTxConfig c;
        c.standard = Standard::DvbS;
        c.symbolRate = 500e3;
        c.sampleRate = kInputRate;
        c.dvbsRate = dtv::CodeRate::R3_4;
        checkCase("DVB-S 3/4 500 kS/s", c, "DVB-S");
    }
    checkHighProfileClip();
    std::printf("\n%d checks, %d failed\n", g_checks, g_failures);
    return g_failures ? 1 : 0;
}
