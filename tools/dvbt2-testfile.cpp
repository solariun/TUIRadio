// ============================================================================
//  TUIRadio - a terminal software-defined radio receiver, in C++11.
//  SPDX-License-Identifier: GPL-3.0-or-later
// ----------------------------------------------------------------------------
//  File:   tools/dvbt2-testfile.cpp
//  Layer:  Developer tool (not part of the receiver)
//
//  What this file does
//  -------------------
//  Writes a DVB-T2 multiplex as a raw IQ file (unsigned 8-bit, 64/7 MS/s),
//  to try the DVB-T2 decoder with no antenna, HackRF or network:
//
//    bin/dvbt2-testfile [OUT.cu8 [SECONDS [DATA_DIR]]]
//    bin/tuiradio --file OUT.cu8 --center 570M -f 570M -r 9.142857 --decoder dvbt2
//
//  Defaults: dvbt2-test-570M.cu8, 20 s (about 18 MB a second), the sound
//  from tests/data/dtv.  The multiplex ("Digitenne (test)", channel 33):
//    LCN 1   NPO 1          TV (HEVC named, no picture), HE-AAC v2 music
//    LCN 2   Radio Test     radio, AAC-LC
//    LCN 42  Betaal Radio   radio, scrambled: listed as encrypted, no sound
//  with the programme guide (now / next, from the hour the file is made),
//  the network name and the clock (TOT, +1 h).  8K FFT, guard 1/8, PP7,
//  one PLP of 64QAM 2/3: lighter than Digitenne's 32K 256QAM 3/5, so it
//  decodes in real time on a laptop.  30 dB of noise.  A whole number of T2
//  frames, so the file loops without a break in the signal (the transport
//  stream restarts: the decoder takes that as a lost packet).
//
//  How it fits in
//  --------------
//  dtv::t2::Dvbt2Tx (the test modulator) and dtv::TsMux (src/dtv), as
//  test_dtv's DVB-T2 end-to-end test:
//    make tools    (bin/dvbt2-testfile)
//
//  Exit status: 0 = written, 1 = bad arguments, missing data or a write error.
// ============================================================================
#include <algorithm>
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <ctime>
#include <random>
#include <string>
#include <utility>
#include <vector>

#include "dtv/Dvbt2Tx.h"
#include "dtv/Ts.h"

namespace {

using namespace dtv;
using namespace dtv::t2;

typedef std::vector<std::uint8_t> Bytes;

bool readFile(const std::string& path, Bytes& out) {
    FILE* f = std::fopen(path.c_str(), "rb");
    if (!f) return false;
    std::uint8_t b[65536];
    std::size_t n;
    while ((n = std::fread(b, 1, sizeof b, f)) > 0) out.insert(out.end(), b, b + n);
    std::fclose(f);
    return true;
}

// LOAS frames (sync 0x2b7, 13-bit length): one access unit each.
std::vector<Bytes> loasFrames(const Bytes& d) {
    std::vector<Bytes> out;
    for (std::size_t i = 0; i + 3 <= d.size();) {
        const std::size_t len = 3 + static_cast<std::size_t>((d[i + 1] & 0x1f) << 8 | d[i + 2]);
        if (i + len > d.size()) break;
        out.push_back(Bytes(d.begin() + static_cast<std::ptrdiff_t>(i), d.begin() + static_cast<std::ptrdiff_t>(i + len)));
        i += len;
    }
    return out;
}

void put8(Bytes& b, unsigned x) { b.push_back(static_cast<std::uint8_t>(x)); }

// NIT with the network name and the logical channel numbers (descriptor 0x83).
Bytes nit(const std::string& name, std::uint16_t tsid, std::uint16_t onid, const std::vector<std::pair<int, int> >& lcns) {
    Bytes b;
    put8(b, 0xf0);
    put8(b, static_cast<unsigned>(2 + name.size()));
    put8(b, 0x40);
    put8(b, static_cast<unsigned>(name.size()));
    b.insert(b.end(), name.begin(), name.end());
    Bytes d;
    put8(d, 0x83);
    put8(d, static_cast<unsigned>(4 * lcns.size()));
    for (std::size_t i = 0; i < lcns.size(); ++i) {
        put8(d, static_cast<unsigned>(lcns[i].first) >> 8);
        put8(d, static_cast<unsigned>(lcns[i].first));
        put8(d, 0xfc | ((static_cast<unsigned>(lcns[i].second) >> 8) & 3));
        put8(d, static_cast<unsigned>(lcns[i].second));
    }
    const std::size_t loop = 6 + d.size();
    put8(b, 0xf0 | static_cast<unsigned>(loop >> 8));
    put8(b, static_cast<unsigned>(loop));
    put8(b, tsid >> 8u);
    put8(b, tsid);
    put8(b, onid >> 8u);
    put8(b, onid);
    put8(b, 0xf0 | static_cast<unsigned>(d.size() >> 8));
    put8(b, static_cast<unsigned>(d.size()));
    b.insert(b.end(), d.begin(), d.end());
    return TsMux::section(0x40, 0x3001, 0, 0, 0, b);
}

EsInfo stream(std::uint16_t pid, std::uint8_t type, const char* language) {
    EsInfo e;
    e.pid = pid;
    e.type = type;
    e.language = language;
    return e;
}

}  // namespace

int main(int argc, char** argv) {
    const std::string out = argc > 1 ? argv[1] : "dvbt2-test-570M.cu8";
    const double seconds = argc > 2 ? std::atof(argv[2]) : 20.0;
    const std::string data = argc > 3 ? argv[3] : "tests/data/dtv";
    if (!(seconds > 0 && seconds <= 3600) || (argc > 1 && std::string(argv[1]).compare(0, 1, "-") == 0)) {
        std::fprintf(stderr, "usage: dvbt2-testfile [OUT.cu8 [SECONDS (default 20) [DATA_DIR (default tests/data/dtv)]]]\n");
        return 1;
    }
    Bytes he, lc;
    if (!readFile(data + "/aac_hev2.latm", he) || !readFile(data + "/aac_lc.latm", lc)) {
        std::fprintf(stderr, "dvbt2-testfile: %s/aac_hev2.latm and aac_lc.latm not found (run from the TUIRadio folder)\n",
                     data.c_str());
        return 1;
    }
    const std::vector<Bytes> fHe = loasFrames(he), fLc = loasFrames(lc);
    if (fHe.empty() || fLc.empty()) {
        std::fprintf(stderr, "dvbt2-testfile: no LOAS frames in %s\n", data.c_str());
        return 1;
    }

    TxConfig c;
    c.shape.fft = 8192;
    c.shape.guard = G1_8;
    c.shape.pp = 7;
    c.shape.dataSymbols = 30;
    TxPlp plp;
    plp.mod = Qam64;
    plp.rate = CodeRate::R2_3;
    plp.blocks = 10;
    plp.tiBlocks = 2;
    c.plps.push_back(plp);
    Dvbt2Tx tx(c);
    if (!tx.valid()) {
        std::fprintf(stderr, "dvbt2-testfile: %s\n", tx.why().c_str());
        return 1;
    }
    const double fs = 64e6 / 7;
    const double frameSec = (2048 + static_cast<double>(tx.shape().symbols()) * tx.shape().symbolSamples()) / fs;
    const int frames = static_cast<int>(std::ceil(seconds / frameSec));

    const std::uint16_t tsid = 0x0906, onid = 0x2210;
    const std::uint16_t pmt1 = 0x1000, pmt2 = 0x1001, pmt3 = 0x1002;
    const std::uint16_t video1 = 0x100, audio1 = 0x101, audio2 = 0x111, audio3 = 0x201;
    const long long made = static_cast<long long>(std::time(0));
    Event now, next;
    now.valid = next.valid = true;
    now.id = 1;
    now.start = made / 3600 * 3600;
    now.duration = 3600;
    now.name = "NOS Journaal";
    now.text = "Het nieuws van de dag (a TUIRadio test signal)";
    next.id = 2;
    next.start = now.start + 3600;
    next.duration = 1800;
    next.name = "Nieuwsuur";
    Event radioNow = now, radioNext = next;
    radioNow.name = "Muziek non-stop";
    radioNow.text = "AAC-LC";
    radioNext.name = "Het Nachtprogramma";

    FILE* o = std::fopen(out.c_str(), "wb");
    if (!o) {
        std::perror(out.c_str());
        return 1;
    }
    TsMux mux;
    std::mt19937 rng(7);
    std::normal_distribution<float> noise(0.0f, 1.0f);
    std::vector<Cf> sig;
    Bytes iq;
    double scale = 0, nextSi = 0;
    std::size_t nHe = 0, nLc = 0;
    for (int f = 0; f < frames; ++f) {
        const double t = f * frameSec;
        Bytes ts;
        if (t >= nextSi) {  // the tables ten times a second
            nextSi += 0.1;
            std::vector<std::pair<std::uint16_t, std::uint16_t> > progs;
            progs.push_back(std::make_pair(std::uint16_t(0), std::uint16_t(0x10)));
            progs.push_back(std::make_pair(std::uint16_t(710), pmt1));
            progs.push_back(std::make_pair(std::uint16_t(711), pmt3));
            progs.push_back(std::make_pair(std::uint16_t(720), pmt2));
            mux.putSection(0x0000, TsMux::pat(tsid, progs), ts);
            std::vector<EsInfo> s1;
            s1.push_back(stream(video1, StreamHevc, ""));
            s1.push_back(stream(audio1, StreamAacLatm, "dut"));
            mux.putSection(pmt1, TsMux::pmt(710, video1, s1), ts);
            mux.putSection(pmt3, TsMux::pmt(711, audio2, std::vector<EsInfo>(1, stream(audio2, StreamAacLatm, "dut"))), ts);
            mux.putSection(pmt2, TsMux::pmt(720, audio3, std::vector<EsInfo>(1, stream(audio3, StreamAacLatm, ""))), ts);
            std::vector<TsMux::SdtEntry> sv(3);
            sv[0].id = 710;
            sv[0].type = 0x1f;  // HEVC HD TV
            sv[0].provider = "KPN";
            sv[0].name = "NPO 1";
            sv[1].id = 711;
            sv[1].type = 0x02;  // radio
            sv[1].provider = "KPN";
            sv[1].name = "Radio Test";
            sv[2].id = 720;
            sv[2].type = 0x02;
            sv[2].provider = "KPN";
            sv[2].name = "Betaal Radio";
            sv[2].freeCa = true;
            mux.putSection(0x0011, TsMux::sdt(tsid, onid, sv), ts);
            std::vector<std::pair<int, int> > lcns;
            lcns.push_back(std::make_pair(710, 1));
            lcns.push_back(std::make_pair(711, 2));
            lcns.push_back(std::make_pair(720, 42));
            mux.putSection(0x0010, nit("Digitenne (test)", tsid, onid, lcns), ts);
            mux.putSection(0x0012, TsMux::eitPf(710, tsid, onid, 0, now), ts);
            mux.putSection(0x0012, TsMux::eitPf(710, tsid, onid, 1, next), ts);
            mux.putSection(0x0012, TsMux::eitPf(711, tsid, onid, 0, radioNow), ts);
            mux.putSection(0x0012, TsMux::eitPf(711, tsid, onid, 1, radioNext), ts);
            mux.putSection(0x0014, TsMux::tot(made + static_cast<long long>(t), 60), ts);
        }
        // The sound 0.3 s ahead of its time, looped: HE-AAC v2 (2048 samples
        // a frame at 48 kHz) for NPO 1 and, scrambled, Betaal Radio; AAC-LC
        // (1024) for Radio Test.
        while (static_cast<double>(nHe) * 2048 / 48000.0 <= t + 0.3) {
            const Bytes& a = fHe[nHe % fHe.size()];
            const long long pts = 1000000 + 3840LL * static_cast<long long>(nHe);
            mux.putPes(audio1, 0xc0, &a[0], a.size(), pts, -1, -1, ts);
            Bytes paid;
            mux.putPes(audio3, 0xc0, &a[0], a.size(), pts, -1, -1, paid);
            for (std::size_t q = 0; q + 188 <= paid.size(); q += 188) paid[q + 3] = static_cast<std::uint8_t>(paid[q + 3] | 0x80);
            ts.insert(ts.end(), paid.begin(), paid.end());
            ++nHe;
        }
        while (static_cast<double>(nLc) * 1024 / 48000.0 <= t + 0.3) {
            const Bytes& a = fLc[nLc % fLc.size()];
            mux.putPes(audio2, 0xc0, &a[0], a.size(), 1000000 + 1920LL * static_cast<long long>(nLc), -1, -1, ts);
            ++nLc;
        }
        if (!ts.empty()) tx.push(0, &ts[0], ts.size());
        sig.clear();
        tx.frame(sig);
        if (scale == 0) {  // RMS 28 of 127.5 a component: no clipping
            double e = 0;
            for (std::size_t i = 0; i < sig.size(); ++i) e += std::norm(sig[i]);
            scale = 28 / std::sqrt(e / static_cast<double>(sig.size()) / 2);
        }
        iq.resize(sig.size() * 2);
        for (std::size_t i = 0; i < sig.size(); ++i) {  // noise 0.9: 30 dB SNR
            const float re = static_cast<float>(sig[i].real() * scale) + noise(rng) * 0.9f;
            const float im = static_cast<float>(sig[i].imag() * scale) + noise(rng) * 0.9f;
            iq[2 * i] = static_cast<std::uint8_t>(std::max(0.0f, std::min(255.0f, std::round(127.5f + re))));
            iq[2 * i + 1] = static_cast<std::uint8_t>(std::max(0.0f, std::min(255.0f, std::round(127.5f + im))));
        }
        if (std::fwrite(&iq[0], 1, iq.size(), o) != iq.size()) {
            std::fprintf(stderr, "dvbt2-testfile: writing %s failed (disk full?)\n", out.c_str());
            std::fclose(o);
            return 1;
        }
    }
    if (std::fclose(o) != 0) {
        std::perror(out.c_str());
        return 1;
    }
    std::printf("%s: %d T2 frames, %.2f s, %.0f MB\n", out.c_str(), frames, frames * frameSec, frames * frameSec * fs * 2 / 1e6);
    std::printf("play: bin/tuiradio --file %s --center 570M -f 570M -r 9.142857 --decoder dvbt2\n", out.c_str());
    return 0;
}
