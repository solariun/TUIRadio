// ============================================================================
//  TUIRadio - a terminal software-defined radio in C++11
//  (https://github.com/solariun/TUIRadio).
//  SPDX-License-Identifier: GPL-3.0-or-later
// ----------------------------------------------------------------------------
//  File:   tools/gnss-probe.cpp
//  Layer:  Tool (spec §6q.7, phase 0: how much GPS reaches the receiver)
//
//  What this file does
//  -------------------
//  Three commands:
//
//    gnss-probe record FILE SECONDS [--amp 0|1] [--lna DB] [--vga DB] [--antenna-power]
//        A HackRF on 1575.42 MHz at 2.048 MS/s into FILE (.cu8, as rtl_sdr
//        writes), with the gain stages given; prints the level and how
//        many samples clipped.  The antenna power stays off unless asked.
//
//    gnss-probe scan FILE [--ms K] [--skip S] [--width HZ] [--threads N]
//                         [--no-excision] [--keep-dc] [--prn LIST] [--coherent MS]
//                         [--references N]
//        Every GPS and QZSS PRN searched in K ms of FILE (default 1000),
//        Doppler 0 +- HZ (default 40000: the HackRF's crystal, +-20 ppm, is
//        +-31.5 kHz at L1, plus +-5 kHz of satellite motion), after cutting
//        the DC offset and narrowband interference; one line per PRN, strongest first: the
//        metric, the threshold, the estimated C/N0, the Doppler and code.
//        With --coherent MS the search is the receiver's Deep search
//        (Acquisition::deepSearch, R6q.17): MS ms coherent, K ms in all.
//        N codes nobody sends (default 4) are searched on the same samples;
//        a PRN counts only if it beats their highest by the receiver's margin.
//
//    gnss-probe simulate FILE SECONDS CN0 [--ppm P] [--sats N]
//        A simulated sky (gnss::SkySimulator) at CN0 dB-Hz into FILE, to
//        check the scan's estimate against a known truth; its orbits go to
//        FILE.nav (RINEX 3), for --gnss-ephemeris.
//
//  Contributing
//  ------------
//  Strings from the hardware are printed only through shown().
// ============================================================================
#include <algorithm>
#include <atomic>
#include <chrono>
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <mutex>
#include <string>
#include <thread>
#include <vector>

#include "../src/gnss/Acquisition.h"
#include "../src/gnss/CaCode.h"
#include "../src/gnss/Excision.h"
#include "../src/gnss/Gnss.h"
#include "../src/gnss/Rinex.h"
#include "../src/gnss/SkySimulator.h"
#include "../src/hackrf/HackRf.h"

namespace {

const double kRate = 2.048e6;
const double kCentre = 1575.42e6;
const int kDefaultScanMs = 1000;
const double kDefaultWidthHz = 40000;
const double kU8Zero = 127.5;
const double kU8Scale = 128.0;
const int kClipLevel = 127;
const int kRecordChunkMs = 100;
const double kSimHoldSeconds = 302400;  // mid-week
const int kSimWeek = 2400;
const int kDefaultSimSats = 8;
const int kLeadInMs = 200;
const double kDcSeconds = 0.01;  // as the receiver's DC blocker
const int kDefaultReferences = 4;  // codes nobody sends, searched for the noise floor
const double kReferenceMargin = 1.5;  // as the receiver's (R6q.16)

std::string shown(const std::string& s) {
    std::string o;
    for (std::size_t i = 0; i < s.size(); ++i) o += s[i] >= 0x20 && s[i] < 0x7f ? s[i] : '?';
    return o;
}

const char* optionValue(int argc, char** argv, const char* name) {
    for (int i = 1; i + 1 < argc; ++i)
        if (std::strcmp(argv[i], name) == 0) return argv[i + 1];
    return 0;
}

int intOption(int argc, char** argv, const char* name, int fallback) {
    const char* v = optionValue(argc, argv, name);
    return v ? std::atoi(v) : fallback;
}

// How far over the threshold a search reached: 1 = on it, 0 = the noise mean.
double excessOf(const gnss::AcqResult& r) { return r.threshold > 1 ? (r.metric - 1) / (r.threshold - 1) : 0; }

bool hasFlag(int argc, char** argv, const char* name) {
    for (int i = 1; i < argc; ++i)
        if (std::strcmp(argv[i], name) == 0) return true;
    return false;
}

int record(int argc, char** argv) {
    const char* path = argv[2];
    const double seconds = std::atof(argv[3]);
    const char* a = optionValue(argc, argv, "--amp");
    const char* l = optionValue(argc, argv, "--lna");
    const char* v = optionValue(argc, argv, "--vga");
    const bool amp = a ? std::atoi(a) != 0 : true;
    const int lna = l ? std::atoi(l) : 32;
    const int vga = v ? std::atoi(v) : 30;
    const bool power = hasFlag(argc, argv, "--antenna-power");
    std::vector<usb::DeviceInfo> boards = hackrf::HackRf::find();
    if (boards.empty()) {
        std::printf("No HackRF found.\n");
        return 1;
    }
    hackrf::HackRf rf;
    if (!rf.open(boards[0])) {
        std::printf("Cannot open: %s\n", rf.error().c_str());
        return 1;
    }
    std::printf("Board: %s, firmware %s\n", rf.boardName().c_str(), shown(rf.firmwareVersion()).c_str());
    if (!rf.setSampleRate(static_cast<std::uint32_t>(kRate)) || !rf.setCenterFrequency(static_cast<std::uint64_t>(kCentre)) ||
        !rf.setAmp(amp) || !rf.setLnaGain(lna) || !rf.setVgaGain(vga) || !rf.setAntennaPower(power)) {
        std::printf("Setup failed: %s\n", rf.error().c_str());
        return 1;
    }
    std::FILE* out = std::fopen(path, "wb");
    if (!out) {
        std::printf("Cannot write %s\n", path);
        return 1;
    }
    const unsigned long long want = static_cast<unsigned long long>(seconds * kRate) * 2;
    std::atomic<unsigned long long> bytes(0), clipped(0);
    std::atomic<long long> sumSq(0);
    std::mutex fileMutex;
    std::vector<std::uint8_t> u;
    if (!rf.start([&](const std::int8_t* iq, std::size_t n) {
            unsigned long long have = bytes;
            if (have >= want) return;
            std::size_t take = static_cast<std::size_t>(std::min<unsigned long long>(n, want - have));
            long long s = 0;
            unsigned long long c = 0;
            for (std::size_t i = 0; i < take; ++i) {
                s += iq[i] * iq[i];
                if (iq[i] >= kClipLevel || iq[i] <= -kClipLevel) ++c;
            }
            {
                std::lock_guard<std::mutex> lk(fileMutex);
                u.resize(take);
                hackrf::HackRf::toUnsigned(iq, &u[0], take);
                std::fwrite(&u[0], 1, take, out);
            }
            sumSq += s;
            clipped += c;
            bytes += take;
        })) {
        std::printf("Cannot stream: %s\n", rf.error().c_str());
        std::fclose(out);
        return 1;
    }
    while (bytes < want) std::this_thread::sleep_for(std::chrono::milliseconds(kRecordChunkMs));
    rf.stop();
    rf.setAntennaPower(false);
    rf.close();
    std::fclose(out);
    const double rms = bytes ? std::sqrt(static_cast<double>(sumSq) / bytes) : 0;
    std::printf("Recorded %.1f s at 2.048 MS/s on 1575.42 MHz: amp %s, LNA %d dB, VGA %d dB, antenna power %s\n", seconds,
                amp ? "on" : "off", lna, vga, power ? "on" : "off");
    std::printf("Level %.1f dBFS, clipped %.3f %% of samples\n", rms > 0 ? 20 * std::log10(rms / kU8Scale) : -99.0,
                bytes ? 100.0 * clipped / bytes : 0.0);
    return 0;
}

bool readU8(const char* path, double skipSeconds, std::size_t samples, std::vector<std::complex<float> >& x) {
    std::FILE* f = std::fopen(path, "rb");
    if (!f) return false;
    std::fseek(f, static_cast<long>(static_cast<long long>(skipSeconds * kRate) * 2), SEEK_SET);
    std::vector<std::uint8_t> b(samples * 2);
    std::size_t got = std::fread(&b[0], 1, b.size(), f);
    std::fclose(f);
    x.resize(got / 2);
    for (std::size_t i = 0; i < x.size(); ++i)
        x[i] = std::complex<float>(static_cast<float>((b[2 * i] - kU8Zero) / kU8Scale), static_cast<float>((b[2 * i + 1] - kU8Zero) / kU8Scale));
    return x.size() == samples;
}

int scan(int argc, char** argv) {
    const char* path = argv[2];
    const char* m = optionValue(argc, argv, "--ms");
    const char* s = optionValue(argc, argv, "--skip");
    const char* w = optionValue(argc, argv, "--width");
    const char* t = optionValue(argc, argv, "--threads");
    const char* p = optionValue(argc, argv, "--prn");
    const char* c = optionValue(argc, argv, "--coherent");
    const int ms = m ? std::atoi(m) : kDefaultScanMs;
    const double skip = s ? std::atof(s) : 1.0;
    const double width = w ? std::atof(w) : kDefaultWidthHz;
    const int coherent = c ? std::atoi(c) : 1;
    int threads = t ? std::atoi(t) : static_cast<int>(std::thread::hardware_concurrency());
    if (threads < 1) threads = 1;
    gnss::Acquisition probe(kRate);
    const std::size_t n = static_cast<std::size_t>(ms + kLeadInMs + 2) * probe.samplesPerMs();
    std::vector<std::complex<float> > x;
    if (!readU8(path, skip, n, x)) {
        std::printf("Cannot read %d ms from %s (after %.1f s)\n", ms, path, skip);
        return 1;
    }
    double power = 0;
    for (std::size_t i = 0; i < x.size(); ++i) power += std::norm(x[i]);
    std::complex<double> mean;
    for (std::size_t i = 0; i < x.size(); ++i) mean += std::complex<double>(x[i].real(), x[i].imag());
    mean /= static_cast<double>(x.size());
    std::printf("%s: %d ms after %.1f s, level %.1f dBFS, DC %.1f dB under the total\n", path, ms, skip,
                10 * std::log10(power / x.size() + 1e-30), 10 * std::log10(power / x.size() / (std::norm(mean) + 1e-30)));
    if (!hasFlag(argc, argv, "--keep-dc")) {  // (R6q.14: the receiver's DC blocker)
        std::complex<double> dc = mean;
        const double k = 1.0 / (kDcSeconds * kRate);
        for (std::size_t i = 0; i < x.size(); ++i) {
            const std::complex<double> v(x[i].real(), x[i].imag());
            dc += k * (v - dc);
            x[i] = std::complex<float>(static_cast<float>(v.real() - dc.real()), static_cast<float>(v.imag() - dc.imag()));
        }
    }
    if (!hasFlag(argc, argv, "--no-excision")) {
        gnss::Excision ex;
        ex.process(&x[0], x.size());
        std::printf("Interference cut: %d bins (strongest %.1f dB over the median)\n", ex.cutBins(), ex.strongestDb());
    }
    x.erase(x.begin(), x.begin() + static_cast<long>(kLeadInMs) * probe.samplesPerMs());  // (covers the excision's delay)
    std::vector<int> prns;
    if (p) {
        std::string list = p;
        std::size_t at = 0;
        while (at < list.size()) {
            std::size_t comma = list.find(',', at);
            prns.push_back(std::atoi(list.substr(at, comma - at).c_str()));
            if (comma == std::string::npos) break;
            at = comma + 1;
        }
    } else {
        for (int k = gnss::kGpsFirst; k <= gnss::kGpsLast; ++k) prns.push_back(k);
        for (int k = gnss::kQzssFirst; k <= gnss::kQzssLast; ++k) prns.push_back(k);
    }
    // Codes nobody sends, on the same samples: the real noise floor (R6q.16).
    const int references = intOption(argc, argv, "--references", kDefaultReferences);
    for (int k = 0; k < references && k < gnss::kReferenceCount; ++k) prns.push_back(gnss::kReferenceFirst + k);
    std::vector<gnss::AcqResult> results(prns.size());
    std::atomic<std::size_t> next(0);
    std::vector<std::thread> pool;
    const auto t0 = std::chrono::steady_clock::now();
    for (int k = 0; k < threads; ++k)
        pool.push_back(std::thread([&]() {
            gnss::Acquisition acq(kRate);
            for (std::size_t i = next++; i < prns.size(); i = next++)
                results[i] = coherent > 1 ? acq.deepSearch(prns[i], &x[0], ms, coherent, 0, width, false)
                                          : acq.search(prns[i], &x[0], ms, 0, width, false);
        }));
    for (std::size_t k = 0; k < pool.size(); ++k) pool[k].join();
    const double secs = std::chrono::duration<double>(std::chrono::steady_clock::now() - t0).count();
    std::vector<std::size_t> order(results.size());
    for (std::size_t i = 0; i < order.size(); ++i) order[i] = i;
    std::sort(order.begin(), order.end(), [&](std::size_t a, std::size_t b) { return results[a].metric / results[a].threshold > results[b].metric / results[b].threshold; });
    // The weakest C/N0 this search can find: the threshold as a per-block SNR.
    const double limit = 10 * std::log10((results[0].threshold - 1.0) / (coherent * gnss::kCodeSeconds));
    // A satellite's excess over the threshold must beat the reference codes' highest by kReferenceMargin.
    double floor = 0;
    for (std::size_t i = 0; i < results.size(); ++i)
        if (gnss::isReferenceCode(results[i].prn)) floor = std::max(floor, excessOf(results[i]));
    std::printf("PRN   metric  threshold  margin   C/N0         Doppler      code  found\n");
    int found = 0, searched = 0;
    for (std::size_t k = 0; k < order.size(); ++k) {
        gnss::AcqResult r = results[order[k]];
        if (gnss::isReferenceCode(r.prn)) {
            std::printf("ref  %7.3f  %9.3f  %+5.1f dB  (a code nobody sends: noise alone)\n", r.metric, r.threshold,
                        10 * std::log10(r.metric / r.threshold));
            continue;
        }
        ++searched;
        const bool overGamma = r.found;
        r.found = r.found && excessOf(r) >= kReferenceMargin * floor;
        found += r.found ? 1 : 0;
        if (overGamma && !r.found)
            std::printf("%3d  %7.3f  %9.3f  %+5.1f dB  over the threshold, not over the reference floor  -\n", r.prn, r.metric,
                        r.threshold, 10 * std::log10(r.metric / r.threshold));
        else if (r.found)
            std::printf("%3d  %7.3f  %9.3f  %+5.1f dB  %4.1f dB-Hz   %+9.0f Hz  %7.1f  YES\n", r.prn, r.metric, r.threshold,
                        10 * std::log10(r.metric / r.threshold), r.cn0, r.doppler, r.codePhase);
        else
            std::printf("%3d  %7.3f  %9.3f  %+5.1f dB  < %4.1f dB-Hz         -          -  -\n", r.prn, r.metric, r.threshold,
                        10 * std::log10(r.metric / r.threshold), limit);
    }
    std::printf("%d of %d found; %d ms coherent x %d ms (finds down to about %.1f dB-Hz); search %.1f s on %d threads\n", found,
                searched, coherent, ms, limit, secs, threads);
    if (references > 0) std::printf("reference floor: excess %.2f of the threshold's (%d codes nobody sends)\n", floor, references);
    return 0;
}

int simulate(int argc, char** argv) {
    const char* path = argv[2];
    const double seconds = std::atof(argv[3]);
    const double cn0 = std::atof(argv[4]);
    const char* pp = optionValue(argc, argv, "--ppm");
    const char* ns = optionValue(argc, argv, "--sats");
    gnss::SimConfig c;
    c.receiver.lat = -23.55 * gnss::kGpsPi / 180;
    c.receiver.lon = -46.63 * gnss::kGpsPi / 180;
    c.receiver.height = 760;
    c.week = kSimWeek;
    c.tow = kSimHoldSeconds;
    c.ppm = pp ? std::atof(pp) : 0;
    std::vector<gnss::Ephemeris> all = gnss::SkySimulator::constellation(c.week, c.tow);
    c.satellites = gnss::SkySimulator::visible(all, c, ns ? std::atoi(ns) : kDefaultSimSats, cn0);
    c.almanacSource = all;
    gnss::SkySimulator sky(c);
    std::FILE* f = std::fopen(path, "wb");
    if (!f) return 1;
    const std::size_t chunk = static_cast<std::size_t>(kRate / 10);
    std::vector<std::uint8_t> b(chunk * 2);
    for (long long done = 0; done < static_cast<long long>(seconds * kRate); done += chunk) {
        sky.generateU8(&b[0], chunk);
        std::fwrite(&b[0], 1, b.size(), f);
    }
    std::fclose(f);
    std::printf("Simulated %.1f s at %.1f dB-Hz, %+.1f ppm:", seconds, cn0, c.ppm);
    for (std::size_t i = 0; i < c.satellites.size(); ++i) {
        double range, dop, code;
        sky.truth(c.satellites[i].eph.prn, c.tow, range, dop, code);
        std::printf(" %d (%+.0f Hz)", c.satellites[i].eph.prn, dop);
    }
    std::printf("\n");
    // the orbits beside the sky, as --gnss-ephemeris reads them (R6q.19)
    const std::string nav = std::string(path) + ".nav";
    std::FILE* n = std::fopen(nav.c_str(), "wb");
    if (!n) return 1;
    const std::string text = gnss::formatRinexNav(all, 3);
    const bool written = std::fwrite(text.data(), 1, text.size(), n) == text.size();
    std::fclose(n);
    if (!written) return 1;
    std::printf("Orbits (RINEX 3): %s\n", nav.c_str());
    return 0;
}

}  // namespace

int main(int argc, char** argv) {
    if (argc >= 4 && std::strcmp(argv[1], "record") == 0) return record(argc, argv);
    if (argc >= 3 && std::strcmp(argv[1], "scan") == 0) return scan(argc, argv);
    if (argc >= 5 && std::strcmp(argv[1], "simulate") == 0) return simulate(argc, argv);
    std::printf("usage: gnss-probe record FILE SECONDS [--amp 0|1] [--lna DB] [--vga DB] [--antenna-power]\n"
                "       gnss-probe scan FILE [--ms K] [--skip S] [--width HZ] [--threads N] [--no-excision] [--keep-dc] [--prn LIST]\n"
                "                            [--coherent MS] [--references N]\n"
                "       gnss-probe simulate FILE SECONDS CN0 [--ppm P] [--sats N]\n");
    return 1;
}
