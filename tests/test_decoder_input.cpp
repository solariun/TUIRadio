// ============================================================================
//  TUIRadio - a terminal software-defined radio receiver, in C++11.
//  SPDX-License-Identifier: GPL-3.0-or-later
// ----------------------------------------------------------------------------
//  File:   tests/test_decoder_input.cpp
//
//  What this test checks
//  ---------------------
//  The decoder input contract (D48-D50, spec 6h):
//    * app::planRate: a rate at or above the need is kept (never lowered);
//      a lower one is raised to the decoder's exact rate when the receiver
//      runs it, else to its lowest other exact rate, else to the next rate
//      the receiver runs; a receiver that cannot reach it is refused with
//      the reason;
//    * app::planFilter and dec::exactRate;
//    * dec::inputFor: every IQ kind's band fits its exact rate; the audio
//      kinds keep the modulation, filter and dial shift DecoderPlan had;
//    * the Radio with fake receivers: ADS-B on an RTL-SDR at 1.024 MS/s
//      raises it to 2.048 and gives 1.024 back when it stops; DVB-T2 on it
//      is refused (the reason in the snapshot, the decoder off); DVB-T2 on a
//      HackRF at 20 MS/s keeps 20 MS/s and narrows the baseband filter, and
//      gives the filter back; a recording (not tunable) keeps its dial.
// ============================================================================
#include <atomic>
#include <chrono>
#include <cmath>
#include <cstdio>
#include <string>
#include <thread>
#include <vector>

#include "../src/app/DecoderPlan.h"
#include "../src/app/Radio.h"
#include "../src/app/RatePlan.h"
#include "../src/app/Source.h"

namespace {

int g_checks = 0, g_failures = 0;

void check(bool ok, const std::string& name, const std::string& detail = "") {
    ++g_checks;
    if (!ok) ++g_failures;
    std::printf("%s  %s%s%s\n", ok ? "PASS" : "FAIL", name.c_str(), detail.empty() ? "" : "  -- ", detail.c_str());
}

std::string fmt(const char* f, double a, double b = 0) {
    char buf[200];
    std::snprintf(buf, sizeof buf, f, a, b);
    return buf;
}

std::vector<app::Source::RateRange> rtl() {
    std::vector<app::Source::RateRange> r;
    const app::Source::RateRange a = {225001, 300000}, b = {900001, 3200000};
    r.push_back(a);
    r.push_back(b);
    return r;
}

std::vector<app::Source::RateRange> one(double lo, double hi) {
    const app::Source::RateRange r = {lo, hi};
    return std::vector<app::Source::RateRange>(1, r);
}

void testPlan() {
    std::printf("\n== app::planRate (D49)\n");
    const dec::InputSpec t2 = dec::inputFor(dec::Kind::Dvbt2, 570e6);
    app::RatePlan p = app::planRate(t2, one(2e6, 20e6), 20e6);
    check(p.ok && !p.change && p.rate == 20e6, "DVB-T2 on a HackRF at 20 MS/s: kept (never lowered)");
    p = app::planRate(t2, one(2e6, 20e6), 2.048e6);
    check(p.ok && p.change && std::fabs(p.rate - 64e6 / 7) < 1, "DVB-T2 on a HackRF at 2.048: raised to exactly 64/7 MS/s", fmt("%.1f", p.rate));
    p = app::planRate(t2, one(1.3e6, 10e6), 2.048e6);
    check(p.ok && p.change && std::fabs(p.rate - 64e6 / 7) < 1, "DVB-T2 on an MSi at 2.048: raised to exactly 64/7 MS/s");
    p = app::planRate(t2, rtl(), 2.048e6);
    check(!p.ok && p.reason.find("needs") != std::string::npos && p.reason.find("3.2 MS/s") != std::string::npos,
          "DVB-T2 on an RTL-SDR: refused, saying what it needs and what the receiver reaches", p.reason);
    const dec::InputSpec ad = dec::inputFor(dec::Kind::Adsb, 1090e6);
    p = app::planRate(ad, rtl(), 1.024e6);
    check(p.ok && p.change && p.rate == 2.048e6, "ADS-B on an RTL-SDR at 1.024: raised to 2.048 (its lowest listed rate the stick runs)",
          fmt("%.0f", p.rate));
    p = app::planRate(ad, one(2e6, 20e6), 2e6);
    check(p.ok && p.change && p.rate == 4e6, "ADS-B on a HackRF at 2.0: raised to its exact 4 MS/s");
    const dec::InputSpec dab = dec::inputFor(dec::Kind::Dab, 223.936e6);
    p = app::planRate(dab, one(5e6, 5e6), 5e6);
    check(p.ok && !p.change, "DAB on a fixed 5 MS/s source: kept");
    p = app::planRate(dab, one(1e6, 1e6), 1e6);
    check(!p.ok, "DAB on a fixed 1 MS/s source: refused", p.reason);
    // A decoder whose exact rate the stick cannot run: the next rate up.
    const dec::InputSpec odd = dec::iqInput(100e6, 800e3, 4e6, 4096, false);
    p = app::planRate(odd, rtl(), 250000);
    check(p.ok && p.change && p.rate == 920000, "800 kHz at an exact 4 MS/s on an RTL-SDR at 250 kS/s: raised to the need, 920 kS/s",
          fmt("%.0f", p.rate));
    p = app::planRate(dec::inputFor(dec::Kind::Ais, 162e6), rtl(), 250000);
    check(p.ok && !p.change, "AIS (needs 74 kS/s) on the stick at 250 kS/s: kept");
    const dec::InputSpec cw = dec::inputFor(dec::Kind::Cw, 7.03e6);
    p = app::planRate(cw, rtl(), 250000);
    check(p.ok && !p.change, "an audio decoder (CW) never changes the rate");

    std::printf("\n== app::planFilter, dec::exactRate\n");
    std::vector<double> f;
    f.push_back(1.75e6);
    f.push_back(5e6);
    f.push_back(8e6);
    f.push_back(28e6);
    check(app::planFilter(7.62e6, f) == 8e6 && app::planFilter(40e6, f) == 28e6 && app::planFilter(1e6, std::vector<double>()) == 0,
          "the narrowest filter holding the band (else the widest; none: 0)");
    check(dec::exactRate(ad, 2.048e6) == 2.048e6 && dec::exactRate(ad, 2.4e6) == 2.4e6 && dec::exactRate(ad, 20e6) == 4e6 &&
              dec::exactRate(ad, 3.2e6) == 2.4e6,
          "ADS-B's exact rate: the highest listed the receiver holds (2.048 -> 2.048, 20 -> 4, 3.2 -> 2.4)");
    check(dec::exactRate(t2, 20e6) == 64e6 / 7, "DVB-T2: always its one rate");
}

void testTable() {
    std::printf("\n== dec::inputFor: every kind\n");
    const std::vector<dec::Kind> all = dec::allKinds();
    int iq = 0, bad = 0;
    std::string which;
    for (size_t i = 0; i < all.size(); ++i) {
        const dec::InputSpec s = dec::inputFor(all[i], 145e6);
        if (s.block < 1 || !(s.rate > 0)) {
            ++bad;
            which += std::string(dec::kindName(all[i])) + " ";
        }
        if (!s.iq) continue;
        ++iq;
        // The band must fit the exact rate (its anti-alias filter's room).
        if (!(s.bandwidthHz > 0) || s.bandwidthHz > s.rate) {
            ++bad;
            which += std::string(dec::kindName(all[i])) + " ";
        }
    }
    check(all.size() == 40 && bad == 0, fmt("all %.0f kinds declare a rate and a block; every IQ band fits its rate", all.size()), which);
    {
        std::string differ;
        for (std::size_t i = 0; i < all.size(); ++i) {
            std::unique_ptr<dec::Decoder> d = dec::makeDecoder(all[i]);
            if (d && d->hasAudio() != dec::hasOwnSound(all[i])) differ += std::string(" ") + dec::kindName(all[i]);
        }
        check(differ.empty(), "hasOwnSound (the app plays it instead of the receiver) is each decoder's own hasAudio()", differ);
    }
    check(iq == 21, fmt("%.0f IQ kinds by default (AIS VDL2 ADS-B DAB DRM D-STAR LoRa Meshtastic ISDB-T DVB-T2 DATV GNSS GSM LTE NR BLE SDARS PAGER TETRA P25 DMR; SpeedX by its profile)", iq));
    // The audio kinds keep what DecoderPlan had (mode, filter, shift).
    struct Want {
        dec::Kind k;
        double hz;
        dsp::Mode mode;
        double filter, shift;
    } want[] = {{dec::Kind::Cw, 7.03e6, dsp::Mode::CW, 0, 0},          {dec::Kind::Rtty, 14.08e6, dsp::Mode::USB, 3000, 1500},
                {dec::Kind::Navtex, 518e3, dsp::Mode::USB, 3000, 1500}, {dec::Kind::Psk, 14.07e6, dsp::Mode::USB, 3000, 1000},
                {dec::Kind::Fax, 8.682e6, dsp::Mode::USB, 3000, 1900},  {dec::Kind::Time, 10e6, dsp::Mode::USB, 3000, 1000},
                {dec::Kind::Sstv, 145.8e6, dsp::Mode::NFM, 12500, 0},   {dec::Kind::Sstv, 7.171e6, dsp::Mode::LSB, 3000, 0},
                {dec::Kind::Sstv, 14.23e6, dsp::Mode::USB, 3000, 0},    {dec::Kind::Ax25, 144.8e6, dsp::Mode::NFM, 12500, 0},
                {dec::Kind::Acars, 131.55e6, dsp::Mode::AM, 0, 0},       {dec::Kind::Ft8, 14.074e6, dsp::Mode::USB, 3000, 0}};
    int same = 0;
    for (size_t i = 0; i < sizeof want / sizeof want[0]; ++i) {
        const app::DecoderPlan p = app::planDecoder(want[i].k, want[i].hz);
        if (p.mode == want[i].mode && p.bandwidth == want[i].filter && p.shift == want[i].shift) ++same;
        else std::printf("      %s at %.0f: %s %.0f %.0f\n", dec::kindName(want[i].k), want[i].hz, dsp::modeName(p.mode), p.bandwidth, p.shift);
    }
    check(same == static_cast<int>(sizeof want / sizeof want[0]), "the audio decoders' modulation, filter and shift are what DecoderPlan had");
    const app::DecoderPlan dab = app::planDecoder(dec::Kind::Dab, 223.936e6), isdb = app::planDecoder(dec::Kind::Isdbt, 473.142857e6);
    check(dab.centerOnDial && !isdb.centerOnDial && app::planDecoder(dec::Kind::Adsb, 1090e6).centerOnDial,
          "centred on the dial: DAB, ADS-B, DVB-T2 (their DC inside); ISDB-T beside it");
}

// A receiver with given rate ranges, baseband filters and tunability.
class FakeReceiver : public app::Source {
public:
    FakeReceiver(std::vector<RateRange> ranges, double rate, std::vector<double> filters, bool tunable, const char* name)
        : ranges_(ranges), filters_(filters), tunable_(tunable), name_(name), rate_(rate), center_(100e6), filter_(0), top_(6e9), running_(false) {}
    ~FakeReceiver() { stop(); }
    bool start(std::string&) {
        running_ = true;
        thread_ = std::thread([this]() {
            std::vector<std::uint8_t> block(16384, 128);
            for (size_t i = 0; i < block.size(); ++i) block[i] = static_cast<std::uint8_t>(128 + (i * 37 % 11) - 5);
            while (running_) {
                queue_.push(&block[0], block.size());
                std::this_thread::sleep_for(std::chrono::milliseconds(4));
            }
        });
        return true;
    }
    void stop() {
        running_ = false;
        if (thread_.joinable()) thread_.join();
    }
    std::string name() const { return name_; }
    double sampleRate() const { return rate_; }
    bool setSampleRate(double hz) {
        for (size_t i = 0; i < ranges_.size(); ++i)
            if (hz >= ranges_[i].low - 1 && hz <= ranges_[i].high + 1) {
                rate_ = hz;
                return true;
            }
        return false;
    }
    double centerFrequency() const { return center_; }
    bool setCenterFrequency(double hz) {
        if (tunable_) center_ = hz;
        return tunable_;
    }
    bool setGain(double) { return true; }
    std::vector<double> gains() const { return std::vector<double>(1, 10.0); }
    std::vector<RateRange> sampleRateRanges() const { return ranges_; }
    std::vector<double> basebandFilters() const { return filters_; }
    bool setBasebandFilter(double hz) {
        filter_ = hz;
        return true;
    }
    bool tunable() const { return tunable_; }
    double maxFrequency() const { return top_; }

    std::vector<RateRange> ranges_;
    std::vector<double> filters_;
    bool tunable_;
    std::string name_;
    std::atomic<double> rate_, center_, filter_;
    double top_;  // the tuner's top frequency

private:
    std::atomic<bool> running_;
    std::thread thread_;
};

bool waitFor(double seconds, const std::function<bool()>& f) {
    const std::chrono::steady_clock::time_point t0 = std::chrono::steady_clock::now();
    while (std::chrono::duration<double>(std::chrono::steady_clock::now() - t0).count() < seconds) {
        if (f()) return true;
        std::this_thread::sleep_for(std::chrono::milliseconds(20));
    }
    return f();
}

void startDecoder(app::Radio& radio, dec::Kind kind) {
    const app::DecoderPlan plan = app::planDecoder(kind, radio.settings().frequency);
    radio.setMode(plan.mode);
    if (plan.bandwidth > 0) radio.setBandwidth(plan.bandwidth);
    radio.setDecoderShift(plan.shift);
    radio.setCenterOnDial(plan.centerOnDial);
    radio.setDecoder(true, kind, plan.setup);
}

void testRadio() {
    std::printf("\n== The Radio with fake receivers\n");
    {
        FakeReceiver* stick = new FakeReceiver(rtl(), 1.024e6, std::vector<double>(), true, "RTL-SDR (fake)");
        app::Radio radio(std::unique_ptr<app::Source>(stick), audio::AudioOutput::createNull());
        app::RadioSettings rs;
        rs.frequency = 1090e6;
        std::string error;
        radio.start(rs, error);
        startDecoder(radio, dec::Kind::Adsb);
        check(waitFor(3, [&]() { return stick->rate_.load() == 2.048e6; }), "ADS-B on the stick at 1.024 MS/s: raised to 2.048",
              fmt("%.0f", stick->rate_.load()));
        app::Snapshot sn;
        waitFor(3, [&]() {
            radio.snapshot(sn);
            return sn.feed.inRate == 2.048e6;
        });
        check(sn.feed.outRate == 2.048e6 && !sn.feed.resampling, "ADS-B gets the stick's 2.048 MS/s as it is (no resampling)",
              fmt("%.0f", sn.feed.outRate));
        check(std::fabs(stick->center_.load() - 1090e6) < 1, "and the stick is centred on 1090 MHz (its DC inside)");
        radio.setDecoder(false);
        check(waitFor(3, [&]() { return stick->rate_.load() == 1.024e6; }), "the decoder off: 1.024 MS/s given back");
        startDecoder(radio, dec::Kind::Dvbt2);
        check(waitFor(3, [&]() {
                  radio.snapshot(sn);
                  return sn.decoderRefusals > 0;
              }),
              "DVB-T2 on the stick: refused");
        radio.snapshot(sn);
        check(!sn.decoderOn && sn.decoderRefused.find("DVB-T2 cannot start on RTL-SDR (fake)") == 0 && stick->rate_.load() == 1.024e6,
              "the reason in the snapshot, the decoder off, the rate untouched", sn.decoderRefused);
        radio.stop();
    }
    {  // GNSS (D63): an R820T stick tunes L1; an FC0013 (top 1.1 GHz) is refused, saying why
        FakeReceiver* stick = new FakeReceiver(rtl(), 1.024e6, std::vector<double>(), true, "RTL-SDR (fake)");
        stick->top_ = 1.766e9;
        app::Radio radio(std::unique_ptr<app::Source>(stick), audio::AudioOutput::createNull());
        app::RadioSettings rs;
        rs.frequency = 1575.42e6;
        std::string error;
        radio.start(rs, error);
        startDecoder(radio, dec::Kind::Gnss);
        check(waitFor(3, [&]() { return stick->rate_.load() == 2.048e6; }), "GNSS on an R820T stick: 2.048 MS/s",
              fmt("%.0f", stick->rate_.load()));
        check(waitFor(3, [&]() { return std::fabs(stick->center_.load() - 1575.42e6) < 1; }), "centred on L1 (its DC inside the 1.8 MHz band)",
              fmt("%.0f", stick->center_.load()));
        app::Snapshot sn;
        check(waitFor(3, [&]() { return static_cast<bool>(radio.gnssView()); }), "the receiver's view reaches the interface");
        radio.snapshot(sn);
        check(sn.decoderOn && sn.decoderRefused.empty(), "not refused");
        radio.setDecoder(false);
        check(waitFor(3, [&]() { return !radio.gnssView(); }), "GNSS off: no view");
        radio.stop();
    }
    {
        FakeReceiver* stick = new FakeReceiver(rtl(), 2.048e6, std::vector<double>(), true, "RTL-SDR FC0013 (fake)");
        stick->top_ = 1.1e9;
        app::Radio radio(std::unique_ptr<app::Source>(stick), audio::AudioOutput::createNull());
        app::RadioSettings rs;
        rs.frequency = 1000e6;
        std::string error;
        radio.start(rs, error);
        startDecoder(radio, dec::Kind::Gnss);
        app::Snapshot sn;
        check(waitFor(3, [&]() {
                  radio.snapshot(sn);
                  return sn.decoderRefusals > 0;
              }),
              "GNSS on a stick whose tuner stops at 1.1 GHz: refused");
        check(!sn.decoderOn && sn.decoderRefused.find("tunes up to 1100.00 MHz and the signal is on 1575.42 MHz") != std::string::npos,
              "the reason names both frequencies", sn.decoderRefused);
        radio.stop();
    }
    {
        std::vector<double> filters;
        filters.push_back(1.75e6);
        filters.push_back(8e6);
        filters.push_back(20e6);
        FakeReceiver* board = new FakeReceiver(one(2e6, 20e6), 20e6, filters, true, "HackRF (fake)");
        app::Radio radio(std::unique_ptr<app::Source>(board), audio::AudioOutput::createNull());
        app::RadioSettings rs;
        rs.frequency = 570e6;
        std::string error;
        radio.start(rs, error);
        startDecoder(radio, dec::Kind::Dvbt2);
        check(waitFor(3, [&]() { return board->filter_.load() == 8e6; }), "DVB-T2 on a board at 20 MS/s: the baseband filter narrowed to 8 MHz");
        check(board->rate_.load() == 20e6 && radio.userSampleRate() == 20e6, "and its 20 MS/s kept (D49: never lowered)");
        app::Snapshot sn;
        waitFor(2, [&]() {
            radio.snapshot(sn);
            return sn.feed.outRate > 0;
        });
        check(std::fabs(sn.feed.outRate - 64e6 / 7) < 1 && sn.feed.inRate == 20e6, "the decoder gets exactly 64/7 MS/s from 20",
              fmt("%.1f from %.0f", sn.feed.outRate, sn.feed.inRate));
        radio.setDecoder(false);
        check(waitFor(3, [&]() { return board->filter_.load() == 0; }), "the decoder off: the filter given back (Auto)");
        radio.stop();
    }
    {
        // A narrow channel beside the centre of a fast board (D75): a filter
        // as narrow as the channel, about the centre, would leave it deaf.
        std::vector<double> filters;
        filters.push_back(1.75e6);
        filters.push_back(8e6);
        FakeReceiver* board = new FakeReceiver(one(2e6, 20e6), 16e6, filters, true, "HackRF (fake)");
        app::Radio radio(std::unique_ptr<app::Source>(board), audio::AudioOutput::createNull());
        app::RadioSettings rs;
        rs.frequency = 393e6;
        std::string error;
        radio.start(rs, error);
        startDecoder(radio, dec::Kind::Tetra);
        app::Snapshot sn;
        const bool on = waitFor(3, [&]() {
            radio.snapshot(sn);
            return sn.decoderOn && sn.feed.outRate > 0;
        });
        const double beside = std::fabs(sn.centerHz - rs.frequency);
        check(on && beside > filters[0] / 2 && board->filter_.load() == 0, "TETRA beside the centre at 16 MS/s: the filter stays the receiver's own",
              fmt("%.0f Hz beside, filter %.0f", beside, board->filter_.load()));
        radio.setCenterOnDial(true);
        check(waitFor(3, [&]() { return board->filter_.load() == 1.75e6; }), "centred on the dial: the filter narrowed to its channel");
        radio.setCenterOnDial(false);
        check(waitFor(3, [&]() { return board->filter_.load() == 0; }), "and beside it again: the receiver's own");
        // The Observatory's sweeps: the decoder goes a moment after it is told
        // to; the centre asked for meanwhile holds.
        const double kSweepHz = 92.625e6;
        radio.setDecoder(false);
        radio.tuneCenter(kSweepHz);
        waitFor(3, [&]() {
            radio.snapshot(sn);
            return !sn.decoderOn;
        });
        std::this_thread::sleep_for(std::chrono::milliseconds(300));
        check(board->center_.load() == kSweepHz, "a sweep's centre right after a decoder: kept", fmt("%.0f of %.0f", board->center_.load(), kSweepHz));
        radio.stop();
    }
    {
        FakeReceiver* file = new FakeReceiver(one(9142857.142857143, 9142857.142857143), 9142857.142857143, std::vector<double>(), false,
                                              "file (fake)");
        file->center_ = 570e6;
        app::Radio radio(std::unique_ptr<app::Source>(file), audio::AudioOutput::createNull());
        app::RadioSettings rs;
        rs.frequency = 570e6;
        std::string error;
        radio.start(rs, error);
        startDecoder(radio, dec::Kind::Dvbt2);
        app::Snapshot sn;
        waitFor(2, [&]() {
            radio.snapshot(sn);
            return sn.feed.outRate > 0;
        });
        check(std::fabs(radio.settings().frequency - 570e6) < 1 && !sn.feed.resampling,
              "a recording (not tunable): the dial stays on 570 MHz, its exact rate passes straight through",
              fmt("dial %.0f", radio.settings().frequency));
        radio.stop();
    }
}

}  // namespace

int main() {
    std::printf("Decoder input contract self-test\n");
    testPlan();
    testTable();
    testRadio();
    std::printf("\n%d checks, %d failed: %s\n", g_checks, g_failures, g_failures ? "FAIL" : "ALL PASS");
    return g_failures ? 1 : 0;
}
