// ============================================================================
//  TUIRadio - a terminal software-defined radio receiver, in C++11.
//  SPDX-License-Identifier: GPL-3.0-or-later
// ----------------------------------------------------------------------------
//  File:   src/decoders/DatvTv.cpp
//  Layer:  Library libtuiradio-decoders
//
//  What this file does
//  -------------------
//  DATV (DatvTv.h): the IQ mixed to the dial (when the program hands it
//  off-centre), into dtv::datv::DatvRx; its transport stream into the
//  shared TsPlayer; the overload policy shared with DVB-T2 (TvPace); what it
//  receives in the TV panel's rows and the status line.
// ============================================================================
#include "DatvTv.h"

#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstdio>
#include <limits>
#include <thread>

#include "TsPlayer.h"

namespace dec {

namespace {

typedef std::complex<float> Cf;
const double kPi = 3.14159265358979323846;
const double kNoSignalSeconds = 4;            // searching this long: "No DATV signal"
const std::size_t kDatvBlock = 16384;
const double kSameHz = 1;                     // dial / rate changes below this are none

const double kLadder[] = {25e3, 33e3, 66e3, 125e3, 250e3, 333e3, 500e3, 1e6, 1.5e6, 2e6};

std::string fmt(const char* f, double v) {
    char b[64];
    std::snprintf(b, sizeof b, f, v);
    return b;
}

// "333 kS/s", "1.5 MS/s"
std::string symbolRateText(double sr) {
    if (sr >= 1e6) return fmt("%g MS/s", sr / 1e6);
    return fmt("%g kS/s", sr / 1e3);
}

const char* standardName(dtv::datv::Standard s) {
    return s == dtv::datv::Standard::DvbS ? "DVB-S" : s == dtv::datv::Standard::DvbS2 ? "DVB-S2" : "DATV";
}

}  // namespace

const std::vector<double>& datvSymbolRates() {
    static const std::vector<double> v(kLadder, kLadder + sizeof kLadder / sizeof kLadder[0]);
    return v;
}

struct DatvDecoder::Impl {
    std::unique_ptr<dtv::datv::DatvRx> rx;
    TsPlayer player;
    double symbolRate = 0;  // 0: Auto
    dtv::datv::Standard standard = dtv::datv::Standard::Auto;
    int workers = 0;

    double rate = 0;  // the input's
    double lastDial = std::numeric_limits<double>::quiet_NaN();
    double phase = 0;  // the mixer's (dial - centre)
    std::vector<Cf> mixed;
    double elapsed = 0;  // seconds of signal (whatever the rate was)
    double tunedAt = 0;  // seconds() when this channel started
    double timestamp = 0, timestampAt = 0;

    std::vector<std::uint8_t> tsBytes;
    bool keepTs = false;
    std::vector<unsigned char> ts;

    std::string text;
    bool saidLock = false;

    TvPace pacer;
    double busySec = 0, busySignal = 0, load = 0;

    Impl(double sr, dtv::datv::Standard st, int w, bool keep) : player("DATV"), symbolRate(sr), standard(st), workers(w), keepTs(keep) {
        clearAll();
    }

    double seconds() const { return elapsed; }

    int workerCount() const {
        if (workers > 0) return workers;
        const unsigned hc = std::thread::hardware_concurrency();
        return std::max(1, static_cast<int>(hc ? hc / 2 : 2));
    }

    void clearAll() {
        rx.reset(new dtv::datv::DatvRx());
        rx->setWorkers(workerCount());
        rx->setSymbolRate(symbolRate);
        rx->setMaxSymbolRate(kDatvAutoTopRate);  // (Auto's channel holds no more; a set rate is tried as set)
        rx->setStandard(standard);
        if (rate > 0) rx->setSampleRate(rate);
        pacer.reset();
        player.setShed(false);
        player.setPaused(false);
        player.clear(false);
        saidLock = false;
        ts.clear();
        tunedAt = seconds();
    }

    bool pace(double secs) {
        const bool keep = pacer.step(secs, timestamp, load);
        const int stage = pacer.stage(), was = pacer.previousStage();
        if (pacer.changed()) {
            player.setShed(stage >= 1);
            player.setPaused(stage >= 2);
            rx->setFecIterations(stage >= 3 ? TvPace::kFecFew : TvPace::kFecFull);
            if (stage > was)
                text += "The computer is too busy for DATV (" + fmt("%.1f", pacer.lag()) + " s behind, " + fmt("%.0f", 100 * load) +
                        " % of real time): " + TvPace::stageName(stage) + "\n";
            else if (stage == 0)
                text += "DATV caught up: the picture back\n";
        }
        if (pacer.takeRestart()) rx->restart();
        return keep;
    }

    // The dial to 0 Hz (the program usually hands it there already: then
    // the samples pass as they are).
    const Cf* mix(const Cf* iq, std::size_t n, double shiftHz) {
        if (std::fabs(shiftHz) < kSameHz) return iq;
        mixed.resize(n);
        const double w = -2 * kPi * shiftHz / rate;
        const Cf step(static_cast<float>(std::cos(w)), static_cast<float>(std::sin(w)));
        Cf ph(static_cast<float>(std::cos(phase)), static_cast<float>(std::sin(phase)));
        for (std::size_t i = 0; i < n; ++i) {
            mixed[i] = iq[i] * ph;
            ph *= step;
        }
        phase = std::fmod(phase + w * static_cast<double>(n), 2 * kPi);
        return &mixed[0];
    }

    void announce() {
        std::vector<std::string> lines;
        rx->takeLog(lines);
        for (std::size_t i = 0; i < lines.size(); ++i) text += lines[i] + "\n";
        const dtv::datv::DatvStatus r = rx->status();
        if (r.state == dtv::datv::DatvStatus::Locked && r.packets > 0 && !saidLock) {
            saidLock = true;
            text += std::string(standardName(r.standard)) + " locked: " + symbolRateText(r.symbolRate) + " " + r.codeRate + "\n";
        }
        if (r.state == dtv::datv::DatvStatus::Searching && saidLock) saidLock = false;
        if (text.size() > kTvMaxTextBytes) text.erase(0, text.size() - kTvMaxTextBytes);
    }
};

// ---------------------------------------------------------------------------
DatvDecoder::DatvDecoder() : d_(new Impl(0, dtv::datv::Standard::Auto, 0, false)) {}
DatvDecoder::~DatvDecoder() {}

void DatvDecoder::reset() {
    const double sr = d_->symbolRate;
    const dtv::datv::Standard st = d_->standard;
    const int w = d_->workers;
    const bool keep = d_->keepTs;
    d_.reset();  // (the old receiver's threads gone before the new one's start)
    d_.reset(new Impl(sr, st, w, keep));
}

void DatvDecoder::process(const float*, std::size_t, double) {}

void DatvDecoder::setTimestamp(double unixSeconds) {
    d_->timestamp = unixSeconds;
    d_->timestampAt = d_->seconds();
}

void DatvDecoder::setWorkers(int n) {
    d_->workers = std::max(0, std::min(n, kTvMaxWorkers));
    d_->rx->setWorkers(d_->workerCount());
}

void DatvDecoder::setSymbolRate(double sr) {
    Impl& m = *d_;
    const double v = std::isfinite(sr) && sr > 0 ? sr : 0;
    if (v == m.symbolRate) return;
    m.symbolRate = v;
    m.rx->setSymbolRate(v);
    m.tunedAt = m.seconds();  // (searching afresh: "No DATV signal" only after kNoSignalSeconds)
}

double DatvDecoder::symbolRateSetting() const { return d_->symbolRate; }

void DatvDecoder::setStandard(dtv::datv::Standard s) {
    if (s == d_->standard) return;
    d_->standard = s;
    d_->rx->setStandard(s);
    d_->tunedAt = d_->seconds();
}

dtv::datv::Standard DatvDecoder::standardSetting() const { return d_->standard; }

InputSpec DatvDecoder::input(double dialHz) const { return datvInput(dialHz, d_->symbolRate); }

InputSpec datvInput(double dialHz, double sr) {
    InputSpec s;
    if (sr > 0) {
        s = iqInput(dialHz, sr * kDatvRollOffBand, dtv::datv::DatvRx::preferredSampleRate(sr), kDatvBlock, true);
    } else {
        s = iqInput(dialHz, kDatvAutoBandHz, kDatvAutoRate, kDatvBlock, true);
    }
    s.mode = dsp::Mode::WFM;
    s.filterHz = 0;
    return s;
}

void DatvDecoder::processIq(const std::complex<float>* iq, std::size_t n, double rate, double centerHz, double dialHz) {
    Impl& m = *d_;
    if (!n || !iq || !(rate > 0)) return;
    const std::chrono::steady_clock::time_point began = std::chrono::steady_clock::now();
    struct Timed {
        Impl& m;
        std::chrono::steady_clock::time_point t;
        double signal;
        ~Timed() {
            m.busySec += std::chrono::duration<double>(std::chrono::steady_clock::now() - t).count();
            m.busySignal += signal;
            if (m.busySignal < kTvLoadWindowSeconds) return;
            m.load = m.busySec / m.busySignal;
            m.busySec = m.busySignal = 0;
        }
    } timed{m, began, n / rate};
    if (!m.pace(n / rate)) return;  // thrown away to catch up
    if (std::fabs(rate - m.rate) >= kSameHz) {
        m.rate = rate;
        m.rx->setSampleRate(rate);
    }
    if (m.lastDial == m.lastDial && std::fabs(dialHz - m.lastDial) >= kSameHz) {  // another channel: start afresh
        m.clearAll();
        m.player.clear(true);
    }
    m.lastDial = dialHz;
    m.rx->process(m.mix(iq, n, dialHz - centerHz), n);
    m.elapsed += n / rate;
    m.tsBytes.clear();
    m.rx->takeTs(m.tsBytes);
    if (!m.tsBytes.empty() && m.keepTs && m.ts.size() < kTvMaxTsBytes) m.ts.insert(m.ts.end(), m.tsBytes.begin(), m.tsBytes.end());
    m.player.feed(m.tsBytes.empty() ? 0 : &m.tsBytes[0], m.tsBytes.size(), m.seconds());
    m.announce();
}

void DatvDecoder::takeText(std::string& out) {
    out += d_->text;
    d_->text.clear();
    d_->player.takeText(out);
}

Status DatvDecoder::status() const {
    const Impl& m = *d_;
    const dtv::datv::DatvStatus r = m.rx->status();
    const bool locked = r.state == dtv::datv::DatvStatus::Locked;
    Status s;
    s.signal = locked;
    s.locked = locked && r.packets > 0;
    s.snrDb = locked ? r.mer : 0;
    const double all = static_cast<double>(r.fecOk + r.fecBad);
    s.quality = all > 0 ? r.fecOk / all : 0;
    s.mode = "DATV";
    if (locked) s.mode = std::string(standardName(r.standard)) + " " + symbolRateText(r.symbolRate) + " " + r.codeRate;
    if (!locked) {
        const std::string what = m.symbolRate > 0 ? " at " + symbolRateText(m.symbolRate) : std::string();
        s.info = (m.seconds() - m.tunedAt > kNoSignalSeconds ? "No DATV signal" : "Searching for DVB-S / DVB-S2") + what;
    } else {
        s.info = s.mode + fmt("  MER %.1f dB", r.mer) + m.player.shownSummary();
    }
    double station = 0;
    std::string network;
    if (m.player.stationTime(station, network)) {
        s.timeValid = true;
        s.stationTime = station;
        s.station = network;
        if (m.timestamp > 0) {
            s.clockOffset = s.stationTime - (m.timestamp + (m.seconds() - m.timestampAt));
            s.clockError = 1.0;
        }
    }
    return s;
}

int DatvDecoder::audioRate() const { return d_->player.audioRate(); }
void DatvDecoder::takeAudio(std::vector<float>& stereo) { d_->player.takeAudio(stereo); }
bool DatvDecoder::takeVideoFrame(VideoFrame& f, double audioDelaySeconds) { return d_->player.takeVideoFrame(f, audioDelaySeconds); }
std::vector<Service> DatvDecoder::services() const { return d_->player.services(); }
bool DatvDecoder::selectService(unsigned id) { return d_->player.selectService(id); }
dtv::datv::DatvStatus DatvDecoder::rx() const { return d_->rx->status(); }

TvInfo DatvDecoder::tv() const {
    const Impl& m = *d_;
    TvInfo t;
    t.standard = "DATV";
    const dtv::datv::DatvStatus r = m.rx->status();
    typedef std::pair<std::string, std::string> Row;
    if (r.state != dtv::datv::DatvStatus::Locked) {
        t.signal.push_back(Row("Symbol rate", m.symbolRate > 0 ? symbolRateText(m.symbolRate) + " (set)" : std::string("Auto (25 kS/s ... 1.5 MS/s)")));
        if (!r.why.empty()) t.signal.push_back(Row("Receiver", r.why));
    } else {
        t.signal.push_back(Row("Standard", std::string(standardName(r.standard)) + (r.spectrumInverted ? ", spectrum inverted" : "")));
        t.signal.push_back(Row("Symbol rate", symbolRateText(r.symbolRate) + fmt(" (measured %.0f S/s)", r.symbolRateMeasured)));
        std::string code = r.codeRate;
        if (r.standard == dtv::datv::Standard::DvbS2)
            code += std::string(r.shortFrame ? ", short" : ", normal") + (r.pilots ? ", pilots" : "") +
                    (r.rollOff > 0 ? fmt(", roll-off %.2f", r.rollOff) : std::string());
        t.signal.push_back(Row("Code", code));
        t.signal.push_back(Row("MER", fmt("%.1f dB", r.mer)));
        t.signal.push_back(Row("Offset", fmt("%+.1f kHz", r.cfoHz / 1000)));
        if (r.standard == dtv::datv::Standard::DvbS2)
            t.signal.push_back(Row("LDPC", fmt("%.1f iterations", r.ldpcIterations) + fmt(", %.0f frames", static_cast<double>(r.frames))));
        else if (r.ber >= 0)
            t.signal.push_back(Row("BER", fmt("%.2e before Viterbi", r.ber)));
        t.signal.push_back(Row("FEC", fmt("%.0f ok, ", static_cast<double>(r.fecOk)) + fmt("%.0f bad", static_cast<double>(r.fecBad))));
        t.signal.push_back(Row("Packets", fmt("%.0f", static_cast<double>(r.packets)) + fmt(", %.0f errors", static_cast<double>(r.tsErrors))));
    }
    m.player.fillTv(t);
    if (m.pacer.stage() > 0)
        t.signal.push_back(Row("Computer", "busy (" + fmt("%.1f s behind", m.pacer.lag()) + fmt(", %.0f %% of real time): ", 100 * m.load) +
                                               TvPace::stageName(m.pacer.stage())));
    else if (m.player.skipping())
        t.signal.push_back(Row("Picture", "the computer is behind: every other picture shown"));
    m.rx->constellation(t.constellation);
    return t;
}

void DatvDecoder::setKeepTs(bool on) {
    d_->keepTs = on;
    if (!on) d_->ts.clear();
}

void DatvDecoder::takeTs(std::vector<unsigned char>& bytes) {
    bytes.insert(bytes.end(), d_->ts.begin(), d_->ts.end());
    d_->ts.clear();
}

}  // namespace dec
