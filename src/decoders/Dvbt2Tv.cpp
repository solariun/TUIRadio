// ============================================================================
//  TUIRadio - a terminal software-defined radio receiver, in C++11.
//  SPDX-License-Identifier: GPL-3.0-or-later
// ----------------------------------------------------------------------------
//  File:   src/decoders/Dvbt2Tv.cpp
//  Layer:  Library libtuiradio-decoders
//
//  DVB-T2 television: the IQ front end, the service chosen, its sound, and
//  what the receiver and the tables say.  See Dvbt2Tv.h; the receiver is in
//  src/dtv/Dvbt2Rx.
//
//  Front end.  The channel (the dial, or the TV channel it is near) is
//  mixed to 0 Hz; at 64/7 MS/s that is all, at other rates (up to 20 MS/s)
//  it is resampled to 64/7 MS/s.  The receiver tracks the rest (the
//  carrier and clock offsets, one crystal on a HackRF).
//
//  Sound.  The service chosen is the user's, else the first free-to-air one
//  with sound it can play (by logical channel number).  The sound goes out
//  as it is decoded; its PTS say which picture is due.
//
//  The transport stream, sound and picture are dec::TsPlayer's (TsPlayer.h,
//  shared with DATV: D55).
//
//  Overload (pace()).  Each IQ block's timestamp says how long it waited in
//  the radio's queue (2 s of it; beyond, the radio drops blocks and every
//  drop breaks a T2 frame).  As that grows, in stages: the pictures nothing
//  refers to are skipped (also when processIq takes 90 % of real time);
//  the picture paused; the error correction cut short (12 iterations); and
//  at 1.2 s behind, blocks are thrown away (cheaply) until the queue is
//  short, then the receiver restarts at the next P1 with its offset, clock
//  and frame shape kept.  Back down one stage per 3 s caught up.  Said in
//  the log and the TV's rows ("Computer").  Too much gain (clipping) is
//  said there too ("Gain").
// ============================================================================
#include "Dvbt2Tv.h"
#include "TsPlayer.h"

#include <algorithm>
#include <cmath>
#include <cstdio>
#include <limits>
#include <chrono>
#include <thread>

#include "dsp/Filters.h"

namespace dec {

namespace {

typedef std::complex<float> Cf;
const double kPi = 3.14159265358979323846;
const double FS = 64e6 / 7;                  // 9.142857 MS/s (8 MHz channels)
const double kMinRate = FS - 1, kMaxRate = 20.1e6;
const double kNoSignalSeconds = 4;  // searching this long: "No DVB-T2 signal"
const double kPassHz = 3.81e6, kStopHz = FS - kPassHz, kAttenDb = 50;  // 7.61 MHz occupied
const float kClipLevel = 0.98f;               // of full scale (an 8-bit converter's 127 / 128 is 0.992)
const double kClipShare = 1e-4;

std::string fmt(const char* f, double v) {
    char b[64];
    std::snprintf(b, sizeof b, f, v);
    return b;
}

// Any rate to FS: the channel mixed to 0 Hz, then (unless at FS) resampled.
struct RateConverter {
    double rate = 0;
    double phase = 0;
    bool direct = false;
    dsp::detail::Resampler resample;
    std::vector<float> re, im, ore, oim;
    std::vector<Cf> out;

    void setup(double r) {
        rate = r;
        phase = 0;
        direct = std::fabs(r - FS) <= 1;
        if (!direct) resample.setup(r, FS, kPassHz, kStopHz, kAttenDb);
    }
    void process(const Cf* iq, std::size_t n, double shiftHz) {
        re.resize(n);
        im.resize(n);
        const double w = -2 * kPi * shiftHz / rate, sc = std::cos(w), ss = std::sin(w);
        double c = std::cos(phase), sn = std::sin(phase);
        for (std::size_t i = 0; i < n; ++i) {
            float r = iq[i].real(), m = iq[i].imag();
            if (!(r == r) || std::fabs(r) > 1e30f) r = 0;  // NaN / Inf
            if (!(m == m) || std::fabs(m) > 1e30f) m = 0;
            re[i] = static_cast<float>(r * c - m * sn);
            im[i] = static_cast<float>(r * sn + m * c);
            const double t = c * sc - sn * ss;
            sn = c * ss + sn * sc;
            c = t;
            if ((i & 4095) == 4095) {  // keep the phasor on the unit circle
                const double a = std::sqrt(c * c + sn * sn);
                c /= a;
                sn /= a;
            }
        }
        phase = std::fmod(std::atan2(sn, c) + 2 * kPi, 2 * kPi);
        if (direct) {
            out.resize(n);
            for (std::size_t i = 0; i < n; ++i) out[i] = Cf(re[i], im[i]);
            return;
        }
        ore.resize(resample.maxOutput(n) + 1);
        oim.resize(resample.maxOutput(n) + 1);
        const std::size_t k = n ? resample.process(&re[0], &im[0], n, &ore[0], &oim[0]) : 0;
        out.resize(k);
        for (std::size_t i = 0; i < k; ++i) out[i] = Cf(ore[i], oim[i]);
    }
};

}  // namespace

// ---------------------------------------------------------------------------
const std::vector<TvChannel>& dvbtChannels() {
    static std::vector<TvChannel> list;
    if (list.empty()) {
        for (int n = 5; n <= 12; ++n) list.push_back(TvChannel{n, (177.5 + 7.0 * (n - 5)) * 1e6});
        for (int n = 21; n <= 48; ++n) list.push_back(TvChannel{n, (306.0 + 8.0 * n) * 1e6});
    }
    return list;
}

bool dvbtChannelNear(double hz, TvChannel& out, double within) {
    const std::vector<TvChannel>& l = dvbtChannels();
    bool found = false;
    for (std::size_t i = 0; i < l.size(); ++i)  // (the nearest: within may span two channels)
        if (std::fabs(l[i].hz - hz) <= within && (!found || std::fabs(l[i].hz - hz) < std::fabs(out.hz - hz))) {
            out = l[i];
            found = true;
        }
    return found;
}

// ---------------------------------------------------------------------------
struct Dvbt2Decoder::Impl {
    RateConverter conv;
    bool rateOk = true;
    double lastDial = std::numeric_limits<double>::quiet_NaN();
    double tunedIq = 0;  // iqSeconds() when this channel started ("no signal" after a while)
    unsigned long long iqSamples = 0;  // at FS
    double timestamp = 0, timestampIq = 0;
    int workers = 0;

    std::unique_ptr<dtv::t2::Dvbt2Rx> rx;
    std::vector<std::uint8_t> tsBytes;
    TsPlayer player;  // the transport stream: services, sound, picture (shared with DATV, D55)

    // Messages of the receiver's own.
    std::string text;
    bool saidLock = false;

    bool keepTs = false;
    std::vector<unsigned char> ts;

    // Load: the time processIq takes against the signal's, over a second
    // of signal.  Above kBusyOn the radio's queue grows and it drops
    // samples (each drop breaks a T2 frame): the picture sheds work first.
    double busySec = 0, busySignal = 0, load = 0;
    TvPace pacer;  // the overload policy (shared with DATV)
    // Clipping: samples at the converter's ends, over the same second.  More
    // than 1 in 10000 spoils 256QAM (an antenna amplifier with the radio's
    // gain up): said, with what to do.
    unsigned long long clipped = 0, clipSeen = 0;
    bool beyondScale = false;  // a sample past full scale: not a converter's (a file, a test), no claim
    double clipShare = 0;
    bool clipping = false, saidClip = false;

    Impl() : player("DVB-T2") { clearAll(); }

    // Once per block: false when it is thrown away to catch up.
    bool pace(double secs) {
        const bool keep = pacer.step(secs, timestamp, load);
        const int stage = pacer.stage(), was = pacer.previousStage();
        if (pacer.changed()) {
            player.setShed(stage >= 1);
            player.setPaused(stage >= 2);
            rx->setFecIterations(stage >= 3 ? TvPace::kFecFew : TvPace::kFecFull);
            if (stage > was)
                text += "The computer is too busy for DVB-T2 (" + fmt("%.1f", pacer.lag()) + " s behind, " + fmt("%.0f", 100 * load) +
                        " % of real time): " + TvPace::stageName(stage) + "\n";
            else if (stage == 0)
                text += "DVB-T2 caught up: the picture back\n";
        }
        if (pacer.takeRestart()) rx->restart();
        return keep;
    }

    double iqSeconds() const { return static_cast<double>(iqSamples) / FS; }

    int workerCount() const {
        if (workers > 0) return workers;
        const unsigned hc = std::thread::hardware_concurrency();
        return std::max(1, static_cast<int>(hc ? hc / 2 : 2));
    }

    void clearAll() {
        rx.reset(new dtv::t2::Dvbt2Rx());
        rx->setWorkers(workerCount());
        pacer.reset();
        player.setShed(false);
        player.setPaused(false);
        player.clear(false);
        conv.rate = 0;
        saidLock = false;
        ts.clear();
        tunedIq = iqSeconds();
    }

    // The receiver's own log lines and its lock (the player says the rest).
    void announce() {
        std::vector<std::string> lines;
        rx->takeLog(lines);
        for (std::size_t i = 0; i < lines.size(); ++i) text += lines[i] + "\n";
        const dtv::t2::Dvbt2Status r = rx->status();
        if (r.state == dtv::t2::Dvbt2Status::Locked && r.packets > 0 && !saidLock) {
            saidLock = true;
            text += "Transport stream locked\n";
        }
        if (r.state == dtv::t2::Dvbt2Status::Searching && saidLock) saidLock = false;
        if (text.size() > kTvMaxTextBytes) text.erase(0, text.size() - kTvMaxTextBytes);
    }
};

// ---------------------------------------------------------------------------
Dvbt2Decoder::Dvbt2Decoder() : d_(new Impl) {}
Dvbt2Decoder::~Dvbt2Decoder() {}

void Dvbt2Decoder::reset() {
    const bool keep = d_->keepTs;
    const int w = d_->workers;
    d_.reset(new Impl);
    d_->keepTs = keep;
    d_->workers = w;
    d_->rx->setWorkers(d_->workerCount());
}

void Dvbt2Decoder::process(const float*, std::size_t, double) {}

void Dvbt2Decoder::setTimestamp(double unixSeconds) {
    d_->timestamp = unixSeconds;
    d_->timestampIq = d_->iqSeconds();
}

void Dvbt2Decoder::setWorkers(int n) {
    d_->workers = std::max(0, std::min(n, kTvMaxWorkers));
    d_->rx->setWorkers(d_->workerCount());
}

void Dvbt2Decoder::processIq(const std::complex<float>* iq, std::size_t n, double rate, double centerHz, double dialHz) {
    Impl& m = *d_;
    if (!n || !iq) return;
    const std::chrono::steady_clock::time_point began = std::chrono::steady_clock::now();
    struct Timed {
        Impl& m;
        std::chrono::steady_clock::time_point t;
        double signal;
        ~Timed() {
            if (!(signal > 0)) return;
            m.busySec += std::chrono::duration<double>(std::chrono::steady_clock::now() - t).count();
            m.busySignal += signal;
            if (m.busySignal < kTvLoadWindowSeconds) return;
            m.load = m.busySec / m.busySignal;
            m.busySec = m.busySignal = 0;
            m.clipShare = m.clipSeen ? static_cast<double>(m.clipped) / static_cast<double>(m.clipSeen) : 0;
            m.clipped = m.clipSeen = 0;
            m.clipping = m.clipShare > kClipShare && !m.beyondScale;
            m.beyondScale = false;
            if (m.clipping && !m.saidClip) {
                m.text += "The signal is too strong: it clips the receiver (" + fmt("%.2f", 100 * m.clipShare) + " % of samples). Lower the gain (g)\n";
                m.saidClip = true;
            }
        }
    } timed{m, began, rate > 0 ? n / rate : 0};
    if (rate > 0 && !m.pace(n / rate)) return;  // thrown away to catch up
    for (std::size_t i = 0; i < n; ++i) {
        const float a = std::max(std::fabs(iq[i].real()), std::fabs(iq[i].imag()));
        if (a >= kClipLevel) {
            ++m.clipped;
            if (a > 1.001f) m.beyondScale = true;
        }
    }
    m.clipSeen += n;
    if (!(rate >= kMinRate && rate <= kMaxRate)) {
        m.rateOk = false;
        return;
    }
    m.rateOk = true;
    if (m.lastDial == m.lastDial && std::fabs(dialHz - m.lastDial) > 1) {  // another channel: start afresh
        m.clearAll();
        m.player.clear(true);
    }
    m.lastDial = dialHz;
    double target = dialHz;
    TvChannel ch;
    if (dvbtChannelNear(dialHz, ch)) target = ch.hz;
    if (m.conv.rate != rate) {
        m.conv.setup(rate);
        m.rx->setRfHz(target);
    }
    m.conv.process(iq, n, target - centerHz);
    if (!m.conv.out.empty()) {
        m.rx->process(&m.conv.out[0], m.conv.out.size());
        m.iqSamples += m.conv.out.size();
    }
    m.tsBytes.clear();
    m.rx->takeTs(m.tsBytes);
    if (!m.tsBytes.empty()) {
        if (m.keepTs && m.ts.size() < kTvMaxTsBytes) m.ts.insert(m.ts.end(), m.tsBytes.begin(), m.tsBytes.end());
    }
    m.player.feed(m.tsBytes.empty() ? 0 : &m.tsBytes[0], m.tsBytes.size(), m.iqSeconds());
    m.announce();
}

double Dvbt2Decoder::clockErrorPpm() const {
    const dtv::t2::Dvbt2Status r = d_->rx->status();
    if (r.state != dtv::t2::Dvbt2Status::Locked || !std::isfinite(r.clockPpm)) return std::numeric_limits<double>::quiet_NaN();
    return r.clockPpm;
}

void Dvbt2Decoder::takeText(std::string& out) {
    out += d_->text;
    d_->text.clear();
    d_->player.takeText(out);
}

Status Dvbt2Decoder::status() const {
    const Impl& m = *d_;
    const dtv::t2::Dvbt2Status r = m.rx->status();
    Status s;
    s.signal = r.state >= dtv::t2::Dvbt2Status::Signalling;
    s.locked = r.state == dtv::t2::Dvbt2Status::Locked && r.packets > 0;
    s.snrDb = r.state == dtv::t2::Dvbt2Status::Locked ? r.mer : 0;
    const double all = static_cast<double>(r.fecOk + r.fecBad);
    s.quality = all > 0 ? r.fecOk / all : 0;
    s.mode = "DVB-T2";
    if (r.l1) {
        char b[96];
        std::snprintf(b, sizeof b, "DVB-T2 %dK %s PP%d", r.shape.fft / 1024, dtv::t2::guardName(r.shape.guard), r.shape.pp);
        s.mode = b;
    }
    if (!m.rateOk) {
        s.info = "DVB-T2 needs a receiver of about 9 MS/s, such as a HackRF (Device menu)";
    } else if (r.state == dtv::t2::Dvbt2Status::Searching) {
        // In plain words (the receiver's own reason is a signal row, tv()):
        // after a few seconds with nothing, say so.
        TvChannel ch;
        const std::string where = m.lastDial == m.lastDial && dvbtChannelNear(m.lastDial, ch)
                                      ? fmt(" on TV %.0f", ch.number) + fmt(" (%.1f MHz)", ch.hz / 1e6)
                                      : std::string();
        s.info = (m.iqSeconds() - m.tunedIq > kNoSignalSeconds ? "No DVB-T2 signal" : "Searching for DVB-T2") + where;
    } else if (!s.locked) {
        s.info = "DVB-T2: reading its signalling";
    } else {
        s.info = s.mode;
        for (std::size_t i = 0; i < r.post.plps.size(); ++i)
            if (r.post.plps[i].id == r.plp) {
                const dtv::t2::PlpInfo& p = r.post.plps[i];
                s.info += std::string(" ") + dtv::t2::modName(p.mod) + " " +
                          dtv::t2::codeRateName(static_cast<dtv::t2::CodeRate>(p.cod));
            }
        s.info += fmt("  MER %.1f dB", r.mer);
        s.info += m.player.shownSummary();
    }
    double station = 0;
    std::string network;
    if (m.player.stationTime(station, network)) {
        s.timeValid = true;
        // (DVB's TDT / TOT carry UTC)
        s.stationTime = station;
        s.station = network;
        if (m.timestamp > 0) {
            s.clockOffset = s.stationTime - (m.timestamp + (m.iqSeconds() - m.timestampIq));
            s.clockError = 1.0;
        }
    }
    return s;
}

int Dvbt2Decoder::audioRate() const { return d_->player.audioRate(); }
void Dvbt2Decoder::takeAudio(std::vector<float>& stereo) { d_->player.takeAudio(stereo); }
bool Dvbt2Decoder::takeVideoFrame(VideoFrame& f, double audioDelaySeconds) { return d_->player.takeVideoFrame(f, audioDelaySeconds); }
std::vector<Service> Dvbt2Decoder::services() const { return d_->player.services(); }
bool Dvbt2Decoder::selectService(unsigned id) { return d_->player.selectService(id); }

dtv::t2::Dvbt2Status Dvbt2Decoder::rx() const { return d_->rx->status(); }

TvInfo Dvbt2Decoder::tv() const {
    const Impl& m = *d_;
    TvInfo t;
    t.standard = "DVB-T2";
    const dtv::t2::Dvbt2Status r = m.rx->status();
    typedef std::pair<std::string, std::string> Row;
    if (r.state < dtv::t2::Dvbt2Status::Locked && !r.why.empty()) t.signal.push_back(Row("Receiver", r.why));
    if (r.state >= dtv::t2::Dvbt2Status::Signalling && r.l1) {
        t.signal.push_back(Row("Frame", fmt("%.0fK", r.shape.fft / 1024.0) + (r.shape.extended ? " ext" : "") + ", guard " +
                                            dtv::t2::guardName(r.shape.guard) + fmt(", PP%.0f", r.shape.pp)));
        for (std::size_t i = 0; i < r.post.plps.size(); ++i)
            if (r.post.plps[i].id == r.plp) {
                const dtv::t2::PlpInfo& p = r.post.plps[i];
                t.signal.push_back(Row("PLP " + std::to_string(p.id),
                                       std::string(dtv::t2::modName(p.mod)) + " " +
                                           dtv::t2::codeRateName(static_cast<dtv::t2::CodeRate>(p.cod)) +
                                           (p.fecType ? ", 64K" : ", 16K") + (p.rotation ? ", rotated" : "")));
            }
    }
    if (r.state == dtv::t2::Dvbt2Status::Locked) {
        t.signal.push_back(Row("MER", fmt("%.1f dB", r.mer)));
        t.signal.push_back(Row("Offset", fmt("%+.1f kHz", r.cfoHz / 1000) + fmt(", clock %+.1f ppm", r.clockPpm)));
        t.signal.push_back(Row("LDPC", fmt("%.1f iterations", r.ldpcIterations) + fmt(", BCH fixed %.0f", static_cast<double>(r.bchFixed))));
        t.signal.push_back(Row("FEC blocks", fmt("%.0f ok, ", static_cast<double>(r.fecOk)) + fmt("%.0f bad", static_cast<double>(r.fecBad))));
        t.signal.push_back(Row("Packets", fmt("%.0f", static_cast<double>(r.packets))));
    }
    m.player.fillTv(t);
    if (m.clipping)
        t.signal.push_back(Row("Gain", "too high: " + fmt("%.2f", 100 * m.clipShare) + " % of samples clip; lower it (g)"));
    if (m.pacer.stage() > 0)
        t.signal.push_back(Row("Computer", "busy (" + fmt("%.1f s behind", m.pacer.lag()) + fmt(", %.0f %% of real time): ", 100 * m.load) +
                                               TvPace::stageName(m.pacer.stage()) +
                                               (m.pacer.skippedSeconds() > 0 ? fmt("; %.1f s of signal skipped", m.pacer.skippedSeconds()) : std::string())));
    else if (m.player.skipping())
        t.signal.push_back(Row("Picture", "the computer is behind: every other picture shown"));
    m.rx->constellation(t.constellation);
    return t;
}

void Dvbt2Decoder::setKeepTs(bool on) {
    d_->keepTs = on;
    if (!on) d_->ts.clear();
}

void Dvbt2Decoder::takeTs(std::vector<unsigned char>& bytes) {
    bytes.insert(bytes.end(), d_->ts.begin(), d_->ts.end());
    d_->ts.clear();
}

}  // namespace dec
