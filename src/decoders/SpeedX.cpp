// ============================================================================
//  tuiradio-decoders - reusable C++11 decoders for radio text and picture
//  modes (part of TUIRadio, https://github.com/solariun/TUIRadio).
//  SPDX-License-Identifier: GPL-3.0-or-later
// ----------------------------------------------------------------------------
//  File:   src/decoders/SpeedX.cpp
//  Layer:  Library libtuiradio-decoders
//
//  What this file does
//  -------------------
//  The SpeedX monitor of SpeedX.h: the input brought to the profile's form,
//  SpeedX's streaming receiver, and the link layer read as a listener.
//
//      dec::SpeedxDecoder sx;
//      sx.process(audio, n, 48000);
//
//  How it fits in
//  --------------
//  Uses SpeedX (external/SpeedX, MIT): speedx:: (the physical layer),
//  sxlink:: (the link's message formats and ladder), sxlive::StreamReceiver;
//  libtuiradio-dsp's FirDecimator and Resampler; Ax25.h to read AX.25
//  frames carried as datagrams.  The link-layer reading follows SpeedX's
//  src/link/Engine.cpp (onData, deliverSlots, onBroadcast), done for every
//  pair of stations instead of for one.
//
//  Contributing
//  ------------
//  Keep the reading in step with SpeedX's docs/PROTOCOL.md §5.2; never
//  change the submodule from here.
// ============================================================================
#include "SpeedX.h"

#include <algorithm>
#include <cmath>
#include <condition_variable>
#include <cstdio>
#include <deque>
#include <limits>
#include <map>
#include <mutex>
#include <thread>

#include "Ax25.h"
#include "dsp/DspCommon.h"
#include "dsp/Filters.h"
#include "link/Engine.h"
#include "link/Ladder.h"
#include "link/Phy.h"
#include "live/StreamReceiver.h"
#include "speedx/Floor.h"
#include "speedx/Harq.h"
#include "speedx/Ofdm.h"

namespace dec {

namespace {

const double kPi = 3.14159265358979323846;
const char* const kProfiles[] = {"hf2750", "fm-voice", "fm-data", "sdr-25", "sdr-50", "sdr-100"};
const std::size_t kMaxKept = 2000;      // bursts and datagrams kept for take*()
const std::size_t kMaxStations = 512;   // stations and streams

std::string fmt(const char* f, double v) {
    char b[64];
    std::snprintf(b, sizeof b, f, v);
    return b;
}

// Bytes as text: printable ASCII as it is, the rest as '.', at most `max`.
std::string preview(const std::vector<std::uint8_t>& b, std::size_t max) {
    std::string s;
    for (std::size_t i = 0; i < b.size() && i < max; ++i) s += b[i] >= 0x20 && b[i] < 0x7f ? static_cast<char>(b[i]) : '.';
    if (b.size() > max) s += "...";
    return s;
}

std::string hexOf(const std::vector<std::uint8_t>& b, std::size_t max) {
    std::string s;
    char x[4];
    for (std::size_t i = 0; i < b.size() && i < max; ++i) {
        std::snprintf(x, sizeof x, "%02X", b[i]);
        if (i) s += ' ';
        s += x;
    }
    if (b.size() > max) s += " ...";
    return s;
}

}  // namespace

std::vector<std::string> speedxProfiles() { return std::vector<std::string>(kProfiles, kProfiles + 6); }

bool speedxProfileIsIq(const std::string& name) {
    const speedx::Profile* p = speedx::profileNamed(name);
    return p && p->iq;
}

SpeedxBurstInfo::SpeedxBurstInfo()
    : time(0), floor(false), headerOk(false), isShort(false), shortOk(false), level(0), kind(0), increment(false), source(0), destination(0),
      codewords(0), codewordsOk(0), snrDb(0), offsetHz(0) {}

struct SpeedxDecoder::Impl {
    // One direction of one pair of stations (src -> dst): the slots and the datagram stream.
    struct Stream {
        Stream() : synced(false), expect(0), inDatagram(false), want(0), unplaced(0) {}
        bool synced;  // the stream's start is known (a CALL / ACCEPT, or slot 0)
        std::uint32_t expect;
        std::map<std::uint32_t, std::vector<std::uint8_t> > got;
        bool inDatagram;
        std::size_t want;
        std::vector<std::uint8_t> partial;
        std::vector<speedx::SoftCodeword> stored;  // the last data burst's failed codewords (z 0: nothing kept)
        unsigned unplaced;                         // slots heard before the stream's start was known
        void restart() {
            synced = true;
            expect = 0;
            got.clear();
            inDatagram = false;
            want = 0;
            partial.clear();
            stored.clear();
        }
    };

    Impl()
        : prof(&speedx::hf2750()), floor(true), audioRate(0), iqRate(0), iqShift(0), mixPhase(0), quarter(0), decimating(false), unixOffset(kNaN()),
          lastSnr(0), lastHeard(-1e9), threaded(true), stopping(false), working(false), pushed(0), deaf(0), behindSeconds(0), snapNow(0),
          snapBusy(false), snapPending(0) {
        build();
    }
    ~Impl() { stopWorker(); }
    static double kNaN() { return std::numeric_limits<double>::quiet_NaN(); }

    const speedx::Profile* prof;
    bool floor;
    std::unique_ptr<sxlive::StreamReceiver> rx;
    // audio to 48 kHz
    double audioRate;
    dsp::detail::Resampler audioRs;
    std::vector<float> aIn, aOut;
    // IQ to the profile's real form
    double iqRate, iqShift;
    double mixPhase;
    unsigned quarter;  // the output's quarter-turn counter (the band moved back up by rate / 4)
    bool decimating;
    dsp::detail::FirDecimator decim;
    dsp::detail::Resampler iqRs;
    std::vector<float> re, im, dre, dim, ore, oim, real;
    // clock: Unix time = stream time + offset (NaN: none given)
    double unixOffset;
    // the link as heard
    std::map<unsigned, SpeedxStation> stations;
    std::map<unsigned, Stream> streams;       // key src << 12 | dst
    std::map<unsigned, unsigned> sessions;    // key (lower hash) << 12 | higher: the session id
    std::deque<SpeedxBurstInfo> bursts;
    std::deque<SpeedxDatagram> datagrams;
    std::string text;
    double lastSnr, lastHeard;
    // The receiver's own thread: a burst can take SpeedX's receiver seconds to
    // decode (a floor burst's search), so the profile-form samples wait in a
    // queue (30 s at most; older ones are dropped, the receiver's clock kept by
    // pushDeaf) and the program's decoder thread never waits.  `m` guards the
    // queue and everything the worker publishes (the link state, results,
    // the snapshot below).
    bool threaded;
    std::thread worker;
    mutable std::mutex m;
    std::condition_variable cv, idle;
    std::deque<float> queue;
    bool stopping, working;
    long long pushed;       // samples given since build() (the clock setTimestamp uses)
    long long deaf;         // samples dropped from the queue, owed to the receiver's clock
    double behindSeconds;   // the seconds dropped in all
    double snapNow;
    bool snapBusy;
    std::size_t snapPending;

    void stopWorker() {
        {
            std::lock_guard<std::mutex> lock(m);
            stopping = true;
        }
        cv.notify_all();
        if (worker.joinable()) worker.join();
        std::lock_guard<std::mutex> lock(m);
        stopping = false;
        queue.clear();
        deaf = 0;
        working = false;
    }

    void build() {
        sxlive::StreamReceiver::Config c;
        c.profile = prof;
        c.floor = floor && prof == &speedx::hf2750();
        rx.reset(new sxlive::StreamReceiver(c));
        audioRate = 0;
        iqRate = 0;
        pushed = 0;
        snapNow = 0;
        snapBusy = false;
        snapPending = 0;
    }
    double streamTime(double t) const { return unixOffset == unixOffset ? t + unixOffset : t; }
};

SpeedxDecoder::SpeedxDecoder() : impl_(new Impl), hex_(false), burstLines_(true), bursts_(0), datagrams_(0) {}

SpeedxDecoder::~SpeedxDecoder() { impl_->stopWorker(); }

void SpeedxDecoder::reset() {
    const speedx::Profile* p = impl_->prof;
    const bool f = impl_->floor, t = impl_->threaded;
    impl_->stopWorker();
    impl_.reset(new Impl);
    impl_->prof = p;
    impl_->floor = f;
    impl_->threaded = t;
    impl_->build();
    bursts_ = datagrams_ = 0;
}

bool SpeedxDecoder::setProfile(const std::string& name) {
    const speedx::Profile* p = speedx::profileNamed(name);
    if (!p) return false;
    if (p != impl_->prof) {
        impl_->stopWorker();
        impl_->prof = p;
        impl_->build();
    }
    return true;
}

void SpeedxDecoder::setThreaded(bool on) {
    if (on == impl_->threaded) return;
    impl_->stopWorker();
    impl_->threaded = on;
}

void SpeedxDecoder::finish() {
    Impl& d = *impl_;
    std::unique_lock<std::mutex> lock(d.m);
    d.idle.wait(lock, [&d] { return (d.queue.empty() && !d.working) || !d.worker.joinable(); });
}

unsigned SpeedxDecoder::burstCount() const {
    std::lock_guard<std::mutex> lock(impl_->m);
    return bursts_;
}

unsigned SpeedxDecoder::datagramCount() const {
    std::lock_guard<std::mutex> lock(impl_->m);
    return datagrams_;
}

double SpeedxDecoder::secondsBehind() const {
    std::lock_guard<std::mutex> lock(impl_->m);
    return impl_->behindSeconds + impl_->queue.size() / static_cast<double>(impl_->prof->rate);
}

std::string SpeedxDecoder::profile() const { return impl_->prof->name ? impl_->prof->name : "?"; }

void SpeedxDecoder::setFloor(bool on) {
    if (on == impl_->floor) return;
    impl_->stopWorker();
    impl_->floor = on;
    impl_->build();
}

InputSpec SpeedxDecoder::input(double dialHz) const {
    const speedx::Profile* p = impl_->prof;
    if (!p || !p->iq) return inputFor(Kind::SpeedX, dialHz);
    const double pr = static_cast<double>(p->rate);
    InputSpec s = iqInput(dialHz + pr / 4, pr / 2, pr, 2048, false);
    s.mode = dialHz > 30e6 ? dsp::Mode::NFM : dsp::Mode::USB;
    s.filterHz = dialHz > 30e6 ? 12500 : 3000;
    return s;
}

bool SpeedxDecoder::wantsIq() const { return impl_->prof->iq; }

double SpeedxDecoder::audioCenterHz() const { return impl_->prof->iq ? 0 : (impl_->prof->lowHz() + impl_->prof->highHz()) / 2; }

void SpeedxDecoder::setTimestamp(double unixSeconds) {
    if (!std::isfinite(unixSeconds)) return;
    std::lock_guard<std::mutex> lock(impl_->m);
    impl_->unixOffset = unixSeconds - impl_->pushed / static_cast<double>(impl_->prof->rate);
}

void SpeedxDecoder::takeText(std::string& out) {
    std::lock_guard<std::mutex> lock(impl_->m);
    out += impl_->text;
    impl_->text.clear();
}

void SpeedxDecoder::takeBursts(std::vector<SpeedxBurstInfo>& out) {
    std::lock_guard<std::mutex> lock(impl_->m);
    out.insert(out.end(), impl_->bursts.begin(), impl_->bursts.end());
    impl_->bursts.clear();
}

void SpeedxDecoder::takeDatagrams(std::vector<SpeedxDatagram>& out) {
    std::lock_guard<std::mutex> lock(impl_->m);
    out.insert(out.end(), impl_->datagrams.begin(), impl_->datagrams.end());
    impl_->datagrams.clear();
}

std::vector<SpeedxStation> SpeedxDecoder::stations() const {
    std::lock_guard<std::mutex> lock(impl_->m);
    std::vector<SpeedxStation> v;
    for (std::map<unsigned, SpeedxStation>::const_iterator it = impl_->stations.begin(); it != impl_->stations.end(); ++it) v.push_back(it->second);
    return v;
}

std::string SpeedxDecoder::stationName(unsigned hash) const {
    std::lock_guard<std::mutex> lock(impl_->m);
    return nameOf(hash);
}

std::string SpeedxDecoder::nameOf(unsigned hash) const {
    if (hash == 0xFFF) return "everyone";
    std::map<unsigned, SpeedxStation>::const_iterator it = impl_->stations.find(hash);
    if (it != impl_->stations.end() && !it->second.callsign.empty()) return it->second.callsign;
    char b[8];
    std::snprintf(b, sizeof b, "#%03X", hash & 0xFFF);
    return b;
}

Status SpeedxDecoder::status() const {
    Status s;
    const Impl& d = *impl_;
    std::lock_guard<std::mutex> lock(d.m);
    const double now = d.snapNow;
    s.signal = d.snapBusy;
    s.locked = now - d.lastHeard < 30;
    s.snrDb = d.lastSnr;
    s.characters = datagrams_;
    s.mode = std::string("SpeedX ") + (d.prof->name ? d.prof->name : "");
    std::string who;
    int n = 0;
    for (std::map<unsigned, SpeedxStation>::const_iterator it = d.stations.begin(); it != d.stations.end() && n < 4; ++it, ++n)
        who += (n ? ", " : "") + nameOf(it->first);
    s.info = s.mode + fmt(" \xC2\xB7 %.0f bursts", bursts_) + fmt(", %.0f datagrams", datagrams_) + (who.empty() ? std::string() : " \xC2\xB7 " + who);
    if (d.snapPending) s.info += " \xC2\xB7 receiving";
    const double behind = d.behindSeconds + d.queue.size() / static_cast<double>(d.prof->rate);
    if (behind > 2) s.info += fmt(" \xC2\xB7 %.0f s behind", behind);
    return s;
}

// ------------------------------------------------------------------ input --

void SpeedxDecoder::process(const float* audio, std::size_t n, double rate) {
    Impl& d = *impl_;
    if (d.prof->iq || !audio || n == 0 || !(rate >= 8000 && rate <= 384000)) return;
    if (rate == 48000) {
        push(audio, n);
        return;
    }
    if (rate != d.audioRate) {
        d.audioRate = rate;
        const double ny = std::min(rate, 48000.0) / 2;
        d.audioRs.setup(rate, 48000, std::min(ny * 0.9, d.prof->highHz() + 200), ny, 60);
    }
    d.aIn.assign(audio, audio + n);
    d.aOut.resize(d.audioRs.maxOutput(n) + 1);
    const std::size_t m = d.audioRs.process(&d.aIn[0], 0, n, &d.aOut[0], 0);
    if (m) push(&d.aOut[0], m);
}

void SpeedxDecoder::processIq(const std::complex<float>* iq, std::size_t n, double rate, double centerHz, double dialHz) {
    Impl& d = *impl_;
    if (!d.prof->iq || !iq || n == 0 || !(rate >= 64000 && rate <= 100e6) || !std::isfinite(centerHz) || !std::isfinite(dialHz)) return;
    const double pr = d.prof->rate;
    // The band, lowHz..highHz above the dial, is moved to -pr/4 .. +pr/4 around 0 Hz (the dial
    // to -pr/4), low-passed there (what would fold onto it is stopped) and resampled to pr, then
    // moved back up by pr/4 (a quarter turn a sample): the positive band alone, whose real part
    // is the profile's real form.
    const double need = std::max(std::fabs(d.prof->lowHz() - pr / 4), std::fabs(d.prof->highHz() - pr / 4)) + 0.01 * pr;
    const double shift = dialHz - centerHz + pr / 4;
    if (rate != d.iqRate) {
        d.iqRate = rate;
        d.mixPhase = 0;
        d.quarter = 0;
        const int dec = std::max(1, static_cast<int>(std::floor(rate / (4 * pr))));
        d.decimating = dec > 1;
        const double mid = rate / dec;
        if (d.decimating) d.decim.setup(dsp::detail::designLowPass(rate, need, mid - pr / 2, 60, 511), dec);
        d.iqRs.setup(mid, pr, need, std::min(pr / 2, pr / 4 + (pr / 4 - need) + 0.02 * pr), 60);
    }
    d.iqShift = shift;
    d.re.resize(n);
    d.im.resize(n);
    const double w = -2 * kPi * shift / rate, sc = std::cos(w), ss = std::sin(w);
    double c = std::cos(d.mixPhase), sn = std::sin(d.mixPhase);
    for (std::size_t i = 0; i < n; ++i) {
        float r = iq[i].real(), m = iq[i].imag();
        if (!(r == r) || std::fabs(r) > 1e30f) r = 0;
        if (!(m == m) || std::fabs(m) > 1e30f) m = 0;
        d.re[i] = static_cast<float>(r * c - m * sn);
        d.im[i] = static_cast<float>(r * sn + m * c);
        const double t = c * sc - sn * ss;
        sn = c * ss + sn * sc;
        c = t;
    }
    d.mixPhase = std::fmod(std::atan2(sn, c) + 2 * kPi, 2 * kPi);
    const float* inRe = &d.re[0];
    const float* inIm = &d.im[0];
    std::size_t m = n;
    if (d.decimating) {
        d.dre.resize(d.decim.maxOutput(n));
        d.dim.resize(d.decim.maxOutput(n));
        m = d.decim.process(&d.re[0], &d.im[0], n, &d.dre[0], &d.dim[0]);
        if (!m) return;
        inRe = &d.dre[0];
        inIm = &d.dim[0];
    }
    d.ore.resize(d.iqRs.maxOutput(m) + 1);
    d.oim.resize(d.iqRs.maxOutput(m) + 1);
    const std::size_t k = d.iqRs.process(inRe, inIm, m, &d.ore[0], &d.oim[0]);
    d.real.resize(k);
    for (std::size_t i = 0; i < k; ++i) {
        // Re(z * j^q): q = 0: re, 1: -im, 2: -re, 3: im
        const unsigned q = d.quarter++ & 3;
        d.real[i] = q == 0 ? d.ore[i] : q == 1 ? -d.oim[i] : q == 2 ? -d.ore[i] : d.oim[i];
    }
    if (k) push(&d.real[0], k);
}

// ------------------------------------------------------------- the link --

void SpeedxDecoder::push(const float* x, std::size_t n) {
    Impl& d = *impl_;
    // (NaN / Inf would poison the receiver's FFTs and its noise estimate)
    std::vector<float> clean(x, x + n);
    for (std::size_t i = 0; i < n; ++i)
        if (!std::isfinite(clean[i]) || std::fabs(clean[i]) > 1e6f) clean[i] = 0;
    if (!d.threaded) {
        {
            std::lock_guard<std::mutex> lock(d.m);
            d.pushed += static_cast<long long>(n);
        }
        work(&clean[0], n);
        return;
    }
    {
        std::lock_guard<std::mutex> lock(d.m);
        d.pushed += static_cast<long long>(n);
        d.queue.insert(d.queue.end(), clean.begin(), clean.end());
        const std::size_t cap = static_cast<std::size_t>(30.0 * d.prof->rate);
        if (d.queue.size() > cap) {  // the receiver is 30 s behind: the oldest go (its clock is kept)
            const std::size_t drop = d.queue.size() - cap;
            d.queue.erase(d.queue.begin(), d.queue.begin() + static_cast<long>(drop));
            d.deaf += static_cast<long long>(drop);
            d.behindSeconds += drop / static_cast<double>(d.prof->rate);
        }
        if (!d.worker.joinable()) {
            Impl* p = &d;
            SpeedxDecoder* self = this;
            d.worker = std::thread([p, self]() {
                std::vector<float> chunk;
                for (;;) {
                    long long deafNow = 0;
                    {
                        std::unique_lock<std::mutex> lock(p->m);
                        p->working = false;
                        p->idle.notify_all();
                        p->cv.wait(lock, [p] { return p->stopping || !p->queue.empty() || p->deaf > 0; });
                        if (p->stopping) return;
                        const std::size_t take = std::min(p->queue.size(), static_cast<std::size_t>(0.25 * p->prof->rate));
                        chunk.assign(p->queue.begin(), p->queue.begin() + static_cast<long>(take));
                        p->queue.erase(p->queue.begin(), p->queue.begin() + static_cast<long>(take));
                        deafNow = p->deaf;
                        p->deaf = 0;
                        p->working = true;
                    }
                    if (deafNow > 0) p->rx->pushDeaf(static_cast<std::size_t>(deafNow));
                    if (!chunk.empty()) self->work(&chunk[0], chunk.size());
                }
            });
        }
    }
    d.cv.notify_one();
}

// The receiver's work on samples in the profile's form (the worker, or the caller when not threaded).
void SpeedxDecoder::work(const float* x, std::size_t n) {
    Impl& d = *impl_;
    d.rx->push(x, n);
    const std::vector<sxlink::Rx> heard = d.rx->poll();
    std::lock_guard<std::mutex> lock(d.m);
    d.snapNow = d.rx->now();
    d.snapBusy = d.rx->busy();
    d.snapPending = d.rx->pending();
    for (std::size_t r = 0; r < heard.size(); ++r) {
        const sxlink::Rx& rx = heard[r];
        const speedx::Burst& b = rx.burst;
        SpeedxBurstInfo info;
        info.time = d.streamTime(rx.end);
        info.floor = rx.floor;
        info.headerOk = b.headerOk;
        info.snrDb = std::isfinite(b.snrDb) ? b.snrDb : 0;
        info.offsetHz = std::isfinite(b.offsetHz) ? b.offsetHz : 0;
        ++bursts_;
        d.lastSnr = info.snrDb;
        d.lastHeard = rx.end;
        std::string line = fmt("[%8.1f s] ", rx.end);
        if (!b.headerOk) {
            info.what = "a burst whose header was lost";
            line += std::string(rx.floor ? "floor " : "") + "burst, header lost" + fmt(" \xC2\xB7 SNR %.1f dB", info.snrDb);
        } else {
            const speedx::Header& h = b.header;
            info.level = h.level;
            info.kind = static_cast<int>(h.flags & 3);
            info.increment = (h.flags & speedx::kIncrement) != 0;
            info.source = h.source & 0xFFF;
            info.destination = h.destination & 0xFFF;
            info.isShort = h.codewords == 0;
            info.shortOk = b.shortOk;
            info.codewords = h.codewords;
            if (b.shortOk) info.shortData = b.shortData;
            if (rx.floor) {
                const speedx::FloorLevel* fl = speedx::floorLevelByNumber(h.level);
                info.levelName = fl ? fl->name : fmt("F%.0f", h.level);
            } else {
                const speedx::Level* l = speedx::levelByNumber(h.level);
                info.levelName = l ? std::string("L") + fmt("%.0f ", h.level) + l->name : fmt("L%.0f", h.level);
            }
            // the station
            if (d.stations.size() < kMaxStations || d.stations.count(info.source)) {
                SpeedxStation& st = d.stations[info.source];
                st.hash = info.source;
                ++st.bursts;
                st.lastHeard = info.time;
                st.snrDb = info.snrDb;
            }
            static const char* const kKinds[4] = {"data", "ACK", "broadcast", "control"};
            const unsigned pairKey = std::min(info.source, info.destination) << 12 | std::max(info.source, info.destination);
            std::vector<SpeedxDatagram> got;
            if (info.isShort) {
                if (!b.shortOk) {
                    info.what = "short burst, its payload lost";
                } else if (info.kind == sxlink::kAck) {
                    std::uint8_t e = 0;
                    std::uint64_t bm = 0;
                    double snr = 0;
                    if (sxlink::decodeAck(b.shortData, e, bm, snr)) {
                        int more = 0;
                        for (int i = 0; i < 64; ++i) more += (bm >> i) & 1 ? 1 : 0;
                        info.what = fmt("next slot %.0f", e) + fmt(", %.0f after it received", more) + fmt(", heard at %.1f dB", snr);
                    }
                } else if (info.kind == sxlink::kControl) {
                    sxlink::Control c;
                    if (sxlink::decodeControl(b.shortData, c)) {
                        const std::string call = safeText(c.callsign);
                        if (!call.empty() && d.stations.count(info.source)) d.stations[info.source].callsign = call;
                        static const char* const kTypes[5] = {"?", "CALL", "ACCEPT", "RESET", "BYE"};
                        info.what = std::string(kTypes[c.type >= 1 && c.type <= 4 ? c.type : 0]) + (call.empty() ? "" : " from " + call);
                        if (c.type == sxlink::kCall || c.type == sxlink::kAccept) {
                            info.what += fmt(", session %.0f", c.session);
                            if (c.type == sxlink::kAccept) info.what += fmt(", the CALL heard at %.1f dB", c.snrDb);
                            // a new session: both directions start afresh, slots from 0
                            std::map<unsigned, unsigned>::iterator s = d.sessions.find(pairKey);
                            if (s == d.sessions.end() || s->second != c.session) {
                                if (d.sessions.size() < kMaxStations) d.sessions[pairKey] = c.session;
                                else if (s != d.sessions.end()) s->second = c.session;
                                if (d.streams.size() + 2 <= kMaxStations) {
                                    d.streams[info.source << 12 | info.destination].restart();
                                    d.streams[info.destination << 12 | info.source].restart();
                                }
                            }
                        } else {  // RESET, BYE: the session is over (a new CALL will follow)
                            d.sessions.erase(pairKey);
                            d.streams.erase(info.source << 12 | info.destination);
                            d.streams.erase(info.destination << 12 | info.source);
                        }
                    }
                } else {
                    info.what = std::string("short ") + kKinds[info.kind] + ": " + hexOf(b.shortData, 12);
                }
                info.codewordsOk = 0;
            } else {
                // the rung (its LDPC size, for the increments)
                int z = 0;
                const std::vector<sxlink::Rung>& lad = sxlink::ladder(*d.prof);
                for (std::size_t i = 0; i < lad.size(); ++i)
                    if (lad[i].floor == rx.floor && lad[i].level == h.level) z = sxlink::rungZ(lad[i]);
                std::vector<speedx::Codeword> ok;
                const unsigned key = info.source << 12 | info.destination;
                Impl::Stream* st = 0;
                if (info.kind == sxlink::kData && (d.streams.count(key) || d.streams.size() < kMaxStations)) st = &d.streams[key];
                if (st) {
                    // as SpeedX's Engine::onData: an increment burst's first codewords complete the
                    // ones kept from the last data burst; what still fails is kept, in order
                    std::vector<speedx::SoftCodeword> kept;
                    const std::size_t increments = info.increment ? st->stored.size() : 0;
                    for (std::size_t i = 0; i < b.codewords.size(); ++i) {
                        const speedx::Codeword& cw = b.codewords[i];
                        if (cw.ok) {
                            ok.push_back(cw);
                            continue;
                        }
                        if (i < increments) {
                            if (st->stored[i].z() == z && z && !cw.soft.empty()) {
                                speedx::SoftCodeword s = st->stored[i];
                                s.keep(cw.soft);
                                speedx::Codeword done;
                                if (s.decode(done)) {
                                    ok.push_back(done);
                                    continue;
                                }
                                kept.push_back(s);
                            } else {
                                kept.push_back(speedx::SoftCodeword(0));
                            }
                        } else if (!cw.soft.empty() && z) {
                            speedx::SoftCodeword s(z);
                            s.keep(cw.soft);
                            kept.push_back(s);
                        } else {
                            kept.push_back(speedx::SoftCodeword(0));
                        }
                    }
                    st->stored.swap(kept);
                } else {
                    for (std::size_t i = 0; i < b.codewords.size(); ++i)
                        if (b.codewords[i].ok) ok.push_back(b.codewords[i]);
                }
                info.codewordsOk = static_cast<int>(ok.size());
                if (info.kind == sxlink::kBroadcast) {
                    // entries [length 2, bit 15: continues in the next codeword][bytes] (Engine::onBroadcast)
                    std::vector<std::uint8_t> partial;
                    bool inPiece = false;
                    for (std::size_t i = 0; i < b.codewords.size(); ++i) {
                        const speedx::Codeword& cw = b.codewords[i];
                        if (!cw.ok) {
                            inPiece = false;
                            partial.clear();
                            continue;
                        }
                        std::size_t at = 0;
                        while (at + 2 <= cw.data.size()) {
                            const unsigned len = (static_cast<unsigned>(cw.data[at]) << 8) | cw.data[at + 1];
                            const std::size_t m = len & 0x7FFF;
                            at += 2;
                            if (m == 0 || at + m > cw.data.size()) break;
                            if (!inPiece) partial.clear();
                            if (partial.size() + m <= 65535) partial.insert(partial.end(), cw.data.begin() + static_cast<long>(at), cw.data.begin() + static_cast<long>(at + m));
                            at += m;
                            inPiece = (len & 0x8000) != 0;
                            if (!inPiece) {
                                SpeedxDatagram g;
                                g.broadcast = true;
                                g.bytes.swap(partial);
                                got.push_back(g);
                            }
                        }
                    }
                    info.what = fmt("%.0f", info.codewordsOk) + fmt("/%.0f codewords", info.codewords);
                } else if (st) {
                    // the slots [number & 0xFF][116 bytes], placed within 128 ahead of the next expected
                    unsigned slots = 0, unplaced = 0;
                    const std::size_t sb = static_cast<std::size_t>(sxlink::kSlotBytes);
                    for (std::size_t i = 0; i < ok.size(); ++i) {
                        const std::vector<std::uint8_t>& data = ok[i].data;
                        for (std::size_t at = 0; at + 1 + sb <= data.size(); at += 1 + sb) {
                            ++slots;
                            const std::uint8_t low = data[at];
                            if (!st->synced) {
                                if (low == 0 && st->got.empty()) st->restart();  // (the first slot of a stream)
                                else {
                                    ++unplaced;
                                    ++st->unplaced;
                                    continue;
                                }
                            }
                            const std::uint32_t dd = (static_cast<std::uint32_t>(low) - (st->expect & 0xFF)) & 0xFF;
                            if (dd >= 128) continue;
                            const std::uint32_t abs = st->expect + dd;
                            if (!st->got.count(abs))
                                st->got[abs] = std::vector<std::uint8_t>(data.begin() + static_cast<long>(at + 1), data.begin() + static_cast<long>(at + 1 + sb));
                        }
                    }
                    // the stream in order: [length 2][bytes] (Engine::deliverSlots)
                    while (st->synced) {
                        std::map<std::uint32_t, std::vector<std::uint8_t> >::iterator it = st->got.find(st->expect);
                        if (it == st->got.end()) break;
                        const std::vector<std::uint8_t>& s = it->second;
                        std::size_t at = 0;
                        while (at < s.size()) {
                            if (!st->inDatagram) {
                                if (s.size() - at < 3) break;
                                const std::size_t len = (static_cast<std::size_t>(s[at]) << 8) | s[at + 1];
                                at += 2;
                                if (len == 0) break;  // padding
                                st->inDatagram = true;
                                st->want = len;
                                st->partial.clear();
                            }
                            const std::size_t take = std::min(st->want - st->partial.size(), s.size() - at);
                            st->partial.insert(st->partial.end(), s.begin() + static_cast<long>(at), s.begin() + static_cast<long>(at + take));
                            at += take;
                            if (st->partial.size() == st->want) {
                                st->inDatagram = false;
                                SpeedxDatagram g;
                                g.bytes.swap(st->partial);
                                got.push_back(g);
                            }
                        }
                        st->got.erase(it);
                        ++st->expect;
                    }
                    info.what = fmt("%.0f", info.codewordsOk) + fmt("/%.0f codewords", info.codewords) + fmt(", %.0f slots", slots);
                    if (unplaced) info.what += fmt(" (%.0f before the session's start: not placed)", unplaced);
                } else {
                    info.what = fmt("%.0f", info.codewordsOk) + fmt("/%.0f codewords", info.codewords);
                }
                if (info.increment) info.what += ", increments first";
            }
            line += nameOf(info.source) + ">" + nameOf(info.destination) + " " + (info.isShort ? "short " : "") + kKinds[info.kind] + " " +
                    info.levelName + fmt(" \xC2\xB7 SNR %.1f dB", info.snrDb) + fmt(" \xC2\xB7 %+.1f Hz", info.offsetHz) +
                    (info.what.empty() ? std::string() : " \xC2\xB7 " + info.what);
            // the datagrams
            for (std::size_t i = 0; i < got.size(); ++i) {
                SpeedxDatagram& g = got[i];
                g.time = info.time;
                g.source = info.source;
                g.destination = g.broadcast ? 0xFFF : info.destination;
                Ax25Frame f;
                if (!g.bytes.empty() && ax25ParseFrame(&g.bytes[0], g.bytes.size(), f)) {
                    g.ax25 = true;
                    g.text = f.monitorLine();
                    if (f.aprs.kind != AprsKind::None) g.text += "  APRS " + aprsWhat(f.aprs) + " " + aprsDescribe(f.aprs);
                } else {
                    g.text = preview(g.bytes, 200);
                }
                g.text = safeText(g.text);
                ++datagrams_;
                std::string dl = std::string("    ") + (g.broadcast ? "broadcast" : "datagram") + fmt(" %.0f bytes ", static_cast<double>(g.bytes.size())) +
                                 nameOf(g.source) + ">" + nameOf(g.destination) + (g.ax25 ? " AX.25: " : ": ") + g.text;
                if (hex_) dl += "\n      " + hexOf(g.bytes, 256);
                d.datagrams.push_back(g);
                if (d.datagrams.size() > kMaxKept) d.datagrams.pop_front();
                line += "\n" + dl;
            }
            if (!burstLines_ && got.empty() && !(info.isShort && info.kind == sxlink::kControl)) line.clear();
        }
        d.bursts.push_back(info);
        if (d.bursts.size() > kMaxKept) d.bursts.pop_front();
        if (!line.empty()) d.text += safeText(line, true) + "\n";
        if (d.text.size() > (1u << 20)) d.text.erase(0, d.text.size() - (1u << 19));
    }
}

// ------------------------------------------------------------ the encoder --

SpeedxConversation speedxConversation(const std::string& a, const std::string& b, const std::vector<std::vector<std::uint8_t> >& ab,
                                      const std::vector<std::vector<std::uint8_t> >& ba, const std::vector<std::uint8_t>& broadcast, double snrDb,
                                      unsigned seed, bool floor) {
    SpeedxConversation out;
    sxlink::Engine::Config c0, c1;
    c0.callsign = a;
    c0.seed = seed;
    c1.callsign = b;
    c1.seed = seed + 1;
    if (!floor) {  // the first OFDM rung for everything (CALLs, broadcasts, the first data)
        const std::vector<sxlink::Rung>& lad = sxlink::ladder(speedx::hf2750());
        int first = 0;
        while (first < static_cast<int>(lad.size()) && lad[static_cast<std::size_t>(first)].floor) ++first;
        if (first < static_cast<int>(lad.size())) c0.startRung = c1.startRung = c0.broadcastRung = c1.broadcastRung = first;
    }
    sxlink::Engine e0(c0), e1(c1);
    sxlink::Engine* eng[2] = {&e0, &e1};
    std::vector<std::vector<std::uint8_t> >* got[2] = {&out.gotByA, &out.gotByB};
    for (int i = 0; i < 2; ++i) {
        std::vector<std::vector<std::uint8_t> >* g = got[i];
        eng[i]->setDeliver([g](unsigned, const std::vector<std::uint8_t>& d, bool bc) {
            if (!bc) g->push_back(d);
        });
    }
    std::string err;
    for (std::size_t i = 0; i < ab.size(); ++i) e0.send(b, ab[i], err);
    for (std::size_t i = 0; i < ba.size(); ++i) e1.send(a, ba[i], err);
    if (!broadcast.empty()) e0.broadcast(broadcast, err);
    sxlink::Phy phy;
    struct Delivery {
        double at;
        int to;
        sxlink::Rx rx;
    };
    std::vector<Delivery> pending;
    double txUntil[2] = {-1, -1}, lastEnd = 0;
    const double rate = 48000, limit = 600;
    bool closed = false;
    out.audio.assign(static_cast<std::size_t>(rate), 0.0f);
    for (double t = 0.5; t < limit; t += 0.01) {
        for (int i = 0; i < 2; ++i) {
            for (std::size_t k = 0; k < pending.size();)
                if (pending[k].to == i && pending[k].at <= t) {
                    eng[i]->heard(pending[k].rx, t);
                    pending.erase(pending.begin() + static_cast<long>(k));
                } else {
                    ++k;
                }
            eng[i]->carrier(t < txUntil[1 - i], t);
            if (t < txUntil[0] || t < txUntil[1]) continue;
            sxlink::Tx tx;
            if (!eng[i]->poll(t, tx)) continue;
            speedx::Audio sound;
            if (!phy.render(tx, sound, err, 0.5f)) continue;
            const std::size_t at = static_cast<std::size_t>(t * rate);
            if (out.audio.size() < at + sound.size()) out.audio.resize(at + sound.size(), 0.0f);
            for (std::size_t k = 0; k < sound.size(); ++k) out.audio[at + k] += sound[k];
            ++out.bursts;
            const double end = t + sound.size() / rate;
            txUntil[i] = end;
            lastEnd = std::max(lastEnd, end);
            Delivery dl;
            dl.at = end;
            dl.to = 1 - i;
            dl.rx.floor = tx.floor;
            dl.rx.end = end;
            dl.rx.burst.headerOk = true;
            dl.rx.burst.header = tx.header;
            dl.rx.burst.snrDb = snrDb;
            if (tx.isShort) {
                dl.rx.burst.header.codewords = 0;
                dl.rx.burst.shortOk = true;
                dl.rx.burst.shortData = tx.shortData;
            } else {
                dl.rx.burst.codewords = tx.codewords;
                dl.rx.burst.header.codewords = static_cast<int>(tx.codewords.size());
                for (std::size_t k = 0; k < dl.rx.burst.codewords.size(); ++k) dl.rx.burst.codewords[k].ok = true;
            }
            pending.push_back(dl);
        }
        const bool quiet = e0.idle() && e1.idle() && pending.empty() && t > lastEnd + 1;
        if (quiet && !closed) {
            e0.disconnect(b);  // (a BYE)
            closed = true;
        } else if (quiet && closed && t > lastEnd + 2) {
            break;
        }
    }
    out.audio.resize(static_cast<std::size_t>((lastEnd + 2) * rate), 0.0f);
    out.seconds = out.audio.size() / rate;
    out.delivered = out.gotByB == ab && out.gotByA == ba;
    return out;
}

}  // namespace dec
