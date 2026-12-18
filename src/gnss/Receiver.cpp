// ============================================================================
//  tuiradio-gnss - a GPS L1 C/A positioning receiver in C++11 (part of
//  TUIRadio, https://github.com/solariun/TUIRadio).
//  SPDX-License-Identifier: GPL-3.0-or-later
// ----------------------------------------------------------------------------
//  File:   src/gnss/Receiver.cpp
//  Layer:  Library libtuiradio-gnss
//
//  What this file does
//  -------------------
//  The receiver: the search plan, the acquisition worker, the channels,
//  the navigation data, the measurement epoch and the View (Receiver.h).
//
//  How it fits in
//  --------------
//  Owned by TUIRadio's GNSS decoder; process() runs on the decoder thread.
//
//  Contributing
//  ------------
//  Only the acquisition worker runs on another thread; everything it
//  shares is a Request in and an AcqResult out, under acqMutex_.  The
//  receiver's own state is touched only by process()'s thread.
// ============================================================================
#include "gnss/Receiver.h"

#include <algorithm>
#include <cmath>

#include "gnss/CaCode.h"
#include "gnss/CoarseTime.h"
#include "gnss/Orbit.h"

namespace gnss {

namespace {

// Deep search's reference floor (R6q.16): a satellite's excess over the
// threshold must beat the highest of the last few reference codes' by this.
const double kMaxLatDeg = 90, kMaxLonDeg = 180;
const int kReferenceKeep = 4;
const double kReferenceMargin = 1.5;

const double kTravelGuess = 0.075;           // s: a typical signal flight time, starts the receiver clock
const double kSteerSeconds = 1e-3;           // clock bias that makes the receiver clock jump
const double kEphemerisAge = 4 * 3600.0;     // s
const double kAlmanacAge = 7 * 86400.0;      // s
const double kPredictedUpDeg = -5.0;
const int kEraWeekHint = 2560;               // 10-bit weeks read into 2048..3071 (2019-04 .. 2038-11)
const double kPredictSeconds = 1.0;
const double kHistorySeconds = 1.0;
const std::size_t kHistoryMax = 900;
const int kFullSweepEvery = 3;               // passes: every third also tries satellites predicted down
const double kDeg = kGpsPi / 180.0;
const double kRadToDeg = 180.0 / kGpsPi;
const double kMinSpeedForHeading = 0.5;      // m/s
const float kMaxSample = 1.0e6f;              // IQ magnitude past any real front end
const int kHatchLength = 100;                // epochs (10 s at 100 ms)
const double kHatchReset = 50.0;             // m: code and carrier disagree this much -> restart
const double kDcSeconds = 0.01;              // the DC blocker's time constant (corner ~16 Hz)

}  // namespace

const char* satStateName(SatState s) {
    switch (s) {
    case SatState::Search: return "SEARCH";
    case SatState::PullIn: return "PULL";
    case SatState::Track: return "TRACK";
    case SatState::BitSync: return "BIT";
    case SatState::Frame: return "FRAME";
    case SatState::Ephemeris: return "EPH";
    case SatState::Used: return "USED";
    case SatState::Predicted: return "ALM";
    }
    return "?";
}

ReceiverOptions::ReceiverOptions()
    : sampleRate(2.048e6), channels(12), threaded(true), sbas(true), qzss(true), blocks(10), deepSearch(false),
      weakMs(1000), weakCoherentMs(10), searchHalfWidth(10000), wideHalfWidth(80000), narrowHalfWidth(1500), driftKnown(false),
      driftPpm(0), elevationMaskDeg(10), epochSeconds(0.1), viewSeconds(0.25), approxUnix(0), excision(true), dcBlock(true), approxKnown(false),
      approxLatDeg(0), approxLonDeg(0) {}

SatView::SatView()
    : prn(0), system(System::None), state(SatState::Search), inChannel(false), hasEphemeris(false), hasAlmanac(false),
      used(false), positionKnown(false), cn0(0), doppler(0), codePhase(0), lockMetric(0), azimuth(0), elevation(0),
      residual(0) {}

ScopeView::ScopeView() : prn(0), early(0), prompt(0), late(0), carrierHz(0), codeHz(0) {}

View::View()
    : serial(0), runSeconds(0), tracked(0), used(0), haveFix(false), coarseTime(false), ttff(-1), start("cold"), timeKnown(false), week(0),
      tow(0), unixUtc(0), leapSeconds(kDefaultLeapSeconds), leapFromSatellite(false), driftKnown(false), driftPpm(0),
      speedMps(0), headingDeg(0), searching(0), searches(0), droppedSamples(0), subframes(0), parityFailures(0),
      ephemerisRefused(0), interferenceBins(0), interferenceDb(0) {}

Receiver::SatInfo::SatInfo() : az(0), el(0), residual(0), posKnown(false), used(false), tries(0) {}

Receiver::Smooth::Smooth() : valid(false), continuity(0), rho(0), cycles(0), sample(0), count(0) {}

Receiver::Target::Target() : prn(0), center(0), halfWidth(0) {}

Receiver::Request::Request() : start(0), blocks(0), weak(false) {}

Receiver::Receiver(const ReceiverOptions& o)
    : opt_(o), n_(0), rxTimeKnown_(false), t0_(0), week_(0), haveFix_(false), coarse_(false), fixSample_(0), ttff_(-1), posKnown_(false),
      driftKnown_(o.driftKnown), driftMps_(o.driftPpm * 1e-6 * kSpeedOfLight), firstDoppler_(false), firstDopplerHz_(0),
      start_("cold"), nextHistory_(0), acq_(o.sampleRate), isCollecting_(false), searchBusy_(false), nextReference_(0), searches_(0),
      searchingPrn_(0), stop_(false), selected_(0), serial_(0), dropped_(0), subframes_(0), parityFailures_(0),
      pass_(0), cancel_(false) {
    acq_.setCancel(&cancel_);
    for (int i = 0; i < 3; ++i) pos_[i] = 0;
    if (o.approxKnown && std::fabs(o.approxLatDeg) <= kMaxLatDeg && std::fabs(o.approxLonDeg) <= kMaxLonDeg) {
        Geodetic g;
        g.lat = o.approxLatDeg * kDeg;
        g.lon = o.approxLonDeg * kDeg;
        g.height = 0;
        geodeticToEcef(g, pos_);
        posKnown_ = true;  // (the store's last fix, if any, replaces it in load())
    }
    epochSamples_ = static_cast<long long>(o.epochSeconds * o.sampleRate + 0.5);
    viewSamples_ = static_cast<long long>(o.viewSeconds * o.sampleRate + 0.5);
    nextEpoch_ = epochSamples_;
    nextView_ = viewSamples_;
    nextPredict_ = 0;
    for (int i = 0; i < o.channels; ++i) ch_.push_back(Channel(o.sampleRate, o.tracking));
    view_ = std::make_shared<View>();
    if (o.threaded) thread_ = std::thread(&Receiver::worker, this);
}

Receiver::~Receiver() {
    cancel_.store(true);
    {
        std::lock_guard<std::mutex> lk(acqMutex_);
        stop_ = true;
    }
    acqCv_.notify_all();
    if (thread_.joinable()) thread_.join();
}

void Receiver::worker() {
    for (;;) {
        Request r;
        {
            std::unique_lock<std::mutex> lk(acqMutex_);
            acqCv_.wait(lk, [this] { return stop_ || !pending_.empty(); });
            if (stop_) return;
            r = pending_.front();
            pending_.pop_front();
        }
        std::deque<Found> got;
        run(r, got);
        std::lock_guard<std::mutex> lk(acqMutex_);
        results_.insert(results_.end(), got.begin(), got.end());
    }
}

void Receiver::run(const Request& r, std::deque<Found>& out) const {
    for (std::size_t i = 0; i < r.targets.size() && !cancel_.load(); ++i) {
        const Target& t = r.targets[i];
        Found f;
        f.result = r.weak ? acq_.deepSearch(t.prn, &r.samples[0], r.blocks, opt_.weakCoherentMs, t.center, t.halfWidth, true)
                          : acq_.search(t.prn, &r.samples[0], r.blocks, t.center, t.halfWidth, true);
        f.start = r.start;
        f.weak = r.weak;
        out.push_back(f);
    }
}

// Where to search for `prn`: around its predicted Doppler when the time,
// the place and the clock are known, else wider.
void Receiver::target(int prn, Target& t) const {
    t.prn = prn;
    double tow, predicted;
    if (driftKnown_ && timeNow(tow) && predictedDoppler(prn, tow, predicted)) {
        t.center = predicted;
        t.halfWidth = opt_.narrowHalfWidth;
    } else if (driftKnown_) {
        t.center = -driftMps_ / kL1Wavelength;
        t.halfWidth = opt_.searchHalfWidth;
    } else if (firstDoppler_) {
        t.center = firstDopplerHz_;
        t.halfWidth = opt_.searchHalfWidth;
    } else {
        t.center = 0;
        t.halfWidth = opt_.wideHalfWidth;
    }
}

std::shared_ptr<const View> Receiver::view() const {
    std::lock_guard<std::mutex> lk(viewMutex_);
    return view_;
}

void Receiver::onView(const std::function<void()>& f) { listener_ = f; }

void Receiver::select(int prn) { selected_ = prn; }

void Receiver::setDeepSearch(bool on) { opt_.deepSearch = on; }

int Receiver::weekHint() const {
    if (opt_.approxUnix > 0) {
        int w;
        double t;
        unixToGps(opt_.approxUnix, kDefaultLeapSeconds, w, t);
        return w;
    }
    return week_ > 0 ? week_ : kEraWeekHint;
}

// Coarse time (R6q.19): fewer than four satellites with a read transmit
// time, but five or more tracked with an orbit, a time from the computer's
// clock and a rough place: the codes alone give a position.
void Receiver::coarseEpoch() {
    double towGuess;
    if ((!posKnown_ && !haveFix_) || !timeNow(towGuess)) return;
    std::vector<CoarseInput> in;
    for (std::size_t i = 0; i < ch_.size(); ++i) {
        const Channel& c = ch_[i];
        if (!c.active() || !sendsLnav(c.prn()) || !(c.phaseLocked() || c.usable())) continue;
        const SatInfo& s = sats_[c.prn()];
        if (!ephemerisUsable(s.eph, towGuess)) continue;
        CoarseInput ci;
        ci.eph = s.eph;
        ci.fraction = c.codePhase() / kChipRate;
        ci.cn0 = c.cn0();
        in.push_back(ci);
    }
    if (in.size() < static_cast<std::size_t>(kCoarseMinSatellites)) return;
    const double* approx = haveFix_ ? fix_.ecef : pos_;
    CoarseFix cf = solveCoarseTime(in, towGuess, approx);
    if (!cf.valid) return;
    Fix f;
    f.valid = true;
    for (int i = 0; i < 3; ++i) f.ecef[i] = cf.ecef[i];
    f.geo = cf.geo;
    f.clockBias = 0;  // (holds unknown whole milliseconds; meaningless outside the solve)
    f.sigma = cf.rms;
    f.used = cf.used;
    f.iterations = cf.iterations;
    fix_ = f;
    haveFix_ = true;
    coarse_ = true;
    fixSample_ = n_;
    for (int i = 0; i < 3; ++i) pos_[i] = f.ecef[i];
    posKnown_ = true;
    if (ttff_ < 0) ttff_ = inputSeconds();
    for (std::size_t i = 0; i < in.size(); ++i) sats_[in[i].eph.prn].used = true;
}

bool Receiver::timeNow(double& tow) const {
    double rate = opt_.sampleRate;
    if (rxTimeKnown_) {
        double bias = haveFix_ ? fix_.clockBias / kSpeedOfLight : 0;
        tow = wrapWeek(t0_ + n_ / rate - bias);
        return true;
    }
    if (opt_.approxUnix > 0) {
        int w;
        unixToGps(opt_.approxUnix + inputSeconds(), utc_.valid ? utc_.leap : kDefaultLeapSeconds, w, tow);
        return true;
    }
    return false;
}

bool Receiver::ephemerisUsable(const Ephemeris& e, double tow) const {
    if (!e.valid) return false;
    return std::fabs(timeDiff(tow, e.toe)) < kEphemerisAge;
}

void Receiver::load(const StoreData& d, const std::string& deviceId) {
    for (std::size_t i = 0; i < d.ephemerides.size(); ++i)
        if (d.ephemerides[i].valid) sats_[d.ephemerides[i].prn].eph = d.ephemerides[i];
    for (std::size_t i = 0; i < d.almanacs.size(); ++i)
        if (d.almanacs[i].valid) sats_[d.almanacs[i].prn].alm = d.almanacs[i];
    if (d.iono.valid) iono_ = d.iono;
    if (d.utc.valid) utc_ = d.utc;
    if (d.haveFix) {
        for (int i = 0; i < 3; ++i) pos_[i] = d.fixEcef[i];
        posKnown_ = true;
    }
    std::map<std::string, double>::const_iterator it = d.drifts.find(deviceId);
    if (it != d.drifts.end()) {
        driftKnown_ = true;
        driftMps_ = it->second * 1e-6 * kSpeedOfLight;
    }
    // What kind of start this is.
    double tow;
    start_ = "cold";
    if (timeNow(tow) && posKnown_) {
        bool hot = false, warm = false;
        int w;
        double t;
        unixToGps(opt_.approxUnix, kDefaultLeapSeconds, w, t);
        for (std::map<int, SatInfo>::const_iterator s = sats_.begin(); s != sats_.end(); ++s) {
            if (ephemerisUsable(s->second.eph, tow) && std::abs(s->second.eph.week - w) <= 1) hot = true;
            if (s->second.alm.valid && std::fabs((w - s->second.alm.week) * kWeekSeconds + timeDiff(tow, s->second.alm.toa)) < kAlmanacAge)
                warm = true;
        }
        start_ = hot ? "hot" : (warm ? "warm" : "cold");
        predict(tow);
    }
}

StoreData Receiver::store(const std::string& deviceId, const StoreData& previous) const {
    StoreData d = previous;
    std::map<int, Ephemeris> eph;
    std::map<int, Almanac> alm;
    for (std::size_t i = 0; i < d.ephemerides.size(); ++i) eph[d.ephemerides[i].prn] = d.ephemerides[i];
    for (std::size_t i = 0; i < d.almanacs.size(); ++i) alm[d.almanacs[i].prn] = d.almanacs[i];
    for (std::map<int, SatInfo>::const_iterator s = sats_.begin(); s != sats_.end(); ++s) {
        if (s->second.eph.valid) eph[s->first] = s->second.eph;
        if (s->second.alm.valid) alm[s->first] = s->second.alm;
    }
    d.ephemerides.clear();
    d.almanacs.clear();
    for (std::map<int, Ephemeris>::const_iterator i = eph.begin(); i != eph.end(); ++i) d.ephemerides.push_back(i->second);
    for (std::map<int, Almanac>::const_iterator i = alm.begin(); i != alm.end(); ++i) d.almanacs.push_back(i->second);
    if (iono_.valid) d.iono = iono_;
    if (utc_.valid) d.utc = utc_;
    if (haveFix_) {
        d.haveFix = true;
        for (int i = 0; i < 3; ++i) d.fixEcef[i] = fix_.ecef[i];
        std::shared_ptr<const View> v = view();
        d.fixUnix = v->unixUtc;
    }
    if (driftKnown_ && !deviceId.empty()) d.drifts[deviceId] = driftMps_ / kSpeedOfLight * 1e6;
    return d;
}

bool Receiver::predictedDoppler(int prn, double tow, double& hz) const {
    if (!posKnown_) return false;
    std::map<int, SatInfo>::const_iterator it = sats_.find(prn);
    if (it == sats_.end()) return false;
    double p[3], q[3];
    const double dt = 0.5;
    if (ephemerisUsable(it->second.eph, tow)) {
        satellitePosition(it->second.eph, tow - dt, p);
        satellitePosition(it->second.eph, tow + dt, q);
    } else if (it->second.alm.valid) {
        almanacPosition(it->second.alm, tow - dt, p);
        almanacPosition(it->second.alm, tow + dt, q);
    } else {
        return false;
    }
    double r1 = std::sqrt((p[0] - pos_[0]) * (p[0] - pos_[0]) + (p[1] - pos_[1]) * (p[1] - pos_[1]) + (p[2] - pos_[2]) * (p[2] - pos_[2]));
    double r2 = std::sqrt((q[0] - pos_[0]) * (q[0] - pos_[0]) + (q[1] - pos_[1]) * (q[1] - pos_[1]) + (q[2] - pos_[2]) * (q[2] - pos_[2]));
    double rate = (r2 - r1) / (2 * dt);
    hz = -(rate + (driftKnown_ ? driftMps_ : 0)) / kL1Wavelength;
    return true;
}

std::vector<int> Receiver::candidates() {
    int pass = ++pass_;
    std::vector<int> busy;
    for (std::size_t i = 0; i < ch_.size(); ++i)
        if (ch_[i].active()) busy.push_back(ch_[i].prn());
    double tow;
    bool timed = timeNow(tow) && posKnown_;
    std::vector<std::pair<double, int> > up;
    std::vector<int> unknown, sbas;
    for (int prn = kGpsFirst; prn <= kQzssLast; ++prn) {
        System s = systemOf(prn);
        if (s == System::None || (s == System::Sbas && !opt_.sbas) || (s == System::Qzss && !opt_.qzss)) continue;
        if (std::find(busy.begin(), busy.end(), prn) != busy.end()) continue;
        if (s == System::Sbas) {
            sbas.push_back(prn);
            continue;
        }
        std::map<int, SatInfo>::const_iterator it = sats_.find(prn);
        bool data = it != sats_.end() && (ephemerisUsable(it->second.eph, tow) || it->second.alm.valid);
        if (timed && data && it->second.posKnown) {
            if (it->second.el > kPredictedUpDeg * kDeg) up.push_back(std::make_pair(-it->second.el, prn));
            else if (pass % kFullSweepEvery == 0) unknown.push_back(prn);
        } else {
            unknown.push_back(prn);
        }
    }
    std::sort(up.begin(), up.end());
    std::vector<int> out;
    for (std::size_t i = 0; i < up.size(); ++i) out.push_back(up[i].second);
    out.insert(out.end(), unknown.begin(), unknown.end());
    out.insert(out.end(), sbas.begin(), sbas.end());
    return out;
}

void Receiver::schedule() {
    if (isCollecting_ || searchBusy_) return;
    bool free = false;
    for (std::size_t i = 0; i < ch_.size(); ++i)
        if (!ch_[i].active()) free = true;
    if (!free) return;
    if (queue_.empty()) {
        queue_ = candidates();
        // Deep search: every round starts with a code nobody sends, to
        // measure how high noise alone reaches (R6q.16).
        if (opt_.deepSearch && !queue_.empty()) {
            queue_.insert(queue_.begin(), kReferenceFirst + nextReference_);
            nextReference_ = (nextReference_ + 1) % kReferenceCount;
        }
    }
    if (queue_.empty()) return;
    Request r;
    r.start = n_;
    r.weak = opt_.deepSearch;
    r.blocks = r.weak ? opt_.weakMs : opt_.blocks;
    // Deep search keeps its samples anyway: one collection serves as many
    // PRNs as there are free channels (and the reference code), since a
    // second of sky costs a second of waiting and the search only CPU.
    std::size_t freeChannels = 0;
    for (std::size_t i = 0; i < ch_.size(); ++i)
        if (!ch_[i].active()) ++freeChannels;
    // Only narrow windows are batched: a wide Deep search costs seconds per
    // PRN, and a find applied a minute after its samples has a stale Doppler
    // and code phase; a wide one goes alone (with the round's reference code).
    const std::size_t batch = r.weak ? freeChannels + 1 : 1;
    bool hasPrn = false;
    while (!queue_.empty() && r.targets.size() < batch) {
        Target t;
        target(queue_.front(), t);
        const bool reference = isReferenceCode(t.prn);
        const bool wide = r.weak && t.halfWidth > opt_.narrowHalfWidth;
        if (wide && !reference && hasPrn) break;  // a wide PRN goes only alone
        queue_.erase(queue_.begin());
        r.targets.push_back(t);
        if (!reference) {
            hasPrn = true;
            if (wide) break;
        }
    }
    r.samples.reserve(static_cast<std::size_t>(r.blocks) * acq_.samplesPerMs());
    collecting_ = r;
    isCollecting_ = true;
    searchingPrn_ = 0;
    for (std::size_t i = 0; i < r.targets.size() && !searchingPrn_; ++i)
        if (!isReferenceCode(r.targets[i].prn)) searchingPrn_ = r.targets[i].prn;
}

void Receiver::collect(const std::complex<float>* x, std::size_t n, long long first) {
    if (!isCollecting_) return;
    std::size_t need = static_cast<std::size_t>(collecting_.blocks) * acq_.samplesPerMs();
    long long from = std::max(first, collecting_.start + static_cast<long long>(collecting_.samples.size()));
    for (long long i = from; i < first + static_cast<long long>(n) && collecting_.samples.size() < need; ++i)
        collecting_.samples.push_back(x[i - first]);
    if (collecting_.samples.size() < need) return;
    isCollecting_ = false;
    searchBusy_ = true;
    if (opt_.threaded) {
        {
            std::lock_guard<std::mutex> lk(acqMutex_);
            pending_.push_back(collecting_);
        }
        acqCv_.notify_one();
    } else {
        std::deque<Found> got;
        run(collecting_, got);
        std::lock_guard<std::mutex> lk(acqMutex_);
        results_.insert(results_.end(), got.begin(), got.end());
    }
    collecting_ = Request();
}

void Receiver::applyResults() {
    std::deque<Found> got;
    {
        std::lock_guard<std::mutex> lk(acqMutex_);
        got.swap(results_);
    }
    for (std::size_t i = 0; i < got.size(); ++i) startFrom(got[i]);
}

void Receiver::startFrom(const Found& found_) {
    const AcqResult& r = found_.result;
    const long long start = found_.start;
    searchBusy_ = false;
    searchingPrn_ = 0;
    ++searches_;
    const double excess = r.threshold > 1 ? (r.metric - 1) / (r.threshold - 1) : 0;
    if (isReferenceCode(r.prn)) {
        referenceExcess_.push_back(excess);
        if (referenceExcess_.size() > static_cast<std::size_t>(kReferenceKeep)) referenceExcess_.pop_front();
        return;
    }
    lastAcq_ = r;
    SatInfo& s = sats_[r.prn];
    bool found = r.found;
    if (found && found_.weak && !referenceExcess_.empty()) {
        const double floor = *std::max_element(referenceExcess_.begin(), referenceExcess_.end());
        if (excess < kReferenceMargin * floor) found = false;
    }
    if (!found) {
        ++s.tries;
        return;
    }
    for (std::size_t i = 0; i < ch_.size(); ++i)
        if (ch_[i].active() && ch_[i].prn() == r.prn) return;
    for (std::size_t i = 0; i < ch_.size(); ++i) {
        if (ch_[i].active()) continue;
        double rate = kChipRate * (1 + r.doppler / kL1Hz);
        double cp = r.codePhase + (n_ - start) * rate / opt_.sampleRate;
        ch_[i].start(r.prn, cp, r.doppler, n_, found_.weak);
        s.tries = 0;
        return;
    }
}

void Receiver::handleSubframes(Channel& ch) {
    LnavSubframe sf;
    while (ch.takeSubframe(sf)) {
        ++subframes_;
        int prn = ch.prn();
        ch.setTimeReference(sf.msStart, wrapWeek(sf.towCount * kSubframeSeconds - kSubframeSeconds));
        SatInfo& s = sats_[prn];
        if (sf.id <= 3) {
            Ephemeris e;
            if (s.assembler.add(prn, sf, weekHint(), e)) {
                if (!s.eph.valid || s.eph.iode != e.iode || s.eph.toe != e.toe || s.eph.week != e.week) s.eph = e;
                if (week_ == 0) week_ = e.week;
            }
        } else {
            Almanac a;
            if (decodeAlmanac(sf, weekHint(), a)) sats_[a.prn].alm = a;
            Iono io;
            Utc u;
            if (decodeIonoUtc(sf, io, u)) {
                iono_ = io;
                utc_ = u;
            }
        }
    }
}

void Receiver::process(const std::complex<float>* in, std::size_t n) {
    // Hostile input (D31): a sample that is not finite, or so large that the
    // sums would overflow, becomes 0 before any loop sees it.
    // Then the front end's DC offset is removed (R6q.14: a zero-IF receiver's
    // spike correlates with every C/A code) and narrowband interference is
    // cut (Excision.h, R6q.12).
    const std::complex<float>* x = in;
    if (opt_.excision || opt_.dcBlock) {
        clean_.assign(in, in + n);
        for (std::size_t k = 0; k < n; ++k)
            if (!(std::fabs(clean_[k].real()) <= kMaxSample && std::fabs(clean_[k].imag()) <= kMaxSample)) clean_[k] = std::complex<float>();
        if (opt_.dcBlock) {
            const double a = 1.0 / (kDcSeconds * opt_.sampleRate);
            for (std::size_t k = 0; k < n; ++k) {
                const std::complex<double> v(clean_[k].real(), clean_[k].imag());
                dc_ += a * (v - dc_);
                clean_[k] = std::complex<float>(static_cast<float>(v.real() - dc_.real()), static_cast<float>(v.imag() - dc_.imag()));
            }
        }
        if (opt_.excision) excision_.process(&clean_[0], n);
        x = &clean_[0];
    } else {
        for (std::size_t i = 0; i < n; ++i)
            if (!(std::fabs(in[i].real()) <= kMaxSample && std::fabs(in[i].imag()) <= kMaxSample)) {
                clean_.assign(in, in + n);
                for (std::size_t k = i; k < n; ++k)
                    if (!(std::fabs(clean_[k].real()) <= kMaxSample && std::fabs(clean_[k].imag()) <= kMaxSample))
                        clean_[k] = std::complex<float>();
                x = &clean_[0];
                break;
            }
    }
    applyResults();
    for (std::size_t i = 0; i < ch_.size(); ++i) ch_[i].process(x, n, n_);
    collect(x, n, n_);
    n_ += static_cast<long long>(n);
    applyResults();
    for (std::size_t i = 0; i < ch_.size(); ++i) {
        // The receiver clock's offset is first learnt from a satellite that
        // reached bit sync: a false acquisition (noise, hostile IQ) never
        // does, so it cannot steer every later search to the wrong place.
        if (!driftKnown_ && !firstDoppler_ && ch_[i].active() &&
            (ch_[i].state() == ChannelState::BitSync || ch_[i].state() == ChannelState::Frame)) {
            firstDoppler_ = true;
            firstDopplerHz_ = ch_[i].carrierHz();
        }
        handleSubframes(ch_[i]);
        if (ch_[i].lost()) {
            ++sats_[ch_[i].prn()].tries;
            ch_[i].stop();
        }
    }
    schedule();
    while (n_ >= nextEpoch_) {
        epoch();
        nextEpoch_ += epochSamples_;
    }
    if (n_ >= nextPredict_) {
        double tow;
        if (timeNow(tow) && posKnown_) predict(tow);
        nextPredict_ = n_ + static_cast<long long>(kPredictSeconds * opt_.sampleRate);
    }
    if (n_ >= nextView_) {
        publish();
        nextView_ = n_ + viewSamples_;
    }
}

void Receiver::gap(std::size_t n) {
    n_ += static_cast<long long>(n);
    dropped_ += n;
    if (isCollecting_) {
        isCollecting_ = false;
        searchingPrn_ = 0;
        collecting_ = Request();
    }
}

void Receiver::predict(double tow) {
    if (!posKnown_) return;
    for (std::map<int, SatInfo>::iterator it = sats_.begin(); it != sats_.end(); ++it) {
        SatInfo& s = it->second;
        double p[3];
        if (ephemerisUsable(s.eph, tow)) satellitePosition(s.eph, tow - kTravelGuess, p);
        else if (s.alm.valid) almanacPosition(s.alm, tow - kTravelGuess, p);
        else {
            s.posKnown = false;
            continue;
        }
        azimuthElevation(pos_, p, s.az, s.el);
        s.posKnown = true;
    }
}

void Receiver::epoch() {
    std::vector<Observation> obs;
    double rate = opt_.sampleRate;
    for (std::size_t i = 0; i < ch_.size(); ++i) {
        Channel& c = ch_[i];
        if (!c.active() || !sendsLnav(c.prn()) || !c.hasTime() || !c.usable()) continue;
        SatInfo& s = sats_[c.prn()];
        double tx = c.transmitTime();
        if (!ephemerisUsable(s.eph, tx)) continue;
        if (!rxTimeKnown_) {
            t0_ = tx + kTravelGuess - n_ / rate;
            rxTimeKnown_ = true;
        }
        double trx = t0_ + n_ / rate;
        Observation o;
        o.prn = c.prn();
        double rho = kSpeedOfLight * timeDiff(trx, tx);
        double cycles = c.carrierCycles();
        Smooth& sm = smooth_[c.prn()];
        if (c.weak()) {
            // Frequency lock only (R6q.18): no carrier phase to smooth with,
            // the range rate from the FLL's frequency.
            o.rangeRate = -kL1Wavelength * c.carrierHz();
            o.pseudorange = rho;
            sm.valid = false;
        } else {
            // Range rate: the carrier phase's change over the epoch (much quieter
            // than the loop's instantaneous frequency).
            o.rangeRate = -kL1Wavelength * c.carrierHz();
            if (sm.valid && sm.continuity == c.continuity() && n_ > sm.sample)
                o.rangeRate = -kL1Wavelength * (cycles - sm.cycles) * rate / static_cast<double>(n_ - sm.sample);
            if (sm.valid && sm.continuity == c.continuity()) {
                double predicted = sm.rho - kL1Wavelength * (cycles - sm.cycles);
                if (std::fabs(rho - predicted) > kHatchReset) sm.valid = false;
                else {
                    sm.count = std::min(sm.count + 1, kHatchLength);
                    sm.rho = rho / sm.count + (sm.count - 1.0) / sm.count * predicted;
                }
            }
            if (!sm.valid || sm.continuity != c.continuity()) {
                sm.valid = true;
                sm.count = 1;
                sm.rho = rho;
            }
            sm.continuity = c.continuity();
            sm.cycles = cycles;
            sm.sample = n_;
            o.pseudorange = sm.rho;
        }
        double tgps = tx - satelliteClock(s.eph, tx);
        tgps = tx - satelliteClock(s.eph, tgps);
        satelliteState(s.eph, tgps, o.satPos, o.satVel);
        o.satClock = satelliteClock(s.eph, tgps);
        o.satClockDrift = satelliteClockDrift(s.eph, tgps);
        o.hasRate = true;
        o.cn0 = c.cn0();
        obs.push_back(o);
    }
    for (std::map<int, SatInfo>::iterator it = sats_.begin(); it != sats_.end(); ++it) it->second.used = false;
    if (obs.size() < 4) {
        coarseEpoch();
        return;
    }
    double trx = t0_ + n_ / rate;
    double seed[4];
    const double* sp = 0;
    if (haveFix_) {
        for (int i = 0; i < 3; ++i) seed[i] = fix_.ecef[i];
        seed[3] = fix_.clockBias + (driftKnown_ ? driftMps_ * (n_ - fixSample_) / rate : 0);
        sp = seed;
    } else if (posKnown_) {
        for (int i = 0; i < 3; ++i) seed[i] = pos_[i];
        seed[3] = 0;
        sp = seed;
    }
    PvtOptions po;
    po.elevationMask = opt_.elevationMaskDeg * kDeg;
    Fix f;
    solvePvt(obs, iono_.valid ? &iono_ : 0, trx, sp, po, f);
    for (std::size_t i = 0; i < obs.size(); ++i) {
        SatInfo& s = sats_[obs[i].prn];
        s.used = obs[i].used && f.valid;
        s.residual = obs[i].residual;
        if (f.valid) {
            s.az = obs[i].az;
            s.el = obs[i].el;
            s.posKnown = true;
        }
    }
    if (!f.valid) return;
    fix_ = f;
    haveFix_ = true;
    coarse_ = false;
    fixSample_ = n_;
    for (int i = 0; i < 3; ++i) pos_[i] = f.ecef[i];
    posKnown_ = true;
    if (ttff_ < 0) ttff_ = inputSeconds();
    if (f.hasVelocity) {
        driftMps_ = f.clockDrift;
        driftKnown_ = true;
    }
    if (std::fabs(f.clockBias) > kSpeedOfLight * kSteerSeconds) {
        t0_ -= f.clockBias / kSpeedOfLight;
        for (std::map<int, Smooth>::iterator it = smooth_.begin(); it != smooth_.end(); ++it) it->second.rho -= f.clockBias;
        fix_.clockBias = 0;
    }
    if (n_ >= nextHistory_) {
        HistoryPoint h;
        for (int i = 0; i < 3; ++i) h.ecef[i] = f.ecef[i];
        h.seconds = inputSeconds();
        history_.push_back(h);
        if (history_.size() > kHistoryMax) history_.pop_front();
        nextHistory_ = n_ + static_cast<long long>(kHistorySeconds * rate);
    }
}

// The input's time of the sample being processed now: the excision delays
// the stream by kExcisionDelay samples.
double Receiver::inputSeconds() const {
    return static_cast<double>(n_ - (opt_.excision ? kExcisionDelay : 0)) / opt_.sampleRate;
}

void Receiver::publish() {
    std::shared_ptr<View> v = std::make_shared<View>();
    v->serial = ++serial_;
    v->runSeconds = inputSeconds();
    double tow = 0;
    v->timeKnown = timeNow(tow);
    v->tow = tow;
    int leap = utc_.valid ? utc_.leap : kDefaultLeapSeconds;
    v->leapSeconds = leap;
    v->leapFromSatellite = utc_.valid;
    v->week = week_ > 0 ? week_ : weekHint();
    if (v->timeKnown) v->unixUtc = gpsToUnix(v->week, tow, leap);
    v->haveFix = haveFix_;
    v->coarseTime = haveFix_ && coarse_;
    v->fix = fix_;
    v->ttff = ttff_;
    v->start = start_;
    v->driftKnown = driftKnown_;
    v->driftPpm = driftMps_ / kSpeedOfLight * 1e6;
    if (haveFix_ && fix_.hasVelocity) {
        v->speedMps = std::sqrt(fix_.velEnu[0] * fix_.velEnu[0] + fix_.velEnu[1] * fix_.velEnu[1]);
        double h = std::atan2(fix_.velEnu[0], fix_.velEnu[1]) * kRadToDeg;
        v->headingDeg = v->speedMps >= kMinSpeedForHeading ? (h < 0 ? h + 360 : h) : 0;
    }
    v->history.assign(history_.begin(), history_.end());
    v->acquisition = lastAcq_;
    v->searching = searchingPrn_;
    v->searches = searches_;
    v->droppedSamples = dropped_;
    v->interferenceBins = excision_.cutBins();
    v->interferenceDb = excision_.strongestDb();
    v->subframes = subframes_;
    unsigned parity = 0, refused = 0;
    for (std::size_t i = 0; i < ch_.size(); ++i) parity += ch_[i].parityFailures();
    for (std::map<int, SatInfo>::const_iterator it = sats_.begin(); it != sats_.end(); ++it) refused += it->second.assembler.refused();
    v->parityFailures = parityFailures_ + parity;
    v->ephemerisRefused = refused;

    std::map<int, SatView> list;
    for (std::size_t i = 0; i < ch_.size(); ++i) {
        const Channel& c = ch_[i];
        if (!c.active()) continue;
        SatView s;
        s.prn = c.prn();
        s.inChannel = true;
        s.cn0 = c.cn0();
        s.doppler = c.carrierHz();
        s.codePhase = c.codePhase();
        s.lockMetric = c.lockMetric();
        switch (c.state()) {
        case ChannelState::PullIn: s.state = SatState::PullIn; break;
        case ChannelState::Track: s.state = SatState::Track; break;
        case ChannelState::BitSync: s.state = SatState::BitSync; break;
        default: s.state = SatState::Frame; break;
        }
        list[s.prn] = s;
        ++v->tracked;
    }
    for (std::map<int, SatInfo>::const_iterator it = sats_.begin(); it != sats_.end(); ++it) {
        const SatInfo& si = it->second;
        bool inList = list.count(it->first) != 0;
        if (!inList && !(si.posKnown && si.el > 0)) continue;
        SatView& s = list[it->first];
        s.prn = it->first;
        s.hasEphemeris = v->timeKnown ? ephemerisUsable(si.eph, tow) : si.eph.valid;
        s.hasAlmanac = si.alm.valid;
        s.positionKnown = si.posKnown;
        s.azimuth = si.az;
        s.elevation = si.el;
        s.used = si.used;
        s.residual = si.residual;
        if (!inList) s.state = SatState::Predicted;
        else if (s.used) s.state = SatState::Used;
        else if (s.state == SatState::Frame && s.hasEphemeris) s.state = SatState::Ephemeris;
        if (s.used) ++v->used;
    }
    for (std::map<int, SatView>::iterator it = list.begin(); it != list.end(); ++it) {
        it->second.system = systemOf(it->first);
        v->satellites.push_back(it->second);
    }

    // The scope: the chosen satellite, else the strongest tracked.
    const Channel* pick = 0;
    for (std::size_t i = 0; i < ch_.size(); ++i) {
        if (!ch_[i].active()) continue;
        if (selected_ && ch_[i].prn() == selected_) {
            pick = &ch_[i];
            break;
        }
        if (!selected_ && (!pick || ch_[i].cn0() > pick->cn0())) pick = &ch_[i];
    }
    if (pick) {
        v->scope.prn = pick->prn();
        v->scope.prompts.assign(pick->prompts().begin(), pick->prompts().end());
        v->scope.dll.assign(pick->dllErrors().begin(), pick->dllErrors().end());
        v->scope.early = pick->early();
        v->scope.prompt = pick->prompt();
        v->scope.late = pick->late();
        v->scope.carrierHz = pick->carrierHz();
        v->scope.codeHz = pick->codeHz();
    }
    {
        std::lock_guard<std::mutex> lk(viewMutex_);
        view_ = v;
    }
    if (listener_) listener_();
}

}  // namespace gnss
