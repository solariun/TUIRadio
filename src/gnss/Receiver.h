// ============================================================================
//  tuiradio-gnss - a GPS L1 C/A positioning receiver in C++11 (part of
//  TUIRadio, https://github.com/solariun/TUIRadio).
//  SPDX-License-Identifier: GPL-3.0-or-later
// ----------------------------------------------------------------------------
//  File:   src/gnss/Receiver.h
//  Layer:  Library libtuiradio-gnss (public header)
//
//  What this file does
//  -------------------
//  The whole receiver: samples in, a published View out (satellites,
//  scopes, the acquisition grid, the fix).  It owns
//    - the acquisition worker (its own thread, woken by a condition
//      variable; or inline when `threaded` is off, for tests), which
//      searches one satellite at a time on K ms copied from the stream;
//    - 12 tracking channels (on the caller's thread, D65);
//    - per satellite: the LNAV ephemeris assembler, its ephemeris and
//      almanac; the ionosphere and UTC parameters;
//    - the measurement epoch (every 100 ms): pseudoranges, the PVT, the
//      receiver clock (steered when its bias passes 1 ms), the drift;
//    - the search plan: cold (every PRN), warm (almanac + last fix + time:
//      only satellites predicted up, a narrow Doppler window), hot
//      (ephemeris younger than 4 h: a fix as soon as the TOW is read).
//
//      gnss::ReceiverOptions o;  o.sampleRate = 2.048e6;
//      gnss::Receiver rx(o);
//      rx.onView([]{ ... });            // a new View is ready (any thread)
//      rx.process(iq, n);                // the stream, block after block
//      std::shared_ptr<const gnss::View> v = rx.view();
//
//  How it fits in
//  --------------
//  TUIRadio's GNSS decoder (decoders/Gnss.cpp) owns one and feeds it the
//  IQ at 2.048 or 4.096 MS/s; the screen reads only Views.
//
//  Contributing
//  ------------
//  Views are immutable once published (shared_ptr<const View>): the screen
//  never waits on the receiver.  Tests: tests/test_gnss_e2e.cpp.
// ============================================================================
#ifndef TUIRADIO_GNSS_RECEIVER_H
#define TUIRADIO_GNSS_RECEIVER_H

#include <atomic>
#include <complex>
#include <condition_variable>
#include <deque>
#include <functional>
#include <map>
#include <memory>
#include <mutex>
#include <string>
#include <thread>
#include <vector>

#include "gnss/Acquisition.h"
#include "gnss/Excision.h"
#include "gnss/Gnss.h"
#include "gnss/Lnav.h"
#include "gnss/Pvt.h"
#include "gnss/Store.h"
#include "gnss/Tracking.h"

namespace gnss {

struct ReceiverOptions {
    ReceiverOptions();
    double sampleRate;
    int channels;
    bool threaded;
    bool sbas, qzss;
    int blocks;              // K ms non-coherent (normal search)
    bool deepSearch;         // the weak search and weak tracking (R6q.17, R6q.18)
    int weakMs;              // Deep search: ms searched in all
    int weakCoherentMs;      // Deep search: ms coherent
    double searchHalfWidth;  // Hz, once the clock's offset is roughly known
    double wideHalfWidth;    // Hz, the first satellite on an unknown clock
    double narrowHalfWidth;  // Hz, around a predicted Doppler (warm)
    bool driftKnown;         // the receiver's clock error from the store
    double driftPpm;
    double elevationMaskDeg;
    double epochSeconds;     // measurement epoch
    double viewSeconds;      // how often a View is published
    double approxUnix;       // the computer's clock at the first sample (0: unknown)
    bool excision;           // narrowband interference cut (Excision.h; default on)
    bool dcBlock;            // the front end's DC offset removed first (R6q.14; default on)
    bool approxKnown;        // a rough place (the station's locator) for coarse time and predictions
    double approxLatDeg, approxLonDeg;
    TrackingConfig tracking;
};

// A satellite's state as the screen shows it.
enum class SatState { Search, PullIn, Track, BitSync, Frame, Ephemeris, Used, Predicted };
const char* satStateName(SatState s);

struct SatView {
    SatView();
    int prn;
    System system;
    SatState state;
    bool inChannel, hasEphemeris, hasAlmanac, used, positionKnown;
    double cn0, doppler, codePhase, lockMetric;
    double azimuth, elevation;  // rad (positionKnown)
    double residual;            // m (used)
};

struct ScopeView {
    ScopeView();
    int prn;
    std::vector<std::complex<float> > prompts;
    std::vector<float> dll;
    float early, prompt, late;
    double carrierHz, codeHz;
};

struct HistoryPoint {
    double ecef[3];
    double seconds;  // receiver run time
};

struct View {
    View();
    unsigned long long serial;
    double runSeconds;
    std::vector<SatView> satellites;  // every PRN in a channel, with data, or predicted up
    int tracked, used;
    bool haveFix;
    Fix fix;
    bool coarseTime;                  // the fix is a coarse-time one (R6q.19): codes and stored orbits only
    double ttff;                      // s from the first sample, -1 before the first fix
    std::string start;                // "cold", "warm", "hot"
    bool timeKnown;
    int week;
    double tow;                       // GPS seconds of week (receiver, corrected)
    double unixUtc;
    int leapSeconds;
    bool leapFromSatellite;
    bool driftKnown;
    double driftPpm;
    double speedMps, headingDeg;      // with a velocity
    std::vector<HistoryPoint> history;
    ScopeView scope;
    AcqResult acquisition;            // the last search (grid kept)
    int searching;                    // the PRN being searched (0: none)
    unsigned long long searches;
    unsigned long long droppedSamples;
    unsigned subframes, parityFailures, ephemerisRefused;
    int interferenceBins;             // spectrum bins cut (of kExcisionSize), now
    double interferenceDb;            // the strongest bin over the median
};

class Receiver {
public:
    explicit Receiver(const ReceiverOptions& o);
    ~Receiver();
    // The stream, in order.
    void process(const std::complex<float>* x, std::size_t n);
    // n samples were lost (the decoder queue dropped them).
    void gap(std::size_t n);
    // The latest View (never null).
    std::shared_ptr<const View> view() const;
    // Called (from the processing thread) whenever a View is published.
    void onView(const std::function<void()>& f);
    // The satellite the scopes show (0: the strongest tracked).
    void select(int prn);
    void setDeepSearch(bool on);
    // Warm/hot start data; the fix's ECEF and the drift go in too.
    void load(const StoreData& d, const std::string& deviceId);
    StoreData store(const std::string& deviceId, const StoreData& previous) const;
    const ReceiverOptions& options() const { return opt_; }

private:
    struct SatInfo {
        SatInfo();
        Ephemeris eph;
        EphemerisAssembler assembler;
        Almanac alm;
        double az, el, residual;
        bool posKnown, used;
        int tries;
    };
    // Carrier smoothing of the code (Hatch filter), per satellite.
    struct Smooth {
        Smooth();
        bool valid;
        unsigned continuity;
        double rho, cycles;
        long long sample;
        int count;
    };
    struct Target {
        Target();
        int prn;
        double center, halfWidth;
    };
    struct Request {
        Request();
        std::vector<Target> targets;  // searched on the same samples (Deep search: several, R6q.17)
        long long start;
        int blocks;  // ms collected
        bool weak;   // Deep search (Acquisition::deepSearch)
        std::vector<std::complex<float> > samples;
    };

    void worker();
    struct Found {
        AcqResult result;
        long long start;  // the sample the search's samples began at
        bool weak;        // from a Deep search: a weak channel, the reference floor (R6q.16-18)
    };
    void run(const Request& r, std::deque<Found>& out) const;
    void target(int prn, Target& t) const;
    void applyResults();
    void schedule();
    void collect(const std::complex<float>* x, std::size_t n, long long first);
    void startFrom(const Found& f);
    void handleSubframes(Channel& ch);
    void epoch();
    void coarseEpoch();
    void predict(double tow);
    bool timeNow(double& tow) const;
    void publish();
    std::vector<int> candidates();
    bool predictedDoppler(int prn, double tow, double& hz) const;
    int weekHint() const;
    bool ephemerisUsable(const Ephemeris& e, double tow) const;

    ReceiverOptions opt_;
    long long n_;          // samples so far (the next sample's index)
    long long epochSamples_, nextEpoch_, viewSamples_, nextView_, nextPredict_;
    std::vector<Channel> ch_;
    std::map<int, SatInfo> sats_;
    std::map<int, Smooth> smooth_;
    std::vector<std::complex<float> > clean_;  // the input with hostile samples zeroed, DC removed, interference cut
    std::complex<double> dc_;                  // the DC blocker's running mean
    Excision excision_;
    double inputSeconds() const;
    Iono iono_;
    Utc utc_;
    // time and position
    bool rxTimeKnown_;
    double t0_;            // receiver time (s of week) at sample 0
    int week_;
    bool haveFix_;
    Fix fix_;
    bool coarse_;
    long long fixSample_;
    double ttff_;
    bool posKnown_;
    double pos_[3];
    bool driftKnown_;
    double driftMps_;      // receiver clock drift, m/s (c x ppm)
    bool firstDoppler_;
    double firstDopplerHz_;
    std::string start_;
    std::deque<HistoryPoint> history_;
    long long nextHistory_;
    // acquisition
    Acquisition acq_;
    std::vector<int> queue_;
    Request collecting_;
    bool isCollecting_;
    bool searchBusy_;
    AcqResult lastAcq_;
    // Deep search's noise floor (R6q.16): the excess, over the threshold, of
    // the last reference-code searches.
    std::deque<double> referenceExcess_;
    int nextReference_;
    unsigned long long searches_;
    int searchingPrn_;
    std::mutex acqMutex_;
    std::condition_variable acqCv_;
    std::deque<Request> pending_;
    std::deque<Found> results_;
    bool stop_;
    std::thread thread_;
    // view
    mutable std::mutex viewMutex_;
    std::shared_ptr<const View> view_;
    std::function<void()> listener_;
    int selected_;
    unsigned long long serial_, dropped_;
    unsigned subframes_, parityFailures_;
    int pass_;
    std::atomic<bool> cancel_;  // set by the destructor: a running search gives up
};

}  // namespace gnss

#endif
