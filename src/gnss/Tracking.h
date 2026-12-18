// ============================================================================
//  tuiradio-gnss - a GPS L1 C/A positioning receiver in C++11 (part of
//  TUIRadio, https://github.com/solariun/TUIRadio).
//  SPDX-License-Identifier: GPL-3.0-or-later
// ----------------------------------------------------------------------------
//  File:   src/gnss/Tracking.h
//  Layer:  Library libtuiradio-gnss (public header)
//
//  What this file does
//  -------------------
//  One tracking channel: it follows one satellite's code and carrier.
//    - Correlators: early, prompt and late replicas, half a chip apart.
//    - DLL: normalised early-minus-late envelope, carrier aided, 2 Hz.
//    - Carrier: a second-order FLL (cross / dot) pulls in for the first
//      kPullInMs, then a third-order PLL (Costas atan) with FLL assist
//      (Kaplan, "Understanding GPS", 5.4: the PLL's three integrators take
//      the FLL error one integrator higher).
//    - Lock: cos 2 dphi over 10 ms coherent sums, smoothed; C/N0 by the
//      moments method (M2M4: data- and phase-insensitive).
//    - Bit sync: a 20-bin histogram of the prompt's sign changes; then the
//      20 ms sums are the navigation bits, given to an LnavDecoder.
//    - Time: the code epochs are counted; with a subframe's HOW the channel
//      knows the transmit time of every sample (transmitTime()).
//
//      gnss::Channel ch(2.048e6);
//      ch.start(7, codePhase, doppler, sampleIndex);
//      ch.process(x, n, firstSampleIndex);    // every block, in order
//      LnavSubframe sf; while (ch.takeSubframe(sf)) ...
//
//  How it fits in
//  --------------
//  The receiver owns 12 channels on the decoder thread (D65), starts them
//  from acquisition results, reads their measurements every epoch.
//
//  Contributing
//  ------------
//  The inner loop runs per sample per channel: no divisions, no
//  allocations, the carrier from a table.  Tests: tests/test_gnss.cpp.
// ============================================================================
#ifndef TUIRADIO_GNSS_TRACKING_H
#define TUIRADIO_GNSS_TRACKING_H

#include <complex>
#include <cstdint>
#include <deque>
#include <vector>

#include "gnss/Lnav.h"

namespace gnss {

enum class ChannelState { Idle, PullIn, Track, BitSync, Frame };
const char* channelStateName(ChannelState s);

struct TrackingConfig {
    TrackingConfig();
    double pllHz, fllHz, fllFineHz, fllAssistHz, dllHz;  // noise bandwidths
    double spacing;                                      // early / late offset, chips
    int pullInMs;                                        // FLL on 1 ms products (+-250 Hz)
    int fineMs;                                          // then FLL on 5 ms sums (+-50 Hz, quieter)
    double lossCn0;                           // dB-Hz: below this ...
    int lossMs;                               // ... for this long: lost
    // Weak tracking (R6q.18), for channels started weak: frequency lock
    // only, phase-insensitive throughout.
    double weakFllHz, weakDllHz;              // on 5 ms sums, then 10 ms half-bit sums
    double weakLossCn0;
    int weakLossMs;
    int weakBitSyncMs;                        // energy bit sync: ms gathered per decision
    double weakBitSyncRatio;                  // the best offset over the median, at least
};

class Channel {
public:
    static const int kPromptHistory = 250;  // prompt values kept for the scope
    static const int kDllHistory = 200;
    explicit Channel(double sampleRate, const TrackingConfig& cfg = TrackingConfig());
    // Begins tracking: the code's phase (chips) and Doppler at sample index n0.
    void start(int prn, double codePhase, double doppler, long long n0, bool weak = false);
    void stop();
    // Samples x[0..n) with x[0] at absolute index first (the stream in order;
    // a jump forward is a gap, bridged at the current rates).
    void process(const std::complex<float>* x, std::size_t n, long long first);

    bool active() const { return state_ != ChannelState::Idle; }
    bool lost() const { return lost_; }
    int prn() const { return prn_; }
    ChannelState state() const { return state_; }
    double cn0() const { return cn0_; }
    double carrierHz() const { return carrierHz_; }
    double codeHz() const { return codeHz_; }
    double codePhase() const { return codePhase_; }  // chips, at the next sample
    double lockMetric() const { return lock_; }
    bool phaseLocked() const;
    bool weak() const { return weak_; }
    // Good for a pseudo-range: phase locked, or weak and past bit sync with
    // C/N0 over the weak loss level.
    bool usable() const;
    long long epochs() const { return epochs_; }
    double runSeconds() const;

    // Subframes found since the last call.
    bool takeSubframe(LnavSubframe& sf);
    // Sets the time reference: the code epoch msStart began at GPS time
    // `tow` (seconds of week, satellite time).
    void setTimeReference(long long msStart, double tow);
    bool hasTime() const { return hasTime_; }
    // Satellite (signal) time at the next sample to be processed.
    double transmitTime() const;

    // The scope: recent prompts, E/P/L magnitudes (smoothed), DLL errors.
    const std::deque<std::complex<float> >& prompts() const { return prompts_; }
    const std::deque<float>& dllErrors() const { return dllHistory_; }
    float early() const { return eMag_; }
    float prompt() const { return pMag_; }
    float late() const { return lMag_; }
    unsigned gaps() const { return gaps_; }
    // The carrier phase the NCO has turned through since start (cycles), and a
    // number that changes whenever that phase is not continuous (restart, gap).
    double carrierCycles() const;
    unsigned continuity() const { return continuity_; }
    unsigned parityFailures() const { return lnav_.parityFailures(); }

private:
    void endEpoch();
    void loops(std::complex<float> e, std::complex<float> p, std::complex<float> l);
    void navigation(std::complex<float> p);
    void bridge(long long samples);
    void weakLoops(std::complex<float> e, std::complex<float> p, std::complex<float> l);
    void weakBitSync(std::complex<float> p, long long e);
    void dllStep(std::complex<float> e, std::complex<float> l, double bandwidthHz);
    void weakMoments(std::complex<float> h, int ms);

    double rate_;
    TrackingConfig cfg_;
    std::vector<std::int8_t> code_;  // 1023 chips + wrap
    ChannelState state_;
    int prn_;
    bool lost_;
    // NCOs
    double codePhase_, codeHz_;
    long long carrPhase_;      // cycles x 2^32, accumulated (the carrier phase)
    double carrierHz_;
    long long next_;
    // correlator sums of the epoch in progress
    std::complex<float> e_, p_, l_;
    // loop state
    double velInt_, accInt_;  // rad/s, rad/s^2
    std::complex<float> prevP_;
    bool havePrev_;
    std::complex<float> sum5_, prev5_;  // the fine FLL's 5 ms sums
    int count5_;
    bool havePrev5_;
    long long epochs_;
    // lock and C/N0
    std::complex<float> coh_;
    int cohCount_;
    double lockAcc_;
    int lockCount_;
    double lock_;
    double m2_, m4_;
    int momentCount_;
    double cn0_;
    int lowMs_;
    // bit sync and data
    int hist_[kMsPerBit];
    int histTotal_, histMs_;
    int bitOffset_;
    std::complex<float> bitSum_;
    int bitMs_;
    long long bitStart_;
    LnavDecoder lnav_;
    // weak tracking
    bool weak_;
    std::complex<float> wE_, wP_, wL_, wPrev_;
    int wCount_;
    bool wHavePrev_;
    std::complex<float> ring_[kMsPerBit];
    std::complex<float> ringSum_;
    double energy_[kMsPerBit];
    int energyMs_;
    std::complex<float> prevBit_;
    bool havePrevBit_, absBit_;
    std::deque<LnavSubframe> subframes_;
    // time
    bool hasTime_;
    long long refMs_;
    double refTow_;
    // scope
    std::deque<std::complex<float> > prompts_;
    std::deque<float> dllHistory_;
    float eMag_, pMag_, lMag_;
    unsigned gaps_;
    unsigned continuity_;
};

}  // namespace gnss

#endif
