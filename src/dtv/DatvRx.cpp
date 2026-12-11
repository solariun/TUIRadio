// ============================================================================
//  TUIRadio - a terminal software-defined radio receiver, in C++11.
//  SPDX-License-Identifier: GPL-3.0-or-later
// ----------------------------------------------------------------------------
//  File:   src/dtv/DatvRx.cpp
//  Layer:  Library libtuiradio-dtv
//
//  The DATV receiver (see DatvRx.h), from ETSI EN 300 421 and EN 302 307-1.
//
//  Its parts, in the order the samples meet them:
//
//    SpectrumProbe   averaged power spectrum -> the signal's centre and its
//                    -3 dB width (a raised-cosine spectrum is at half power
//                    exactly +-symbol rate / 2 from its centre, whatever the
//                    roll-off);
//    FrontEnd        DC removal, the mixer (NCO), a decimating FIR;
//    SymbolSync      the polyphase matched filter / interpolator, Gardner
//                    timing loop, AGC;
//    S2Path          PL-header search, framing, carrier tracking, the frames
//                    handed to the FEC (on the pool);
//    DvbsPath        fourth-power frequency estimate, PLL, the code-rate /
//                    phase / inversion search, Viterbi, deinterleaver, RS,
//                    energy dispersal;
//    Impl            which symbol rate is tried, lock and loss, the TS out.
// ============================================================================
#include "DatvRx.h"

#include "Fec.h"
#include "Dvbt2.h"
#include "dsp/Fft.h"

#include <algorithm>
#include <chrono>
#include <cmath>
#include <condition_variable>
#include <cstdarg>
#include <cstdio>
#include <deque>
#include <mutex>
#include <thread>

namespace dtv {
namespace datv {

namespace {

typedef std::complex<double> Cd;

const double kPi = 3.14159265358979323846;
const double kTwoPi = 2 * kPi;

// ---- the symbol-rate ladder of amateur DATV (S/s)
const double kLadder[] = {25e3, 33e3, 66e3, 125e3, 250e3, 333e3, 500e3, 1e6, 1.5e6, 2e6};
const int kLadderSize = sizeof kLadder / sizeof kLadder[0];
const double kLadderSpan = 1.75;   // candidates within this ratio of the measured width
const int kMaxCandidates = 3;
const double kOffLadder = 0.12;    // a width this far (ratio) from every rung is tried as measured too

// ---- the spectrum probe
const int kSpectrumBlocks = 48;
const int kBinsPerLowestRate = 16;   // auto: FFT bins across the narrowest ladder rate
const int kBinsPerRate = 64;         // a set rate: bins across it
const int kMinFft = 1024, kMaxFft = 65536;
const double kFloorPercentile = 0.25;
const int kMinSmooth = 5;            // bins averaged (odd)
const int kSmoothDivisor = 256;      // ... or n / 128 + 1
const double kRegionRatio = 1.3;     // a region: above the floor by this (power)
const double kMinWidthOfLowest = 0.5;  // narrowest region: half the lowest rate

// ---- front end and timing
const double kDcPole = 1.0 / 65536;
const float kMaxInput = 1e12f;     // larger samples are broken ones
const double kBlank = 64;          // a sample 18 dB over the recent power is an impulse
const double kBlankPole = 1.0 / 1024;
const double kTargetSps = 4;       // decimate to 4 ... 8 samples a symbol
const double kMinSps = 2.2;        // below: the rate cannot be received
const int kDecimTapsPerFactor = 12;
const int kRenormEvery = 4096;     // NCO renormalisation
const int kPhases = 64;            // polyphase filter phases per input sample
const double kRrcSpan = 10;        // matched filter length, symbols
const double kRollOffSearch = 0.35;
const double kGardnerGain = 1.5;   // the TED's slope (unit-energy symbols, RC pulse)
const double kTimingBwSearch = 5e-3, kTimingBwLocked = 2e-3;  // loop noise bandwidth x T
const double kDamping = 0.7071;
const double kMaxClockError = 0.02;  // the period may differ by 2 % from nominal
const double kAgcFast = 1.0 / 64, kAgcSlow = 1.0 / 2048;
const int kAgcFastSymbols = 512;
const double kAgcClip = 16;
const int kSettleSymbols = 600;    // loops settling before any detection

// ---- DVB-S2 framing
const int kPlsCodes = 128;
const int kPlsSymbols = kPlHeaderSymbols - kSofSymbols;  // 64
const int kPlsPairs = kPlsSymbols / 2;
const double kSofPreThreshold = 0.30;   // SOF-only differential correlation (normalised)
const double kDiffThreshold = 0.40;     // SOF + PLS pairs differential correlation
const int kLocalWindow = 3;             // symbols a peak must stay the best for
const double kMaxOmega = 0.6;           // rad / symbol: the largest offset left after centring (~10 %)
const double kGridStep = 0.012;         // rad / symbol: frequency hypotheses for a new header
const int kGridHalf = 25;
const double kTrackGridStep = 0.004;
const int kTrackGridHalf = 2;
const double kHeaderAccept = 0.5;       // coherent header metric to start
const double kTrackAccept = 0.35;       // ... where a header is expected
const int kSlack = 2;                   // symbols a header may move (timing slips)
const int kMaxMisses = 3;
const int kMaxPending = 8;
const int kChunks = 6;                  // header phase fit: 6 chunks of 15
const double kS2LoopBw = 1.5e-3;        // carrier loop noise bandwidth x T
// Under this MER (the last frame's) a frame with pilots takes its phase
// from them (each block's 36 averaged, linear between blocks) rather than
// from the decision-directed loop, whose decisions are then too often wrong
// (QPSK 1/4 and 1/3 work from -2.4 dB Es/N0).
const float kPilotPhaseMer = 5.f;
const double kFrameFreqGain = 0.5;      // header-to-header frequency correction
const int kMaxFrame = 33282;            // QPSK normal with pilots
const float kTiny = 1e-12f;

// ---- DVB-S
const int kFreqSymbols = 4096;          // fourth-power FFT
const int kPllSettle = 2000;
const int kScreenSymbols = 2048;        // per hypothesis (channel errors)
const int kTestSymbols = 16384;         // the best ones: long enough for 8+ packets
const int kConfirm = 4;                 // DVB-S: hypotheses sync-tested: the best overall ...
const int kConfirmPerRate = 2;
// DVB-S's search (92 short Viterbi screens and ~14 long sync tests per
// attempt) costs ~19 Viterbi symbols per symbol of signal: on noise at 500
// kS/s already slower than real time.  After a failed attempt the next one
// starts far enough ahead that searching takes at most kSearchShare of real
// time (at most kMaxSearchIdleSeconds of signal skipped; the first attempt
// is at once, so a signal there locks as fast as before).
const double kSearchShare = 0.25;
const double kMaxSearchIdleSeconds = 2;           // ... and of each rate
const double kDvbsPllBw = 3e-3;
const int kPacket = 188, kRsPacket = 204;
const int kRsPacketBits = kRsPacket * 8;
const std::uint8_t kSync = 0x47, kSyncInverted = 0xB8;
const int kGroup = 8;
const int kIlBranches = 12, kIlDepth = 17;
const int kIlWarmup = kIlBranches - 1;  // packets out of the deinterleaver before real ones
const double kSyncShare = 0.8;          // sync bytes found / expected to accept
const int kMinSyncPackets = 6;
const int kSyncWindow = 32;             // locked: the last packets' syncs ...
const int kSyncLost = 16;               // ... this many bad: lost
const unsigned long long kBerWindowBits = 50000;

// ---- trials
const long kTrialSymbols = 50000;       // a candidate rate's chance
const long kTrialS2Extend = 3 * kMaxFrame;  // more when DVB-S2 headers were seen
const long kRelockSymbols = 3 * kMaxFrame;
const double kRecentre = 0.01;          // move the mixer when the loops hold 1 % of the rate
const int kConstellationPoints = 2000;
const int kMaxLog = 200;
// While searching an empty band the same failures repeat every second: one
// such line per kSearchLogSeconds of signal (the status's `why` keeps the
// latest).  Lock, loss and header lines are always logged.
const double kSearchLogSeconds = 10;
const std::size_t kPiece = 32768;  // input samples through the chain between checks

std::string fmt(const char* f, ...) {
    char b[256];
    va_list a;
    va_start(a, f);
    std::vsnprintf(b, sizeof b, f, a);
    va_end(a);
    return b;
}

double wrapPi(double x) {
    while (x > kPi) x -= kTwoPi;
    while (x < -kPi) x += kTwoPi;
    return x;
}

// Second-order loop gains (noise bandwidth bnT, damping, detector gain kd).
void loopGains(double bnT, double kd, double& kp, double& ki) {
    const double th = bnT / (kDamping + 1 / (4 * kDamping));
    const double d = 1 + 2 * kDamping * th + th * th;
    kp = 4 * kDamping * th / d / kd;
    ki = 4 * th * th / d / kd;
}

// ===================================================================== probe

class SpectrumProbe {
public:
    struct Result {
        bool found = false;
        double centreHz = 0, widthHz = 0, snrDb = 0;
    };
    void start(int nfft) {
        n_ = nfft;
        fft_.resize(nfft);
        acc_.assign(static_cast<std::size_t>(nfft), 0.0);
        buf_.resize(static_cast<std::size_t>(nfft));
        fill_ = 0;
        blocks_ = 0;
        win_.resize(static_cast<std::size_t>(nfft));
        for (int i = 0; i < nfft; ++i) win_[i] = static_cast<float>(0.5 - 0.5 * std::cos(kTwoPi * i / nfft));
    }
    // Takes samples until enough blocks are in; how many it took.
    std::size_t feed(const Cf* x, std::size_t n) {
        std::size_t used = 0;
        while (used < n && blocks_ < kSpectrumBlocks) {
            const std::size_t m = std::min(n - used, static_cast<std::size_t>(n_) - fill_);
            for (std::size_t i = 0; i < m; ++i) buf_[fill_ + i] = x[used + i] * win_[fill_ + i];
            fill_ += m;
            used += m;
            if (fill_ == static_cast<std::size_t>(n_)) {
                fft_.forward(&buf_[0]);
                for (int i = 0; i < n_; ++i) acc_[i] += std::norm(buf_[i]);
                fill_ = 0;
                ++blocks_;
            }
        }
        return used;
    }
    bool done() const { return blocks_ >= kSpectrumBlocks; }

    Result analyse(double fs, double minWidthHz) const {
        Result r;
        const int n = n_;
        // centred: s[i] is the bin at (i - n / 2) fs / n
        std::vector<double> s(static_cast<std::size_t>(n)), sm(static_cast<std::size_t>(n));
        for (int i = 0; i < n; ++i) s[i] = acc_[static_cast<std::size_t>((i + n / 2) % n)];
        const int w = std::max(kMinSmooth, 2 * (n / kSmoothDivisor) + 1);
        double run = 0;
        for (int i = -w / 2; i <= w / 2; ++i) run += s[static_cast<std::size_t>((i + n) % n)];
        for (int i = 0; i < n; ++i) {
            sm[i] = run / w;
            run += s[static_cast<std::size_t>((i + w / 2 + 1) % n)] - s[static_cast<std::size_t>((i - w / 2 + n) % n)];
        }
        std::vector<double> sorted(sm);
        std::nth_element(sorted.begin(), sorted.begin() + static_cast<std::ptrdiff_t>(n * kFloorPercentile), sorted.end());
        const double floor = sorted[static_cast<std::size_t>(n * kFloorPercentile)];
        if (!(floor > 0)) return r;
        const double binHz = fs / n;
        const int minBins = std::max(4, static_cast<int>(minWidthHz / binHz));
        // regions above the floor; the one nearest the centre
        int bestL = -1, bestR = -1;
        double bestDist = 1e300;
        for (int i = 0; i < n;) {
            if (sm[i] <= floor * kRegionRatio) {
                ++i;
                continue;
            }
            int j = i;
            while (j + 1 < n && (sm[j + 1] > floor * kRegionRatio ||
                                 (j + w + 1 < n && sm[j + w + 1] > floor * kRegionRatio)))
                ++j;
            if (j - i + 1 >= minBins) {
                const double dist = std::fabs((i + j) / 2.0 - n / 2);
                if (dist < bestDist) {
                    bestDist = dist;
                    bestL = i;
                    bestR = j;
                }
            }
            i = j + 1;
        }
        if (bestL < 0) return r;
        // the plateau: the median of the region's middle half
        const int q = (bestR - bestL) / 4;
        std::vector<double> mid(sm.begin() + bestL + q, sm.begin() + bestR - q + 1);
        std::nth_element(mid.begin(), mid.begin() + static_cast<std::ptrdiff_t>(mid.size() / 2), mid.end());
        const double plateau = mid[mid.size() / 2];
        const double half = floor + 0.5 * (plateau - floor);
        // the outermost half-power crossings (a dip inside the plateau is noise)
        int a = bestL, b = bestR;
        while (a < b && sm[a] < half) ++a;
        while (b > a && sm[b] < half) --b;
        // sub-bin edges (linear between the bins either side of half)
        double left = a, right = b;
        if (a > 0 && sm[a] != sm[a - 1]) left = a - (sm[a] - half) / (sm[a] - sm[a - 1]);
        if (b + 1 < n && sm[b] != sm[b + 1]) right = b + (sm[b] - half) / (sm[b] - sm[b + 1]);
        r.widthHz = (right - left) * binHz;
        r.centreHz = ((left + right) / 2 - n / 2) * binHz;
        r.snrDb = 10 * std::log10(std::max(plateau / floor - 1, 1e-3));
        r.found = r.widthHz >= minWidthHz;
        return r;
    }

private:
    int n_ = 0;
    dsp::detail::Fft fft_;
    std::vector<double> acc_;
    std::vector<Cf> buf_;
    std::vector<float> win_;
    std::size_t fill_ = 0;
    int blocks_ = 0;
};

// ================================================================ front end

// The mixer and a decimating low-pass (Blackman-windowed sinc, cut at half
// the output rate: the signal, at most 0.7 symbol rates either side, is
// under a fifth of the output rate when it has four samples a symbol).
class FrontEnd {
public:
    void configure(double fs, int decim, double cfoHz) {
        fs_ = fs;
        decim_ = std::max(1, decim);
        setCfo(cfoHz);
        taps_.clear();
        if (decim_ > 1) {
            const int len = kDecimTapsPerFactor * decim_ + 1;
            const double fc = 0.5 / decim_;  // of the input rate
            double sum = 0;
            for (int i = 0; i < len; ++i) {
                const double t = i - (len - 1) / 2.0;
                const double sinc = t == 0 ? 2 * fc : std::sin(kTwoPi * fc * t) / (kPi * t);
                const double wb = 0.42 - 0.5 * std::cos(kTwoPi * i / (len - 1)) + 0.08 * std::cos(2 * kTwoPi * i / (len - 1));
                taps_.push_back(static_cast<float>(sinc * wb));
                sum += sinc * wb;
            }
            for (std::size_t i = 0; i < taps_.size(); ++i) taps_[i] = static_cast<float>(taps_[i] / sum);
        }
        reset();
    }
    void reset() {
        hist_.assign(taps_.empty() ? 0 : taps_.size() - 1, Cf(0, 0));
        next_ = hist_.size();
        mixed_ = 0;
    }
    // Where a change of the mixer made now shows, in decimated samples
    // (output j is centred on input sample j D - (taps - 1) / 2).
    double changePoint() const {
        const double centre0 = taps_.empty() ? 0.0 : -(static_cast<double>(taps_.size()) - 1) / 2;
        return (static_cast<double>(mixed_) - centre0) / decim_;
    }
    void setCfo(double hz) {
        cfo_ = hz;
        step_ = std::polar(1.0, -kTwoPi * hz / fs_);
    }
    double cfo() const { return cfo_; }
    double outRate() const { return fs_ / decim_; }

    void process(const Cf* x, std::size_t n, std::vector<Cf>& out) {
        if (decim_ == 1) {
            for (std::size_t i = 0; i < n; ++i) out.push_back(mix(x[i]));
            return;
        }
        for (std::size_t i = 0; i < n; ++i) hist_.push_back(mix(x[i]));
        const std::size_t len = taps_.size();
        while (next_ < hist_.size()) {
            // output at hist_[next_] (the newest sample of its window)
            const Cf* h = &hist_[next_ + 1 - len];
            float re = 0, im = 0;
            for (std::size_t k = 0; k < len; ++k) {
                re += taps_[k] * h[k].real();
                im += taps_[k] * h[k].imag();
            }
            out.push_back(Cf(re, im));
            next_ += static_cast<std::size_t>(decim_);
        }
        // keep the window's history
        const std::size_t drop = next_ - (len - 1);
        if (drop > 0 && drop <= hist_.size()) {
            hist_.erase(hist_.begin(), hist_.begin() + static_cast<std::ptrdiff_t>(drop));
            next_ -= drop;
        }
    }

private:
    Cf mix(const Cf& v) {
        ++mixed_;
        const Cd r = rot_;
        rot_ *= step_;
        if (++count_ >= kRenormEvery) {
            count_ = 0;
            rot_ /= std::abs(rot_);
        }
        return Cf(static_cast<float>(v.real() * r.real() - v.imag() * r.imag()),
                  static_cast<float>(v.real() * r.imag() + v.imag() * r.real()));
    }
    double fs_ = 1, cfo_ = 0;
    int decim_ = 1;
    Cd rot_ = Cd(1, 0), step_ = Cd(1, 0);
    int count_ = 0;
    std::vector<float> taps_;
    std::vector<Cf> hist_;
    std::size_t next_ = 0;
    long long mixed_ = 0;  // input samples mixed since reset
};

// ============================================================ symbol timing

// The matched filter evaluated at any instant: a table of the RRC at
// kPhases fractions of an input sample; Gardner's detector on the samples
// at the symbol and half-way; a second-order loop moves the instants (its
// integrator: the clock error).  The AGC brings the symbols to unit power.
class SymbolSync {
public:
    void configure(double sps, double rollOff) {
        sps_ = sps;
        setRollOff(rollOff);
        omega_ = 0;
        setBandwidth(kTimingBwSearch);
        reset();
    }
    void setRollOff(double a) {
        rollOff_ = a;
        len_ = static_cast<int>(std::ceil(kRrcSpan * sps_)) / 2 * 2 + 2;
        table_.resize(static_cast<std::size_t>((kPhases + 1) * len_));
        for (int p = 0; p <= kPhases; ++p)
            for (int m = 0; m < len_; ++m) {
                const double tau = static_cast<double>(p) / kPhases + len_ / 2 - 1 - m;  // input samples
                table_[static_cast<std::size_t>(p * len_ + m)] = static_cast<float>(rrc(tau / sps_, a));
            }
    }
    double rollOff() const { return rollOff_; }
    void setBandwidth(double bnT) { loopGains(bnT, kGardnerGain, kp_, ki_); }
    void reset() {
        buf_.clear();
        bufBase_ = 0;
        t_ = len_;
        havePrev_ = false;
        power_ = 0;
        count_ = 0;
        marks_.clear();
    }
    // The first symbol whose instant is at or after decimated sample `at`
    // gets the mark `v` (process() reports it).
    void mark(double at, double v) { marks_.push_back(std::make_pair(at, v)); }
    bool marksPending() const { return !marks_.empty(); }
    double clockError() const { return omega_; }  // the symbol lasts (1 + this) nominal periods

    // marked: (index into syms, mark) for the marks reached
    void process(const Cf* x, std::size_t n, std::vector<Cf>& syms, std::vector<std::pair<std::size_t, double> >& marked) {
        buf_.insert(buf_.end(), x, x + n);
        const int half = len_ / 2;
        for (;;) {
            const double period = sps_ * (1 + omega_);
            const double tMid = t_ - period / 2;
            if (static_cast<long>(t_) + half + 1 >= static_cast<long>(buf_.size())) break;
            if (tMid < half) {  // (only at the very start)
                t_ += 1;
                continue;
            }
            const Cf on = interp(t_), mid = interp(tMid);
            // (an impulse moves the average by at most kAgcClip times its step)
            const double p = power_ > 0 ? std::min<double>(std::norm(on), kAgcClip * power_) : std::norm(on);
            const double a = count_ < kAgcFastSymbols ? kAgcFast : kAgcSlow;
            power_ = power_ > 0 ? power_ + a * (p - power_) : p;
            if (!std::isfinite(power_)) power_ = 0;
            ++count_;
            const float g = static_cast<float>(1 / std::sqrt(power_ + kTiny));
            const Cf y = on * g, ym = mid * g;
            double e = 0;
            if (havePrev_) {
                e = ((y - prev_) * std::conj(ym)).real();
                e = std::max(-1.0, std::min(1.0, e));
            }
            prev_ = y;
            havePrev_ = true;
            while (!marks_.empty() && static_cast<double>(bufBase_) + t_ >= marks_.front().first) {
                marked.push_back(std::make_pair(syms.size(), marks_.front().second));
                marks_.pop_front();
            }
            syms.push_back(y);
            omega_ -= ki_ * e;
            omega_ = std::max(-kMaxClockError, std::min(kMaxClockError, omega_));
            t_ += sps_ * (1 + omega_ - kp_ * e);
        }
        // forget what the next instants cannot reach
        const long keep = static_cast<long>(t_ - sps_ * 2) - half - 1;
        if (keep > 0) {
            buf_.erase(buf_.begin(), buf_.begin() + keep);
            t_ -= static_cast<double>(keep);
            bufBase_ += keep;
        }
    }

private:
    Cf interp(double t) const {
        const long i = static_cast<long>(t);
        const int p = static_cast<int>((t - static_cast<double>(i)) * kPhases + 0.5);
        const float* h = &table_[static_cast<std::size_t>(p * len_)];
        const Cf* x = &buf_[static_cast<std::size_t>(i - len_ / 2 + 1)];
        float re = 0, im = 0;
        for (int m = 0; m < len_; ++m) {
            re += h[m] * x[m].real();
            im += h[m] * x[m].imag();
        }
        return Cf(re, im);
    }
    double sps_ = 4, rollOff_ = kRollOffSearch;
    int len_ = 0;
    std::vector<float> table_;
    std::vector<Cf> buf_;
    long long bufBase_ = 0;  // decimated samples before buf_[0]
    std::deque<std::pair<double, double> > marks_;
    double t_ = 0, omega_ = 0, kp_ = 0, ki_ = 0;
    Cf prev_;
    bool havePrev_ = false;
    double power_ = 0;
    long count_ = 0;
};

// =============================================================== S2 tables

// Shared, built once: the header symbols of every PLS code, the
// differential references, the usable codes.
struct HeaderTables {
    Cf sof[kSofSymbols];
    float sign[kPlsCodes][kPlsSymbols];  // PLS symbol k: base(k) * sign
    Cf base[kPlHeaderSymbols];
    Cf full[kPlsCodes][kPlHeaderSymbols];
    Cf drefSof[kSofSymbols];   // [1 .. 25]
    Cf drefPls[kPlsPairs];
    bool usable[kPlsCodes];
    HeaderTables() {
        for (int k = 0; k < kPlHeaderSymbols; ++k) base[k] = plHeaderBase(k);
        for (int c = 0; c < kPlsCodes; ++c) {
            plHeader(c, full[c]);
            for (int k = 0; k < kPlsSymbols; ++k) {
                const Cf v = full[c][kSofSymbols + k] * std::conj(base[kSofSymbols + k]);
                sign[c][k] = v.real() > 0 ? 1.f : -1.f;
            }
            usable[c] = plsUsable(c);
        }
        for (int k = 0; k < kSofSymbols; ++k) sof[k] = full[0][k];
        drefSof[0] = Cf(0, 0);
        for (int k = 1; k < kSofSymbols; ++k) drefSof[k] = full[0][k] * std::conj(full[0][k - 1]);
        for (int i = 0; i < kPlsPairs; ++i) {
            const int k = kSofSymbols + 2 * i;
            drefPls[i] = full[0][k + 1] * std::conj(full[0][k]);  // (code 0: b7 = 0)
        }
    }
};

const HeaderTables& headerTables() {
    static const HeaderTables t;
    return t;
}

// The MODCOD's demapping tables (shared with the jobs on the pool).
struct DemapTables {
    ModCod mc;
    bool shortFrame = false;
    S2Fec fec;
    int bps = 2;
    std::vector<Cf> points;
    std::vector<int> position;
};

struct BlockScratch {
    std::vector<float> llr;
    std::vector<std::uint8_t> hard;
    t2::LdpcCode::Work work;
};

struct BchTry {
    const t2::Bch* bch = nullptr;
    bool done = false;
    int fixed = 0;
    static bool accept(const std::uint8_t* hard, void* ctx) {
        BchTry& t = *static_cast<BchTry*>(ctx);
        const int r = t.bch->decode(const_cast<std::uint8_t*>(hard));
        if (r < 0) return false;
        t.done = true;
        t.fixed = r;
        return true;
    }
};

// One frame's FEC: its data symbols in (unit scale), the BB frame out.
struct S2Job {
    std::shared_ptr<const DemapTables> t;
    std::vector<Cf> syms;
    float sigma2 = 1;
    int iterations = 30;
    std::vector<std::uint8_t> bits;  // kbch, descrambled
    int used = 0;                    // LDPC iterations
    bool ok = false;
    bool done = false;               // (FecPool::m_)
};

void decodeJob(S2Job& j, BlockScratch& s) {
    const DemapTables& t = *j.t;
    const int n = t.fec.nldpc, bps = t.bps, m = static_cast<int>(t.points.size());
    s.llr.resize(static_cast<std::size_t>(n));
    s.hard.resize(static_cast<std::size_t>(n));
    const float inv = 1.f / std::max(j.sigma2, 1e-4f);
    const int nsym = std::min(static_cast<int>(j.syms.size()), n / bps);
    for (int k = 0; k < nsym; ++k) {
        const Cf v = j.syms[k];
        if (t.mc.mod == Modulation::Qpsk) {
            // max-log: (d(1) - d(0)) = 2 sqrt(2) x
            const float g = 2.f * 1.41421356f * inv;
            s.llr[static_cast<std::size_t>(t.position[2 * k])] = g * v.real();
            s.llr[static_cast<std::size_t>(t.position[2 * k + 1])] = g * v.imag();
            continue;
        }
        float d[32];
        for (int l = 0; l < m; ++l) d[l] = std::norm(v - t.points[l]);
        for (int i = 0; i < bps; ++i) {
            const int bit = 1 << (bps - 1 - i);
            float m0 = 1e30f, m1 = 1e30f;
            for (int l = 0; l < m; ++l) {
                if (l & bit) m1 = std::min(m1, d[l]);
                else m0 = std::min(m0, d[l]);
            }
            s.llr[static_cast<std::size_t>(t.position[k * bps + i])] = (m1 - m0) * inv;
        }
    }
    for (int k = nsym * bps; k < n; ++k) s.llr[static_cast<std::size_t>(k)] = 0;
    const t2::LdpcCode& code = s2Ldpc(t.shortFrame, t.mc.rate);
    const t2::Bch& bch = s2Bch(t.shortFrame, t.mc.rate);
    BchTry bt;
    bt.bch = &bch;
    j.used = code.decode(&s.llr[0], &s.hard[0], j.iterations, s.work, &BchTry::accept, &bt);
    const int fixed = bt.done ? bt.fixed : bch.decode(&s.hard[0]);
    j.ok = fixed >= 0;
    j.bits.assign(s.hard.begin(), s.hard.begin() + t.fec.kbch);
    t2::bbScramble(&j.bits[0], t.fec.kbch);
}

// FEC worker threads: jobs in the order they come; done flags under the lock.
class FecPool {
public:
    ~FecPool() { stop(); }
    void start(int n) {
        while (static_cast<int>(th_.size()) < n) th_.push_back(std::thread(&FecPool::run, this));
    }
    void stop() {
        {
            std::lock_guard<std::mutex> g(m_);
            stop_ = true;
        }
        work_.notify_all();
        for (std::size_t i = 0; i < th_.size(); ++i) th_[i].join();
        th_.clear();
        stop_ = false;
    }
    int size() const { return static_cast<int>(th_.size()); }
    void add(const std::shared_ptr<S2Job>& j) {
        {
            std::lock_guard<std::mutex> g(m_);
            jobs_.push_back(j);
        }
        work_.notify_one();
    }
    bool done(S2Job& j, bool wait) {
        std::unique_lock<std::mutex> g(m_);
        if (wait)
            while (!j.done) done_.wait(g);
        return j.done;
    }

private:
    void run() {
        BlockScratch s;
        std::unique_lock<std::mutex> g(m_);
        for (;;) {
            while (!stop_ && jobs_.empty()) work_.wait(g);
            if (stop_ && jobs_.empty()) return;
            std::shared_ptr<S2Job> j = jobs_.front();
            jobs_.pop_front();
            g.unlock();
            decodeJob(*j, s);
            g.lock();
            j->done = true;
            done_.notify_all();
        }
    }
    std::mutex m_;
    std::condition_variable work_, done_;
    std::deque<std::shared_ptr<S2Job> > jobs_;
    std::vector<std::thread> th_;
    bool stop_ = false;
};

const std::uint8_t kNullHead[4] = {0x47, 0x1F, 0xFF, 0x10};

}  // namespace

// ========================================================================
//                                  Impl
// ========================================================================

struct DatvRx::Impl {
    // ---- settings
    double fs = 0;
    double forcedRate = 0;
    double maxRate = 0;  // the search's ceiling (0: none)
    Standard want = Standard::Auto;
    int goldN = 0;
    int workers = 1;
    int fecIterations = 30;

    // ---- shared with status()
    mutable std::mutex mu;
    DatvStatus st;
    std::vector<Cf> constel;
    std::deque<std::string> logs;

    // ---- search control
    enum Mode { Spectrum, Trial, Locked };
    Mode mode = Spectrum;
    SpectrumProbe probe;
    std::vector<double> candidates;
    int candidate = 0;
    double centreHz = 0;
    double rate = 0;    // the symbol rate being tried / locked
    double sps = 0;     // samples a symbol after decimation
    long trialSymbols = 0, trialBudget = 0;
    bool relock = false;  // a trial after a loss (same rate)

    // ---- the chain
    Cf dc = Cf(0, 0);
    double inPower = 0;  // the blanker's average
    FrontEnd fe;
    SymbolSync sync;
    std::vector<Cf> dec, newSyms;
    std::vector<std::pair<std::size_t, double> > marked;
    std::vector<Cf> sym, dif;  // symbols, and z(k) conj(z(k - 1))
    long long symBase = 0;
    long long symEnd() const { return symBase + static_cast<long long>(sym.size()); }
    Cf z(long long k) const { return sym[static_cast<std::size_t>(k - symBase)]; }
    long long trialStart = 0;

    // frequency steps of the mixer, for the loops still behind them: at
    // symbol `at` the loops' frequency drops by `dw` (rad / symbol)
    struct Step {
        long long at;
        double dw;
    };
    std::deque<Step> stepsS2, stepsS;

    // ---- TS out
    std::vector<std::uint8_t> tsOut;

    // ====================================================== DVB-S2 state
    struct HeaderFix {
        long long pos = 0;
        int code = 0;
        bool inv = false;
        double phase = 0, omega = 0, metric = 0;
        float amp = 1;
    };
    struct S2 {
        bool locked = false;
        long long scan = 0;
        long long bestPos = -1;
        double bestMetric = 0;
        Cd bestC;
        std::deque<std::pair<HeaderFix, bool> > pending;  // (header, its predecessor checked)
        HeaderFix cur;
        bool inv = false;
        double omegaRun = 0;
        int misses = 0;
        bool seen = false;  // headers seen this trial (extends it)
        std::shared_ptr<const DemapTables> tables;
        float mer = 0;
        double ampAvg = 0;
        std::string unusable;
        double rollOff = 0;
        int isi = -1;
        // BB frames to TS
        std::vector<std::uint8_t> carry;
        bool havePrevCrc = false;
        std::uint8_t prevCrc = 0;
        float iterAvg = 0;
    } s2;
    std::deque<std::shared_ptr<S2Job> > inflight;
    FecPool pool;
    BlockScratch scratch;

    // ======================================================= DVB-S state
    struct S {
        enum Stage { Freq, Settle, Test, Run };
        Stage stage = Freq;
        long long freqStart = 0;
        long long pllPos = 0;       // the next symbol through the PLL
        std::vector<Cf> out;        // PLL output, out[0] = symbol outBase
        long long outBase = 0;
        double phase = 0, omega = 0, kp = 0, ki = 0;
        long long testStart = 0;
        bool knownRate = false;
        CodeRate rate = CodeRate::R1_2;
        int attempts = 0;
        // the decoder
        bool locked = false;
        int transform = 0, skip = 0;
        long long readPos = 0;
        bool inverted = false;
        long long bitsToSkip = 0;
        Depuncturer dep;
        Viterbi vit;
        std::vector<float> soft, pairs;
        std::vector<unsigned char> bits;
        int bitFill = 0;
        std::uint8_t byte = 0;
        std::vector<std::uint8_t> pkt;      // interleaved stream, the packet so far
        std::vector<std::uint8_t> dpkt;     // deinterleaved
        ConvInterleaver deil = ConvInterleaver(kIlBranches, kIlDepth, true);
        long packetsIn = 0;
        std::deque<bool> syncs;
        int syncBad = 0;
        ReedSolomon rs = ReedSolomon(16, 0);
        int groupPos = -1;
        EnergyDispersal prbs;
        double merSig = 0, merErr = 0;
        unsigned long long berBits = 0, berErr = 0;
        float ber = -1;
        double amp = 0;
    } s;

    Impl() { applyWorkers(); }

    // ================================================================ util

    void log(const std::string& line) {
        std::lock_guard<std::mutex> g(mu);
        logs.push_back(line);
        while (logs.size() > static_cast<std::size_t>(kMaxLog)) logs.pop_front();
    }
    // A searching line: logged at most once per kSearchLogSeconds of signal.
    double signalSeconds = 0, searchLoggedAt = -kSearchLogSeconds;
    double searchIdleUntil = 0;  // DVB-S's search rests until this (seconds of signal)
    void searchLog(const std::string& line) {
        if (signalSeconds - searchLoggedAt < kSearchLogSeconds) return;
        searchLoggedAt = signalSeconds;
        log(line);
    }
    void why(const std::string& w) {
        std::lock_guard<std::mutex> g(mu);
        st.why = w;
    }
    void applyWorkers() {
        pool.stop();
        if (workers > 1) pool.start(workers);
    }

    // ============================================================ control

    void resetAll() {
        collect(true);
        mode = Spectrum;
        candidates.clear();
        candidate = 0;
        relock = false;
        startProbe();
        dc = Cf(0, 0);
        inPower = 0;
        resetChain();
        std::lock_guard<std::mutex> g(mu);
        st = DatvStatus();
        constel.clear();
        tsOut.clear();
    }

    void startProbe() {
        int n = kMinFft;
        const double lowest = forcedRate > 0 ? forcedRate : kLadder[0];
        const double bins = forcedRate > 0 ? kBinsPerRate : kBinsPerLowestRate;
        while (n < kMaxFft && fs / n > lowest / bins) n *= 2;
        probe.start(n);
    }

    // Everything after the mixer back to the start (the symbol counter goes on).
    void resetChain() {
        fe.reset();
        sync.reset();
        dec.clear();
        symBase = symEnd();
        sym.clear();
        dif.clear();
        stepsS2.clear();
        stepsS.clear();
        resetS2();
        resetS();
    }

    void resetS2() {
        s2.locked = false;
        s2.scan = symEnd();
        s2.bestPos = -1;
        s2.pending.clear();
        s2.misses = 0;
        s2.seen = false;
        s2.carry.clear();
        s2.havePrevCrc = false;
    }

    void resetS() {
        s.stage = S::Freq;
        s.freqStart = symEnd() + kSettleSymbols;
        s.pllPos = symEnd();
        s.out.clear();
        s.outBase = symEnd();
        s.locked = false;
        s.attempts = 0;
        loopGains(kDvbsPllBw, 1.0, s.kp, s.ki);
    }

    // Tries candidate i: the chain set for its rate.
    bool startTrial(int i) {
        while (i < static_cast<int>(candidates.size())) {
            const double r = candidates[static_cast<std::size_t>(i)];
            if (fs / r < kMinSps) {
                why(fmt("%.0f S/s needs a sample rate above %.0f S/s", r, r * kMinSps));
                ++i;
                continue;
            }
            candidate = i;
            rate = r;
            const int decim = std::max(1, static_cast<int>(fs / (kTargetSps * r)));
            fe.configure(fs, decim, centreHz);
            sps = fe.outRate() / r;
            sync.configure(sps, kRollOffSearch);
            resetChain();
            mode = Trial;
            trialSymbols = 0;
            trialBudget = relock ? kRelockSymbols : kTrialSymbols;
            trialStart = symEnd();
            std::lock_guard<std::mutex> g(mu);
            st.symbolRate = r;
            st.cfoHz = centreHz;
            st.why = fmt("trying %.0f S/s at %+.1f kHz (%d of %d)", r, centreHz / 1e3, i + 1,
                         static_cast<int>(candidates.size()));
            return true;
        }
        return false;
    }

    void spectrumDone() {
        const double minW = (forcedRate > 0 ? forcedRate : kLadder[0]) * kMinWidthOfLowest;
        const SpectrumProbe::Result r = probe.analyse(fs, minW);
        candidates.clear();
        relock = false;
        if (!r.found) {
            why("no signal above the noise in the spectrum");
            startProbe();
            return;
        }
        if (forcedRate <= 0 && maxRate > 0 && r.widthHz > maxRate * kLadderSpan) {
            // (a hump this wide is no signal the channel holds: no trial)
            searchLog(fmt("spectrum: a hump %.1f kHz wide: wider than DATV up to %.0f kS/s, not tried", r.widthHz / 1e3, maxRate / 1e3));
            why(fmt("only a hump %.0f kHz wide in the spectrum (wider than the symbol rates searched)", r.widthHz / 1e3));
            startProbe();
            return;
        }
        centreHz = r.centreHz;
        if (forcedRate > 0) {
            candidates.push_back(forcedRate);
        } else {
            std::vector<std::pair<double, double> > byDist;
            double nearest = 1e300;
            for (int i = 0; i < kLadderSize; ++i) {
                const double d = std::fabs(std::log(r.widthHz / kLadder[i]));
                nearest = std::min(nearest, d);
                if (d < std::log(kLadderSpan) && (maxRate <= 0 || kLadder[i] <= maxRate)) byDist.push_back(std::make_pair(d, kLadder[i]));
            }
            std::sort(byDist.begin(), byDist.end());
            for (std::size_t i = 0; i < byDist.size() && static_cast<int>(i) < kMaxCandidates; ++i)
                candidates.push_back(byDist[i].second);
            if (nearest > std::log(1 + kOffLadder) && (maxRate <= 0 || r.widthHz <= maxRate))
                candidates.push_back(std::floor(r.widthHz / 100 + 0.5) * 100);
        }
        searchLog(fmt("spectrum: a signal %.1f kHz wide at %+.1f kHz (%.1f dB over the noise)", r.widthHz / 1e3,
                r.centreHz / 1e3, r.snrDb));
        candidate = 0;
        if (!startTrial(0)) startProbe();
    }

    void trialFailed() {
        if (relock) searchLog("lock not regained: searching the spectrum");
        else if (startTrial(candidate + 1)) return;
        mode = Spectrum;
        relock = false;
        startProbe();
        std::lock_guard<std::mutex> g(mu);
        st.state = DatvStatus::Searching;
        st.standard = Standard::Auto;
        if (st.why.empty() || st.why.compare(0, 6, "trying") == 0)
            st.why = fmt("%.0f S/s: no DVB-S2 header and no DVB-S sync", rate);
    }

    void lockedAs(Standard s0) {
        mode = Locked;
        relock = false;
        sync.setBandwidth(kTimingBwLocked);
        log(fmt("locked: %s at %.0f S/s", standardLabel(s0), rate));
        std::lock_guard<std::mutex> g(mu);
        st.state = DatvStatus::Locked;
        st.standard = s0;
        st.why.clear();
    }

    void lost(const char* what) {
        log(fmt("lock lost (%s)", what));
        mode = Trial;
        relock = true;
        sync.setBandwidth(kTimingBwSearch);
        const double cfoNow = currentCfo();
        centreHz = cfoNow;
        fe.setCfo(cfoNow);
        stepsS2.clear();
        stepsS.clear();
        resetS2();
        resetS();
        trialSymbols = 0;
        trialBudget = kRelockSymbols;
        std::lock_guard<std::mutex> g(mu);
        st.state = DatvStatus::Searching;
        st.standard = Standard::Auto;
        st.why = fmt("lock lost (%s): searching at %.0f S/s", what, rate);
    }

    double hzPerRad() const { return rate / kTwoPi; }

    double currentCfo() const {
        double res = 0;
        if (s2.locked) res = (s2.inv ? -1 : 1) * s2.omegaRun * hzPerRad();
        else if (s.locked || s.stage != S::Freq) res = s.omega * hzPerRad();
        return fe.cfo() + res;
    }

    // ============================================================ samples

    void process(const Cf* x, std::size_t n) {
        if (fs <= 0) {
            why("the sample rate is not set");
            return;
        }
        signalSeconds += n / fs;
        std::vector<Cf> in(n);
        Cf d = dc;
        double pin = inPower;
        for (std::size_t i = 0; i < n; ++i) {
            Cf v = x[i];
            if (!std::isfinite(v.real()) || !std::isfinite(v.imag()) || std::fabs(v.real()) > kMaxInput ||
                std::fabs(v.imag()) > kMaxInput)
                v = Cf(0, 0);  // (a broken sample: nothing rather than a blow-up)
            // the impulse blanker: far above the recent power, a sample is
            // an impulse (a radar, a spark, a glitch): zero
            const double p = std::norm(v);
            if (pin <= 0) {
                pin = p;
            } else if (p > kBlank * pin) {
                v = Cf(0, 0);
                pin += kBlankPole * (kAgcClip - 1) * pin;
            } else {
                pin += kBlankPole * (p - pin);
            }
            d += (v - d) * static_cast<float>(kDcPole);
            in[i] = v - d;
        }
        dc = d;
        inPower = pin;
        std::size_t at = 0;
        while (at < n) {
            if (mode == Spectrum) {
                at += probe.feed(&in[at], n - at);
                if (probe.done()) spectrumDone();
                continue;
            }
            // through the chain in pieces, so a lock or a failed trial takes
            // effect where it happens
            const std::size_t piece = std::min(n - at, kPiece);
            dec.clear();
            fe.process(&in[at], piece, dec);
            at += piece;
            newSyms.clear();
            marked.clear();
            if (!dec.empty()) sync.process(&dec[0], dec.size(), newSyms, marked);
            for (std::size_t i = 0; i < marked.size(); ++i) {
                const Step st0 = {symEnd() + static_cast<long long>(marked[i].first), marked[i].second};
                if (s2.locked) stepsS2.push_back(Step{st0.at, s2.inv ? -st0.dw : st0.dw});
                else if (s.locked) stepsS.push_back(st0);
            }
            for (std::size_t i = 0; i < newSyms.size(); ++i) {
                const Cf prev = sym.empty() ? Cf(0, 0) : sym.back();
                sym.push_back(newSyms[i]);
                dif.push_back(newSyms[i] * std::conj(prev));
            }
            trialSymbols += static_cast<long>(newSyms.size());
            work();
            if (mode == Trial) {
                long budget = trialBudget + (s2.seen ? kTrialS2Extend : 0);
                if (trialSymbols > budget) trialFailed();
            }
            trim();
        }
        collect(false);
        std::lock_guard<std::mutex> g(mu);
        st.symbolRateMeasured = rate > 0 ? rate / (1 + sync.clockError()) : 0;
        st.cfoHz = mode == Spectrum ? centreHz : currentCfo();
    }

    void work() {
        const bool doS2 = want != Standard::DvbS && !(mode == Locked && st.standard == Standard::DvbS);
        const bool doS = want != Standard::DvbS2 && !(mode == Locked && st.standard == Standard::DvbS2);
        if (doS2) s2Work();
        if (mode == Spectrum) return;  // (a trial may end inside)
        if (doS && !(mode == Locked && st.standard == Standard::DvbS2)) sWork();
        if (mode == Locked) recentre();
    }

    // Keeps the mixer on the signal: when the loops hold more than 1 % of
    // the rate, the mixer takes it (the loops lose it when the symbols the
    // change reaches come to them).
    void recentre() {
        double dw = 0;
        if (s2.locked) dw = (s2.inv ? -1 : 1) * s2.omegaRun;
        else if (s.locked) dw = s.omega;
        else return;
        if (std::fabs(dw * hzPerRad()) < kRecentre * rate) return;
        if (sync.marksPending()) return;  // (the last move has not reached the symbols yet)
        // the loops let go of it at the first symbol the change reaches
        double pending = 0;
        const std::deque<Step>& steps = s2.locked ? stepsS2 : stepsS;
        for (std::size_t i = 0; i < steps.size(); ++i) pending += steps[i].dw;
        dw -= (s2.locked && s2.inv ? -1 : 1) * pending;
        if (std::fabs(dw * hzPerRad()) < kRecentre * rate) return;
        fe.setCfo(fe.cfo() + dw * hzPerRad());
        sync.mark(fe.changePoint(), dw);
    }

    void trim() {
        long long need = symEnd() - (2 * kMaxFrame + 4 * kPlHeaderSymbols);
        if (s2.locked) need = std::min(need, s2.cur.pos - kSlack - 1);
        for (std::size_t i = 0; i < s2.pending.size(); ++i)
            need = std::min(need, s2.pending[i].first.pos - kMaxFrame - kSlack - 1);
        const bool sActive = want != Standard::DvbS2 && !s2.locked;
        if (sActive) need = std::min(need, s.stage == S::Freq ? s.freqStart : s.pllPos - 1);
        const long long slack = 65536;
        if (need - symBase > slack) {
            const std::size_t drop = static_cast<std::size_t>(need - symBase);
            sym.erase(sym.begin(), sym.begin() + static_cast<std::ptrdiff_t>(drop));
            dif.erase(dif.begin(), dif.begin() + static_cast<std::ptrdiff_t>(drop));
            symBase += static_cast<long long>(drop);
        }
        long long needOut = s.locked ? s.readPos : s.testStart;
        if (s.stage == S::Settle || s.stage == S::Freq) needOut = s.pllPos;
        if (needOut - s.outBase > slack && needOut <= s.outBase + static_cast<long long>(s.out.size())) {
            const std::size_t drop = static_cast<std::size_t>(needOut - s.outBase);
            s.out.erase(s.out.begin(), s.out.begin() + static_cast<std::ptrdiff_t>(drop));
            s.outBase += static_cast<long long>(drop);
        }
    }

    // ======================================================== DVB-S2 path

    // The coherent header metric at p: every PLS code and frequencies
    // omega0 + m step (|m| <= half); the best one's fix.  false if the
    // symbols are not all there.
    bool evalHeader(long long p, bool inv, double omega0, int half, double step, HeaderFix& out) const {
        if (p < symBase || p + kPlHeaderSymbols > symEnd()) return false;
        const HeaderTables& H = headerTables();
        Cf u[kPlHeaderSymbols], w[kPlHeaderSymbols];
        float norm = 0;
        for (int k = 0; k < kPlHeaderSymbols; ++k) {
            const Cf v = z(p + k);
            u[k] = inv ? std::conj(v) : v;
            norm += std::abs(u[k]);
        }
        if (norm <= 0) return false;
        double best = -1;
        int bestCode = 0;
        double bestOmega = omega0;
        for (int m = -half; m <= half; ++m) {
            const double om = omega0 + m * step;
            const Cf rot = std::polar(1.f, static_cast<float>(-om));
            Cf r(1, 0);
            Cf sofSum(0, 0);
            for (int k = 0; k < kPlHeaderSymbols; ++k) {
                w[k] = u[k] * r;
                r *= rot;
                if (k < kSofSymbols) sofSum += w[k] * std::conj(H.sof[k]);
                else w[k] *= std::conj(H.base[k]);
            }
            const Cf* pl = w + kSofSymbols;
            for (int c = 0; c < kPlsCodes; ++c) {
                const float* sg = H.sign[c];
                float re = 0, im = 0;
                for (int k = 0; k < kPlsSymbols; ++k) {
                    re += pl[k].real() * sg[k];
                    im += pl[k].imag() * sg[k];
                }
                const double t = std::norm(sofSum + Cf(re, im));
                if (t > best) {
                    best = t;
                    bestCode = c;
                    bestOmega = om;
                }
            }
        }
        // refine the frequency: the phase of six chunks of the known header
        const Cf* ref = H.full[bestCode];
        const Cf rot = std::polar(1.f, static_cast<float>(-bestOmega));
        Cf r(1, 0);
        Cf chunk[kChunks];
        const int per = kPlHeaderSymbols / kChunks;
        for (int c = 0; c < kChunks; ++c) chunk[c] = Cf(0, 0);
        for (int k = 0; k < kPlHeaderSymbols; ++k) {
            chunk[k / per] += u[k] * r * std::conj(ref[k]);
            r *= rot;
        }
        double ph[kChunks];
        ph[0] = std::arg(chunk[0]);
        for (int c = 1; c < kChunks; ++c) ph[c] = ph[c - 1] + wrapPi(std::arg(chunk[c]) - ph[c - 1]);
        double sx = 0, sy = 0, sxx = 0, sxy = 0;
        for (int c = 0; c < kChunks; ++c) {
            sx += c;
            sy += ph[c];
            sxx += c * c;
            sxy += c * ph[c];
        }
        const double slope = (kChunks * sxy - sx * sy) / (kChunks * sxx - sx * sx);
        const double omega = bestOmega + slope / per;
        // phase (at symbol 0) and amplitude with the refined frequency
        const Cf rot2 = std::polar(1.f, static_cast<float>(-omega));
        r = Cf(1, 0);
        Cf sum(0, 0);
        for (int k = 0; k < kPlHeaderSymbols; ++k) {
            sum += u[k] * r * std::conj(ref[k]);
            r *= rot2;
        }
        out.pos = p;
        out.code = bestCode;
        out.inv = inv;
        out.omega = omega;
        out.phase = std::arg(sum);
        out.amp = std::abs(sum) / kPlHeaderSymbols;
        out.metric = std::abs(sum) / norm;
        return true;
    }

    bool findNear(long long q, bool inv, double omega, HeaderFix& out) const {
        bool any = false;
        for (int d = -kSlack; d <= kSlack; ++d) {
            HeaderFix h;
            if (!evalHeader(q + d, inv, omega, kTrackGridHalf, kTrackGridStep, h)) continue;
            if (!any || h.metric > out.metric) out = h;
            any = true;
        }
        return any && out.metric >= kTrackAccept;
    }

    void s2Work() {
        if (!s2.locked) s2Search();
        if (s2.locked) s2Track();
    }

    // The differential detector over the stream, the candidates it finds
    // checked coherently, then their frames' ends.
    void s2Search() {
        const HeaderTables& H = headerTables();
        long long p = std::max(s2.scan, std::max(symBase + 1, trialStart + kSettleSymbols));
        const long long last = symEnd() - kPlHeaderSymbols;
        for (; p <= last && !s2.locked; ++p) {
            const Cf* d = &dif[static_cast<std::size_t>(p - symBase)];
            Cf cs(0, 0);
            float ns = 0;
            for (int k = 1; k < kSofSymbols; ++k) {
                cs += d[k] * std::conj(H.drefSof[k]);
                ns += std::abs(d[k]);
            }
            if (std::abs(cs) >= kSofPreThreshold * ns) {
                Cf cp(0, 0);
                float np = 0;
                for (int i = 0; i < kPlsPairs; ++i) {
                    const Cf v = d[kSofSymbols + 2 * i + 1];
                    cp += v * std::conj(H.drefPls[i]);
                    np += std::abs(v);
                }
                const Cf c = std::abs(cs + cp) >= std::abs(cs - cp) ? cs + cp : cs - cp;
                const double m = std::abs(c) / (ns + np + kTiny);
                if (m >= kDiffThreshold && (s2.bestPos < 0 || m > s2.bestMetric)) {
                    s2.bestPos = p;
                    s2.bestMetric = m;
                    s2.bestC = Cd(c.real(), c.imag());
                }
            }
            if (s2.bestPos >= 0 && p >= s2.bestPos + kLocalWindow) {
                candidateAt(s2.bestPos, s2.bestC);
                s2.bestPos = -1;
            }
        }
        s2.scan = p;
        checkPending();
    }

    void candidateAt(long long p, Cd c) {
        // normal: E[d] = dref e^(j w); inverted (the conjugate received):
        // -dref e^(-j w), so the conjugate stream's correlation is -conj(c)
        HeaderFix best;
        bool any = false;
        for (int inv = 0; inv < 2; ++inv) {
            const double w0 = inv ? std::arg(-std::conj(c)) : std::arg(c);
            // pi/2-BPSK: the conjugate of a header shifted by half the symbol
            // rate is the header again, so a spectrum inverted is told from
            // one that is not only by the offset, which the spectrum's centre
            // has made small
            if (std::fabs(w0) > kMaxOmega) continue;
            HeaderFix h;
            if (!evalHeader(p, inv != 0, w0, kGridHalf, kGridStep, h)) continue;
            if (!any || h.metric > best.metric) best = h;
            any = true;
        }
        if (!any || best.metric < kHeaderAccept) return;
        s2.seen = true;
        if (!headerTables().usable[best.code]) {
            const Pls pl = plsFromCode(best.code);
            s2.unusable = fmt("DVB-S2 header with MODCOD %d%s: not handled (reserved or DVB-S2X)", pl.modcod,
                              pl.shortFrame ? " short" : "");
            why(s2.unusable);
            return;
        }
        if (static_cast<int>(s2.pending.size()) >= kMaxPending) s2.pending.pop_front();
        s2.pending.push_back(std::make_pair(best, false));
    }

    // A candidate is confirmed by a header one frame before it (still in
    // the buffer) or one frame after (once it has come).
    void checkPending() {
        for (std::size_t i = 0; i < s2.pending.size() && !s2.locked;) {
            const HeaderFix h = s2.pending[i].first;
            const int len = frameSymbols(plsFromCode(h.code));
            if (!s2.pending[i].second) {
                s2.pending[i].second = true;
                HeaderFix prev;
                if (findNear(h.pos - len, h.inv, h.omega, prev) && prev.code == h.code) {
                    s2Lock(prev, h);
                    return;
                }
            }
            if (symEnd() < h.pos + len + kPlHeaderSymbols + kSlack) {
                ++i;
                continue;
            }
            s2.pending.erase(s2.pending.begin() + static_cast<std::ptrdiff_t>(i));
            HeaderFix next;
            if (findNear(h.pos + len, h.inv, h.omega, next) && next.code == h.code) {  // (as before it: the same PLS, CCM)
                s2Lock(h, next);
                return;
            }
        }
    }

    void s2Lock(const HeaderFix& first, const HeaderFix& second) {
        s2.locked = true;
        s2.pending.clear();
        s2.inv = first.inv;
        s2.cur = first;
        s2.omegaRun = 0.5 * (first.omega + second.omega);
        s2.misses = 0;
        s2.ampAvg = 0.5 * (first.amp + second.amp);
        s2.carry.clear();
        s2.havePrevCrc = false;
        stepsS.clear();
        s.locked = false;  // (DVB-S stops trying)
        const Pls pl = plsFromCode(first.code);
        log(fmt("DVB-S2 header: PLS %d (MODCOD %d, %s, pilots %s)%s, offset %+.0f Hz", first.code, pl.modcod,
                pl.shortFrame ? "short" : "normal", pl.pilots ? "on" : "off", first.inv ? ", spectrum inverted" : "",
                (first.inv ? -1 : 1) * s2.omegaRun * hzPerRad()));
        lockedAs(Standard::DvbS2);
        std::lock_guard<std::mutex> g(mu);
        st.spectrumInverted = first.inv;
    }

    // Frame by frame, each once the next header is in.
    void s2Track() {
        for (;;) {
            const Pls pl = plsFromCode(s2.cur.code);
            const int len = frameSymbols(pl);
            if (symEnd() < s2.cur.pos + len + kPlHeaderSymbols + kSlack) return;
            HeaderFix next;
            // (the mixer steps that reach the header before the loop does)
            double omegaAt = s2.omegaRun;
            for (std::size_t i = 0; i < stepsS2.size(); ++i)
                if (stepsS2[i].at <= s2.cur.pos + len) omegaAt -= stepsS2[i].dw;
            if (findNear(s2.cur.pos + len, s2.inv, omegaAt, next) && headerTables().usable[next.code]) {
                s2.misses = 0;
            } else {
                if (++s2.misses > kMaxMisses) {
                    s2.locked = false;
                    lost("no DVB-S2 header where expected");
                    return;
                }
                next = s2.cur;  // the flywheel: the same frame again, phase from the loop
                next.pos = s2.cur.pos + len;
                next.metric = 0;
            }
            demodFrame(next);
            s2.cur = next;
        }
    }

    // The frame at s2.cur (its successor's header at `next`, for the
    // frequency): descrambled, the carrier followed, the data to the FEC.
    void demodFrame(HeaderFix& next) {
        const HeaderFix& h = s2.cur;
        const Pls pl = plsFromCode(h.code);
        const int len = frameSymbols(pl);
        {
            std::lock_guard<std::mutex> g(mu);
            ++st.frames;
            if (pl.modcod == kModcodDummy) ++st.dummyFrames;
        }
        s2.ampAvg = s2.ampAvg > 0 ? 0.7 * s2.ampAvg + 0.3 * h.amp : h.amp;
        const float amp = static_cast<float>(std::max(s2.ampAvg, 1e-3));
        // the phase at the payload's first symbol
        double ph = h.phase + s2.omegaRun * kPlHeaderSymbols;
        if (pl.modcod == kModcodDummy) {
            // nothing to decode: the loop's phase carried over the frame
            applySteps(stepsS2, h.pos + len, s2.omegaRun);
            if (next.metric == 0) next.phase = ph + s2.omegaRun * (len - kPlHeaderSymbols);
            return;
        }
        ModCod mc;
        modcodInfo(pl.modcod, mc);
        if (!s2.tables || s2.tables->mc.index != mc.index || s2.tables->shortFrame != pl.shortFrame) {
            std::shared_ptr<DemapTables> t(new DemapTables);
            t->mc = mc;
            t->shortFrame = pl.shortFrame;
            t->fec = s2Fec(pl.shortFrame, mc.rate);
            t->bps = bitsPerSymbol(mc.mod);
            s2Constellation(mc.mod, mc.rate, t->points);
            s2BitPositions(mc.mod, mc.rate, t->fec.nldpc, t->position);
            s2.tables = t;
            std::lock_guard<std::mutex> g(mu);
            st.modcod = mc.index;
            st.codeRate = fmt("%s %s", modulationName(mc.mod), s2RateName(mc.rate));
            st.shortFrame = pl.shortFrame;
            st.pilots = pl.pilots;
        }
        const DemapTables& t = *s2.tables;
        const std::vector<std::uint8_t>& scr = plScrambling(goldN);
        static const Cf kUnrot[4] = {Cf(1, 0), Cf(0, -1), Cf(-1, 0), Cf(0, 1)};
        double kp, ki;
        loopGains(kS2LoopBw, 1.0, kp, ki);
        const int payload = len - kPlHeaderSymbols;
        const int block = kPilotPeriodSlots * kSlotSymbols + kPilotBlockSymbols;
        const int dataSyms = t.fec.nldpc / t.bps;
        std::shared_ptr<S2Job> job(new S2Job);
        job->t = s2.tables;
        job->iterations = fecIterations;
        job->syms.reserve(static_cast<std::size_t>(dataSyms));
        const Cf pilot = pilotSymbol();
        const int npts = static_cast<int>(t.points.size());
        double sig = 0, err = 0, corr = 0, pw = 0;
        double om = s2.omegaRun;
        const float invAmp = 1.f / amp;
        // Low MER with pilots: the phase from them.  pred: the phase the
        // frequency alone predicts (with the mixer's steps); the pilots'
        // residual against it, unwrapped and joined linearly (anchored at
        // zero at the header), carried on with the frame's slope after
        // the last block.
        const bool pilotPhase = pl.pilots && s2.mer < kPilotPhaseMer && payload > block;
        std::vector<double> pred, resAt, res;
        double slope = 0;
        if (pilotPhase) {
            pred.resize(static_cast<std::size_t>(payload) + 1);
            double p = ph, w = om;
            std::size_t si = 0;
            for (int i = 0; i <= payload; ++i) {
                while (si < stepsS2.size() && stepsS2[si].at <= h.pos + kPlHeaderSymbols + i) w -= stepsS2[si++].dw;
                pred[static_cast<std::size_t>(i)] = p;
                p += w;
            }
            resAt.push_back(-1);
            res.push_back(0);
            for (int b0 = kPilotPeriodSlots * kSlotSymbols; b0 + kPilotBlockSymbols <= payload; b0 += block) {
                Cf acc(0, 0);
                for (int i = b0; i < b0 + kPilotBlockSymbols; ++i) {
                    Cf v = z(h.pos + kPlHeaderSymbols + i);
                    if (s2.inv) v = std::conj(v);
                    acc += v * kUnrot[scr[static_cast<std::size_t>(i)]] *
                           std::polar(1.f, static_cast<float>(-pred[static_cast<std::size_t>(i)])) * std::conj(pilot);
                }
                const double r = std::arg(acc);
                res.push_back(res.back() + wrapPi(r - res.back()));
                resAt.push_back(b0 + (kPilotBlockSymbols - 1) / 2.0);
            }
            slope = (res.back() - res.front()) / (resAt.back() - resAt.front());
        }
        std::size_t seg = 0;
        for (int i = 0; i < payload; ++i) {
            const long long pos = h.pos + kPlHeaderSymbols + i;
            if (!stepsS2.empty() && pos >= stepsS2.front().at) {
                om -= stepsS2.front().dw;
                stepsS2.pop_front();
            }
            if (pilotPhase) {
                while (seg + 2 < resAt.size() && i > resAt[seg + 1]) ++seg;
                double r;
                if (i > resAt.back())
                    r = res.back() + slope * (i - resAt.back());
                else
                    r = res[seg] + (res[seg + 1] - res[seg]) * (i - resAt[seg]) / (resAt[seg + 1] - resAt[seg]);
                ph = pred[static_cast<std::size_t>(i)] + r;
            }
            Cf v = z(pos);
            if (s2.inv) v = std::conj(v);
            v *= kUnrot[scr[static_cast<std::size_t>(i)]] * std::polar(invAmp, static_cast<float>(-ph));
            const bool isPilot = pl.pilots && i % block >= kPilotPeriodSlots * kSlotSymbols;
            Cf d;
            if (isPilot) {
                d = pilot;
            } else {
                if (t.mc.mod == Modulation::Qpsk) {
                    const float a = 0.70710678f;
                    d = Cf(v.real() >= 0 ? a : -a, v.imag() >= 0 ? a : -a);
                } else {
                    float bd = 1e30f;
                    for (int l = 0; l < npts; ++l) {
                        const float dd = std::norm(v - t.points[l]);
                        if (dd < bd) {
                            bd = dd;
                            d = t.points[l];
                        }
                    }
                }
                if (static_cast<int>(job->syms.size()) < dataSyms) job->syms.push_back(v);
                corr += (v * std::conj(d)).real();
                pw += std::norm(d);
            }
            if (pilotPhase) continue;
            const double e = (v * std::conj(d)).imag() / (std::abs(v) * std::abs(d) + kTiny);
            ph += om + kp * e;
            om += ki * e;
        }
        if (pilotPhase) {
            // the phase after the payload, and the frequency the pilots saw
            ph = pred[static_cast<std::size_t>(payload)] + res.back() + slope * (payload - resAt.back());
            om += slope;
        }
        // the next header's phase against the loop's: a frequency correction
        // (modulo the constellation's symmetry: a slipped loop is re-anchored
        // by the header anyway)
        if (next.metric > 0) {
            const int sym = t.mc.mod == Modulation::Psk8 ? 8 : 4;
            const double period = kTwoPi / sym;
            double dphi = wrapPi(next.phase - ph);
            dphi -= period * std::floor(dphi / period + 0.5);
            om += kFrameFreqGain * dphi / payload;
        } else {
            next.phase = ph;
        }
        s2.omegaRun = om;
        // the data's own scale (decisions), its noise, then the FEC
        const double a = pw > 0 && corr > 0 ? corr / pw : 1.0;
        const float ia = static_cast<float>(1 / a);
        std::size_t cs = 0;
        for (std::size_t k = 0; k < job->syms.size(); ++k) job->syms[k] *= ia;
        for (std::size_t k = 0; k < job->syms.size(); ++k) {
            const Cf v = job->syms[k];
            Cf d;
            float bd = 1e30f;
            for (int l = 0; l < npts; ++l) {
                const float dd = std::norm(v - t.points[l]);
                if (dd < bd) {
                    bd = dd;
                    d = t.points[l];
                }
            }
            sig += std::norm(d);
            err += bd;
        }
        cs = job->syms.size();
        job->sigma2 = static_cast<float>(cs ? err / cs : 1.0);
        s2.mer = err > 0 ? static_cast<float>(10 * std::log10(sig / err)) : 99.f;
        {
            std::lock_guard<std::mutex> g(mu);
            st.mer = s2.mer;
            const std::size_t take = std::min(job->syms.size(), static_cast<std::size_t>(kConstellationPoints));
            constel.assign(job->syms.end() - static_cast<std::ptrdiff_t>(take), job->syms.end());
        }
        if (static_cast<int>(job->syms.size()) < dataSyms) return;  // (cannot happen: lengths agree)
        submit(job);
    }

    void applySteps(std::deque<Step>& steps, long long upTo, double& omega) {
        while (!steps.empty() && steps.front().at <= upTo) {
            omega -= steps.front().dw;
            steps.pop_front();
        }
    }

    void submit(const std::shared_ptr<S2Job>& j) {
        inflight.push_back(j);
        if (pool.size() > 0) {
            pool.add(j);
            // back-pressure: never more than a few frames a worker behind
            const std::size_t most = static_cast<std::size_t>(4 * pool.size() + 4);
            while (inflight.size() > most) collectFront(true);
        } else {
            decodeJob(*j, scratch);
            j->done = true;
        }
        collect(false);
    }

    void collectFront(bool wait) {
        if (inflight.empty()) return;
        std::shared_ptr<S2Job> j = inflight.front();
        if (pool.size() > 0) {
            if (!pool.done(*j, wait)) return;
        } else if (!j->done) {
            return;
        }
        inflight.pop_front();
        finishJob(*j);
    }

    void collect(bool wait) {
        while (!inflight.empty()) {
            const std::size_t before = inflight.size();
            collectFront(wait);
            if (inflight.size() == before) return;
        }
    }

    void finishJob(S2Job& j) {
        {
            std::lock_guard<std::mutex> g(mu);
            if (j.ok) ++st.fecOk;
            else ++st.fecBad;
            s2.iterAvg = s2.iterAvg > 0 ? 0.8f * s2.iterAvg + 0.2f * std::abs(j.used) : static_cast<float>(std::abs(j.used));
            st.ldpcIterations = s2.iterAvg;
            if (!j.ok && st.fecOk == 0)
                st.why = fmt("LDPC failing: %s at MER %.1f dB", st.codeRate.c_str(), st.mer);
            else if (j.ok && st.why.compare(0, 4, "LDPC") == 0)
                st.why.clear();
        }
        bbToTs(j.bits, j.t->fec.kbch, j.ok);
    }

    void emitPacket(const std::uint8_t* u) {
        std::uint8_t pkt[kPacket];
        pkt[0] = kSync;
        std::copy(u + 1, u + kPacket, pkt + 1);
        bool bad = false;
        if (s2.havePrevCrc && u[0] != s2.prevCrc) bad = true;
        std::uint8_t c = 0;
        for (int i = 1; i < kPacket; ++i)
            for (int b = 7; b >= 0; --b) {
                const unsigned top = ((c >> 7) ^ (pkt[i] >> b)) & 1u;
                c = static_cast<std::uint8_t>(c << 1);
                if (top) c ^= 0xD5;
            }
        s2.prevCrc = c;
        s2.havePrevCrc = true;
        tsOut.insert(tsOut.end(), pkt, pkt + kPacket);
        std::lock_guard<std::mutex> g(mu);
        ++st.packets;
        if (bad) ++st.tsErrors;
    }

    void bbToTs(const std::vector<std::uint8_t>& bits, int kbch, bool ok) {
        t2::BbHeader h;
        if (!ok || static_cast<int>(bits.size()) < kbch || !t2::parseBbHeader(&bits[0], h) || h.hem) {
            s2.carry.clear();
            s2.havePrevCrc = false;
            return;
        }
        if (h.tsGs != 3) {
            why("DVB-S2 carries a generic stream (GSE / packets), not TS");
            return;
        }
        if (h.issyi) {
            why("DVB-S2 with ISSY: not handled");
            return;
        }
        if (h.upl != kPacket * 8) {
            why(fmt("DVB-S2 user packets of %d bits: not TS", h.upl));
            return;
        }
        if (!h.sisMis) {  // several streams: follow the first one seen
            if (s2.isi < 0) s2.isi = h.isi;
            if (h.isi != s2.isi) return;
        }
        static const double kRo[3] = {0.35, 0.25, 0.20};
        if (h.ext < 3 && kRo[h.ext] != s2.rollOff) {
            s2.rollOff = kRo[h.ext];
            if (std::fabs(sync.rollOff() - s2.rollOff) > 1e-6) sync.setRollOff(s2.rollOff);
            std::lock_guard<std::mutex> g(mu);
            st.rollOff = s2.rollOff;
        }
        const int unit = kPacket + (h.npd ? 1 : 0);
        const int dflBytes = std::max(0, std::min(h.dfl, kbch - 80)) / 8;
        std::vector<std::uint8_t> d(static_cast<std::size_t>(dflBytes));
        for (int i = 0; i < dflBytes; ++i) {
            int v = 0;
            for (int b = 0; b < 8; ++b) v = (v << 1) | bits[static_cast<std::size_t>(80 + i * 8 + b)];
            d[i] = static_cast<std::uint8_t>(v);
        }
        auto emitUnit = [&](const std::uint8_t* u) {
            if (h.npd) {
                std::uint8_t nul[kPacket];
                std::fill(nul, nul + kPacket, 0xFF);
                std::copy(kNullHead, kNullHead + 4, nul);
                for (int i = 0; i < u[kPacket]; ++i) {
                    tsOut.insert(tsOut.end(), nul, nul + kPacket);
                    std::lock_guard<std::mutex> g(mu);
                    ++st.packets;
                }
            }
            emitPacket(u);
        };
        if (h.syncd % 8 != 0 || h.syncd / 8 > dflBytes) {  // no packet starts here (or nonsense)
            s2.carry.insert(s2.carry.end(), d.begin(), d.end());
            if (static_cast<int>(s2.carry.size()) > unit) {
                s2.carry.clear();
                s2.havePrevCrc = false;
            }
            return;
        }
        int p = h.syncd / 8;
        if (!s2.carry.empty()) {
            if (static_cast<int>(s2.carry.size()) + p == unit) {
                s2.carry.insert(s2.carry.end(), d.begin(), d.begin() + p);
                emitUnit(&s2.carry[0]);
            } else {
                s2.havePrevCrc = false;
            }
            s2.carry.clear();
        } else if (p != 0) {
            s2.havePrevCrc = false;  // (joined mid-packet)
        }
        while (p + unit <= dflBytes) {
            emitUnit(&d[static_cast<std::size_t>(p)]);
            p += unit;
        }
        s2.carry.assign(d.begin() + p, d.end());
    }

    // ========================================================= DVB-S path

    // The PLL over the symbols up to the end.
    void runPll() {
        for (; s.pllPos < symEnd(); ++s.pllPos) {
            if (!stepsS.empty() && s.pllPos >= stepsS.front().at) {
                s.omega -= stepsS.front().dw;
                stepsS.pop_front();
            }
            const Cf v = z(s.pllPos) * std::polar(1.f, static_cast<float>(-s.phase));
            const float a = 0.70710678f;
            const Cf d(v.real() >= 0 ? a : -a, v.imag() >= 0 ? a : -a);
            const double e = (v * std::conj(d)).imag() / (std::abs(v) + kTiny);
            s.phase += s.omega + s.kp * e;
            s.omega += s.ki * e;
            if (s.phase > kPi) s.phase -= kTwoPi;
            if (s.phase < -kPi) s.phase += kTwoPi;
            s.out.push_back(v);
            // the modulation-error ratio, with the amplitude the decisions see
            const double c = (v * std::conj(d)).real();
            s.amp = s.amp > 0 ? s.amp + 0.001 * (c - s.amp) : c;
            const double ea = std::norm(v - d * static_cast<float>(s.amp));
            s.merSig += 0.001 * (s.amp * s.amp - s.merSig);
            s.merErr += 0.001 * (ea - s.merErr);
        }
    }

    Cf outAt(long long k) const { return s.out[static_cast<std::size_t>(k - s.outBase)]; }

    static Cf transform(Cf v, int t) {
        if (t & 2) v = std::conj(v);
        if (t & 1) v *= Cf(0, 1);
        return v;
    }

    static int punctureOnes(CodeRate r) {
        const std::vector<unsigned char>& p = puncturePattern(r);
        int n = 0;
        for (std::size_t i = 0; i < p.size(); ++i) n += p[i];
        return n;
    }

    // Decodes symbols [from, from + n) of the PLL output with a hypothesis.
    void decodeBlock(long long from, int n, int t, CodeRate r, int skip, std::vector<unsigned char>& bits,
                     double* ber) const {
        std::vector<float> soft(static_cast<std::size_t>(2 * n));
        for (int k = 0; k < n; ++k) {
            const Cf v = transform(outAt(from + k), t);
            soft[2 * k] = -v.real();  // (a 1 is negative)
            soft[2 * k + 1] = -v.imag();
        }
        Depuncturer dep(r);
        Viterbi vit;
        vit.reset(false);
        std::vector<float> pairs;
        dep.process(&soft[static_cast<std::size_t>(skip)], soft.size() - static_cast<std::size_t>(skip), pairs);
        bits.clear();
        vit.decode(&pairs[0], pairs.size() / 2, bits);
        vit.flush(bits);
        if (ber) *ber = vit.channelBits() ? double(vit.channelErrors()) / double(vit.channelBits()) : 1.0;
    }

    // Sync bytes every 204 bytes: the bit offset of the first and whether
    // the stream is inverted; false if not there.
    static bool findSync(const std::vector<unsigned char>& bits, int& offset, bool& inverted) {
        const int nb = static_cast<int>(bits.size());
        int bestHits = 0, bestOff = -1, bestPackets = 0;
        for (int o = 0; o < kRsPacketBits && o + 8 <= nb; ++o) {
            int hits = 0, packets = 0;
            for (int k = o; k + 8 <= nb; k += kRsPacketBits) {
                int v = 0;
                for (int b = 0; b < 8; ++b) v = v << 1 | bits[static_cast<std::size_t>(k + b)];
                hits += v == kSync || v == kSyncInverted;
                ++packets;
            }
            if (hits > bestHits) {
                bestHits = hits;
                bestOff = o;
                bestPackets = packets;
            }
        }
        if (bestOff < 0 || bestPackets < kMinSyncPackets || bestHits < kSyncShare * bestPackets) return false;
        int n47 = 0, nB8 = 0;
        for (int k = bestOff; k + 8 <= nb; k += kRsPacketBits) {
            int v = 0;
            for (int b = 0; b < 8; ++b) v = v << 1 | bits[static_cast<std::size_t>(k + b)];
            n47 += v == kSync;
            nB8 += v == kSyncInverted;
        }
        offset = bestOff;
        inverted = nB8 > n47;
        return true;
    }

    void sWork() {
        if (s2.locked) return;
        if (s.stage == S::Freq) {
            if (signalSeconds < searchIdleUntil) {  // (the search resting, kSearchShare)
                s.freqStart = symEnd();
                return;
            }
            if (symEnd() < s.freqStart + kFreqSymbols) return;
            if (s.freqStart < symBase) s.freqStart = symBase;
            // the fourth power's line: 4 x the offset (QPSK)
            dsp::detail::Fft f(kFreqSymbols);
            std::vector<Cf> b(static_cast<std::size_t>(kFreqSymbols));
            for (int k = 0; k < kFreqSymbols; ++k) {
                const Cf v = z(s.freqStart + k);
                const float a = std::abs(v);
                const Cf u = a > 0 ? v / a : Cf(0, 0);
                const Cf u2 = u * u;
                b[k] = u2 * u2;
            }
            f.forward(&b[0]);
            int pk = 0;
            for (int k = 1; k < kFreqSymbols; ++k)
                if (std::norm(b[k]) > std::norm(b[pk])) pk = k;
            const float ym = std::abs(b[(pk + kFreqSymbols - 1) % kFreqSymbols]), y0 = std::abs(b[pk]),
                        yp = std::abs(b[(pk + 1) % kFreqSymbols]);
            const double den = ym - 2 * y0 + yp;
            const double frac = den != 0 ? 0.5 * (ym - yp) / den : 0;
            double bin = pk + frac;
            if (bin >= kFreqSymbols / 2) bin -= kFreqSymbols;
            s.omega = kTwoPi * bin / kFreqSymbols / 4;
            s.phase = 0;
            s.pllPos = s.freqStart;
            s.out.clear();
            s.outBase = s.pllPos;
            s.amp = 0;
            s.stage = S::Settle;
        }
        runPll();
        if (s.stage == S::Settle && s.pllPos >= s.outBase + kPllSettle) {
            s.testStart = s.pllPos;
            s.stage = S::Test;
        }
        if (s.stage == S::Test && s.pllPos >= s.testStart + kTestSymbols) {
            const std::chrono::steady_clock::time_point began = std::chrono::steady_clock::now();
            const long long attempt = s.pllPos - s.freqStart;  // symbols of signal the attempt covered
            if (!searchHypotheses()) {
                ++s.attempts;
                s.stage = S::Freq;
                const double took = std::chrono::duration<double>(std::chrono::steady_clock::now() - began).count();
                const double idle = std::min(kMaxSearchIdleSeconds, took / kSearchShare - static_cast<double>(attempt) / rate);
                if (idle > 0) searchIdleUntil = signalSeconds + idle;  // (kept across trials: they reset DVB-S)
                s.freqStart = symEnd();
            }
        }
        if (s.stage == S::Run) runDecoder();
        {
            std::lock_guard<std::mutex> g(mu);
            if (s.merErr > 0 && (mode == Locked || s.stage == S::Run)) st.mer = static_cast<float>(10 * std::log10(s.merSig / s.merErr));
        }
    }

    bool searchHypotheses() {
        struct Hyp {
            double ber;
            int t, skip;
            CodeRate r;
            bool operator<(const Hyp& o) const { return ber < o.ber; }
        };
        static const CodeRate kRates[5] = {CodeRate::R1_2, CodeRate::R2_3, CodeRate::R3_4, CodeRate::R5_6,
                                           CodeRate::R7_8};
        std::vector<Hyp> hyps;
        std::vector<unsigned char> bits;
        for (int t = 0; t < 4; ++t)
            for (int ri = 0; ri < 5; ++ri) {
                if (s.knownRate && kRates[ri] != s.rate) continue;
                const int ones = punctureOnes(kRates[ri]);
                for (int sk = 0; sk < ones; ++sk) {
                    Hyp h;
                    h.t = t;
                    h.r = kRates[ri];
                    h.skip = sk;
                    decodeBlock(s.testStart, kScreenSymbols, t, kRates[ri], sk, bits, &h.ber);
                    hyps.push_back(h);
                }
            }
        // The channel errors favour the high rates (the more punctured, the
        // nearer any stream is to a codeword: at 4 dB a wrong 7/8 beats the
        // right 1/2), so the best few overall and the best few of each rate
        // go on to the sync test.
        std::sort(hyps.begin(), hyps.end());
        std::vector<Hyp> tests;
        int perRate[5] = {0, 0, 0, 0, 0};
        for (std::size_t i = 0; i < hyps.size(); ++i) {
            int ri = 0;
            while (kRates[ri] != hyps[i].r) ++ri;
            if (static_cast<int>(i) < kConfirm || perRate[ri] < kConfirmPerRate) tests.push_back(hyps[i]);
            ++perRate[ri];
        }
        for (std::size_t i = 0; i < tests.size(); ++i) {
            const Hyp& h = tests[i];
            decodeBlock(s.testStart, kTestSymbols, h.t, h.r, h.skip, bits, nullptr);
            int off;
            bool inv;
            if (!findSync(bits, off, inv)) continue;
            // locked: the decoder restarts at the test block's start
            s.rate = h.r;
            s.knownRate = true;
            s.transform = h.t;
            s.skip = h.skip;
            s.inverted = inv;
            s.bitsToSkip = off;
            s.readPos = s.testStart;
            s.dep.setRate(h.r);
            s.dep.reset();
            s.vit.reset(false);
            s.soft.clear();
            s.bits.clear();
            s.bitFill = 0;
            s.pkt.clear();
            s.dpkt.clear();
            s.deil.reset();
            s.deil.setBranch(0);
            s.packetsIn = 0;
            s.syncs.clear();
            s.syncBad = 0;
            s.groupPos = -1;
            s.berBits = s.berErr = 0;
            s.locked = true;
            s.stage = S::Run;
            stepsS2.clear();
            log(fmt("DVB-S: rate %s, %s%s%s, channel BER %.3f", codeRateName(h.r),
                    (h.t & 1) ? "90 degrees" : "0 degrees", (h.t & 2) ? ", I / Q swapped" : "",
                    inv ? ", inverted" : "", h.ber));
            if (mode != Locked) lockedAs(Standard::DvbS);
            std::lock_guard<std::mutex> g(mu);
            st.codeRate = codeRateName(h.r);
            st.rollOff = 0.35;
            st.spectrumInverted = (h.t & 2) != 0;
            st.modcod = -1;
            return true;
        }
        if (mode == Trial && hyps.size() && s.attempts == 0)
            searchLog(fmt("DVB-S: no sync (best channel BER %.3f)", hyps[0].ber));
        return false;
    }

    void runDecoder() {
        const long long end = s.outBase + static_cast<long long>(s.out.size());
        if (s.readPos >= end) return;
        const int n = static_cast<int>(end - s.readPos);
        s.soft.clear();
        for (int k = 0; k < n; ++k) {
            const Cf v = transform(outAt(s.readPos + k), s.transform);
            s.soft.push_back(-v.real());
            s.soft.push_back(-v.imag());
        }
        s.readPos = end;
        std::size_t from = 0;
        if (s.skip > 0) {
            from = static_cast<std::size_t>(std::min<int>(s.skip, static_cast<int>(s.soft.size())));
            s.skip -= static_cast<int>(from);
        }
        s.pairs.clear();
        if (from < s.soft.size()) s.dep.process(&s.soft[from], s.soft.size() - from, s.pairs);
        s.bits.clear();
        const unsigned long long b0 = s.vit.channelBits(), e0 = s.vit.channelErrors();
        if (!s.pairs.empty()) s.vit.decode(&s.pairs[0], s.pairs.size() / 2, s.bits);
        s.berBits += s.vit.channelBits() - b0;
        s.berErr += s.vit.channelErrors() - e0;
        if (s.berBits >= kBerWindowBits) {
            s.ber = static_cast<float>(double(s.berErr) / double(s.berBits));
            s.berBits = s.berErr = 0;
            std::lock_guard<std::mutex> g(mu);
            st.ber = s.ber;
        }
        for (std::size_t i = 0; i < s.bits.size(); ++i) {
            if (s.bitsToSkip > 0) {
                --s.bitsToSkip;
                continue;
            }
            s.byte = static_cast<std::uint8_t>(s.byte << 1 | s.bits[i]);
            if (++s.bitFill == 8) {
                s.bitFill = 0;
                takeByte(s.inverted ? static_cast<std::uint8_t>(~s.byte) : s.byte);
                if (!s.locked) return;
            }
        }
        {
            std::lock_guard<std::mutex> g(mu);
            std::size_t take = std::min(static_cast<std::size_t>(kConstellationPoints), s.out.size());
            constel.assign(s.out.end() - static_cast<std::ptrdiff_t>(take), s.out.end());
            const float sc = s.amp > 0 ? static_cast<float>(1 / s.amp) : 1.f;
            for (std::size_t i = 0; i < constel.size(); ++i) constel[i] *= sc;
        }
    }

    // One byte of the (interleaved) RS stream.
    void takeByte(std::uint8_t b) {
        if (s.pkt.empty()) {
            const bool ok = b == kSync || b == kSyncInverted;
            s.syncs.push_back(ok);
            s.syncBad += !ok;
            if (static_cast<int>(s.syncs.size()) > kSyncWindow) {
                s.syncBad -= !s.syncs.front();
                s.syncs.pop_front();
            }
            if (s.syncBad > kSyncLost) {
                s.locked = false;
                s.stage = S::Test;
                s.testStart = s.pllPos;
                if (mode == Locked) lost("DVB-S sync bytes gone");
                return;
            }
        }
        s.pkt.push_back(b);
        if (static_cast<int>(s.pkt.size()) == kRsPacket) s.pkt.clear();
        s.dpkt.push_back(s.deil.push(b));
        if (static_cast<int>(s.dpkt.size()) < kRsPacket) return;
        if (++s.packetsIn > kIlWarmup) rsPacket(&s.dpkt[0]);
        s.dpkt.clear();
    }

    void rsPacket(std::uint8_t* p) {
        const int fixed = s.rs.decode(p, kRsPacket);
        const bool ok = fixed >= 0;
        {
            std::lock_guard<std::mutex> g(mu);
            if (ok) ++st.fecOk;
            else ++st.fecBad;
        }
        if (p[0] == kSyncInverted || s.groupPos == kGroup) {
            s.groupPos = 0;
            s.prbs.reset();
        } else if (s.groupPos >= 0) {
            s.prbs.next();  // (the sync byte's turn)
        }
        if (s.groupPos < 0) return;  // before the first group: cannot descramble
        ++s.groupPos;
        std::uint8_t out[kPacket];
        out[0] = kSync;
        for (int i = 1; i < kPacket; ++i) out[i] = p[i] ^ s.prbs.next();
        if (!ok) out[1] |= 0x80;  // transport_error_indicator
        tsOut.insert(tsOut.end(), out, out + kPacket);
        std::lock_guard<std::mutex> g(mu);
        ++st.packets;
        if (!ok) ++st.tsErrors;
    }
};

// ========================================================================

DatvRx::DatvRx() : d_(new Impl) { d_->resetAll(); }
DatvRx::~DatvRx() { d_->collect(true); }

void DatvRx::reset() { d_->resetAll(); }

void DatvRx::setSampleRate(double hz) {
    if (hz == d_->fs) return;
    d_->fs = hz > 0 ? hz : 0;
    d_->resetAll();
}

void DatvRx::setSymbolRate(double r) {
    const double v = r > 0 ? r : 0;
    if (v == d_->forcedRate) return;
    d_->forcedRate = v;
    d_->resetAll();
}

void DatvRx::setMaxSymbolRate(double r) {
    const double v = r > 0 ? r : 0;
    if (v == d_->maxRate) return;
    d_->maxRate = v;
    d_->resetAll();
}

void DatvRx::setStandard(Standard s) {
    if (s == d_->want) return;
    d_->want = s;
    d_->resetAll();
}

void DatvRx::setGoldCode(int n) { d_->goldN = n >= 0 && n <= kMaxGoldN ? n : 0; }

void DatvRx::setWorkers(int n) {
    const int w = std::max(1, std::min(n, 64));
    if (w == d_->workers) return;
    d_->collect(true);
    d_->workers = w;
    d_->applyWorkers();
}

void DatvRx::setFecIterations(int n) { d_->fecIterations = std::max(1, std::min(n, 200)); }

void DatvRx::restart() {
    Impl& d = *d_;
    if (d.mode == Impl::Spectrum) {
        d.startProbe();
        return;
    }
    const bool wasS2 = d.s2.locked, wasS = d.s.locked;
    const double cfoNow = d.currentCfo();
    d.fe.setCfo(cfoNow);
    d.centreHz = cfoNow;
    d.fe.reset();
    d.sync.reset();
    d.symBase = d.symEnd();
    d.sym.clear();
    d.dif.clear();
    d.stepsS2.clear();
    d.stepsS.clear();
    const bool inv = d.s2.inv;
    d.resetS2();
    d.s2.inv = inv;
    if (wasS) {  // the PLL keeps its frequency; the rate is known
        d.s.stage = Impl::S::Settle;
        d.s.locked = false;
        d.s.pllPos = d.symEnd();
        d.s.out.clear();
        d.s.outBase = d.s.pllPos;
    } else {
        d.resetS();
    }
    const bool wasLocked = d.mode == Impl::Locked;
    if (d.mode == Impl::Locked || wasS2) {
        d.mode = Impl::Trial;
        d.relock = true;
        d.trialSymbols = 0;
        d.trialBudget = kRelockSymbols;
    }
    d.trialStart = d.symEnd();
    if (wasLocked) d.log("samples skipped: looking for the next frame");
    else d.searchLog("samples skipped while searching");
}

void DatvRx::process(const Cf* x, std::size_t n) { d_->process(x, n); }

void DatvRx::takeTs(std::vector<std::uint8_t>& out) {
    out.insert(out.end(), d_->tsOut.begin(), d_->tsOut.end());
    d_->tsOut.clear();
}

void DatvRx::flush() { d_->collect(true); }

void DatvRx::takeLog(std::vector<std::string>& lines) {
    std::lock_guard<std::mutex> g(d_->mu);
    lines.insert(lines.end(), d_->logs.begin(), d_->logs.end());
    d_->logs.clear();
}

DatvStatus DatvRx::status() const {
    std::lock_guard<std::mutex> g(d_->mu);
    return d_->st;
}

void DatvRx::constellation(std::vector<Cf>& pts) const {
    std::lock_guard<std::mutex> g(d_->mu);
    pts = d_->constel;
}

double DatvRx::preferredSampleRate(double symbolRate) { return kTargetSps * symbolRate; }

}  // namespace datv
}  // namespace dtv
