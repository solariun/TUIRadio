// ============================================================================
//  tuiradio-gnss - a GPS L1 C/A positioning receiver in C++11 (part of
//  TUIRadio, https://github.com/solariun/TUIRadio).
//  SPDX-License-Identifier: GPL-3.0-or-later
// ----------------------------------------------------------------------------
//  File:   src/gnss/Tracking.cpp
//  Layer:  Library libtuiradio-gnss
//
//  What this file does
//  -------------------
//  The tracking channel: correlators, DLL, FLL/PLL, lock detectors, C/N0,
//  bit sync and the navigation bits (Tracking.h).
//
//  How it fits in
//  --------------
//  Called by the receiver for every block of samples, per channel.
//
//  Contributing
//  ------------
//  Loop constants are Kaplan's (3rd-order PLL: a3 = 1.1, b3 = 2.4, Bn =
//  0.7845 w0; 2nd-order FLL: a2 = 1.414, Bn = 0.53 w0).  Tests:
//  tests/test_gnss.cpp.
// ============================================================================
#include "gnss/Tracking.h"

#include "gnss/CaCode.h"

#include <algorithm>
#include <cmath>

namespace gnss {

namespace {

const double kTwoPi = 2 * 3.14159265358979323846;
const double kHalfPi = 3.14159265358979323846 / 2;
const int kTableBits = 10;
const int kTableSize = 1 << kTableBits;
const int kPhaseShift = 32 - kTableBits;
const double kPhaseScale = 4294967296.0;  // 2^32
const double kEpoch = kCodeSeconds;
// Kaplan's loop constants
const double kPll3W0 = 0.7845, kPll3A = 1.1, kPll3B = 2.4;
const double kFll2W0 = 0.53, kFll2A = 1.414;
const double kDllGain = 4.0;  // first order: gain = 4 Bn
// Lock and C/N0 windows
const int kCoherentMs = 10;
const int kLockWindows = 20;   // 200 ms
const int kFineSumMs = 5;
const double kLockSmooth = 0.3;
const double kLockThreshold = 0.5;
const double kLockLoss = 0.2;
const int kMomentMs = 200;
const double kCn0Smooth = 0.3;
const double kCn0Unknown = 0;
const double kCn0Floor = 10;
const int kGraceMs = 1000;     // after pull-in, before loss is judged
const int kBitSyncDelayMs = 200;
// Bit sync
const int kBitSyncMinCount = 20;
const int kBitSyncRatio = 3;
const int kBitSyncWindowMs = 6000;
const float kScopeSmooth = 0.05f;
// Weak tracking (R6q.18)
const int kWeakFineMs = 5;       // before bit sync: 5 ms sums
const int kWeakHalfBitMs = 10;   // after: 10 ms half-bit sums
const int kWeakMoments = 100;    // half-bit sums per C/N0 estimate (1 s)
const double kFll1Gain = 4.0;    // first-order loop: gain = 4 Bn
const int kWeakGraceMs = 5000;   // the C/N0 estimate settles on 5 ms sums

struct Table {
    std::complex<float> v[kTableSize];
    Table() {
        for (int i = 0; i < kTableSize; ++i) {
            double ph = -kTwoPi * i / kTableSize;
            v[i] = std::complex<float>(static_cast<float>(std::cos(ph)), static_cast<float>(std::sin(ph)));
        }
    }
};
const Table& table() {
    static const Table t;
    return t;
}

long long phaseStep(double hz, double rate) {
    return static_cast<long long>(std::floor(hz / rate * kPhaseScale + 0.5));
}

}  // namespace

const char* channelStateName(ChannelState s) {
    switch (s) {
    case ChannelState::Idle: return "IDLE";
    case ChannelState::PullIn: return "PULL";
    case ChannelState::Track: return "TRACK";
    case ChannelState::BitSync: return "BIT";
    case ChannelState::Frame: return "FRAME";
    }
    return "?";
}

TrackingConfig::TrackingConfig()
    : pllHz(15), fllHz(10), fllFineHz(2), fllAssistHz(0), dllHz(2), spacing(0.5), pullInMs(0), fineMs(300), lossCn0(25),
      lossMs(1000), weakFllHz(1), weakDllHz(0.5), weakLossCn0(16), weakLossMs(3000), weakBitSyncMs(6000),
      weakBitSyncRatio(1.1) {}

Channel::Channel(double sampleRate, const TrackingConfig& cfg) : rate_(sampleRate), cfg_(cfg), continuity_(0) {
    (void)table();
    stop();
}

void Channel::stop() {
    state_ = ChannelState::Idle;
    prn_ = 0;
    lost_ = false;
    codePhase_ = codeHz_ = carrierHz_ = 0;
    carrPhase_ = 0;
    next_ = 0;
    e_ = p_ = l_ = std::complex<float>();
    velInt_ = accInt_ = 0;
    prevP_ = std::complex<float>();
    havePrev_ = false;
    sum5_ = prev5_ = std::complex<float>();
    count5_ = 0;
    havePrev5_ = false;
    epochs_ = 0;
    coh_ = std::complex<float>();
    cohCount_ = 0;
    lockAcc_ = 0;
    lockCount_ = 0;
    lock_ = 0;
    m2_ = m4_ = 0;
    momentCount_ = 0;
    cn0_ = kCn0Unknown;
    lowMs_ = 0;
    for (int i = 0; i < kMsPerBit; ++i) hist_[i] = 0;
    histTotal_ = histMs_ = 0;
    bitOffset_ = -1;
    bitSum_ = std::complex<float>();
    bitMs_ = -1;
    bitStart_ = 0;
    lnav_.reset();
    weak_ = false;
    wE_ = wP_ = wL_ = wPrev_ = std::complex<float>();
    wCount_ = 0;
    wHavePrev_ = false;
    for (int i = 0; i < kMsPerBit; ++i) {
        ring_[i] = std::complex<float>();
        energy_[i] = 0;
    }
    ringSum_ = std::complex<float>();
    energyMs_ = 0;
    prevBit_ = std::complex<float>();
    havePrevBit_ = false;
    absBit_ = false;
    subframes_.clear();
    hasTime_ = false;
    refMs_ = 0;
    refTow_ = 0;
    prompts_.clear();
    dllHistory_.clear();
    eMag_ = pMag_ = lMag_ = 0;
    gaps_ = 0;
    ++continuity_;
}

void Channel::start(int prn, double codePhase, double doppler, long long n0, bool weak) {
    stop();
    weak_ = weak;
    std::vector<std::int8_t> c = caCode(prn);
    if (c.empty()) return;
    code_.assign(kCodeLength + 2, 0);
    for (int i = 0; i < kCodeLength; ++i) code_[i + 1] = c[i];
    code_[0] = c[kCodeLength - 1];
    code_[kCodeLength + 1] = c[0];
    prn_ = prn;
    codePhase_ = std::fmod(codePhase, static_cast<double>(kCodeLength));
    if (codePhase_ < 0) codePhase_ += kCodeLength;
    carrierHz_ = doppler;
    codeHz_ = kChipRate * (1 + doppler / kL1Hz);
    velInt_ = kTwoPi * doppler;
    next_ = n0;
    state_ = ChannelState::PullIn;
}

bool Channel::phaseLocked() const {
    return !weak_ && state_ != ChannelState::Idle && state_ != ChannelState::PullIn && lock_ >= kLockThreshold;
}

bool Channel::usable() const {
    if (phaseLocked()) return true;
    return weak_ && bitOffset_ >= 0 && cn0_ != kCn0Unknown && cn0_ >= cfg_.weakLossCn0;
}

double Channel::runSeconds() const { return epochs_ * kEpoch; }

void Channel::bridge(long long samples) {
    double chips = codePhase_ + samples * codeHz_ / rate_;
    long long whole = static_cast<long long>(std::floor(chips / kCodeLength));
    epochs_ += whole;
    codePhase_ = chips - whole * static_cast<double>(kCodeLength);
    carrPhase_ += phaseStep(carrierHz_, rate_) * samples;
    ++continuity_;
    e_ = p_ = l_ = std::complex<float>();
    bitMs_ = -1;
    lnav_.reset();
    havePrev_ = false;
    // weak loops: no sum may span the gap (an FLL kick), bit sync starts over
    wE_ = wP_ = wL_ = ringSum_ = std::complex<float>();
    wCount_ = 0;
    wHavePrev_ = false;
    havePrevBit_ = false;
    for (int i = 0; i < kMsPerBit; ++i) {
        ring_[i] = std::complex<float>();
        energy_[i] = 0;
    }
    energyMs_ = 0;
    ++gaps_;
}

void Channel::process(const std::complex<float>* x, std::size_t n, long long first) {
    if (state_ == ChannelState::Idle || n == 0) return;
    std::size_t i0 = 0;
    if (first > next_) bridge(first - next_);
    else if (first < next_) {
        long long skip = next_ - first;
        if (skip >= static_cast<long long>(n)) return;
        i0 = static_cast<std::size_t>(skip);
    }
    const std::complex<float>* tab = table().v;
    const std::int8_t* code = &code_[0];
    double d = cfg_.spacing;
    double cp = codePhase_;
    double cstep = codeHz_ / rate_;
    long long ph = carrPhase_, pstep = phaseStep(carrierHz_, rate_);
    std::complex<float> e = e_, p = p_, l = l_;
    for (std::size_t i = i0; i < n; ++i) {
        std::complex<float> s = x[i] * tab[static_cast<std::uint32_t>(ph) >> kPhaseShift];
        ph += pstep;
        int ie = static_cast<int>(cp + 1.0 + d), ip = static_cast<int>(cp + 1.0), il = static_cast<int>(cp + 1.0 - d);
        e += s * static_cast<float>(code[ie]);
        p += s * static_cast<float>(code[ip]);
        l += s * static_cast<float>(code[il]);
        cp += cstep;
        if (cp >= kCodeLength) {
            cp -= kCodeLength;
            e_ = e;
            p_ = p;
            l_ = l;
            codePhase_ = cp;
            carrPhase_ = ph;
            endEpoch();
            if (state_ == ChannelState::Idle) return;
            e = p = l = std::complex<float>();
            cstep = codeHz_ / rate_;
            pstep = phaseStep(carrierHz_, rate_);
        }
    }
    e_ = e;
    p_ = p;
    l_ = l;
    codePhase_ = cp;
    carrPhase_ = ph;
    next_ = first + static_cast<long long>(n);
}

void Channel::endEpoch() {
    std::complex<float> e = e_, p = p_, l = l_;
    navigation(p);
    loops(e, p, l);
    prevP_ = p;
    havePrev_ = true;
    // scope
    prompts_.push_back(p);
    if (prompts_.size() > static_cast<std::size_t>(kPromptHistory)) prompts_.pop_front();
    eMag_ += kScopeSmooth * (std::abs(e) - eMag_);
    pMag_ += kScopeSmooth * (std::abs(p) - pMag_);
    lMag_ += kScopeSmooth * (std::abs(l) - lMag_);
    // C/N0 by moments (weak: on the 5 / 10 ms sums, weakMoments)
    double pw = weak_ ? 0.0 : std::norm(p);
    m2_ += pw;
    m4_ += pw * pw;
    if (!weak_ && ++momentCount_ >= kMomentMs) {
        double M2 = m2_ / momentCount_, M4 = m4_ / momentCount_;
        double pd = std::sqrt(std::max(0.0, 2 * M2 * M2 - M4));
        double pn = M2 - pd;
        double est = (pd > 0 && pn > 0) ? 10 * std::log10(pd / (pn * kEpoch)) : kCn0Floor;
        if (est < kCn0Floor) est = kCn0Floor;
        cn0_ = cn0_ == kCn0Unknown ? est : cn0_ + kCn0Smooth * (est - cn0_);
        m2_ = m4_ = 0;
        momentCount_ = 0;
    }
    // lock: cos 2 dphi over 10 ms coherent sums (aligned to the bits once known)
    bool windowStart = bitOffset_ >= 0 ? ((epochs_ - bitOffset_) % kCoherentMs == 0) : false;
    if (windowStart && cohCount_ > 0 && cohCount_ != kCoherentMs) {
        coh_ = std::complex<float>();
        cohCount_ = 0;
    }
    coh_ += p;
    if (++cohCount_ >= kCoherentMs) {
        double nbp = std::norm(coh_);
        if (nbp > 0) lockAcc_ += (coh_.real() * coh_.real() - coh_.imag() * coh_.imag()) / nbp;
        ++lockCount_;
        coh_ = std::complex<float>();
        cohCount_ = 0;
        if (lockCount_ >= kLockWindows) {
            double v = lockAcc_ / lockCount_;
            lock_ = lock_ == 0 ? v : lock_ + kLockSmooth * (v - lock_);
            lockAcc_ = 0;
            lockCount_ = 0;
        }
    }
    ++epochs_;
    // states
    if (state_ == ChannelState::PullIn && epochs_ >= cfg_.pullInMs + cfg_.fineMs) state_ = ChannelState::Track;
    if (state_ == ChannelState::BitSync && lnav_.synced()) state_ = ChannelState::Frame;
    // loss
    if (epochs_ > cfg_.pullInMs + cfg_.fineMs + (weak_ ? kWeakGraceMs : kGraceMs)) {
        bool low = weak_ ? (cn0_ != kCn0Unknown && cn0_ < cfg_.weakLossCn0)
                         : ((cn0_ != kCn0Unknown && cn0_ < cfg_.lossCn0) || lock_ < kLockLoss);
        lowMs_ = low ? lowMs_ + 1 : 0;
        if (lowMs_ >= (weak_ ? cfg_.weakLossMs : cfg_.lossMs)) {
            lost_ = true;
            state_ = ChannelState::Idle;
        }
    }
}

void Channel::loops(std::complex<float> e, std::complex<float> p, std::complex<float> l) {
    // Carrier, in three stages (spec R6q.4):
    //   1. FLL on 1 ms products: pulls in +-250 Hz, noisy at low C/N0;
    //   2. FLL on 5 ms sums: +-50 Hz, five times quieter, so the PLL starts
    //      within a few Hz even at 32 dB-Hz;
    //   3. 3rd-order PLL (FLL assist optional, off by default).
    // atan(cross/dot) ignores a data bit's sign flip between the two values.
    bool coarse = epochs_ < cfg_.pullInMs;
    if (weak_ && !coarse) {
        weakLoops(e, p, l);
        return;
    }
    bool fine = !coarse && epochs_ < cfg_.pullInMs + cfg_.fineMs;
    if (fine) {
        // The coarse loop's rate state is mostly its own noise (a ground
        // receiver's Doppler rate is under 1 Hz/s): the fine stage starts it at 0.
        if (epochs_ == cfg_.pullInMs) accInt_ = 0;
        sum5_ += p;
        if (++count5_ == kFineSumMs) {
            if (havePrev5_) {
                double dot = prev5_.real() * sum5_.real() + prev5_.imag() * sum5_.imag();
                double cross = prev5_.real() * sum5_.imag() - sum5_.real() * prev5_.imag();
                const double t = kFineSumMs * kEpoch;
                double fe = dot != 0 ? std::atan(cross / dot) / t : 0;
                double w0f = cfg_.fllFineHz / kFll2W0;
                accInt_ += t * w0f * w0f * fe;
                velInt_ += t * (accInt_ + kFll2A * w0f * fe);
                carrierHz_ = velInt_ / kTwoPi;
            }
            prev5_ = sum5_;
            havePrev5_ = true;
            sum5_ = std::complex<float>();
            count5_ = 0;
        }
    } else {
        double pe = p.real() != 0 ? std::atan(p.imag() / p.real()) : (p.imag() >= 0 ? kHalfPi : -kHalfPi);
        double fe = 0;
        if (havePrev_) {
            double dot = prevP_.real() * p.real() + prevP_.imag() * p.imag();
            double cross = prevP_.real() * p.imag() - p.real() * prevP_.imag();
            fe = dot != 0 ? std::atan(cross / dot) / kEpoch : 0;
        }
        double w0p = coarse ? 0 : cfg_.pllHz / kPll3W0;
        double w0f = (coarse ? cfg_.fllHz : cfg_.fllAssistHz) / kFll2W0;
        if (coarse) pe = 0;
        accInt_ += kEpoch * (w0p * w0p * w0p * pe + w0f * w0f * fe);
        velInt_ += kEpoch * (accInt_ + kPll3A * w0p * w0p * pe + kFll2A * w0f * fe);
        carrierHz_ = (velInt_ + kPll3B * w0p * pe) / kTwoPi;
    }
    // code
    double em = std::abs(e), lm = std::abs(l);
    double eps = (em + lm) > 0 ? (em - lm) / (em + lm) * (1 - cfg_.spacing) : 0;
    codeHz_ = kChipRate * (1 + carrierHz_ / kL1Hz) + kDllGain * cfg_.dllHz * eps;
    dllHistory_.push_back(static_cast<float>(eps));
    if (dllHistory_.size() > static_cast<std::size_t>(kDllHistory)) dllHistory_.pop_front();
}

void Channel::navigation(std::complex<float> p) {
    if (state_ == ChannelState::PullIn || state_ == ChannelState::Idle) return;
    long long e = epochs_;  // this epoch's index
    if (bitOffset_ < 0 && weak_) {
        weakBitSync(p, e);
        return;
    }
    if (bitOffset_ < 0) {
        if (!phaseLocked() || e < cfg_.pullInMs + cfg_.fineMs + kBitSyncDelayMs || !havePrev_) return;
        if ((p.real() < 0) != (prevP_.real() < 0)) {
            ++hist_[e % kMsPerBit];
            ++histTotal_;
        }
        if (++histMs_ >= kBitSyncWindowMs) {
            for (int i = 0; i < kMsPerBit; ++i) hist_[i] = 0;
            histTotal_ = histMs_ = 0;
            return;
        }
        int best = 0, second = 0, at = 0;
        for (int i = 0; i < kMsPerBit; ++i) {
            if (hist_[i] > best) {
                second = best;
                best = hist_[i];
                at = i;
            } else if (hist_[i] > second) second = hist_[i];
        }
        if (best >= kBitSyncMinCount && best >= kBitSyncRatio * std::max(1, second)) {
            bitOffset_ = at;
            state_ = ChannelState::BitSync;
            bitMs_ = -1;
        }
        return;
    }
    if ((e - bitOffset_) % kMsPerBit == 0) {
        bitSum_ = p;
        bitStart_ = e;
        bitMs_ = 1;
    } else if (bitMs_ > 0) {
        bitSum_ += p;
        ++bitMs_;
    }
    if (bitMs_ == kMsPerBit && weak_) {
        // Frequency lock only: a bit is told by whether it flipped (the
        // dot of two bit sums); LNAV parity does not mind the polarity.
        if (havePrevBit_) {
            const float dot = prevBit_.real() * bitSum_.real() + prevBit_.imag() * bitSum_.imag();
            if (dot < 0) absBit_ = !absBit_;
            lnav_.push(absBit_, bitStart_);
            LnavSubframe sf;
            while (lnav_.take(sf)) subframes_.push_back(sf);
        }
        prevBit_ = bitSum_;
        havePrevBit_ = true;
        bitMs_ = -1;
        return;
    }
    if (bitMs_ == kMsPerBit) {
        lnav_.push(bitSum_.real() < 0, bitStart_);
        bitMs_ = -1;
        LnavSubframe sf;
        while (lnav_.take(sf)) subframes_.push_back(sf);
    }
}

void Channel::dllStep(std::complex<float> e, std::complex<float> l, double bandwidthHz) {
    const double em = std::abs(e), lm = std::abs(l);
    const double eps = (em + lm) > 0 ? (em - lm) / (em + lm) * (1 - cfg_.spacing) : 0;
    codeHz_ = kChipRate * (1 + carrierHz_ / kL1Hz) + kDllGain * bandwidthHz * eps;
    dllHistory_.push_back(static_cast<float>(eps));
    if (dllHistory_.size() > static_cast<std::size_t>(kDllHistory)) dllHistory_.pop_front();
}

void Channel::weakMoments(std::complex<float> h, int ms) {
    // C/N0 by moments on the weak loops' sums (R6q.18): T = ms.
    const double pw = std::norm(h);
    m2_ += pw;
    m4_ += pw * pw;
    if (++momentCount_ < kWeakMoments * kWeakHalfBitMs / ms) return;
    const double M2 = m2_ / momentCount_, M4 = m4_ / momentCount_;
    const double pd = std::sqrt(std::max(0.0, 2 * M2 * M2 - M4));
    const double pn = M2 - pd;
    double est = (pd > 0 && pn > 0) ? 10 * std::log10(pd / (pn * ms * kEpoch)) : kCn0Floor;
    if (est < kCn0Floor) est = kCn0Floor;
    cn0_ = cn0_ == kCn0Unknown ? est : cn0_ + kCn0Smooth * (est - cn0_);
    m2_ = m4_ = 0;
    momentCount_ = 0;
}

void Channel::weakLoops(std::complex<float> e, std::complex<float> p, std::complex<float> l) {
    // Frequency lock only (R6q.18).  Before bit sync: 5 ms sums; after:
    // 10 ms sums aligned to the bits' halves (no bit edge inside one).
    if (epochs_ == cfg_.pullInMs) accInt_ = 0;
    int span = kWeakFineMs;
    if (bitOffset_ >= 0) {
        span = kWeakHalfBitMs;
        const long long phase = ((epochs_ - bitOffset_) % kWeakHalfBitMs + kWeakHalfBitMs) % kWeakHalfBitMs;
        if (phase == 0 && wCount_ != 0) {  // (the first aligned start after bit sync)
            wE_ = wP_ = wL_ = std::complex<float>();
            wCount_ = 0;
            wHavePrev_ = false;  // (the last sum was 5 ms long)
        }
    }
    wE_ += e;
    wP_ += p;
    wL_ += l;
    if (++wCount_ < span) return;
    const double t = span * kEpoch;
    if (wHavePrev_) {
        // First order (no rate integrator to wander on a noisy discriminator;
        // a ground receiver's Doppler rate, under 1 Hz/s, leaves < 0.1 Hz).
        const double dot = wPrev_.real() * wP_.real() + wPrev_.imag() * wP_.imag();
        const double cross = wPrev_.real() * wP_.imag() - wP_.real() * wPrev_.imag();
        const double fe = dot != 0 ? std::atan(cross / dot) / t : 0;  // rad/s
        velInt_ += t * kFll1Gain * cfg_.weakFllHz * fe;
        carrierHz_ = velInt_ / kTwoPi;
    }
    dllStep(wE_, wL_, cfg_.weakDllHz);
    weakMoments(wP_, span);
    wPrev_ = wP_;
    wHavePrev_ = true;
    wE_ = wP_ = wL_ = std::complex<float>();
    wCount_ = 0;
}

void Channel::weakBitSync(std::complex<float> p, long long e) {
    // Energy bit sync (R6q.18): the 20 ms window that holds no bit edge adds
    // up coherently, so of the 20 possible starts the right one has the
    // most |sum|^2 on average; no phase lock is needed.
    if (state_ == ChannelState::PullIn || e < cfg_.pullInMs + cfg_.fineMs + kBitSyncDelayMs) return;
    const int slot = static_cast<int>(e % kMsPerBit);
    ringSum_ += p - ring_[slot];
    ring_[slot] = p;
    // The window ending now started at e - 19, i.e. at offset (e + 1) % 20.
    energy_[(slot + 1) % kMsPerBit] += std::norm(ringSum_);
    if (++energyMs_ < cfg_.weakBitSyncMs) return;
    std::vector<double> sorted(energy_, energy_ + kMsPerBit);
    std::sort(sorted.begin(), sorted.end());
    const double median = 0.5 * (sorted[kMsPerBit / 2 - 1] + sorted[kMsPerBit / 2]);
    int at = 0;
    for (int i = 1; i < kMsPerBit; ++i)
        if (energy_[i] > energy_[at]) at = i;
    if (median > 0 && energy_[at] >= cfg_.weakBitSyncRatio * median) {
        bitOffset_ = at;
        state_ = ChannelState::BitSync;
        bitMs_ = -1;
        m2_ = m4_ = 0;  // (the moments move to 10 ms sums)
        momentCount_ = 0;
    }
    for (int i = 0; i < kMsPerBit; ++i) energy_[i] = 0;
    energyMs_ = 0;
}

bool Channel::takeSubframe(LnavSubframe& sf) {
    if (subframes_.empty()) return false;
    sf = subframes_.front();
    subframes_.pop_front();
    return true;
}

void Channel::setTimeReference(long long msStart, double tow) {
    hasTime_ = true;
    refMs_ = msStart;
    refTow_ = tow;
}

double Channel::carrierCycles() const { return static_cast<double>(carrPhase_) / kPhaseScale; }

double Channel::transmitTime() const {
    return wrapWeek(refTow_ + (epochs_ - refMs_) * kEpoch + codePhase_ / kChipRate);
}

}  // namespace gnss
