// ============================================================================
//  TUIRadio - a terminal software-defined radio receiver, in C++11.
//  SPDX-License-Identifier: GPL-3.0-or-later
// ----------------------------------------------------------------------------
//  File:   src/dtv/IsdbtRx.cpp
//  Layer:  Library libtuiradio-dtv
//
//  The one-seg receiver (see IsdbtRx.h).
// ============================================================================
#include "IsdbtRx.h"
#include "dsp/Fft.h"

#include <algorithm>
#include <cmath>

namespace dtv {
namespace isdbt {

namespace {
const std::size_t kAcqLen = 1u << 18;  // 0.26 s
const double kPi = 3.14159265358979323846;
}  // namespace

// ---------------------------------------------------------------------------
// From soft bits to packets: the puncturing phase and the byte alignment
// from the sync bytes, the byte de-interleaver, the dispersal phase by RS.
class TsRecovery {
public:
    TsRecovery() : rs_(16, 0), deint_(12, 17, true) { configure(CodeRate::R2_3, 64); }

    void configure(CodeRate r, int ppf) {
        rate_ = r;
        ppf_ = ppf;
        table_ = dispersalTable(ppf);
        dep_.setRate(r);
        syncBranch_ = 11;
        attempts_ = 0;
        restart(false);
        lastBits_ = lastErrs_ = 0;
    }

    void push(const float* soft, std::size_t n) {
        if (skip_) {
            const std::size_t d = std::min<std::size_t>(skip_, n);
            soft += d;
            n -= d;
            skip_ -= static_cast<int>(d);
        }
        pairs_.clear();
        dep_.process(soft, n, pairs_);
        vit_.decode(pairs_.empty() ? 0 : &pairs_[0], pairs_.size() / 2, bits_);
        const unsigned long long cb = vit_.channelBits(), ce = vit_.channelErrors();
        if (cb - lastBits_ > 200000) {
            ber_ = double(ce - lastErrs_) / double(cb - lastBits_);
            lastBits_ = cb;
            lastErrs_ = ce;
        }
        if (!locked_) search();
        if (locked_) {
            std::size_t i = 0;
            for (; i + 8 <= bits_.size() && locked_; i += 8) {
                unsigned b = 0;
                for (int k = 0; k < 8; ++k) b = b << 1 | bits_[i + static_cast<std::size_t>(k)];
                byte(static_cast<unsigned char>(b));
            }
            if (locked_) bits_.erase(bits_.begin(), bits_.begin() + static_cast<std::ptrdiff_t>(i));
        }
    }

    bool locked() const { return locked_ && phase_ >= 0; }
    double ber() const { return ber_; }
    unsigned long long ok = 0, bad = 0, corrected = 0;
    std::function<void(const unsigned char*)> handler;

private:
    void restart(bool keepPhase) {
        locked_ = false;
        bits_.clear();
        dep_.reset();
        vit_.reset(false);
        if (!keepPhase) skip_ = 0;
        phase_ = -1;
        misses_ = 0;
    }

    // Finds the bit where 0x47 repeats every 204 bytes; else moves the
    // puncturing phase on by one bit.
    void search() {
        const std::size_t span = 204 * 8, need = span * 5 + 8;
        if (bits_.size() < need) return;
        for (std::size_t o = 0; o < span; ++o) {
            int hits = 0;
            for (int j = 0; j < 5; ++j) {
                unsigned b = 0;
                const std::size_t at = o + span * static_cast<std::size_t>(j);
                for (int k = 0; k < 8; ++k) b = b << 1 | bits_[at + static_cast<std::size_t>(k)];
                hits += b == 0x47;
            }
            if (hits >= 4) {
                bits_.erase(bits_.begin(), bits_.begin() + static_cast<std::ptrdiff_t>(o));
                locked_ = true;
                bytePos_ = 0;
                sinceLock_ = 0;
                phase_ = -1;
                searchFails_ = 0;
                fails_ = 0;
                misses_ = 0;
                deint_.reset();
                deint_.setBranch(syncBranch_);
                return;
            }
        }
        ++attempts_;
        restart(true);
        // The next puncturing phase: the stream restarts at a symbol's
        // boundary, so skip one more bit than last time (cycling).
        int sent = 0;
        const std::vector<unsigned char>& pat = puncturePattern(rate_);
        for (std::size_t i = 0; i < pat.size(); ++i) sent += pat[i];
        skip_ = attempts_ % sent;
    }

    void byte(unsigned char b) {
        const int at = static_cast<int>(bytePos_ % 204);
        if (at == 0) {
            if (b == 0x47) misses_ = 0;
            else if (++misses_ > 8) {
                restart(true);
                return;
            }
        }
        pkt_[at] = deint_.push(b);
        ++bytePos_;
        if (at == 203) packet();
    }

    bool tryPhase(int r, unsigned char* cw) {
        std::copy(pkt_, pkt_ + 204, cw);
        const unsigned char* d = &table_[static_cast<std::size_t>(r) * 203];
        for (int i = 1; i < 204; ++i) cw[i] ^= d[i - 1];
        cw[0] = 0x47;
        const int n = rs_.decode(cw, 204);
        if (n >= 0) corrected += static_cast<unsigned long long>(n);
        return n >= 0;
    }

    void packet() {
        if (++sinceLock_ <= 12) return;  // the de-interleaver is still filling
        unsigned char cw[204];
        if (phase_ < 0) {
            for (int r = 0; r < ppf_; ++r) {
                if (tryPhase(r, cw)) {
                    phase_ = (r + 1) % ppf_;
                    deliver(cw, true);
                    return;
                }
            }
            if (++searchFails_ > 2 * ppf_ + 24) {  // the other sync-byte branch convention
                syncBranch_ = syncBranch_ == 11 ? 0 : 11;
                restart(true);
            }
            return;
        }
        const bool good = tryPhase(phase_, cw);
        phase_ = (phase_ + 1) % ppf_;
        deliver(cw, good);
        if (good) fails_ = 0;
        else if (++fails_ > 40) phase_ = -1;
    }

    void deliver(unsigned char* cw, bool good) {
        if (good) ++ok;
        else {
            ++bad;
            cw[1] |= 0x80;  // transport_error_indicator
        }
        if (handler) handler(cw);
    }

    CodeRate rate_;
    int ppf_;
    std::vector<unsigned char> table_;
    Depuncturer dep_;
    Viterbi vit_;
    ReedSolomon rs_;
    ConvInterleaver deint_;
    std::vector<float> pairs_;
    std::vector<unsigned char> bits_;
    bool locked_ = false;
    int skip_ = 0, attempts_ = 0, syncBranch_ = 11;
    long long bytePos_ = 0;
    int sinceLock_ = 0, phase_ = -1, searchFails_ = 0, fails_ = 0, misses_ = 0;
    unsigned char pkt_[204];
    unsigned long long lastBits_ = 0, lastErrs_ = 0;
    double ber_ = 0;
};

// ---------------------------------------------------------------------------
IsdbtRx::IsdbtRx() : ts_(new TsRecovery) { reset(); }
IsdbtRx::~IsdbtRx() {}

void IsdbtRx::setPacketHandler(const std::function<void(const unsigned char*)>& h) {
    handler_ = h;
    ts_->handler = h;
}

void IsdbtRx::reset() {
    stage_ = Acquire;
    acq_.clear();
    buf_.clear();
    pos_ = 0;
    mode_ = guard_ = 0;
    N_ = Ns_ = Nd_ = ng_ = T_ = backoff_ = 0;
    ncoFreq_ = ncoPhase_ = 0;
    q_ = 0;
    tmccOk_ = false;
    dataReady_ = false;
    frameSym_ = -1;
    badFrames_ = 0;
    tmccBits_.clear();
    constellation_.clear();
    st_ = RxStatus();
    const std::function<void(const unsigned char*)> h = handler_;
    ts_.reset(new TsRecovery);
    ts_->handler = h;
}

RxStatus IsdbtRx::status() const {
    RxStatus s = st_;
    s.stage = stage_ == Acquire ? RxStatus::Searching
              : stage_ == IntFreq ? RxStatus::FrequencySearch
              : stage_ == SpPhase ? RxStatus::PilotSearch
                                  : RxStatus::Tracking;
    s.mode = mode_;
    s.guard = guard_;
    if (N_) s.frequencyHz = -ncoFreq_ * kOneSegRate / (2 * kPi) + q_ * kOneSegRate / N_;
    s.tmccLocked = tmccOk_;
    s.tmcc = tmcc_;
    s.merDb = merErr_ > 0 && dataReady_ ? 10.0 * std::log10(merSig_ / merErr_) : 0.0;
    s.tsLocked = ts_->locked();
    s.berBeforeViterbi = ts_->ber();
    s.packetsOk = ts_->ok;
    s.packetsBad = ts_->bad;
    s.rsBytesCorrected = ts_->corrected;
    return s;
}

void IsdbtRx::process(const cf* x, std::size_t n) {
    if (stage_ == Acquire) {
        acq_.insert(acq_.end(), x, x + n);
        if (acq_.size() >= kAcqLen) acquire();
        return;
    }
    for (std::size_t i = 0; i < n; ++i) {
        buf_.push_back(x[i] * cf(static_cast<float>(std::cos(ncoPhase_)), static_cast<float>(std::sin(ncoPhase_))));
        ncoPhase_ += ncoFreq_;
        if (ncoPhase_ > kPi) ncoPhase_ -= 2 * kPi;
        else if (ncoPhase_ < -kPi) ncoPhase_ += 2 * kPi;
    }
    runSymbols();
}

// The guard interval repeats the symbol's end: x[n] x*[n+N] summed over the
// guard peaks at each symbol's start, for the right N and guard only.
void IsdbtRx::acquire() {
    const std::size_t L = acq_.size();
    double best = 0;
    int bm = 0, bg = 0;
    std::size_t bt = 0;
    std::complex<double> bc;
    std::vector<cf> c;
    std::vector<float> e;
    static const int guards[] = {4, 8, 16, 32};
    for (int m = 1; m <= 3; ++m) {
        const std::size_t N = static_cast<std::size_t>(oneSegFft(m));
        c.resize(L - N);
        e.resize(L - N);
        for (std::size_t i = 0; i + N < L; ++i) {
            c[i] = acq_[i] * std::conj(acq_[i + N]);
            e[i] = 0.5f * (std::norm(acq_[i]) + std::norm(acq_[i + N]));
        }
        for (int gi = 0; gi < 4; ++gi) {
            const std::size_t Ng = N / static_cast<std::size_t>(guards[gi]), T = N + Ng;
            std::vector<std::complex<double> > fc(T);
            std::vector<double> fe(T, 0.0);
            std::complex<double> S;
            double E = 0;
            for (std::size_t i = 0; i < Ng; ++i) {
                S += std::complex<double>(c[i]);
                E += e[i];
            }
            std::size_t slot = 0;
            for (std::size_t i = 0; i + Ng < c.size(); ++i) {
                fc[slot] += S;
                fe[slot] += E;
                S += std::complex<double>(c[i + Ng]) - std::complex<double>(c[i]);
                E += e[i + Ng] - e[i];
                if (++slot == T) slot = 0;
            }
            for (std::size_t t = 0; t < T; ++t) {
                if (fe[t] <= 0) continue;
                const double r = std::abs(fc[t]) / fe[t];
                if (r > best) {
                    best = r;
                    bm = m;
                    bg = guards[gi];
                    bt = t;
                    bc = fc[t];
                }
            }
        }
    }
    if (best < 0.2) {  // nothing yet: keep the newer half
        acq_.erase(acq_.begin(), acq_.begin() + static_cast<std::ptrdiff_t>(L / 2));
        return;
    }
    startMode(bm, bg);
    ncoFreq_ = std::arg(bc) / N_;
    ncoPhase_ = 0;
    std::vector<cf> keep;
    keep.swap(acq_);
    stage_ = IntFreq;
    pos_ = bt;
    process(&keep[0], keep.size());
}

void IsdbtRx::startMode(int mode, int guard) {
    mode_ = mode;
    guard_ = guard;
    N_ = oneSegFft(mode);
    Ns_ = segmentCarriers(mode);
    Nd_ = dataCarriers(mode);
    ng_ = N_ / guard;
    T_ = N_ + ng_;
    backoff_ = std::max(1, std::min(ng_ / 8, 8));
    fft_.reset(new dsp::detail::Fft(N_));
    Y_.assign(static_cast<std::size_t>(N_), cf(0, 0));
    prevY_.clear();
    Yk_.assign(static_cast<std::size_t>(Ns_), cf(0, 0));
    const int Q = N_ / 2 - Ns_ / 2;
    intMetric_.assign(static_cast<std::size_t>(2 * Q + 1), 0.0);
    intCount_ = 0;
    q_ = 0;
    for (int i = 0; i < 4; ++i) spAcc_[i] = 0;
    spCount_ = 0;
    symCount_ = 0;
    symIdx_ = 0;
    Hsp_.assign(static_cast<std::size_t>(Ns_), cf(0, 0));
    H_.assign(static_cast<std::size_t>(Ns_), cf(0, 0));
    Htag_.assign(static_cast<std::size_t>(Ns_), -1);
    rate_ = 0;
    rateValid_ = false;
    delay_ = backoff_;
    meanH2_ = 1;
    trackSymbols_ = 0;
    lastShift_ = 0;
    tmccPrev_.assign(segment0(mode).tmcc.size(), cf(0, 0));
    tmccBits_.clear();
    frameSym_ = -1;
    badFrames_ = 0;
    tmccOk_ = false;
    dataReady_ = false;
    merSig_ = merErr_ = 0;
}

void IsdbtRx::runSymbols() {
    while (stage_ != Acquire && buf_.size() >= pos_ + static_cast<std::size_t>(T_) + 16) {
        symbol();
        if (stage_ == Acquire) return;
        pos_ += static_cast<std::size_t>(T_);
    }
    if (pos_ > 65536) {
        const std::size_t drop = pos_ - 64;
        buf_.erase(buf_.begin(), buf_.begin() + static_cast<std::ptrdiff_t>(drop));
        pos_ -= drop;
    }
}

void IsdbtRx::symbol() {
    const std::size_t start = pos_ + static_cast<std::size_t>(ng_ - backoff_);
    std::copy(buf_.begin() + static_cast<std::ptrdiff_t>(start), buf_.begin() + static_cast<std::ptrdiff_t>(start + static_cast<std::size_t>(N_)), Y_.begin());
    fft_->forward(&Y_[0]);
    ++st_.symbols;
    const SegmentLayout& s = segment0(mode_);

    if (stage_ == IntFreq) {
        // DBPSK carriers: Y_n Y*_(n-1) is real there; elsewhere it is not.
        if (!prevY_.empty()) {
            double power = 0;
            for (int i = 0; i < N_; ++i) power += std::norm(Y_[static_cast<std::size_t>(i)]);
            power = power / N_ + 1e-20;
            const int Q = N_ / 2 - Ns_ / 2;
            for (int qi = 0; qi <= 2 * Q; ++qi) {
                // An offset of q carriers also turns every carrier by
                // 2 pi q Ng / N from one symbol to the next: taken off.
                const double turn = -2 * kPi * (qi - Q) * ng_ / N_;
                const cf rot(static_cast<float>(std::cos(turn)), static_cast<float>(std::sin(turn)));
                double m = 0;
                for (int pass = 0; pass < 2; ++pass) {
                    const std::vector<int>& list = pass ? s.ac : s.tmcc;
                    for (std::size_t j = 0; j < list.size(); ++j) {
                        const int b = ((list[j] - Ns_ / 2 + qi - Q) % N_ + N_) % N_;
                        const cf z = Y_[static_cast<std::size_t>(b)] * std::conj(prevY_[static_cast<std::size_t>(b)]) * rot;
                        m += std::fabs(z.real()) - std::fabs(z.imag());
                    }
                }
                intMetric_[static_cast<std::size_t>(qi)] += m / power;
            }
            ++intCount_;
        }
        prevY_ = Y_;
        if (intCount_ >= 8) {
            std::size_t bi = 0;
            for (std::size_t i = 1; i < intMetric_.size(); ++i)
                if (intMetric_[i] > intMetric_[bi]) bi = i;
            double second = 0;
            for (std::size_t i = 0; i < intMetric_.size(); ++i)
                if (i != bi) second = std::max(second, intMetric_[i]);
            if (intMetric_[bi] > 0 && intMetric_[bi] > 2.0 * second) {
                // Into the oscillator: the samples not yet used are mixed
                // down by q carriers more, and so is everything after.
                const int q = static_cast<int>(bi) - (N_ / 2 - Ns_ / 2);
                const double w = -2 * kPi * q / N_;
                const std::size_t from = pos_ + static_cast<std::size_t>(T_);  // the next symbol
                for (std::size_t i = from; i < buf_.size(); ++i) {
                    const double ph = w * static_cast<double>(i - from);
                    buf_[i] *= cf(static_cast<float>(std::cos(ph)), static_cast<float>(std::sin(ph)));
                }
                ncoPhase_ = std::fmod(ncoPhase_ + w * static_cast<double>(buf_.size() - from), 2 * kPi);
                ncoFreq_ += w;
                q_ = 0;
                stage_ = SpPhase;
                spCount_ = 0;
            } else if (intCount_ >= 40) {
                reset();
            }
        }
        return;
    }

    for (int k = 0; k < Ns_; ++k) Yk_[static_cast<std::size_t>(k)] = Y_[static_cast<std::size_t>(bin(k))];

    if (stage_ == SpPhase) {
        // Neighbouring scattered pilots (12 apart) agree in phase once
        // their PRBS signs are taken off; data carriers do not.
        for (int p = 0; p < 4; ++p) {
            const std::vector<int>& sp = s.sp[static_cast<std::size_t>(p)];
            std::complex<double> num;
            double den = 1e-20;
            for (std::size_t i = 0; i + 1 < sp.size(); ++i) {
                const cf a = Yk_[static_cast<std::size_t>(sp[i])] * (s.w[static_cast<std::size_t>(sp[i])] ? -1.0f : 1.0f);
                const cf b = Yk_[static_cast<std::size_t>(sp[i + 1])] * (s.w[static_cast<std::size_t>(sp[i + 1])] ? -1.0f : 1.0f);
                num += std::complex<double>(a * std::conj(b));
                den += std::abs(a) * std::abs(b);
            }
            spAcc_[((p - spCount_) % 4 + 4) % 4] += std::abs(num) / den;
        }
        for (std::size_t j = 0; j < s.tmcc.size(); ++j) tmccPrev_[j] = Yk_[static_cast<std::size_t>(s.tmcc[j])];
        if (++spCount_ >= 8) {
            int best = 0;
            for (int i = 1; i < 4; ++i)
                if (spAcc_[i] > spAcc_[best]) best = i;
            symIdx_ = (best + spCount_) % 4;  // the next symbol's position (mod 4)
            stage_ = Track;
            trackSymbols_ = 0;
        }
        return;
    }
    track();
}

void IsdbtRx::track() {
    const SegmentLayout& s = segment0(mode_);
    const int phase = static_cast<int>(symIdx_ % 4);

    // Scattered pilots: the channel at these carriers, and their phase
    // drift since this position was last a pilot (4 symbols ago).
    const std::vector<int>& sp = s.sp[static_cast<std::size_t>(phase)];
    std::complex<double> drift;
    for (std::size_t i = 0; i < sp.size(); ++i) {
        const std::size_t k = static_cast<std::size_t>(sp[i]);
        const cf h = Yk_[k] / pilotValue(s.w[k]);
        if (Htag_[k] == symCount_ - 4) drift += std::complex<double>(h * std::conj(Hsp_[k]));
        Hsp_[k] = h;
        Htag_[k] = symCount_;
    }
    if (std::abs(drift) > 0) {
        const double meas = std::arg(drift) / 4.0;
        if (!rateValid_) {
            rate_ = meas;
            rateValid_ = true;
        } else {
            rate_ += 0.1 * (meas - rate_);
        }
        ncoFreq_ -= 0.02 * meas / T_;  // pull the residual frequency in slowly
    }

    bool complete = true;
    for (int k = 0; k < Ns_ && complete; k += 3) complete = Htag_[static_cast<std::size_t>(k)] >= 0;

    if (complete) {
        // The pilots' channel now, the common slope (delay) taken off
        // before interpolating across and put back after.
        std::complex<double> slope;
        double h2 = 0;
        int count = 0;
        cf prev;
        for (int k = 0; k < Ns_; k += 3) {
            const std::size_t i = static_cast<std::size_t>(k);
            const double ph = rate_ * static_cast<double>(symCount_ - Htag_[i]);
            const cf h = Hsp_[i] * cf(static_cast<float>(std::cos(ph)), static_cast<float>(std::sin(ph)));
            H_[i] = h;
            if (k) slope += std::complex<double>(h * std::conj(prev));
            prev = h;
            h2 += std::norm(h);
            ++count;
        }
        meanH2_ = h2 / count + 1e-20;
        const double d = -std::arg(slope) * N_ / (2 * kPi * 3);
        delay_ = trackSymbols_ < 4 ? d : delay_ + 0.1 * (d - delay_);
        const double w = 2 * kPi * d / N_;  // per carrier
        const int last = (Ns_ - 1) / 3 * 3;
        for (int k = 0; k < Ns_; ++k) {
            if (k % 3 == 0) continue;
            int k0 = k / 3 * 3, k1 = k0 + 3;
            if (k1 > last) {
                k1 = last;
                k0 = last - 3;
            }
            const float t = static_cast<float>(k - k0) / 3.0f;
            const cf a = H_[static_cast<std::size_t>(k0)] * std::polar(1.0f, static_cast<float>(w * k0));
            const cf b = H_[static_cast<std::size_t>(k1)] * std::polar(1.0f, static_cast<float>(w * k1));
            H_[static_cast<std::size_t>(k)] = (a + (b - a) * t) * std::polar(1.0f, static_cast<float>(-w * k));
        }

        // Equalised data carriers, in carrier order.
        const std::vector<int>& data = s.data[static_cast<std::size_t>(phase)];
        slots_.resize(data.size() * 2);
        constellation_.resize(data.size());
        for (std::size_t j = 0; j < data.size(); ++j) {
            const std::size_t k = static_cast<std::size_t>(data[j]);
            const cf h = H_[k];
            const float n2 = std::norm(h);
            const cf z = n2 > 0 ? Yk_[k] * std::conj(h) / n2 : cf(0, 0);
            slots_[2 * j] = z;
            slots_[2 * j + 1] = cf(static_cast<float>(n2 / meanH2_), 0.0f);
            constellation_[j] = z;
            if (dataReady_) {
                const cf ref = slice(layer_.mod, z);
                merSig_ = merSig_ * 0.99995 + std::norm(ref);
                merErr_ = merErr_ * 0.99995 + std::norm(z - ref);
            }
        }
    }

    // TMCC: one differential bit per symbol, summed over its carriers.
    double v = 0;
    for (std::size_t j = 0; j < s.tmcc.size(); ++j) {
        const cf y = Yk_[static_cast<std::size_t>(s.tmcc[j])];
        v += (y * std::conj(tmccPrev_[j])).real();
        tmccPrev_[j] = y;
    }
    tmccBit(v < 0 ? 1 : 0);

    // Data on to the de-interleavers and the FEC.
    if (complete && dataReady_ && stage_ == Track) {
        const short* perm = randomPerm(mode_);
        const int b = bitsPerSymbol(layer_.mod);
        soft_.resize(static_cast<std::size_t>(Nd_ * b));
        float sb[6];
        for (int c = 0; c < Nd_; ++c) {
            const std::size_t slot = static_cast<std::size_t>(perm[c]);
            std::deque<std::pair<cf, float> >& d = timeDeint_[static_cast<std::size_t>(c)];
            d.push_back(std::make_pair(slots_[2 * slot], slots_[2 * slot + 1].real()));
            const std::pair<cf, float> o = d.front();
            d.pop_front();
            demapSoft(layer_.mod, o.first, o.second, sb);
            for (int i = 0; i < b; ++i) {
                std::deque<float>& lane = bitLanes_[static_cast<std::size_t>(i)];
                lane.push_back(sb[i]);
                soft_[static_cast<std::size_t>(c * b + i)] = lane.front();
                lane.pop_front();
            }
        }
        ts_->push(&soft_[0], soft_.size());
    }

    // The window follows the channel's delay (sample-clock drift).
    if (complete && trackSymbols_ - lastShift_ >= 8) {
        const double err = delay_ - backoff_;
        if (std::fabs(err) >= 1.0) {
            int sh = static_cast<int>(std::floor(err + 0.5));
            if (sh < 0 && static_cast<std::size_t>(-sh) > pos_) sh = 0;
            if (sh) {
                pos_ = static_cast<std::size_t>(static_cast<long long>(pos_) + sh);
                for (int k = 0; k < Ns_; ++k) {
                    const double ph = 2 * kPi * (k - Ns_ / 2 + q_) * sh / N_;
                    Hsp_[static_cast<std::size_t>(k)] *= cf(static_cast<float>(std::cos(ph)), static_cast<float>(std::sin(ph)));
                }
                for (std::size_t j = 0; j < s.tmcc.size(); ++j) {
                    const double ph = 2 * kPi * (s.tmcc[j] - Ns_ / 2 + q_) * sh / N_;
                    tmccPrev_[j] *= cf(static_cast<float>(std::cos(ph)), static_cast<float>(std::sin(ph)));
                }
                delay_ -= sh;
                lastShift_ = trackSymbols_;
                ++st_.timingShifts;
            }
        }
    }

    ++symCount_;
    symIdx_ = (symIdx_ + 1) % 204;
    ++trackSymbols_;
    if (!tmccOk_ && trackSymbols_ > 1500) reset();  // no TMCC in 1500 symbols: start again
}

void IsdbtRx::tmccBit(int bit) {
    tmccBits_.push_back(static_cast<unsigned char>(bit));
    if (tmccBits_.size() > 204) tmccBits_.pop_front();
    if (tmccBits_.size() < 204) return;
    if (frameSym_ >= 0 && ++frameSym_ < 204) return;

    unsigned char b[204];
    std::copy(tmccBits_.begin(), tmccBits_.end(), b);
    unsigned sync = 0;
    for (int i = 1; i <= 16; ++i) sync = sync << 1 | b[i];
    const int e0 = __builtin_popcount(sync ^ kTmccSync), e1 = __builtin_popcount(sync ^ (~kTmccSync & 0xffffu));
    const bool syncOk = std::min(e0, e1) <= 1;
    if (!syncOk) {
        if (frameSym_ >= 0 && ++badFrames_ > 4) frameSym_ = -1;  // lost the frame
        else if (frameSym_ >= 0) frameSym_ = 0;
        return;
    }
    // The sync word is allowed one error; the parity is checked on the rest.
    for (int i = 1; i <= 16; ++i) b[i] = static_cast<unsigned char>(((e0 <= 1 ? kTmccSync : ~kTmccSync) >> (16 - i)) & 1u);
    Tmcc t;
    const bool parityOk = tmccDecode(b, t);
    if (frameSym_ < 0) {
        // A new frame position: believed if the parity agrees, or if it
        // agrees with the pilots' phase (a frame ends on a symbol 3 mod 4);
        // a chance match of the sync word must not move the pilot phase.
        const bool fits = symIdx_ % 4 == 3;
        if (!parityOk && !fits) return;
        if (!fits) {
            std::fill(Htag_.begin(), Htag_.end(), -1);
            rateValid_ = false;
        }
    }
    symIdx_ = 203;  // this symbol ends a frame: the next is symbol 0
    frameSym_ = 0;
    if (parityOk) {
        badFrames_ = 0;
        const Layer& a = t.layer[0];
        const bool changed = !tmccOk_ || a.mod != layer_.mod || a.rate != layer_.rate || a.interleave != layer_.interleave ||
                             a.used != layer_.used;
        tmcc_ = t;
        tmccOk_ = true;
        if (changed) configureData();
    } else if (++badFrames_ > 4 && !tmccOk_) {
        frameSym_ = -1;  // never confirmed: look again
    }
}

void IsdbtRx::configureData() {
    layer_ = tmcc_.layer[0];
    dataReady_ = false;
    if (!layer_.used || layer_.mod == Modulation::Dqpsk || layer_.mod == Modulation::None) return;  // DQPSK: not used in practice
    const int I = interleaveLength(mode_, layer_.interleave);
    timeDeint_.assign(static_cast<std::size_t>(Nd_), std::deque<std::pair<cf, float> >());
    for (int c = 0; c < Nd_; ++c)
        timeDeint_[static_cast<std::size_t>(c)].assign(static_cast<std::size_t>(I * (95 - (5 * c) % 96)), std::make_pair(cf(0, 0), 0.0f));
    const int b = bitsPerSymbol(layer_.mod);
    bitLanes_.assign(static_cast<std::size_t>(b), std::deque<float>());
    for (int i = 0; i < b; ++i) bitLanes_[static_cast<std::size_t>(i)].assign(static_cast<std::size_t>(120 - 120 * i / (b - 1)), 0.0f);
    ts_->configure(layer_.rate, packetsPerFrame(mode_, layer_.mod, layer_.rate));
    merSig_ = merErr_ = 0;
    dataReady_ = true;
}

}  // namespace isdbt
}  // namespace dtv
