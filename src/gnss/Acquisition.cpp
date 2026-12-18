// ============================================================================
//  tuiradio-gnss - a GPS L1 C/A positioning receiver in C++11 (part of
//  TUIRadio, https://github.com/solariun/TUIRadio).
//  SPDX-License-Identifier: GPL-3.0-or-later
// ----------------------------------------------------------------------------
//  File:   src/gnss/Acquisition.cpp
//  Layer:  Library libtuiradio-gnss
//
//  What this file does
//  -------------------
//  The FFT parallel code-phase search over Doppler bins (Acquisition.h).
//
//  How it fits in
//  --------------
//  Runs on the receiver's acquisition worker (D65), never on the decoder
//  thread when the receiver is threaded.
//
//  Contributing
//  ------------
//  Cost per satellite: 2 x K forward FFTs, then one inverse FFT per K and
//  Doppler bin (41 bins for +-10 kHz).  Keep the inner loop free of
//  allocations.  Tests: tests/test_gnss.cpp.
// ============================================================================
#include "gnss/Acquisition.h"

#include <algorithm>
#include <cmath>

#include "dsp/Fft.h"
#include "gnss/CaCode.h"
#include "gnss/Gnss.h"

namespace gnss {

namespace {
const double kBinHz = 1000.0;      // one FFT bin of a 1 ms block
const double kHalfBinHz = 500.0;   // the Doppler step
const int kHalfBins = 2;           // sub-bin mixes: 0 and 500 Hz
const double kTwoPi = 2 * 3.14159265358979323846;
const int kThresholdSteps = 60;
const double kThresholdMax = 50.0;
const int kGammaTerms = 100000;
const double kGammaEps = 1e-15;
const double kGammaTiny = 1e-300;
// C/N0 from the peak: the coherent 1 ms SNR is (metric - 1) roughly.
const double kCn0FloorDb = 10.0;
const int kRefineMinBlocks = 4;
const double kRefineSpanHz = 240.0;
const double kRefineStepHz = 4.0;
const int kBitSets = 2;            // the even and the odd coherent blocks (R6q.17)
const double kSubBinSign = 1.0;    // the sub-bin's Doppler is row + delta (checked on the simulator: tests/test_gnss.cpp)
const double kCodeDriftSign = -1.0;  // the lag of a code running fast falls (checked on the simulator: tests/test_gnss.cpp)
}  // namespace

const double Acquisition::kDefaultPfa = 1e-4;

double Acquisition::refineDoppler(int prn, const std::complex<float>* x, int blocks, int lag, double coarse) const {
    // The code wiped off at the found delay and the coarse Doppler mixed off
    // with the phase kept across blocks: one complex value per 1 ms block.
    // Squared, the data bits' signs vanish (BPSK) and the residual frequency
    // shows as a pure tone at twice its value, searched coherently over all
    // blocks: no bit edge can bias it.  Unambiguous within +-250 Hz, which
    // the 500 Hz grid's parabolic estimate is.
    std::vector<std::int8_t> code = caCode(prn);
    if (code.empty() || blocks < kRefineMinBlocks) return coarse;
    std::vector<std::complex<double> > z(blocks);
    double step = -kTwoPi * coarse / rate_;
    for (int k = 0; k < blocks; ++k) {
        std::complex<double> acc;
        for (int i = 0; i < n_; ++i) {
            int n = k * n_ + i;
            int chip = static_cast<int>(std::floor(((i - lag + n_) % n_) * static_cast<double>(kCodeLength) / n_));
            double ph = step * n;
            acc += std::complex<double>(x[n].real(), x[n].imag()) * std::complex<double>(std::cos(ph), std::sin(ph)) *
                   static_cast<double>(code[chip]);
        }
        z[k] = acc * acc;
    }
    int steps = static_cast<int>(kRefineSpanHz / kRefineStepHz);
    std::vector<double> power(2 * steps + 1);
    int at = steps;
    for (int j = -steps; j <= steps; ++j) {
        double f2 = 2 * j * kRefineStepHz;
        std::complex<double> s;
        for (int k = 0; k < blocks; ++k) {
            double ph = -kTwoPi * f2 * k * kCodeSeconds;
            s += z[k] * std::complex<double>(std::cos(ph), std::sin(ph));
        }
        power[j + steps] = std::norm(s);
        if (power[j + steps] > power[at]) at = j + steps;
    }
    double frac = 0;
    if (at > 0 && at < 2 * steps) {
        double a = power[at - 1], b = power[at], c = power[at + 1];
        double den = a - 2 * b + c;
        if (den < 0) frac = 0.5 * (a - c) / den;
    }
    return coarse + ((at - steps) + frac) * kRefineStepHz;
}

AcqResult::AcqResult()
    : prn(0), found(false), codePhase(0), doppler(0), metric(0), threshold(0), cn0(0), gridColumns(0), gridRows(0),
      gridDopplerLow(0), gridDopplerStep(0) {}

Acquisition::Acquisition(double sampleRate) : rate_(sampleRate), n_(static_cast<int>(sampleRate / kBinHz + 0.5)) {}

const std::vector<std::complex<float> >& Acquisition::codeFft(int prn) const {
    std::map<int, std::vector<std::complex<float> > >::iterator it = codes_.find(prn);
    if (it != codes_.end()) return it->second;
    std::vector<std::int8_t> code = caCode(prn);
    std::vector<std::complex<float> > c(n_);
    for (int i = 0; i < n_; ++i) {
        int chip = static_cast<int>(std::floor(i * static_cast<double>(kCodeLength) / n_));
        c[i] = std::complex<float>(code.empty() ? 0.0f : static_cast<float>(code[chip % kCodeLength]), 0.0f);
    }
    dsp::detail::Fft fft(n_);
    fft.forward(&c[0]);
    for (int i = 0; i < n_; ++i) c[i] = std::conj(c[i]);
    return codes_[prn] = c;
}

namespace {

// log Q(K, x): the regularised upper incomplete gamma function, in log
// space so a long search (K in the thousands, x = K t) does not underflow.
// Series below x < K + 1, Lentz's continued fraction above.
double logUpperGamma(int k, double x) {
    const double a = k;
    const double lg = std::lgamma(a);
    if (x <= 0) return 0;
    if (x < a + 1) {
        double term = 1.0 / a, sum = term;
        for (int n = 1; n < kGammaTerms; ++n) {
            term *= x / (a + n);
            sum += term;
            if (term < sum * kGammaEps) break;
        }
        double lower = std::exp(-x + a * std::log(x) - lg) * sum;
        return std::log(std::max(kGammaTiny, 1.0 - lower));
    }
    double b = x + 1 - a, c = 1 / kGammaTiny, d = 1 / b, h = d;
    for (int n = 1; n < kGammaTerms; ++n) {
        double an = -n * (n - a);
        b += 2;
        d = an * d + b;
        if (std::fabs(d) < kGammaTiny) d = kGammaTiny;
        c = b + an / c;
        if (std::fabs(c) < kGammaTiny) c = kGammaTiny;
        d = 1 / d;
        double del = d * c;
        h *= del;
        if (std::fabs(del - 1) < kGammaEps) break;
    }
    return -x + a * std::log(x) - lg + std::log(h);
}

}  // namespace

double Acquisition::threshold(int blocks, double cells, double pfa) {
    // Find t with cells * Q(K, K t) = pfa (noise-only cells are Gamma(K)
    // over their mean), by bisection in log space.
    double target = std::log(pfa / std::max(1.0, cells));
    double lo = 1.0, hi = kThresholdMax;
    for (int step = 0; step < kThresholdSteps; ++step) {
        double t = 0.5 * (lo + hi);
        if (logUpperGamma(blocks, blocks * t) > target) lo = t;
        else hi = t;
    }
    return hi;
}

AcqResult Acquisition::search(int prn, const std::complex<float>* x, int blocks, double dopplerCenter, double halfWidth,
                              bool keepGrid, double pfa) const {
    AcqResult r;
    r.prn = prn;
    if (blocks < 1 || n_ < 2 || (n_ & (n_ - 1))) return r;
    const std::vector<std::complex<float> >& c = codeFft(prn);
    dsp::detail::Fft fft(n_);

    // The Doppler bins, every 500 Hz.
    // Bins on the 500 Hz grid (so every bin is a mix of 0 or 500 Hz plus a
    // rotation by whole kHz), covering center +- halfWidth.
    double low = std::floor((dopplerCenter - halfWidth) / kHalfBinHz) * kHalfBinHz;
    int bins = static_cast<int>(std::ceil((dopplerCenter + halfWidth - low) / kHalfBinHz)) + 1;

    // Forward FFTs of each block, mixed by every whole kHz below `low`'s
    // fraction and the half bin.  base[h][k] holds block k mixed by
    // (h * 500 + floor-part) Hz, so a bin of kHz m more is a rotation.
    double baseHz[kHalfBins];
    double lowWhole = std::floor(low / kBinHz) * kBinHz;
    baseHz[0] = lowWhole;
    baseHz[1] = lowWhole + kHalfBinHz;
    std::vector<std::vector<std::complex<float> > > spectra;
    spectraOf(x, blocks, lowWhole, spectra);

    // The best cell, and the sum of all cells for the noise mean.
    std::vector<float> acc(n_);
    std::vector<std::complex<float> > prod(n_);
    std::vector<float> peaks(bins), peakAt(bins);
    double total = 0;
    float best = -1;
    int bestBin = 0, bestLag = 0;
    std::vector<float> rows;
    int cols = kGridColumns;
    if (keepGrid) rows.assign(static_cast<std::size_t>(bins) * cols, 0.0f);
    std::vector<std::vector<float> > keep;  // acc of the best bin and its neighbours, for refining
    std::vector<float> bestAcc, prevAcc, nextAcc;
    std::vector<std::vector<float> > allAcc;  // only the last two kept for the parabola
    std::vector<float> accPrev;
    for (int b = 0; b < bins; ++b) {
        double f = low + b * kHalfBinHz;
        int h = (std::fabs(std::fmod(f - lowWhole, kBinHz)) > 1.0) ? 1 : 0;
        int shift = static_cast<int>(std::floor((f - baseHz[h]) / kBinHz + 0.5));
        std::fill(acc.begin(), acc.end(), 0.0f);
        // Code drift (R6q.3): the code runs at chip rate x (1 + f / L1), the
        // sample clock and the mixer share one crystal, so at Doppler f the
        // peak slides f / L1 x n samples per block; each block is moved back
        // onto block 0's lag before it is added (a long search would smear
        // otherwise: 20 chips in 1 s at 30 kHz).
        const double drift = f / kL1Hz * n_ * kCodeDriftSign;
        for (int k = 0; k < blocks; ++k) {
            const std::vector<std::complex<float> >& s = spectra[h * blocks + k];
            for (int i = 0; i < n_; ++i) prod[i] = std::conj(s[(i + shift) % n_] * c[i]);
            fft.forward(&prod[0]);  // conj(FFT(conj(.))) is n x the inverse
            const int move = ((static_cast<int>(std::floor(k * drift + 0.5)) % n_) + n_) % n_;
            for (int i = 0; i < n_; ++i) acc[i] += std::norm(prod[(i + move) % n_]);
        }
        float pk = -1;
        int at = 0;
        double rowTotal = 0;
        for (int i = 0; i < n_; ++i) {
            rowTotal += acc[i];
            if (acc[i] > pk) {
                pk = acc[i];
                at = i;
            }
        }
        total += rowTotal;
        // Per-row CFAR (R6q.16 c): the peak over its own row's mean.
        const float rowMetric = rowTotal > 0 ? static_cast<float>(pk / (rowTotal / n_)) : 0.0f;
        peaks[b] = rowMetric;
        peakAt[b] = static_cast<float>(at);
        if (rowMetric > best) {
            best = rowMetric;
            bestBin = b;
            bestLag = at;
            bestAcc = acc;
        }
        if (keepGrid) {
            for (int col = 0; col < cols; ++col) {
                int from = col * n_ / cols, to = (col + 1) * n_ / cols;
                float m = 0;
                for (int i = from; i < to; ++i) m = std::max(m, acc[i]);
                rows[static_cast<std::size_t>(b) * cols + col] = m;
            }
        }
    }
    double cells = static_cast<double>(bins) * n_;
    double mean = total / cells;
    if (!(mean > 0) || !(best > 0)) return r;
    r.metric = best;
    r.threshold = threshold(blocks, cells, pfa);
    r.found = r.metric >= r.threshold;

    // Refine: a parabola over the code lag and over the Doppler bins.
    double lag = bestLag;
    {
        float y0 = bestAcc[(bestLag + n_ - 1) % n_], y1 = bestAcc[bestLag], y2 = bestAcc[(bestLag + 1) % n_];
        double den = y0 - 2.0 * y1 + y2;
        if (den < 0) lag += 0.5 * (y0 - y2) / den;
    }
    double dop = low + bestBin * kHalfBinHz;
    if (bestBin > 0 && bestBin + 1 < bins) {
        double y0 = peaks[bestBin - 1], y1 = peaks[bestBin], y2 = peaks[bestBin + 1];
        double den = y0 - 2 * y1 + y2;
        if (den < 0) dop += 0.5 * (y0 - y2) / den * kHalfBinHz;
    }
    if (r.found) dop = refineDoppler(prn, x, blocks, bestLag, dop);
    r.doppler = dop;
    double chips = std::fmod(-lag * static_cast<double>(kCodeLength) / n_, static_cast<double>(kCodeLength));
    if (chips < 0) chips += kCodeLength;
    r.codePhase = chips;
    double snr = (r.metric - 1.0) / 1.0;  // per-block SNR estimate (rough)
    r.cn0 = snr > 0 ? 10 * std::log10(snr * kBinHz) : kCn0FloorDb;
    if (r.cn0 < kCn0FloorDb) r.cn0 = kCn0FloorDb;

    if (keepGrid) {
        int outRows = std::min(bins, kGridRowsMax);
        r.gridColumns = cols;
        r.gridRows = outRows;
        r.grid.assign(static_cast<std::size_t>(outRows) * cols, 0.0f);
        for (int ro = 0; ro < outRows; ++ro) {
            int from = ro * bins / outRows, to = std::max(from + 1, (ro + 1) * bins / outRows);
            for (int col = 0; col < cols; ++col) {
                float m = 0;
                for (int b = from; b < to; ++b) m = std::max(m, rows[static_cast<std::size_t>(b) * cols + col]);
                r.grid[static_cast<std::size_t>(ro) * cols + col] = static_cast<float>(m / mean);
            }
        }
        r.gridDopplerLow = low;
        r.gridDopplerStep = kHalfBinHz * bins / outRows;
    }
    (void)peakAt;
    return r;
}

// Each 1 ms block's FFT, mixed by lowWhole (h = 0) and lowWhole + 500 Hz
// (h = 1): out[h * blocks + k].  The mix restarts its phase every block.
void Acquisition::spectraOf(const std::complex<float>* x, int blocks, double lowWhole,
                            std::vector<std::vector<std::complex<float> > >& out) const {
    dsp::detail::Fft fft(n_);
    const double baseHz[kHalfBins] = {lowWhole, lowWhole + kHalfBinHz};
    out.assign(static_cast<std::size_t>(kHalfBins) * blocks, std::vector<std::complex<float> >(n_));
    for (int h = 0; h < kHalfBins; ++h) {
        const double step = -kTwoPi * baseHz[h] / rate_;
        for (int k = 0; k < blocks; ++k) {
            std::vector<std::complex<float> >& s = out[h * blocks + k];
            const std::complex<float>* in = x + static_cast<std::size_t>(k) * n_;
            for (int i = 0; i < n_; ++i) {
                double ph = step * i;
                s[i] = in[i] * std::complex<float>(static_cast<float>(std::cos(ph)), static_cast<float>(std::sin(ph)));
            }
            fft.forward(&s[0]);
        }
    }
}

AcqResult Acquisition::deepSearch(int prn, const std::complex<float>* x, int ms, int coherentMs, double dopplerCenter,
                                  double halfWidth, bool keepGrid, double pfa) const {
    AcqResult r;
    r.prn = prn;
    if (coherentMs < 1 || ms < 2 * coherentMs || n_ < 2 || (n_ & (n_ - 1))) return r;
    const int blocks = ms / (2 * coherentMs) * 2;  // coherent blocks, even
    const int used = blocks * coherentMs;           // ms used
    const std::vector<std::complex<float> >& c = codeFft(prn);
    dsp::detail::Fft fft(n_);
    const double low = std::floor((dopplerCenter - halfWidth) / kHalfBinHz) * kHalfBinHz;
    const int rows = static_cast<int>(std::ceil((dopplerCenter + halfWidth - low) / kHalfBinHz)) + 1;
    const double lowWhole = std::floor(low / kBinHz) * kBinHz;
    std::vector<std::vector<std::complex<float> > > spectra;
    spectraOf(x, used, lowWhole, spectra);

    // Sub-bins across each 500 Hz row: every 1 / (2 T) Hz, centred.
    const int subs = std::max(1, static_cast<int>(std::floor(kHalfBinHz * 2.0 * coherentMs * kCodeSeconds + 0.5)));
    const double subStep = kHalfBinHz / subs;
    std::vector<double> delta(subs);
    for (int j = 0; j < subs; ++j) delta[j] = (j - (subs - 1) / 2.0) * subStep;
    // The rotation that removes delta over one coherent block, per ms.
    std::vector<std::complex<float> > rot(static_cast<std::size_t>(subs) * coherentMs);
    for (int j = 0; j < subs; ++j)
        for (int k = 0; k < coherentMs; ++k) {
            const double ph = kSubBinSign * kTwoPi * delta[j] * k * kCodeSeconds;
            rot[static_cast<std::size_t>(j) * coherentMs + k] = std::complex<float>(static_cast<float>(std::cos(ph)), static_cast<float>(std::sin(ph)));
        }

    std::vector<std::complex<float> > prod(n_), coh(static_cast<std::size_t>(subs) * n_);
    std::vector<float> acc(static_cast<std::size_t>(kBitSets) * subs * n_);
    std::vector<float> bestAcc(n_);
    double best = -1, total = 0;
    int bestRow = 0, bestSub = 0, bestLag = 0;
    std::vector<float> gridRows;  // the better set's peak per sub-bin and column, all rows
    const int cols = kGridColumns;
    if (keepGrid) gridRows.assign(static_cast<std::size_t>(rows) * subs * cols, 0.0f);
    for (int b = 0; b < rows; ++b) {
        if (cancel_ && cancel_->load()) return r;
        const double f = low + b * kHalfBinHz;
        const int h = (std::fabs(std::fmod(f - lowWhole, kBinHz)) > 1.0) ? 1 : 0;
        const double base = lowWhole + h * kHalfBinHz;
        const int shift = static_cast<int>(std::floor((f - base) / kBinHz + 0.5));
        const double drift = f / kL1Hz * n_ * kCodeDriftSign;
        std::fill(acc.begin(), acc.end(), 0.0f);
        for (int m = 0; m < blocks; ++m) {
            std::fill(coh.begin(), coh.end(), std::complex<float>());
            for (int k = 0; k < coherentMs; ++k) {
                const int ms0 = m * coherentMs + k;
                const std::vector<std::complex<float> >& s = spectra[static_cast<std::size_t>(h) * used + ms0];
                for (int i = 0; i < n_; ++i) prod[i] = std::conj(s[(i + shift) % n_] * c[i]);
                fft.forward(&prod[0]);  // conj of the correlation, x n
                // the h = 1 mix lost a half cycle per block (the phase restarts)
                const float sign = (h == 1 && (ms0 & 1)) ? -1.0f : 1.0f;
                const int move = ((static_cast<int>(std::floor(ms0 * drift + 0.5)) % n_) + n_) % n_;
                for (int j = 0; j < subs; ++j) {
                    const std::complex<float> w = rot[static_cast<std::size_t>(j) * coherentMs + k] * sign;
                    std::complex<float>* out = &coh[static_cast<std::size_t>(j) * n_];
                    for (int i = 0; i < n_; ++i) out[i] += prod[(i + move) % n_] * w;
                }
            }
            float* a = &acc[static_cast<std::size_t>(m % kBitSets) * subs * n_];
            for (std::size_t i = 0; i < coh.size(); ++i) a[i] += std::norm(coh[i]);
        }
        for (int set = 0; set < kBitSets; ++set)
            for (int j = 0; j < subs; ++j) {
                const float* a = &acc[(static_cast<std::size_t>(set) * subs + j) * n_];
                double rowTotal = 0;
                float pk = -1;
                int at = 0;
                for (int i = 0; i < n_; ++i) {
                    rowTotal += a[i];
                    if (a[i] > pk) {
                        pk = a[i];
                        at = i;
                    }
                }
                total += rowTotal;
                const double metric = rowTotal > 0 ? pk / (rowTotal / n_) : 0;
                if (metric > best) {
                    best = metric;
                    bestRow = b;
                    bestSub = j;
                    bestLag = at;
                    bestAcc.assign(a, a + n_);
                }
                if (keepGrid)
                    for (int col = 0; col < cols; ++col) {
                        float mx = 0;
                        for (int i = col * n_ / cols; i < (col + 1) * n_ / cols; ++i) mx = std::max(mx, static_cast<float>(a[i] / (rowTotal / n_)));
                        float& g = gridRows[(static_cast<std::size_t>(b) * subs + j) * cols + col];
                        g = std::max(g, mx);
                    }
            }
    }
    if (!(total > 0) || !(best > 0)) return r;
    const double cells = static_cast<double>(kBitSets) * rows * subs * n_;
    r.metric = best;
    r.threshold = threshold(blocks / kBitSets, cells, pfa);
    r.found = r.metric >= r.threshold;
    double lag = bestLag;
    {
        const float y0 = bestAcc[(bestLag + n_ - 1) % n_], y1 = bestAcc[bestLag], y2 = bestAcc[(bestLag + 1) % n_];
        const double den = y0 - 2.0 * y1 + y2;
        if (den < 0) lag += 0.5 * (y0 - y2) / den;
    }
    r.doppler = low + bestRow * kHalfBinHz + delta[bestSub];
    double chips = std::fmod(-lag * static_cast<double>(kCodeLength) / n_, static_cast<double>(kCodeLength));
    if (chips < 0) chips += kCodeLength;
    r.codePhase = chips;
    const double snr = r.metric - 1.0;  // per coherent block
    r.cn0 = snr > 0 ? 10 * std::log10(snr / (coherentMs * kCodeSeconds)) : kCn0FloorDb;
    if (r.cn0 < kCn0FloorDb) r.cn0 = kCn0FloorDb;
    if (keepGrid) {
        const int all = rows * subs;
        const int outRows = std::min(all, kGridRowsMax);
        r.gridColumns = cols;
        r.gridRows = outRows;
        r.grid.assign(static_cast<std::size_t>(outRows) * cols, 0.0f);
        for (int ro = 0; ro < outRows; ++ro) {
            const int from = ro * all / outRows, to = std::max(from + 1, (ro + 1) * all / outRows);
            for (int col = 0; col < cols; ++col) {
                float m = 0;
                for (int q = from; q < to; ++q) m = std::max(m, gridRows[static_cast<std::size_t>(q) * cols + col]);
                r.grid[static_cast<std::size_t>(ro) * cols + col] = m;
            }
        }
        r.gridDopplerLow = low + delta[0];
        r.gridDopplerStep = subStep * all / outRows;
    }
    return r;
}

}  // namespace gnss
