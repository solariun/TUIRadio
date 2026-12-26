// ============================================================================
//  tuiradio-decoders - reusable C++11 decoders for radio text and picture
//  modes (part of TUIRadio, https://github.com/solariun/TUIRadio).
//  SPDX-License-Identifier: GPL-3.0-only
// ----------------------------------------------------------------------------
//  File:   src/decoders/LteRx.cpp
//  Layer:  Library libtuiradio-decoders (internal to the LTE decoder)
//
//  How it works
//  ------------
//  1. PSS: three sequences x a comb of frequency offsets against the middle
//     1.92 MS/s, the power folded over 5 ms along the clock error each
//     offset implies; the offset refined from the two halves of the PSS.
//  2. SSS: 168 identities x 2 half frames x 4 layouts (FDD / TDD, normal /
//     extended prefix), the channel taken from the PSS.
//  3. The cell's reference signals must agree with their neighbours far
//     better than those of wrong identities: the check on 1 and 2.
//  4. MIB: 1, 2 or 4 antennas x 4 frame phases, up to 40 ms added; CRC-16.
//  5. SIB1: subframe 5 of even frames; the control channel's announcement
//     (DCI 1A for the broadcast identity), then the data; the redundancy
//     versions of successive frames are added until CRC-24A passes.
// ============================================================================
#include "LteRx.h"

#include <algorithm>
#include <cmath>
#include <map>

namespace dec {
namespace lte {

namespace {

const double kPi = 3.14159265358979323846;
const int kSyncFft = kSyncRate / kSubcarrierHz;     // 128
const int kHalfFrame = kSyncRate / 200;             // 9600 samples at 1.92 MS/s
const int kSearchFft = 512;
const double kSearchStepHz = 5000, kSearchMinHz = 15000, kSearchPpm = 15;
const double kSatelliteLowHz = 1990e6, kSatelliteHighHz = 1995e6, kSatelliteReachHz = 60000;  // (Doppler)
const double kSearchSeconds = 0.1;
const double kRasterHz = 100e3, kSurveySeconds = 0.02, kSurveyThreshold = 12, kCarrierSpacingHz = 1.3e6;
const std::size_t kMaxCarriers = 8;
const double kPssThreshold = 7.0;                   // standard deviations over the fold
const int kMaxCandidates = 6;
const int kPeakGuard = 6;                           // samples at 1.92 MS/s
const double kSssRatio = 1.25;
const double kCoherenceMin = 0.12, kCoherenceRatio = 2.0;
const int kTurboIterations = 8;
const double kSib1MinShare = 0.5;                   // of the cell's width
const double kUsableShare = 0.96;                   // of the sampled width
const int kPilotSpan = 3;                           // pilots each side in the channel's smoothing
const std::size_t kMaxPoints = 480;
const int kFrame = kSyncRate / 100;                 // 19200

float power(Cf a) { return a.real() * a.real() + a.imag() * a.imag(); }
Cf rotor(double turns) {
    const double a = 2 * kPi * (turns - std::floor(turns));
    return Cf(static_cast<float>(std::cos(a)), static_cast<float>(std::sin(a)));
}
// The FFT bin of carrier i of n (the DC bin is not used).
int bin(int i, int n, int size) { return i < n / 2 ? size + i - n / 2 : i - n / 2 + 1; }
// Where symbol l's useful part starts in a slot, samples at 1.92 MS/s x factor.
int symbolStart(int l, bool normal, int factor) {
    return factor * (normal ? 10 + l * (kSyncFft + 9) : 32 + l * (kSyncFft + 32));
}

struct Bitstream {
    explicit Bitstream(const std::vector<unsigned char>& bytes) : b(bytes), at(0), ok(true) {}
    unsigned take(int n) {
        unsigned v = 0;
        for (int i = 0; i < n; ++i, ++at) {
            if (at >= b.size() * 8) {
                ok = false;
                return 0;
            }
            v = v << 1 | (b[at / 8] >> (7 - at % 8) & 1);
        }
        return v;
    }
    const std::vector<unsigned char>& b;
    std::size_t at;
    bool ok;
};

// One subframe's grid: 2 x symbols rows of `carriers`.
struct Grid {
    int carriers, rows;
    std::vector<Cf> y;
    Cf at(int row, int k) const { return y[static_cast<std::size_t>(row) * carriers + k]; }
};
struct Channel {
    std::vector<Cf> h[4];
    double noise;
};

// The first carrier inside the sampled width when the cell is wider.
int firstUsable(int carriers, int size) {
    const int half = static_cast<int>(size * kUsableShare / 2);
    return std::max(0, carriers / 2 - half);
}

void demodulate(const Cf* x, std::size_t n, double start, double turnsPerSample, int factor, bool normal, int carriers, const dsp::detail::Fft& fft, Grid& g) {
    const int size = kSyncFft * factor, symbols = normal ? 7 : 6, slot = 960 * factor, early = std::max(1, 2 * factor);
    const int skip = firstUsable(carriers, size);
    g.carriers = carriers;
    g.rows = 2 * symbols;
    g.y.assign(static_cast<std::size_t>(g.rows) * carriers, Cf());
    std::vector<Cf> w(size);
    const float scale = static_cast<float>(1 / std::sqrt(static_cast<double>(size)));
    const long long base = static_cast<long long>(std::floor(start));
    for (int r = 0; r < g.rows; ++r) {
        const long long at = base + r / symbols * slot + symbolStart(r % symbols, normal, factor) - early;
        if (at < 0 || at + size > static_cast<long long>(n)) continue;
        Cf o = rotor(-turnsPerSample * static_cast<double>(at));
        const Cf step = rotor(-turnsPerSample);
        for (int i = 0; i < size; ++i) {
            w[i] = x[at + i] * o * scale;
            o *= step;
        }
        fft.forward(&w[0]);
        Cf* row = &g.y[static_cast<std::size_t>(r) * carriers];
        for (int k = skip; k < carriers - skip; ++k) row[k] = w[bin(k, carriers, size)];
    }
}

// The reference symbols of port p, divided by what was sent, over the grid's
// two slots (first slot ns): every third carrier (ports 0, 1), averaged.
void pilots(const Grid& g, const CellShape& c, int port, int ns, std::vector<Cf>& sum, std::vector<float>& count) {
    sum.assign(g.carriers, Cf());
    count.assign(g.carriers, 0.f);
    std::vector<Cf> r;
    for (int row = 0; row < g.rows; ++row) {
        const int l = row % c.symbols, slot = ns + row / c.symbols, first = referenceOffset(c.cell, port, slot, l, c.symbols);
        if (first < 0) continue;
        referenceSymbols(c.cell, slot, l, g.carriers / 12, c.symbols == 7, r);
        for (int m = 0; m < g.carriers / 6; ++m) {
            const int k = 6 * m + first;
            const Cf y = g.at(row, k);
            if (power(y) <= 0) continue;
            sum[k] += y * std::conj(r[m]);
            count[k] += 1;
        }
    }
}

double estimate(const Grid& g, const CellShape& c, int ns, Channel& ch) {
    double noise = 0, noiseN = 0, signal = 0;
    for (int p = 0; p < c.ports; ++p) {
        std::vector<Cf> sum;
        std::vector<float> count;
        pilots(g, c, p, ns, sum, count);
        std::vector<int> at;
        std::vector<Cf> h;
        for (int k = 0; k < g.carriers; ++k)
            if (count[k] > 0) {
                at.push_back(k);
                h.push_back(sum[k] / count[k]);
            }
        ch.h[p].assign(g.carriers, Cf());
        const int n = static_cast<int>(at.size());
        if (n < 4) continue;
        // the delay as a slope: taken out before smoothing, put back after
        Cf slope;
        for (int i = 0; i + 1 < n; ++i)
            if (at[i + 1] - at[i] <= 6) slope += h[i + 1] * std::conj(h[i]);
        const double turns = std::arg(slope) / (2 * kPi) / (at[1] - at[0]);
        for (int i = 0; i < n; ++i) h[i] *= rotor(-turns * at[i]);
        std::vector<Cf> s(n);
        for (int i = 0; i < n; ++i) {
            Cf a;
            float w = 0;
            for (int j = std::max(0, i - kPilotSpan); j <= std::min(n - 1, i + kPilotSpan); ++j) {
                const float q = static_cast<float>(kPilotSpan + 1 - std::abs(i - j));
                a += h[j] * q;
                w += q;
            }
            s[i] = a / w;
            noise += power(h[i] - s[i]) * count[at[i]];
            noiseN += 1;
            signal += power(s[i]);
        }
        const int lo = at.front(), hi = at.back();
        int i = 0;
        for (int k = std::max(0, lo - 6); k <= std::min(g.carriers - 1, hi + 6); ++k) {
            while (i + 2 < n && k > at[i + 1]) ++i;
            const float f = std::min(1.f, std::max(0.f, static_cast<float>(k - at[i]) / (at[i + 1] - at[i])));
            ch.h[p][k] = (s[i] * (1 - f) + s[i + 1] * f) * rotor(turns * k);
        }
    }
    ch.noise = noiseN > 0 ? std::max(1e-12, noise / noiseN) : 1;
    return noiseN > 0 ? signal / noiseN / ch.noise : 0;
}

// Soft bits (positive: 0) of the QPSK symbols at `res`, transmit diversity
// undone.  rowOffset / carrierOffset: where res's origin is in the grid.
void demap(const Grid& g, const Channel& ch, int ports, const std::vector<Re>& res, int rowOffset, std::vector<float>& soft, std::vector<Cf>* points) {
    soft.assign(2 * res.size(), 0.f);
    const float scale = static_cast<float>(2 * std::sqrt(2.0) / ch.noise);
    for (std::size_t i = 0; i + 1 < res.size(); i += 2) {
        const Re a = res[i], b = res[i + 1];
        const Cf y0 = g.at(a.symbol + rowOffset, a.carrier), y1 = g.at(b.symbol + rowOffset, b.carrier);
        Cf x0, x1;
        float gain;
        if (ports == 1) {
            const Cf h0 = ch.h[0][a.carrier], h1 = ch.h[0][b.carrier];
            x0 = y0 * std::conj(h0);
            x1 = y1 * std::conj(h1);
            gain = 0.5f * (power(h0) + power(h1));
        } else {
            const int first = ports == 4 && i / 2 % 2 ? 1 : 0, second = ports == 4 ? first + 2 : 1;
            const Cf h0 = 0.5f * (ch.h[first][a.carrier] + ch.h[first][b.carrier]), h1 = 0.5f * (ch.h[second][a.carrier] + ch.h[second][b.carrier]);
            x0 = std::conj(h0) * y0 + h1 * std::conj(y1);
            x1 = std::conj(h0) * y1 - h1 * std::conj(y0);
            gain = power(h0) + power(h1);
        }
        soft[2 * i] = x0.real() * scale;
        soft[2 * i + 1] = x0.imag() * scale;
        soft[2 * i + 2] = x1.real() * scale;
        soft[2 * i + 3] = x1.imag() * scale;
        if (points && gain > 0 && points->size() < kMaxPoints) {
            points->push_back(x0 / gain);
            points->push_back(x1 / gain);
        }
    }
}

unsigned field(const Bits& b, int at, int n) {
    unsigned v = 0;
    for (int i = 0; i < n; ++i) v = v << 1 | b[at + i];
    return v;
}

}  // namespace

const double Receiver::kMinSeconds = 0.045;

bool parseSib1(const std::vector<unsigned char>& bytes, Sib1& s) {
    Bitstream b(bytes);
    if (b.take(1) != 0 || b.take(1) != 1) return false;  // c1, systemInformationBlockType1
    b.take(3);                                           // p-Max, tdd-Config, nonCriticalExtension present
    const bool closedGroup = b.take(1) != 0;
    const unsigned networks = b.take(3) + 1;
    if (networks > 6) return false;
    s.networks.clear();
    std::string mcc;
    for (unsigned i = 0; i < networks; ++i) {
        Plmn p;
        if (b.take(1)) {
            mcc.clear();
            for (int d = 0; d < 3; ++d) {
                const unsigned v = b.take(4);
                if (v > 9) return false;
                mcc += static_cast<char>('0' + v);
            }
        }
        if (mcc.empty()) return false;
        p.mcc = mcc;
        const unsigned digits = b.take(1) + 2;
        for (unsigned d = 0; d < digits; ++d) {
            const unsigned v = b.take(4);
            if (v > 9) return false;
            p.mnc += static_cast<char>('0' + v);
        }
        b.take(1);  // reserved for the operator
        s.networks.push_back(p);
    }
    s.areaCode = static_cast<int>(b.take(16));
    s.cellIdentity = b.take(28);
    s.barred = b.take(1) == 0;
    b.take(2);  // intraFreqReselection, csg-Indication
    if (closedGroup) b.take(27);
    const bool offset = b.take(1) != 0;
    s.minLevelDbm = 2 * (static_cast<int>(b.take(6)) - 70);
    if (offset) b.take(3);
    // (p-Max, when present, comes here: its flag was the first of the three)
    Bitstream flags(bytes);
    flags.take(2);
    if (flags.take(1)) b.take(6);
    s.band = static_cast<int>(b.take(6)) + 1;
    return b.ok;
}

Receiver::Receiver() : fft128_(kSyncFft), fftFull_(kSyncFft), fftSearch_(kSearchFft) {
    for (int r = 0; r < 3; ++r) pss(r, pss_[r]);
    for (int h = 0; h < 2; ++h)
        for (int c = 0; c < kCellIds; ++c) sss(c / 3, c % 3, h, sss_[h][c]);
}

void Receiver::decimate(const Cf* iq, std::size_t n, int factor) {
    if (factor == 1) {
        low_.assign(iq, iq + n);
        return;
    }
    const int half = 5 * factor;
    std::vector<float> taps(2 * half + 1);
    float sum = 0;
    for (int i = -half; i <= half; ++i) {
        const double x = kPi * i / factor;
        taps[i + half] = static_cast<float>((i ? std::sin(x) / x : 1) * (0.54 + 0.46 * std::cos(kPi * i / (half + 1))));
        sum += taps[i + half];
    }
    for (std::size_t i = 0; i < taps.size(); ++i) taps[i] /= sum;
    low_.assign(n / factor, Cf());
    for (std::size_t o = 0; o < low_.size(); ++o) {
        const long long at = static_cast<long long>(o) * factor - half;
        if (at < 0 || at + 2 * half >= static_cast<long long>(n)) continue;
        float re = 0, im = 0;
        const Cf* x = iq + at;
        for (int i = 0; i <= 2 * half; ++i) {
            re += x[i].real() * taps[i];
            im += x[i].imag() * taps[i];
        }
        low_[o] = Cf(re, im);
    }
}

void Receiver::findPss(double carrierHz, double seconds, std::vector<Candidate>& out) {
    const int n = std::min(static_cast<int>(low_.size()), static_cast<int>(seconds * kSyncRate));
    const int hop = kSearchFft - kSyncFft + 1;
    const bool satellite = carrierHz > kSatelliteLowHz && carrierHz < kSatelliteHighHz;
    const double reach = satellite ? kSatelliteReachHz : std::max(kSearchMinHz, kSearchPpm * 1e-6 * carrierHz);
    const int steps = static_cast<int>(std::ceil(reach / kSearchStepHz));
    std::vector<float> energy(n + 1, 0.f);  // of the 128 samples from each position
    double e = 0;
    for (int i = 0; i < n; ++i) {
        e += power(low_[i]);
        if (i >= kSyncFft) e -= power(low_[i - kSyncFft]);
        if (i >= kSyncFft - 1) energy[i - kSyncFft + 1] = static_cast<float>(e);
    }
    const int blocks = (n - kSearchFft) / hop + 1;
    if (blocks < 1) return;
    std::vector<Cf> spectra(static_cast<std::size_t>(blocks) * kSearchFft);
    for (int b = 0; b < blocks; ++b) {
        std::copy(low_.begin() + b * hop, low_.begin() + b * hop + kSearchFft, spectra.begin() + static_cast<long>(b) * kSearchFft);
        fftSearch_.forward(&spectra[static_cast<std::size_t>(b) * kSearchFft]);
    }
    std::vector<Cf> ref(kSearchFft), w(kSearchFft);
    std::vector<float> fold(kHalfFrame), hits(kHalfFrame), sorted;
    std::vector<Candidate> all;
    for (int root = 0; root < 3; ++root)
        for (int s = -steps; s <= steps; ++s) {
            const double hz = s * kSearchStepHz;
            // the sequence in time, moved by hz, unit energy; its spectrum
            std::fill(ref.begin(), ref.end(), Cf());
            for (int i = 0; i < kSyncFft; ++i) {
                Cf a;
                for (int k = 0; k < kSyncCarriers; ++k) {
                    const int f = k < 31 ? k - 31 : k - 30;
                    a += pss_[root][k] * rotor(static_cast<double>(f) * i / kSyncFft);
                }
                ref[i] = a * rotor(hz * i / kSyncRate) / static_cast<float>(std::sqrt(static_cast<double>(kSyncCarriers) * kSyncFft));
            }
            fftSearch_.forward(&ref[0]);
            std::fill(fold.begin(), fold.end(), 0.f);
            std::fill(hits.begin(), hits.end(), 0.f);
            const double drift = hz / carrierHz;
            for (int b = 0; b < blocks; ++b) {
                const Cf* x = &spectra[static_cast<std::size_t>(b) * kSearchFft];
                for (int k = 0; k < kSearchFft; ++k) w[k] = std::conj(x[k] * std::conj(ref[k]));  // (inverse by conjugates)
                fftSearch_.forward(&w[0]);
                const int base = b * hop, shift = static_cast<int>(std::lrint(base * drift));
                for (int i = 0; i < hop; ++i) {
                    const float en = energy[base + i];
                    if (en <= 0) continue;
                    const int at = ((base + i + shift) % kHalfFrame + kHalfFrame) % kHalfFrame;
                    fold[at] += power(w[i]) / (en * kSearchFft * kSearchFft);
                    hits[at] += 1;
                }
            }
            for (int i = 0; i < kHalfFrame; ++i)
                if (hits[i] > 0) fold[i] /= hits[i];
            sorted = fold;
            std::nth_element(sorted.begin(), sorted.begin() + kHalfFrame / 2, sorted.end());
            const float mid = sorted[kHalfFrame / 2];
            std::nth_element(sorted.begin(), sorted.begin() + kHalfFrame * 84 / 100, sorted.end());
            const float sigma = std::max(1e-9f, sorted[kHalfFrame * 84 / 100] - mid);
            for (int i = 0; i < kHalfFrame; ++i) {
                const double z = (fold[i] - mid) / sigma;
                if (z < kPssThreshold) continue;
                const Candidate c = {root, i, z, hz};
                all.push_back(c);
            }
        }
    std::sort(all.begin(), all.end(), [](const Candidate& a, const Candidate& b) { return a.score > b.score; });
    for (std::size_t i = 0; i < all.size() && out.size() < static_cast<std::size_t>(kMaxCandidates); ++i) {
        bool near = false;
        for (std::size_t j = 0; j < out.size(); ++j) {
            const int d = std::abs(out[j].at - all[i].at);
            near |= out[j].id2 == all[i].id2 && std::min(d, kHalfFrame - d) <= kPeakGuard;
        }
        if (!near) out.push_back(all[i]);
    }
}

bool Receiver::readCell(const Cf* iq, std::size_t n, int factor, double carrierHz, const Candidate& c, Cell& cell) {
    const int total = static_cast<int>(low_.size());
    // The offset from the two halves of every PSS.
    std::vector<Cf> ref(kSyncFft);
    for (int i = 0; i < kSyncFft; ++i)
        for (int k = 0; k < kSyncCarriers; ++k) ref[i] += pss_[c.id2][k] * rotor(static_cast<double>(k < 31 ? k - 31 : k - 30) * i / kSyncFft);
    Cf turn;
    double hz = c.offsetHz;
    for (int h = 0; h * kHalfFrame < total; ++h) {
        const int at = static_cast<int>(std::lrint(c.at + h * kHalfFrame * (1 - hz / carrierHz)));
        if (at + kSyncFft > total) break;
        Cf a, b;
        for (int i = 0; i < kSyncFft; ++i) (i < kSyncFft / 2 ? a : b) += low_[at + i] * std::conj(ref[i]) * rotor(-hz * i / kSyncRate);
        turn += b * std::conj(a);
    }
    hz += std::arg(turn) / (2 * kPi) / (kSyncFft / 2.0) * kSyncRate;
    // SSS
    static const int kBack[4] = {kSyncFft + 9, kSyncFft + 32, 412, 480};
    std::vector<double> score(4 * 2 * (kCellIds / 3), 0.0);
    double weight[4] = {0, 0, 0, 0};
    std::vector<Cf> x(kSyncFft), y(kSyncFft);
    for (int h = 0; h * kHalfFrame < total; ++h) {
        const int at = static_cast<int>(std::lrint(c.at + h * kHalfFrame * (1 - hz / carrierHz)));
        if (at + kSyncFft > total) break;
        if (at < kBack[3]) continue;
        for (int i = 0; i < kSyncFft; ++i) x[i] = low_[at + i] * rotor(-hz * i / kSyncRate);
        fft128_.forward(&x[0]);
        Cf raw[kSyncCarriers], channel[kSyncCarriers];
        for (int k = 0; k < kSyncCarriers; ++k) raw[k] = x[bin(k, kSyncCarriers, kSyncFft)] * std::conj(pss_[c.id2][k]);
        for (int k = 0; k < kSyncCarriers; ++k)
            for (int j = std::max(0, k - 2); j <= std::min(kSyncCarriers - 1, k + 2); ++j) channel[k] += raw[j];
        for (int m = 0; m < 4; ++m) {
            for (int i = 0; i < kSyncFft; ++i) y[i] = low_[at - kBack[m] + i] * rotor(-hz * (i - kBack[m]) / kSyncRate);
            fft128_.forward(&y[0]);
            float v[kSyncCarriers];
            for (int k = 0; k < kSyncCarriers; ++k) {
                v[k] = (y[bin(k, kSyncCarriers, kSyncFft)] * std::conj(channel[k])).real();
                weight[m] += static_cast<double>(v[k]) * v[k];
            }
            for (int half = 0; half < 2; ++half)
                for (int a = 0; a < kCellIds / 3; ++a) {
                    const std::vector<float>& d = sss_[(h + half) % 2][3 * a + c.id2];
                    float q = 0;
                    for (int k = 0; k < kSyncCarriers; ++k) q += v[k] * d[k];
                    score[(m * 2 + half) * (kCellIds / 3) + a] += q;
                }
        }
    }
    int best = -1;
    for (std::size_t i = 0; i < score.size(); ++i) {
        const double w = weight[i / (2 * (kCellIds / 3))];
        score[i] = w > 0 ? score[i] / std::sqrt(w) : 0;
        if (best < 0 || score[i] > score[best]) best = static_cast<int>(i);
    }
    const int mode = best / (2 * (kCellIds / 3)), half = best / (kCellIds / 3) % 2;
    cell.syncScore = score[best];
    cell.syncNext = 0;
    for (int i = 0; i < 2 * (kCellIds / 3); ++i) {
        const int j = mode * 2 * (kCellIds / 3) + i;
        if (j != best) cell.syncNext = std::max(cell.syncNext, score[j]);
    }
    cell.id = 3 * (best % (kCellIds / 3)) + c.id2;
    cell.tdd = mode >= 2;
    cell.normalPrefix = mode % 2 == 0;
    if (cell.syncScore < kSssRatio * cell.syncNext) return false;
    // The frame's start at 1.92 MS/s.
    const double pssAt = cell.tdd ? kSyncRate / 1000 + (cell.normalPrefix ? 284 : 352) : 832;
    double frameAt = c.at - pssAt - half * kHalfFrame;
    CellShape shape;
    shape.cell = cell.id;
    shape.prb = kCenterCarriers / 12;
    shape.symbols = cell.normalPrefix ? 7 : 6;
    shape.tdd = cell.tdd;
    // The reference signals of subframes 0 and 5: the offset once more, and
    // how well neighbours agree, for this identity and for wrong ones.
    Grid g;
    std::vector<Cf> sum;
    std::vector<float> count;
    double coherence[4] = {0, 0, 0, 0};
    for (int pass = 0; pass < 2; ++pass) {
        const double scale = 1 - hz / carrierHz;
        Cf drift, near[4];
        double level[4] = {0, 0, 0, 0};
        for (int s = -1; frameAt + s * kHalfFrame * scale + kSyncRate / 1000 < total; ++s) {
            const double at = frameAt + s * kHalfFrame * scale;
            if (at < 0) continue;
            const int ns = s % 2 ? 10 : 0;
            demodulate(&low_[0], low_.size(), at, hz / kSyncRate, 1, cell.normalPrefix, kCenterCarriers, fft128_, g);
            std::vector<Cf> r0, r1;
            referenceSymbols(cell.id, ns, 0, shape.prb, cell.normalPrefix, r0);
            referenceSymbols(cell.id, ns + 1, 0, shape.prb, cell.normalPrefix, r1);
            for (int m = 0; m < kCenterCarriers / 6; ++m) {
                const int k = 6 * m + referenceOffset(cell.id, 0, ns, 0, shape.symbols);
                drift += g.at(shape.symbols, k) * std::conj(r1[m]) * std::conj(g.at(0, k) * std::conj(r0[m]));
            }
            if (pass == 0) continue;
            for (int w = 0; w < 4; ++w) {
                CellShape other = shape;
                other.cell = (cell.id + 6 * 17 * w) % kCellIds;  // (the same carriers, another sequence)
                pilots(g, other, 0, ns, sum, count);
                Cf last;
                bool have = false;
                for (int k = 0; k < kCenterCarriers; ++k)
                    if (count[k] > 0) {
                        const Cf v = sum[k] / count[k];
                        if (have) near[w] += v * std::conj(last);
                        level[w] += power(v);
                        last = v;
                        have = true;
                    }
            }
        }
        if (pass == 0)
            hz += std::arg(drift) / (2 * kPi) * 2000;  // (half a millisecond apart)
        else
            for (int w = 0; w < 4; ++w) coherence[w] = level[w] > 0 ? std::abs(near[w]) / level[w] : 0;
    }
    cell.offsetHz = hz;
    cell.coherence = coherence[0];
    cell.coherenceWrong = std::max(coherence[1], std::max(coherence[2], coherence[3]));
    if (cell.coherence < kCoherenceMin || cell.coherence < kCoherenceRatio * cell.coherenceWrong) return false;
    cell.snrDb = 10 * std::log10(cell.coherence / std::max(1e-3, 1 - cell.coherence));
    const double scale = 1 - hz / carrierHz;
    readMib(cell, shape, frameAt, scale);
    if (cell.haveMib) readSib1(iq, n, factor, cell, shape, frameAt, scale);
    return true;
}

void Receiver::readMib(Cell& cell, CellShape& shape, double frameAt, double scale) {
    std::vector<std::vector<float> > soft[3];  // [ports 1, 2, 4][frame] 480 (432 with the extended prefix)
    std::vector<int> frames;
    std::vector<Cf> points[3];
    std::vector<Re> res;
    Grid g;
    Channel ch;
    pbchRes(shape, res);
    for (int f = 0; frameAt + (f * static_cast<double>(kFrame) + kSyncRate / 1000.0) * scale < static_cast<double>(low_.size()); ++f) {
        const double at = frameAt + f * kFrame * scale;
        if (at < 0) continue;
        demodulate(&low_[0], low_.size(), at, cell.offsetHz / kSyncRate, 1, cell.normalPrefix, kCenterCarriers, fft128_, g);
        frames.push_back(f);
        for (int p = 0; p < 3; ++p) {
            CellShape s = shape;
            s.ports = 1 << p;
            estimate(g, s, 0, ch);
            std::vector<float> v;
            demap(g, ch, s.ports, res, shape.symbols, v, &points[p]);
            soft[p].push_back(v);
        }
    }
    const int each = static_cast<int>(2 * res.size());
    std::vector<int> circle;
    convCircle(kMibBits + 16, circle);
    Bits code;
    gold(cell.id, 4 * each, code);
    static const unsigned kMask[3] = {0, 0xFFFF, 0x5555};
    static const int kPrb[8] = {6, 15, 25, 50, 75, 100, 0, 0};
    std::map<unsigned, int> votes;
    std::map<unsigned, std::pair<int, int> > found;  // -> (frame number of frame 0, ports)
    for (int p = 0; p < 3; ++p)
        for (int phase = 0; phase < 4; ++phase)
            for (std::size_t i = 0; i < frames.size();) {
                std::vector<float> d(3 * (kMibBits + 16), 0.f);
                const int period = (frames[i] + phase) / 4;
                const int first = frames[i];
                for (; i < frames.size() && (frames[i] + phase) / 4 == period; ++i) {
                    const int j = (frames[i] + phase) % 4;
                    for (int b = 0; b < each; ++b)
                        d[circle[(j * each + b) % circle.size()]] += code[j * each + b] ? -soft[p][i][b] : soft[p][i][b];
                }
                Bits b;
                convDecode(d, b);
                if (((crcBits(b, kMibBits, kCrc16, 16) ^ kMask[p]) & 0xFFFF) != field(b, kMibBits, 16)) continue;
                const unsigned width = field(b, 0, 3);
                if (kPrb[width] == 0) continue;
                const int sfn = static_cast<int>(field(b, 6, 8)) * 4 + (first + phase) % 4;
                const int zero = ((sfn - first) % 1024 + 1024) % 1024;
                const unsigned key = field(b, 0, 6) << 12 | static_cast<unsigned>(zero) << 2 | static_cast<unsigned>(p);
                ++votes[key];
                found[key] = std::make_pair(zero, p);
            }
    unsigned best = 0;
    int most = 0;
    for (std::map<unsigned, int>::const_iterator v = votes.begin(); v != votes.end(); ++v)
        if (v->second > most) {
            most = v->second;
            best = v->first;
        }
    if (!most) return;
    cell.haveMib = true;
    cell.prb = shape.prb = kPrb[best >> 15 & 7];
    cell.ports = shape.ports = 1 << found[best].second;
    cell.frameNumber = found[best].first;
    shape.phichExtended = (best >> 14 & 1) != 0;
    static const int kNg[4] = {1, 3, 6, 12};
    shape.phichSixths = kNg[best >> 12 & 3];
    cell.points.swap(points[found[best].second]);
}

void Receiver::readSib1(const Cf* iq, std::size_t n, int factor, Cell& cell, CellShape shape, double frameAt, double scale) {
    const int size = kSyncFft * factor, carriers = 12 * shape.prb;
    if (size * kUsableShare < kSib1MinShare * carriers) {
        cell.sib1TooNarrow = true;
        return;
    }
    if (fftFull_.size() != size) fftFull_.resize(size);
    std::map<int, std::vector<float> > sums;  // by transport block size
    const int bits = dci1aBits(shape), riv = rivBits(shape.prb);
    std::vector<int> circle;
    convCircle(bits + 16, circle);
    Bits controlCode, dataCode;
    gold(5u * 512 + shape.cell, 2 * 4 * carriers, controlCode);
    Grid g;
    Channel ch;
    std::vector<Re> res;
    std::vector<float> soft;
    for (int f = 0;; ++f) {
        const double at = (frameAt + (f * static_cast<double>(kFrame) + kHalfFrame) * scale) * factor;
        if (at + kSyncRate / 1000 * factor > static_cast<double>(n)) break;
        if (at < 0 || (cell.frameNumber + f) % 2) continue;
        demodulate(iq, n, at, cell.offsetHz / (static_cast<double>(kSyncRate) * factor), factor, cell.normalPrefix, carriers, fftFull_, g);
        estimate(g, shape, 10, ch);
        bool done = false;
        for (int units = shape.tdd ? 0 : 1; units <= (shape.tdd ? 2 : 1) && !done; ++units)
            for (int cfi = 1; cfi <= 3 && !done; ++cfi) {
                CellShape s = shape;
                s.phichUnits = units;
                const int symbols = controlSymbolsFor(s.prb, cfi);
                pdcchQuads(s, symbols, res);
                demap(g, ch, s.ports, res, 0, soft, 0);
                for (int level = 8; level >= 4 && !done; level /= 2)
                    for (int cce = 0; cce + level <= 16 && !done; cce += level) {
                        const int from = 72 * cce, count = 72 * level;
                        if (from + count > static_cast<int>(soft.size())) break;
                        std::vector<float> d(3 * (bits + 16), 0.f);
                        for (int b = 0; b < count; ++b) d[circle[b % circle.size()]] += controlCode[from + b] ? -soft[from + b] : soft[from + b];
                        Bits m;
                        convDecode(d, m);
                        if (((crcBits(m, bits, kCrc16, 16) ^ kSiRnti) & 0xFFFF) != field(m, bits, 16) || m[0] != 1) continue;
                        const int mcsAt = 2 + riv, harq = shape.tdd ? 4 : 3;
                        const bool distributed = m[1] != 0, gap2 = distributed && shape.prb >= 50 && m[mcsAt + 5 + harq];
                        const int rv = static_cast<int>(field(m, mcsAt + 6 + harq, 2));
                        const int tbs = broadcastTbs(static_cast<int>(field(m, mcsAt, 5)), m[mcsAt + 9 + harq] != 0);
                        std::vector<int> prbs[2];
                        int f1, f2;
                        if (!turboInterleaver(tbs + 24, f1, f2) || !allocation(shape.prb, distributed, gap2, static_cast<int>(field(m, 2, riv)), prbs)) continue;
                        done = true;
                        std::vector<Re> data;
                        std::vector<float> v;
                        pdschRes(shape, symbols, prbs, data);
                        demap(g, ch, shape.ports, data, 0, v, 0);
                        gold(kSiRnti << 14 | 5u << 9 | static_cast<unsigned>(shape.cell), static_cast<int>(v.size()), dataCode);
                        std::vector<int> ring;
                        int rows = 0;
                        turboCircle(tbs + 24, ring, rows);
                        std::vector<float>& sum = sums[tbs];
                        sum.resize(3 * (tbs + 28), 0.f);
                        int q = turboStart(static_cast<int>(ring.size()), rows, rv) % static_cast<int>(ring.size());
                        for (std::size_t b = 0; b < v.size(); ++b) {
                            while (ring[q] < 0) q = (q + 1) % static_cast<int>(ring.size());
                            sum[ring[q]] += dataCode[b] ? -v[b] : v[b];
                            q = (q + 1) % static_cast<int>(ring.size());
                        }
                        Bits block;
                        if (!turboDecode(sum, tbs + 24, kTurboIterations, block)) continue;
                        std::vector<unsigned char> bytes(tbs / 8);
                        for (int b = 0; b < tbs; ++b) bytes[b / 8] = static_cast<unsigned char>(bytes[b / 8] << 1 | block[b]);
                        if (!parseSib1(bytes, cell.sib1)) continue;
                        cell.haveSib1 = true;
                        cell.sib1Bytes.swap(bytes);
                        return;
                    }
            }
    }
}

void Receiver::moved(const Cf* iq, std::size_t n, double rate, double offsetHz, std::vector<Cf>& out) {
    const std::size_t kRun = 256;  // samples between exact phases
    out.resize(n);
    const Cf step = rotor(-offsetHz / rate);
    for (std::size_t i = 0; i < n;) {
        Cf o = rotor(-std::fmod(offsetHz * static_cast<double>(i) / rate, 1.0));
        for (const std::size_t end = std::min(n, i + kRun); i < end; ++i) {
            out[i] = iq[i] * o;
            o *= step;
        }
    }
}

std::vector<double> Receiver::survey(const Cf* iq, std::size_t n, double rate, double carrierHz) {
    std::vector<double> offsets;
    const int factor = static_cast<int>(std::lrint(rate / kSyncRate));
    if (factor < 2 || factor > 8 || std::fabs(rate - static_cast<double>(factor) * kSyncRate) > 1 || !(carrierHz > 0)) return offsets;
    const std::size_t some = std::min(n, static_cast<std::size_t>(kSurveySeconds * rate));
    const int reach = static_cast<int>((rate * kUsableShare - kCenterCarriers * kSubcarrierHz) / 2 / kRasterHz);
    std::vector<Cf> x;
    std::vector<std::pair<double, double> > scores;  // score, offset
    for (int r = -reach; r <= reach; ++r) {
        moved(iq, some, rate, r * kRasterHz, x);
        decimate(&x[0], some, factor);
        std::vector<Candidate> c;
        findPss(carrierHz, kSurveySeconds, c);
        if (!c.empty() && c[0].score > kSurveyThreshold) scores.push_back(std::make_pair(c[0].score, r * kRasterHz));
    }
    // (a PSS answers on its neighbours in the raster too: the best of each)
    std::sort(scores.rbegin(), scores.rend());
    for (std::size_t i = 0; i < scores.size() && offsets.size() < kMaxCarriers; ++i) {
        bool near = false;
        for (std::size_t k = 0; k < offsets.size(); ++k) near |= std::fabs(offsets[k] - scores[i].second) < kCarrierSpacingHz;
        if (!near) offsets.push_back(scores[i].second);
    }
    return offsets;
}

std::vector<Cell> Receiver::search(const Cf* iq, std::size_t n, double rate, double carrierHz) {
    std::vector<Cell> cells;
    const int factor = static_cast<int>(std::lrint(rate / kSyncRate));
    if ((factor != 1 && factor != 2 && factor != 4 && factor != 8) || std::fabs(rate - static_cast<double>(factor) * kSyncRate) > 1 ||
        n < kMinSeconds * rate || !(carrierHz > 0))
        return cells;
    decimate(iq, n, factor);
    std::vector<Candidate> candidates;
    findPss(carrierHz, kSearchSeconds, candidates);
    for (std::size_t i = 0; i < candidates.size(); ++i) {
        Cell c;
        if (!readCell(iq, n, factor, carrierHz, candidates[i], c)) continue;
        bool known = false;
        for (std::size_t j = 0; j < cells.size(); ++j) known |= cells[j].id == c.id;
        if (!known) cells.push_back(c);
    }
    return cells;
}

}  // namespace lte
}  // namespace dec
