// ============================================================================
//  TUIRadio - a terminal software-defined radio receiver, in C++11.
//  SPDX-License-Identifier: GPL-3.0-or-later
// ----------------------------------------------------------------------------
//  File:   src/decoders/vara/VaraOfdm.cpp
//  Layer:  Decoders (VARA HF)
//
//  What this file does
//  -------------------
//  The OFDM receiver of VaraOfdm.h: the phase table, the timing grid of
//  FFTs, sync search, and the three demodulators (plain differential PSK,
//  QAM against pilots, the trellis demodulator with decoder feedback).
//
//  How it fits in
//  --------------
//  C++11 port of the OFDM, QAM and improved-receiver parts of vara-by-ear's
//  vara_turbo_decode.py (MIT, github.com/whatthebaud/vara-by-ear).  scipy's
//  uniform_filter and logsumexp are reproduced here (same arithmetic,
//  including numpy's pairwise sums where the original's results depend on
//  them).  The grid FFTs are computed in double and stored in single
//  precision; the original computes them in single precision, so values
//  agree to about 1e-6, not bit for bit.
//
//  Contributing
//  ------------
//  Cells are kept row-major: (row, carrier) -> row * carriers + carrier,
//  and the trellis arrays (row, carrier, level) likewise, as the original
//  lays out its numpy arrays; loops follow the original's order of
//  summation where it matters.
// ============================================================================
#include "decoders/vara/VaraOfdm.h"

#include <algorithm>
#include <cmath>
#include <map>
#include <mutex>
#include <string>

#include "decoders/vara/VaraDsp.h"

namespace dec {
namespace vara {

namespace {

const double kPi = 3.14159265358979323846;
const int kHop = 64;                 // timing grid in samples; the 128-sample prefix absorbs the rest
const int kStride = 1152 / kHop;     // one symbol (1024 + 128 samples) in grid steps
const int kMarkerShift = 2;          // a marker position v from the table is frame row v - 2

std::mutex gPhaseMutex;
std::map<std::uint32_t, std::shared_ptr<const PhaseTable> > gPhaseCache;

typedef std::vector<Cd> Cells;  // rows x carriers, row-major

inline std::size_t idx(int r, int c, int cols) { return static_cast<std::size_t>(r) * static_cast<std::size_t>(cols) + static_cast<std::size_t>(c); }

// numpy's pairwise summation of a contiguous run (what np.sum and np.mean
// do along a contiguous axis): eight running sums in blocks up to 128.
double pairwiseSum(const double* a, std::size_t n) {
    if (n < 8) {
        double s = 0;
        for (std::size_t i = 0; i < n; ++i) s += a[i];
        return s;
    }
    if (n <= 128) {
        double r[8];
        for (int j = 0; j < 8; ++j) r[j] = a[j];
        std::size_t i = 8;
        for (; i < n - n % 8; i += 8)
            for (int j = 0; j < 8; ++j) r[j] += a[i + static_cast<std::size_t>(j)];
        double s = ((r[0] + r[1]) + (r[2] + r[3])) + ((r[4] + r[5]) + (r[6] + r[7]));
        for (; i < n; ++i) s += a[i];
        return s;
    }
    std::size_t n2 = n / 2;
    n2 -= n2 % 8;
    return pairwiseSum(a, n2) + pairwiseSum(a + n2, n - n2);
}

double mean(const std::vector<double>& v) { return v.empty() ? 0 : pairwiseSum(&v[0], v.size()) / static_cast<double>(v.size()); }

// scipy.special.logsumexp of a few values: log(sum exp(v - max)) + max.
inline double logSumExp(const double* v, std::size_t n) {
    double m = -HUGE_VAL;
    for (std::size_t i = 0; i < n; ++i) m = std::max(m, v[i]);
    if (!std::isfinite(m)) m = 0;
    double tmp[64];
    for (std::size_t i = 0; i < n; ++i) tmp[i] = std::exp(v[i] - m);
    return std::log(pairwiseSum(tmp, n)) + m;
}

// scipy.ndimage.uniform_filter(a, size=(rows, cols), mode="nearest") on a
// (R x C) array: a running mean along each axis in turn, edges repeated,
// with scipy's running-sum arithmetic.
void uniformFilter1d(std::vector<double>& a, int R, int C, int size, bool alongRows) {
    const int length = alongRows ? R : C, lines = alongRows ? C : R;
    const int before = size / 2, after = size - before - 1;
    std::vector<double> line(static_cast<std::size_t>(length + size));
    for (int l = 0; l < lines; ++l) {
        for (int i = -before; i < length + after; ++i) {
            const int j = std::max(0, std::min(length - 1, i));
            line[static_cast<std::size_t>(i + before)] = alongRows ? a[idx(j, l, C)] : a[idx(l, j, C)];
        }
        double tmp = 0;
        for (int i = 0; i < size; ++i) tmp += line[static_cast<std::size_t>(i)];
        tmp /= size;
        for (int k = 0; k < length; ++k) {
            if (k > 0) tmp += (line[static_cast<std::size_t>(k - 1 + size)] - line[static_cast<std::size_t>(k - 1)]) / size;
            (alongRows ? a[idx(k, l, C)] : a[idx(l, k, C)]) = tmp;
        }
    }
}

std::vector<double> blockMean(std::vector<double> a, int R, int C, int rows, int cols) {
    uniformFilter1d(a, R, C, rows, true);
    uniformFilter1d(a, R, C, cols, false);
    return a;
}

// numpy.interp(x, xp, fp) for whole-number x and increasing xp.
double interp(double x, const std::vector<int>& xp, const std::vector<double>& fp) {
    const std::size_t n = xp.size();
    if (x >= xp[n - 1]) return fp[n - 1];
    if (x < xp[0]) return fp[0];
    const std::size_t j = static_cast<std::size_t>(std::upper_bound(xp.begin(), xp.end(), static_cast<int>(x)) - xp.begin()) - 1;
    if (xp[j] == x) return fp[j];
    const double slope = (fp[j + 1] - fp[j]) / (xp[j + 1] - xp[j]);
    return slope * (x - xp[j]) + fp[j];
}

// The data positions of each subcarrier: marker[step * carriers + c] for
// the differential steps (row r - 1 to row r is step r - 1).
std::vector<bool> stepMarkers(const Level& level) {
    const int steps = level.row.symbols - 2, C = level.row.carriers;
    std::vector<bool> m(static_cast<std::size_t>(steps * C), false);
    for (int c = 0; c < C; ++c)
        for (std::size_t i = 0; i < level.markers[static_cast<std::size_t>(c)].size(); ++i)
            m[idx(level.markers[static_cast<std::size_t>(c)][i] - kMarkerShift - 1, c, C)] = true;
    return m;
}

// ---- QAM --------------------------------------------------------------------------

// qam_points: 16-QAM on a Gray-like axis, or the 32-point cross built from
// one octant by conjugation and negation.  Index = bit pattern.
std::vector<Cd> qamPoints(int bps) {
    std::vector<Cd> p;
    if (bps == 4) {
        const double axis[4] = {-0.7778175, -0.2592725, 0.7778175, 0.2592725};
        for (int v = 0; v < 16; ++v) p.push_back(Cd(axis[v >> 2], axis[v & 3]));
        return p;
    }
    const double a[3] = {0.2121320, 0.6363961, 1.0606602};
    const int iq[8][2] = {{0, 0}, {1, 0}, {1, 2}, {2, 0}, {0, 1}, {1, 1}, {0, 2}, {2, 1}};
    std::vector<Cd> first;
    for (int i = 0; i < 8; ++i) first.push_back(Cd(a[iq[i][0]], a[iq[i][1]]));
    for (int i = 0; i < 8; ++i) p.push_back(first[static_cast<std::size_t>(i)]);
    for (int i = 0; i < 8; ++i) p.push_back(std::conj(first[static_cast<std::size_t>(i)]));
    for (int i = 0; i < 8; ++i) p.push_back(-std::conj(first[static_cast<std::size_t>(i)]));
    for (int i = 0; i < 8; ++i) p.push_back(-first[static_cast<std::size_t>(i)]);
    return p;
}

// qam_layout: the pilot and marker maps (rows x carriers).  A pilot is the
// known value 1: even bins on symbols with s mod 8 = 2, odd bins with
// s mod 8 = 3, where s = row + 2.  A pilot takes precedence over a marker.
void qamLayout(const Level& level, std::vector<bool>& pilot, std::vector<bool>& marker) {
    const int rows = level.row.symbols - 1, C = level.row.carriers;
    pilot.assign(static_cast<std::size_t>(rows * C), false);
    marker.assign(static_cast<std::size_t>(rows * C), false);
    for (int r = 0; r < rows; ++r)
        for (int c = 0; c < C; ++c) {
            const int s = r + 2, bin = level.row.firstBin + c;
            pilot[idx(r, c, C)] = (s % 8 == 2 && bin % 2 == 0) || (s % 8 == 3 && bin % 2 == 1);
        }
    for (int c = 0; c < C; ++c)
        for (std::size_t i = 0; i < level.markers[static_cast<std::size_t>(c)].size(); ++i) {
            const std::size_t at = idx(level.markers[static_cast<std::size_t>(c)][i] - kMarkerShift, c, C);
            marker[at] = !pilot[at];
        }
}

// The cells with the common tuning error taken off: row r turned back by r
// symbols' worth of `turn`.
Cells untuned(const Cells& cells, int rows, int C, const Cd& turn) {
    Cells y(cells.size());
    Cd rot(1, 0);
    for (int r = 0; r < rows; ++r) {
        for (int c = 0; c < C; ++c) y[idx(r, c, C)] = cells[idx(r, c, C)] * rot;
        rot *= std::conj(turn);
    }
    return y;
}

// ofdm_decode_qam: absolute demodulation against the pilot cells.  The
// channel is read at the pilots, interpolated along each subcarrier and
// divided out; each cell's soft bits are weighted by the channel's power
// over the noise left around the nearest points.
bool decodeQam(const Cells& cells, const Level& level, const std::vector<std::uint8_t>& white, const Cd& turn,
               std::vector<std::uint8_t>& frame, std::vector<Cd>& shown) {
    const int rows = level.row.symbols - 1, C = level.row.carriers, bps = level.row.bps;
    std::vector<bool> pilot, marker;
    qamLayout(level, pilot, marker);
    const Cells y = untuned(cells, rows, C, turn);
    const std::vector<Cd> points = qamPoints(bps);
    Cells eq(y.size());
    std::vector<double> weight(y.size());
    for (int c = 0; c < C; ++c) {
        std::vector<int> at;
        std::vector<double> re, im;
        for (int r = 0; r < rows; ++r)
            if (pilot[idx(r, c, C)]) at.push_back(r), re.push_back(y[idx(r, c, C)].real()), im.push_back(y[idx(r, c, C)].imag());
        if (at.empty()) return false;
        for (int r = 0; r < rows; ++r) {
            const Cd h(interp(r, at, re), interp(r, at, im));
            eq[idx(r, c, C)] = y[idx(r, c, C)] / (h + 1e-20);
            const double a = std::abs(h);
            weight[idx(r, c, C)] = a * a;
        }
    }
    // The noise: power-weighted distance of every data cell to its nearest point.
    std::vector<double> err;
    for (std::size_t i = 0; i < eq.size(); ++i) {
        if (pilot[i] || marker[i]) continue;
        double best = HUGE_VAL;
        std::size_t bestAt = 0;
        for (std::size_t p = 0; p < points.size(); ++p) {
            const double d = std::abs(eq[i] - points[p]);
            if (d < best) best = d, bestAt = p;
        }
        const double d = std::abs(eq[i] - points[bestAt]);
        err.push_back(weight[i] * (d * d));
    }
    const double noise = mean(err) + 1e-12;
    std::vector<double> received;
    shown.clear();
    for (int c = 0; c < C; ++c)
        for (int r = 0; r < rows; ++r) {
            const std::size_t i = idx(r, c, C);
            if (pilot[i] || marker[i]) continue;
            shown.push_back(eq[i]);
            double dist[32];
            for (std::size_t p = 0; p < points.size(); ++p) {
                const double d = std::abs(eq[i] - points[p]);
                dist[p] = d * d * (weight[i] / noise);
            }
            for (int b = 0; b < bps; ++b) {
                double one = HUGE_VAL, zero = HUGE_VAL;
                for (std::size_t p = 0; p < points.size(); ++p) {
                    if ((p >> (bps - 1 - b)) & 1) one = std::min(one, dist[p]);
                    else zero = std::min(zero, dist[p]);
                }
                received.push_back(zero - one);
            }
        }
    const std::size_t n = static_cast<std::size_t>(level.n), usable = std::min(n, received.size());
    if (static_cast<long>(usable) < level.n - 8) return false;
    std::vector<double> coded(n, 0.0);
    for (std::size_t i = 0; i < usable; ++i) coded[static_cast<std::size_t>(level.channel[i])] = received[i];
    return detail::frameFrom(turboDecode(coded, level), level, white, frame);
}

// ---- differential PSK cells ---------------------------------------------------------

// ofdm_soft: plain differential demodulation, one soft value per coded bit,
// subcarrier by subcarrier.  shown gets the steps demodulated.
std::vector<double> ofdmSoft(const Cells& cells, const Level& level, const Cd& turn, std::vector<Cd>& shown) {
    const int rows = level.row.symbols - 1, C = level.row.carriers, steps = rows - 1;
    const std::vector<bool> marker = stepMarkers(level);
    std::vector<double> out;
    shown.clear();
    std::vector<Cd> zc;
    for (int c = 0; c < C; ++c) {
        zc.clear();
        for (int t = 0; t < steps; ++t)
            if (!marker[idx(t, c, C)]) zc.push_back(cells[idx(t + 1, c, C)] * std::conj(cells[idx(t, c, C)]) * std::conj(turn));
        std::vector<double> mag(zc.size());
        for (std::size_t i = 0; i < zc.size(); ++i) mag[i] = std::abs(zc[i]);
        const double scale = mean(mag) + 1e-20;
        for (std::size_t i = 0; i < zc.size(); ++i) {
            const Cd v = zc[i] / scale;
            detail::pskSoft(v, level.row.bps, out);
            shown.push_back(v);
        }
    }
    return out;
}

bool decodePlain(const Cells& cells, const Level& level, const std::vector<std::uint8_t>& white, const Cd& turn,
                 std::vector<std::uint8_t>& frame, std::vector<Cd>& shown) {
    const std::vector<double> received = ofdmSoft(cells, level, turn, shown);
    if (static_cast<long>(received.size()) < level.n - 4) return false;
    const std::size_t n = static_cast<std::size_t>(level.n), usable = std::min(n, received.size());
    std::vector<double> coded(n, 0.0);
    for (std::size_t i = 0; i < usable; ++i) coded[static_cast<std::size_t>(level.channel[i])] = received[i];
    return detail::frameFrom(turboDecode(coded, level), level, white, frame);
}

// trellis_demod: forward-backward demodulation of differential PSK on the
// grid.  The unknown phase of each subcarrier is carried as a quantised
// state (32 or 64 levels) that may wander one level per symbol, so every
// cell is judged against the whole run of its subcarrier, not only its
// predecessor.  Signal strength and noise are estimated over 9 x 3 blocks
// of the grid, because over a whole fading burst the strength is not
// constant.  `prior` (may be empty) holds beliefs about the coded bits from
// the decoder, in this function's output order; the output then excludes
// each bit's own prior, so the two can be exchanged repeatedly.  Returns
// one soft value per coded bit, subcarrier by subcarrier.
std::vector<double> trellisDemod(const Cells& cells, const Level& level, const Cd& turn, const std::vector<double>& prior,
                                 double leak = 0.06, int blockRows = 9, int blockCols = 3) {
    const int bps = level.row.bps, Q = 1 << bps, L = Q <= 4 ? 32 : 64, stride = L / Q;
    const int R = level.row.symbols - 1, C = level.row.carriers, S = R - 1;
    const Cells y = untuned(cells, R, C, turn);
    std::vector<double> power(y.size()), power2(y.size());
    for (std::size_t i = 0; i < y.size(); ++i) {
        const double a = std::abs(y[i]);
        power[i] = a * a;
        power2[i] = power[i] * power[i];
    }
    const std::vector<double> m2 = blockMean(power, R, C, blockRows, blockCols), m4 = blockMean(power2, R, C, blockRows, blockCols);
    const double meanPower = mean(power);
    std::vector<double> excess(y.size());
    for (std::size_t i = 0; i < y.size(); ++i) {
        const double gain = std::sqrt(std::max(2 * m2[i] * m2[i] - m4[i], 0.0));
        excess[i] = std::max(m2[i] - gain, 0.0);
    }
    const double noise = std::max(median(excess), 1e-6 * meanPower);
    // like(r, c, l): how well cell (r, c) fits phase state l.
    std::vector<Cd> theta(static_cast<std::size_t>(L));
    for (int l = 0; l < L; ++l) theta[static_cast<std::size_t>(l)] = std::polar(1.0, -2 * kPi * l / L);
    const std::size_t RC = static_cast<std::size_t>(R) * static_cast<std::size_t>(C), LL = static_cast<std::size_t>(L);
    std::vector<double> like(RC * LL);
    for (std::size_t i = 0; i < RC; ++i) {
        const double amplitude = std::sqrt(std::max(m2[i] - noise, 0.0) + 1e-9 * meanPower);
        const double w = 2.0 * amplitude / noise;
        for (std::size_t l = 0; l < LL; ++l) like[i * LL + l] = w * (y[i].real() * theta[l].real() - y[i].imag() * theta[l].imag());
    }
    // The phase step (in 1/Q turns) of each bit pattern, and back.
    const std::vector<Cd>& points = pskPoints(bps);
    std::vector<int> turnOf(static_cast<std::size_t>(Q)), patternOf(static_cast<std::size_t>(Q));
    for (int v = 0; v < Q; ++v) {
        int k = static_cast<int>(std::nearbyint(std::arg(points[static_cast<std::size_t>(v)]) / (2 * kPi / Q)));
        k = ((k % Q) + Q) % Q;
        turnOf[static_cast<std::size_t>(v)] = k;
        patternOf[static_cast<std::size_t>(k)] = v;
    }
    const std::vector<bool> marker = stepMarkers(level);
    const std::size_t SC = static_cast<std::size_t>(S) * static_cast<std::size_t>(C), QQ = static_cast<std::size_t>(Q), BB = static_cast<std::size_t>(bps);
    std::vector<double> stepPrior(SC * QQ, 0.0), bitPrior(SC * BB, 0.0);
    if (!prior.empty()) {
        std::size_t at = 0;
        for (int c = 0; c < C; ++c)
            for (int t = 0; t < S; ++t) {
                if (marker[idx(t, c, C)]) continue;
                for (int b = 0; b < bps; ++b, ++at) bitPrior[idx(t, c, C) * BB + static_cast<std::size_t>(b)] = at < prior.size() ? prior[at] : 0.0;
            }
        for (std::size_t i = 0; i < SC; ++i) {
            double byPattern[8];
            for (int v = 0; v < Q; ++v) {
                double s = 0;
                for (int b = 0; b < bps; ++b) s += bitPrior[i * BB + static_cast<std::size_t>(b)] * static_cast<double>((v >> (bps - 1 - b)) & 1);
                byPattern[v] = s;
            }
            double top = -HUGE_VAL;
            for (int k = 0; k < Q; ++k) top = std::max(top, byPattern[patternOf[static_cast<std::size_t>(k)]]);
            for (int k = 0; k < Q; ++k) stepPrior[i * QQ + static_cast<std::size_t>(k)] = byPattern[patternOf[static_cast<std::size_t>(k)]] - top;
        }
    }
    const double stay = std::log(1 - 2 * leak), move = std::log(leak);

    // The phase may drift one level either way between symbols.
    auto wander = [&](const double* a, double* out) {
        for (int l = 0; l < L; ++l) {
            const double v[3] = {a[l] + stay, a[(l - 1 + L) % L] + move, a[(l + 1) % L] + move};
            out[l] = logSumExp(v, 3);
        }
    };
    // Across a data step: the state moves by the step's phase, weighted by its prior.
    auto overSteps = [&](const double* a, const double* sp, int sign, double* out) {
        for (int l = 0; l < L; ++l) {
            double v[8];
            for (int k = 0; k < Q; ++k) v[k] = a[((l - sign * k * stride) % L + L) % L] + sp[k];
            out[l] = logSumExp(v, QQ);
        }
    };
    auto normalise = [&](double* a) {
        double top = -HUGE_VAL;
        for (int l = 0; l < L; ++l) top = std::max(top, a[l]);
        for (int l = 0; l < L; ++l) a[l] -= top;
    };
    std::vector<double> alpha(RC * LL, 0.0), beta(RC * LL, 0.0), ahead(RC * LL, 0.0), moved(LL), drift(LL), sum(LL);
    for (std::size_t i = 0; i < static_cast<std::size_t>(C) * LL; ++i) alpha[i] = like[i];
    for (int t = 1; t < R; ++t)
        for (int c = 0; c < C; ++c) {
            const double* prev = &alpha[idx(t - 1, c, C) * LL];
            if (marker[idx(t - 1, c, C)]) std::copy(prev, prev + L, moved.begin());
            else overSteps(prev, &stepPrior[idx(t - 1, c, C) * QQ], 1, &moved[0]);
            wander(&moved[0], &drift[0]);
            double* a = &alpha[idx(t, c, C) * LL];
            const double* lk = &like[idx(t, c, C) * LL];
            for (int l = 0; l < L; ++l) a[l] = lk[l] + drift[static_cast<std::size_t>(l)];
            normalise(a);
        }
    for (int t = R - 1; t > 0; --t)
        for (int c = 0; c < C; ++c) {
            const double* lk = &like[idx(t, c, C) * LL];
            const double* bt = &beta[idx(t, c, C) * LL];
            for (int l = 0; l < L; ++l) sum[static_cast<std::size_t>(l)] = lk[l] + bt[l];
            double* ah = &ahead[idx(t, c, C) * LL];
            wander(&sum[0], ah);
            double* b = &beta[idx(t - 1, c, C) * LL];
            if (marker[idx(t - 1, c, C)]) std::copy(ah, ah + L, b);
            else overSteps(ah, &stepPrior[idx(t - 1, c, C) * QQ], -1, b);
            normalise(b);
        }
    // Each step's phase change: the state before it against the state after.
    std::vector<double> soft(SC * BB);
    for (int t = 0; t < S; ++t)
        for (int c = 0; c < C; ++c) {
            const double* a = &alpha[idx(t, c, C) * LL];
            const double* ah = &ahead[idx(t + 1, c, C) * LL];
            const std::size_t i = idx(t, c, C);
            double post[8];
            for (int k = 0; k < Q; ++k) {
                for (int l = 0; l < L; ++l) sum[static_cast<std::size_t>(l)] = a[l] + ah[(l + k * stride) % L];
                post[k] = logSumExp(&sum[0], LL) + stepPrior[i * QQ + static_cast<std::size_t>(k)];
            }
            for (int b = 0; b < bps; ++b) {
                double one[4], zero[4];
                std::size_t no = 0, nz = 0;
                for (int v = 0; v < Q; ++v) {
                    const double p = post[turnOf[static_cast<std::size_t>(v)]];
                    if ((v >> (bps - 1 - b)) & 1) one[no++] = p;
                    else zero[nz++] = p;
                }
                soft[i * BB + static_cast<std::size_t>(b)] = logSumExp(one, no) - logSumExp(zero, nz) - bitPrior[i * BB + static_cast<std::size_t>(b)];
            }
        }
    std::vector<double> out;
    out.reserve(SC * BB);
    for (int c = 0; c < C; ++c)
        for (int t = 0; t < S; ++t)
            if (!marker[idx(t, c, C)])
                for (int b = 0; b < bps; ++b) out.push_back(soft[idx(t, c, C) * BB + static_cast<std::size_t>(b)]);
    return out;
}

// ofdm_decode_improved: the trellis demodulator, then up to `exchanges`
// rounds in which the decoder's beliefs go back to it.  how says what it
// took: "trellis" or "trellis + n exchange(s)".
bool decodeImproved(const Cells& cells, const Level& level, const std::vector<std::uint8_t>& white, const Cd& turn,
                    int exchanges, std::vector<std::uint8_t>& frame, std::string& how, double strength = 0.35) {
    std::vector<double> prior;
    const std::size_t n = static_cast<std::size_t>(level.n);
    for (int round = 0; round <= exchanges; ++round) {
        const std::vector<double> received = trellisDemod(cells, level, turn, prior);
        const std::size_t usable = std::min(n, received.size());
        std::vector<double> coded(n, 0.0), belief;
        for (std::size_t i = 0; i < usable; ++i) coded[static_cast<std::size_t>(level.channel[i])] = received[i];
        const std::vector<std::uint8_t> bits = turboDecode(coded, level, 8, belief);
        if (detail::frameFrom(bits, level, white, frame)) {
            how = round == 0 ? "trellis" : "trellis + " + std::to_string(round) + (round > 1 ? " exchanges" : " exchange");
            return true;
        }
        prior.assign(received.size(), 0.0);
        for (std::size_t i = 0; i < usable; ++i) prior[i] = strength * belief[static_cast<std::size_t>(level.channel[i])];
    }
    return false;
}

}  // namespace

// ---- tables ---------------------------------------------------------------------

std::shared_ptr<const PhaseTable> ofdmPhasors(std::uint32_t whiteState) {
    std::lock_guard<std::mutex> lock(gPhaseMutex);
    std::map<std::uint32_t, std::shared_ptr<const PhaseTable> >::const_iterator it = gPhaseCache.find(whiteState);
    if (it != gPhaseCache.end()) return it->second;
    std::shared_ptr<PhaseTable> t(new PhaseTable());
    t->rows = 128;
    t->cols = 469;
    t->value.assign(128 * 469, Cd(0, 0));
    // The original draws a 65,000-value table and takes from it in order:
    // symbols 0-408 of every bin, then 409-468 of every bin.  The values
    // past those 60,032 are never used.
    Rnd rnd;
    rnd.at(whiteState);
    const int blocks[2][2] = {{0, 409}, {409, 469}};
    for (int b = 0; b < 2; ++b)
        for (int bin = 0; bin < 128; ++bin)
            for (int s = blocks[b][0]; s < blocks[b][1]; ++s)
                t->value[static_cast<std::size_t>(bin * 469 + s)] = std::polar(1.0, 2 * kPi * rnd.draw(129) / 128.0);
    gPhaseCache[whiteState] = t;
    return t;
}

// ---- the grid -----------------------------------------------------------------

void OfdmGrids::prepare(const Audio& x, int first, int count) {
    const std::size_t steps = x.size() >= 1024 ? (x.size() - 1024) / kHop : 0;
    if (!cells_.empty() && steps == steps_ && first >= first_ && first + count <= first_ + width_) return;
    // One pass for the bins of every OFDM level (and those asked for).
    int lo = first, hi = first + count;
    for (int b = 0; b < 3; ++b) {
        const std::vector<Row>& all = rows(kBandwidths[b]);
        for (std::size_t i = 0; i < all.size(); ++i)
            if (all[i].kind == Modulation::Ofdm) lo = std::min(lo, all[i].firstBin), hi = std::max(hi, all[i].firstBin + all[i].carriers);
    }
    if (!cells_.empty()) lo = std::min(lo, first_), hi = std::max(hi, first_ + width_);
    steps_ = steps;
    first_ = lo;
    width_ = hi - lo;
    cells_.assign(steps_ * static_cast<std::size_t>(width_), std::complex<float>(0, 0));
    // Two real windows per complex FFT: z = a + i b gives
    // A[k] = (Z[k] + conj Z[N-k]) / 2 and B[k] = (Z[k] - conj Z[N-k]) / 2i.
    const detail::FastFft plan(1024);
    std::vector<Cd> z(1024);
    for (std::size_t t = 0; t < steps_; t += 2) {
        const bool pair = t + 1 < steps_;
        const float* a = &x[t * kHop];
        const float* b = pair ? &x[(t + 1) * kHop] : 0;
        for (int j = 0; j < 1024; ++j) z[static_cast<std::size_t>(j)] = Cd(a[j], pair ? b[j] : 0.0f);
        plan.transform(z);
        for (int k = lo; k < hi; ++k) {
            const Cd p = z[static_cast<std::size_t>(k)], q = std::conj(z[static_cast<std::size_t>((1024 - k) % 1024)]);
            const Cd va = 0.5 * (p + q), vb(0.5 * (p.imag() - q.imag()), -0.5 * (p.real() - q.real()));
            cells_[t * static_cast<std::size_t>(width_) + static_cast<std::size_t>(k - lo)] =
                std::complex<float>(static_cast<float>(va.real()), static_cast<float>(va.imag()));
            if (pair)
                cells_[(t + 1) * static_cast<std::size_t>(width_) + static_cast<std::size_t>(k - lo)] =
                    std::complex<float>(static_cast<float>(vb.real()), static_cast<float>(vb.imag()));
        }
    }
}

// ---- the receiver -------------------------------------------------------------

std::vector<Frame> findOfdmFrames(OfdmGrids& grids, const Audio& x, const Level& level, const PhaseTable& phasors,
                                  const std::vector<std::uint8_t>& white, OfdmMode mode) {
    std::vector<Frame> frames;
    const Row& row = level.row;
    if (row.kind != Modulation::Ofdm) return frames;
    grids.prepare(x, row.firstBin, row.carriers);
    const int rows = row.symbols - 1, C = row.carriers, first = row.firstBin;
    const long lastL = static_cast<long>(grids.steps()) - static_cast<long>(kStride) * rows;
    if (lastL <= 0) return frames;
    const std::size_t last = static_cast<std::size_t>(lastL);
    // p(r, c): the phase the sender added to cell (r, c).
    std::vector<Cd> p(static_cast<std::size_t>(rows * C));
    for (int r = 0; r < rows; ++r)
        for (int c = 0; c < C; ++c) p[idx(r, c, C)] = phasors(first + c, r);

    // Sync, as for PSK: a marker cell repeats the cell before it.  In QAM
    // levels a marker position that falls on a pilot is a pilot, not a
    // repeated cell.
    std::vector<bool> pilot, qamMarker;
    if (row.qam) qamLayout(level, pilot, qamMarker);
    std::vector<Cd> total(last, Cd(0, 0));
    int count = 0;
    for (int c = 0; c < C; ++c) {
        const std::vector<int>& marks = level.markers[static_cast<std::size_t>(c)];
        for (std::size_t i = 0; i < marks.size(); ++i) {
            const int r = marks[i] - kMarkerShift;
            if (row.qam && pilot[idx(r, c, C)]) continue;
            const Cd pa = p[idx(r, c, C)], pb = p[idx(r - 1, c, C)];
            const std::size_t ra = static_cast<std::size_t>(kStride * r), rb = static_cast<std::size_t>(kStride * (r - 1));
            for (std::size_t t = 0; t < last; ++t) {
                const Cd z = detail::mulConj(detail::mul(grids.at(ra + t, first + c), pa), detail::mul(grids.at(rb + t, first + c), pb));
                total[t] += z / (std::sqrt(z.real() * z.real() + z.imag() * z.imag()) + 1e-20);
            }
            ++count;
        }
    }
    if (count == 0) return frames;
    std::vector<double> quality(last);
    for (std::size_t t = 0; t < last; ++t) quality[t] = std::abs(total[t]) / count;

    const std::vector<std::size_t> peaks = detail::syncPeaks(quality);
    std::vector<long> taken;
    const long apart = static_cast<long>(kStride) * rows / 2;
    Cells cells(static_cast<std::size_t>(rows * C));
    for (std::size_t i = 0; i < peaks.size(); ++i) {
        const std::size_t start = peaks[i];
        bool near = false;
        for (std::size_t j = 0; j < taken.size() && !near; ++j) near = std::labs(static_cast<long>(start) - taken[j]) < apart;
        if (near) continue;
        taken.push_back(static_cast<long>(start));
        const Cd turn = total[start] / (std::abs(total[start]) + 1e-20);
        for (int r = 0; r < rows; ++r)
            for (int c = 0; c < C; ++c) cells[idx(r, c, C)] = grids.at(start + static_cast<std::size_t>(kStride * r), first + c) * p[idx(r, c, C)];
        Frame f;
        std::vector<Cd> shown;
        bool ok;
        f.how = "plain";
        if (row.qam) ok = decodeQam(cells, level, white, turn, f.bytes, shown);
        else ok = decodePlain(cells, level, white, turn, f.bytes, shown);
        if (!ok && mode != OfdmMode::Plain && !row.qam)
            ok = decodeImproved(cells, level, white, turn, mode == OfdmMode::Trellis ? 0 : 4, f.bytes, f.how);
        if (!ok) continue;
        f.when = static_cast<double>(start) * kHop / 48000.0;
        f.offsetHz = std::arg(turn) / (2 * kPi * 1152 / 48000.0);
        f.quality = quality[start];
        f.bandwidth = level.bandwidth;
        f.level = level.number;
        f.span = (row.symbols - 1) * 1152 / 48000.0;
        f.verified = true;
        detail::keepPoints(shown, f.points);
        frames.push_back(f);
    }
    std::sort(frames.begin(), frames.end(), [](const Frame& a, const Frame& b) {
        if (a.when != b.when) return a.when < b.when;
        if (a.offsetHz != b.offsetHz) return a.offsetHz < b.offsetHz;
        return a.quality < b.quality;
    });
    return frames;
}

}  // namespace vara
}  // namespace dec
