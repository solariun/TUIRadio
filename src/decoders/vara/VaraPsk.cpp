// ============================================================================
//  TUIRadio - a terminal software-defined radio receiver, in C++11.
//  SPDX-License-Identifier: GPL-3.0-or-later
// ----------------------------------------------------------------------------
//  File:   src/decoders/vara/VaraPsk.cpp
//  Layer:  Decoders (VARA HF)
//
//  What this file does
//  -------------------
//  The PSK receiver of VaraPsk.h: phase table, pulse shapes, the audio's
//  spectrum and basebands, sync search and demodulation; and the few
//  helpers the OFDM receiver shares with it.
//
//  How it fits in
//  --------------
//  C++11 port of psk_phasors, pulse, carrier_delays, Spectrum,
//  psk_receive and psk_decode of vara-by-ear's vara_turbo_decode.py (MIT,
//  github.com/whatthebaud/vara-by-ear).  Two departures, neither changing
//  what is found:
//    - the original keeps every carrier's baseband it has made (several
//      hundred MB for a long recording); here each is made when needed;
//    - the original takes the spectrum in single precision (numpy 2 keeps
//      float32 input in float32); here it is double, so sync qualities
//      agree to about 1e-6, not bit for bit.
// ============================================================================
#include "decoders/vara/VaraPsk.h"

#include <algorithm>
#include <cmath>
#include <map>
#include <mutex>

namespace dec {
namespace vara {

namespace {

const double kPi = 3.14159265358979323846;
const int kMarkerShift = 0;   // a marker position v from the table is frame symbol v
const int kSymbolSamples = 32;  // baseband samples per symbol (3000 Hz / 93.75 baud)

std::mutex gPhaseMutex;
std::map<std::uint32_t, std::shared_ptr<const PhaseTable> > gPhaseCache;

// pulse(span): the matched filter, at 32 samples per symbol.  span 0.5 is a
// raised cosine one symbol wide; 1 and 2 a root-raised-cosine-like pulse
// spanning that many symbols each side.  The removable singularities get
// their limits, as in the original.
std::vector<double> pulse(double span) {
    std::vector<double> h;
    if (span == 0.5) {
        for (int n = -16; n <= 16; ++n) {
            const double x = n / 16.0;
            double v = std::sin(kPi * x) * std::cos(kPi * x) / (kPi * x * (1 - 4 * x * x));
            if (n == 0) v = 1.0;
            if (std::abs(n) == 8) v = 0.5;
            h.push_back(v);
        }
        return h;
    }
    const int reach = static_cast<int>(32 * span);
    for (int n = -reach; n <= reach; ++n) {
        const double x = n / 32.0;
        double v = 4 * x * std::cos(2 * kPi * x) / (kPi * x * (1 - 16 * x * x));
        if (n == 0) v = 4 / kPi;
        if (std::abs(n) == 8)
            v = (1 / std::sqrt(2.0)) * ((1 + 2 / kPi) * std::sin(kPi / 4) + (1 - 2 / kPi) * std::cos(kPi / 4));
        h.push_back(v);
    }
    return h;
}

// carrier_delays: the sample offset of each carrier's symbols in the frame.
std::vector<int> carrierDelays(int count) {
    std::vector<int> d;
    if (count == 3) {
        d.push_back(0), d.push_back(11), d.push_back(21);
        return d;
    }
    for (int c = 0; c < count; ++c) d.push_back(c % 2 ? 16 : 0);
    return d;
}

// scipy.signal.oaconvolve(base, h[::-1].conj(), "same") for a real pulse:
// out[i] = sum_u h[u] base[i - R + u], samples outside the buffer zero.
// Done directly (the pulse is at most 129 taps): one pass per tap over
// contiguous memory, which the compiler vectorises.
void matchedFilter(const std::vector<Cd>& base, const std::vector<double>& h, std::vector<Cd>& out) {
    const long m = static_cast<long>(base.size()), L = static_cast<long>(h.size()), R = (L - 1) / 2;
    out.assign(base.size(), Cd(0, 0));
    if (m == 0) return;
    const double* in = reinterpret_cast<const double*>(&base[0]);  // interleaved re, im
    double* o = reinterpret_cast<double*>(&out[0]);
    for (long u = 0; u < L; ++u) {
        const double w = h[static_cast<std::size_t>(u)];
        const long shift = u - R;                        // out[i] += w * base[i + shift]
        const long lo = std::max(0L, -shift), hi = std::min(m, m - shift);
        for (long i = 2 * lo; i < 2 * hi; ++i) o[i] += w * in[i + 2 * shift];
    }
}

}  // namespace

// ---- tables -------------------------------------------------------------------

std::shared_ptr<const PhaseTable> pskPhasors(std::uint32_t whiteState) {
    std::lock_guard<std::mutex> lock(gPhaseMutex);
    std::map<std::uint32_t, std::shared_ptr<const PhaseTable> >::const_iterator it = gPhaseCache.find(whiteState);
    if (it != gPhaseCache.end()) return it->second;
    std::shared_ptr<PhaseTable> t(new PhaseTable());
    t->rows = 13;
    t->cols = 471;
    t->value.assign(13 * 471, Cd(0, 0));
    Rnd rnd;
    rnd.at(whiteState);
    // Drawn in two blocks of symbols (0-410, 411-470), carrier by carrier.
    const int blocks[2][2] = {{0, 411}, {411, 471}};
    for (int b = 0; b < 2; ++b)
        for (int c = 0; c < 13; ++c)
            for (int s = blocks[b][0]; s < blocks[b][1]; ++s)
                t->value[static_cast<std::size_t>(c * 471 + s)] = std::polar(1.0, 2 * kPi * rnd.draw(129) / 128.0);
    gPhaseCache[whiteState] = t;
    return t;
}

const std::vector<Cd>& pskPoints(int bps) {
    static const std::vector<Cd> one = {Cd(1, 0), Cd(-1, 0)};
    static const std::vector<Cd> two = {Cd(1, 0), Cd(0, 1), Cd(0, -1), Cd(-1, 0)};
    static const std::vector<Cd> three = {Cd(1, 0),         std::polar(1.0, 0.25 * kPi), std::polar(1.0, 0.75 * kPi),
                                          Cd(0, 1),         std::polar(1.0, -0.25 * kPi), Cd(0, -1),
                                          Cd(-1, 0),        std::polar(1.0, -0.75 * kPi)};
    return bps == 1 ? one : bps == 2 ? two : three;
}

// ---- a mixed-radix FFT ------------------------------------------------------------

namespace detail {

// Decimation in time, recursively: a length p*m transform is p transforms
// of length m (every p-th sample) joined by radix-p butterflies.
FastFft::FastFft(std::size_t n) : n_(n) {
    if (n < 2) return;
    std::size_t rest = n, p = 4;
    const std::size_t root = static_cast<std::size_t>(std::floor(std::sqrt(static_cast<double>(n))));
    while (rest > 1) {
        while (rest % p) {
            p = p == 4 ? 2 : p == 2 ? 3 : p + 2;
            if (p > root) p = rest;
        }
        if (p > 257 && p == n) {  // a large prime: Bluestein
            bluestein();
            return;
        }
        if (p > 257 && !big_.count(p)) big_[p] = std::make_shared<FastFft>(p);  // a stage of a large prime radix
        rest /= p;
        factors_.push_back(p);
        factors_.push_back(rest);
    }
    tw_.resize(n);
    for (std::size_t k = 0; k < n; ++k) tw_[k] = std::polar(1.0, -2 * kPi * static_cast<double>(k) / static_cast<double>(n));
    buf_.resize(n);
    scratch_.resize(2 * 257);
}

void FastFft::bluestein() {
    // The inner length: the smallest 2^a 3^b 5^c at least 2n - 1.
    std::size_t L = 2 * n_ - 1;
    for (;; ++L) {
        std::size_t r = L;
        while (r % 2 == 0) r /= 2;
        while (r % 3 == 0) r /= 3;
        while (r % 5 == 0) r /= 5;
        if (r == 1) break;
    }
    inner_ = std::make_shared<FastFft>(L);
    chirp_.resize(n_);
    for (std::size_t k = 0; k < n_; ++k) {
        // k^2 taken mod 2n keeps the angle exact.
        const unsigned long long kk = (static_cast<unsigned long long>(k) * k) % (2ull * n_);
        chirp_[k] = std::polar(1.0, -kPi * static_cast<double>(kk) / static_cast<double>(n_));
    }
    chirpFft_.assign(L, Cd(0, 0));
    chirpFft_[0] = std::conj(chirp_[0]);
    for (std::size_t k = 1; k < n_; ++k) chirpFft_[k] = chirpFft_[L - k] = std::conj(chirp_[k]);
    inner_->transform(chirpFft_);
    work_.assign(L, Cd(0, 0));
}

void FastFft::work(Cd* out, const Cd* in, std::size_t fstride, const std::size_t* f) const {
    const std::size_t p = f[0], m = f[1];
    Cd* const end = out + p * m;
    if (m == 1) {
        for (Cd* o = out; o != end; ++o, in += fstride) *o = *in;
    } else {
        for (Cd* o = out; o != end; o += m, in += fstride) work(o, in, fstride * p, f + 2);
    }
    const Cd* tw = &tw_[0];
    if (p == 2) {
        for (std::size_t k = 0; k < m; ++k) {
            const Cd t = mul(out[m + k], tw[k * fstride]);
            out[m + k] = out[k] - t;
            out[k] += t;
        }
    } else if (p == 4) {
        for (std::size_t k = 0; k < m; ++k) {
            Cd* F = out + k;
            const Cd s0 = mul(F[m], tw[k * fstride]), s1 = mul(F[2 * m], tw[2 * k * fstride]), s2 = mul(F[3 * m], tw[3 * k * fstride]);
            const Cd s5 = F[0] - s1, s3 = s0 + s2, s4 = s0 - s2;
            const Cd f0 = F[0] + s1;
            F[2 * m] = f0 - s3;
            F[0] = f0 + s3;
            F[m] = Cd(s5.real() + s4.imag(), s5.imag() - s4.real());
            F[3 * m] = Cd(s5.real() - s4.imag(), s5.imag() + s4.real());
        }
    } else if (p == 3) {
        const double e = tw[fstride * m].imag();  // sin(-2 pi / 3)
        for (std::size_t k = 0; k < m; ++k) {
            Cd* F = out + k;
            const Cd s1 = mul(F[m], tw[k * fstride]), s2 = mul(F[2 * m], tw[2 * k * fstride]);
            const Cd s3 = s1 + s2, s0 = (s1 - s2) * e;
            const Cd mid = F[0] - s3 * 0.5;
            F[0] += s3;
            F[2 * m] = Cd(mid.real() + s0.imag(), mid.imag() - s0.real());
            F[m] = Cd(mid.real() - s0.imag(), mid.imag() + s0.real());
        }
    } else if (p > 257) {
        // A large prime radix: the stage twiddles, then a p-point
        // transform of its own.
        std::vector<Cd>& a = bigScratch_;
        a.resize(p);
        const FastFft& plan = *big_.find(p)->second;
        for (std::size_t u = 0; u < m; ++u) {
            a[0] = out[u];
            for (std::size_t q = 1; q < p; ++q) a[q] = mul(out[u + q * m], tw[(q * u * fstride) % n_]);
            plan.transform(a);
            for (std::size_t q = 0; q < p; ++q) out[u + q * m] = a[q];
        }
    } else {
        // Any odd radix: the stage twiddles first, then a p-point DFT that
        // pairs q with p - q (cosine and sine parts), a quarter of the
        // multiplications of the plain sum.
        Cd* a = &scratch_[0];
        const std::size_t half = (p - 1) / 2;
        Cd* sum = a + p;        // a[q] + a[p-q], q = 1..half
        Cd* diff = sum + half;  // a[q] - a[p-q]
        for (std::size_t u = 0; u < m; ++u) {
            a[0] = out[u];
            for (std::size_t q = 1; q < p; ++q) a[q] = mul(out[u + q * m], tw[q * u * fstride]);
            Cd dc = a[0];
            for (std::size_t q = 1; q <= half; ++q) {
                sum[q - 1] = a[q] + a[p - q];
                diff[q - 1] = a[q] - a[p - q];
                dc += sum[q - 1];
            }
            out[u] = dc;
            for (std::size_t q1 = 1; q1 <= half; ++q1) {
                // cos and sin of 2 pi q q1 / p are tw[(q q1 mod p) * n / p].
                Cd even = a[0], odd(0, 0);
                std::size_t at = 0;
                for (std::size_t q = 1; q <= half; ++q) {
                    at += q1;
                    if (at >= p) at -= p;
                    const Cd w = tw[at * (n_ / p)];  // e^{-2 pi i q q1 / p}
                    even += sum[q - 1] * w.real();
                    odd += diff[q - 1] * w.imag();
                }
                // odd holds sum (a_q - a_{p-q}) sin(-theta); times i.
                const Cd iodd(-odd.imag(), odd.real());
                out[u + q1 * m] = even + iodd;
                out[u + (p - q1) * m] = even - iodd;
            }
        }
    }
}

void FastFft::transform(std::vector<Cd>& data, bool inverse) const {
    if (n_ < 2) return;
    if (factors_.empty()) {
        // X[k] = c[k] sum_j (x[j] c[j]) conj(c[k - j]): a circular
        // convolution at the inner length.
        const std::size_t L = inner_->size();
        for (std::size_t j = 0; j < n_; ++j) work_[j] = mul(inverse ? std::conj(data[j]) : data[j], chirp_[j]);
        std::fill(work_.begin() + static_cast<long>(n_), work_.end(), Cd(0, 0));
        inner_->transform(work_);
        for (std::size_t j = 0; j < L; ++j) work_[j] = mul(work_[j], chirpFft_[j]);
        inner_->transform(work_, true);
        const double s = inverse ? 1.0 / static_cast<double>(n_) : 1.0;
        for (std::size_t k = 0; k < n_; ++k) {
            const Cd v = mul(work_[k], chirp_[k]);
            data[k] = inverse ? std::conj(v) * s : v;
        }
        return;
    }
    // The inverse as the conjugate of the forward transform of the conjugate.
    if (inverse)
        for (std::size_t i = 0; i < n_; ++i) data[i] = std::conj(data[i]);
    work(&buf_[0], &data[0], 1, &factors_[0]);
    if (inverse) {
        const double s = 1.0 / static_cast<double>(n_);
        for (std::size_t i = 0; i < n_; ++i) data[i] = std::conj(buf_[i]) * s;
    } else {
        std::copy(buf_.begin(), buf_.end(), data.begin());
    }
}

}  // namespace detail

// ---- the spectrum -------------------------------------------------------------

// The spectrum of n = 16 M real samples, without an FFT of length n: the 16
// interleaved sub-sequences x[16 j + r] are transformed at length M (two
// real ones per complex transform), then joined:
//     X[k + M q] = sum_r W_n^{r k} W_16^{r q} Y_r[k].
// Only bins 0..n/2 are kept: the input is real, the rest mirror them.
PskSpectrum::PskSpectrum(const Audio& x) : n_(x.size() / 16 * 16), m_(n_ / 16), plan_(m_) {
    if (m_ == 0) return;
    const std::size_t M = m_;
    std::vector<std::vector<Cd> > packed(8, std::vector<Cd>(M));
    for (std::size_t p = 0; p < 8; ++p) {
        std::vector<Cd>& z = packed[p];
        for (std::size_t j = 0; j < M; ++j) z[j] = Cd(x[16 * j + 2 * p], x[16 * j + 2 * p + 1]);
        plan_.transform(z);
    }
    Cd w16[16];
    for (int i = 0; i < 16; ++i) w16[i] = std::polar(1.0, -2 * kPi * i / 16.0);
    half_.assign(n_ / 2 + 1, Cd(0, 0));
    Cd t[16];
    for (std::size_t k = 0; k < M; ++k) {
        const std::size_t mk = (M - k) % M;
        const Cd step = std::polar(1.0, -2 * kPi * static_cast<double>(k) / static_cast<double>(n_));
        Cd tw(1, 0);
        for (std::size_t p = 0; p < 8; ++p) {
            const Cd a = packed[p][k], b = std::conj(packed[p][mk]);
            const Cd even = 0.5 * (a + b), odd = Cd(0.5 * (a.imag() - b.imag()), -0.5 * (a.real() - b.real()));  // Y_{2p}, Y_{2p+1}
            t[2 * p] = detail::mul(tw, even);
            tw = detail::mul(tw, step);
            t[2 * p + 1] = detail::mul(tw, odd);
            tw = detail::mul(tw, step);
        }
        for (std::size_t q = 0; q <= 8; ++q) {
            const std::size_t at = k + M * q;
            if (at > n_ / 2) break;
            Cd s(0, 0);
            for (std::size_t r = 0; r < 16; ++r) s += detail::mul(t[r], w16[(r * q) % 16]);
            half_[at] = s;
        }
    }
}

Cd PskSpectrum::bin(long k) const {
    const long n = static_cast<long>(n_);
    k %= n;
    if (k < 0) k += n;
    return k <= n / 2 ? half_[static_cast<std::size_t>(k)] : std::conj(half_[static_cast<std::size_t>(n - k)]);
}

void PskSpectrum::baseband(int centerHz, std::vector<Cd>& out) const {
    out.assign(m_, Cd(0, 0));
    if (m_ == 0) return;
    const long m = static_cast<long>(m_), half = m / 2;
    // The bin nearest the carrier (Python's round(): halves to even).
    const long k = static_cast<long>(std::nearbyint(static_cast<double>(static_cast<long long>(centerHz) * static_cast<long long>(n_)) / 48000.0));
    for (long i = 0; i < half; ++i) out[static_cast<std::size_t>(i)] = bin(k + i);                // the carrier and above
    for (long i = 0; i < half; ++i) out[static_cast<std::size_t>(m - half + i)] = bin(k - half + i);  // below it
    plan_.transform(out, true);
    const double scale = static_cast<double>(m_) / static_cast<double>(n_);
    for (std::size_t i = 0; i < m_; ++i) out[i] = 2.0 * out[i] * scale;
}

// ---- shared helpers -------------------------------------------------------------

namespace detail {

std::vector<std::size_t> syncPeaks(const std::vector<double>& quality) {
    std::vector<std::size_t> idx;
    for (std::size_t i = 0; i < quality.size(); ++i)
        if (quality[i] >= 0.5) idx.push_back(i);
    struct Better {
        const std::vector<double>* q;
        bool operator()(std::size_t a, std::size_t b) const { return (*q)[a] > (*q)[b] || ((*q)[a] == (*q)[b] && a < b); }
    } better = {&quality};
    const std::size_t keep = std::min<std::size_t>(idx.size(), 4000);
    std::partial_sort(idx.begin(), idx.begin() + static_cast<long>(keep), idx.end(), better);
    idx.resize(keep);
    return idx;
}

void pskSoft(const Cd& z, int bps, std::vector<double>& out) {
    const std::vector<Cd>& pts = pskPoints(bps);
    double metric[8];
    for (std::size_t p = 0; p < pts.size(); ++p) metric[p] = (z * std::conj(pts[p])).real();
    for (int b = 0; b < bps; ++b) {
        double one = -HUGE_VAL, zero = -HUGE_VAL;
        for (std::size_t p = 0; p < pts.size(); ++p) {
            if ((p >> (bps - 1 - b)) & 1) one = std::max(one, metric[p]);
            else zero = std::max(zero, metric[p]);
        }
        out.push_back(one - zero);
    }
}

bool frameFrom(const std::vector<std::uint8_t>& bits, const Level& level, const std::vector<std::uint8_t>& white,
               std::vector<std::uint8_t>& frame) {
    const std::size_t usable = static_cast<std::size_t>(level.frameBytes) * 8;
    if (bits.size() < usable || white.size() < usable) return false;
    std::vector<std::uint8_t> plain(usable);
    for (std::size_t i = 0; i < usable; ++i) plain[i] = static_cast<std::uint8_t>((bits[i] ^ white[i]) & 1);
    frame = packBits(plain, usable);
    return crcOk(frame);
}

void keepPoints(const std::vector<Cd>& cells, std::vector<std::complex<float> >& out, std::size_t limit) {
    out.clear();
    const std::size_t n = cells.size(), take = std::min(n, limit);
    for (std::size_t i = 0; i < take; ++i) {
        const Cd& c = cells[i * n / take];
        out.push_back(std::complex<float>(static_cast<float>(c.real()), static_cast<float>(c.imag())));
    }
}

}  // namespace detail

// ---- the receiver -------------------------------------------------------------

namespace {

// psk_decode: demodulates the frame starting at baseband sample `start`
// with tuning error `turn` (e^{j angle} per symbol).  True with the frame
// when its checksum holds; cells gets the symbols that were demodulated.
bool decodeAt(const std::vector<std::vector<Cd> >& filtered, const std::vector<int>& delays, const Level& level,
              const PhaseTable& phasors, const std::vector<std::uint8_t>& white, std::size_t start, const Cd& turn,
              std::vector<std::uint8_t>& frame, std::vector<Cd>& cells) {
    const int symbols = level.row.symbols - 1, bps = level.row.bps;
    const std::size_t n = static_cast<std::size_t>(level.n);
    std::vector<double> received;
    received.reserve(n + 64);
    cells.clear();
    std::vector<Cd> d(static_cast<std::size_t>(symbols)), z(static_cast<std::size_t>(symbols - 1));
    for (int c = 0; c < level.row.carriers; ++c) {
        const std::vector<Cd>& y = filtered[static_cast<std::size_t>(c)];
        for (int s = 0; s < symbols; ++s)
            d[static_cast<std::size_t>(s)] = y[start + static_cast<std::size_t>(delays[static_cast<std::size_t>(c)] + kSymbolSamples * s)] * phasors(c, s);
        // The steps into symbols 1 .. symbols-1, tuning removed, scaled to unit mean.
        double mean = 0;
        for (int s = 1; s < symbols; ++s) {
            z[static_cast<std::size_t>(s - 1)] = d[static_cast<std::size_t>(s)] * std::conj(d[static_cast<std::size_t>(s - 1)]) * std::conj(turn);
            mean += std::abs(z[static_cast<std::size_t>(s - 1)]);
        }
        mean /= symbols - 1;
        std::vector<bool> data(static_cast<std::size_t>(symbols - 1), true);
        const std::vector<int>& marks = level.markers[static_cast<std::size_t>(c)];
        for (std::size_t i = 0; i < marks.size(); ++i) data[static_cast<std::size_t>(marks[i] - kMarkerShift - 1)] = false;
        for (int j = 0; j < symbols - 1; ++j) {
            if (!data[static_cast<std::size_t>(j)]) continue;
            const Cd v = z[static_cast<std::size_t>(j)] / (mean + 1e-20);
            detail::pskSoft(v, bps, received);
            cells.push_back(v);
        }
    }
    if (received.size() < n) return false;
    std::vector<double> coded(n, 0.0);
    for (std::size_t i = 0; i < n; ++i) coded[static_cast<std::size_t>(level.channel[i])] = received[i];
    return detail::frameFrom(turboDecode(coded, level), level, white, frame);
}

}  // namespace

std::vector<Frame> findPskFrames(const PskSpectrum& spectrum, const Level& level, const PhaseTable& phasors,
                                 const std::vector<std::uint8_t>& white) {
    std::vector<Frame> frames;
    const Row& row = level.row;
    if (row.kind != Modulation::Psk) return frames;
    const int symbols = row.symbols - 1;
    const std::vector<double> h = pulse(row.span);
    const std::vector<int> delays = carrierDelays(row.carriers);
    // Each carrier at baseband through its matched filter.
    std::vector<std::vector<Cd> > filtered(static_cast<std::size_t>(row.carriers));
    {
        std::vector<Cd> base;
        for (int c = 0; c < row.carriers; ++c) {
            spectrum.baseband(row.freqs[static_cast<std::size_t>(c)], base);
            matchedFilter(base, h, filtered[static_cast<std::size_t>(c)]);
        }
    }
    const long length = static_cast<long>(spectrum.length());
    const long lastL = length - kSymbolSamples * symbols - kSymbolSamples;
    if (lastL <= 0) return frames;
    const std::size_t last = static_cast<std::size_t>(lastL);

    // Sync: at a marker the differential symbol repeats, so after removing
    // the phase table the product with the previous symbol is real and
    // positive.  A tuning error turns all those products by the same angle,
    // so their sum stays coherent and its angle gives the error.  Each
    // marker counts once, whatever its strength: a short burst that lights
    // up one or two markers must not look like a whole frame.
    std::vector<Cd> total(last, Cd(0, 0));
    int count = 0;
    for (int c = 0; c < row.carriers; ++c) {
        const std::vector<Cd>& y = filtered[static_cast<std::size_t>(c)];
        const int d = delays[static_cast<std::size_t>(c)];
        const std::vector<int>& marks = level.markers[static_cast<std::size_t>(c)];
        for (std::size_t i = 0; i < marks.size(); ++i) {
            const int s = marks[i] - kMarkerShift;
            const Cd pa = phasors(c, s), pb = phasors(c, s - 1);
            const Cd* a = &y[static_cast<std::size_t>(d + kSymbolSamples * s)];
            const Cd* b = &y[static_cast<std::size_t>(d + kSymbolSamples * (s - 1))];
            for (std::size_t t = 0; t < last; ++t) {
                const Cd z = detail::mulConj(detail::mul(a[t], pa), detail::mul(b[t], pb));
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
    const long apart = kSymbolSamples * symbols / 2;
    for (std::size_t i = 0; i < peaks.size(); ++i) {
        const std::size_t start = peaks[i];
        bool near = false;
        for (std::size_t j = 0; j < taken.size() && !near; ++j) near = std::labs(static_cast<long>(start) - taken[j]) < apart;
        if (near) continue;
        const Cd turn = total[start] / (std::abs(total[start]) + 1e-20);  // e^{j angle} of the tuning error per symbol
        Frame f;
        std::vector<Cd> cells;
        const bool ok = decodeAt(filtered, delays, level, phasors, white, start, turn, f.bytes, cells);
        taken.push_back(static_cast<long>(start));
        if (!ok) continue;
        f.when = start / 3000.0;
        f.offsetHz = std::arg(turn) / (2 * kPi * kSymbolSamples / 3000.0);
        f.quality = quality[start];
        f.bandwidth = level.bandwidth;
        f.level = level.number;
        f.span = symbols * kSymbolSamples / 3000.0;
        f.verified = true;
        detail::keepPoints(cells, f.points);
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
