// ============================================================================
//  tuiradio-decoders - reusable C++11 decoders for radio text and picture
//  modes (part of TUIRadio, https://github.com/solariun/TUIRadio).
//  SPDX-License-Identifier: GPL-3.0-only
// ----------------------------------------------------------------------------
//  File:   src/decoders/NrRx.cpp
//  Layer:  Library libtuiradio-decoders (internal to the 5G NR decoder)
//
//  How it works
//  ------------
//  1. PSS: 20 ms of samples as overlapping spectra; for every raster point,
//     moved by what the clock may be off, the 1.92 (3.84) MHz around it
//     against the three sequences.  The measure is the share of the energy
//     in its own band that the sequence explains, so strong neighbours do
//     not count.
//  2. Every 20 ms repetition: time from the PSS, offset from its two halves.
//  3. SSS: 336 identities, the channel taken from the PSS.
//  4. The reference signals of the PBCH and the SSS must fit one channel of
//     limited delay far better than those of wrong identities: the check on
//     1 to 3.  The best fit also gives the block index and the phase that
//     every symbol turns by (the transmitter restarts its carrier at every
//     symbol, TS 38.211 5.4, so it depends on the radio frequency).
//  5. MIB: least mean square channel, polar list decoding, CRC-24C.
//  6. SIB1: CORESET#0 where and when the MIB says; the announcement (DCI 1_0
//     for the broadcast identity, CRC-24C), then the data; repetitions are
//     added until the LDPC code's parity and CRC-16 pass.
// ============================================================================
#include "NrRx.h"

#include <algorithm>
#include <cmath>
#include <set>

namespace dec {
namespace nr {

namespace {

const double kPi = 3.14159265358979323846;
const double kEdgeHz = 7.2e6;                 // samples further from the middle are not used
const double kSearchPpm = 15;
const double kLowBandHz = 3e9;                // above: 30 kHz blocks only
const double kMaxCarrierHz = 6e9;
const int kWideFft = 8192, kWideHop = 7168;   // the search's spectra: bins of 1875 Hz
const double kWideBinHz = kRate / kWideFft;
const int kPssFft = 128;                      // samples of a PSS in the search
const int kPeriod = 307200;                   // samples of 20 ms: the SS blocks' period
const int kFrame = kPeriod / 2, kHalfFrame = kFrame / 2;
const int kPieces = 4;                        // of a spectrum's time: one peak from each
const float kPssShare = 0.12f;                // for noise P(share > x) = (1 - x)^126
const float kPssShareRough = 0.08f;           // against the mean energy, before the exact one
const float kEnergyFloor = 0.2f;              // of the mean
// Interpolation half way between samples, scaled to the same noise.
const float kHalfNear = 0.671f, kHalfFar = 0.2237f;
const int kMaxCandidates = 12;                // a subcarrier spacing
const int kSameTime = 24;                     // samples
const double kSameCarriers = 2;
// The three PSS are one cyclic sequence, shifted by 43 of 127: one looks like
// another when moved by 43 or 84 (86 or 41) carriers.
const double kGhostNear = 42, kGhostFar = 85, kGhostWidth = 3;
const float kGhostShare = 0.7f;
const int kTimeReach = 14;                    // samples, around where a PSS is expected
const double kHeard = 8;                      // of what noise alone would give
const int kChannelReach = 4;                  // carriers each side in the PSS's channel
const double kSssMin = 4.0, kSssRatio = 1.25;
const double kFitMin = 0.12, kFitRatio = 1.6;
// Without a MIB (which reads well below 0 dB): LTE's own regular signals fit
// an identity here and there, never this well.
const double kAloneSss = 12, kAloneFit = 0.4, kAloneRatio = 4;
const int kWrongIdentities = 3, kWrongStep = 12 * 29;  // the same PSS and pilot carriers
const int kTurnSteps = 32;
const double kFitSnr = 0.5, kFitSpreadUs = 1.0;
const double kSpreadUs[2] = {0.6, 2.0};       // channel lengths tried
const double kControlSpreadUs = 1.0, kDataSpreadUs = 1.5;
const double kSmootherSnr = 1.0;
const double kNoiseShare = 0.02;              // least noise assumed, of the signal
const int kPolarList = 8;
const int kLdpcIterations = 25;
const double kCoresetMinShare = 0.6;          // of CORESET#0 inside the samples
const int kNoCoreset = 24;                    // k_SSB from here on
const int kChunk = 8;                         // resource blocks smoothed together
const int kTurnTries = 6;                     // each side
const double kTurnStep = 0.05;                // rad a symbol
const int kPilotsFit = 144 + kSyncCarriers;
const double kRasterHz = 100e3;
const double kRasterReach = 1.4;              // x kSearchPpm: how far a point may be
const double kRasterPenalty = 0.03;           // turns: a GSCN is likelier than another point
const double kDistancePenalty = 0.02;         // turns, at the end of the reach
const double kNoPoint = 1;                    // turns
const double kPhaseFits = 0.1;                // turns
const double kAliasFromHz = 2.5e6;            // nearer the middle a receiver's filter leaves no alias
const unsigned kMaxNetworks = 12;

float power(Cf a) { return a.real() * a.real() + a.imag() * a.imag(); }
Cf rotor(double turns) {
    const double a = 2 * kPi * (turns - std::floor(turns));
    return Cf(static_cast<float>(std::cos(a)), static_cast<float>(std::sin(a)));
}
double wrapTurns(double t) { return t - std::floor(t + 0.5); }
double sinc(double x) { return std::fabs(x) < 1e-9 ? 1 : std::sin(kPi * x) / (kPi * x); }

// The inverse of a symmetric positive definite matrix (n x n).
void invert(std::vector<double>& a, int n) {
    for (int j = 0; j < n; ++j) {  // Cholesky, L in the lower half
        double* rj = &a[static_cast<std::size_t>(j) * n];
        double d = rj[j];
        for (int k = 0; k < j; ++k) d -= rj[k] * rj[k];
        d = std::sqrt(d);
        rj[j] = d;
        for (int i = j + 1; i < n; ++i) {
            double* ri = &a[static_cast<std::size_t>(i) * n];
            double v = ri[j];
            for (int k = 0; k < j; ++k) v -= ri[k] * rj[k];
            ri[j] = v / d;
        }
    }
    std::vector<double> t(static_cast<std::size_t>(n) * n, 0.0);  // row c: column c of L's inverse
    for (int c = 0; c < n; ++c) {
        double* x = &t[static_cast<std::size_t>(c) * n];
        x[c] = 1 / a[static_cast<std::size_t>(c) * n + c];
        for (int i = c + 1; i < n; ++i) {
            const double* ri = &a[static_cast<std::size_t>(i) * n];
            double v = 0;
            for (int k = c; k < i; ++k) v -= ri[k] * x[k];
            x[i] = v / ri[i];
        }
    }
    for (int i = 0; i < n; ++i)
        for (int j = i; j < n; ++j) {
            double v = 0;
            for (int k = j; k < n; ++k) v += t[static_cast<std::size_t>(i) * n + k] * t[static_cast<std::size_t>(j) * n + k];
            a[static_cast<std::size_t>(i) * n + j] = a[static_cast<std::size_t>(j) * n + i] = v;
        }
}

// The search's transform: thousands a block, so written for the compiler to
// vectorise (radix 4, real and imaginary parts apart, no reordering).
class QuickFft {
public:
    explicit QuickFft(int n) : n_(n), re_(n), im_(n) {
        for (int m = 1; m < n; m *= n / m >= 4 ? 4 : 2) {
            const int l = n / m >= 4 ? n / m / 4 : 1, w = n / m >= 4 ? 3 : 0;
            for (int j = 0; j < l && w; ++j)
                for (int p = 1; p <= w; ++p) turn_.push_back(rotor(-static_cast<double>(p * j) / (4 * l)));
        }
    }
    void forward(std::vector<float>& re, std::vector<float>& im) {
        float *xr = &re[0], *xi = &im[0], *yr = &re_[0], *yi = &im_[0];
        const Cf* turn = &turn_[0];
        for (int m = 1; m < n_;) {
            if (n_ / m >= 4) {
                const int l = n_ / m / 4;
                for (int j = 0; j < l; ++j, turn += 3) pass(xr + j * m, xi + j * m, yr + 4 * j * m, yi + 4 * j * m, m, l * m, turn);
                m *= 4;
            } else {
                for (int k = 0; k < m; ++k) {
                    const float ar = xr[k], ai = xi[k], br = xr[k + m], bi = xi[k + m];
                    yr[k] = ar + br;
                    yi[k] = ai + bi;
                    yr[k + m] = ar - br;
                    yi[k + m] = ai - bi;
                }
                m *= 2;
            }
            std::swap(xr, yr);
            std::swap(xi, yi);
        }
        if (xr != &re[0]) {
            re.swap(re_);
            im.swap(im_);
        }
    }

private:
    static void pass(const float* xr, const float* xi, float* yr, float* yi, int m, int apart, const Cf* w) {
        const float ur = w[0].real(), ui = w[0].imag(), vr = w[1].real(), vi = w[1].imag(), wr = w[2].real(), wi = w[2].imag();
        for (int k = 0; k < m; ++k) {
            const float ar = xr[k], ai = xi[k], br = xr[k + apart], bi = xi[k + apart];
            const float cr = xr[k + 2 * apart], ci = xi[k + 2 * apart], dr = xr[k + 3 * apart], di = xi[k + 3 * apart];
            const float pr = ar + cr, pi = ai + ci, qr = ar - cr, qi = ai - ci, rr = br + dr, ri = bi + di, sr = bi - di, si = dr - br;
            const float er = qr + sr, ei = qi + si, fr = pr - rr, fi = pi - ri, gr = qr - sr, gi = qi - si;
            yr[k] = pr + rr;
            yi[k] = pi + ri;
            yr[k + m] = er * ur - ei * ui;
            yi[k + m] = er * ui + ei * ur;
            yr[k + 2 * m] = fr * vr - fi * vi;
            yi[k + 2 * m] = fr * vi + fi * vr;
            yr[k + 3 * m] = gr * wr - gi * wi;
            yi[k + 3 * m] = gr * wi + gi * wr;
        }
    }
    int n_;
    std::vector<float> re_, im_;
    std::vector<Cf> turn_;
};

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
    void skip(std::size_t n) {
        if (n > b.size() * 8 - at) ok = false;
        else at += n;
    }
    // The additions of a later release: how many, which, each with its length.
    void skipExtensions() {
        if (take(1)) {  // (more than 64: never)
            ok = false;
            return;
        }
        const unsigned count = take(6) + 1;
        unsigned present = 0;
        for (unsigned i = 0; i < count; ++i) present += take(1);
        for (unsigned i = 0; i < present && ok; ++i) {
            unsigned octets = take(8);
            if (octets & 0x80) {
                if (octets & 0x40) ok = false;  // (fragments: never)
                octets = (octets & 0x3F) << 8 | take(8);
            }
            if (ok) skip(octets * 8u);
        }
    }
    bool digits(int n, std::string& s) {
        s.clear();
        for (int i = 0; i < n; ++i) {
            const unsigned v = take(4);
            if (v > 9) return false;
            s += static_cast<char>('0' + v);
        }
        return ok;
    }
    const std::vector<unsigned char>& b;
    std::size_t at;
    bool ok;
};

// The raster point (TS 38.104 5.4.3.1, or a multiple of 100 kHz) a block
// heard at hz from the tuning is on: among those the clock allows, the one
// whose carrier explains the phase that every symbol turns by.  Returns how
// badly it does (turns; kNoPoint: none in reach).
double rasterPoint(double carrierHz, double hz, double turn, int scsKHz, double& pointHz, int& gscn) {
    const double heard = carrierHz + hz, reach = kSearchPpm * kRasterReach * 1e-6 * carrierHz, symbol = symbolSamples(scsKHz) / kRate;
    double best = kNoPoint;
    const auto consider = [&](double f, int number) {
        const double d = f - heard;
        if (std::fabs(d) > reach) return;
        const double miss = std::fabs(wrapTurns((f - hz) * symbol + turn / (2 * kPi))) + kDistancePenalty * std::fabs(d) / reach + (number ? 0 : kRasterPenalty);
        if (miss >= best) return;
        best = miss;
        pointHz = f;
        gscn = number;
    };
    pointHz = std::floor(heard / kRasterHz + 0.5) * kRasterHz;
    gscn = 0;
    for (double f = std::ceil((heard - reach) / kRasterHz) * kRasterHz; f <= heard + reach; f += kRasterHz) consider(f, 0);
    if (heard < kLowBandHz)
        for (int m = 1; m <= 5; m += 2) {
            const int i = static_cast<int>(std::floor((heard - m * 50e3) / 1.2e6 + 0.5));
            consider(i * 1.2e6 + m * 50e3, 3 * i + (m - 3) / 2);
        }
    else {
        const int i = static_cast<int>(std::floor((heard - kLowBandHz) / 1.44e6 + 0.5));
        consider(kLowBandHz + i * 1.44e6, 7499 + i);
    }
    return best;
}

// Where the cell is; false when it is a strong one from beyond the band,
// folded into it by the sampling: its phase fits its true place only.
bool place(double carrierHz, double hz, double turn, int scsKHz, Cell& cell) {
    const double miss = rasterPoint(carrierHz, hz, turn, scsKHz, cell.ssbHz, cell.gscn);
    cell.offsetHz = carrierHz + hz - cell.ssbHz;
    if (miss < kPhaseFits || std::fabs(hz) < kAliasFromHz) return true;
    double f;
    int gscn;
    return rasterPoint(carrierHz, hz > 0 ? hz - kRate : hz + kRate, turn, scsKHz, f, gscn) > std::min(kPhaseFits, miss / 2) || !gscn;
}

}  // namespace

const double Receiver::kMinSeconds = 0.0215;

const char* sib1StateText(Sib1State s) {
    switch (s) {
        case Sib1State::NotTried: return "no MIB";
        case Sib1State::NotHere: return "no SIB1 on this block";
        case Sib1State::OtherSpacing: return "SIB1 at another subcarrier spacing";
        case Sib1State::Outside: return "SIB1 outside the band received";
        case Sib1State::NotHeard: return "SIB1 not heard";
        case Sib1State::Damaged: return "SIB1 damaged";
        case Sib1State::Read: return "SIB1 read";
    }
    return "";
}

bool parseSib1(const std::vector<unsigned char>& bytes, Sib1& s) {
    s = Sib1();
    Bitstream b(bytes);
    if (b.take(1) != 0 || b.take(1) != 1) return false;  // c1, systemInformationBlockType1
    const bool selection = b.take(1) != 0;
    b.take(10);  // the other optional parts come after what is read
    if (selection) {
        const bool offset = b.take(1) != 0, uplink = b.take(1) != 0, quality = b.take(1) != 0, qualityOffset = b.take(1) != 0;
        s.haveMinLevel = true;
        s.minLevelDbm = 2 * (static_cast<int>(b.take(6)) - 70);
        if (offset) b.take(3);
        if (uplink) b.take(6);
        if (quality) b.take(5);
        if (qualityOffset) b.take(3);
    }
    b.take(2);  // cellAccessRelatedInfo: extended, cellReservedForOtherUse present
    const unsigned entries = b.take(4) + 1;
    if (entries > kMaxNetworks) return false;
    unsigned networks = 0;
    std::string mcc;
    for (unsigned e = 0; e < entries && b.ok; ++e) {
        Access a;
        const bool extended = b.take(1) != 0;
        a.haveArea = b.take(1) != 0;
        const bool ranArea = b.take(1) != 0;
        const unsigned count = b.take(4) + 1;
        networks += count;
        if (networks > kMaxNetworks) return false;
        for (unsigned i = 0; i < count; ++i) {
            Plmn p;
            if (b.take(1) && !b.digits(3, mcc)) return false;
            if (mcc.empty()) return false;
            p.mcc = mcc;
            const int digits = static_cast<int>(b.take(1)) + 2;
            if (!b.digits(digits, p.mnc)) return false;
            a.networks.push_back(p);
            s.networks.push_back(p);
        }
        if (a.haveArea) a.areaCode = static_cast<int>(b.take(24));
        if (ranArea) b.take(8);
        const unsigned high = b.take(4);
        a.cellIdentity = static_cast<unsigned long long>(high) << 32 | b.take(32);
        a.reserved = b.take(1) == 0;
        if (extended) b.skipExtensions();
        s.access.push_back(a);
    }
    return b.ok;
}

Receiver::Receiver() : cancel_(0), fftWide_(kWideFft), fft1024_(1024), fft512_(512), wideBlocks_(0) {
    for (int i = 0; i < 3; ++i) pss(i, pss_[i]);
    for (int c = 0; c < kCellIds; ++c) sss(c, sss_[c]);
}

const dsp::detail::Fft& Receiver::fftFor(int size) const { return size == 512 ? fft512_ : fft1024_; }

const PolarCode& Receiver::polar(int k, int e) {
    std::unique_ptr<PolarCode>& p = polar_[k << 16 | e];
    if (!p) p.reset(new PolarCode(k, e));
    return *p;
}

const Receiver::Smoother& Receiver::smoother(int key, const std::vector<int>& from, const std::vector<int>& count, int carriers, int scsKHz, double spreadUs) {
    const std::map<int, Smoother>::iterator have = smoothers_.find(key);
    if (have != smoothers_.end()) return have->second;
    const int n = static_cast<int>(from.size());
    const double c = 2 * spreadUs * 1e-3 * scsKHz;  // delays spread evenly over +- spreadUs
    std::vector<double> a(static_cast<std::size_t>(n) * n);
    for (int i = 0; i < n; ++i)
        for (int j = 0; j < n; ++j) a[static_cast<std::size_t>(i) * n + j] = sinc(c * (from[i] - from[j])) + (i == j ? 1 / (kSmootherSnr * count[i]) : 0);
    invert(a, n);
    Smoother& s = smoothers_[key];
    s.from = n;
    s.to = carriers;
    s.w.resize(static_cast<std::size_t>(carriers) * n);
    std::vector<double> r(n);
    for (int k = 0; k < carriers; ++k) {
        for (int j = 0; j < n; ++j) r[j] = sinc(c * (k - from[j]));
        for (int i = 0; i < n; ++i) {
            double v = 0;
            for (int j = 0; j < n; ++j) v += r[j] * a[static_cast<std::size_t>(j) * n + i];
            s.w[static_cast<std::size_t>(k) * n + i] = static_cast<float>(v);
        }
    }
    double left = 0;
    for (int i = 0; i < n; ++i)
        for (int j = 0; j < n; ++j) {
            const double v = (i == j ? 1 : 0) - s.w[static_cast<std::size_t>(from[i]) * n + j];
            left += v * v * count[i] / count[j];
        }
    s.residual = static_cast<float>(left / n);
    return s;
}

// ---------------------------------------------------------- the search --

void Receiver::spectra(const Cf* x, std::size_t n) {
    const int most = kPeriod / kWideHop + 1;
    wideBlocks_ = std::min(most, static_cast<int>((n - kWideFft) / kWideHop) + 1);
    // (conjugates, see findPss; and the running sum of the power)
    const std::size_t all = static_cast<std::size_t>(wideBlocks_) * kWideFft;
    wideRe_.resize(all);
    wideIm_.resize(all);
    wideSum_.resize(all + wideBlocks_);
    std::vector<Cf> w(kWideFft);
    for (int b = 0; b < wideBlocks_ && !cancelled(); ++b) {
        const std::size_t row = static_cast<std::size_t>(b) * kWideFft;
        std::copy(x + b * kWideHop, x + b * kWideHop + kWideFft, w.begin());
        fftWide_.forward(&w[0]);
        double sum = 0;
        wideSum_[row + b] = 0;
        for (int k = 0; k < kWideFft; ++k) {
            wideRe_[row + k] = w[k].real();
            wideIm_[row + k] = -w[k].imag();
            wideSum_[row + b + k + 1] = static_cast<float>(sum += power(w[k]));
        }
    }
}

void Receiver::findPss(double carrierHz, int scsKHz, std::vector<Candidate>& out) {
    const int size = kPssFft * scsKHz * 1000 / static_cast<int>(kWideBinHz), ratio = kWideFft / size;  // 1024 or 2048 of the bins
    const int hop = kWideHop / ratio, step = size / kPssFft / 2;                                        // half a subcarrier
    QuickFft fft(size);
    // The points to look at, in steps.
    const double reach = kSearchPpm * 1e-6 * carrierHz, half = kEdgeHz - kBlockCarriers / 2 * scsKHz * 1e3, stepHz = step * kWideBinHz;
    std::set<int> points;
    const auto add = [&](double hz) {
        if (std::fabs(hz) > half) return;
        const int from = static_cast<int>(std::floor((hz - reach) / stepHz + 0.5)), to = static_cast<int>(std::floor((hz + reach) / stepHz + 0.5));
        for (int p = from; p <= to; ++p) points.insert(p);
    };
    for (double f = std::ceil((carrierHz - half) / kRasterHz) * kRasterHz; f <= carrierHz + half; f += kRasterHz) add(f - carrierHz);
    for (int i = static_cast<int>((carrierHz - half) / 1.2e6) - 1; carrierHz < kLowBandHz && i * 1.2e6 <= carrierHz + half; ++i)
        for (int m = 1; m <= 5; m += 2) add(i * 1.2e6 + m * 50e3 - carrierHz);
    for (int i = std::max(0, static_cast<int>((carrierHz - half - kLowBandHz) / 1.44e6)); kLowBandHz + i * 1.44e6 <= carrierHz + half; ++i)
        add(kLowBandHz + i * 1.44e6 - carrierHz);
    // The sequences' spectra.
    std::vector<float> refRe[3], refIm[3];
    const float energy = static_cast<float>(kSyncCarriers) * kPssFft;
    for (int u = 0; u < 3; ++u) {
        refRe[u].assign(size, 0.f);
        refIm[u].assign(size, 0.f);
        for (int i = 0; i < kPssFft; ++i) {
            Cf v;
            for (int k = 0; k < kSyncCarriers; ++k) v += pss_[u][k] * rotor(static_cast<double>((k - kPssFft / 2) * i) / kPssFft);
            refRe[u][i] = v.real();
            refIm[u][i] = v.imag();
        }
        fft.forward(refRe[u], refIm[u]);
    }
    // The spectra are kept as conjugates: a forward transform then gives the
    // conjugates of the samples.
    std::vector<float> bandRe(size), bandIm(size), yr(size), yi(size), zr, zi, sum(size + 1), level(2 * hop);
    std::vector<Candidate> all;
    for (std::set<int>::const_iterator p = points.begin(); p != points.end() && !cancelled(); ++p)
        for (int b = 0; b < wideBlocks_; ++b) {
            // the band, its carrier 0 first; a spectrum's last bin meets its first
            const std::size_t row = static_cast<std::size_t>(b) * kWideFft;
            float mean = 0;
            for (int half = 0; half < 2; ++half) {
                int at = (*p * step - half * size / 2) & (kWideFft - 1);
                float *re = &bandRe[half * size / 2], *im = &bandIm[half * size / 2];
                for (int left = size / 2; left > 0;) {
                    const int run = std::min(left, kWideFft - at);
                    std::copy(&wideRe_[row + at], &wideRe_[row + at] + run, re);
                    std::copy(&wideIm_[row + at], &wideIm_[row + at] + run, im);
                    mean += wideSum_[row + b + at + run] - wideSum_[row + b + at];
                    re += run;
                    im += run;
                    left -= run;
                    at = 0;
                }
            }
            if (!(mean > 0)) continue;
            bool haveEnergy = false;
            const float rough = kPssShareRough * energy * kPssFft * mean, least = kEnergyFloor * kPssFft * mean;
            for (int u = 0; u < 3; ++u) {
                const float *rr = &refRe[u][0], *ri = &refIm[u][0], *br = &bandRe[0], *bi = &bandIm[0];
                float *pr = &yr[0], *pi = &yi[0];
                for (int k = 0; k < size; ++k) {
                    pr[k] = br[k] * rr[k] - bi[k] * ri[k];
                    pi[k] = br[k] * ri[k] + bi[k] * rr[k];
                }
                fft.forward(yr, yi);
                // every half sample: the band is as wide as the rate, so a
                // PSS between two samples would lose 4 dB
                const float *re = &yr[0], *im = &yi[0];
                float* to = &level[0];
                to[0] = re[0] * re[0] + im[0] * im[0];
                to[1] = 0;
                for (int i = 1; i < hop; ++i) {
                    const float hr = kHalfNear * (re[i] + re[i + 1]) - kHalfFar * (re[i - 1] + re[i + 2]);
                    const float hi = kHalfNear * (im[i] + im[i + 1]) - kHalfFar * (im[i - 1] + im[i + 2]);
                    to[2 * i] = re[i] * re[i] + im[i] * im[i];
                    to[2 * i + 1] = hr * hr + hi * hi;
                }
                for (int piece = 0; piece < kPieces; ++piece) {
                    float best = 0;
                    int at = -1, above = 0;
                    for (int i = piece * 2 * hop / kPieces; i < (piece + 1) * 2 * hop / kPieces; ++i) above += level[i] >= rough;
                    if (!above) continue;
                    for (int i = piece * 2 * hop / kPieces; i < (piece + 1) * 2 * hop / kPieces; ++i) {
                        if (level[i] < rough) continue;
                        if (!haveEnergy) {
                            zr = bandRe;
                            zi = bandIm;
                            fft.forward(zr, zi);
                            sum[0] = 0;
                            for (int j = 0; j < size; ++j) sum[j + 1] = sum[j] + zr[j] * zr[j] + zi[j] * zi[j];
                            haveEnergy = true;
                        }
                        const float share = level[i] / (energy * std::max(least, sum[i / 2 + kPssFft] - sum[i / 2]));
                        if (share > best) {
                            best = share;
                            at = i;
                        }
                    }
                    if (best < kPssShare) continue;
                    const Candidate c = {scsKHz, u, static_cast<double>(b * kWideHop + at * ratio / 2), *p * stepHz, best, 0};
                    all.push_back(c);
                }
            }
        }
    std::sort(all.begin(), all.end(), [](const Candidate& a, const Candidate& b) { return a.share > b.share; });
    const double spacing = scsKHz * 1e3;
    std::size_t found = 0;
    for (std::size_t i = 0; i < all.size() && found < static_cast<std::size_t>(kMaxCandidates); ++i) {
        bool drop = false;
        for (std::size_t j = 0; j < out.size() && !drop; ++j) {
            if (out[j].scsKHz != scsKHz || std::fabs(out[j].at - all[i].at) > kSameTime) continue;
            const double d = std::fabs(out[j].hz - all[i].hz);
            drop = out[j].id2 == all[i].id2 ? d <= kSameCarriers * spacing
                                            : all[i].share < kGhostShare * out[j].share && (std::fabs(d - kGhostNear * spacing) <= kGhostWidth * spacing ||
                                                                                            std::fabs(d - kGhostFar * spacing) <= kGhostWidth * spacing);
        }
        if (drop) continue;
        out.push_back(all[i]);
        ++found;
    }
}

// Every repetition of the candidate's SS block: its place from the PSS, the
// offset from the PSS's two halves, then the four symbols' carriers.
void Receiver::takeBlocks(const Cf* x, std::size_t n, Candidate& c, std::vector<Block>& blocks) {
    const int size = usefulSamples(c.scsKHz), symbol = symbolSamples(c.scsKHz);
    std::vector<Cf> time(size, Cf()), ref(size);
    for (int k = 0; k < kSyncCarriers; ++k) time[(k + kSyncFirst - kBlockCarriers / 2 + size) % size] = pss_[c.id2][k];
    fftFor(size).forward(&time[0]);  // (its conjugate is the sequence in time)
    const long long last = static_cast<long long>(n) - size - 1;
    std::vector<double> places;
    for (int pass = 0; pass < 2; ++pass) {
        for (int i = 0; i < size; ++i) ref[i] = time[i] * rotor(-c.hz * i / kRate);
        Cf turn;
        places.clear();
        double from = c.at, firstSure = -1, lastSure = -1;
        int sinceSure = 0, sureSpan = 0;
        for (int r = 0;; ++r) {
            const long long expected = std::llround(from);
            if (expected > last) break;
            double best = -1;
            long long at = expected;
            Cf low, high;
            for (long long t = std::max(0LL, expected - kTimeReach); t <= std::min(last, expected + kTimeReach); ++t) {
                Cf a, b;
                for (int i = 0; i < size / 2; ++i) a += x[t + i] * ref[i];
                for (int i = size / 2; i < size; ++i) b += x[t + i] * ref[i];
                const double v = power(a + b);
                if (v > best) {
                    best = v;
                    at = t;
                    low = a;
                    high = b;
                }
            }
            double level = 0;
            for (int i = 0; i < size; ++i) level += power(x[at + i]);
            // (the share of the whole band's energy: only a guide to whether
            // this repetition was heard at all)
            const bool sure = r == 0 || best > kHeard * level * kSyncCarriers;
            if (sure) {
                turn += high * std::conj(low);
                if (firstSure < 0) firstSure = static_cast<double>(at);
                else sureSpan += sinceSure;
                lastSure = static_cast<double>(at);
                sinceSure = 0;
            }
            places.push_back(sure ? static_cast<double>(at) : from);
            ++sinceSure;
            from = places.back() + kPeriod * (1 + c.drift);
        }
        if (sureSpan > 0) c.drift = std::max(-2e-6 * kSearchPpm, std::min(2e-6 * kSearchPpm, ((lastSure - firstSure) / sureSpan - kPeriod) / kPeriod));
        c.hz += std::arg(turn) / (2 * kPi) / (size / 2.0) * kRate;
        if (!places.empty()) c.at = places[0];
    }
    blocks.clear();
    std::vector<Cf> row;
    for (std::size_t r = 0; r < places.size(); ++r) {
        if (places[r] + 3 * symbol + size > static_cast<double>(n)) break;
        Block b;
        b.at = places[r];
        b.y.reserve(kBlockSymbols * kBlockCarriers);
        for (int l = 0; l < kBlockSymbols; ++l) {
            carriers(x, n, b.at + l * symbol, c.hz, c.scsKHz, kBlockCarriers, row);
            b.y.insert(b.y.end(), row.begin(), row.end());
        }
        blocks.push_back(b);
    }
}

// The `count` carriers around hz of the symbol whose useful part starts at
// `at`; carriers outside the band, and symbols outside the samples, are 0.
// The phase is the one at `at`, whatever hz: only the tuning turns it from
// symbol to symbol.
void Receiver::carriers(const Cf* x, std::size_t n, double at, double hz, int scsKHz, int count, std::vector<Cf>& out) const {
    const int size = usefulSamples(scsKHz), early = (symbolSamples(scsKHz) - size) / 3;
    const long long from = static_cast<long long>(std::floor(at)) - early;
    const double back = at - static_cast<double>(from);
    out.assign(count, Cf());
    if (from < 0 || from + size > static_cast<long long>(n)) return;
    std::vector<Cf> w(size);
    const Cf step = rotor(-hz / kRate);
    Cf o = rotor(hz * back / kRate) * static_cast<float>(1 / std::sqrt(static_cast<double>(size)));
    for (int i = 0; i < size; ++i) {
        w[i] = x[from + i] * o;
        o *= step;
    }
    fftFor(size).forward(&w[0]);
    for (int i = 0; i < count; ++i) {
        const int k = i - count / 2;
        if (std::fabs(hz + k * scsKHz * 1e3) <= kEdgeHz) out[i] = w[(k + size) & (size - 1)] * rotor(k * back / size);
    }
}

bool Receiver::identify(const Candidate& c, const std::vector<Block>& blocks, Cell& cell) const {
    std::vector<Cf> v(kSyncCarriers), score(kCellIds / 3);
    double weight = 0;
    for (std::size_t b = 0; b < blocks.size(); ++b) {
        const Cf* p = &blocks[b].y[kSyncFirst];
        const Cf* s = &blocks[b].y[2 * kBlockCarriers + kSyncFirst];
        double ep = 0, es = 0;
        for (int k = 0; k < kSyncCarriers; ++k) {
            ep += power(p[k]);
            es += power(s[k]);
        }
        if (!(ep > 0 && es > 0)) continue;
        const float scale = static_cast<float>(1 / std::sqrt(ep * es));
        for (int k = 0; k < kSyncCarriers; ++k) {
            Cf h;
            for (int j = std::max(0, k - kChannelReach); j <= std::min(kSyncCarriers - 1, k + kChannelReach); ++j) h += p[j] * pss_[c.id2][j];
            v[k] = s[k] * std::conj(h) * scale;
            weight += power(v[k]);
        }
        for (int a = 0; a < kCellIds / 3; ++a) {
            const std::vector<float>& d = sss_[3 * a + c.id2];
            Cf q;
            for (int k = 0; k < kSyncCarriers; ++k) q += v[k] * d[k];
            score[a] += q;
        }
    }
    if (!(weight > 0)) return false;
    int best = 0;
    for (int a = 1; a < kCellIds / 3; ++a)
        if (power(score[a]) > power(score[best])) best = a;
    cell.id = 3 * best + c.id2;
    cell.syncScore = std::abs(score[best]) / std::sqrt(weight);
    cell.syncNext = 0;
    for (int a = 0; a < kCellIds / 3; ++a)
        if (a != best) cell.syncNext = std::max(cell.syncNext, std::abs(score[a]) / std::sqrt(weight));
    return cell.syncScore >= kSssMin && cell.syncScore >= kSssRatio * cell.syncNext;
}

// The pilots p of a flat enough channel h plus noise: p' (1 - C^-1) p, C the
// pilots' covariance, is large when they fit.  Taken by pairs of symbols, so
// that any phase a symbol can be tried after.
Receiver::Fit Receiver::fit(const std::vector<Block>& blocks, int cell, int scsKHz) {
    std::vector<Re> at, data;
    pbchRes(cell, at, data);
    const std::size_t references = at.size();
    for (int k = 0; k < kSyncCarriers; ++k) {
        const Re e = {2, static_cast<short>(kSyncFirst + k)};
        at.push_back(e);
    }
    const int n = kPilotsFit;
    std::vector<float>& g = likelihood_[scsKHz << 2 | cell % 4];
    if (g.empty()) {
        const double c = 2 * kFitSpreadUs * 1e-3 * scsKHz;
        std::vector<double> a(static_cast<std::size_t>(n) * n);
        for (int i = 0; i < n; ++i)
            for (int j = 0; j < n; ++j) a[static_cast<std::size_t>(i) * n + j] = kFitSnr * sinc(c * (at[i].carrier - at[j].carrier)) + (i == j);
        invert(a, n);
        g.resize(a.size());
        for (int i = 0; i < n; ++i)
            for (int j = 0; j < n; ++j) g[static_cast<std::size_t>(i) * n + j] = static_cast<float>((i == j) - a[static_cast<std::size_t>(i) * n + j]);
    }
    Fit best = {0, 0, 0};
    std::vector<Cf> r;
    std::vector<float> re(n), im(n);
    for (int index = 0; index < kBlockIndexes; ++index) {
        pbchReference(cell, index, r);
        double own = 0, level = 0;
        std::complex<double> cross[2];  // one and two symbols apart
        for (std::size_t b = 0; b < blocks.size(); ++b) {
            for (int i = 0; i < n; ++i) {
                const Cf y = blocks[b].y[at[i].symbol * kBlockCarriers + at[i].carrier];
                const Cf p = i < static_cast<int>(references) ? y * std::conj(r[i]) : y * sss_[cell][i - references];
                re[i] = p.real();
                im[i] = p.imag();
                level += power(p);
            }
            for (int i = 0; i < n; ++i) {
                const float* row = &g[static_cast<std::size_t>(i) * n];
                float a[kBlockSymbols] = {0}, c[kBlockSymbols] = {0};
                for (int j = 0; j < n; ++j) {
                    a[at[j].symbol] += row[j] * re[j];
                    c[at[j].symbol] += row[j] * im[j];
                }
                const int l = at[i].symbol;
                const std::complex<double> p(re[i], -im[i]);
                own += re[i] * a[l] + im[i] * c[l];
                for (int m = 1; m < l; ++m) cross[l - m - 1] += p * std::complex<double>(a[m], c[m]);
            }
        }
        if (!(level > 0)) continue;
        const auto share = [&](double turn) {
            return (own + 2 * (std::polar(1.0, turn) * cross[0]).real() + 2 * (std::polar(1.0, 2 * turn) * cross[1]).real()) / level;
        };
        for (int t = 0; t < kTurnSteps; ++t) {
            const double w = 2 * kPi / kTurnSteps, turn = t * w, v = share(turn);
            if (v <= best.share) continue;
            const double a = share(turn - w), b = share(turn + w), bend = a + b - 2 * v;
            best.share = v;
            best.index = index;
            best.turn = turn + (bend < 0 ? std::max(-0.5, std::min(0.5, 0.5 * (a - b) / bend)) * w : 0);
        }
    }
    return best;
}

bool Receiver::readMib(const std::vector<Block>& blocks, const Fit& f, Cell& cell, std::size_t& which) {
    std::vector<Re> references, data;
    std::vector<Cf> r;
    pbchRes(cell.id, references, data);
    pbchReference(cell.id, f.index, r);
    std::vector<Cf> sum(kBlockCarriers), h(kBlockCarriers), pilots;
    std::vector<int> count(kBlockCarriers), from, counts;
    std::vector<float> soft(kPbchBits), plain(kPbchBits);
    const PolarCode& code = polar(kPbchWord, kPbchBits);
    Bits scrambling[2];
    pbchScrambling(cell.id, f.index % 4, scrambling[0]);
    pbchScrambling(cell.id, f.index, scrambling[1]);
    Cf turns[kBlockSymbols];
    for (int l = 0; l < kBlockSymbols; ++l) turns[l] = rotor(-f.turn * l / (2 * kPi));
    double level = 0, noise = 0;
    for (std::size_t b = 0; b < blocks.size(); ++b) {
        const std::vector<Cf>& y = blocks[b].y;
        std::fill(sum.begin(), sum.end(), Cf());
        std::fill(count.begin(), count.end(), 0);
        for (std::size_t i = 0; i < references.size(); ++i) {
            const Re e = references[i];
            sum[e.carrier] += y[e.symbol * kBlockCarriers + e.carrier] * std::conj(r[i]) * turns[e.symbol];
            ++count[e.carrier];
        }
        for (int k = 0; k < kSyncCarriers; ++k) {
            sum[kSyncFirst + k] += y[2 * kBlockCarriers + kSyncFirst + k] * sss_[cell.id][k] * turns[2];
            ++count[kSyncFirst + k];
        }
        from.clear();
        counts.clear();
        pilots.clear();
        for (int k = 0; k < kBlockCarriers; ++k)
            if (count[k]) {
                from.push_back(k);
                counts.push_back(count[k]);
                pilots.push_back(sum[k] / static_cast<float>(count[k]));
            }
        for (int spread = 0; spread < 2; ++spread) {
            const Smoother& s = smoother(cell.scsKHz << 4 | (cell.id % 4) << 1 | spread, from, counts, kBlockCarriers, cell.scsKHz, kSpreadUs[spread]);
            for (int k = 0; k < kBlockCarriers; ++k) {
                Cf v;
                for (int i = 0; i < s.from; ++i) v += pilots[i] * s.w[static_cast<std::size_t>(k) * s.from + i];
                h[k] = v;
            }
            double left = 0, signal = 0;
            for (int i = 0; i < s.from; ++i) {
                left += power(pilots[i] - h[from[i]]) * counts[i];
                signal += power(h[from[i]]);
            }
            const double nv = std::max(left / s.from / s.residual, kNoiseShare * signal / s.from);
            if (!(nv > 0)) continue;
            if (spread == 0) {
                level += signal / s.from;
                noise += left / s.from / s.residual;
            }
            const float scale = static_cast<float>(2 * std::sqrt(2.0) / nv);
            std::vector<Cf> points(data.size());
            for (std::size_t i = 0; i < data.size(); ++i) {
                const Cf q = h[data[i].carrier], x = y[data[i].symbol * kBlockCarriers + data[i].carrier] * turns[data[i].symbol] * std::conj(q);
                soft[2 * i] = x.real() * scale;
                soft[2 * i + 1] = x.imag() * scale;
                points[i] = x / std::max(power(q), 1e-20f);
            }
            if (cell.haveMib) break;  // (only the level of this one)
            if (cell.points.empty()) cell.points = points;
            for (int form = 0; form < (f.index < 4 ? 1 : 2) && !cell.haveMib; ++form) {
                for (int i = 0; i < kPbchBits; ++i) plain[i] = scrambling[form][i] ? -soft[i] : soft[i];
                std::vector<Bits> words;
                code.decode(plain, kPolarList, words);
                for (std::size_t w = 0; w < words.size() && !cell.haveMib; ++w) {
                    Bits payload;
                    if (!pbchPayload(words[w], cell.id, payload) || !parseMib(payload, cell.mib)) continue;
                    // four blocks a half frame: the index says which half too
                    if (f.index >= 4 && form == 0 && !cell.mib.halfFrame) continue;
                    cell.haveMib = true;
                    cell.blockIndex = form == 0 ? f.index % 4 : f.index;
                    cell.points = points;
                    which = b;
                }
            }
        }
    }
    if (noise > 0 && level > 0) cell.snrDb = 10 * std::log10(level / noise);
    if (!cell.haveMib) cell.blockIndex = f.index;
    return cell.haveMib;
}

bool Receiver::readCell(const Cf* x, std::size_t n, double carrierHz, Candidate c, const std::vector<Cell>& known, Cell& cell) {
    std::vector<Block> blocks;
    takeBlocks(x, n, c, blocks);
    if (blocks.empty()) return false;
    cell.scsKHz = c.scsKHz;
    if (!identify(c, blocks, cell)) return false;
    const Fit f = fit(blocks, cell.id, c.scsKHz);
    cell.coherence = f.share;
    if (f.share < kFitMin) return false;
    for (int w = 1; w <= kWrongIdentities; ++w) cell.coherenceWrong = std::max(cell.coherenceWrong, fit(blocks, (cell.id + w * kWrongStep) % kCellIds, c.scsKHz).share);
    if (f.share < kFitRatio * cell.coherenceWrong) return false;
    if (!place(carrierHz, c.hz, f.turn, c.scsKHz, cell)) return false;
    for (std::size_t i = 0; i < known.size(); ++i)  // (another beam of a cell that is read already)
        if (known[i].id == cell.id && known[i].scsKHz == cell.scsKHz && known[i].haveSib1 && std::fabs(known[i].ssbHz - cell.ssbHz) < kRasterHz) return true;
    std::size_t which = 0;
    if (readMib(blocks, f, cell, which)) {
        readSib1(x, n, carrierHz, blocks[which].at, c, f.turn, cell);
        return true;
    }
    return cell.syncScore >= kAloneSss && f.share >= kAloneFit && f.share >= kAloneRatio * cell.coherenceWrong;
}

// ---------------------------------------------------------------- SIB1 --

// The announcement in one occasion of CORESET#0; y: its symbols' carriers.
bool Receiver::readControl(const std::vector<std::vector<Cf> >& y, const Coreset& set, int slot, int first, double turn, const Cell& cell, Dci& d) {
    static const int kPilots[3] = {1, 5, 9};
    const int width = 6 / set.symbols;  // resource blocks of an element
    std::vector<std::vector<Cf> > ref(set.symbols);
    std::vector<Cf> turns(set.symbols);
    for (int s = 0; s < set.symbols; ++s) {
        controlReference(cell.id, slot, first + s, 3 * set.prb, ref[s]);
        turns[s] = rotor(-turn * s / (2 * kPi));
    }
    std::vector<int> from;
    for (int r = 0; r < width; ++r)
        for (int p = 0; p < 3; ++p) from.push_back(12 * r + kPilots[p]);
    const Smoother& smooth = smoother(1 << 16 | cell.scsKHz << 4 | set.symbols, from, std::vector<int>(from.size(), set.symbols), 12 * width, cell.scsKHz, kControlSpreadUs);
    std::vector<std::vector<Re> > cce;
    controlElements(set, cell.id, cce);
    // Every element: (symbol, carrier) and the matched value of its 54 data
    // carriers; the noise from all of them.
    struct Soft { int order; Cf value; };
    std::vector<std::vector<Soft> > soft(cce.size());
    double left = 0, signal = 0;
    int heard = 0;
    for (std::size_t c = 0; c < cce.size(); ++c) {
        const int start = 12 * cce[c][0].carrier;
        std::vector<Cf> pilots(from.size()), h(12 * width);
        bool whole = true;
        for (std::size_t i = 0; i < from.size(); ++i) {
            const int k = start + from[i];
            for (int s = 0; s < set.symbols; ++s) {
                whole &= power(y[s][k]) > 0;
                pilots[i] += y[s][k] * std::conj(ref[s][k / 4]) * turns[s];
            }
            pilots[i] /= static_cast<float>(set.symbols);
        }
        for (int k = 0; k < 12 * width; ++k)
            for (int i = 0; i < smooth.from; ++i) h[k] += pilots[i] * smooth.w[static_cast<std::size_t>(k) * smooth.from + i];
        if (whole) {
            for (std::size_t i = 0; i < from.size(); ++i) {
                left += power(pilots[i] - h[from[i]]) * set.symbols / from.size();
                signal += power(h[from[i]]) / from.size();
            }
            ++heard;
        }
        for (int s = 0; s < set.symbols; ++s)
            for (int k = 0; k < 12 * width; ++k) {
                if (k % 4 == 1) continue;
                const Soft v = {s * 12 * set.prb + start + k, whole ? y[s][start + k] * turns[s] * std::conj(h[k]) : Cf()};
                soft[c].push_back(v);
            }
    }
    if (!heard) return false;
    const double nv = std::max(left / heard / smooth.residual, kNoiseShare * signal / heard);
    if (!(nv > 0)) return false;
    const float scale = static_cast<float>(2 * std::sqrt(2.0) / nv);
    Bits scrambling;
    gold(static_cast<uint32_t>(cell.id), 108 * static_cast<int>(cce.size()), scrambling);
    const int bits = dciBits(set.prb) + 24;
    for (int level = 16; level >= 4; level /= 2)
        for (int at = 0; at + level <= static_cast<int>(cce.size()); at += level) {
            std::vector<Soft> all;
            for (int c = at; c < at + level; ++c) all.insert(all.end(), soft[c].begin(), soft[c].end());
            std::sort(all.begin(), all.end(), [](const Soft& a, const Soft& b) { return a.order < b.order; });
            std::vector<float> l(2 * all.size());
            std::size_t known = 0;
            for (std::size_t i = 0; i < all.size(); ++i) {
                const float re = all[i].value.real() * scale, im = all[i].value.imag() * scale;
                l[2 * i] = scrambling[2 * i] ? -re : re;
                l[2 * i + 1] = scrambling[2 * i + 1] ? -im : im;
                known += re != 0;
            }
            if (known < all.size() / 2) continue;
            std::vector<Bits> words;
            polar(bits, static_cast<int>(l.size())).decode(l, kPolarList, words);
            for (std::size_t w = 0; w < words.size(); ++w)
                if (parseDci(words[w], set.prb, d) && !d.otherSi) return true;
        }
    return false;
}

// The coded bits of SIB1 in one slot.  hz: CORESET#0's middle.
bool Receiver::readData(const Cf* x, std::size_t n, double slotAt, double hz, double turn, double prefixTurn, int slot, int prb,
                        const Allocation& a, const Cell& cell, std::vector<float>& soft) {
    const int count = static_cast<int>(a.reference.size());
    const auto phase = [&](int l, double t) { return rotor(-t * l / (2 * kPi) - (l >= 7 ? prefixTurn : 0)); };
    std::vector<int> blocks(a.prbs);
    std::sort(blocks.begin(), blocks.end());
    std::vector<std::vector<Cf> > pilots(count);  // every other carrier
    std::vector<Cf> r;
    for (int i = 0; i < count; ++i) {
        const int l = a.reference[i];
        carriers(x, n, slotAt + usefulStart(l, cell.scsKHz), hz, cell.scsKHz, 12 * prb, pilots[i]);
        controlReference(cell.id, slot, l, 6 * prb, r);
        for (int k = 0; k < 6 * prb; ++k) pilots[i][k] = pilots[i][2 * k] * std::conj(r[k]);
    }
    // (those not all inside the samples are left out)
    blocks.erase(std::remove_if(blocks.begin(), blocks.end(), [&](int b) {
        for (int i = 0; i < count; ++i)
            if (!(power(pilots[i][6 * b]) > 0 && power(pilots[i][6 * b + 5]) > 0)) return true;
        return false;
    }), blocks.end());
    // Runs of neighbouring blocks, smoothed each on its own.
    std::vector<Cf> h(12 * prb), best;
    double bestLevel = -1, bestTurn = turn, noise = 1;
    for (int t = count > 1 ? -kTurnTries : 0; t <= (count > 1 ? kTurnTries : 0); ++t) {
        const double tried = turn + t * kTurnStep;
        std::vector<Cf> turns(count);
        for (int i = 0; i < count; ++i) turns[i] = phase(a.reference[i], tried);
        double level = 0, left = 0, elements = 0;
        std::fill(h.begin(), h.end(), Cf());
        for (std::size_t from = 0; from < blocks.size();) {
            std::size_t to = from + 1;
            while (to < blocks.size() && to - from < static_cast<std::size_t>(kChunk) && blocks[to] == blocks[to - 1] + 1) ++to;
            const int width = static_cast<int>(to - from), first = blocks[from];
            from = to;
            std::vector<int> at;
            std::vector<Cf> p(6 * width);
            for (int k = 0; k < 6 * width; ++k) {
                at.push_back(2 * k);
                for (int i = 0; i < count; ++i) {
                    p[k] += pilots[i][6 * first + k] * turns[i] / static_cast<float>(count);
                }
            }
            const Smoother& s = smoother(2 << 16 | cell.scsKHz << 10 | width << 4 | count, at, std::vector<int>(at.size(), count), 12 * width, cell.scsKHz, kDataSpreadUs);
            for (int k = 0; k < 12 * width; ++k)
                for (int i = 0; i < s.from; ++i) h[12 * first + k] += p[i] * s.w[static_cast<std::size_t>(k) * s.from + i];
            for (int i = 0; i < s.from; ++i) {
                level += power(h[12 * first + at[i]]);
                left += power(p[i] - h[12 * first + at[i]]) * count / s.residual;
                elements += 1;
            }
        }
        if (elements <= 0 || level <= bestLevel) continue;
        bestLevel = level;
        bestTurn = tried;
        best = h;
        noise = std::max(left, kNoiseShare * level) / elements;
    }
    if (bestLevel <= 0 || !(noise > 0)) return false;
    const float scale = static_cast<float>(2 * std::sqrt(2.0) / noise);
    std::vector<float> sent;
    sent.reserve(a.codedBits);
    std::vector<Cf> y;
    for (std::size_t i = 0; i < a.data.size(); ++i) {
        const int l = a.data[i];
        carriers(x, n, slotAt + usefulStart(l, cell.scsKHz), hz, cell.scsKHz, 12 * prb, y);
        const Cf w = phase(l, bestTurn) * scale;
        for (std::size_t p = 0; p < a.prbs.size(); ++p)
            for (int k = 12 * a.prbs[p]; k < 12 * a.prbs[p] + 12; ++k) {
                const Cf v = y[k] * w * std::conj(best[k]);
                sent.push_back(v.real());
                sent.push_back(v.imag());
            }
    }
    Bits c;
    gold((kSiRnti << 15) + static_cast<uint32_t>(cell.id), a.codedBits, c);
    soft.resize(sent.size());
    for (std::size_t i = 0; i < sent.size(); ++i) soft[i % 2 * (sent.size() / 2) + i / 2] = c[i] ? -sent[i] : sent[i];
    return true;
}

void Receiver::readSib1(const Cf* x, std::size_t n, double carrierHz, double blockAt, const Candidate& c, double turn, Cell& cell) {
    const Mib& m = cell.mib;
    const int scs = cell.scsKHz, slots = slotsPerFrame(scs);
    Coreset set;
    if (m.kSsb >= kNoCoreset) {
        cell.sib1State = Sib1State::NotHere;
        return;
    }
    if (m.scsCommonKHz != scs || !coresetZero(scs, m.coresetZero, set)) {
        cell.sib1State = Sib1State::OtherSpacing;
        return;
    }
    const double hz = c.hz - (kBlockCarriers / 2 + 12 * set.offset - 6 * set.prb) * scs * 1e3 - m.kSsb * 15e3;
    int inside = 0;
    for (int r = 0; r < set.prb; ++r) inside += std::fabs(hz + (12 * r + 6 - 6 * set.prb) * scs * 1e3) <= kEdgeHz;
    if (inside < kCoresetMinShare * set.prb) {
        cell.sib1State = Sib1State::Outside;
        return;
    }
    cell.sib1State = Sib1State::NotHeard;
    const Occasion o = searchSpaceZero(scs, m.searchSpaceZero, cell.blockIndex, set.symbols);
    const double prefixTurn = scs == 15 ? wrapTurns(-carrierHz * kLongPrefix / kRate) : 0;
    const bool twoPatterns = scs == 30 && carrierHz < kLowBandHz && blockSymbol(cell.blockIndex, false) != blockSymbol(cell.blockIndex, true);
    for (int pattern = 0; pattern < (twoPatterns ? 2 : 1); ++pattern) {
        std::map<int, std::vector<float> > sums;  // by block size
        const int symbol = blockSymbol(cell.blockIndex, pattern == 1);
        // from the start of the frame to the SS block that was read
        const double lead = m.halfFrame * kHalfFrame + symbol / kSlotSymbols * slotSamples(scs) + usefulStart(symbol % kSlotSymbols, scs);
        const int before = static_cast<int>(blockAt / kFrame) + 1;
        for (int f = -before; !cancelled(); ++f) {
            const double frameAt = f * static_cast<double>(kFrame) - lead;
            if (blockAt + frameAt > static_cast<double>(n)) break;
            if (((m.frameNumber + f) % 2 + 2) % 2 != o.oddFrame) continue;
            for (int s = o.slot; s < o.slot + 2; ++s) {
                const int slot = s % slots;
                const double at = blockAt + (frameAt + s * static_cast<double>(slotSamples(scs))) * (1 + c.drift);
                if (at < 0 || at + slotSamples(scs) > static_cast<double>(n)) continue;
                std::vector<std::vector<Cf> > y(set.symbols);
                for (int l = 0; l < set.symbols; ++l) carriers(x, n, at + usefulStart(o.symbol + l, scs), hz, scs, 12 * set.prb, y[l]);
                Dci d;
                Allocation a;
                if (!readControl(y, set, slot, o.symbol, turn, cell, d) || !allocation(d, set.prb, m.dmrsPosition, a)) continue;
                cell.sib1State = Sib1State::Damaged;
                std::vector<float> soft;
                if (!readData(x, n, at, hz, turn, prefixTurn, slot, set.prb, a, cell, soft)) continue;
                const LdpcCode code(a.blockBits);
                std::vector<int> map;
                code.sentMap(static_cast<int>(soft.size()), d.rv, map);
                std::vector<float>& sum = sums[a.blockBits];
                sum.resize(code.circle(), 0.f);
                for (std::size_t i = 0; i < soft.size(); ++i) sum[map[i]] += soft[i];
                Bits block;
                if (!code.decode(sum, kLdpcIterations, block)) continue;
                std::vector<unsigned char> bytes(block.size() / 8);
                for (std::size_t i = 0; i < bytes.size(); ++i) bytes[i] = static_cast<unsigned char>(field(block, 8 * i, 8));
                if (!parseSib1(bytes, cell.sib1)) continue;
                cell.sib1State = Sib1State::Read;
                cell.haveSib1 = true;
                cell.sib1Bytes.swap(bytes);
                return;
            }
        }
    }
}

std::vector<Cell> Receiver::search(const Cf* iq, std::size_t n, double rate, double carrierHz) {
    std::vector<Cell> cells;
    if (!iq || !(std::fabs(rate - kRate) <= 1) || n < kMinSeconds * kRate || !(carrierHz > kEdgeHz && carrierHz < kMaxCarrierHz)) return cells;
    // Without the receiver's own carrier in the middle, nor what is no number.
    work_.assign(iq, iq + n);
    std::complex<double> mean;
    for (std::size_t i = 0; i < n; ++i) {
        if (!std::isfinite(power(work_[i]))) work_[i] = Cf();
        mean += work_[i];
    }
    const Cf middle(mean / static_cast<double>(n));
    for (std::size_t i = 0; i < n; ++i) work_[i] -= middle;
    const Cf* x = &work_[0];
    spectra(x, n);
    std::vector<Candidate> candidates;
    if (carrierHz - kEdgeHz < kLowBandHz) findPss(carrierHz, 15, candidates);
    findPss(carrierHz, 30, candidates);
    std::sort(candidates.begin(), candidates.end(), [](const Candidate& a, const Candidate& b) { return a.share > b.share; });
    for (std::size_t i = 0; i < candidates.size() && !cancelled(); ++i) {
        Cell c;
        if (!readCell(x, n, carrierHz, candidates[i], cells, c)) continue;
        std::size_t j = 0;
        while (j < cells.size() && !(cells[j].id == c.id && cells[j].scsKHz == c.scsKHz && std::fabs(cells[j].ssbHz - c.ssbHz) < kRasterHz)) ++j;
        if (j == cells.size()) {
            cells.push_back(c);
            continue;
        }
        ++cells[j].blocks;
        if (c.haveSib1 + c.haveMib > cells[j].haveSib1 + cells[j].haveMib) {
            c.blocks = cells[j].blocks;
            cells[j] = c;
        }
    }
    return cells;
}

}  // namespace nr
}  // namespace dec
