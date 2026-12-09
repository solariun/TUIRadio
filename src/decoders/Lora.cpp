// ============================================================================
//  tuiradio-decoders - reusable C++11 decoders for radio text and picture
//  modes (part of TUIRadio, https://github.com/solariun/TUIRadio).
//  SPDX-License-Identifier: GPL-3.0-or-later
// ----------------------------------------------------------------------------
//  File:   src/decoders/Lora.cpp
//  Layer:  Library libtuiradio-decoders
//
//  What this file does
//  -------------------
//  The LoRa receiver (Lora.h): front end per bandwidth (Channel), one
//  detector / demodulator per spreading factor (Detector), packet to text.
//  Coding in LoraCoding.cpp, Meshtastic in LoraMesh.cpp.
//
//  Units: the front end delivers 2 samples per chip ("2x"); a symbol is
//  2N of them (N = 2^SF).  Detector positions are absolute 2x sample
//  indices (doubles when fractional).  Offsets in "bins" are 1/N of the
//  bandwidth (carrier) or chips (timing).
// ============================================================================
#include "Lora.h"

#include <algorithm>
#include <cctype>
#include <cmath>
#include <cstdio>
#include <cstring>

#include "Ax25.h"
#include "LoraInternal.h"
#include "dsp/Fft.h"

namespace dec {

namespace {

typedef std::complex<float> cf;
typedef std::complex<double> cd;
const double kPi = 3.14159265358979323846;
const int kPhases = 64;
const int kNeedPreamble = 4;  // blocks in a row in the same bin
const int kHistorySymbols = 14;

std::string fmt(const char* f, double a) {
    char b[64];
    std::snprintf(b, sizeof b, f, a);
    return b;
}

// ------------------------------------------------------------------------
// Front end: dial -> 0 Hz, low-pass, resample to 2 x bandwidth.
// ------------------------------------------------------------------------
struct Channel {
    double bw, rate, offset, r1, step, t;
    bool ok;
    int d0, k0, taps, renorm;
    bool havePrev;
    cd osc, rot;
    cf up, down, prevUp;
    std::vector<float> bank;
    std::vector<cf> in1;
    std::vector<cf> out;
    long long outBase;

    explicit Channel(double b) : bw(b), rate(0), offset(0), r1(0), step(0), t(0), ok(false), d0(1), k0(0), taps(0),
                                 renorm(0), havePrev(false), outBase(0) {}

    void setup(double r, double off) {
        rate = r;
        offset = off;
        out.clear();
        in1.clear();
        outBase = 0;
        ok = r >= 0.9 * bw && std::fabs(off) + 0.5 * bw <= 0.5 * r + 1;
        if (!ok) return;
        d0 = std::max(1, static_cast<int>(std::floor(r / (4 * bw))));
        r1 = r / d0;
        const double fout = 2 * bw;
        step = r1 / fout;
        // pass to 0.45 BW, stop from 0.75 BW (and below the input's Nyquist)
        double cutoff = 0.6 * bw, tw = 0.3 * bw;
        if (cutoff > 0.45 * r1) cutoff = 0.45 * r1;
        taps = static_cast<int>(std::ceil(3.3 * r1 / tw));
        taps = std::max(8, std::min(256, (taps + 1) & ~1));
        bank.assign(static_cast<std::size_t>(kPhases * taps), 0.f);
        const double fc = cutoff / r1, half = taps / 2.0;
        for (int p = 0; p < kPhases; ++p) {
            const double f = static_cast<double>(p) / kPhases;
            double sum = 0;
            std::vector<double> h(taps);
            for (int j = 0; j < taps; ++j) {
                const double x = f + half - 1 - j;
                const double s = x == 0 ? 2 * fc : std::sin(2 * kPi * fc * x) / (kPi * x);
                const double w = std::fabs(x) >= half ? 0 : 0.54 + 0.46 * std::cos(kPi * x / half);
                h[j] = s * w;
                sum += h[j];
            }
            for (int j = 0; j < taps; ++j) bank[p * taps + j] = static_cast<float>(sum != 0 ? h[j] / sum : 0);
        }
        const double wv = -2 * kPi * off / r;
        rot = cd(std::cos(wv), std::sin(wv));
        osc = cd(1, 0);
        k0 = 0;
        renorm = 0;
        havePrev = false;
        up = down = prevUp = cf();
        t = half;
    }

    long long end() const { return outBase + static_cast<long long>(out.size()); }

    void push(const cf* iq, std::size_t n) {
        if (!ok) return;
        const float norm = 1.0f / static_cast<float>(d0 * d0);
        in1.reserve(in1.size() + n / d0 + 2);
        for (std::size_t i = 0; i < n; ++i) {
            float re = iq[i].real(), im = iq[i].imag();
            if (!(std::fabs(re) < 1e30f)) re = 0;  // NaN / Inf
            if (!(std::fabs(im) < 1e30f)) im = 0;
            const cf y = cf(re, im) * cf(static_cast<float>(osc.real()), static_cast<float>(osc.imag()));
            osc *= rot;
            if (++renorm >= 4096) {
                renorm = 0;
                osc /= std::abs(osc);
            }
            if (d0 == 1) {
                in1.push_back(y);
                continue;
            }
            up += static_cast<float>(k0 + 1) * y;
            down += static_cast<float>(d0 - 1 - k0) * y;
            if (++k0 == d0) {
                if (havePrev) in1.push_back((prevUp + down) * norm);
                prevUp = up;
                havePrev = true;
                up = down = cf();
                k0 = 0;
            }
        }
        const int half = taps / 2;
        const double limit = static_cast<double>(in1.size()) - half - 1;
        while (t < limit) {
            long long m = static_cast<long long>(t);
            int p = static_cast<int>((t - m) * kPhases + 0.5);
            if (p >= kPhases) {
                p = 0;
                ++m;
            }
            const float* h = &bank[p * taps];
            const cf* x = &in1[static_cast<std::size_t>(m - (half - 1))];
            float ar = 0, ai = 0;
            for (int j = 0; j < taps; ++j) {
                ar += h[j] * x[j].real();
                ai += h[j] * x[j].imag();
            }
            out.push_back(cf(ar, ai));
            t += step;
        }
        const long long drop = static_cast<long long>(t) - taps - 2;
        if (drop > 4096) {
            in1.erase(in1.begin(), in1.begin() + drop);
            t -= static_cast<double>(drop);
        }
    }

    // Forget output before `from` (absolute).
    void trim(long long from) {
        const long long d = from - outBase;
        if (d > 65536 && d <= static_cast<long long>(out.size())) {
            out.erase(out.begin(), out.begin() + d);
            outBase += d;
        }
    }
};

inline int wrapBin(int k, int n) {
    k %= n;
    return k < 0 ? k + n : k;
}
inline double wrapHalf(double x, double n) {  // to [-n/2, n/2)
    x = std::fmod(x, n);
    if (x < -n / 2) x += n;
    if (x >= n / 2) x -= n;
    return x;
}

// ------------------------------------------------------------------------
// One spreading factor on one channel.
// ------------------------------------------------------------------------
struct Detector {
    enum State { Detect, Sync, Align, Data };
    int sf, N, syncWord;
    double bw;
    bool ldro;
    Channel* ch;
    State state;
    long long pos;
    std::vector<cf> upRef, w, spec, prev, spec2;
    dsp::detail::Fft fft;
    double thresh;
    // detection
    int count, bin, miss;
    cd phAcc;
    double aBin;
    long long aPos;
    bool haveDown;
    long long downPos;
    double bBin, downPow;
    // packet
    double S, cfo, eps, D;
    int rxSync, nSyms, len, cr, weak;
    bool crc, header;
    std::vector<unsigned> bins;
    double sigAcc, noiseAcc;
    // results
    std::vector<LoraPacket>* sink;
    double dialHz;
    double lastActivity;  // channel output index of the last preamble

    Detector(int s, Channel* c, int sync, std::vector<LoraPacket>* out)
        : sf(s), N(1 << s), syncWord(sync), bw(c->bw), ldro(lora::ldroFor(s, c->bw)), ch(c), state(Detect), pos(0),
          fft(1 << s), count(0), bin(0), miss(0), aBin(0), aPos(0), haveDown(false), downPos(0), bBin(0), downPow(0),
          S(0), cfo(0), eps(0), D(0), rxSync(0), nSyms(0), len(0), cr(1), weak(0), crc(false), header(false), sigAcc(0),
          noiseAcc(0), sink(out), dialHz(0), lastActivity(-1e18) {
        upRef.resize(N);
        for (int n = 0; n < N; ++n) {
            const double ph = kPi * (static_cast<double>(n) * n / N - n);
            upRef[n] = cf(static_cast<float>(std::cos(ph)), static_cast<float>(std::sin(ph)));
        }
        w.resize(N);
        spec.resize(N);
        prev.resize(N);
        spec2.resize(N);
        thresh = std::log(20.0 * N);
    }

    long long needFrom() const {
        const long long h = static_cast<long long>(kHistorySymbols) * 2 * N;
        if (state == Data) return static_cast<long long>(D) - h;
        return pos - h;
    }

    // FFT of block `x` dechirped (down = false: finds up-chirps).
    void dechirp(const cf* x, bool down, std::vector<cf>& out) {
        if (down)
            for (int j = 0; j < N; ++j) out[j] = x[j] * upRef[j];
        else
            for (int j = 0; j < N; ++j) out[j] = x[j] * std::conj(upRef[j]);
        fft.forward(&out[0]);
    }

    static int peak(const std::vector<cf>& s, double& pk, double& mean) {
        int k = 0;
        double best = -1, tot = 0;
        const int n = static_cast<int>(s.size());
        for (int i = 0; i < n; ++i) {
            const double m = std::norm(s[i]);
            tot += m;
            if (m > best) {
                best = m;
                k = i;
            }
        }
        pk = best;
        mean = (tot - best) / (n - 1) + 1e-30;
        return k;
    }

    // Fractional offset of the peak at k (Jacobsen), -0.5..0.5.
    double frac(const std::vector<cf>& s, int k) const {
        const cf a = s[wrapBin(k - 1, N)], b = s[k], c = s[wrapBin(k + 1, N)];
        const cf den = 2.0f * b - a - c;
        if (std::norm(den) <= 0) return 0;
        const double d = std::real((a - c) / den);
        return std::max(-0.5, std::min(0.5, d));
    }

    // Block of N chips starting at 2x position p (fractional), the carrier
    // offset removed.
    void aligned(double p, double cfoBins, cf* dst) const {
        const double base = static_cast<double>(ch->outBase);
        const long long size = static_cast<long long>(ch->out.size());
        const double wv = -2 * kPi * cfoBins / N;
        const cd r(std::cos(wv), std::sin(wv));
        cd rr(1, 0);
        for (int j = 0; j < N; ++j) {
            const double q = p + 2.0 * j - base;
            const long long i0 = static_cast<long long>(std::floor(q));
            const float f = static_cast<float>(q - i0);
            cf v;
            if (i0 >= 1 && i0 + 2 < size) {
                const cf* x = &ch->out[static_cast<std::size_t>(i0 - 1)];
                const float cm = -f * (f - 1) * (f - 2) / 6, c0 = (f + 1) * (f - 1) * (f - 2) / 2,
                            c1 = -(f + 1) * f * (f - 2) / 2, c2 = (f + 1) * f * (f - 1) / 6;
                v = cm * x[0] + c0 * x[1] + c1 * x[2] + c2 * x[3];
            }
            dst[j] = v * cf(static_cast<float>(rr.real()), static_cast<float>(rr.imag()));
            rr *= r;
        }
    }

    // Peak near bin 0 of an aligned block (within ±2), fractional.
    double nearZero(double p, bool down) {
        aligned(p, cfo, &w[0]);
        dechirp(&w[0], down, spec2);
        int k = 0;
        double best = -1;
        for (int d = -2; d <= 2; ++d) {
            const double m = std::norm(spec2[wrapBin(d, N)]);
            if (m > best) {
                best = m;
                k = d;
            }
        }
        return k + frac(spec2, wrapBin(k, N));
    }

    void run() {
        for (;;) {
            const long long end = ch->end();
            if (pos < ch->outBase) pos = ch->outBase + ((ch->outBase - pos) & 1);
            if (state == Detect || state == Sync) {
                if (pos + 2 * N > end) return;
                const cf* x = &ch->out[static_cast<std::size_t>(pos - ch->outBase)];
                for (int j = 0; j < N; ++j) w[j] = x[2 * j];
                step();
                pos += 2 * N;
            } else if (state == Align) {
                if (downPos + 10 * N + 8 > end) return;
                align();
            } else {
                const int i = static_cast<int>(bins.size());
                const double p = D + 2.0 * N * i * (1 - eps);
                if (p + 2 * N + 8 > end) return;
                demod(p);
            }
        }
    }

    void step() {
        dechirp(&w[0], false, spec);
        double pk, mean;
        const int k = peak(spec, pk, mean);
        const bool strong = pk > thresh * mean;
        const int dk = wrapBin(k - bin, N);
        const bool same = strong && count > 0 && (dk == 0 || dk == 1 || dk == N - 1);
        if (state == Detect) {
            if (same) {
                ++count;
                phAcc += cd(spec[k]) * std::conj(cd(prev[k]));
            } else if (strong) {
                count = 1;
                phAcc = cd();
            } else
                count = 0;
            bin = k;
            aBin = k + frac(spec, k);
            aPos = pos;
            spec.swap(prev);
            if (count >= kNeedPreamble) {
                state = Sync;
                miss = 0;
                haveDown = false;
                lastActivity = static_cast<double>(pos);
            }
            return;
        }
        // Sync: the preamble continues, or the down-chirps come
        if (same && !haveDown) {
            ++count;
            phAcc += cd(spec[k]) * std::conj(cd(prev[k]));
            bin = k;
            aBin = k + frac(spec, k);
            aPos = pos;
            spec.swap(prev);
            miss = 0;
            return;
        }
        dechirp(&w[0], true, spec2);
        double pd, md;
        const int kd = peak(spec2, pd, md);
        const bool down = pd > thresh * md && pd > pk;
        if (down && (!haveDown || pd > downPow)) {
            const bool second = haveDown;
            haveDown = true;
            downPos = pos;
            bBin = kd + frac(spec2, kd);
            downPow = pd;
            if (second) state = Align;
        } else if (haveDown) {
            state = Align;
        } else if (++miss > 8) {
            state = Detect;
            count = 0;
        }
    }

    void fail() {
        state = Detect;
        count = 0;
        haveDown = false;
    }

    void align() {
        const double phi = std::abs(phAcc) > 0 ? std::arg(phAcc) / (2 * kPi) : aBin - std::floor(aBin + 0.5);
        double c1 = wrapHalf((aBin + bBin) / 2, N), c2 = wrapHalf(c1 + N / 2.0, N);
        const double c = std::fabs(c1) <= std::fabs(c2) ? c1 : c2;
        cfo = phi + std::floor(c - phi + 0.5);
        double e = std::fmod(aBin - cfo, static_cast<double>(N));
        if (e < 0) e += N;
        // the symbol grid (2x): aPos - 2e + k 2N
        const double g = aPos - 2 * e;
        const double bd = g + 2.0 * N * std::floor((downPos - g) / (2.0 * N) + 1e-9);
        // the first down-chirp: the first aligned symbol from bd - 2N on
        // that dechirps better as a down-chirp than as an up-chirp
        S = -1;
        for (int k = -1; k <= 1 && S < 0; ++k) {
            aligned(bd + 2.0 * N * k, cfo, &w[0]);
            dechirp(&w[0], false, spec);
            dechirp(&w[0], true, spec2);
            double pu, mu, pdn, mdn;
            peak(spec, pu, mu);
            peak(spec2, pdn, mdn);
            if (pdn > pu) S = bd + 2.0 * N * k;
        }
        if (S < 0) {
            fail();
            pos = static_cast<long long>(downPos) + 2 * N;
            return;
        }
        // refine timing and carrier on aligned preamble and down-chirps
        for (int it = 0; it < 2; ++it) {
            const double u = (nearZero(S - 6.0 * N, false) + nearZero(S - 8.0 * N, false)) / 2;
            const double d = (nearZero(S, true) + nearZero(S + 2.0 * N, true)) / 2;
            const double tau = (u - d) / 2;
            S -= 2 * tau;
            cfo += (u + d) / 2;
        }
        // sync word
        int s[2];
        for (int i = 0; i < 2; ++i) {
            aligned(S - 2.0 * N * (2 - i), cfo, &w[0]);
            dechirp(&w[0], false, spec);
            double pk, mean;
            s[i] = peak(spec, pk, mean);
            if (pk < thresh * mean * 0.5) {
                fail();
                pos = static_cast<long long>(downPos) + 2 * N;
                return;
            }
        }
        const int n0 = ((s[0] + 4) / 8) & 15, n1 = ((s[1] + 4) / 8) & 15;
        rxSync = n0 << 4 | n1;
        bool ok = true;
        if (syncWord >= 0) {
            const int e0 = wrapBin(8 * ((syncWord >> 4) & 15), N), e1 = wrapBin(8 * (syncWord & 15), N);
            const int d0 = wrapBin(s[0] - e0, N), d1 = wrapBin(s[1] - e1, N);
            ok = (d0 <= 1 || d0 >= N - 1) && (d1 <= 1 || d1 >= N - 1);
        }
        if (!ok) {
            fail();
            pos = static_cast<long long>(downPos) + 2 * N;
            return;
        }
        const double cfoHz = cfo * bw / N;
        eps = dialHz > 1e6 ? cfoHz / dialHz : 0;
        if (std::fabs(eps) > 1e-4) eps = 0;
        D = S + 4.5 * N;
        bins.clear();
        weak = 0;
        sigAcc = noiseAcc = 0;
        header = false;
        nSyms = 8;
        state = Data;
        lastActivity = S;
    }

    void demod(double p) {
        aligned(p, cfo, &w[0]);
        dechirp(&w[0], false, spec);
        double pk, mean;
        const int k = peak(spec, pk, mean);
        bins.push_back(static_cast<unsigned>(k));
        // the signal gone (or a false start): give up after 8 weak symbols in a row
        weak = pk < thresh * mean ? weak + 1 : 0;
        if (weak >= 8) {
            fail();
            pos = static_cast<long long>(p) & ~1LL;
            return;
        }
        sigAcc += std::max(0.0, pk - mean);
        noiseAcc += mean * N;
        if (static_cast<int>(bins.size()) == 8) {
            if (!decodeHeader()) {
                fail();
                pos = static_cast<long long>(p) & ~1LL;
                return;
            }
        }
        if (static_cast<int>(bins.size()) >= nSyms) {
            finish();
            fail();
            pos = (static_cast<long long>(p) + 2 * N) & ~1LL;
        }
    }

    std::vector<lora::u8> nibbles;

    void block(int at, int cwLen, int sfApp, bool reduced, int crb, bool& bad) {
        unsigned vals[8], cw[12];
        for (int i = 0; i < cwLen; ++i) vals[i] = lora::chirpToValue(bins[at + i], sf, reduced);
        lora::deinterleave(vals, sfApp, cwLen, cw);
        for (int k = 0; k < sfApp; ++k) nibbles.push_back(static_cast<lora::u8>(lora::hammingDecode(cw[k], crb, bad)));
    }

    bool decodeHeader() {
        nibbles.clear();
        bool bad = false;
        block(0, 8, sf - 2, true, 4, bad);
        bool c;
        int l, r;
        if (!lora::parseHeader(&nibbles[0], l, r, c)) return false;
        len = l;
        cr = r;
        crc = c;
        header = true;
        nSyms = 8 + lora::payloadSymbols(len, sf, cr, crc, ldro);
        return true;
    }

    void finish() {
        bool bad = false;
        const int sfApp = ldro ? sf - 2 : sf;
        for (int at = 8; at + 4 + cr <= nSyms; at += 4 + cr) block(at, 4 + cr, sfApp, ldro, cr, bad);
        const std::size_t need = 5 + 2 * static_cast<std::size_t>(len) + (crc ? 4 : 0);
        if (nibbles.size() < need) return;
        LoraPacket pk;
        pk.sf = sf;
        pk.bandwidth = bw;
        pk.codingRate = cr + 4;
        pk.hasCrc = crc;
        pk.syncWord = rxSync;
        pk.offsetHz = cfo * bw / N;
        pk.snrDb = noiseAcc > 0 && sigAcc > 0 ? 10 * std::log10(sigAcc / noiseAcc) : -30;
        pk.payload.resize(len);
        for (int i = 0; i < len; ++i)
            pk.payload[i] = static_cast<lora::u8>((nibbles[5 + 2 * i] | nibbles[6 + 2 * i] << 4) ^ lora::whitening(i));
        if (crc) {
            const std::size_t o = 5 + 2 * static_cast<std::size_t>(len);
            const unsigned got = nibbles[o] | nibbles[o + 1] << 4 | nibbles[o + 2] << 8 | nibbles[o + 3] << 12;
            pk.crcOk = got == lora::payloadCrc(pk.payload.empty() ? 0 : &pk.payload[0], pk.payload.size());
        } else
            pk.crcOk = !bad;
        sink->push_back(pk);
    }
};

}  // namespace

// ------------------------------------------------------------------------
// The decoder.
// ------------------------------------------------------------------------
struct LoraDecoder::Impl {
    std::vector<Channel*> channels;
    std::vector<Detector*> dets;
    std::vector<LoraPacket> fresh;
    lora::MeshState mesh;
    bool dirty;
    double rate, center, dial;
    double samples;  // input samples since reset
    double lastPacketAt;
    unsigned bad;
    double lastSnr;
    Impl() : dirty(true), rate(0), center(0), dial(0), samples(0), lastPacketAt(-1e18), bad(0), lastSnr(0) {}
    ~Impl() { clear(); }
    void clear() {
        for (std::size_t i = 0; i < dets.size(); ++i) delete dets[i];
        for (std::size_t i = 0; i < channels.size(); ++i) delete channels[i];
        dets.clear();
        channels.clear();
    }
};

const std::vector<MeshPreset>& meshPresets() {
    // Meshtastic firmware src/mesh/MeshRadio.h modemPresetToParams (Dec 2026)
    static const MeshPreset k[] = {{"LongFast", 11, 250e3, 5},   {"LongSlow", 12, 125e3, 8},  {"LongModerate", 11, 125e3, 8},
                                   {"LongTurbo", 11, 500e3, 8},  {"MediumSlow", 10, 250e3, 5}, {"MediumFast", 9, 250e3, 5},
                                   {"ShortSlow", 8, 250e3, 5},   {"ShortFast", 7, 250e3, 5},  {"ShortTurbo", 7, 500e3, 5}};
    static const std::vector<MeshPreset> v(k, k + sizeof(k) / sizeof(k[0]));
    return v;
}

static bool sameName(const std::string& a, const char* b) {
    const std::size_t n = std::strlen(b);
    if (a.size() != n) return false;
    for (std::size_t i = 0; i < n; ++i) {
        char x = a[i], y = b[i];
        if (x >= 'A' && x <= 'Z') x = static_cast<char>(x - 'A' + 'a');
        if (y >= 'A' && y <= 'Z') y = static_cast<char>(y - 'A' + 'a');
        if (x != y) return false;
    }
    return true;
}

LoraDecoder::LoraDecoder(Kind kind)
    : kind_(kind), hexInText_(false), count_(0), sf_(0), bw_(125e3), cr_(5), sync_(-1), impl_(new Impl) {
    if (kind_ == Kind::Meshtastic) {
        preset_ = "LongFast";
        sf_ = 11;
        bw_ = 250e3;
        sync_ = 0x2B;
        impl_->mesh.addKey("AQ==");
    }
}

LoraDecoder::~LoraDecoder() { delete impl_; }

void LoraDecoder::reset() {
    impl_->clear();
    impl_->dirty = true;
    impl_->fresh.clear();
    impl_->samples = 0;
    impl_->lastPacketAt = -1e18;
    impl_->bad = 0;
    impl_->lastSnr = 0;
    impl_->mesh.clearNodes();
    count_ = 0;
    text_.clear();
    packets_.clear();
}

void LoraDecoder::process(const float*, std::size_t, double) {}

void LoraDecoder::takeText(std::string& out) {
    out += text_;
    text_.clear();
}

void LoraDecoder::setParams(int sf, double bandwidth, int codingRate, int syncWord) {
    setSpreadingFactor(sf);
    setBandwidth(bandwidth);
    if (codingRate >= 5 && codingRate <= 8) cr_ = codingRate;
    setSyncWord(syncWord);
}

void LoraDecoder::setSpreadingFactor(int sf) {
    if (sf != 0 && (sf < 7 || sf > 12)) return;
    if (sf == sf_) return;
    sf_ = sf;
    impl_->dirty = true;
}

void LoraDecoder::setBandwidth(double hz) {
    if (!(hz >= 7.8e3 && hz <= 500e3)) return;
    if (hz == bw_) return;
    bw_ = hz;
    impl_->dirty = true;
}

void LoraDecoder::setSyncWord(int w) {
    if (w < -1 || w > 255) return;
    if (w == sync_) return;
    sync_ = w;
    impl_->dirty = true;
}

bool LoraDecoder::setMeshPreset(const std::string& name) {
    if (sameName(name, "Auto")) {
        if (preset_ != "Auto") {
            preset_ = "Auto";
            impl_->dirty = true;
        }
        sync_ = 0x2B;
        return true;
    }
    const std::vector<MeshPreset>& v = meshPresets();
    for (std::size_t i = 0; i < v.size(); ++i)
        if (sameName(name, v[i].name)) {
            if (preset_ != v[i].name || sf_ != v[i].sf || bw_ != v[i].bandwidth || sync_ != 0x2B) impl_->dirty = true;
            preset_ = v[i].name;
            sf_ = v[i].sf;
            bw_ = v[i].bandwidth;
            cr_ = v[i].codingRate;
            sync_ = 0x2B;
            return true;
        }
    return false;
}

bool LoraDecoder::addMeshKey(const std::string& base64) { return impl_->mesh.addKey(base64); }
void LoraDecoder::setHome(double lat, double lon) { impl_->mesh.setHome(lat, lon); }
void LoraDecoder::clearHome() { impl_->mesh.clearHome(); }

void LoraDecoder::takePackets(std::vector<LoraPacket>& out) {
    out.insert(out.end(), packets_.begin(), packets_.end());
    packets_.clear();
}

InputSpec LoraDecoder::input(double dialHz) const {
    InputSpec s = inputFor(kind_, dialHz);
    std::string p = preset_;
    for (size_t k = 0; k < p.size(); ++k) p[k] = static_cast<char>(std::tolower(static_cast<unsigned char>(p[k])));
    const double widest = kWidestBandwidth;  // (a value: no odr-use of the constexpr member in C++11)
    const double bw = kind_ == Kind::Meshtastic && p == "auto" ? widest : bw_;
    s.bandwidthHz = bw * 1.5;
    s.rate = bw * 4;
    return s;
}

void LoraDecoder::processIq(const std::complex<float>* iq, std::size_t n, double rate, double centerHz, double dialHz) {
    if (!iq || !n || !(rate >= 1000 && rate <= 1e9) || !std::isfinite(centerHz) || !std::isfinite(dialHz)) return;
    Impl& m = *impl_;
    if (m.dirty || rate != m.rate || centerHz != m.center || dialHz != m.dial) {
        m.clear();
        m.dirty = false;
        m.rate = rate;
        m.center = centerHz;
        m.dial = dialHz;
        // the (bandwidth, sf) pairs to listen to
        std::vector<std::pair<double, int> > want;
        if (kind_ == Kind::Meshtastic && preset_ == "Auto") {
            const std::vector<MeshPreset>& v = meshPresets();
            for (std::size_t i = 0; i < v.size(); ++i) want.push_back(std::make_pair(v[i].bandwidth, v[i].sf));
        } else if (sf_ == 0) {
            for (int s = 7; s <= 12; ++s) want.push_back(std::make_pair(bw_, s));
        } else
            want.push_back(std::make_pair(bw_, sf_));
        std::sort(want.begin(), want.end());
        want.erase(std::unique(want.begin(), want.end()), want.end());
        for (std::size_t i = 0; i < want.size(); ++i) {
            Channel* ch = 0;
            for (std::size_t c = 0; c < m.channels.size(); ++c)
                if (m.channels[c]->bw == want[i].first) ch = m.channels[c];
            if (!ch) {
                ch = new Channel(want[i].first);
                ch->setup(rate, dialHz - centerHz);
                m.channels.push_back(ch);
            }
            Detector* d = new Detector(want[i].second, ch, kind_ == Kind::Meshtastic ? 0x2B : sync_, &m.fresh);
            d->dialHz = dialHz;
            m.dets.push_back(d);
        }
    }
    const std::size_t chunk = 16384;
    for (std::size_t at = 0; at < n; at += chunk) {
        const std::size_t k = std::min(chunk, n - at);
        for (std::size_t c = 0; c < m.channels.size(); ++c) m.channels[c]->push(iq + at, k);
        for (std::size_t d = 0; d < m.dets.size(); ++d) m.dets[d]->run();
        for (std::size_t c = 0; c < m.channels.size(); ++c) {
            long long from = m.channels[c]->end();
            for (std::size_t d = 0; d < m.dets.size(); ++d)
                if (m.dets[d]->ch == m.channels[c]) from = std::min(from, m.dets[d]->needFrom());
            m.channels[c]->trim(from);
        }
        m.samples += static_cast<double>(k);
        for (std::size_t i = 0; i < m.fresh.size(); ++i) emit(m.fresh[i]);
        m.fresh.clear();
    }
}

void LoraDecoder::emit(const LoraPacket& p) {
    Impl& m = *impl_;
    if (packets_.size() < 1000) packets_.push_back(p);
    if (p.hasCrc && !p.crcOk) ++m.bad;
    if (!p.hasCrc || p.crcOk) {
        ++count_;
        m.lastSnr = p.snrDb;
        m.lastPacketAt = m.samples;
    }
    const std::string snr = fmt("SNR %.0f dB", std::floor(p.snrDb + 0.5) + 0.0) + " \xC2\xB7 " + fmt("%+.1f kHz", p.offsetHz / 1000);
    std::string hex;
    for (std::size_t i = 0; i < p.payload.size(); ++i) {
        char b[4];
        std::snprintf(b, sizeof b, "%02x", p.payload[i]);
        if (i) hex += ' ';
        hex += b;
    }
    std::string line;
    if (kind_ == Kind::Meshtastic) {
        if (p.hasCrc && !p.crcOk) return;
        std::string name = "?";
        const std::vector<MeshPreset>& v = meshPresets();
        for (std::size_t i = 0; i < v.size(); ++i)
            if (v[i].sf == p.sf && v[i].bandwidth == p.bandwidth) {
                name = v[i].name;
                break;
            }
        line = "Meshtastic " + name + " \xC2\xB7 " + snr + ": " +
               m.mesh.describe(p.payload.empty() ? 0 : &p.payload[0], p.payload.size());
    } else {
        char head[96];
        std::snprintf(head, sizeof head, "LoRa SF%d/%gk CR4/%d", p.sf, p.bandwidth / 1000, p.codingRate);
        line = head;
        if (sync_ < 0) {
            std::snprintf(head, sizeof head, " sync 0x%02X", p.syncWord & 0xFF);
            line += head;
        }
        if (p.hasCrc && !p.crcOk) {
            line += fmt(" CRC ERROR \xC2\xB7 %.0f B", static_cast<double>(p.payload.size())) + " \xC2\xB7 " + snr;
            if (hexInText_) line += ": " + hex;
            text_ += line + "\n";
            return;
        }
        line += std::string(p.hasCrc ? " crc ok" : " no crc") + fmt(" \xC2\xB7 %.0f B", static_cast<double>(p.payload.size())) +
                " \xC2\xB7 " + snr + ": ";
        const std::string raw(p.payload.begin(), p.payload.end());
        if (raw.size() > 3 && raw[0] == '<' && static_cast<unsigned char>(raw[1]) == 0xFF && raw[2] == 0x01) {
            const std::string tnc2 = safeText(raw.substr(3));
            line += "APRS " + tnc2;
            const std::size_t gt = tnc2.find('>'), colon = tnc2.find(':');
            if (gt != std::string::npos && colon != std::string::npos && gt < colon) {
                const std::string src = tnc2.substr(0, gt);
                std::string dst = tnc2.substr(gt + 1, colon - gt - 1);
                const std::size_t comma = dst.find(',');
                if (comma != std::string::npos) dst = dst.substr(0, comma);
                AprsReport r;
                aprsParse(src, dst, tnc2.substr(colon + 1), r);
                const std::string what = aprsWhat(r), desc = aprsDescribe(r);
                if (!what.empty() || !desc.empty()) line += " \xC2\xB7 " + safeText(what + (desc.empty() ? "" : ": " + desc));
            }
        } else {
            bool printable = !raw.empty();
            for (std::size_t i = 0; i < raw.size() && printable; ++i) {
                const unsigned char c = static_cast<unsigned char>(raw[i]);
                if (c < 0x20 && c != '\t' && c != '\r' && c != '\n') printable = false;
                if (c == 0x7F) printable = false;
            }
            if (printable && safeText(raw) != raw) {
                // invalid UTF-8 or controls other than the line breaks: treat as binary
                const std::string s = safeText(raw);
                printable = s.find("\xEF\xBF\xBD") == std::string::npos;
            }
            line += printable ? safeText(raw) : hex;
            if (printable && hexInText_) line += " [" + hex + "]";
        }
    }
    if (kind_ == Kind::Meshtastic && hexInText_) line += " [" + hex + "]";
    text_ += line + "\n";
}

Status LoraDecoder::status() const {
    const Impl& m = *impl_;
    Status s;
    bool busy = false, heard = false;
    for (std::size_t d = 0; d < m.dets.size(); ++d) {
        const Detector* x = m.dets[d];
        if (x->state != Detector::Detect) busy = true;
        if (x->ch->end() - x->lastActivity < 2 * x->ch->bw * 2) heard = true;
    }
    const bool recent = m.rate > 0 && m.samples - m.lastPacketAt < 3 * m.rate;
    s.locked = busy || recent;
    s.signal = busy || heard || recent;
    s.snrDb = m.lastSnr;
    s.characters = count_;
    if (kind_ == Kind::Meshtastic)
        s.mode = "Meshtastic " + preset_;
    else {
        char b[64];
        if (sf_ == 0)
            std::snprintf(b, sizeof b, "LoRa SF7-12 BW%g", bw_ / 1000);
        else
            std::snprintf(b, sizeof b, "LoRa SF%d BW%g", sf_, bw_ / 1000);
        s.mode = b;
        if (sync_ >= 0) {
            std::snprintf(b, sizeof b, " sync 0x%02X", sync_);
            s.mode += b;
        }
    }
    char info[128];
    std::snprintf(info, sizeof info, "%u packet%s", count_, count_ == 1 ? "" : "s");
    s.info = info;
    if (count_) s.info += fmt(" \xC2\xB7 last SNR %.0f dB", m.lastSnr);
    if (m.bad) s.info += fmt(" \xC2\xB7 %.0f CRC errors", m.bad);
    bool outside = false;
    for (std::size_t c = 0; c < m.channels.size(); ++c)
        if (!m.channels[c]->ok) outside = true;
    if (outside) s.info += " \xC2\xB7 channel outside the span";
    return s;
}

}  // namespace dec
