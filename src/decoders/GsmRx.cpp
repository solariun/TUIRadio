// ============================================================================
//  tuiradio-decoders - reusable C++11 decoders for radio text and picture
//  modes (part of TUIRadio, https://github.com/solariun/TUIRadio).
//  SPDX-License-Identifier: GPL-3.0-or-later
// ----------------------------------------------------------------------------
//  File:   src/decoders/GsmRx.cpp
//  Layer:  Library libtuiradio-decoders (internal)
//
//  See GsmRx.h.
// ============================================================================
#include "GsmRx.h"

#include <algorithm>
#include <cmath>
#include <limits>

namespace dec {
namespace gsm {

const unsigned char kSchTraining[64] = {1, 0, 1, 1, 1, 0, 0, 1, 0, 1, 1, 0, 0, 0, 1, 0, 0, 0, 0, 0, 0, 1, 0, 0, 0, 0, 0, 0, 1, 1, 1, 1,
                                        0, 0, 1, 0, 1, 1, 0, 1, 0, 1, 0, 0, 0, 1, 0, 1, 0, 1, 1, 1, 0, 1, 1, 0, 0, 0, 0, 1, 1, 0, 1, 1};
const char* const kTraining[8] = {"00100101110000100010010111", "00101101110111100010110111", "01000011101110100100001110", "01000111101101000100011110",
                                  "00011010111001000001101011", "01001110101100000100111010", "10100111110110001010011111", "11101111000100101110111100"};

namespace {

const double kPi = 3.14159265358979323846;
const int kPerSymbol = 2;                 // samples, after the filter bank
const double kRate = kPerSymbol * kSymbolRate;
const int kNarrowSize = 512, kEdge = 64;  // of the filter bank's output, and what is dropped at each end
const double kScanPass = 110e3, kScanStop = 160e3, kReadPass = 85e3, kReadStop = 115e3;
const double kMostOffsetHz = 40e3;        // of the receiver's clock
const double kToneHz = kSymbolRate / 4;
const int kLook = 256, kHop = 32;         // the tone's window, samples
const int kToneHalf = 136;                // samples of the burst's inside, half of them
const double kToneScore = 0.35;           // of the window's power in the tone
const std::size_t kToneTries = 6;
const double kScanSeconds = 0.125;        // two frequency bursts at least
const int kScans = 2;                     // places looked at in a block
const int kTaps = 5, kStates = 1 << (kTaps - 1);
const int kSchFrom = 42, kSchCount = 64, kNormalFrom = 61, kNormalCount = 26;
const int kTail = 3;
const int kInfoBits = 184, kSyncBits = 25;
const std::size_t kMaxMessages = 16;
const float kSure = 1e4f;                 // the cost of a wrong known bit



std::vector<unsigned char> parity(const unsigned char* bits, int n, unsigned long long poly, int degree) {
    const unsigned long long top = 1ull << (degree - 1), mask = (top << 1) - 1;
    unsigned long long r = 0;
    for (int i = 0; i < n; ++i) {
        const bool one = ((r & top) != 0) != (bits[i] != 0);
        r = r << 1 & mask;
        if (one) r ^= poly;
    }
    r ^= mask;
    std::vector<unsigned char> p(static_cast<std::size_t>(degree));
    for (int i = 0; i < degree; ++i) p[static_cast<std::size_t>(i)] = r >> (degree - 1 - i) & 1;
    return p;
}

// The two coded bits when `u` enters after the bits of `state` (the latest
// lowest): 1 + D3 + D4 and 1 + D + D3 + D4.
void codeBits(int state, int u, int& a, int& b) {
    const int d1 = state & 1, d3 = state >> 2 & 1, d4 = state >> 3 & 1;
    a = u ^ d3 ^ d4;
    b = a ^ d1;
}

// soft: > 0 for a 0; both ends of the path in state 0.
std::vector<unsigned char> viterbi(const std::vector<float>& soft) {
    const int steps = static_cast<int>(soft.size() / 2);
    std::vector<unsigned char> from(static_cast<std::size_t>(steps * kStates));
    float cost[kStates], next[kStates];
    const float never = std::numeric_limits<float>::max() / 4;
    std::fill(cost, cost + kStates, never);
    cost[0] = 0;
    for (int k = 0; k < steps; ++k) {
        std::fill(next, next + kStates, never);
        const float s0 = soft[static_cast<std::size_t>(2 * k)], s1 = soft[static_cast<std::size_t>(2 * k + 1)];
        for (int s = 0; s < kStates; ++s)
            for (int u = 0; u < 2; ++u) {
                int a, b;
                codeBits(s, u, a, b);
                const float c = cost[s] + (a ? s0 : -s0) + (b ? s1 : -s1);
                const int to = (s << 1 | u) & (kStates - 1);
                if (c < next[to]) {
                    next[to] = c;
                    from[static_cast<std::size_t>(k * kStates + to)] = static_cast<unsigned char>(s);
                }
            }
        std::copy(next, next + kStates, cost);
    }
    std::vector<unsigned char> bits(static_cast<std::size_t>(steps));
    for (int k = steps, s = 0; k-- > 0;) {
        bits[static_cast<std::size_t>(k)] = s & 1;
        s = from[static_cast<std::size_t>(k * kStates + s)];
    }
    return bits;
}

// a x = b for each of the two right sides; a: symmetric, positive.
bool solve(double a[kTaps][kTaps], std::complex<double> b[kTaps][kPerSymbol]) {
    for (int i = 0; i < kTaps; ++i) {
        if (!(a[i][i] > 1e-6)) return false;
        for (int r = i + 1; r < kTaps; ++r) {
            const double f = a[r][i] / a[i][i];
            for (int c = i; c < kTaps; ++c) a[r][c] -= f * a[i][c];
            for (int p = 0; p < kPerSymbol; ++p) b[r][p] -= f * b[i][p];
        }
    }
    for (int i = kTaps; i-- > 0;)
        for (int p = 0; p < kPerSymbol; ++p) {
            for (int c = i + 1; c < kTaps; ++c) b[i][p] -= a[i][c] * b[c][p];
            b[i][p] /= a[i][i];
        }
    return true;
}

// GMSK turns a quarter each symbol: turned back, a bit is +1 or -1.
Cf unturn(const Cf& v, int k) {
    switch (k & 3) {
        case 1: return Cf(v.imag(), -v.real());
        case 2: return -v;
        case 3: return Cf(-v.imag(), v.real());
        default: return v;
    }
}

}  // namespace

void convolve(const std::vector<unsigned char>& bits, std::vector<unsigned char>& coded) {
    coded.clear();
    int state = 0;
    for (std::size_t i = 0; i < bits.size() + 4; ++i) {
        const int u = i < bits.size() ? bits[i] : 0;
        int a, b;
        codeBits(state, u, a, b);
        coded.push_back(static_cast<unsigned char>(a));
        coded.push_back(static_cast<unsigned char>(b));
        state = (state << 1 | u) & (kStates - 1);
    }
}

std::vector<unsigned char> parity10(const unsigned char* bits, int n) { return parity(bits, n, 0x175, 10); }  // D10+D8+D6+D5+D4+D2+1
std::vector<unsigned char> parity40(const unsigned char* bits, int n) {
    return parity(bits, n, 1ull << 26 | 1ull << 23 | 1ull << 17 | 1ull << 3 | 1, 40);  // (D23+1)(D17+D3+1)
}

int interleaved(int k) { return (k % 4) * 114 + 2 * (49 * k % 57) + k % 8 / 4; }

int channelNumber(double hz) {
    struct Range { double low, high; int first; };
    static const Range kRanges[] = {{869.2, 893.8, 128}, {921.2, 934.8, 955}, {935.0, 959.8, 0}, {1805.2, 1879.8, 512}, {1930.2, 1989.8, 512}};
    for (std::size_t i = 0; i < sizeof kRanges / sizeof kRanges[0]; ++i)
        if (hz > kRanges[i].low * 1e6 - kRasterHz / 2 && hz < kRanges[i].high * 1e6 + kRasterHz / 2)
            return kRanges[i].first + static_cast<int>(std::floor((hz - kRanges[i].low * 1e6) / kRasterHz + 0.5));
    return -1;
}

const char* messageName(const Message& m) {
    if (m[1] != 0x06) return "";  // radio resources
    switch (m[2]) {
        case 0x19: return "SI1";
        case 0x1A: return "SI2";
        case 0x02: return "SI2bis";
        case 0x03: return "SI2ter";
        case 0x07: return "SI2quater";
        case 0x1B: return "SI3";
        case 0x1C: return "SI4";
        case 0x1F: return "SI7";
        case 0x18: return "SI8";
        case 0x04: return "SI9";
        case 0x00: return "SI13";
        default: return "";
    }
}

bool parseInfo(const Message& m, Info& out) {
    if (m[1] != 0x06 || (m[2] != 0x1B && m[2] != 0x1C)) return false;
    const bool three = m[2] == 0x1B;
    const std::size_t at = three ? 5 : 3, select = three ? 14 : 8, access = three ? 16 : 10;
    const int digits[] = {m[at] & 15, m[at] >> 4, m[at + 1] & 15, m[at + 2] & 15, m[at + 2] >> 4, m[at + 1] >> 4};
    for (int i = 0; i < 5; ++i)
        if (digits[i] > 9) return false;
    if (digits[5] > 9 && digits[5] != 15) return false;
    Info v;
    for (int i = 0; i < 3; ++i) v.mcc += static_cast<char>('0' + digits[i]);
    for (int i = 3; i < 6; ++i)
        if (digits[i] < 10) v.mnc += static_cast<char>('0' + digits[i]);
    v.area = m[at + 3] << 8 | m[at + 4];
    if (three) v.cell = m[3] << 8 | m[4];
    v.minLevelDbm = -110 + (m[select + 1] & 63) - 1;
    v.barred = (m[access] & 2) != 0;
    out = v;
    return true;
}

Receiver::Receiver() : cancel_(0), narrow_(kNarrowSize), look_(kLook), window_(kLook), syncKnown_(kBurstBits) {
    for (int i = 0; i < kLook; ++i) window_[static_cast<std::size_t>(i)] = static_cast<float>(0.5 - 0.5 * std::cos(2 * kPi * (i + 0.5) / kLook));
    for (int k = 0; k < kBurstBits; ++k) syncKnown_[static_cast<std::size_t>(k)] = k < kTail || k >= kBurstBits - kTail ? 1 : 0;
    for (int c = 0; c < 8; ++c) {
        normalKnown_[c] = syncKnown_;
        for (int k = 0; k < kNormalCount; ++k) normalKnown_[c][static_cast<std::size_t>(kNormalFrom + k)] = kTraining[c][k] == '1' ? -1 : 1;
    }
    for (int k = 0; k < kSchCount; ++k) syncKnown_[static_cast<std::size_t>(kSchFrom + k)] = kSchTraining[k] ? -1 : 1;
}

bool Receiver::rateOk(double rate) {
    for (int per = 4; per <= 16; per *= 2)
        if (std::fabs(rate - per * kSymbolRate) < 1) return true;
    return false;
}

// Overlap-save: a large FFT of the block, for each channel a small one back
// of the bins around it, weighted by the filter.
void Receiver::split(const Cf* x, std::size_t n, double rate, double pass, double stop, std::vector<Channel>& channels) {
    const std::size_t down = static_cast<std::size_t>(rate / kRate + 0.5);
    const int size = kNarrowSize * static_cast<int>(down);
    if (wide_.size() != size) wide_.resize(size);
    const double bin = kRate / kNarrowSize;
    std::vector<float> filter(kNarrowSize);
    for (int i = 0; i < kNarrowSize; ++i) {
        const double f = std::fabs((i < kNarrowSize / 2 ? i : i - kNarrowSize) * bin);
        filter[static_cast<std::size_t>(i)] = static_cast<float>((f <= pass ? 1 : f >= stop ? 0 : 0.5 + 0.5 * std::cos(kPi * (f - pass) / (stop - pass))) / size);
    }
    const std::size_t useful = kNarrowSize - 2 * kEdge, total = n / down;
    for (std::size_t c = 0; c < channels.size(); ++c) channels[c].samples.assign(total, Cf());
    std::vector<Cf> big(static_cast<std::size_t>(size)), small(kNarrowSize);
    for (std::size_t at = 0; at < total && !cancelled(); at += useful) {
        // (the first output wanted, `at`, is output kEdge of this transform)
        const long long first = (static_cast<long long>(at) - kEdge) * static_cast<long long>(down);
        for (int i = 0; i < size; ++i) {
            const long long k = first + i;
            Cf v = k >= 0 && k < static_cast<long long>(n) ? x[k] : Cf();
            if (!(std::fabs(v.real()) < 1e6f && std::fabs(v.imag()) < 1e6f)) v = Cf();  // (NaN, infinite)
            big[static_cast<std::size_t>(i)] = v;
        }
        wide_.forward(&big[0]);
        for (std::size_t c = 0; c < channels.size(); ++c) {
            const int middle = static_cast<int>(std::floor(channels[c].offsetHz / bin + 0.5));
            for (int i = 0; i < kNarrowSize; ++i) {  // (conjugated: a forward transform goes back)
                const int k = i < kNarrowSize / 2 ? i : i - kNarrowSize;
                small[static_cast<std::size_t>(i)] = std::conj(big[static_cast<std::size_t>((k + middle) & (size - 1))]) * filter[static_cast<std::size_t>(i)];
            }
            narrow_.forward(&small[0]);
            // the shift by whole bins starts anew at each transform; the rest of the offset
            const double start = -2 * kPi * std::fmod(static_cast<double>(middle) * static_cast<double>(first) / size, 1.0);
            const double rest = -2 * kPi * (channels[c].offsetHz - middle * bin) / kRate;
            const double phase = start + std::fmod(rest * static_cast<double>(at), 2 * kPi);
            std::complex<double> turn = std::polar(1.0, phase);
            const std::complex<double> step = std::polar(1.0, rest);
            for (std::size_t i = 0; i < useful && at + i < total; ++i) {
                channels[c].samples[at + i] = std::conj(small[i + kEdge]) * Cf(static_cast<float>(turn.real()), static_cast<float>(turn.imag()));
                turn *= step;
            }
        }
    }
}

// Windows in which one tone near 67.7 kHz has most of the power, best first.
void Receiver::tones(const std::vector<Cf>& x, std::vector<Tone>& out) {
    out.clear();
    std::vector<Cf> w(kLook);
    const double bin = kRate / kLook;
    const int low = static_cast<int>((kToneHz - kMostOffsetHz) / bin), high = static_cast<int>((kToneHz + kMostOffsetHz) / bin) + 1;
    for (std::size_t at = 0; at + kLook <= x.size(); at += kHop) {
        for (std::size_t i = 0; i < kLook; ++i) w[i] = x[at + i] * window_[i];
        look_.forward(&w[0]);
        double total = 0, best = 0;
        int peak = low;
        for (int i = 0; i < kLook; ++i) total += std::norm(w[static_cast<std::size_t>(i)]);
        for (int i = low; i <= high; ++i) {
            const double p = std::norm(w[static_cast<std::size_t>(i - 1)]) + std::norm(w[static_cast<std::size_t>(i)]) + std::norm(w[static_cast<std::size_t>(i + 1)]);
            if (p > best) {
                best = p;
                peak = i;
            }
        }
        if (!(total > 0) || best < kToneScore * total) continue;
        const Tone t = {at, best / total, peak * bin};
        if (!out.empty() && at - out.back().at <= kLook) {  // (the same burst)
            if (t.score > out.back().score) out.back() = t;
        } else out.push_back(t);
    }
    std::sort(out.begin(), out.end(), [](const Tone& a, const Tone& b) { return a.score > b.score; });
    if (out.size() > kToneTries) out.resize(kToneTries);
}

// The tone's frequency from its phase, then the burst's start: where 148
// symbols of it add up highest.
bool Receiver::refine(const std::vector<Cf>& x, Tone& tone) const {
    for (int half = kLook / 8; half <= kLook / 2; half *= 2) {
        std::complex<double> a, b;
        const std::size_t from = tone.at + static_cast<std::size_t>(kLook / 2 - half);
        for (int i = 0; i < 2 * half; ++i) {
            const std::complex<double> v = std::complex<double>(x[from + static_cast<std::size_t>(i)]) * std::polar(1.0, -2 * kPi * tone.hz * i / kRate);
            (i < half ? a : b) += v;
        }
        tone.hz += std::arg(b * std::conj(a)) / (2 * kPi * half) * kRate;
    }
    const long long length = kBurstBits * kPerSymbol, reach = kLook / 2;
    const long long low = std::max<long long>(0, static_cast<long long>(tone.at) - reach);
    const long long high = std::min<long long>(static_cast<long long>(x.size()) - length, static_cast<long long>(tone.at) + reach);
    if (low > high) return false;
    std::vector<std::complex<double> > sum(1);
    for (long long i = low; i < high + length; ++i) sum.push_back(sum.back() + std::complex<double>(x[static_cast<std::size_t>(i)]) * std::polar(1.0, -2 * kPi * tone.hz * static_cast<double>(i - low) / kRate));
    double best = -1;
    for (long long i = 0; i <= high - low; ++i) {
        const double p = std::norm(sum[static_cast<std::size_t>(i + length)] - sum[static_cast<std::size_t>(i)]);
        if (p > best) {
            best = p;
            tone.at = static_cast<std::size_t>(low + i);
        }
    }
    return std::fabs(tone.hz - kToneHz) <= kMostOffsetHz;
}

bool Receiver::burst(const std::vector<Cf>& x, double at, int reach, const signed char* known, int from, int count, Burst& out) const {
    const long long nominal = static_cast<long long>(std::floor(at + 0.5));
    const long long early = kTaps * kPerSymbol, need = (kBurstBits + 1) * kPerSymbol;
    if (nominal - reach - early < 0 || nominal + reach + need > static_cast<long long>(x.size())) return false;
    // Where the known symbols stand out.
    double best = -1;
    long long peak = nominal;
    for (long long d = -reach; d <= reach; ++d) {
        Cf sum;
        for (int k = 0; k < count; ++k) sum += unturn(x[static_cast<std::size_t>(nominal + d + (from + k) * kPerSymbol)], from + k) * static_cast<float>(known[from + k]);
        if (std::norm(sum) > best) {
            best = std::norm(sum);
            peak = nominal + d;
        }
    }
    // The radio channel by least squares, for the start that explains most.
    double least = std::numeric_limits<double>::max(), power = 0;
    std::complex<double> taps[kTaps][kPerSymbol];
    long long start = peak;
    double matrix[kTaps][kTaps];
    for (int i = 0; i < kTaps; ++i)
        for (int j = 0; j < kTaps; ++j) {
            matrix[i][j] = 0;
            for (int k = kTaps - 1; k < count; ++k) matrix[i][j] += known[from + k - i] * known[from + k - j];
        }
    for (int d = 0; d <= early - kPerSymbol; ++d) {
        const long long s = peak - d;
        double a[kTaps][kTaps], total = 0, explained = 0;
        std::complex<double> b[kTaps][kPerSymbol], right[kTaps][kPerSymbol];
        std::copy(&matrix[0][0], &matrix[0][0] + kTaps * kTaps, &a[0][0]);
        for (int k = kTaps - 1; k < count; ++k)
            for (int p = 0; p < kPerSymbol; ++p) {
                const Cf v = unturn(x[static_cast<std::size_t>(s + (from + k) * kPerSymbol + p)], from + k);
                total += std::norm(v);
                for (int i = 0; i < kTaps; ++i) b[i][p] += std::complex<double>(v) * static_cast<double>(known[from + k - i]);
            }
        std::copy(&b[0][0], &b[0][0] + kTaps * kPerSymbol, &right[0][0]);
        if (!solve(a, b)) return false;
        for (int i = 0; i < kTaps; ++i)
            for (int p = 0; p < kPerSymbol; ++p) explained += (std::conj(b[i][p]) * right[i][p]).real();
        if (total - explained < least) {
            least = total - explained;
            power = explained;
            start = s;
            std::copy(&b[0][0], &b[0][0] + kTaps * kPerSymbol, &taps[0][0]);
        }
    }
    const double noise = std::max(least, 1e-9 * power) / (kPerSymbol * (count - 2 * kTaps + 1));  // (its share of freedom)
    if (!(power > 0) || !(noise > 0)) return false;
    out.position = static_cast<double>(peak);
    out.snrDb = 10 * std::log10(power / (kPerSymbol * (count - kTaps + 1)) / noise);

    // Max-log MAP: a state is the last four symbols, the latest lowest; bit 1 = symbol -1.
    Cf wave[2 * kStates][kPerSymbol];
    for (int b = 0; b < 2 * kStates; ++b)
        for (int p = 0; p < kPerSymbol; ++p) {
            std::complex<double> v;
            for (int i = 0; i < kTaps; ++i) v += b >> i & 1 ? -taps[i][p] : taps[i][p];
            wave[b][p] = Cf(static_cast<float>(v.real()), static_cast<float>(v.imag()));
        }
    std::vector<float> cost(kBurstBits * 2 * kStates), ahead((kBurstBits + 1) * kStates, 0.f);
    const float scale = static_cast<float>(1 / noise);
    for (int k = 0; k < kBurstBits; ++k)
        for (int b = 0; b < 2 * kStates; ++b) {
            float c = known[k] && (known[k] < 0) != ((b & 1) != 0) ? kSure : 0;
            for (int p = 0; p < kPerSymbol; ++p) c += std::norm(unturn(x[static_cast<std::size_t>(start + k * kPerSymbol + p)], k) - wave[b][p]) * scale;
            cost[static_cast<std::size_t>(k * 2 * kStates + b)] = c;
        }
    for (int k = kBurstBits; k-- > 0;) {
        float lowest = std::numeric_limits<float>::max();
        for (int s = 0; s < kStates; ++s) {
            float v = std::numeric_limits<float>::max();
            for (int u = 0; u < 2; ++u) {
                const int b = s << 1 | u;
                v = std::min(v, cost[static_cast<std::size_t>(k * 2 * kStates + b)] + ahead[static_cast<std::size_t>((k + 1) * kStates + (b & (kStates - 1)))]);
            }
            ahead[static_cast<std::size_t>(k * kStates + s)] = v;
            lowest = std::min(lowest, v);
        }
        for (int s = 0; s < kStates; ++s) ahead[static_cast<std::size_t>(k * kStates + s)] -= lowest;
    }
    float sofar[kStates] = {0}, next[kStates];
    out.soft.assign(kBurstBits, 0);
    for (int k = 0; k < kBurstBits; ++k) {
        float one = std::numeric_limits<float>::max(), zero = one, lowest = one;
        std::fill(next, next + kStates, one);
        for (int b = 0; b < 2 * kStates; ++b) {
            const int to = b & (kStates - 1);
            const float c = sofar[b >> 1] + cost[static_cast<std::size_t>(k * 2 * kStates + b)];
            next[to] = std::min(next[to], c);
            float& side = b & 1 ? one : zero;
            side = std::min(side, c + ahead[static_cast<std::size_t>((k + 1) * kStates + to)]);
        }
        out.soft[static_cast<std::size_t>(k)] = std::max(-kSure, std::min(kSure, one - zero));
        for (int s = 0; s < kStates; ++s) lowest = std::min(lowest, next[s]);
        for (int s = 0; s < kStates; ++s) sofar[s] = next[s] - lowest;
    }
    // To look at: each symbol through the filter matched to the channel.
    double energy = 0;
    for (int i = 0; i < kTaps; ++i)
        for (int p = 0; p < kPerSymbol; ++p) energy += std::norm(taps[i][p]);
    out.points.clear();
    for (int k = 0; k + kTaps <= kBurstBits; ++k) {
        std::complex<double> v;
        for (int i = 0; i < kTaps; ++i)
            for (int p = 0; p < kPerSymbol; ++p)
                v += std::conj(taps[i][p]) * std::complex<double>(unturn(x[static_cast<std::size_t>(start + (k + i) * kPerSymbol + p)], k + i));
        v /= energy;
        out.points.push_back(Cf(static_cast<float>(v.real()), static_cast<float>(v.imag())));
    }
    return true;
}

bool Receiver::sync(const std::vector<Cf>& x, double at, int reach, Burst& b, int& ncc, int& bcc, unsigned& frame) const {
    if (!burst(x, at, reach, &syncKnown_[0], kSchFrom, kSchCount, b)) return false;
    std::vector<float> soft(b.soft.begin() + kTail, b.soft.begin() + kSchFrom);
    soft.insert(soft.end(), b.soft.begin() + kSchFrom + kSchCount, b.soft.end() - kTail);
    const std::vector<unsigned char> d = viterbi(soft);
    const std::vector<unsigned char> p = parity10(&d[0], kSyncBits);
    if (!std::equal(p.begin(), p.end(), d.begin() + kSyncBits)) return false;
    // 44.018 9.1.30: the bits of each octet lowest first
    ncc = d[7] << 2 | d[6] << 1 | d[5];
    bcc = d[4] << 2 | d[3] << 1 | d[2];
    static const int kT1[] = {1, 0, 15, 14, 13, 12, 11, 10, 9, 8, 23};
    int t1 = 0;
    for (int i = 0; i < 11; ++i) t1 = t1 << 1 | d[static_cast<std::size_t>(kT1[i])];
    const int t2 = d[22] << 4 | d[21] << 3 | d[20] << 2 | d[19] << 1 | d[18], t3 = 10 * (d[17] << 2 | d[16] << 1 | d[24]) + 1;
    if (t2 > 25 || t3 > 41) return false;
    frame = static_cast<unsigned>(51 * ((t3 - t2 + 52) % 26) + t3 + 51 * 26 * t1);
    return true;
}

// Every synchronisation burst and broadcast block of the cell whose first
// one is at sample `at`.
bool Receiver::read(const std::vector<Cf>& x, double at, double frameSamples, Cell& cell) {
    Burst b;
    int ncc, bcc;
    unsigned frame;
    if (!sync(x, at, 4, b, ncc, bcc, frame)) return false;
    cell.ncc = ncc;
    cell.bcc = bcc;
    cell.frame = frame;
    const double origin = b.position;
    const long long before = static_cast<long long>(origin / frameSamples), after = static_cast<long long>((static_cast<double>(x.size()) - origin) / frameSamples);
    double drift = 0, snr = 0;
    std::complex<double> turned;  // by the correction bursts, half to half: what is left of the offset
    for (long long f = -before; f <= after && !cancelled(); ++f) {
        const unsigned now = static_cast<unsigned>((static_cast<long long>(frame) + f + kFrames) % kFrames);
        const int t3 = static_cast<int>(now % 51);
        const double here = origin + static_cast<double>(f) * frameSamples + drift;
        if (t3 % 10 == 0 && t3 < 50) {
            const long long s = static_cast<long long>(here) + kTail * kPerSymbol;
            if (s < 0 || s + 2 * kToneHalf > static_cast<long long>(x.size())) continue;
            std::complex<double> half[2];
            for (int i = 0; i < 2 * kToneHalf; ++i) half[i / kToneHalf] += std::complex<double>(x[static_cast<std::size_t>(s + i)]) * std::polar(1.0, -2 * kPi * kToneHz * i / kRate);
            turned += half[1] * std::conj(half[0]);
        } else if (t3 % 10 == 1) {
            unsigned read;
            if (t3 > 41 || !sync(x, here, 3, b, ncc, bcc, read) || read != now || ncc != cell.ncc || bcc != cell.bcc) continue;
            drift += (b.position - here) / 4;
            snr += b.snrDb;
            if (!cell.syncs++) cell.points = b.points;
        } else if (t3 == 2) {
            std::vector<float> coded(456);
            bool whole = true;
            for (int i = 0; i < 4 && whole; ++i) {
                whole = burst(x, here + i * frameSamples, 2, &normalKnown_[cell.bcc][0], kNormalFrom, kNormalCount, b);
                if (!whole) break;
                for (int k = i; k < 456; k += 4) {
                    const int j = interleaved(k) % 114;
                    coded[static_cast<std::size_t>(k)] = b.soft[static_cast<std::size_t>(kTail + (j < 57 ? j : j + 28))];  // (57 bits, flag, 26, flag, 57)
                }
            }
            if (!whole) continue;
            const std::vector<unsigned char> d = viterbi(coded);
            const std::vector<unsigned char> p = parity40(&d[0], kInfoBits);
            if (!std::equal(p.begin(), p.end(), d.begin() + kInfoBits)) {
                ++cell.blocksBad;
                continue;
            }
            Message m;
            for (int i = 0; i < kMessageBytes; ++i) {
                m[static_cast<std::size_t>(i)] = 0;
                for (int k = 0; k < 8; ++k) m[static_cast<std::size_t>(i)] = static_cast<unsigned char>(m[static_cast<std::size_t>(i)] | d[static_cast<std::size_t>(8 * i + k)] << k);
            }
            if (!*messageName(m)) continue;
            ++cell.blocks;
            Info info;
            if (parseInfo(m, info) && (!cell.haveInfo || info.cell >= 0)) {
                cell.info = info;
                cell.haveInfo = true;
            }
            if (cell.messages.size() < kMaxMessages && std::find(cell.messages.begin(), cell.messages.end(), m) == cell.messages.end()) cell.messages.push_back(m);
        }
    }
    if (std::norm(turned) > 0) cell.offsetHz += std::arg(turned) / (2 * kPi * kToneHalf) * kRate;
    if (cell.syncs) cell.snrDb = snr / cell.syncs;
    return cell.syncs >= 2 || cell.blocks;
}

std::vector<Cell> Receiver::search(const Cf* x, std::size_t n, double rate, double centerHz) {
    std::vector<Cell> out;
    if (!x || !rateOk(rate) || !std::isfinite(centerHz)) return out;
    const std::size_t down = static_cast<std::size_t>(rate / kRate + 0.5), scan = std::min(n, static_cast<std::size_t>(kScanSeconds * rate));
    // The channels whose middle and tone are inside the filter's flat part.
    std::vector<Channel> channels;
    const double half = rate * kUsable / 2 - kToneHz;
    for (double hz = std::ceil((centerHz - half) / kRasterHz) * kRasterHz; hz <= centerHz + half; hz += kRasterHz) {
        Channel c;
        c.offsetHz = hz - centerHz;
        channels.push_back(c);
    }
    for (int place = 0; place < kScans && !channels.empty() && !cancelled(); ++place) {
        const std::size_t from = (n - scan) * static_cast<std::size_t>(place) / (kScans > 1 ? kScans - 1 : 1) / down * down;
        split(x + from, scan, rate, kScanPass, kScanStop, channels);
        for (std::size_t c = 0; c < channels.size() && !cancelled();) {
            std::vector<Tone> all;
            tones(channels[c].samples, all);
            bool found = false;
            for (std::size_t t = 0; t < all.size() && !found; ++t) {
                if (!refine(channels[c].samples, all[t])) continue;
                Cell cell;
                cell.hz = centerHz + channels[c].offsetHz;
                cell.offsetHz = all[t].hz - kToneHz;
                // the same crystal makes the samples: a carrier heard high means samples too few
                const double frameSamples = kFrameSymbols * kPerSymbol * (1 - cell.offsetHz / std::max(cell.hz, 1e6));
                const double at = static_cast<double>(all[t].at) + frameSamples;
                // again, on the carrier itself, before anything is believed
                std::vector<Cf> centred(channels[c].samples);
                std::complex<double> turn(1, 0);
                const std::complex<double> step = std::polar(1.0, -2 * kPi * cell.offsetHz / kRate);
                for (std::size_t i = 0; i < centred.size(); ++i, turn *= step) centred[i] *= Cf(static_cast<float>(turn.real()), static_cast<float>(turn.imag()));
                Burst b;
                int ncc, bcc;
                unsigned frame;
                if (!sync(centred, at, 24, b, ncc, bcc, frame)) continue;
                std::vector<Channel> one(1);
                one[0].offsetHz = channels[c].offsetHz + cell.offsetHz;
                split(x, n, rate, kReadPass, kReadStop, one);
                found = read(one[0].samples, b.position + static_cast<double>(from / down), frameSamples, cell);
                if (found) {
                    cell.channel = channelNumber(cell.hz);
                    out.push_back(cell);
                }
            }
            if (found) channels.erase(channels.begin() + static_cast<long>(c));
            else ++c;
        }
    }
    return out;
}

}  // namespace gsm
}  // namespace dec
