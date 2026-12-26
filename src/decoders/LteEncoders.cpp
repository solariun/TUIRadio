// ============================================================================
//  tuiradio-decoders - reusable C++11 decoders for radio text and picture
//  modes (part of TUIRadio, https://github.com/solariun/TUIRadio).
//  SPDX-License-Identifier: GPL-3.0-or-later
// ----------------------------------------------------------------------------
//  File:   src/decoders/LteEncoders.cpp
//  Layer:  Library libtuiradio-decoders (tests and the demo)
//
//  See LteEncoders.h.
// ============================================================================
#include "LteEncoders.h"

#include <cmath>
#include <cstdlib>
#include <random>

namespace dec {
namespace lte {

namespace {

const double kPi = 3.14159265358979323846;
const int kFft = 128;

void put(Bits& b, unsigned v, int n) {
    for (int i = n - 1; i >= 0; --i) b.push_back(static_cast<unsigned char>(v >> i & 1));
}

struct Sheet {  // one antenna's subframe
    std::vector<Cf> y;
};

Cf qpsk(unsigned a, unsigned b) {
    const float r = static_cast<float>(std::sqrt(0.5));
    return Cf(a ? -r : r, b ? -r : r);
}

// Bits onto the REs, with transmit diversity.
void place(const Bits& bits, const std::vector<Re>& res, int rowOffset, int ports, int carriers, std::vector<Sheet>& sheets) {
    const float half = static_cast<float>(ports == 1 ? 1 : std::sqrt(0.5));
    for (std::size_t i = 0; i + 1 < res.size() && 2 * i + 3 < bits.size(); i += 2) {
        const Cf x0 = qpsk(bits[2 * i], bits[2 * i + 1]) * half, x1 = qpsk(bits[2 * i + 2], bits[2 * i + 3]) * half;
        const std::size_t a = static_cast<std::size_t>((res[i].symbol + rowOffset) * carriers + res[i].carrier);
        const std::size_t b = static_cast<std::size_t>((res[i + 1].symbol + rowOffset) * carriers + res[i + 1].carrier);
        if (ports == 1) {
            sheets[0].y[a] = x0;
            sheets[0].y[b] = x1;
            continue;
        }
        const int first = ports == 4 && i / 2 % 2 ? 1 : 0, second = ports == 4 ? first + 2 : 1;
        sheets[first].y[a] = x0;
        sheets[first].y[b] = x1;
        sheets[second].y[a] = -std::conj(x1);
        sheets[second].y[b] = std::conj(x0);
    }
}

}  // namespace

std::vector<unsigned char> buildSib1(const Sib1& s) {
    Bits b;
    put(b, 1, 2);      // c1, systemInformationBlockType1
    put(b, 0, 3);      // no p-Max, tdd-Config, extension
    put(b, 0, 1);      // no csg-Identity
    put(b, static_cast<unsigned>(s.networks.size() - 1), 3);
    for (std::size_t i = 0; i < s.networks.size(); ++i) {
        put(b, 1, 1);
        for (int d = 0; d < 3; ++d) put(b, static_cast<unsigned>(s.networks[i].mcc[d] - '0'), 4);
        put(b, s.networks[i].mnc.size() == 3, 1);
        for (std::size_t d = 0; d < s.networks[i].mnc.size(); ++d) put(b, static_cast<unsigned>(s.networks[i].mnc[d] - '0'), 4);
        put(b, 1, 1);
    }
    put(b, static_cast<unsigned>(s.areaCode), 16);
    put(b, s.cellIdentity, 28);
    put(b, s.barred ? 0 : 1, 1);
    put(b, 0, 2);
    put(b, 0, 1);      // no q-RxLevMinOffset
    put(b, static_cast<unsigned>(s.minLevelDbm / 2 + 70), 6);
    put(b, static_cast<unsigned>(s.band - 1), 6);
    put(b, 0, 5 + 3 + 5);  // one SI message
    put(b, 0, 3 + 5);
    while (b.size() % 8) b.push_back(0);
    std::vector<unsigned char> out(b.size() / 8);
    for (std::size_t i = 0; i < b.size(); ++i) out[i / 8] = static_cast<unsigned char>(out[i / 8] << 1 | b[i]);
    return out;
}

std::vector<Cf> transmit(const CellSetup& c, int frames, int factor) {
    const CellShape& s = c.shape;
    const int carriers = 12 * s.prb, rows = 2 * s.symbols, size = kFft * factor, slot = 960 * factor;
    const bool normal = s.symbols == 7;
    std::vector<Cf> out(static_cast<std::size_t>(frames) * 20 * slot);
    std::vector<Cf> h(4);  // each antenna's path, seen from here
    for (int p = 0; p < 4; ++p) h[p] = std::polar(1.f, 1.3f * static_cast<float>(p) + 0.4f);
    std::mt19937 random(static_cast<unsigned>(s.cell) + 1);

    // SIB1's block and its place
    const std::vector<unsigned char> message = buildSib1(c.sib1);
    int mcs = 0, tbs = 0;
    for (; mcs < 27; ++mcs) {
        tbs = broadcastTbs(mcs, true);
        int f1, f2;
        if (tbs >= static_cast<int>(8 * message.size()) && turboInterleaver(tbs + 24, f1, f2)) break;
    }
    Bits block;
    for (int i = 0; i < tbs; ++i) block.push_back(i / 8 < static_cast<int>(message.size()) ? message[i / 8] >> (7 - i % 8) & 1 : 0);
    const unsigned crc = crcBits(block, block.size(), kCrc24a, 24);
    put(block, crc, 24);
    Bits turbo;
    turboEncode(block, turbo);
    const int length = std::min(8, s.prb), from = (s.prb - length) / 2;  // (the middle: a wide cell is sampled in part)
    const int riv = length - 1 <= s.prb / 2 ? s.prb * (length - 1) + from : s.prb * (s.prb - length + 1) + s.prb - 1 - from;

    for (int f = 0; f < frames; ++f) {
        const int sfn = (c.firstFrame + f) % 1024;
        // the MIB of these 40 ms
        Bits mib;
        int width = 0;
        static const int kPrb[6] = {6, 15, 25, 50, 75, 100};
        for (int i = 0; i < 6; ++i)
            if (kPrb[i] == s.prb) width = i;
        put(mib, static_cast<unsigned>(width), 3);
        put(mib, s.phichExtended, 1);
        put(mib, s.phichSixths == 1 ? 0 : s.phichSixths == 3 ? 1 : s.phichSixths == 6 ? 2 : 3, 2);
        put(mib, static_cast<unsigned>(sfn / 4), 8);
        put(mib, 0, 10);
        put(mib, crcBits(mib, kMibBits, kCrc16, 16) ^ (s.ports == 1 ? 0u : s.ports == 2 ? 0xFFFFu : 0x5555u), 16);
        Bits coded;
        convEncode(mib, coded);
        std::vector<int> circle;
        convCircle(kMibBits + 16, circle);
        for (int sub = 0; sub < 10; ++sub) {
            std::vector<Sheet> sheets(static_cast<std::size_t>(s.ports));
            for (std::size_t p = 0; p < sheets.size(); ++p) sheets[p].y.assign(static_cast<std::size_t>(rows) * carriers, Cf());
            // traffic: noise-like QPSK on antenna 0 everywhere first
            const bool uplink = s.tdd && sub != 0 && sub != 1 && sub != 5 && sub != 6;
            if (!uplink)
                for (std::size_t i = 0; i < sheets[0].y.size(); ++i) {
                    const unsigned r = random();
                    sheets[0].y[i] = qpsk(r & 1, r >> 1 & 1);
                }
            std::vector<Re> res;
            if (sub == 5 && sfn % 2 == 0) {
                Bits dci;
                put(dci, 1, 1);
                put(dci, 0, 1);
                put(dci, static_cast<unsigned>(riv), rivBits(s.prb));
                put(dci, static_cast<unsigned>(mcs), 5);
                put(dci, 0, s.tdd ? 4 : 3);
                put(dci, 0, 1);
                const int k = sfn / 2 % 4, rv = (3 * k + 1) / 2 % 4;
                put(dci, static_cast<unsigned>(rv), 2);
                put(dci, 1, 2);  // (N_PRB = 3)
                const int bits = dci1aBits(s);
                while (static_cast<int>(dci.size()) < bits) dci.push_back(0);
                put(dci, crcBits(dci, static_cast<std::size_t>(bits), kCrc16, 16) ^ kSiRnti, 16);
                Bits d;
                convEncode(dci, d);
                std::vector<int> ring;
                convCircle(bits + 16, ring);
                const int symbols = controlSymbolsFor(s.prb, c.cfi);
                pdcchQuads(s, symbols, res);
                Bits code, control(2 * res.size());
                gold(5u * 512 + static_cast<unsigned>(s.cell), static_cast<int>(2 * res.size()), code);
                const int level = 2 * static_cast<int>(res.size()) >= 72 * 8 ? 8 : 4;
                for (std::size_t i = 0; i < control.size(); ++i)
                    control[i] = i < static_cast<std::size_t>(72 * level) ? d[ring[i % ring.size()]] ^ code[i] : static_cast<unsigned char>(random() & 1);
                for (std::size_t p = 0; p < sheets.size(); ++p)
                    for (std::size_t i = 0; i < res.size(); ++i) sheets[p].y[static_cast<std::size_t>(res[i].symbol) * carriers + res[i].carrier] = Cf();
                place(control, res, 0, s.ports, carriers, sheets);

                std::vector<int> prbs[2];
                allocation(s.prb, false, false, riv, prbs);
                pdschRes(s, symbols, prbs, res);
                std::vector<int> walk;
                int walkRows = 0;
                turboCircle(tbs + 24, walk, walkRows);
                Bits data(2 * res.size());
                gold(kSiRnti << 14 | 5u << 9 | static_cast<unsigned>(s.cell), static_cast<int>(data.size()), code);
                std::size_t q = static_cast<std::size_t>(turboStart(static_cast<int>(walk.size()), walkRows, rv)) % walk.size();
                for (std::size_t i = 0; i < data.size(); ++i) {
                    while (walk[q] < 0) q = (q + 1) % walk.size();
                    data[i] = turbo[walk[q]] ^ code[i];
                    q = (q + 1) % walk.size();
                }
                place(data, res, 0, s.ports, carriers, sheets);
            }
            // the middle 72 carriers of the sync symbols and the PBCH
            const int middle = carriers / 2 - kCenterCarriers / 2;
            std::vector<Cf>& a = sheets[0].y;
            if (sub == 0) {
                CellShape narrow = s;
                narrow.prb = kCenterCarriers / 12;
                pbchRes(narrow, res);
                for (std::size_t i = 0; i < res.size(); ++i) res[i].carrier = static_cast<short>(res[i].carrier + middle);
                const int each = static_cast<int>(2 * res.size());
                Bits code, part(each);
                gold(static_cast<unsigned>(s.cell), 4 * each, code);
                for (int i = 0; i < each; ++i) {
                    const int at = sfn % 4 * each + i;
                    part[i] = coded[circle[static_cast<std::size_t>(at) % circle.size()]] ^ code[at];
                }
                place(part, res, s.symbols, s.ports, carriers, sheets);
            }
            const int half = sub >= 5;
            const int sssRow = s.tdd ? rows - 1 : s.symbols - 2, pssRow = s.tdd ? 2 : s.symbols - 1;
            for (int what = 0; what < 2; ++what) {
                if (sub % 5 != (what && s.tdd ? 1 : 0)) continue;
                const std::size_t row = static_cast<std::size_t>(what ? pssRow : sssRow) * carriers;
                for (int k = 0; k < kCenterCarriers; ++k) a[row + middle + k] = Cf();
                std::vector<Cf> d;
                std::vector<float> e;
                pss(s.cell % 3, d);
                sss(s.cell / 3, s.cell % 3, half, e);
                for (int k = 0; k < kSyncCarriers; ++k) a[row + middle + 5 + k] = what ? d[k] : Cf(e[k], 0);
            }
            if (!uplink)
                for (int p = 0; p < 4; ++p) {
                    for (int row = 0; row < rows; ++row) {
                        const int first = p < s.ports ? referenceOffset(s.cell, p, 2 * sub + row / s.symbols, row % s.symbols, s.symbols) : -1;
                        if (first < 0) continue;
                        std::vector<Cf> r;
                        referenceSymbols(s.cell, 2 * sub + row / s.symbols, row % s.symbols, s.prb, normal, r);
                        for (int m = 0; m < 2 * s.prb; ++m) {
                            for (int o = 0; o < s.ports; ++o) sheets[o].y[static_cast<std::size_t>(row) * carriers + 6 * m + first] = Cf();
                            sheets[p].y[static_cast<std::size_t>(row) * carriers + 6 * m + first] = r[m];
                        }
                    }
                }
            // to time
            dsp::detail::Fft fft(size);
            std::vector<Cf> w(size);
            const float scale = static_cast<float>(1 / std::sqrt(static_cast<double>(size)));
            for (int row = 0; row < rows; ++row) {
                std::fill(w.begin(), w.end(), Cf());
                for (int k = 0; k < carriers; ++k) {
                    const int bin = k < carriers / 2 ? k - carriers / 2 : k - carriers / 2 + 1;
                    if (std::abs(bin) >= size / 2) continue;
                    Cf v;
                    for (int p = 0; p < s.ports; ++p) v += sheets[p].y[static_cast<std::size_t>(row) * carriers + k] * h[p];
                    w[(bin + size) % size] = std::conj(v);
                }
                fft.forward(&w[0]);
                const int l = row % s.symbols;
                const int start = factor * (normal ? 10 + l * (kFft + 9) : 32 + l * (kFft + 32));
                const int prefix = factor * (normal ? l ? 9 : 10 : 32);
                const std::size_t base = (static_cast<std::size_t>(f) * 20 + 2 * sub + row / s.symbols) * slot;
                for (int i = -prefix; i < size; ++i) out[base + start + i] = std::conj(w[(i + size) % size]) * scale;
            }
        }
    }
    return out;
}

std::vector<Cf> receive(const std::vector<Cf>& x, double rate, double offsetHz, double carrierHz, double snrDb, double widthHz, unsigned seed) {
    const int kTaps = 8;  // each side
    double p = 0;
    for (std::size_t i = 0; i < x.size(); ++i) p += std::norm(x[i]);
    p /= static_cast<double>(x.size());
    std::mt19937 random(seed);
    std::normal_distribution<float> normal(0.f, static_cast<float>(std::sqrt(p / 2 * std::pow(10, -snrDb / 10) * rate / widthHz)));
    std::vector<Cf> out(x.size());
    const double step = 1 + offsetHz / carrierHz;
    for (std::size_t i = 0; i < out.size(); ++i) {
        const double t = static_cast<double>(i) * step;
        const long long at = static_cast<long long>(std::floor(t));
        const double frac = t - static_cast<double>(at);
        Cf v;
        if (frac < 1e-9) v = at < static_cast<long long>(x.size()) ? x[static_cast<std::size_t>(at)] : Cf();
        else
            for (int k = -kTaps + 1; k <= kTaps; ++k) {
                if (at + k < 0 || at + k >= static_cast<long long>(x.size())) continue;
                const double d = kPi * (k - frac);
                v += x[static_cast<std::size_t>(at + k)] * static_cast<float>(std::sin(d) / d * (0.5 + 0.5 * std::cos(d / kTaps)));
            }
        const double a = 2 * kPi * std::fmod(offsetHz * static_cast<double>(i) / rate, 1.0);
        out[i] = v * Cf(static_cast<float>(std::cos(a)), static_cast<float>(std::sin(a))) + Cf(normal(random), normal(random));
    }
    return out;
}

}  // namespace lte
}  // namespace dec
