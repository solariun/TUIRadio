// ============================================================================
//  TUIRadio - a terminal software-defined radio receiver, in C++11.
//  SPDX-License-Identifier: GPL-3.0-or-later
// ----------------------------------------------------------------------------
//  File:   src/decoders/vara/VaraFsk.cpp
//  Layer:  Decoders (VARA HF)
//
//  What this file does
//  -------------------
//  The tone-shift receiver and the seed search of VaraFsk.h.
//
//  How it fits in
//  --------------
//  C++11 port of the corresponding parts of vara-by-ear's
//  vara_turbo_decode.py (MIT, github.com/whatthebaud/vara-by-ear).  The
//  original works on numpy arrays; the places where numpy's arithmetic
//  decides a result are kept: the power grid is float32, a row of tone
//  powers is summed in numpy's pairwise order, medians are numpy's, and
//  candidates of equal score keep their order (a stable sort).
//
//  Contributing
//  ------------
//  The original's FFT of a float32 frame is computed in single precision
//  (numpy 2); ours is in double precision and rounded to float32 at the
//  end.  The two differ in the last bits of a power, which can only matter
//  where two tones are equal to within float32 rounding.
// ============================================================================
#include "VaraFsk.h"

#include <algorithm>
#include <atomic>
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <set>
#include <thread>

#include "VaraDsp.h"

namespace dec {
namespace vara {

namespace {

const int kPilots = 24;            // pilot symbols per frame
const int kMinHits = 14;           // pilots in place for a position to be tried
const int kMixes = 1 << 16;        // seedable generator states: low byte fixed, 16 bits free

// ---------------------------------------------------------------- helpers --

// Runs body(i) for i in [0, count) on every hardware thread.  Each i is done
// by exactly one thread and writes only its own results, so the outcome does
// not depend on the thread count.
template <typename Body>
void parallelFor(int count, int chunk, const Body& body) {
    unsigned threads = std::thread::hardware_concurrency();
    if (threads == 0) threads = 2;
    const int jobs = (count + chunk - 1) / chunk;
    if (threads > static_cast<unsigned>(jobs)) threads = static_cast<unsigned>(std::max(1, jobs));
    std::atomic<int> next(0);
    auto worker = [&]() {
        for (;;) {
            const int job = next.fetch_add(1);
            if (job >= jobs) return;
            const int end = std::min(count, (job + 1) * chunk);
            for (int i = job * chunk; i < end; ++i) body(i);
        }
    };
    if (threads <= 1) {
        worker();
        return;
    }
    std::vector<std::thread> pool;
    for (unsigned t = 1; t < threads; ++t) pool.push_back(std::thread(worker));
    worker();
    for (std::size_t t = 0; t < pool.size(); ++t) pool[t].join();
}

// The sum of n float32 values in numpy's order (its pairwise summation:
// below 8 values one after another; up to 128 in eight running sums joined
// as a tree).  A row of tone powers is summed this way in the original, and
// the order changes the last bit.
float numpySum(const float* a, int n) {
    if (n < 8) {
        float s = 0.0f;
        for (int i = 0; i < n; ++i) s += a[i];
        return s;
    }
    float r[8];
    for (int j = 0; j < 8; ++j) r[j] = a[j];
    int i = 8;
    for (; i + 8 <= n; i += 8)
        for (int j = 0; j < 8; ++j) r[j] += a[i + j];
    float s = ((r[0] + r[1]) + (r[2] + r[3])) + ((r[4] + r[5]) + (r[6] + r[7]));
    for (; i < n; ++i) s += a[i];
    return s;
}

// numpy's argmax: the first of equal maxima.
int argmax(const float* a, int n) {
    int best = 0;
    for (int i = 1; i < n; ++i)
        if (a[i] > a[best]) best = i;
    return best;
}

// Python's round() for the search span (ties to even; none occur here).
int pyRound(double v) { return static_cast<int>(std::nearbyint(v)); }

// The rows (symbols) of a level's 24 pilots.  They do not depend on the
// seed: 24 steps of (symbols - 2) / 24 in float32, as the tables are drawn.
std::vector<int> pilotRows(const Row& row) {
    const float inc = static_cast<float>(static_cast<double>(row.symbols - 2) / 24.0);
    float acc = 1.0f;
    std::vector<int> out;
    for (int i = 0; i < kPilots; ++i) {
        acc = acc + inc;
        out.push_back(static_cast<int>(acc) - 2);
    }
    return out;
}

// The checksum of VaraCore's crc16, a byte at a time (the seed search runs
// it some ten million times).
struct CrcTable {
    std::uint16_t t[256];
    CrcTable() {
        for (int b = 0; b < 256; ++b) {
            std::uint32_t crc = static_cast<std::uint32_t>(b) << 8;
            for (int i = 0; i < 8; ++i) crc = (crc & 0x8000) ? ((crc << 1) ^ 0x1021) & 0xFFFF : (crc << 1) & 0xFFFF;
            t[b] = static_cast<std::uint16_t>(crc);
        }
    }
    std::uint16_t operator()(const std::uint8_t* data, std::size_t n) const {
        std::uint32_t crc = 0xFFFF;
        for (std::size_t i = 0; i < n; ++i) crc = ((crc << 8) & 0xFFFF) ^ t[((crc >> 8) ^ data[i]) & 0xFF];
        return static_cast<std::uint16_t>(crc ^ 0xFFFF);
    }
};
const CrcTable& crcTable() {
    static const CrcTable table;
    return table;
}

// A generator draw, as VaraCore's drawFrom (kept here so the 65,536-state
// search inlines it): floor(float32(state / 2^24) * m), the product rounded
// to 24 significant bits, ties to even.
inline std::uint32_t draw(std::uint32_t& state, std::uint32_t m) {
    state = (state * Rnd::kMul + Rnd::kAdd) & 0xFFFFFF;
    const std::uint64_t product = static_cast<std::uint64_t>(state) * m;
    int shift = 0;
    while ((product >> shift) >= (1ull << 24)) ++shift;
    std::uint64_t rounded = product >> shift;
    if (shift > 0) {
        const std::uint64_t rest = product & ((1ull << shift) - 1), half = 1ull << (shift - 1);
        if (rest > half || (rest == half && (rounded & 1))) ++rounded;
    }
    return static_cast<std::uint32_t>((rounded << shift) >> 24);
}

// Advances the generator past one interleaver of n (drawn by rejection).
inline std::uint32_t skipPermutation(std::uint32_t state, int n, std::vector<std::uint8_t>& seen) {
    std::fill(seen.begin(), seen.begin() + n, 0);
    int count = 0;
    while (count < n) {
        const std::uint32_t v = draw(state, static_cast<std::uint32_t>(n));
        if (!seen[v]) {
            seen[v] = 1;
            ++count;
        }
    }
    return state;
}

// ------------------------------------------------------- pilot alignment --

// For every start row: the tuning offset at which most pilots carry their
// value (the strongest of the symbol's candidate tones), and how much of the
// candidate tones' power the pilot values hold there (the tie-break).
struct Alignment {
    std::vector<short> hits;
    std::vector<float> energy;
    std::vector<short> offset;
};

void alignPilots(const ToneGrid& grid, const std::vector<int>& bins, const Level& level, Alignment& a) {
    const int symbols = level.row.symbols - 1;
    const int nt = 1 << level.row.bps;
    const int lastStart = grid.rows - kSteps * symbols;
    a.hits.assign(static_cast<std::size_t>(std::max(0, lastStart)), 0);
    a.energy.assign(a.hits.size(), 0.0f);
    a.offset.assign(a.hits.size(), 0);
    if (lastStart <= 0) return;
    // Search +-60 Hz, in quarter tone bins.
    const int span = pyRound(60.0 / (3000.0 / level.row.sps) * kOversample);
    const int offsets = 2 * span + 1;
    // Columns of each pilot's candidate tones at each offset.
    std::vector<int> cols(static_cast<std::size_t>(offsets * kPilots * nt));
    for (int o = 0; o < offsets; ++o)
        for (int p = 0; p < kPilots; ++p)
            for (int t = 0; t < nt; ++t)
                cols[static_cast<std::size_t>((o * kPilots + p) * nt + t)] =
                    bins[static_cast<std::size_t>(level.pilotAt[static_cast<std::size_t>(p)] * nt + t)] * kOversample - grid.lo + (o - span);
    parallelFor(lastStart, 256, [&](int start) {
        float e[16];
        short bestHits = 0;
        float bestEnergy = 0.0f;
        short bestOffset = 0;
        for (int o = 0; o < offsets; ++o) {
            short hits = 0;
            float energy = 0.0f;
            for (int p = 0; p < kPilots; ++p) {
                const float* row = grid.row(start + kSteps * level.pilotAt[static_cast<std::size_t>(p)]);
                const int* c = &cols[static_cast<std::size_t>((o * kPilots + p) * nt)];
                for (int t = 0; t < nt; ++t) e[t] = row[c[t]];
                const int value = level.pilotValue[static_cast<std::size_t>(p)];
                if (argmax(e, nt) == value) ++hits;
                energy += e[value] / (numpySum(e, nt) + 1e-20f);
            }
            // Offsets are tried from the lowest up: a later one wins only by
            // more pilots, or as many with more power on them.
            if (hits > bestHits || (hits == bestHits && energy > bestEnergy)) {
                bestHits = hits;
                bestEnergy = energy;
                bestOffset = static_cast<short>(o - span);
            }
        }
        a.hits[static_cast<std::size_t>(start)] = bestHits;
        a.energy[static_cast<std::size_t>(start)] = bestEnergy;
        a.offset[static_cast<std::size_t>(start)] = bestOffset;
    });
}

// The start rows to try, best first: by pilots matched, then by the share of
// power on them (float32, as the original scores them).  Only rows with at
// least 14 pilots are kept, which is where the original stops walking.
std::vector<int> rankStarts(const Alignment& a) {
    const std::size_t n = a.hits.size();
    std::vector<float> score(n);
    std::vector<int> order;
    for (std::size_t i = 0; i < n; ++i) {
        score[i] = static_cast<float>(a.hits[i]) + a.energy[i] / 24.0f;
        if (a.hits[i] >= kMinHits) order.push_back(static_cast<int>(i));
    }
    std::stable_sort(order.begin(), order.end(), [&](int x, int y) {
        return score[static_cast<std::size_t>(x)] > score[static_cast<std::size_t>(y)];
    });
    return order;
}

bool nearTaken(int start, const std::vector<int>& taken, int half) {
    for (std::size_t i = 0; i < taken.size(); ++i)
        if (std::abs(start - taken[i]) < half) return true;
    return false;
}

// ---------------------------------------------------------------- decoding --

// The soft bits of the frame at one position, for one bit order, and (once)
// the tone received per symbol.
struct Soft {
    std::vector<float> energy;   // data symbols x 2^bps, normalised amplitudes
    int dataSymbols;
};

void frameEnergy(const ToneGrid& grid, const std::vector<int>& bins, const Level& level, int start, int offset,
                 Soft& soft, std::vector<int>* tones) {
    const int symbols = level.row.symbols - 1;
    const int nt = 1 << level.row.bps;
    // A steady carrier or birdie sits in one tone bin for the whole frame and
    // would win every symbol whose candidate tones include it.  The frame's
    // own tones hop, so the median of each column over the frame's rows is
    // what is always there: take it away before comparing tones.
    std::vector<float> floorOf(static_cast<std::size_t>(grid.cols), 0.0f);
    std::vector<std::uint8_t> known(static_cast<std::size_t>(grid.cols), 0);
    std::vector<float> column(static_cast<std::size_t>(symbols));
    std::vector<std::uint8_t> isPilot(static_cast<std::size_t>(symbols), 0);
    for (std::size_t p = 0; p < level.pilotAt.size(); ++p) isPilot[static_cast<std::size_t>(level.pilotAt[p])] = 1;
    std::vector<float> energy(static_cast<std::size_t>(symbols * nt));
    for (int s = 0; s < symbols; ++s) {
        const float* row = grid.row(start + kSteps * s);
        for (int t = 0; t < nt; ++t) {
            const int c = bins[static_cast<std::size_t>(s * nt + t)] * kOversample - grid.lo + offset;
            if (!known[static_cast<std::size_t>(c)]) {
                for (int r = 0; r < symbols; ++r) column[static_cast<std::size_t>(r)] = grid.at(start + kSteps * r, c);
                floorOf[static_cast<std::size_t>(c)] = median(column);
                known[static_cast<std::size_t>(c)] = 1;
            }
            energy[static_cast<std::size_t>(s * nt + t)] = std::max(0.0f, row[c] - floorOf[static_cast<std::size_t>(c)]);
        }
    }
    if (tones) {
        tones->assign(static_cast<std::size_t>(symbols), -1);
        for (int s = 0; s < symbols; ++s) {
            const float* e = &energy[static_cast<std::size_t>(s * nt)];
            const int t = argmax(e, nt);
            if (e[t] > 0.0f) (*tones)[static_cast<std::size_t>(s)] = bins[static_cast<std::size_t>(s * nt + t)];
        }
    }
    // Amplitudes of the data symbols, scaled by their median.
    soft.energy.clear();
    for (int s = 0; s < symbols; ++s) {
        if (isPilot[static_cast<std::size_t>(s)]) continue;
        for (int t = 0; t < nt; ++t) soft.energy.push_back(std::sqrt(energy[static_cast<std::size_t>(s * nt + t)]));
    }
    soft.dataSymbols = static_cast<int>(soft.energy.size()) / nt;
    const float scale = median(soft.energy) + 1e-20f;
    for (std::size_t i = 0; i < soft.energy.size(); ++i) soft.energy[i] = soft.energy[i] / scale;
}

// Soft bits for one bit order: for each bit, the strongest tone whose value
// has it set less the strongest whose value has it clear (values are sent
// Gray coded).  Returns the n received values in on-air order.
std::vector<double> softBits(const Soft& soft, const Level& level, bool msbFirst) {
    const int bps = level.row.bps, nt = 1 << bps;
    std::vector<double> received;
    received.reserve(static_cast<std::size_t>(soft.dataSymbols * bps));
    for (int s = 0; s < soft.dataSymbols && static_cast<int>(received.size()) < level.n; ++s) {
        const float* e = &soft.energy[static_cast<std::size_t>(s * nt)];
        for (int b = 0; b < bps; ++b) {
            const int shift = msbFirst ? bps - 1 - b : b;
            float one = -1.0f, zero = -1.0f;   // amplitudes are >= 0
            for (int v = 0; v < nt; ++v) {
                const float a = e[kGray[v]];
                if ((v >> shift) & 1) one = std::max(one, a);
                else zero = std::max(zero, a);
            }
            received.push_back(static_cast<double>(one - zero));
        }
    }
    received.resize(static_cast<std::size_t>(level.n), 0.0);
    return received;
}

// The turbo decoder's information bits from received values (on-air order).
std::vector<std::uint8_t> decodeBits(const std::vector<double>& received, const Level& level) {
    std::vector<double> coded(static_cast<std::size_t>(level.n), 0.0);
    for (int i = 0; i < level.n; ++i) coded[static_cast<std::size_t>(level.channel[static_cast<std::size_t>(i)])] = received[static_cast<std::size_t>(i)];
    return turboDecode(coded, level);
}

}  // namespace

// ------------------------------------------------------------- the grid --

ToneGrid ToneCache::power(int sps, int first, int last) {
    const int length = 16 * sps;                       // samples per symbol at 48 kHz
    const int hop = length / kSteps, size = length * kOversample;
    const int lo = (first - 4) * kOversample, hi = (last + 5) * kOversample;
    // The audio band, 150-3100 Hz, in quarter bins: computed once for every
    // level of this symbol length.
    int wideLo = (150 * sps / 3000) * kOversample, wideHi = (3100 * sps / 3000 + 1) * kOversample;
    std::map<int, Entry>::iterator it = bySps_.find(sps);
    if (it == bySps_.end() || lo < it->second.wideLo || hi > it->second.wideHi) {
        if (it != bySps_.end()) {
            wideLo = std::min(wideLo, it->second.wideLo);
            wideHi = std::max(wideHi, it->second.wideHi);
        }
        wideLo = std::min(lo, wideLo);
        wideHi = std::max(hi, wideHi);
        Entry& e = bySps_[sps];
        const Audio& x = *x_;
        const int count = x.size() > static_cast<std::size_t>(length)
                              ? static_cast<int>((x.size() - static_cast<std::size_t>(length)) / static_cast<std::size_t>(hop))
                              : 0;  // audio shorter than one window gives no rows
        const int width = wideHi - wideLo;
        e.rows = count;
        e.wideLo = wideLo;
        e.wideHi = wideHi;
        e.power.assign(static_cast<std::size_t>(count) * static_cast<std::size_t>(width), 0.0f);
        const Fft plan(static_cast<std::size_t>(size));
        std::vector<float>& out = e.power;
        // Each row: |rfft(16 sps samples, zero-padded to 4x)|^2 over the band.
        const int rowsPerJob = 64;
        parallelFor((count + rowsPerJob - 1) / rowsPerJob, 1, [&](int job) {
            std::vector<Cd> buf(static_cast<std::size_t>(size));
            const int end = std::min(count, (job + 1) * rowsPerJob);
            for (int r = job * rowsPerJob; r < end; ++r) {
                const float* frame = &x[static_cast<std::size_t>(r) * static_cast<std::size_t>(hop)];
                for (int i = 0; i < length; ++i) buf[static_cast<std::size_t>(i)] = Cd(static_cast<double>(frame[i]), 0.0);
                std::fill(buf.begin() + length, buf.end(), Cd(0.0, 0.0));
                plan.transform(&buf[0], false);
                float* dst = &out[static_cast<std::size_t>(r) * static_cast<std::size_t>(width)];
                for (int k = 0; k < width; ++k) {
                    const Cd& v = buf[static_cast<std::size_t>(wideLo + k)];
                    // numpy: abs() of the complex value in float32, then squared.
                    const float mag = static_cast<float>(std::hypot(v.real(), v.imag()));
                    dst[k] = mag * mag;
                }
            }
        });
        it = bySps_.find(sps);
    }
    const Entry& e = it->second;
    ToneGrid g;
    g.rows = e.rows;
    g.stride = e.wideHi - e.wideLo;
    g.cols = hi - lo;
    g.lo = lo;
    g.data = e.power.empty() ? 0 : &e.power[static_cast<std::size_t>(lo - e.wideLo)];
    return g;
}

// ------------------------------------------------------------ the receiver --

std::vector<int> toneBins(const Level& level) {
    const int symbols = level.row.symbols - 1, nt = 1 << level.row.bps;
    const int nbins = level.row.last - level.row.first + 1;
    std::vector<int> out(static_cast<std::size_t>(symbols * nt));
    for (int s = 0; s < symbols; ++s)
        for (int t = 0; t < nt; ++t)
            out[static_cast<std::size_t>(s * nt + t)] =
                level.row.first + (level.hops[static_cast<std::size_t>(s)] + level.row.step * t - level.row.first) % nbins;
    return out;
}

std::vector<FskPosition> findPositions(const ToneGrid& grid, const std::vector<int>& bins, const Level& level) {
    std::vector<FskPosition> out;
    Alignment a;
    alignPilots(grid, bins, level, a);
    const std::vector<int> order = rankStarts(a);
    const int half = kSteps * (level.row.symbols - 1) / 2;
    std::vector<int> taken;
    for (std::size_t i = 0; i < order.size(); ++i) {
        const int start = order[i];
        if (nearTaken(start, taken, half)) continue;
        taken.push_back(start);
        FskPosition p;
        p.start = start;
        p.offset = a.offset[static_cast<std::size_t>(start)];
        p.hits = a.hits[static_cast<std::size_t>(start)];
        out.push_back(p);
    }
    return out;
}

bool decodeFskAt(const ToneGrid& grid, const std::vector<int>& bins, const Level& level,
                 const std::vector<std::uint8_t>& white, int start, int offset, bool acceptClean,
                 std::vector<std::uint8_t>& bytes, bool& verified, std::vector<int>* tones) {
    Soft soft;
    frameEnergy(grid, bins, level, start, offset, soft, tones);
    const std::size_t usable = static_cast<std::size_t>(level.frameBytes) * 8;
    // The bits of a symbol's value may go most or least significant first;
    // whichever gives a valid checksum is right.
    for (int order = 0; order < 2; ++order) {
        const bool msbFirst = order == 0;
        const std::vector<double> received = softBits(soft, level, msbFirst);
        const std::vector<std::uint8_t> bits = decodeBits(received, level);
        std::vector<std::uint8_t> plain(usable, 0);
        for (std::size_t i = 0; i < usable && i < bits.size(); ++i) plain[i] = static_cast<std::uint8_t>(bits[i] ^ white[i]);
        const std::vector<std::uint8_t> frame = packBits(plain, usable);
        if (frame.size() >= 2 &&
            crc16(frame.empty() ? 0 : &frame[0], frame.size() - 2) == ((static_cast<unsigned>(frame[frame.size() - 2]) << 8) | frame.back())) {
            bytes = frame;
            verified = true;
            return true;
        }
        if (acceptClean && msbFirst) {
            // Some stations send frames whose checksum does not follow the
            // usual rule.  If re-encoding what was decoded reproduces every
            // on-air bit, the frame was received exactly as sent: report it,
            // marked as unverified.
            const std::vector<std::uint8_t> again = turboEncode(bits, level);
            bool same = true;
            for (int i = 0; i < level.n && same; ++i)
                if ((again[static_cast<std::size_t>(i)] != 0) != (received[static_cast<std::size_t>(i)] > 0)) same = false;
            if (same) {
                bytes = frame;
                verified = false;
                return true;
            }
        }
    }
    return false;
}

void decodeFskRaw(const ToneGrid& grid, const std::vector<int>& bins, const Level& level, int start, int offset,
                  std::vector<std::uint8_t> out[2]) {
    Soft soft;
    frameEnergy(grid, bins, level, start, offset, soft, 0);
    const std::size_t usable = static_cast<std::size_t>(level.frameBytes) * 8;
    for (int order = 0; order < 2; ++order) {
        std::vector<std::uint8_t> bits = decodeBits(softBits(soft, level, order == 0), level);
        bits.resize(usable, 0);
        out[order] = bits;
    }
}

std::vector<Frame> findFskFrames(ToneCache& cache, const Level& level, const std::vector<std::uint8_t>& white,
                                 bool acceptClean) {
    std::vector<Frame> frames;
    const Row& row = level.row;
    const ToneGrid grid = cache.power(row.sps, row.first, row.last);
    const std::vector<int> bins = toneBins(level);
    Alignment a;
    alignPilots(grid, bins, level, a);
    if (a.hits.empty()) return frames;
    const std::vector<int> order = rankStarts(a);
    const int half = kSteps * (row.symbols - 1) / 2;
    const double hop = 16.0 * row.sps / kSteps;
    std::vector<int> taken;
    // Best positions first; a position within half a frame of one already
    // decoded is the same frame seen a little off.
    for (std::size_t i = 0; i < order.size(); ++i) {
        const int start = order[i];
        if (nearTaken(start, taken, half)) continue;
        Frame f;
        const int offset = a.offset[static_cast<std::size_t>(start)];
        if (!decodeFskAt(grid, bins, level, white, start, offset, acceptClean, f.bytes, f.verified, &f.tones)) continue;
        taken.push_back(start);
        f.when = start * hop / kRate;
        f.offsetHz = offset * (3000.0 / row.sps) / kOversample;
        f.quality = a.hits[static_cast<std::size_t>(start)];
        f.bandwidth = level.bandwidth;
        f.level = level.number;
        f.span = (row.symbols - 1) * 16.0 * row.sps / kRate;
        frames.push_back(f);
    }
    std::stable_sort(frames.begin(), frames.end(), [](const Frame& x, const Frame& y) { return x.when < y.when; });
    return frames;
}

// ------------------------------------------------------ learning the seeds --

void strongestTone(ToneCache& cache, const Row& row, std::vector<int>& tone, std::vector<std::uint8_t>& clear) {
    const ToneGrid g = cache.power(row.sps, row.first, row.last);
    tone.assign(static_cast<std::size_t>(g.rows), 0);
    clear.assign(static_cast<std::size_t>(g.rows), 0);
    std::vector<float> values(static_cast<std::size_t>(g.cols));
    for (int r = 0; r < g.rows; ++r) {
        const float* p = g.row(r);
        const int top = argmax(p, g.cols);
        tone[static_cast<std::size_t>(r)] = top + g.lo;
        values.assign(p, p + g.cols);
        // A tone standing out of the noise.
        clear[static_cast<std::size_t>(r)] = p[top] > 8.0f * median(values) ? 1 : 0;
    }
}

std::vector<int> scoreTableStates(int number, const std::vector<int>& tone, const std::vector<std::uint8_t>& clear) {
    std::vector<int> out(kMixes, 0);
    const std::vector<Row>& all = rows(500);
    if (number < 1 || number > 3) return out;
    const Row& target = all[static_cast<std::size_t>(number - 1)];
    const std::vector<int> pilotAt = pilotRows(target);   // where the pilots sit does not depend on the seed
    const int span = static_cast<int>(tone.size()) - kSteps * (target.symbols - 1);
    if (span <= 0) return out;
    // Only instants where clear tones sit at most of the pilot positions can
    // be the start of a frame.
    std::vector<int> present(static_cast<std::size_t>(span), 0);
    for (int p = 0; p < kPilots; ++p)
        for (int s = 0; s < span; ++s) present[static_cast<std::size_t>(s)] += clear[static_cast<std::size_t>(kSteps * pilotAt[static_cast<std::size_t>(p)] + s)];
    std::vector<int> starts;
    for (int s = 0; s < span; ++s)
        if (present[static_cast<std::size_t>(s)] >= 16) starts.push_back(s);
    if (starts.size() > 40000) {
        std::stable_sort(starts.begin(), starts.end(), [&](int a, int b) {
            return present[static_cast<std::size_t>(a)] > present[static_cast<std::size_t>(b)];
        });
        starts.resize(40000);
    }
    if (starts.empty()) return out;
    const int positions = static_cast<int>(starts.size());
    // The clear tone at each pilot of each position, indexed the other way
    // round: for each pilot and quarter bin, the positions that have it.  A
    // candidate state then touches only the positions near its pilot tones
    // instead of every position for every pilot.
    int minTone = 1 << 30, maxTone = -1;
    for (int p = 0; p < kPilots; ++p)
        for (int j = 0; j < positions; ++j) {
            const std::size_t i = static_cast<std::size_t>(starts[static_cast<std::size_t>(j)] + kSteps * pilotAt[static_cast<std::size_t>(p)]);
            if (clear[i]) {
                minTone = std::min(minTone, tone[i]);
                maxTone = std::max(maxTone, tone[i]);
            }
        }
    if (maxTone < 0) return out;
    const int width = maxTone - minTone + 1;
    std::vector<std::vector<int> > first(static_cast<std::size_t>(kPilots), std::vector<int>(static_cast<std::size_t>(width + 1), 0));
    std::vector<std::vector<int> > list(static_cast<std::size_t>(kPilots));
    for (int p = 0; p < kPilots; ++p) {
        std::vector<int>& head = first[static_cast<std::size_t>(p)];
        std::vector<int> tones(static_cast<std::size_t>(positions), -1);
        for (int j = 0; j < positions; ++j) {
            const std::size_t i = static_cast<std::size_t>(starts[static_cast<std::size_t>(j)] + kSteps * pilotAt[static_cast<std::size_t>(p)]);
            if (clear[i]) {
                tones[static_cast<std::size_t>(j)] = tone[i] - minTone;
                ++head[static_cast<std::size_t>(tone[i] - minTone + 1)];
            }
        }
        for (int v = 0; v < width; ++v) head[static_cast<std::size_t>(v + 1)] += head[static_cast<std::size_t>(v)];
        std::vector<int> fill(head.begin(), head.end() - 1);
        list[static_cast<std::size_t>(p)].resize(static_cast<std::size_t>(head[static_cast<std::size_t>(width)]));
        for (int j = 0; j < positions; ++j)
            if (tones[static_cast<std::size_t>(j)] >= 0)
                list[static_cast<std::size_t>(p)][static_cast<std::size_t>(fill[static_cast<std::size_t>(tones[static_cast<std::size_t>(j)])]++)] = j;
    }
    // Per level: coded and information bits, and the tone-shift layout.
    struct Layout { int coded, info, symbols, first, last, step, bps; };
    std::vector<Layout> layout;
    for (int r = 0; r < number; ++r) {
        const Row& row = all[static_cast<std::size_t>(r)];
        Layout l = {codedBits(row), infoBits(row), row.symbols, row.first, row.last, row.step, row.bps};
        layout.push_back(l);
    }
    const int nbins = target.last - target.first + 1;
    // One job per 256 candidate states: each thread keeps its own buffers.
    parallelFor(kMixes / 256, 1, [&](int job) {
        std::vector<std::uint8_t> seen(8192);
        std::vector<int> hops(512), values(kPilots), count(static_cast<std::size_t>(positions), 0);
        for (int mix = job * 256; mix < (job + 1) * 256; ++mix) {
            // Draw the tables of levels 1..number exactly as buildLevels does,
            // skipping the interleavers' contents.
            std::uint32_t state = Rnd::kResetLowByte | (static_cast<std::uint32_t>(mix) << 8);
            for (std::size_t r = 0; r < layout.size(); ++r) {
                const Layout& l = layout[r];
                state = skipPermutation(state, l.coded, seen);
                state = skipPermutation(state, l.info, seen);
                const int bins = l.last - l.first + 1;
                const int choices = l.step > 1 ? bins / l.step + 1 : bins;
                for (int i = 0; i < l.symbols - 1; ++i)
                    hops[static_cast<std::size_t>(i)] =
                        l.first + ((l.step > 1 && i % 2 == 0) ? 1 : 0) + l.step * static_cast<int>(draw(state, static_cast<std::uint32_t>(choices)));
                for (int p = 0; p < kPilots; ++p)
                    values[static_cast<std::size_t>(p)] = ((1 << l.bps) / 8) * static_cast<int>(draw(state, 8));
            }
            // Count, for every position, the pilots whose clear tone is within
            // 3 quarter bins of where this state puts them; keep the best.
            int best = 0;
            for (int p = 0; p < kPilots; ++p) {
                const int want = (target.first + (hops[static_cast<std::size_t>(pilotAt[static_cast<std::size_t>(p)])] +
                                                  target.step * values[static_cast<std::size_t>(p)] - target.first) % nbins) * kOversample - minTone;
                const int a = std::max(0, want - 3), b = std::min(width - 1, want + 3);
                if (a > b) continue;
                const std::vector<int>& head = first[static_cast<std::size_t>(p)];
                const int* items = list[static_cast<std::size_t>(p)].empty() ? 0 : &list[static_cast<std::size_t>(p)][0];
                for (int k = head[static_cast<std::size_t>(a)]; k < head[static_cast<std::size_t>(b + 1)]; ++k)
                    best = std::max(best, ++count[static_cast<std::size_t>(items[k])]);
            }
            for (int p = 0; p < kPilots; ++p) {   // clear the counts touched
                const int want = (target.first + (hops[static_cast<std::size_t>(pilotAt[static_cast<std::size_t>(p)])] +
                                                  target.step * values[static_cast<std::size_t>(p)] - target.first) % nbins) * kOversample - minTone;
                const int a = std::max(0, want - 3), b = std::min(width - 1, want + 3);
                if (a > b) continue;
                const std::vector<int>& head = first[static_cast<std::size_t>(p)];
                for (int k = head[static_cast<std::size_t>(a)]; k < head[static_cast<std::size_t>(b + 1)]; ++k)
                    count[static_cast<std::size_t>(list[static_cast<std::size_t>(p)][static_cast<std::size_t>(k)])] = 0;
            }
            out[static_cast<std::size_t>(mix)] = best;
        }
    });
    return out;
}

std::vector<int> crcPass(const std::vector<std::vector<std::uint8_t> >& framesBits) {
    std::vector<int> passed(kMixes, 0);
    if (framesBits.empty()) return passed;
    const std::size_t usable = framesBits[0].size(), nbytes = usable / 8;
    if (nbytes < 2) return passed;
    const CrcTable& crc = crcTable();
    parallelFor(kMixes, 1024, [&](int mix) {
        // The whitening bits of this state: the top bit of each next state
        // (a draw of 2 is never rounded: the product has one bit to spare).
        std::vector<std::uint8_t> white(usable), bytes(nbytes);
        std::uint32_t s = Rnd::kResetLowByte | (static_cast<std::uint32_t>(mix) << 8);
        for (std::size_t i = 0; i < usable; ++i) {
            s = (s * Rnd::kMul + Rnd::kAdd) & 0xFFFFFF;
            white[i] = static_cast<std::uint8_t>(s >> 23);
        }
        int count = 0;
        for (std::size_t f = 0; f < framesBits.size(); ++f) {
            const std::vector<std::uint8_t>& bits = framesBits[f];
            for (std::size_t k = 0; k < nbytes; ++k) {
                unsigned v = 0;
                for (int b = 0; b < 8; ++b) v = (v << 1) | ((bits[k * 8 + static_cast<std::size_t>(b)] ^ white[k * 8 + static_cast<std::size_t>(b)]) & 1);
                bytes[k] = static_cast<std::uint8_t>(v);
            }
            if (crc(&bytes[0], nbytes - 2) == ((static_cast<unsigned>(bytes[nbytes - 2]) << 8) | bytes[nbytes - 1])) ++count;
        }
        passed[static_cast<std::size_t>(mix)] = count;
    });
    return passed;
}

namespace {

std::string pairsText(const std::vector<std::pair<int, int> >& pairs) {
    // As Python prints a list of tuples: [(2, 3), (1, 3)]
    std::string s = "[";
    for (std::size_t i = 0; i < pairs.size(); ++i) {
        if (i) s += ", ";
        s += "(" + std::to_string(pairs[i].first) + ", " + std::to_string(pairs[i].second) + ")";
    }
    return s + "]";
}

// One way of reading the frames: a table seed, a whitening seed, how many
// frames pass the checksum with them and how many of those also have
// empty padding.  Ordered as the original sorts them (descending tuples).
struct Answer {
    int tidy, top;
    std::uint32_t table, white;
    bool operator>(const Answer& o) const {
        if (tidy != o.tidy) return tidy > o.tidy;
        if (top != o.top) return top > o.top;
        if (table != o.table) return table > o.table;
        return white > o.white;
    }
};

}  // namespace

bool learnSeeds(const Audio& x, const std::function<void(const std::string&)>& say, std::uint32_t& tableState,
                std::uint32_t& whiteState, SeedSearch* keep,
                const std::function<void(int, int, const std::string&)>& progress) {
    // Pilots alone do not single out the table seed: tables are drawn by
    // rejection, so seed states a few hundred draws apart finish their
    // interleavers on the same draw and share the hop pattern and pilots
    // that follow.  They differ in the interleavers, so each tied candidate
    // is used to decode the frames, and only the true one yields bits for
    // which some whitening seed makes the checksums pass.
    ToneCache cache(x);
    const std::vector<Row>& all = rows(500);
    char line[512];
    for (int number = 1; number <= 3; ++number) {
        const Row& row = all[static_cast<std::size_t>(number - 1)];
        if (progress) progress(number - 1, 3, "finding the seeds: 65,536 candidates against level " + std::to_string(number) + " frames");
        std::vector<int> tone;
        std::vector<std::uint8_t> clear;
        strongestTone(cache, row, tone, clear);
        const std::vector<int> hits = scoreTableStates(number, tone, clear);
        if (keep) {
            keep->hits = hits;   // for the display: how every candidate scored
            keep->level = number;
        }
        const int best = *std::max_element(hits.begin(), hits.end());
        std::vector<std::uint32_t> tied;
        int others = 0;
        for (int mix = 0; mix < kMixes; ++mix) {
            if (hits[static_cast<std::size_t>(mix)] == best) tied.push_back(Rnd::kResetLowByte | (static_cast<std::uint32_t>(mix) << 8));
            else others = std::max(others, hits[static_cast<std::size_t>(mix)]);
        }
        std::snprintf(line, sizeof line, "  level %d pilots: %d of 65,536 table seed states line up %d of 24 (the rest at most %d)",
                      number, static_cast<int>(tied.size()), best, others);
        say(line);
        if (best < 18 || tied.size() > 400) continue;
        std::shared_ptr<const std::vector<Level> > first = buildLevels(number, tied[0]);
        const Level& level = (*first)[static_cast<std::size_t>(number - 1)];
        const ToneGrid grid = cache.power(row.sps, row.first, row.last);
        const std::vector<int> bins = toneBins(level);
        std::vector<FskPosition> positions = findPositions(grid, bins, level);
        if (positions.size() > 8) positions.resize(8);
        const int npos = static_cast<int>(positions.size());
        if (npos < 2) {
            std::snprintf(line, sizeof line, "  level %d: %d frame position(s); two frames are needed to settle the seeds", number, npos);
            say(line);
            continue;
        }
        std::vector<Answer> answers;
        for (std::size_t c = 0; c < tied.size(); ++c) {
            std::shared_ptr<const std::vector<Level> > tables = buildLevels(number, tied[c]);
            const Level& candidate = (*tables)[static_cast<std::size_t>(number - 1)];
            // Decoded with the first candidate's tone bins, as the original does
            // (tied states share their hop pattern).
            std::vector<std::vector<std::uint8_t> > decoded[2];
            for (int p = 0; p < npos; ++p) {
                std::vector<std::uint8_t> both[2];
                decodeFskRaw(grid, bins, candidate, positions[static_cast<std::size_t>(p)].start, positions[static_cast<std::size_t>(p)].offset, both);
                decoded[0].push_back(both[0]);
                decoded[1].push_back(both[1]);
            }
            for (int order = 0; order < 2; ++order) {
                const std::vector<int> passed = crcPass(decoded[order]);
                const int top = *std::max_element(passed.begin(), passed.end());
                if (top < 2) continue;
                // The checksum is linear: a wrong whitening sequence that
                // differs from the right one by a valid checksum word passes
                // on every frame of this length.  The frame layout settles it:
                // a payload shorter than the frame is followed by 0x14, one
                // marker byte and zeros, and only the true whitening leaves
                // those zeros zero.
                for (int mix = 0; mix < kMixes; ++mix) {
                    if (passed[static_cast<std::size_t>(mix)] != top) continue;
                    const std::uint32_t whiteCandidate = Rnd::kResetLowByte | (static_cast<std::uint32_t>(mix) << 8);
                    const std::vector<std::uint8_t> white = whitening(static_cast<std::size_t>(candidate.frameBytes) * 8, whiteCandidate);
                    int tidy = 0;
                    for (int p = 0; p < npos; ++p) {
                        const std::vector<std::uint8_t>& bits = decoded[order][static_cast<std::size_t>(p)];
                        std::vector<std::uint8_t> plain(bits.size());
                        for (std::size_t i = 0; i < bits.size(); ++i) plain[i] = static_cast<std::uint8_t>(bits[i] ^ white[i]);
                        const std::vector<std::uint8_t> frame = packBits(plain, plain.size());
                        if (!crcOk(frame)) continue;
                        const int control = frame[frame.size() - 3];
                        if (control & 1) continue;   // a full frame: no padding to judge by
                        const int fieldLen = static_cast<int>(frame.size()) - 3;
                        const int limit = fieldLen - ((control & 2) ? 1 : 0);   // a next-level byte sits last
                        int end = -1;
                        for (int i = limit - 1; i >= 0; --i)
                            if (frame[static_cast<std::size_t>(i)] == 0x14) {
                                end = i;
                                break;
                            }
                        if (end < 0) continue;
                        bool empty = true;
                        for (int i = end + 2; i < limit; ++i)
                            if (frame[static_cast<std::size_t>(i)]) empty = false;
                        if (empty) ++tidy;
                    }
                    Answer a = {tidy, top, tied[c], whiteCandidate};
                    answers.push_back(a);
                }
            }
        }
        std::stable_sort(answers.begin(), answers.end(), [](const Answer& a, const Answer& b) { return a > b; });
        if (!answers.empty() && answers[0].tidy >= 2 && (answers.size() == 1 || answers[0].tidy > answers[1].tidy)) {
            std::snprintf(line, sizeof line,
                          "  of those %d table seeds and %d seed pairs that pass the checksums, one also leaves the frames' padding empty (%d of %d frames)",
                          static_cast<int>(tied.size()), static_cast<int>(answers.size()), answers[0].tidy, npos);
            say(line);
            tableState = answers[0].table;
            whiteState = answers[0].white;
            return true;
        }
        std::vector<Answer> same;
        if (!answers.empty() && answers[0].tidy >= 2)
            for (std::size_t i = 0; i < answers.size(); ++i)
                if (answers[i].tidy == answers[0].tidy && answers[i].top == answers[0].top) same.push_back(answers[i]);
        std::set<std::uint32_t> whites;
        for (std::size_t i = 0; i < same.size(); ++i) whites.insert(same[i].white);
        if (!same.empty() && whites.size() == 1) {
            // Several table seeds decode every frame identically: they differ
            // only in the tables of earlier levels, which this recording does
            // not exercise.  Take the one with the smallest seeding number
            // (the first such, as Python's min() does).
            std::size_t chosen = 0;
            int smallest = 0;
            for (std::size_t i = 0; i < same.size(); ++i) {
                const std::vector<int> numbers = seedingNumbers(same[i].table);
                const int v = numbers.empty() ? (1 << 30) : numbers[0];
                if (i == 0 || v < smallest) {
                    smallest = v;
                    chosen = i;
                }
            }
            std::snprintf(line, sizeof line,
                          "  %d table seeds give identical level %d tables and all decode the frames (%d of %d); they differ only below level %d, "
                          "which this recording cannot settle. Using the one with the smallest seeding number.",
                          static_cast<int>(same.size()), number, same[chosen].top, npos, number);
            say(line);
            tableState = same[chosen].table;
            whiteState = same[chosen].white;
            return true;
        }
        std::vector<std::pair<int, int> > shown;
        for (std::size_t i = 0; i < answers.size() && i < 4; ++i) shown.push_back(std::make_pair(answers[i].tidy, answers[i].top));
        say("  level " + std::to_string(number) + ": the tie could not be settled; best seed pairs (frames with empty padding, frames passing): " +
            pairsText(shown));
    }
    return false;
}

}  // namespace vara
}  // namespace dec
