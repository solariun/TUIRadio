// ============================================================================
//  TUIRadio - a terminal software-defined radio receiver, in C++11.
//  SPDX-License-Identifier: GPL-3.0-or-later
// ----------------------------------------------------------------------------
//  File:   src/decoders/vara/VaraControl.cpp
//  Layer:  Decoders (VARA HF)
//
//  What this file does
//  -------------------
//  Control frames, sessions, two-tone frames, connect requests, the Morse
//  identification and the tuning tone of VaraControl.h.
//
//  How it fits in
//  --------------
//  C++11 port of the corresponding parts of vara-by-ear's
//  vara_turbo_decode.py (MIT, github.com/whatthebaud/vara-by-ear).  The
//  numerical steps follow numpy / scipy as the original uses them
//  (tone_power, oaconvolve "same", resample_poly, a Butterworth band-pass
//  run with sosfiltfilt), written out here so that nothing else is needed.
//
//  Contributing
//  ------------
//  Where the original's result depends on the order things are met in
//  (Python dicts keep insertion order; sorts are stable), the containers
//  here keep that order on purpose: a later codeword overwrites an earlier
//  label, ties go to the first candidate.  Keep it so.
// ============================================================================
#include "VaraControl.h"

#include <algorithm>
#include <cmath>
#include <complex>
#include <cstdarg>
#include <cstdio>
#include <cstdlib>
#include <map>
#include <set>
#include <thread>
#include <unordered_map>
#include <utility>

#include "VaraCore.h"
#include "VaraDsp.h"

namespace dec {
namespace vara {

namespace {

const double kPi = 3.14159265358979323846;

// ------------------------------------------------------------- the tables --

// Codeword symbols and tones per symbol of each format.
const int kFormatSymbols[3] = {31, 15, 7};
const int kFormatTones[3] = {1, 1, 2};
// Tone families: how many comb bases, and the first base's bin.  A tone is
// base + 2 * (0..6), one bin higher on even-numbered symbols outside family 1.
const int kFamilyCount[4] = {0, 2, 5, 6};
const int kFamilyFirst[4] = {0, 50, 29, 22};

// The control analysis: one symbol is 2048 samples (128 at 3 kHz, x16),
// examined every eighth of a symbol at a quarter of a tone spacing.
const int kSteps = 8;
const int kOversample = 4;
const int kSymbolSamples = 2048;
const int kHop = kSymbolSamples / kSteps;
const double kStepSeconds = kHop / kRate;  // seconds per analysis step

// The two sides of a session draw from reseeds offset by these.
enum Side { kCaller = 0, kAnswerer = 1 };
const char* const kSideName[2] = {"caller", "answerer"};
const long long kSide[2] = {50, 278};
const long long kConnectSide[2] = {850, 1078};

// A connect request: the first of its five codes, its bandwidth, the term
// added to the seed it is drawn from, and its tone family.
struct ConnectRequest {
    int first, bandwidth;
    long long term;
    int family;
};
const ConnectRequest kConnectRequest[3] = {{26, 2300, 0, 2}, {31, 500, 7, 1}, {36, 2750, 8, 2}};

struct CodeNames {
    std::string name[59];
    CodeNames() {
        const char* fixed[][2] = {{"1", "ACK, stay at level"},
                                  {"2", "NACK (frame lost)"},
                                  {"3", "QRT (disconnect, Morse ID follows)"},
                                  {"5", "ACK, up 2 levels"},
                                  {"6", "ACK, down 1 level"},
                                  {"7", "ACK, up 1 level"},
                                  {"8", "ACK, up 3 levels"},
                                  {"9", "ACK, up 4 levels"},
                                  {"10", "ACK of the second frame only"},
                                  {"11", "ACK of the first frame only"},
                                  {"12", "ACK request (bit 0)"},
                                  {"13", "ACK request (bit 1)"},
                                  {"14", "GO AHEAD (turn granted)"},
                                  {"19", "NACK, transmission missed"},
                                  {"21", "NO TRAFFIC"},
                                  {"43", "REJECT or connect reply 2750 Hz level 3"},
                                  {"46", "QRT without Morse ID"},
                                  {"49", "BREAK"},
                                  {"50", "IDLE"}};
        for (std::size_t i = 0; i < sizeof fixed / sizeof fixed[0]; ++i) name[std::atoi(fixed[i][0])] = fixed[i][1];
        for (int level = 1; level <= 4; ++level) {
            const std::string n = std::to_string(level);
            name[14 + level] = "CONNECT REPLY 2300 Hz, first level " + n;
            name[21 + level] = "CONNECT REPLY 500 Hz, first level " + n;
            if (name[40 + level].empty()) name[40 + level] = "CONNECT REPLY 2750 Hz, first level " + n;  // 43 keeps its own
        }
        for (int level = 1; level <= 7; ++level) name[50 + level] = "START LEVEL " + std::to_string(level);
        for (int alias = 0; alias < 5; ++alias) {
            const std::string n = std::to_string(alias + 1);
            name[26 + alias] = "CONNECT REQUEST 2300 Hz (callsign " + n + " of the called station)";
            name[31 + alias] = "CONNECT REQUEST 500 Hz (callsign " + n + " of the called station)";
            name[36 + alias] = "CONNECT REQUEST 2750 Hz (callsign " + n + " of the called station)";
        }
    }
};

const CodeNames& codeNames() {
    static const CodeNames names;
    return names;
}

bool hasName(int code) { return code >= 0 && code < 59 && !codeNames().name[code].empty(); }

// ------------------------------------------------------------- formatting --

std::string fmt(const char* f, ...) {
    char buf[512];
    va_list ap;
    va_start(ap, f);
    std::vsnprintf(buf, sizeof buf, f, ap);
    va_end(ap);
    return buf;
}

// Python's f"{v:06x}": a negative number keeps its sign inside the width.
std::string hex6(long long v) {
    if (v >= 0) return fmt("%06llx", v);
    return "-" + fmt("%05llx", -v);
}

// ------------------------------------------------------------- generator --

// Python's Rnd().reseed(x) for any whole x (negative too: x % 32768 is
// then still 0..32767 and no steps are taken when x // 32768 + 1 <= 0).
Rnd pyReseed(long long x) {
    long long low = x % 32768;
    if (low < 0) low += 32768;
    long long burn = (x - low) / 32768 + 1;
    Rnd r;
    r.seeded(static_cast<double>(low));
    for (long long i = 0; i < burn; ++i) r.step();
    return r;
}

typedef std::vector<std::vector<int> > Codeword;  // per symbol, its tone bins

// One control codeword: per symbol, distinct comb bases, then a tone an
// even step above each base (one bin higher on even-numbered symbols
// outside family 1: codeword index 0 is the frame's symbol 2).
Codeword drawCodeword(Rnd& rnd, int format, int family) {
    const int symbols = kFormatSymbols[format], tones = kFormatTones[format];
    const int count = kFamilyCount[family], first = kFamilyFirst[family];
    Codeword out(static_cast<std::size_t>(symbols));
    for (int i = 0; i < symbols; ++i) {
        std::vector<int> bases;
        while (static_cast<int>(bases.size()) < tones) {
            const int base = static_cast<int>(rnd.draw(static_cast<std::uint32_t>(count))) * 14 + first;
            if (std::find(bases.begin(), bases.end(), base) == bases.end()) bases.push_back(base);
        }
        const int odd = (i % 2 == 0 && family != 1) ? 1 : 0;
        for (std::size_t b = 0; b < bases.size(); ++b)
            out[static_cast<std::size_t>(i)].push_back(bases[b] + odd + 2 * static_cast<int>(rnd.draw(7)));
    }
    return out;
}

int codeFamily(int code, int sessionFamily) {
    if ((15 <= code && code <= 18) || (26 <= code && code <= 30) || (36 <= code && code <= 40)) return 2;
    if ((22 <= code && code <= 25) || (31 <= code && code <= 35)) return 1;
    if (41 <= code && code <= 44) return 3;
    return sessionFamily;
}

struct BookEntry {
    int format, code;
    Codeword codeword;
};
typedef std::vector<BookEntry> Book;  // in the order the original's dict has them

// The control codewords one side of a session transmits.  Codes drawn from
// fixed broadcast seeds (KISS and CQ) and those of the called station's
// other callsigns are left out.  The codewords are drawn as streams: codes
// 1-25 follow one reseed, a connect request and its four aliases each
// reseed, codes 41-50 and 51-58 follow reseeds of their own; every code is
// drawn (to keep the stream in step) whether it is kept or not.
Book sessionBook(long long linkSeed, int side, int sessionFamily) {
    Book book;
    for (int format = 0; format < 3; ++format) {
        const long long off = format + kSide[side];
        Rnd rnd = pyReseed(linkSeed + 10 + off);
        bool usable = true;
        for (int code = 1; code < 59; ++code) {
            for (int r = 0; r < 3; ++r) {
                const ConnectRequest& c = kConnectRequest[r];
                if (c.first <= code && code < c.first + 5) {
                    usable = code == c.first;  // only the first callsign's request can be drawn
                    rnd = pyReseed(linkSeed + off + c.term);
                }
            }
            if (code == 41) {
                rnd = pyReseed(linkSeed + 300 + off);
                usable = true;
            } else if (code == 47 || code == 48 || code == 58) {
                usable = false;  // drawn from fixed broadcast seeds
            } else if (code == 51) {
                rnd = pyReseed(linkSeed + 1500 + off);
                usable = true;
            }
            const int family = code == 45 ? sessionFamily : codeFamily(code, sessionFamily);
            Codeword codeword = drawCodeword(rnd, format, family);
            const bool excluded = code == 45 || code == 47 || code == 48 || code == 49 || code == 50 || code == 58;
            if (usable && !excluded && hasName(code)) {
                BookEntry e;
                e.format = format;
                e.code = code;
                e.codeword.swap(codeword);
                book.push_back(e);
            }
        }
    }
    return book;
}

// BREAK and IDLE, drawn from the caller's station key: the part of the
// original's session_book(..., connect_seed) its callers keep.
Book connectBook(long long connectSeed, int side, int sessionFamily) {
    Book book;
    for (int format = 0; format < 3; ++format) {
        Rnd rnd = pyReseed(format + connectSeed + kConnectSide[side]);
        for (int code = 49; code <= 50; ++code) {
            BookEntry e;
            e.format = format;
            e.code = code;
            e.codeword = drawCodeword(rnd, format, sessionFamily);
            book.push_back(e);
        }
    }
    return book;
}

// Every x for which a reseed with x leaves the generator in `state`.
// A seeded state keeps the reset value's low byte, so a table by the upper
// 16 bits lists every seeding number 0..32767 that lands there.
std::vector<long long> reseedArguments(std::uint32_t state, int limit = 1500) {
    struct Table {
        std::vector<std::vector<int> > by;
        Table() : by(1 << 16) {
            for (int n = 0; n < 32768; ++n) {
                Rnd r;
                r.seeded(static_cast<double>(n));
                by[r.state >> 8].push_back(n);
            }
        }
    };
    static const Table table;
    std::vector<long long> out;
    for (int burn = 1; burn <= limit; ++burn) {
        state = Rnd::stepBack(state);
        if ((state & 0xFF) != Rnd::kResetLowByte) continue;
        const std::vector<int>& ns = table.by[state >> 8];
        for (std::size_t i = 0; i < ns.size(); ++i) out.push_back(static_cast<long long>(burn - 1) * 32768 + ns[i]);
    }
    return out;
}

unsigned threadCount() {
    const unsigned n = std::thread::hardware_concurrency();
    return n ? std::min(n, 64u) : 1u;
}

// Runs work(i) for i in 0..count-1 over the threads; each i is done once.
template <typename F>
void parallelFor(int count, F work) {
    const int threads = static_cast<int>(std::min<unsigned>(threadCount(), static_cast<unsigned>(std::max(count, 1))));
    if (threads <= 1) {
        for (int i = 0; i < count; ++i) work(i);
        return;
    }
    std::vector<std::thread> pool;
    for (int t = 0; t < threads; ++t)
        pool.push_back(std::thread([t, threads, count, &work]() {
            for (int i = t; i < count; i += threads) work(i);
        }));
    for (std::size_t t = 0; t < pool.size(); ++t) pool[t].join();
}

// ---------------------------------------------------------- control track --

// The strongest tone of every eighth of a control symbol, on the 23.4 Hz
// grid (the original's ControlTrack): the power around tone bins 20..108 at
// a quarter-bin resolution, its peak and whether the peak stands clear of
// the row's median, and the tuning error that puts runs of tones on the grid.
class ControlTrack {
public:
    explicit ControlTrack(const Audio& x);

    int rows() const { return rows_; }
    int cols() const { return cols_; }
    int lo() const { return lo_; }
    const float* row(int r) const { return &power_[static_cast<std::size_t>(r) * static_cast<std::size_t>(cols_)]; }
    int offset(int step) const { return offset_[static_cast<std::size_t>(step)]; }

    // Bin of the tone at one step, or -1.
    int tone(int step) const {
        if (step < 0 || step >= rows_ || !clear_[static_cast<std::size_t>(step)]) return -1;
        const int value = top_[static_cast<std::size_t>(step)] - offset_[static_cast<std::size_t>(step)];
        const int rest = ((value % kOversample) + kOversample) % kOversample;
        if (rest == 2) return -1;  // half-way between two bins
        return static_cast<int>(std::floor((value + 1) / static_cast<double>(kOversample)));
    }

private:
    int rows_, cols_, lo_;
    std::vector<float> power_;  // rows x cols
    std::vector<int> top_;
    std::vector<std::uint8_t> clear_;
    std::vector<int> offset_;  // in quarter bins
};

ControlTrack::ControlTrack(const Audio& x) {
    // tone_power for 128-sample symbols at 3 kHz and tone bins 24..104:
    // an 8192-point transform (2048 samples, zero padded) every 256 samples.
    const int first = 24, last = 104, size = kSymbolSamples * kOversample;
    lo_ = (first - 4) * kOversample;
    const int hi = (last + 5) * kOversample;
    cols_ = hi - lo_;
    const long long n = static_cast<long long>(x.size());
    rows_ = static_cast<int>(std::max(0LL, (n - kSymbolSamples) / kHop));
    power_.assign(static_cast<std::size_t>(rows_) * static_cast<std::size_t>(cols_), 0.0f);
    top_.assign(static_cast<std::size_t>(rows_), 0);
    clear_.assign(static_cast<std::size_t>(rows_), 0);
    offset_.assign(static_cast<std::size_t>(rows_), 0);
    const int threads = static_cast<int>(threadCount());
    parallelFor(threads, [&](int t) {
        Fft plan(static_cast<std::size_t>(size));
        std::vector<Cd> buf(static_cast<std::size_t>(size));
        std::vector<float> sorted(static_cast<std::size_t>(cols_));
        for (int r = t; r < rows_; r += threads) {
            std::fill(buf.begin(), buf.end(), Cd(0, 0));
            const float* in = &x[static_cast<std::size_t>(r) * kHop];
            for (int i = 0; i < kSymbolSamples; ++i) buf[static_cast<std::size_t>(i)] = Cd(in[i], 0);
            plan.transform(&buf[0]);
            float* out = &power_[static_cast<std::size_t>(r) * static_cast<std::size_t>(cols_)];
            int best = 0;
            for (int c = 0; c < cols_; ++c) {
                out[c] = static_cast<float>(std::norm(buf[static_cast<std::size_t>(lo_ + c)]));
                if (out[c] > out[best]) best = c;
            }
            top_[static_cast<std::size_t>(r)] = best + lo_;
            sorted.assign(out, out + cols_);
            const float med = median(sorted);
            clear_[static_cast<std::size_t>(r)] = out[best] > 8.0f * med;
        }
    });
    // Tuning error in quarter bins, taken where it makes a run of tones sit
    // on the grid: for each candidate error, how many of the 96 steps around
    // (12 symbols) have a clear tone on the grid; the smallest error that
    // fits wins a tie.
    std::vector<int> best(static_cast<std::size_t>(rows_), 0), prefix(static_cast<std::size_t>(rows_) + 1, 0);
    const int order[17] = {0, -1, 1, -2, 2, -3, 3, -4, 4, -5, 5, -6, 6, -7, 7, -8, 8};
    const int window = kSteps * 12;
    for (int k = 0; k < 17; ++k) {
        const int off = order[k];
        for (int r = 0; r < rows_; ++r) {
            const int v = top_[static_cast<std::size_t>(r)] - off;
            const bool onGrid = clear_[static_cast<std::size_t>(r)] && ((v % kOversample) + kOversample) % kOversample == 0;
            prefix[static_cast<std::size_t>(r) + 1] = prefix[static_cast<std::size_t>(r)] + (onGrid ? 1 : 0);
        }
        // oaconvolve(on_grid, ones(96), "same"): steps r - 48 .. r + 47.
        for (int r = 0; r < rows_; ++r) {
            const int a = std::max(0, r - window / 2), b = std::min(rows_, r + window / 2);
            const int score = prefix[static_cast<std::size_t>(b)] - prefix[static_cast<std::size_t>(a)];
            if (score > best[static_cast<std::size_t>(r)]) {
                best[static_cast<std::size_t>(r)] = score;
                offset_[static_cast<std::size_t>(r)] = off;
            }
        }
    }
}

// ------------------------------------------------------- the 2^24 search --

// drawFrom() for the search's small ranges (m <= 255), without its general
// normalising loop: the product is rounded to 24 significant bits, and
// adding half of the dropped part before the shift gives the same
// floor(rounded / 2^24) (a tie can only change that result when the kept
// bits are all ones, i.e. odd, where the original rounds up as well).
// Checked against drawFrom for every state and every range used.
inline std::uint32_t quickDraw(std::uint32_t& state, std::uint32_t m) {
    state = (state * Rnd::kMul + Rnd::kAdd) & 0xFFFFFF;
    const std::uint32_t product = state * m;  // < 2^32
    const std::uint32_t shift = product >= (1u << 27) ? 4 + (product >= (1u << 28)) + (product >= (1u << 29)) +
                                                            (product >= (1u << 30)) + (product >= (1u << 31))
                                                      : (product >= (1u << 24)) + (product >= (1u << 25)) + (product >= (1u << 26));
    return static_cast<std::uint32_t>((static_cast<std::uint64_t>(product) + (shift ? (1u << (shift - 1)) : 0)) >> 24);
}

// Generator state at the start of a run of single-tone codeword symbols, by
// trying all 2^24; at most `allowed` symbols may disagree.  Among the states
// that qualify, the one matching most wins, the lowest on a tie (as the
// original: per chunk of 65536 the first best, then the first best chunk).
// Returns false when none qualifies.
bool windowState(const std::vector<int>& tones, int family, bool firstIndexEven, std::uint32_t& state,
                 int& matched, int allowed = 1) {
    const int count = kFamilyCount[family], first = kFamilyFirst[family];
    const int n = static_cast<int>(tones.size());
    std::vector<int> odd(static_cast<std::size_t>(n));
    for (int i = 0; i < n; ++i) odd[static_cast<std::size_t>(i)] = (family != 1 && ((i % 2 == 0) == firstIndexEven)) ? 1 : 0;
    std::vector<long long> bestState(256, -1);
    std::vector<int> bestMatch(256, -1);
    parallelFor(256, [&](int chunk) {
        long long topState = -1;
        int topMatch = -1;
        const std::uint32_t begin = static_cast<std::uint32_t>(chunk) << 16, end = begin + (1u << 16);
        for (std::uint32_t origin = begin; origin < end; ++origin) {
            std::uint32_t s = origin;
            int match = 0, missed = 0;
            for (int i = 0; i < n; ++i) {
                const int base = static_cast<int>(quickDraw(s, static_cast<std::uint32_t>(count)));
                const int step = static_cast<int>(quickDraw(s, 7));
                const int want = tones[static_cast<std::size_t>(i)];
                if (want < 0) continue;
                if (first + 14 * base + odd[static_cast<std::size_t>(i)] + 2 * step == want) {
                    ++match;
                } else if (++missed > allowed) {
                    break;  // nearly every state stops here, on its first or second symbol
                }
            }
            if (missed <= allowed && match > topMatch) {
                topState = origin;
                topMatch = match;
            }
        }
        bestState[static_cast<std::size_t>(chunk)] = topState;
        bestMatch[static_cast<std::size_t>(chunk)] = topMatch;
    });
    const std::size_t k = static_cast<std::size_t>(std::max_element(bestMatch.begin(), bestMatch.end()) - bestMatch.begin());
    if (bestState[k] < 0) return false;
    state = static_cast<std::uint32_t>(bestState[k]);
    matched = bestMatch[k];
    return true;
}

struct ControlFrame {
    int step, format, family;
    std::uint32_t state;  // generator state at the codeword's start
    int matched;          // symbols matched
};

struct Span {
    double from, to;
};

// Single-tone control frames (formats 0 and 1, any tone family), with no
// codeword known in advance: a run of 12 clear tones that alternate in the
// way one family's codewords do is searched for the generator state that
// draws it, then the codeword is walked back to its first symbol and
// forward to its length (31 or 15 symbols).
std::vector<ControlFrame> findControlFrames(const ControlTrack& track, const std::vector<Span>& busy,
                                            int maxSearches = 240) {
    const int steps = track.rows();
    const int window = 12;
    std::vector<ControlFrame> found;
    std::vector<std::pair<int, int> > covered;
    int searches = 0;
    struct Hit {
        bool ok;
        int family;
        bool firstEven;
        std::uint32_t state;
    };
    std::map<std::pair<int, std::vector<int> >, Hit> known;  // searches already made
    int step = 0;
    while (step < steps - kSteps * window) {
        const double when = step * kStepSeconds;
        bool skip = false;
        for (std::size_t i = 0; i < covered.size() && !skip; ++i) skip = covered[i].first <= step && step <= covered[i].second;
        for (std::size_t i = 0; i < busy.size() && !skip; ++i) skip = busy[i].from - 0.2 < when && when < busy[i].to;
        if (skip) {
            step += kSteps;
            continue;
        }
        std::vector<int> tones(static_cast<std::size_t>(window));
        int present = 0, changes = 0;
        for (int i = 0; i < window; ++i) {
            tones[static_cast<std::size_t>(i)] = track.tone(step + kSteps * i);
            present += tones[static_cast<std::size_t>(i)] >= 0;
            if (i > 0) changes += tones[static_cast<std::size_t>(i)] != tones[static_cast<std::size_t>(i) - 1];
        }
        if (present < window || changes < 7) {
            ++step;
            continue;
        }
        // Family 1 has even bases and no odd shift; families 2 and 3 alternate
        // parity (family 2: odd bases, so even-indexed symbols, one bin up,
        // are even; family 3 the other way round).
        bool allEven = true, inOne = true, alternate = true;
        for (int i = 0; i < window; ++i) {
            const int t = tones[static_cast<std::size_t>(i)];
            allEven = allEven && t % 2 == 0;
            inOne = inOne && 50 <= t && t <= 76;
            if (i + 1 < window) alternate = alternate && t % 2 != tones[static_cast<std::size_t>(i) + 1] % 2;
        }
        std::vector<std::pair<int, bool> > guesses;
        if (allEven && inOne) {
            guesses.push_back(std::make_pair(1, true));
        } else if (alternate) {
            const int p0 = tones[0] % 2;
            const std::pair<int, bool> g[2] = {std::make_pair(2, p0 == 0), std::make_pair(3, p0 == 1)};
            for (int k = 0; k < 2; ++k) {
                const int lo = g[k].first == 2 ? 29 : 22, hi = g[k].first == 2 ? 98 : 105;
                bool inside = true;
                for (int i = 0; i < window; ++i) inside = inside && lo <= tones[static_cast<std::size_t>(i)] && tones[static_cast<std::size_t>(i)] <= hi;
                if (inside) guesses.push_back(g[k]);
            }
        }
        if (guesses.empty()) {
            step += kSteps;
            continue;
        }
        Hit hit = {false, 0, false, 0};
        for (std::size_t g = 0; g < guesses.size(); ++g) {
            const std::pair<int, std::vector<int> > key(guesses[g].first, tones);
            const std::map<std::pair<int, std::vector<int> >, Hit>::const_iterator it = known.find(key);
            if (it != known.end()) {
                hit = it->second;
            } else if (searches < maxSearches) {
                ++searches;
                std::uint32_t state = 0;
                int matched = -1;
                const bool any = windowState(tones, guesses[g].first, guesses[g].second, state, matched);
                Hit h = {any && matched >= window - 1, guesses[g].first, guesses[g].second, state};
                known[key] = h;
                hit = h;
            }
            if (hit.ok) break;
        }
        if (!hit.ok) {
            step += kSteps * 4;  // nothing here; do not spend a search on every symbol of it
            continue;
        }
        const int family = hit.family, count = kFamilyCount[family], first = kFamilyFirst[family];
        // The tone a state draws for one symbol.
        auto symbol = [&](std::uint32_t st, bool indexEven) {
            Rnd r;
            r.at(st);
            const int base = static_cast<int>(r.draw(static_cast<std::uint32_t>(count))) * 14 + first;
            return base + ((family != 1 && indexEven) ? 1 : 0) + 2 * static_cast<int>(r.draw(7));
        };
        int startStep = step;
        std::uint32_t startState = hit.state;
        bool startEven = hit.firstEven;
        // The search allows one wrong symbol; if that was the first one (a
        // lead-in symbol ahead of the codeword), move forward to the first
        // symbol that fits.
        for (int k = 0; k < 3; ++k) {
            if (track.tone(startStep) == symbol(startState, startEven)) break;
            Rnd r;
            r.at(startState);
            r.draw(static_cast<std::uint32_t>(count));
            r.draw(7);
            startStep += kSteps;
            startState = r.state;
            startEven = !startEven;
        }
        // Walk back to the first symbol the generator explains: that is
        // where the codeword starts.
        for (;;) {
            const std::uint32_t previous = Rnd::stepBack(startState, 2);
            if (track.tone(startStep - kSteps) != symbol(previous, !startEven)) break;
            startStep -= kSteps;
            startState = previous;
            startEven = !startEven;
        }
        if (family != 1 && !startEven) {
            step += kSteps;  // a codeword starts on an even-numbered symbol
            continue;
        }
        Rnd rnd;
        rnd.at(startState);
        int length = 0, matched = 0;
        for (int i = 0; i < 31; ++i) {
            const int base = static_cast<int>(rnd.draw(static_cast<std::uint32_t>(count))) * 14 + first;
            const int expect = base + ((family != 1 && i % 2 == 0) ? 1 : 0) + 2 * static_cast<int>(rnd.draw(7));
            if (track.tone(startStep + kSteps * i) == expect) {
                ++matched;
                length = i + 1;
            } else if (i - length >= 3) {
                break;
            }
        }
        const int format = length >= 27 ? 0 : (13 <= length && length <= 17) ? 1 : -1;
        if (format < 0) {
            step += kSteps;
            continue;
        }
        const int symbols = kFormatSymbols[format];
        ControlFrame f = {startStep, format, family, startState, std::min(matched, symbols)};
        found.push_back(f);
        covered.push_back(std::make_pair(startStep - kSteps, startStep + kSteps * symbols));
        step = startStep + kSteps * symbols;
    }
    return found;
}

// ------------------------------------------------------------- sessions --

struct Candidate {
    long long seed;
    std::set<int> supporters;  // frames that voted for it
};

// From the generator states behind observed control frames, the link seed
// of each session.  A session's codewords are drawn as continuous streams
// that begin at reseeds with (link seed + a known constant): stepping an
// observed codeword's state back by the draws of the codes before it, then
// undoing the reseed, gives a candidate link seed for every code it could
// be.  Returns candidates, best supported first (the caller then keeps the
// one whose codebook accounts for the most frames).
std::vector<Candidate> solveSessions(const std::vector<ControlFrame>& frames) {
    struct Shifted {
        int index, format;
        std::uint32_t state;
    };
    std::vector<Shifted> shifted;
    for (std::size_t i = 0; i < frames.size(); ++i) {
        // The frame may have been placed one symbol (two draws) early or late.
        Rnd later;
        later.at(frames[i].state);
        later.step();
        later.step();
        const std::uint32_t alternatives[3] = {frames[i].state, later.state, Rnd::stepBack(frames[i].state, 2)};
        for (int a = 0; a < 3; ++a) {
            Shifted s = {static_cast<int>(i), frames[i].format, alternatives[a]};
            shifted.push_back(s);
        }
    }
    // Votes, in the order the seeds were first met (a stable sort below
    // keeps that order among equals, as the original's dict does).
    std::vector<Candidate> votes;
    std::unordered_map<long long, std::size_t> where;
    auto vote = [&](long long seed, int index) {
        std::unordered_map<long long, std::size_t>::const_iterator it = where.find(seed);
        if (it == where.end()) {
            where[seed] = votes.size();
            Candidate c;
            c.seed = seed;
            votes.push_back(c);
            votes.back().supporters.insert(index);
        } else {
            votes[it->second].supporters.insert(index);
        }
    };
    for (std::size_t s = 0; s < shifted.size(); ++s) {
        const Shifted& sh = shifted[s];
        const int perCode = 2 * kFormatSymbols[sh.format];
        for (int side = 0; side < 2; ++side) {
            const long long off = sh.format + kSide[side];
            struct Stream {
                int from, to;  // codes [from, to)
                long long constant;
            };
            const Stream streams[3] = {{1, 26, 10}, {41, 47, 300}, {51, 58, 1500}};
            for (int k = 0; k < 3; ++k)
                for (int code = streams[k].from; code < streams[k].to; ++code) {
                    const std::vector<long long> xs =
                        reseedArguments(Rnd::stepBack(sh.state, perCode * (code - streams[k].from)), 513);
                    for (std::size_t j = 0; j < xs.size(); ++j) vote(xs[j] - streams[k].constant - off, sh.index);
                }
        }
        for (int r = 0; r < 3; ++r) {  // a connect request is drawn straight after its reseed
            const std::vector<long long> xs = reseedArguments(sh.state, 513);
            for (std::size_t j = 0; j < xs.size(); ++j)
                vote(xs[j] - (sh.format + kSide[kCaller]) - kConnectRequest[r].term, sh.index);
        }
    }
    // The same codeword heard twice is one piece of evidence, not two: any
    // codeword at all fits some seed, so a seed must account for two
    // different codewords.
    std::map<int, std::set<std::pair<int, std::uint32_t> > > alternatives;
    for (std::size_t s = 0; s < shifted.size(); ++s)
        alternatives[shifted[s].index].insert(std::make_pair(shifted[s].format, shifted[s].state));
    std::vector<std::pair<int, int> > wordOf;  // (index, word), in index order
    std::map<int, int> word;
    for (std::map<int, std::set<std::pair<int, std::uint32_t> > >::const_iterator it = alternatives.begin();
         it != alternatives.end(); ++it) {
        int w = it->first;
        for (std::size_t j = 0; j < wordOf.size(); ++j) {
            const std::set<std::pair<int, std::uint32_t> >& other = alternatives[wordOf[j].first];
            bool shared = false;
            for (std::set<std::pair<int, std::uint32_t> >::const_iterator a = it->second.begin(); a != it->second.end() && !shared; ++a)
                shared = other.count(*a) > 0;
            if (shared) {
                w = wordOf[j].second;
                break;
            }
        }
        wordOf.push_back(std::make_pair(it->first, w));
        word[it->first] = w;
    }
    std::stable_sort(votes.begin(), votes.end(),
                     [](const Candidate& a, const Candidate& b) { return a.supporters.size() > b.supporters.size(); });
    std::vector<Candidate> out;
    for (std::size_t i = 0; i < votes.size() && out.size() < 60; ++i) {
        if (votes[i].seed < 0 || votes[i].seed >= (1LL << 24)) continue;
        std::set<int> words;
        for (std::set<int>::const_iterator s = votes[i].supporters.begin(); s != votes[i].supporters.end(); ++s) words.insert(word[*s]);
        if (words.size() >= 2) out.push_back(votes[i]);
    }
    return out;
}

// Equal, allowing the observed frame to have been cut one symbol early or late.
bool sameCodeword(const Codeword& observed, const Codeword& codeword) {
    if (observed == codeword) return true;
    const std::size_t n = codeword.size();
    if (n == 0) return false;
    // observed[1:] == codeword[:n-1]
    if (observed.size() >= 1 && Codeword(observed.begin() + 1, observed.end()) == Codeword(codeword.begin(), codeword.end() - 1))
        return true;
    // observed[:n-1] == codeword[1:]
    const std::size_t m = std::min(observed.size(), n - 1);
    return Codeword(observed.begin(), observed.begin() + static_cast<long>(m)) == Codeword(codeword.begin() + 1, codeword.end());
}

// A station heard in the recording: its key and callsign, in the order the
// original's dict has them (first heard; the latest spelling kept).
struct Heard {
    std::uint32_t key;
    std::string call;
};

const Heard* findHeard(const std::vector<Heard>& heard, long long key) {
    for (std::size_t i = 0; i < heard.size(); ++i)
        if (static_cast<long long>(heard[i].key) == key) return &heard[i];
    return 0;
}

struct Label {
    int side, code;
    std::string caller;  // empty: none
};

// The codebooks of a candidate session: both sides, and for each heard
// station the BREAK / IDLE codewords it would draw as the caller.
struct SessionBooks {
    struct One {
        int side;
        std::string caller;
        Book book;
    };
    std::vector<One> books;
    SessionBooks(long long seed, int sessionFamily, const std::vector<Heard>& heard) {
        for (int side = 0; side < 2; ++side) {
            One base;
            base.side = side;
            base.book = sessionBook(seed, side, sessionFamily);
            books.push_back(base);
            for (std::size_t h = 0; h < heard.size(); ++h) {
                One extra;
                extra.side = side;
                extra.caller = heard[h].call;
                extra.book = connectBook(heard[h].key, side, sessionFamily);
                books.push_back(extra);
            }
        }
    }
};

// Which observed single-tone frames a candidate session accounts for:
// frame index -> (side, code, caller).  A later codeword overwrites an
// earlier label, as in the original.
std::map<int, Label> explainFrames(const std::vector<ControlFrame>& frames, const std::vector<Codeword>& observed,
                                   const SessionBooks& books, int sessionFamily) {
    std::map<int, Label> labels;
    for (std::size_t b = 0; b < books.books.size(); ++b) {
        const SessionBooks::One& one = books.books[b];
        for (std::size_t e = 0; e < one.book.size(); ++e) {
            const BookEntry& entry = one.book[e];
            const int family = (entry.code == 49 || entry.code == 50) ? sessionFamily : codeFamily(entry.code, sessionFamily);
            for (std::size_t i = 0; i < frames.size(); ++i)
                if (frames[i].format == entry.format && frames[i].family == family && sameCodeword(observed[i], entry.codeword)) {
                    Label l = {one.side, entry.code, one.caller};
                    labels[static_cast<int>(i)] = l;
                }
        }
    }
    return labels;
}

struct TwoTone {
    long long seed;
    int start, side, code;
    std::string caller;
    int score;
};

struct Matrices {
    std::vector<std::uint8_t> wide;  // rows x cols: strong here or in a neighbouring column
    std::vector<int> crowd;          // per row: how many columns are strong
};

// Looks for every format-2 codeword of a session in the recording: the
// steps where (nearly) all 14 of its tones are strong and the rows are not
// crowded with strong tones.  With `keep`, the codeword each hit matched and
// the tuning used are kept by step (for the raw lines).
std::vector<TwoTone> findTwoTone(const ControlTrack& track, const Matrices& m, const SessionBooks& books, long long seed,
                                 int offset, const std::vector<Span>& busy,
                                 std::map<int, std::pair<Codeword, int> >* keep) {
    struct Hit {
        int score, start, side, code;
        std::string caller;
        bool hasCaller;
        const Codeword* word;
    };
    std::vector<Hit> hits;
    const int rows = track.rows(), cols = track.cols();
    for (std::size_t b = 0; b < books.books.size(); ++b) {
        const SessionBooks::One& one = books.books[b];
        for (std::size_t e = 0; e < one.book.size(); ++e) {
            const BookEntry& entry = one.book[e];
            if (entry.format != 2) continue;
            const int len = static_cast<int>(entry.codeword.size());
            const int span = rows - kSteps * len;
            if (span <= 0) continue;
            std::vector<int> score(static_cast<std::size_t>(span), 0), rowsBusy(static_cast<std::size_t>(span), 0);
            for (int i = 0; i < len; ++i) {
                const std::vector<int>& tones = entry.codeword[static_cast<std::size_t>(i)];
                for (std::size_t t = 0; t < tones.size(); ++t) {
                    const int col = tones[t] * kOversample - track.lo() + offset;
                    if (col < 0 || col >= cols) continue;
                    for (int s = 0; s < span; ++s)
                        score[static_cast<std::size_t>(s)] += m.wide[static_cast<std::size_t>(kSteps * i + s) * static_cast<std::size_t>(cols) + static_cast<std::size_t>(col)];
                }
                for (int s = 0; s < span; ++s) rowsBusy[static_cast<std::size_t>(s)] += m.crowd[static_cast<std::size_t>(kSteps * i + s)];
            }
            for (int s = 0; s < span; ++s)
                if (score[static_cast<std::size_t>(s)] >= 2 * len - 1 && rowsBusy[static_cast<std::size_t>(s)] <= 26 * len) {
                    Hit h = {score[static_cast<std::size_t>(s)], s, one.side, entry.code, one.caller, !one.caller.empty(), &entry.codeword};
                    hits.push_back(h);
                }
        }
    }
    // Best first, as the original's sorted(hits, reverse=True) on
    // (score, start, side name, code, caller).
    std::stable_sort(hits.begin(), hits.end(), [](const Hit& a, const Hit& b) {
        if (a.score != b.score) return a.score > b.score;
        if (a.start != b.start) return a.start > b.start;
        const int c = std::string(kSideName[a.side]).compare(kSideName[b.side]);
        if (c != 0) return c > 0;
        if (a.code != b.code) return a.code > b.code;
        if (a.hasCaller != b.hasCaller) return a.hasCaller;
        return a.caller > b.caller;
    });
    std::vector<TwoTone> out;
    std::vector<int> taken;
    for (std::size_t i = 0; i < hits.size(); ++i) {
        const Hit& h = hits[i];
        const double when = h.start * kStepSeconds;
        bool skip = false;
        for (std::size_t t = 0; t < taken.size() && !skip; ++t) skip = std::abs(h.start - taken[t]) < kSteps * 5;
        for (std::size_t k = 0; k < busy.size() && !skip; ++k) skip = busy[k].from - 0.1 < when && when < busy[k].to;
        if (skip) continue;
        taken.push_back(h.start);
        TwoTone tt = {seed, h.start, h.side, h.code, h.caller, h.score};
        out.push_back(tt);
        if (keep) (*keep)[h.start] = std::make_pair(*h.word, offset);
    }
    return out;
}

// ------------------------------------------------------- keyed 1500 Hz tone --

// numpy.sinc and the symmetric Kaiser window, for scipy's firwin.
double sinc(double x) {
    const double y = kPi * (x == 0 ? 1.0e-20 : x);
    return std::sin(y) / y;
}

double besselI0(double x) {
    double sum = 1, term = 1;
    const double q = x * x / 4;
    for (int k = 1; k < 500; ++k) {
        term *= q / (static_cast<double>(k) * k);
        sum += term;
        if (term < sum * 1e-17) break;
    }
    return sum;
}

// scipy.signal.firwin(numtaps, cutoff, window=('kaiser', beta)): a low-pass
// with cutoff relative to Nyquist, scaled to unit gain at DC.
std::vector<double> firwinKaiser(int numtaps, double cutoff, double beta) {
    std::vector<double> h(static_cast<std::size_t>(numtaps));
    const double alpha = 0.5 * (numtaps - 1);
    const double i0beta = besselI0(beta);
    double sum = 0;
    for (int n = 0; n < numtaps; ++n) {
        const double m = n - alpha;
        const double r = (n - alpha) / alpha;
        const double win = besselI0(beta * std::sqrt(1 - r * r)) / i0beta;
        h[static_cast<std::size_t>(n)] = cutoff * sinc(cutoff * m) * win;
        sum += h[static_cast<std::size_t>(n)];
    }
    for (std::size_t n = 0; n < h.size(); ++n) h[n] /= sum;
    return h;
}

// scipy.signal.resample_poly(x, 1, down): the Kaiser (beta 5) low-pass of
// 20 * down + 1 taps, centred, every down-th output; x is zero outside.
template <typename T>
std::vector<T> decimate(const std::vector<T>& x, int down) {
    const int half = 10 * down;
    const std::vector<double> h = firwinKaiser(2 * half + 1, 1.0 / down, 5.0);
    const long long n = static_cast<long long>(x.size());
    const long long outN = (n + down - 1) / down;
    std::vector<T> out(static_cast<std::size_t>(outN), T(0));
    const int threads = static_cast<int>(threadCount());
    parallelFor(threads, [&](int t) {
        for (long long j = t; j < outN; j += threads) {
            // out[j] = sum_m h[m] x[down * j + half - m]
            const long long centre = down * j + half;
            const long long mFrom = std::max(0LL, centre - (n - 1)), mTo = std::min(static_cast<long long>(2 * half), centre);
            T acc(0);
            for (long long m = mFrom; m <= mTo; ++m) acc += h[static_cast<std::size_t>(m)] * x[static_cast<std::size_t>(centre - m)];
            out[static_cast<std::size_t>(j)] = acc;
        }
    });
    return out;
}

// Second-order sections b0 b1 b2 a0 a1 a2.
typedef std::vector<std::vector<double> > Sos;

// scipy.signal.butter(order, [f1, f2], "bandpass", fs, output="sos"): the
// analog prototype's poles moved to the band (prewarped) and through the
// bilinear transform; each conjugate pole pair goes with the two zeros
// nearest it (all zeros sit at z = +1 or -1), the sections with poles
// nearest the unit circle last, the gain in the first.
Sos butterBandpass(int order, double f1, double f2, double fs) {
    typedef std::complex<double> C;
    const double w1 = 4.0 * std::tan(kPi * (2 * f1 / fs) / 2.0), w2 = 4.0 * std::tan(kPi * (2 * f2 / fs) / 2.0);
    const double wo = std::sqrt(w1 * w2), bw = w2 - w1;
    std::vector<C> poles;
    for (int m = -order + 1; m < order; m += 2) {
        const C p = -std::exp(C(0, kPi * m / (2.0 * order))) * (bw / 2);
        const C root = std::sqrt(p * p - wo * wo);
        poles.push_back(p + root);
        poles.push_back(p - root);
    }
    // order zeros at s = 0 (z = +1) and order at infinity (z = -1).
    double k = std::pow(bw, order);
    C num(1, 0), den(1, 0);
    for (int i = 0; i < order; ++i) num *= C(4.0, 0);  // fs2 - 0 for each zero at s = 0
    std::vector<C> zp;
    for (std::size_t i = 0; i < poles.size(); ++i) {
        den *= (C(4.0, 0) - poles[i]);
        zp.push_back((C(4.0, 0) + poles[i]) / (C(4.0, 0) - poles[i]));
    }
    k *= (num / den).real();
    // Upper-half-plane poles, nearest the unit circle first.
    std::vector<C> upper;
    for (std::size_t i = 0; i < zp.size(); ++i)
        if (zp[i].imag() > 0) upper.push_back(zp[i]);
    std::stable_sort(upper.begin(), upper.end(), [](const C& a, const C& b) {
        return std::abs(1 - std::abs(a)) < std::abs(1 - std::abs(b));
    });
    int plus = order, minus = order;  // zeros left at +1 and -1
    Sos sos(upper.size());
    for (std::size_t i = 0; i < upper.size(); ++i) {
        const C p = upper[i];
        double z[2];
        for (int j = 0; j < 2; ++j) {
            const bool nearPlus = std::abs(p - C(1, 0)) <= std::abs(p - C(-1, 0));
            if ((nearPlus && plus > 0) || minus == 0) {
                z[j] = 1;
                --plus;
            } else {
                z[j] = -1;
                --minus;
            }
        }
        std::vector<double> s(6);
        s[0] = 1;
        s[1] = -(z[0] + z[1]);
        s[2] = z[0] * z[1];
        s[3] = 1;
        s[4] = -2 * p.real();
        s[5] = p.real() * p.real() + p.imag() * p.imag();
        sos[upper.size() - 1 - i] = s;  // filled from the last section back
    }
    for (int j = 0; j < 3; ++j) sos[0][static_cast<std::size_t>(j)] *= k;
    return sos;
}

// scipy.signal.sosfilt with initial conditions (direct form II transposed).
void sosFilt(const Sos& sos, std::vector<double>& x, std::vector<std::vector<double> > zi) {
    for (std::size_t n = 0; n < x.size(); ++n) {
        double v = x[n];
        for (std::size_t s = 0; s < sos.size(); ++s) {
            const std::vector<double>& c = sos[s];
            std::vector<double>& z = zi[s];
            const double y = c[0] * v + z[0];
            z[0] = c[1] * v - c[4] * y + z[1];
            z[1] = c[2] * v - c[5] * y;
            v = y;
        }
        x[n] = v;
    }
}

// scipy.signal.sosfiltfilt with its defaults: odd extension of
// 3 * (2 * sections + 1) samples, each pass started in the steady state of
// its first sample (sosfilt_zi), forward then backward.
std::vector<double> sosFiltFilt(const Sos& sos, const std::vector<double>& x) {
    const std::size_t sections = sos.size();
    std::size_t zeroB = 0, zeroA = 0;
    for (std::size_t s = 0; s < sections; ++s) {
        zeroB += sos[s][2] == 0;
        zeroA += sos[s][5] == 0;
    }
    const std::size_t padlen = 3 * (2 * sections + 1 - std::min(zeroB, zeroA));
    const std::size_t n = x.size();
    if (n <= padlen) return x;  // scipy refuses; nothing to find in so little anyway
    // sosfilt_zi: each section's lfilter_zi, scaled by the DC gain before it.
    std::vector<std::vector<double> > zi(sections, std::vector<double>(2));
    double scale = 1;
    for (std::size_t s = 0; s < sections; ++s) {
        const std::vector<double>& c = sos[s];
        const double b1 = c[1] - c[4] * c[0], b2 = c[2] - c[5] * c[0];
        const double z0 = (b1 + b2) / (1 + c[4] + c[5]);
        zi[s][0] = scale * z0;
        zi[s][1] = scale * (b2 - c[5] * z0);
        scale *= (c[0] + c[1] + c[2]) / (c[3] + c[4] + c[5]);
    }
    std::vector<double> ext;
    ext.reserve(n + 2 * padlen);
    for (std::size_t i = padlen; i >= 1; --i) ext.push_back(2 * x[0] - x[i]);
    ext.insert(ext.end(), x.begin(), x.end());
    for (std::size_t i = 1; i <= padlen; ++i) ext.push_back(2 * x[n - 1] - x[n - 1 - i]);
    std::vector<std::vector<double> > z = zi;
    for (std::size_t s = 0; s < sections; ++s)
        for (int j = 0; j < 2; ++j) z[s][static_cast<std::size_t>(j)] *= ext[0];
    sosFilt(sos, ext, z);
    std::reverse(ext.begin(), ext.end());
    z = zi;
    for (std::size_t s = 0; s < sections; ++s)
        for (int j = 0; j < 2; ++j) z[s][static_cast<std::size_t>(j)] *= ext[0];
    sosFilt(sos, ext, z);
    std::reverse(ext.begin(), ext.end());
    return std::vector<double>(ext.begin() + static_cast<long>(padlen), ext.begin() + static_cast<long>(padlen + n));
}

// oaconvolve(a, ones(12) / 12, "same"): the mean of a[i - 6 .. i + 5].
template <typename T>
std::vector<T> movingMean12(const std::vector<T>& a) {
    const long long n = static_cast<long long>(a.size());
    std::vector<T> out(a.size(), T(0));
    const double w = 1.0 / 12;
    for (long long i = 0; i < n; ++i) {
        T acc(0);
        for (long long k = std::max(0LL, i - 6); k <= std::min(n - 1, i + 5); ++k) acc += a[static_cast<std::size_t>(k)] * w;
        out[static_cast<std::size_t>(i)] = acc;
    }
    return out;
}

const char* morseLetter(const std::string& code) {
    static const char* const table[][2] = {
        {".-", "A"},    {"-...", "B"},  {"-.-.", "C"},  {"-..", "D"},   {".", "E"},     {"..-.", "F"},  {"--.", "G"},
        {"....", "H"},  {"..", "I"},    {".---", "J"},  {"-.-", "K"},   {".-..", "L"},  {"--", "M"},    {"-.", "N"},
        {"---", "O"},   {".--.", "P"},  {"--.-", "Q"},  {".-.", "R"},   {"...", "S"},   {"-", "T"},     {"..-", "U"},
        {"...-", "V"},  {".--", "W"},   {"-..-", "X"},  {"-.--", "Y"},  {"--..", "Z"},  {"-----", "0"}, {".----", "1"},
        {"..---", "2"}, {"...--", "3"}, {"....-", "4"}, {".....", "5"}, {"-....", "6"}, {"--...", "7"}, {"---..", "8"},
        {"----.", "9"}, {"-..-.", "/"}};
    for (std::size_t i = 0; i < sizeof table / sizeof table[0]; ++i)
        if (code == table[i][0]) return table[i][1];
    return "?";
}

}  // namespace

// ------------------------------------------------------------------ API --

const char* codeName(int code) { return hasName(code) ? codeNames().name[code].c_str() : nullptr; }

std::uint32_t stationHash(const std::string& callsign) {
    std::string text(callsign);
    for (std::size_t i = 0; i < text.size(); ++i)
        if (text[i] >= 'a' && text[i] <= 'z') text[i] = static_cast<char>(text[i] - 'a' + 'A');
    const std::uint8_t* bytes = reinterpret_cast<const std::uint8_t*>(text.data());
    const std::size_t tail = text.size() >= 3 ? text.size() - 3 : 0;
    return (static_cast<std::uint32_t>(crc16(bytes + tail, text.size() - tail) >> 8) << 16) | crc16(bytes, text.size());
}

// What is sent as a plain 1500 Hz tone: the Morse identification at the end
// of a session (20 words per minute) and the tuning tone (about three
// seconds, unkeyed).  The tone's level is read in a +-40 Hz band at a 1 ms
// resolution and compared with the floor and with everything in the
// passband at that moment; the marks it is on for are then read as Morse.
std::vector<Event> keyedTone(const Audio& x) {
    std::vector<Event> out;
    const std::size_t n = x.size();
    if (n == 0) return out;
    // To 1000 Hz, complex, around 1500 Hz.
    std::vector<std::complex<double> > mixed(n);
    const double turn = -2 * kPi * 1500.0, inv = 1.0 / 48000.0;
    for (std::size_t i = 0; i < n; ++i) {
        const double angle = turn * static_cast<double>(i) * inv;
        mixed[i] = std::complex<double>(x[i] * std::cos(angle), x[i] * std::sin(angle));
    }
    const std::vector<std::complex<double> > base = decimate(mixed, 48);
    std::vector<std::complex<double> >().swap(mixed);
    const std::vector<std::complex<double> > smooth = movingMean12(base);
    std::vector<double> level(smooth.size());
    for (std::size_t i = 0; i < smooth.size(); ++i) level[i] = std::abs(smooth[i]);
    // Everything in the 300-2900 Hz passband, at the same rate.
    static const Sos band = butterBandpass(6, 300, 2900, 48000);
    std::vector<double> passband = sosFiltFilt(band, std::vector<double>(x.begin(), x.end()));
    for (std::size_t i = 0; i < passband.size(); ++i) passband[i] *= passband[i];
    std::vector<double> power = decimate(passband, 48);
    std::vector<double>().swap(passband);
    for (std::size_t i = 0; i < power.size(); ++i) power[i] = std::max(0.0, power[i]);
    const std::vector<double> meanPower = movingMean12(power);
    std::vector<double> wide(meanPower.size());
    for (std::size_t i = 0; i < wide.size(); ++i) wide[i] = std::sqrt(std::max(0.0, meanPower[i])) + 1e-12;
    const double floor = percentile(level, 10) + 1e-12;
    // On: clearly above the floor, and most of what is in the passband at
    // that moment is this tone (a lone tone of amplitude A gives level A/2
    // against a passband figure of 0.71 A).
    std::vector<int> starts, ends;
    bool was = false;
    for (std::size_t i = 0; i <= level.size(); ++i) {
        const bool on = i < level.size() && level[i] > 6.0 * floor && level[i] > 0.4 * wide[i];
        if (on && !was) starts.push_back(static_cast<int>(i));
        if (!on && was) ends.push_back(static_cast<int>(i));
        was = on;
    }
    std::size_t i = 0;
    while (i < starts.size()) {
        const int length = ends[i] - starts[i];
        if (2500 <= length && length <= 3600) {
            Event e;
            e.when = starts[i] / 1000.0;
            e.kind = "tuning";
            e.span = 0.3;
            e.named = true;
            e.text = "tuning tone at 1500 Hz, " + fmt("%.1f s", length / 1000.0);
            out.push_back(e);
            ++i;
            continue;
        }
        if (!(35 <= length && length <= 230)) {
            ++i;
            continue;
        }
        std::size_t j = i;
        while (j + 1 < starts.size() && starts[j + 1] - ends[j] < 520 && 35 <= ends[j + 1] - starts[j + 1] &&
               ends[j + 1] - starts[j + 1] <= 230)
            ++j;
        if (j - i + 1 >= 8) {
            std::vector<int> at, lengths;
            for (std::size_t k = i; k <= j; ++k) {
                at.push_back(starts[k]);
                lengths.push_back(ends[k] - starts[k]);
            }
            const int shortest = *std::min_element(lengths.begin(), lengths.end());
            std::vector<double> shorts;  // the short marks
            for (std::size_t k = 0; k < lengths.size(); ++k)
                if (lengths[k] < 1.7 * shortest) shorts.push_back(lengths[k]);
            const double dot = median(shorts);
            std::string text, symbol;
            for (std::size_t k = 0; k < at.size(); ++k) {
                symbol += lengths[k] > 2.0 * dot ? "-" : ".";
                const double gap = k + 1 < at.size() ? at[k + 1] - (at[k] + lengths[k]) : 10 * dot;
                if (gap > 2.0 * dot) {
                    text += morseLetter(symbol);
                    symbol.clear();
                    if (gap > 5.0 * dot && k + 1 < at.size()) text += " ";
                }
            }
            const std::size_t unknown = static_cast<std::size_t>(std::count(text.begin(), text.end(), '?'));
            if (unknown <= text.size() / 4 && 45 <= dot && dot <= 80) {
                // Clean keying has marks of one or three dot lengths and nothing in between.
                int tidy = 0;
                for (std::size_t k = 0; k < lengths.size(); ++k)
                    tidy += std::abs(lengths[k] - dot) < 0.4 * dot || std::abs(lengths[k] - 3 * dot) < 0.7 * dot;
                if (static_cast<double>(tidy) / static_cast<double>(lengths.size()) < 0.95 || unknown > 0)
                    text += "  (uncertain: the keying was not received cleanly)";
                Event e;
                e.when = at[0] / 1000.0;
                e.kind = "morse";
                e.span = 0.3;
                e.named = true;
                e.text = "Morse identification at 1500 Hz: " + text;
                out.push_back(e);
            }
        }
        i = j + 1;
    }
    return out;
}

std::vector<Event> controlEvents(const Audio& x, const std::vector<Event>& dataEvents, const std::vector<std::string>& heardCalls,
                                 bool raw, std::function<void(const std::string&)> progress) {
    // Tone-shift data frames are also single tones on the control grid:
    // anything that overlaps a frame already decoded is not a control frame.
    std::vector<const Event*> before;  // the data and callsign events, in the order given
    std::vector<Span> busy;
    for (std::size_t i = 0; i < dataEvents.size(); ++i)
        if (dataEvents[i].kind == "data" || dataEvents[i].kind == "callsign") {
            before.push_back(&dataEvents[i]);
            Span s = {dataEvents[i].when, dataEvents[i].when + dataEvents[i].span};
            busy.push_back(s);
        }
    if (progress) progress("control frames: searching 16.7 million states for each codeword");
    const ControlTrack track(x);
    const std::vector<ControlFrame> frames = findControlFrames(track, busy);
    std::vector<Heard> heard;
    for (std::size_t i = 0; i < heardCalls.size(); ++i) {
        const std::uint32_t key = stationHash(heardCalls[i]);
        bool found = false;
        for (std::size_t h = 0; h < heard.size(); ++h)
            if (heard[h].key == key) {
                heard[h].call = heardCalls[i];  // a dict keeps the first place, the last value
                found = true;
            }
        if (!found) {
            Heard h = {key, heardCalls[i]};
            heard.push_back(h);
        }
    }
    // Strong tones: above 6 x the row's median and a quarter of its peak;
    // `wide` lets a tone be a quarter bin either side.
    Matrices m;
    {
        const int rows = track.rows(), cols = track.cols();
        std::vector<std::uint8_t> strong(static_cast<std::size_t>(rows) * static_cast<std::size_t>(cols), 0);
        m.wide.assign(strong.size(), 0);
        m.crowd.assign(static_cast<std::size_t>(rows), 0);
        for (int r = 0; r < rows; ++r) {
            const float* p = track.row(r);
            const float med = median(std::vector<float>(p, p + cols));
            const float peak = *std::max_element(p, p + cols);
            const float bar = std::max(6.0f * med, 0.25f * peak);
            std::uint8_t* s = &strong[static_cast<std::size_t>(r) * static_cast<std::size_t>(cols)];
            for (int c = 0; c < cols; ++c) {
                s[c] = p[c] > bar;
                m.crowd[static_cast<std::size_t>(r)] += s[c];
            }
            std::uint8_t* w = &m.wide[static_cast<std::size_t>(r) * static_cast<std::size_t>(cols)];
            for (int c = 0; c < cols; ++c) w[c] = s[c] | (c > 0 ? s[c - 1] : 0) | (c + 1 < cols ? s[c + 1] : 0);
        }
    }
    std::vector<Codeword> observed;
    for (std::size_t i = 0; i < frames.size(); ++i) {
        Rnd r;
        r.at(frames[i].state);
        observed.push_back(drawCodeword(r, frames[i].format, frames[i].family));
    }
    // A session's key must account for its frames.  Several keys can explain
    // two or three single-tone frames, so the candidates that explain the
    // most of those are then compared on how many two-tone frames of their
    // codebooks are in the audio.
    struct Named {
        long long seed;
        Label label;
    };
    std::map<int, Named> named;
    std::vector<TwoTone> twoTone;
    std::set<int> unexplained;
    for (std::size_t i = 0; i < frames.size(); ++i) unexplained.insert(static_cast<int>(i));
    std::map<int, std::pair<Codeword, int> > matchedPairs;  // two-tone frames: step -> (codeword matched, tuning)
    const std::vector<Candidate> candidates = solveSessions(frames);
    for (;;) {
        struct Ranked {
            int count;
            long long seed;
            int family;
            std::map<int, Label> labels;
        };
        std::vector<Ranked> ranked;
        for (std::size_t c = 0; c < candidates.size(); ++c) {
            int still = 0;
            for (std::set<int>::const_iterator s = candidates[c].supporters.begin(); s != candidates[c].supporters.end(); ++s)
                still += unexplained.count(*s) > 0;
            if (still < 2) continue;
            for (int family = 1; family <= 3; ++family) {
                const SessionBooks books(candidates[c].seed, family, heard);
                const std::map<int, Label> all = explainFrames(frames, observed, books, family);
                Ranked r;
                r.seed = candidates[c].seed;
                r.family = family;
                std::set<std::pair<int, std::uint32_t> > different;  // the same frame sent again is no further evidence
                for (std::map<int, Label>::const_iterator l = all.begin(); l != all.end(); ++l)
                    if (unexplained.count(l->first)) {
                        r.labels.insert(*l);
                        different.insert(std::make_pair(frames[static_cast<std::size_t>(l->first)].format,
                                                        frames[static_cast<std::size_t>(l->first)].state));
                    }
                r.count = static_cast<int>(different.size());
                if (r.count >= 2) ranked.push_back(r);
            }
        }
        if (ranked.empty()) break;
        std::stable_sort(ranked.begin(), ranked.end(), [](const Ranked& a, const Ranked& b) { return a.count > b.count; });
        int bestTotal = -1;
        std::size_t best = 0;
        std::vector<TwoTone> bestHits;
        std::map<int, std::pair<Codeword, int> > bestDetails;  // only the winner's matches are kept
        for (std::size_t k = 0; k < ranked.size() && k < 4; ++k) {
            std::vector<double> offsets;
            for (std::map<int, Label>::const_iterator l = ranked[k].labels.begin(); l != ranked[k].labels.end(); ++l)
                offsets.push_back(track.offset(frames[static_cast<std::size_t>(l->first)].step));
            const int offset = static_cast<int>(median(offsets));  // int(): toward zero, as the original
            std::map<int, std::pair<Codeword, int> > details;
            const SessionBooks books(ranked[k].seed, ranked[k].family, heard);
            const std::vector<TwoTone> hits = findTwoTone(track, m, books, ranked[k].seed, offset, busy, &details);
            const int total = ranked[k].count + static_cast<int>(hits.size());
            if (bestTotal < 0 || total > bestTotal) {
                bestTotal = total;
                best = k;
                bestHits = hits;
                bestDetails.swap(details);
            }
        }
        for (std::map<int, std::pair<Codeword, int> >::const_iterator d = bestDetails.begin(); d != bestDetails.end(); ++d)
            matchedPairs[d->first] = d->second;
        for (std::map<int, Label>::const_iterator l = ranked[best].labels.begin(); l != ranked[best].labels.end(); ++l) {
            Named nm = {ranked[best].seed, l->second};
            named[l->first] = nm;
            unexplained.erase(l->first);
        }
        twoTone.insert(twoTone.end(), bestHits.begin(), bestHits.end());
    }
    // Heard from one side only, "the caller under key K" and "the answerer
    // under key K - 228" draw identical codewords (the two sides' offsets
    // differ by 228).  A connect reply is only ever sent by the answerer,
    // which settles it for a session that contains one.
    {
        std::set<long long> seeds;
        for (std::map<int, Named>::const_iterator it = named.begin(); it != named.end(); ++it) seeds.insert(it->second.seed);
        for (std::set<long long>::const_iterator s = seeds.begin(); s != seeds.end(); ++s) {
            bool replies = false, allCaller = true;
            for (std::map<int, Named>::const_iterator it = named.begin(); it != named.end(); ++it) {
                if (it->second.seed != *s) continue;
                const int c = it->second.label.code;
                replies = replies || (15 <= c && c <= 18) || (22 <= c && c <= 25) || (41 <= c && c <= 44);
                allCaller = allCaller && it->second.label.side == kCaller;
            }
            if (!replies || !allCaller) continue;
            for (std::map<int, Named>::iterator it = named.begin(); it != named.end(); ++it)
                if (it->second.seed == *s) {
                    it->second.seed -= 228;
                    it->second.label.side = kAnswerer;
                }
            for (std::size_t t = 0; t < twoTone.size(); ++t)
                if (twoTone[t].seed == *s) {
                    twoTone[t].seed -= 228;
                    twoTone[t].side = kAnswerer;
                }
        }
    }
    // A frame no session explains may still be a connect request, which is
    // drawn straight from (called station's key + a constant): list the keys
    // it would mean, and name the station if one of them belongs to a
    // callsign heard in this recording.
    std::map<int, std::string> requests;
    for (std::size_t index = 0; index < frames.size(); ++index) {
        const ControlFrame& f = frames[index];
        if (named.count(static_cast<int>(index)) || f.format != 0) continue;
        std::vector<std::pair<long long, int> > options;  // (key, bandwidth)
        for (int r = 0; r < 3; ++r) {
            if (kConnectRequest[r].family != f.family) continue;
            const std::vector<long long> xs = reseedArguments(f.state, 513);
            for (std::size_t j = 0; j < xs.size(); ++j) {
                const long long key = xs[j] - kSide[kCaller] - kConnectRequest[r].term;
                if (0 <= key && key < (1LL << 24)) options.push_back(std::make_pair(key, kConnectRequest[r].bandwidth));
            }
        }
        const Heard* known = 0;
        int knownBandwidth = 0;
        for (std::size_t o = 0; o < options.size() && !known; ++o)
            if ((known = findHeard(heard, options[o].first)) != 0) knownBandwidth = options[o].second;
        int repeats = 0;
        bool followed = false;  // something decoded follows one of its repeats within 6 s
        for (std::size_t o = 0; o < frames.size(); ++o) {
            if (frames[o].format != f.format || frames[o].state != f.state) continue;
            ++repeats;
            for (std::size_t e = 0; e < before.size(); ++e) {
                const double gap = before[e]->when - frames[o].step * kStepSeconds;
                followed = followed || (0 < gap && gap < 6.0);
            }
        }
        if (known) {
            requests[static_cast<int>(index)] = fmt("CONNECT REQUEST %d Hz to ", knownBandwidth) + known->call;
        } else if (repeats >= 3 && !options.empty() && !followed) {
            std::string keys;
            for (std::size_t o = 0; o < options.size() && o < 4; ++o)
                keys += (o ? ", " : "") + ("0x" + hex6(options[o].first)) + fmt(" (%d Hz)", options[o].second);
            requests[static_cast<int>(index)] = fmt("sent %d times with nothing else: consistent with a CONNECT REQUEST being repeated; ", repeats) +
                                                "the called station's key would be " + keys;
        }
    }
    // The raw lines under a frame.
    auto received = [&](int step, int symbols) {
        std::string s;
        for (int i = 0; i < symbols; ++i) {
            const int t = track.tone(step + kSteps * i);
            s += (i ? " " : "") + (t >= 0 ? std::to_string(t) : std::string("-"));
        }
        return s;
    };
    auto rawTones = [&](const ControlFrame& f) {
        Rnd r;
        r.at(f.state);
        const Codeword cw = drawCodeword(r, f.format, f.family);
        std::string want;
        for (std::size_t i = 0; i < cw.size(); ++i) want += (i ? " " : "") + std::to_string(cw[i][0]);
        return "\n        tones received (bins of 23.4375 Hz): " + received(f.step, kFormatSymbols[f.format]) +
               "\n        tones of the codeword it matches:    " + want +
               "\n        generator state at the codeword's start: 0x" + hex6(f.state);
    };
    auto rawPairs = [&](int step) {
        // For a two-tone frame: the two strongest tones received in each
        // symbol, and the pairs of its codeword.
        const Codeword& codeword = matchedPairs[step].first;
        const int tuning = matchedPairs[step].second;
        std::string got;
        for (std::size_t i = 0; i < codeword.size(); ++i) {
            const float* row = track.row(std::min(step + kSteps * static_cast<int>(i), track.rows() - 1));
            std::vector<std::pair<float, int> > level;  // grid bins 20..108
            for (int b = 20; b <= 108; ++b) {
                const int col = std::max(0, std::min(track.cols() - 1, b * kOversample - track.lo() + tuning));
                level.push_back(std::make_pair(row[col], b - 20));
            }
            std::stable_sort(level.begin(), level.end(),
                             [](const std::pair<float, int>& a, const std::pair<float, int>& b) { return a.first > b.first; });
            // The second tone is the strongest one that is not the first tone's own skirt.
            int second = -1;
            for (std::size_t k = 1; k < level.size() && second < 0; ++k)
                if (std::abs(level[k].second - level[0].second) > 1) second = level[k].second;
            const int a = 20 + level[0].second, b = 20 + second;
            got += (i ? " " : "") + std::to_string(std::min(a, b)) + "+" + std::to_string(std::max(a, b));
        }
        std::string want;
        for (std::size_t i = 0; i < codeword.size(); ++i) {
            std::vector<int> pair = codeword[i];
            std::sort(pair.begin(), pair.end());
            want += i ? " " : "";
            for (std::size_t k = 0; k < pair.size(); ++k) want += (k ? "+" : "") + std::to_string(pair[k]);
        }
        return "\n        tone pairs received (bins of 23.4375 Hz): " + got + "\n        tone pairs of the codeword it matches:    " + want;
    };
    auto sessionText = [&](long long seed, int side, int code, int format, const std::string& count, const std::string& caller) {
        const Heard* callee = findHeard(heard, seed);
        return std::string("control frame  ") + codeNames().name[code] + "  (sent by the " + kSideName[side] +
               fmt("; format %d, ", format) + count + "; session key 0x" + hex6(seed) +
               (callee ? ", called station " + callee->call : std::string()) + (caller.empty() ? std::string() : "; caller " + caller) + ")";
    };
    std::vector<Event> mine;
    for (std::size_t index = 0; index < frames.size(); ++index) {
        const ControlFrame& f = frames[index];
        const int symbols = kFormatSymbols[f.format];
        Event e;
        e.when = f.step * kStepSeconds;
        e.kind = "control";
        e.span = symbols * kSymbolSamples / kRate;
        e.key = f.state;
        e.format = f.format;
        const std::map<int, std::string>::const_iterator request = requests.find(static_cast<int>(index));
        const std::map<int, Named>::const_iterator nm = named.find(static_cast<int>(index));
        if (request != requests.end()) {
            e.named = true;
            e.text = "control frame  " + request->second + fmt("  (format %d, %d/%d tones)", f.format, f.matched, symbols);
        } else if (nm != named.end()) {
            e.named = true;
            e.code = nm->second.label.code;
            e.text = sessionText(nm->second.seed, nm->second.label.side, nm->second.label.code, f.format,
                                 fmt("%d/%d tones", f.matched, symbols), nm->second.label.caller);
        } else {
            e.text = fmt("control frame  format %d, tone set %d, %d/%d tones  codeword drawn from generator state 0x", f.format,
                         f.family, f.matched, symbols) + hex6(f.state);
        }
        if (raw) e.text += rawTones(f);
        mine.push_back(e);
    }
    for (std::size_t t = 0; t < twoTone.size(); ++t) {
        const TwoTone& tt = twoTone[t];
        Event e;
        e.when = tt.start * kStepSeconds;
        e.kind = "control";
        e.span = kFormatSymbols[2] * kSymbolSamples / kRate;
        e.key = static_cast<std::uint32_t>(tt.seed);  // a key below 228 moved to the answerer wraps: shown signed in the text
        e.named = true;
        e.format = 2;
        e.code = tt.code;
        e.text = sessionText(tt.seed, tt.side, tt.code, 2, fmt("%d/14 tones", tt.score), tt.caller);
        if (raw && matchedPairs.count(tt.start)) e.text += rawPairs(tt.start);
        mine.push_back(e);
    }
    if (progress) progress("Morse identification and tuning tone");
    const std::vector<Event> keyed = keyedTone(x);
    mine.insert(mine.end(), keyed.begin(), keyed.end());

    // A control frame that belongs to no solved session: its meaning is read
    // from what follows it (the first data or callsign frame within 6 s).
    // All events in time order, the data ones first among equals as in the
    // original's list.
    struct Ref {
        const Event* e;
        int mineIndex;  // -1: a data event
    };
    std::vector<Ref> all;
    for (std::size_t i = 0; i < before.size(); ++i) {
        Ref r = {before[i], -1};
        all.push_back(r);
    }
    for (std::size_t i = 0; i < mine.size(); ++i) {
        Ref r = {&mine[i], static_cast<int>(i)};
        all.push_back(r);
    }
    std::stable_sort(all.begin(), all.end(), [](const Ref& a, const Ref& b) { return a.e->when < b.e->when; });
    std::map<std::uint32_t, std::vector<std::string> > meaning;
    for (std::size_t i = 0; i < all.size(); ++i) {
        const Event& e = *all[i].e;
        if (e.kind != "control" || e.named) continue;
        for (std::size_t j = i + 1; j < all.size(); ++j) {
            const Event& later = *all[j].e;
            if (later.when - e.when > 6.0) break;
            if (later.kind == "data" || later.kind == "callsign") {
                meaning[e.key].push_back(later.kind == "callsign" ? std::string("CQ (a callsign frame follows)")
                                                                  : fmt("broadcast announcement, level %d", later.level));
                break;
            }
        }
    }
    // The most frequent meaning of each codeword (on a tie, the one met
    // first: the original's pick among equals depends on set order).
    std::map<std::uint32_t, std::string> names;
    for (std::map<std::uint32_t, std::vector<std::string> >::const_iterator it = meaning.begin(); it != meaning.end(); ++it) {
        int bestCount = 0;
        for (std::size_t k = 0; k < it->second.size(); ++k) {
            const int c = static_cast<int>(std::count(it->second.begin(), it->second.end(), it->second[k]));
            if (c > bestCount) {
                bestCount = c;
                names[it->first] = it->second[k];
            }
        }
    }
    for (std::size_t i = 0; i < mine.size(); ++i) {
        Event& e = mine[i];
        if (e.kind != "control" || e.named) continue;
        const std::map<std::uint32_t, std::string>::const_iterator nm = names.find(e.key);
        const std::string note = "  = " + (nm != names.end() ? nm->second : std::string("meaning not established"));
        const std::size_t nl = e.text.find('\n');  // the meaning belongs on the frame's own line
        if (nl == std::string::npos) e.text += note;
        else e.text.insert(nl, note);
    }
    std::stable_sort(mine.begin(), mine.end(), [](const Event& a, const Event& b) { return a.when < b.when; });
    return mine;
}

}  // namespace vara
}  // namespace dec
