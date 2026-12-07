// Dvbt2Rx.cpp - see Dvbt2Rx.h.

#include "Dvbt2Rx.h"

#include "dsp/Fft.h"

#include <algorithm>
#include <cmath>
#include <cstdarg>
#include <cstdio>
#include <cstdlib>
#include <condition_variable>
#include <deque>
#include <memory>
#include <mutex>
#include <thread>

namespace dtv {
namespace t2 {

namespace {

const double kFs = 64e6 / 7;
const double kPi = 3.14159265358979323846;
const int kTaps = 16, kPhases = 256;
// The pilots' channel history: each new pilot moves it this far (1: the raw
// pilot).  0.35 averages about five pilots (ten symbols with Dy = 2, 40 ms
// at 32K): far below a fixed or slowly moving channel's change.
const float kPilotSmooth = 0.35f;

std::string fmt(const char* f, ...) __attribute__((format(printf, 1, 2)));
std::string fmt(const char* f, ...) {
    char b[512];
    va_list a;
    va_start(a, f);
    std::vsnprintf(b, sizeof b, f, a);
    va_end(a);
    return b;
}

// Interpolation filter: windowed sinc (Blackman), kTaps taps, kPhases phases.
struct Interp {
    std::vector<float> h;  // [phase][tap]
    Interp() {
        h.resize(static_cast<std::size_t>(kPhases + 1) * kTaps);
        for (int p = 0; p <= kPhases; ++p) {
            const double fr = static_cast<double>(p) / kPhases;
            double sum = 0;
            for (int t = 0; t < kTaps; ++t) {
                const double d = (t - (kTaps / 2 - 1)) - fr;  // tap t sits at idx - 7 + t
                const double s = std::fabs(d) < 1e-9 ? 1.0 : std::sin(kPi * d) / (kPi * d);
                const double x = (d + kTaps / 2.0) / kTaps;  // 0..1 across the window
                const double w = x <= 0 || x >= 1 ? 0 : 0.42 - 0.5 * std::cos(2 * kPi * x) + 0.08 * std::cos(4 * kPi * x);
                h[p * kTaps + t] = static_cast<float>(s * w);
                sum += s * w;
            }
            for (int t = 0; t < kTaps; ++t) h[p * kTaps + t] = static_cast<float>(h[p * kTaps + t] / sum);
        }
    }
};
// e^{-j 2pi n / 1024}: the P1 frequency shift.
const std::vector<Cf>& p1Twiddle() {
    static const std::vector<Cf> t = [] {
        std::vector<Cf> v(1024);
        for (int n = 0; n < 1024; ++n) v[n] = std::polar(1.f, static_cast<float>(-2 * kPi * n / 1024));
        return v;
    }();
    return t;
}

const Interp& interp() {
    static const Interp i;
    return i;
}

// 1-D Gray PAM levels (the constellation's axis) for eta bits per cell.
void pamLevels(int mod, std::vector<float>& lv) {
    static const float l2[2] = {1, -1};
    static const float l4[4] = {3, 1, -3, -1};
    static const float l8[8] = {7, 5, 1, 3, -7, -5, -1, -3};
    static const float l16[16] = {15, 13, 9, 11, 1, 3, 7, 5, -15, -13, -9, -11, -1, -3, -7, -5};
    const float* l = mod == Qpsk ? l2 : mod == Qam16 ? l4 : mod == Qam64 ? l8 : l16;
    const int n = 1 << (bitsPerCell(mod) / 2);
    const float norm = mod == Qpsk ? std::sqrt(2.f) : mod == Qam16 ? std::sqrt(10.f) : mod == Qam64 ? std::sqrt(42.f) : std::sqrt(170.f);
    lv.assign(l, l + n);
    for (std::size_t i = 0; i < lv.size(); ++i) lv[i] /= norm;
}

// Max-log LLRs (positive: 0) of one axis value x with weight w.
void pamLlr(const std::vector<float>& lv, int m, float x, float w, float* out) {
    float d0[4], d1[4];
    for (int b = 0; b < m; ++b) d0[b] = d1[b] = 1e30f;
    const int n = static_cast<int>(lv.size());
    for (int i = 0; i < n; ++i) {
        const float e = (x - lv[i]) * (x - lv[i]);
        for (int b = 0; b < m; ++b) {
            if ((i >> (m - 1 - b)) & 1) d1[b] = std::min(d1[b], e);
            else d0[b] = std::min(d0[b], e);
        }
    }
    for (int b = 0; b < m; ++b) out[b] = w * (d1[b] - d0[b]);
}

// pamLlr as a table over the axis value: max-log LLRs are piecewise linear
// in x, so linear interpolation between kLutN bins is exact but for the bins
// that straddle a decision boundary (error far below the level spacing).
struct PamLut {
    static const int kLutN = 4096;
    int m = 0;
    float lo = 0, scale = 0;
    std::vector<float> t;  // (kLutN + 1) x m
    std::vector<float> levels;
    void build(const std::vector<float>& lv, int bits) {
        m = bits;
        levels = lv;
        float mx = 0;
        for (std::size_t i = 0; i < lv.size(); ++i) mx = std::max(mx, std::fabs(lv[i]));
        lo = -2 * mx;
        scale = kLutN / (4 * mx);
        t.assign(static_cast<std::size_t>(kLutN + 1) * m, 0.f);
        for (int i = 0; i <= kLutN; ++i) pamLlr(lv, m, lo + i / scale, 1.f, &t[static_cast<std::size_t>(i) * m]);
    }
    // out[b] = w * LLR_b(x); x beyond the table is clamped to its ends.
    void llr(float x, float w, float* out) const {
        float u = (x - lo) * scale;
        u = std::min(std::max(u, 0.f), static_cast<float>(kLutN) - 1e-3f);
        const int i = static_cast<int>(u);
        const float fr = u - i;
        const float* a = &t[static_cast<std::size_t>(i) * m];
        const float* b = a + m;
        for (int k = 0; k < m; ++k) out[k] = w * (a[k] + (b[k] - a[k]) * fr);
    }
};

// LDPC's early accept: the outer BCH decodes the bits (in place).
struct BchTry {
    const Bch* bch = nullptr;
    bool done = false;
    int fixed = 0;
    static bool accept(const std::uint8_t* hard, void* ctx) {
        BchTry& t = *static_cast<BchTry*>(ctx);
        const int r = t.bch->decode(const_cast<std::uint8_t*>(hard));
        if (r < 0) return false;
        t.done = true;
        t.fixed = r;
        return true;
    }
};

// The PLP's coding tables: built when its coding changes, then read-only
// (shared with the frames the pool is decoding).
struct FecTables {
    FecSize size = FecSize::Normal;
    CodeRate rate = CodeRate::R1_2;
    int mod = -1;
    std::vector<int> perm, l0, shifts;  // bit and cell permutations, shifts by r
    PamLut lut;
};

struct BlockOut {
    std::vector<std::uint8_t> bits;  // kbch, descrambled
    int iterations = 0;
    int bch = 0;
    bool ok = false;
};

// One frame's PLP: its time-de-interleaved cells and the blocks' results.
struct FrameJob {
    std::shared_ptr<const FecTables> t;
    FecParams fp;
    int eta = 0, cellsPer = 0, blocks = 0;
    bool rotated = false;
    Cf unrot = Cf(1, 0);
    double mean = 1;  // the mean CSI
    int iterations = 30;  // LDPC's most
    std::vector<Cf> ti;
    std::vector<float> tw;
    std::vector<int> rOf;  // block -> its index in its TI block
    std::vector<BlockOut> out;
    double es = 0, en = 0;
    std::vector<Cf> cons;
    int next = 0;  // the next block to hand out (Pool::m)
    int left = 0;  // blocks not yet decoded (Pool::m)
};

struct BlockScratch {
    std::vector<Cf> m;
    std::vector<float> mw, cl, llr;
    std::vector<std::uint8_t> hard;
    LdpcCode::Work wk;
};

// Block b: cell de-interleave, demap, bit de-interleave, LDPC, BCH,
// descramble.
void decodeBlock(FrameJob& j, int b, BlockScratch& s) {
    const FecTables& t = *j.t;
    const int cellsPer = j.cellsPer, eta = j.eta, half = eta / 2, n = j.fp.nldpc;
    s.m.resize(static_cast<std::size_t>(cellsPer));
    s.mw.resize(s.m.size());
    s.cl.resize(static_cast<std::size_t>(n));
    s.llr.resize(s.cl.size());
    s.hard.resize(s.cl.size());
    const int off = b * cellsPer;
    const int r = j.rOf[static_cast<std::size_t>(b)];
    const int shift = (r < static_cast<int>(t.shifts.size()) ? t.shifts[static_cast<std::size_t>(r)] : cellShift(t.size, t.mod, r)) % cellsPer;
    const float inv = static_cast<float>(1 / j.mean);
    for (int w = 0; w < cellsPer; ++w) {
        int c = t.l0[w] + shift;  // (l0 < cellsPer: no division)
        if (c >= cellsPer) c -= cellsPer;
        const int i = off + c;
        s.m[w] = j.ti[i];
        s.mw[w] = j.tw[i] * inv;
    }
    for (int c = 0; c < cellsPer; ++c) {
        Cf v;
        float w;
        if (j.rotated) {
            const int nx = c + 1 < cellsPer ? c + 1 : 0;
            v = Cf(s.m[c].real(), s.m[nx].imag()) * j.unrot;
            const float a = s.mw[c], bb = s.mw[nx];
            w = a + bb > 0 ? 2 * a * bb / (a + bb) : 0;
        } else {
            v = s.m[c];
            w = s.mw[c];
        }
        float o[8];
        t.lut.llr(v.real(), w, o);
        t.lut.llr(v.imag(), w, o + half);
        float* cl = &s.cl[static_cast<std::size_t>(c) * eta];
        for (int i = 0; i < half; ++i) {
            cl[2 * i] = o[i];
            cl[2 * i + 1] = o[half + i];
        }
    }
    for (int k = 0; k < n; ++k) s.llr[t.perm[k]] = s.cl[k] * 4.f;
    const LdpcCode& code = ldpcCode(t.size, t.rate);
    const Bch& bch = bchCode(t.size, t.rate);
    BlockOut& bo = j.out[static_cast<std::size_t>(b)];
    BchTry bt;
    bt.bch = &bch;
    bo.iterations = code.decode(s.llr.data(), s.hard.data(), j.iterations, s.wk, &BchTry::accept, &bt);
    bo.bch = bt.done ? bt.fixed : bch.decode(s.hard.data());
    bo.ok = bo.bch >= 0;  // BCH confirms it (LDPC may stop a few checks short)
    bo.bits.assign(s.hard.begin(), s.hard.begin() + j.fp.kbch);
    bbScramble(&bo.bits[0], j.fp.kbch);
}

// FEC worker threads: they take blocks from the frames in order.  They touch
// only the pool and the frames (kept alive by their shared_ptr).
class Pool {
public:
    ~Pool() {
        {
            std::lock_guard<std::mutex> g(m_);
            stop_ = true;
        }
        work_.notify_all();
        for (std::size_t i = 0; i < th_.size(); ++i) th_[i].join();
    }
    void start(int n) {
        while (static_cast<int>(th_.size()) < n) th_.push_back(std::thread(&Pool::run, this));
    }
    void add(const std::shared_ptr<FrameJob>& j) {
        {
            std::lock_guard<std::mutex> g(m_);
            jobs_.push_back(j);
        }
        work_.notify_all();
    }
    // The frame's blocks all decoded (waiting for them with wait).
    bool done(FrameJob& j, bool wait) {
        std::unique_lock<std::mutex> g(m_);
        if (wait)
            while (j.left > 0) done_.wait(g);
        return j.left == 0;
    }

private:
    void run() {
        BlockScratch s;
        std::unique_lock<std::mutex> g(m_);
        for (;;) {
            while (!stop_ && jobs_.empty()) work_.wait(g);
            if (stop_) return;
            std::shared_ptr<FrameJob> j = jobs_.front();
            const int b = j->next++;
            if (j->next >= j->blocks) jobs_.pop_front();
            g.unlock();
            decodeBlock(*j, b, s);
            g.lock();
            if (--j->left == 0) done_.notify_all();
        }
    }
    std::mutex m_;
    std::condition_variable work_, done_;
    std::deque<std::shared_ptr<FrameJob> > jobs_;
    std::vector<std::thread> th_;
    bool stop_ = false;
};

const std::uint8_t kNull[4] = {0x47, 0x1F, 0xFF, 0x10};

}  // namespace

struct Dvbt2Rx::Impl {
    // input
    std::vector<Cf> raw;
    long long base = 0;  // absolute index of raw[0]
    Cf dc = Cf(0, 0);
    double rfHz = 0;
    int workers = 1;
    int wantPlp = -1;
    int fecIterations = 30;

    // timing / frequency
    int state = Dvbt2Status::Searching;
    // Locked frame after frame: between frames the state passes through
    // Signalling (the next P2), which is still the same lock for the status.
    bool tracking = false;
    long long scanPos = 0;
    double t0 = 0;    // the current frame's P1 (absolute raw index)
    double cfo = 0;   // Hz
    double rho = 1;   // raw samples per nominal sample
    bool rhoMeasured = false;
    int lockLost = 0;

    // frame
    P1Info p1;
    bool haveShape = false;
    FrameShape f;
    L1Pre pre;
    L1Post post;
    bool l1ok = false;
    CellLayout layout;
    int postCells = 0;
    int l = 0;  // next symbol
    bool decoded = false;  // this frame's PLP
    std::vector<Cf> cells;
    std::vector<float> csi;
    const PlpInfo* plp = nullptr;
    int plpIndex = -1;

    // per-shape caches
    dsp::detail::Fft fft;
    std::vector<std::uint8_t> p2Map, fcMap;
    std::vector<std::vector<std::uint8_t> > dataMaps;  // by l % dy
    std::vector<int> hP2[2], hData[2], hFc[2];
    std::vector<int> cpList;
    // channel history (referred to the P2's phase) and the phase since, a
    // line over the carriers: phase at the centre, slope per carrier
    std::vector<Cf> hh;
    double phase = 0, slope = 0;

    // PLP FEC: the tables (shared with the pool's frames) and the frames
    // being decoded
    std::shared_ptr<const FecTables> fct;
    static const std::size_t kInFlight = 2;
    std::deque<std::shared_ptr<FrameJob> > inflight;
    Pool pool;

    // BB -> TS
    std::vector<std::uint8_t> carry;
    bool havePrevCrc = false;
    std::uint8_t prevCrc = 0;
    std::vector<std::uint8_t> tsOut;

    // status
    mutable std::mutex mu;
    Dvbt2Status st;
    std::vector<std::string> logs;
    std::vector<Cf> constel;
    std::vector<Cf> lastCells;

    void log(const std::string& s) {
        std::lock_guard<std::mutex> g(mu);
        if (logs.size() < 200) logs.push_back(s);
    }
    void why(const std::string& s) {
        std::lock_guard<std::mutex> g(mu);
        st.why = s;
    }

    long long end() const { return base + static_cast<long long>(raw.size()); }
    const Cf& at(long long i) const { return raw[static_cast<std::size_t>(i - base)]; }

    // n output samples at nominal spacing from absolute raw position start,
    // resampled (rho) and derotated (cfo).
    void fetch(double start, int n, Cf* out) const {
        const Interp& ip = interp();
        const double w = -2 * kPi * cfo / kFs;
        // The derotator runs as a phasor recursion (renormalised every 1024).
        const double a0 = std::fmod(w * start, 2 * kPi);
        std::complex<double> rot(std::cos(a0), std::sin(a0));
        const std::complex<double> step(std::cos(w * rho), std::sin(w * rho));
        for (int i = 0; i < n; ++i) {
            const double t = start + i * rho;
            const long long i0 = static_cast<long long>(std::floor(t));
            const int ph = static_cast<int>((t - i0) * kPhases + 0.5);
            const float* h = &ip.h[static_cast<std::size_t>(ph) * kTaps];
            const Cf* x = &raw[static_cast<std::size_t>(i0 - (kTaps / 2 - 1) - base)];
            float re = 0, im = 0;
            for (int k = 0; k < kTaps; ++k) {
                re += x[k].real() * h[k];
                im += x[k].imag() * h[k];
            }
            out[i] = Cf(re, im) * Cf(static_cast<float>(rot.real()), static_cast<float>(rot.imag()));
            rot *= step;
            if ((i & 1023) == 1023) rot /= std::abs(rot);
        }
    }

    // ---------------------------------------------------------- P1

    float p1Metric(long long t, Cf* c1o = nullptr, Cf* c2o = nullptr) const {
        Cf c1(0, 0), c2(0, 0);
        double e = 0;
        const float tw = static_cast<float>(2 * kPi / 1024);
        for (int n = 0; n < 542; ++n) c1 += at(t + n) * std::conj(at(t + 542 + n)) * std::polar(1.f, -tw * n);
        for (int n = 0; n < 482; ++n) c2 += at(t + 1566 + n) * std::conj(at(t + 1084 + n)) * std::polar(1.f, -tw * (n + 542));
        for (int n = 0; n < 2048; ++n) e += std::norm(at(t + n));
        if (c1o) *c1o = c1;
        if (c2o) *c2o = c2;
        return static_cast<float>((std::abs(c1) + std::abs(c2)) / (e / 2 + 1e-12));
    }

    // Scans [from, to) for a P1; returns its start or -1 (scanPos advanced).
    long long scanP1(long long from, long long to) {
        if (to - from < 4000) return -1;
        const std::vector<Cf>& tw = p1Twiddle();
        auto A = [&](long long n) { return at(n) * std::conj(at(n + 542)) * tw[static_cast<std::size_t>(n & 1023)]; };
        auto B = [&](long long n) { return at(n + 1566) * std::conj(at(n + 1084)) * tw[static_cast<std::size_t>((n + 542) & 1023)]; };
        Cf s1(0, 0), s2(0, 0);
        double e = 0;
        for (long long n = from; n < from + 542; ++n) s1 += A(n);
        for (long long n = from; n < from + 482; ++n) s2 += B(n);
        for (long long n = from; n < from + 2048; ++n) e += std::norm(at(n));
        float best = 0;
        long long bt = -1;
        const long long stop = to - 2100;
        for (long long t = from; t < stop; ++t) {
            const float m = static_cast<float>((std::abs(s1) + std::abs(s2)) / (e / 2 + 1e-12));
            if (m > 0.55f && m > best) {
                best = m;
                bt = t;
            }
            if (bt >= 0 && t > bt + 1500) {
                scanPos = bt + 2048;
                return bt;
            }
            s1 += A(t + 542) - A(t);
            s2 += B(t + 482) - B(t);
            e += std::norm(at(t + 2048)) - std::norm(at(t));
            if ((t & 0xffff) == 0) {  // keep the running sums honest
                s1 = Cf(0, 0);
                s2 = Cf(0, 0);
                e = 0;
                for (long long n = t + 1; n < t + 1 + 542; ++n) s1 += A(n);
                for (long long n = t + 1; n < t + 1 + 482; ++n) s2 += B(n);
                for (long long n = t + 1; n < t + 1 + 2048; ++n) e += std::norm(at(n));
            }
        }
        scanPos = bt >= 0 ? bt : stop;
        return -1;
    }

    // S1 / S2 and the coarse offset of the P1 at t.
    bool decodeP1(long long t, int& s1, int& s2, double& cfoHz) {
        Cf c1, c2;
        p1Metric(t, &c1, &c2);
        const double eps = (std::arg(c2) - std::arg(c1)) / (2 * kPi);
        std::vector<Cf> a(1024);
        for (int n = 0; n < 1024; ++n)
            a[n] = at(t + 542 + n) * std::polar(1.f, static_cast<float>(-2 * kPi * eps * (n + 542) / 1024));
        dsp::detail::Fft f1(1024);
        f1.forward(&a[0]);
        const std::vector<int>& car = p1Carriers();
        float best = 0;
        int bo = 0;
        s1 = s2 = 0;
        std::vector<int> ch;
        for (int off = -8; off <= 8; ++off)
            for (int a1 = 0; a1 < 8; ++a1)
                for (int a2 = 0; a2 < 16; ++a2) {
                    p1Chips(a1, a2, ch);
                    Cf acc(0, 0);
                    for (int k = 1; k < 384; ++k)
                        acc += a[(car[k] + off + 1024) & 1023] * std::conj(a[(car[k - 1] + off + 1024) & 1023]) * static_cast<float>(ch[k] * ch[k - 1]);
                    if (acc.real() > best) {
                        best = acc.real();
                        s1 = a1;
                        s2 = a2;
                        bo = off;
                    }
                }
        cfoHz = (bo + eps) * kFs / 1024;
        return best > 0;
    }

    // ---------------------------------------------------------- shapes

    void setShape(const FrameShape& s) {
        f = s;
        fft.resize(f.fft);
        carrierMap(f, 0, p2Map);
        dataMaps.assign(static_cast<std::size_t>(f.dy), std::vector<std::uint8_t>());
        for (int i = 0; i < f.dy; ++i) carrierMap(f, f.np2 + ((i - f.np2 % f.dy) + f.dy) % f.dy, dataMaps[i]);
        if (f.hasFc()) carrierMap(f, f.symbols() - 1, fcMap);
        for (int o = 0; o < 2; ++o) {
            freqPermutation(f.fft, f.cp2, o != 0, hP2[o]);
            freqPermutation(f.fft, f.cdata, o != 0, hData[o]);
            if (f.hasFc()) freqPermutation(f.fft, f.nfc, o != 0, hFc[o]);
        }
        cpList.clear();
        const std::vector<std::uint8_t>& m0 = dataMaps[0];
        for (int k = 0; k < f.cps; ++k) {
            bool all = true;
            for (int i = 0; i < f.dy && all; ++i) all = dataMaps[i][k] == CContinual;
            if (m0[k] == CContinual && all) cpList.push_back(k);
        }
        hh.assign(static_cast<std::size_t>(f.cps), Cf(1, 0));
    }
    const std::vector<std::uint8_t>& mapOf(int sym) const {
        if (sym < f.np2) return p2Map;
        if (f.hasFc() && sym == f.symbols() - 1) return fcMap;
        return dataMaps[static_cast<std::size_t>(sym % f.dy)];
    }

    // The FFT of symbol `sym` of the frame at t0 (active carriers, the
    // window's early start undone).
    bool symbolFft(int sym, std::vector<Cf>& Y) {
        const int back = std::max(8, f.gi / 8);
        const double nominal = 2048.0 + static_cast<double>(sym) * (f.fft + f.gi) + f.gi - back;
        const double start = t0 + nominal * rho;
        if (start + (f.fft + 64) * rho >= static_cast<double>(end()) || start - 64 < static_cast<double>(base)) return false;
        std::vector<Cf> x(static_cast<std::size_t>(f.fft));
        fetch(start, f.fft, &x[0]);
        fft.forward(&x[0]);
        Y.resize(static_cast<std::size_t>(f.cps));
        const int half = (f.cps - 1) / 2;
        // Undo the early window: e^{+j 2pi bin back / fft}, by recursion.
        const double da = 2 * kPi * static_cast<double>(back) / f.fft;
        std::complex<double> ph = std::polar(1.0, -da * half);
        const std::complex<double> step(std::cos(da), std::sin(da));
        for (int k = 0; k < f.cps; ++k) {
            const int bin = k - half;
            Y[k] = x[(bin + f.fft) % f.fft] * Cf(static_cast<float>(ph.real()), static_cast<float>(ph.imag()));
            ph *= step;
            if ((k & 1023) == 1023) ph /= std::abs(ph);
        }
        return true;
    }

    // Interpolates H over all carriers from the values at `at` (sorted),
    // removing the mean phase slope first.
    void interpolate(const std::vector<int>& at, std::vector<Cf>& H) const {
        if (at.size() < 2) return;
        Cf acc(0, 0);
        for (std::size_t i = 1; i < at.size(); ++i) acc += H[at[i]] * std::conj(H[at[i - 1]]);
        const double slope = std::arg(acc) / std::max(1.0, static_cast<double>(at[1] - at[0]));
        for (std::size_t i = 0; i + 1 < at.size(); ++i) {
            const int a = at[i], b = at[i + 1];
            const Cf ha = H[a] * std::polar(1.f, static_cast<float>(-slope * a)), hb = H[b] * std::polar(1.f, static_cast<float>(-slope * b));
            Cf ph = std::polar(1.f, static_cast<float>(slope * (a + 1)));
            const Cf step = std::polar(1.f, static_cast<float>(slope));
            for (int k = a + 1; k < b; ++k) {
                const float u = static_cast<float>(k - a) / (b - a);
                H[k] = (ha * (1 - u) + hb * u) * ph;
                ph *= step;
            }
        }
    }

    // P2: H from its pilots; the cells (equalised) and CSI into the frame.
    void p2Symbol(int sym, const std::vector<Cf>& Y, std::vector<Cf>& H) {
        H.assign(Y.size(), Cf(0, 0));
        std::vector<int> pl;
        for (int k = 0; k < f.cps; ++k)
            if (p2Map[k] == CP2Pilot) {
                H[k] = Y[k] / pilotValue(f, sym, k, CP2Pilot);
                pl.push_back(k);
            }
        interpolate(pl, H);
        storeCells(sym, Y, H, p2Map, hP2[sym & 1], f.cp2);
        for (int k = 0; k < f.cps; ++k) hh[k] = H[k];  // the history starts from P2
        phase = 0;
        slope = 0;
    }

    void storeCells(int sym, const std::vector<Cf>& Y, const std::vector<Cf>& H, const std::vector<std::uint8_t>& map,
                    const std::vector<int>& h, int n) {
        const int first = symbolFirstCell(f, sym);
        // the carriers on the receiver's DC (the blocker and the tuner's
        // spike spoil them): erased
        const double dcK = (f.cps - 1) / 2.0 - cfo / (kFs / f.fft);
        int q = 0;
        for (int k = 0; k < f.cps && q < n; ++k) {
            if (map[k] != CData) continue;
            float p = std::norm(H[k]);
            if (std::fabs(k - dcK) < 1.6) p = 0;
            const std::size_t c = static_cast<std::size_t>(first + h[q]);
            if (p > 1e-20f) {
                cells[c] = Y[k] * std::conj(H[k]) / std::norm(H[k]);
                csi[c] = p;
            } else if (std::norm(H[k]) > 1e-20f) {
                cells[c] = Y[k] * std::conj(H[k]) / std::norm(H[k]);
                csi[c] = 0;
            } else {
                cells[c] = Cf(0, 0);
                csi[c] = 0;
            }
            ++q;
        }
    }

    void dataSymbol(int sym, const std::vector<Cf>& Y) {
        const std::vector<std::uint8_t>& map = mapOf(sym);
        // The phase against the history, as a line over the carriers: the
        // common phase and its slope (the timing's drift, while the sample
        // clock is not yet measured), from the continual pilots (or, on the
        // FC symbol, its scattered ones), each half of the band apart.
        const bool isFc = f.hasFc() && sym == f.symbols() - 1;
        const double mid = (f.cps - 1) / 2.0;
        Cf acc[2] = {Cf(0, 0), Cf(0, 0)};
        double at[2] = {0, 0}, wt[2] = {0, 0};
        auto add = [&](int k, int kind) {
            const Cf z = Y[k] / pilotValue(f, sym, k, kind) * std::conj(hh[k]);
            const int h = k < mid ? 0 : 1;
            const double w = std::norm(hh[k]);
            acc[h] += z;
            at[h] += w * k;
            wt[h] += w;
        };
        if (!isFc) {
            for (std::size_t i = 0; i < cpList.size(); ++i) add(cpList[i], CContinual);
        } else {
            for (int k = 0; k < f.cps; ++k)
                if (map[k] == CScattered) add(k, CScattered);
        }
        auto wrap = [](double a) { return a - 2 * kPi * std::floor((a + kPi) / (2 * kPi)); };
        if (std::abs(acc[0]) > 0 && std::abs(acc[1]) > 0 && wt[0] > 0 && wt[1] > 0) {
            // each half's phase unwrapped against the line so far
            const double c0 = at[0] / wt[0], c1 = at[1] / wt[1];
            const double d0 = wrap(std::arg(acc[0]) - (phase + slope * (c0 - mid)));
            const double d1 = wrap(std::arg(acc[1]) - (phase + slope * (c1 - mid)));
            if (c1 - c0 > 1) {
                const double ds = (d1 - d0) / (c1 - c0);
                slope += ds;
                phase += d0 + ds * (mid - c0);
            }
        } else if (std::abs(acc[0] + acc[1]) > 0) {
            phase += wrap(std::arg(acc[0] + acc[1]) - phase);
        }
        // e^{-j (phase + slope (k - mid))} over the carriers, by recursion
        std::vector<Cf> rot(Y.size());
        {
            std::complex<double> r = std::polar(1.0, -(phase - slope * mid));
            const std::complex<double> step = std::polar(1.0, -slope);
            for (int k = 0; k < f.cps; ++k) {
                rot[k] = Cf(static_cast<float>(r.real()), static_cast<float>(r.imag()));
                r *= step;
                if ((k & 1023) == 1023) r /= std::abs(r);
            }
        }
        std::vector<Cf> H(Y.size(), Cf(0, 0));
        std::vector<int> grid;
        // Each pilot carrier's channel is smoothed over time (the phase line
        // taken out), not replaced: a raw pilot carries its own noise into
        // every cell interpolated from it, about 1.4 dB of loss, which at
        // 256QAM 3/5 is most of a rooftop signal's margin.
        for (int k = 0; k < f.cps; ++k) {
            if (map[k] == CScattered) hh[k] += kPilotSmooth * (Y[k] / pilotValue(f, sym, k, CScattered) * rot[k] - hh[k]);
            else if (map[k] == CContinual) hh[k] += kPilotSmooth * (Y[k] / pilotValue(f, sym, k, CContinual) * rot[k] - hh[k]);
            if (((k - f.kext) % f.dx + f.dx) % f.dx == 0 || k == f.cps - 1) grid.push_back(k);
        }
        for (std::size_t i = 0; i < grid.size(); ++i) H[grid[i]] = hh[grid[i]] * std::conj(rot[grid[i]]);
        interpolate(grid, H);
        if (isFc) storeCells(sym, Y, H, map, hFc[sym & 1], f.nfc);
        else storeCells(sym, Y, H, map, hData[sym & 1], f.cdata);
    }

    // ---------------------------------------------------------- L1

    bool decodeL1() {
        std::vector<float> llr(1840);
        double err = 0;
        for (int i = 0; i < 1840; ++i) {
            const Cf v = cells[layout.l1pre[i]];
            err += std::norm(v - Cf(v.real() > 0 ? 1.f : -1.f, 0));
        }
        const float s2 = static_cast<float>(std::max(1e-4, err / 1840));
        double mean = 0;
        for (int i = 0; i < 1840; ++i) mean += csi[layout.l1pre[i]];
        mean = std::max(1e-20, mean / 1840);
        for (int i = 0; i < 1840; ++i) {
            const int c = layout.l1pre[i];
            llr[i] = static_cast<float>(2 * cells[c].real() * csi[c] / mean / s2);
        }
        std::vector<std::uint8_t> bits;
        decodeL1Pre(llr.data(), bits);
        L1Pre p;
        if (!parseL1Pre(bits.data(), p)) return false;
        pre = p;
        return true;
    }

    bool decodePost() {
        const int ksig = pre.l1PostInfoSize + 32;
        const int eta = pre.l1Mod == 0 ? 1 : pre.l1Mod == 1 ? 2 : pre.l1Mod == 2 ? 4 : pre.l1Mod == 3 ? 6 : 0;
        if (!eta || ksig > 7032) return false;
        std::vector<float> cl;
        double err = 0, mean = 0;
        for (int i = 0; i < 1840; ++i) {
            const Cf v = cells[layout.l1pre[i]];
            err += std::norm(v - Cf(v.real() > 0 ? 1.f : -1.f, 0));
            mean += csi[layout.l1pre[i]];
        }
        const float s2 = static_cast<float>(std::max(1e-4, err / 1840));
        mean = std::max(1e-20, mean / 1840);
        const int mod = pre.l1Mod == 1 ? Qpsk : pre.l1Mod == 2 ? Qam16 : Qam64;
        std::vector<float> lv;
        if (pre.l1Mod) pamLevels(mod, lv);
        for (int i = 0; i < postCells; ++i) {
            const int c = layout.l1post[i];
            const float w = static_cast<float>(csi[c] / mean / s2);
            if (pre.l1Mod == 0) {
                cl.push_back(2 * cells[c].real() * w);
            } else {
                float o[8];
                const int m = eta / 2;
                pamLlr(lv, m, cells[c].real(), w, o);
                pamLlr(lv, m, cells[c].imag(), w, o + m);
                for (int b = 0; b < m; ++b) {
                    cl.push_back(o[b]);
                    cl.push_back(o[m + b]);
                }
            }
        }
        std::vector<float> sl;
        l1PostDeinterleave(cl, pre.l1Mod, postCells * eta, sl);
        std::vector<std::uint8_t> bits;
        decodeL1Post(sl.data(), ksig, pre.l1Mod, f.np2, bits);
        if (pre.postScrambled) l1Scramble(bits);
        L1Post p;
        if (!parseL1Post(bits.data(), static_cast<int>(bits.size()), pre.numRf, (pre.s2 & 1) != 0, p)) return false;
        post = p;
        return true;
    }

    // ---------------------------------------------------------- frames

    // Guard (when the shape is not known yet) and fine frequency from the
    // P2 symbol's cyclic prefix.
    bool guardAndFine(int& guard) {
        const int fftN = p1.fft();
        // P1 tells the guard group only for 8K and 32K (EN 302 755 table 17);
        // otherwise every guard the FFT size allows (table 8) is a candidate.
        static const int all[7] = {G1_32, G1_16, G1_8, G1_4, G1_128, G19_256, G19_128};
        const int code = (p1.s2 >> 1) & 7;
        int cand[7], nc = 0;
        for (int i = 0; i < 7; ++i) {
            const int g = all[i];
            const bool g19 = g == G1_128 || g == G19_256 || g == G19_128;
            if ((code == 1 || code == 5) && g19) continue;           // 8K / 32K, 1/32..1/4
            if ((code == 6 || code == 7) && !g19) continue;          // 8K / 32K, 1/128..19/128
            if (g19 && fftN < 8192) continue;                        // 1K..4K: no 1/128, 19/x
            if (fftN == 1024 && g == G1_32) continue;
            if (fftN == 32768 && g == G1_4) continue;
            cand[nc++] = g;
        }
        float best = 0;
        guard = -1;
        Cf bestC(0, 0);
        for (int i = 0; i < nc; ++i) {
            if (haveShape && cand[i] != f.guard) continue;
            const int gs = guardSamples(fftN, cand[i]);
            // symbol 1's prefix (where it is only if the guard is right)
            const double s = t0 + (2048.0 + fftN + gs) * rho;
            const long long a = static_cast<long long>(s);
            if (a + gs + fftN + 2 >= end()) return false;
            Cf c(0, 0), c0(0, 0);
            double e1 = 0, e2 = 0;
            for (int n = gs / 8; n < gs; ++n) {
                c += at(a + n) * std::conj(at(a + n + fftN));
                e1 += std::norm(at(a + n));
                e2 += std::norm(at(a + n + fftN));
            }
            const long long a0 = static_cast<long long>(t0 + 2048 * rho);
            for (int n = gs / 8; n < gs; ++n) c0 += at(a0 + n) * std::conj(at(a0 + n + fftN));
            const float m = static_cast<float>(std::abs(c) / std::sqrt(e1 * e2 + 1e-20));
            if (m > best) {
                best = m;
                guard = cand[i];
                bestC = c + c0;
            }
        }
        if (guard < 0 || best < 0.2f) return false;
        const double step = kFs / fftN;
        const double fg = -std::arg(bestC) * kFs / (2 * kPi * fftN);
        const double k = std::floor((cfo - fg) / step + 0.5);
        cfo = fg + k * step;
        return true;
    }

    // Frame start: P2, L1.  false: not yet (more samples) - set *fail on a
    // decode failure.
    bool beginFrame(bool& fail) {
        fail = false;
        const int fftN = p1.fft();
        if (t0 + (2048.0 + 3.0 * (fftN + fftN / 4)) * rho + 64 >= static_cast<double>(end())) return false;
        int guard;
        if (!guardAndFine(guard)) {
            fail = true;
            why("no OFDM symbols after the P1 (guard not found)");
            return true;
        }
        if (rfHz > 0 && !rhoMeasured) rho = 1.0 - cfo / rfHz;
        if (!haveShape) {
            bool ok = false;
            for (int ext = 0; ext < 2 && !ok; ++ext) {
                FrameShape s;
                s.fft = fftN;
                s.extended = ext != 0;
                s.guard = guard;
                s.dataSymbols = 8;
                for (int pp = 1; pp <= 8; ++pp) {
                    s.pp = pp;
                    if (derive(s)) break;
                }
                if (!s.valid) continue;
                setShape(s);
                ok = signalling();
            }
            if (!ok) {
                fail = true;
                why("L1-pre: no good CRC");
                return true;
            }
        } else if (!signalling()) {
            fail = true;
            why("L1 lost");
            return true;
        }
        return true;
    }

    // P2 symbols -> L1-pre (and, with the shape then known, L1-post).
    // The frame's cell layout, made once per shape and L1-post size (it is
    // the frame's every cell: remade each frame it cost as much as a
    // tenth of the demodulation).
    FrameShape layoutShape;
    int layoutPost = -2;
    bool layoutFits(int post) const {
        const FrameShape& a = layoutShape;
        return layoutPost != -2 && (post < 0 || post == layoutPost) && a.fft == f.fft && a.extended == f.extended &&
               a.guard == f.guard && a.pp == f.pp && a.papr == f.papr && a.dataSymbols == f.dataSymbols;
    }
    void makeLayout(int post) {
        cellLayout(f, post, layout);
        layoutShape = f;
        layoutPost = post;
    }

    bool signalling() {
        // integer carrier offset (first frame only): the P2 pilots' coherence
        std::vector<Cf> Y, H;
        if (!haveShape) {
            float best = -1;
            int bo = 0;
            for (int off = -3; off <= 3; ++off) {
                const double save = cfo;
                cfo = save + off * kFs / f.fft;
                if (!symbolFft(0, Y)) {
                    cfo = save;
                    return false;
                }
                Cf acc(0, 0), prev(0, 0);
                bool hp = false;
                for (int k = 0; k < f.cps; ++k)
                    if (p2Map[k] == CP2Pilot) {
                        const Cf h = Y[k] * pilotValue(f, 0, k, CP2Pilot);
                        if (hp) acc += h * std::conj(prev);
                        prev = h;
                        hp = true;
                    }
                if (std::abs(acc) > best) {
                    best = std::abs(acc);
                    bo = off;
                }
                cfo = save;
            }
            cfo += bo * kFs / f.fft;
        }
        cells.assign(static_cast<std::size_t>(f.frameCells()), Cf(0, 0));
        csi.assign(cells.size(), 0.f);
        for (int s = 0; s < f.np2; ++s) {
            if (!symbolFft(s, Y)) return false;
            p2Symbol(s, Y, H);
        }
        // (the L1-pre cells sit where they do whatever L1-post's size: a
        // layout made for this shape before serves)
        if (!layoutFits(-1)) makeLayout(0);
        if (!decodeL1()) return false;
        // the shape L1-pre gives
        FrameShape s;
        s.fft = p1.fft();
        s.extended = pre.bwtExt;
        s.guard = pre.guard;
        s.pp = pre.pilotPattern + 1;
        s.papr = pre.papr;
        s.dataSymbols = pre.numDataSymbols;
        if (pre.s1 != 0 || pre.baseLite) {
            why("not T2-base SISO");
            return false;
        }
        if (!derive(s)) {
            why("L1-pre: impossible frame (" + s.why + ")");
            return false;
        }
        const bool changed = !haveShape || s.fft != f.fft || s.extended != f.extended || s.guard != f.guard || s.pp != f.pp ||
                             s.papr != f.papr || s.dataSymbols != f.dataSymbols;
        if (changed) {
            setShape(s);
            haveShape = true;
            cells.assign(static_cast<std::size_t>(f.frameCells()), Cf(0, 0));
            csi.assign(cells.size(), 0.f);
            for (int q = 0; q < f.np2; ++q) {
                if (!symbolFft(q, Y)) return false;
                p2Symbol(q, Y, H);
            }
            log(fmt("T2 frame: %dK%s, guard %s, PP%d, %d data symbols, %s", f.fft / 1024, f.extended ? " extended" : "",
                    guardName(f.guard), f.pp, f.dataSymbols, f.hasFc() ? "frame closing symbol" : "no FC symbol"));
        }
        const int ksig = pre.l1PostInfoSize + 32;
        postCells = l1PostCells(ksig, pre.l1Mod, f.np2);
        if (postCells <= 0 || postCells != pre.l1PostSize) {
            why("L1-post: a size this receiver does not handle");
            return false;
        }
        if (!layoutFits(postCells)) makeLayout(postCells);
        if (!decodePost()) {
            why("L1-post: bad CRC");
            return false;
        }
        choosePlp();
        return true;
    }

    void choosePlp() {
        plp = nullptr;
        plpIndex = -1;
        for (std::size_t i = 0; i < post.plps.size(); ++i) {
            const PlpInfo& q = post.plps[i];
            if ((wantPlp >= 0 && q.id == wantPlp) || (wantPlp < 0 && q.payload == 3 && plp == nullptr)) {
                plp = &post.plps[i];
                plpIndex = static_cast<int>(i);
            }
        }
        if (!plp) {
            why("no TS PLP");
            return;
        }
        if (plp->type == 2) {
            why("type-2 PLP (sub-slices): not handled");
            plp = nullptr;
        } else if (plp->tiType || plp->frameInterval > 1) {
            why("PLP interleaved over several frames: not handled");
            plp = nullptr;
        }
    }

    // ---------------------------------------------------------- PLP

    void decodePlp() {
        if (!plp || plp->numBlocks <= 0) return;
        const FecSize size = plp->fecType == 0 ? FecSize::Short : FecSize::Normal;
        const CodeRate rate = static_cast<CodeRate>(plp->cod);
        const int mod = plp->mod;
        const FecParams fp = fecParams(size, rate);
        const int eta = bitsPerCell(mod);
        if (!fp.valid || !eta) {
            why("PLP: modulation or code rate unknown");
            return;
        }
        const int cellsPer = fp.nldpc / eta, blocks = plp->numBlocks;
        const long long need = static_cast<long long>(plp->start) + static_cast<long long>(cellsPer) * blocks;
        if (need > static_cast<long long>(layout.data.size())) {
            why("PLP: more cells than the frame holds");
            return;
        }
        if (!fct || fct->mod != mod || fct->size != size || fct->rate != rate) {
            std::shared_ptr<FecTables> t(new FecTables);
            t->mod = mod;
            t->size = size;
            t->rate = rate;
            bitPermutation(size, rate, mod, t->perm);
            cellPermutation(size, mod, t->l0);
            for (int r = 0; r < 64; ++r) t->shifts.push_back(cellShift(size, mod, r));
            std::vector<float> lv;
            pamLevels(mod, lv);
            t->lut.build(lv, eta / 2);
            fct = t;
        }
        std::shared_ptr<FrameJob> job(new FrameJob);
        FrameJob& j = *job;
        j.t = fct;
        j.fp = fp;
        j.eta = eta;
        j.cellsPer = cellsPer;
        j.blocks = blocks;
        j.left = blocks;
        j.iterations = fecIterations;
        j.rotated = plp->rotation != 0;
        j.unrot = std::polar(1.f, j.rotated ? -rotationAngle(mod) : 0.f);
        // time de-interleaving
        std::vector<Cf>& ti = j.ti;
        std::vector<float>& tw = j.tw;
        ti.resize(static_cast<std::size_t>(cellsPer) * blocks);
        tw.resize(ti.size());
        const int nti = plp->tiLength <= 0 ? blocks : plp->tiLength;
        const int small = blocks / nti, big = (blocks + nti - 1) / nti, nBig = blocks % nti;
        int base = 0, src = plp->start;
        if (plp->tiLength <= 0) {
            for (std::size_t i = 0; i < ti.size(); ++i) {
                const int c = layout.data[src + static_cast<int>(i)];
                ti[i] = cells[c];
                tw[i] = csi[c];
            }
        } else {
            for (int s = 0; s < nti; ++s) {
                const int nb = s < nti - nBig ? small : big, cols = 5 * nb, rows = cellsPer / 5;
                for (int k = 0; k < rows; ++k)
                    for (int w = 0; w < cols; ++w) {
                        const int c = layout.data[src++];
                        ti[base + rows * w + k] = cells[c];
                        tw[base + rows * w + k] = csi[c];
                    }
                base += rows * cols;
            }
        }
        // cell de-interleaving: block b, its index r within its TI block
        j.rOf.resize(static_cast<std::size_t>(blocks));
        {
            int b = 0;
            for (int s = 0; s < (plp->tiLength <= 0 ? blocks : nti); ++s) {
                const int nb = plp->tiLength <= 0 ? 1 : (s < nti - nBig ? small : big);
                for (int r = 0; r < nb && b < blocks; ++r) j.rOf[b++] = r;
            }
        }
        double mean = 0;
        for (std::size_t i = 0; i < tw.size(); ++i) mean += tw[i];
        j.mean = std::max(1e-20, mean / std::max<std::size_t>(1, tw.size()));
        // MER from a sample of cells (hard decisions on the unrotated grid),
        // and the constellation (from the first block)
        {
            const std::vector<float>& lv = j.t->lut.levels;
            const std::vector<int>& l0 = j.t->l0;
            const int r0 = j.rOf.empty() ? 0 : j.rOf[0];
            const int shift = r0 < static_cast<int>(j.t->shifts.size()) ? j.t->shifts[static_cast<std::size_t>(r0)] : cellShift(j.t->size, j.t->mod, r0);
            for (int c = 0; c + 1 < cellsPer; c += 3) {
                const Cf a = ti[(l0[c] + shift) % cellsPer], b2 = ti[(l0[c + 1] + shift) % cellsPer];
                const Cf v = j.rotated ? Cf(a.real(), b2.imag()) * j.unrot : a;
                float bi = lv[0], bq = lv[0];
                for (std::size_t i = 0; i < lv.size(); ++i) {
                    if (std::fabs(v.real() - lv[i]) < std::fabs(v.real() - bi)) bi = lv[i];
                    if (std::fabs(v.imag() - lv[i]) < std::fabs(v.imag() - bq)) bq = lv[i];
                }
                j.es += bi * bi + bq * bq;
                j.en += std::norm(v - Cf(bi, bq));
                if (j.cons.size() < 2000) j.cons.push_back(v);
            }
        }
        j.out.resize(static_cast<std::size_t>(blocks));
        if (workers <= 1) {
            BlockScratch s;
            for (int b = 0; b < blocks; ++b) decodeBlock(j, b, s);
            j.left = 0;
            finish(j);
            return;
        }
        // The pool decodes the blocks while the next frame is demodulated;
        // frames are finished in order, at most kInFlight behind.
        pool.start(workers);
        inflight.push_back(job);
        pool.add(job);
        collect(false);
        while (inflight.size() > kInFlight) collect(true, 1);
    }

    // Finishes the frames whose blocks are all decoded, oldest first; with
    // wait, waits for up to `count` of them (all of them when count < 0).
    void collect(bool wait, int count = -1) {
        while (!inflight.empty() && count != 0) {
            FrameJob& j = *inflight.front();
            if (!pool.done(j, wait)) break;
            finish(j);
            inflight.pop_front();
            if (count > 0) --count;
        }
    }

    // The frame's decoded blocks to TS, and the status.
    void finish(FrameJob& j) {
        long ok = 0, bad = 0, fixed = 0, its = 0;
        for (int b = 0; b < j.blocks; ++b) {
            BlockOut& bo = j.out[static_cast<std::size_t>(b)];
            if (bo.ok) {
                ++ok;
                fixed += bo.bch;
            } else {
                ++bad;
            }
            its += std::abs(bo.iterations);
            bbToTs(bo.bits, j.fp.kbch, bo.ok);
        }
        std::lock_guard<std::mutex> g(mu);
        st.fecOk += ok;
        st.fecBad += bad;
        st.bchFixed += fixed;
        st.ldpcIterations = static_cast<float>(its) / std::max(1, j.blocks);
        st.mer = j.en > 0 ? static_cast<float>(10 * std::log10(j.es / j.en)) : 0.f;
        constel.swap(j.cons);
    }

    void emitPacket(const std::uint8_t* p, bool hem) {
        std::uint8_t pkt[188];
        pkt[0] = 0x47;
        if (hem) {
            std::copy(p, p + 187, pkt + 1);
        } else {
            if (havePrevCrc && p[0] != prevCrc) {
                std::lock_guard<std::mutex> g(mu);
                ++st.tsCrcBad;
            }
            std::copy(p + 1, p + 188, pkt + 1);
            std::uint8_t c = 0;
            for (int i = 1; i < 188; ++i)
                for (int b = 7; b >= 0; --b) {
                    const unsigned top = ((c >> 7) ^ (pkt[i] >> b)) & 1u;
                    c = static_cast<std::uint8_t>(c << 1);
                    if (top) c ^= 0xD5;
                }
            prevCrc = c;
            havePrevCrc = true;
        }
        tsOut.insert(tsOut.end(), pkt, pkt + 188);
        std::lock_guard<std::mutex> g(mu);
        ++st.packets;
    }

    void bbToTs(const std::vector<std::uint8_t>& bits, int kbch, bool ok) {
        BbHeader h;
        if (!ok || !parseBbHeader(&bits[0], h)) {
            if (ok) {
                std::lock_guard<std::mutex> g(mu);
                ++st.bbBad;
            }
            carry.clear();
            havePrevCrc = false;
            return;
        }
        if (h.tsGs != 3) {
            why("the PLP carries a generic stream, not TS");
            return;
        }
        const bool hem = h.hem;
        if (!hem && h.issyi) {
            why("ISSY in normal mode: not handled");
            return;
        }
        const int up = hem ? 187 : 188, unit = up + (h.npd ? 1 : 0);
        const int dflBytes = std::min(h.dfl, kbch - 80) / 8;
        std::vector<std::uint8_t> d(static_cast<std::size_t>(dflBytes));
        for (int i = 0; i < dflBytes; ++i) {
            int v = 0;
            for (int b = 0; b < 8; ++b) v = (v << 1) | bits[80 + i * 8 + b];
            d[i] = static_cast<std::uint8_t>(v);
        }
        auto emitUnit = [&](const std::uint8_t* u) {
            if (h.npd) {
                std::uint8_t nul[188];
                std::fill(nul, nul + 188, 0xFF);
                std::copy(kNull, kNull + 4, nul);
                for (int i = 0; i < u[up]; ++i) {
                    tsOut.insert(tsOut.end(), nul, nul + 188);
                    havePrevCrc = false;
                }
            }
            emitPacket(u, hem);
        };
        if (h.syncd == 0xFFFF || h.syncd / 8 > dflBytes) {  // no packet starts here
            carry.insert(carry.end(), d.begin(), d.end());
            if (static_cast<int>(carry.size()) > unit) carry.clear();
            return;
        }
        int p = h.syncd / 8;
        if (!carry.empty()) {
            if (static_cast<int>(carry.size()) + p == unit) {
                carry.insert(carry.end(), d.begin(), d.begin() + p);
                emitUnit(&carry[0]);
            } else {
                havePrevCrc = false;
            }
            carry.clear();
        }
        while (p + unit <= dflBytes) {
            emitUnit(&d[p]);
            p += unit;
        }
        carry.assign(d.begin() + p, d.end());
    }

    // ---------------------------------------------------------- loop

    double frameLength() const { return 2048.0 + static_cast<double>(f.symbols()) * (f.fft + f.gi); }

    bool step() {
        if (state == Dvbt2Status::Searching) {
            if (end() - scanPos < 200000) return false;
            const long long t = scanP1(std::max(scanPos, base), end() - 4000);
            if (t < 0) return true;  // scanned forward
            int s1, s2;
            double c;
            if (!decodeP1(t, s1, s2, c)) return true;
            P1Info pi;
            pi.s1 = s1;
            pi.s2 = s2;
            if (s1 != 0) {
                why(fmt("P1 S1 = %d: not T2-base SISO", s1));
                return true;
            }
            if (haveShape && pi.fft() != f.fft) haveShape = false;
            p1 = pi;
            t0 = static_cast<double>(t);
            if (!haveShape) cfo = c;
            else {
                // keep the fine estimate when only the whole bins agree
                const double step = kFs / 1024;
                if (std::fabs(c - cfo) > step / 2) cfo = c;
            }
            state = Dvbt2Status::Signalling;
            log(fmt("P1: %dK FFT, SISO%s, offset %+.0f Hz", pi.fft() / 1024, pi.fefOrMixed() ? ", FEFs" : "", cfo));
            return true;
        }
        if (state == Dvbt2Status::Signalling) {
            bool fail;
            if (!beginFrame(fail)) return false;
            if (fail) {
                state = Dvbt2Status::Searching;
                tracking = false;
                scanPos = static_cast<long long>(t0) + 2048;
                return true;
            }
            state = Dvbt2Status::Locked;
            tracking = true;
            l = f.np2;
            decoded = false;
            {
                std::lock_guard<std::mutex> g(mu);
                st.why.clear();
            }
            return true;
        }
        // locked: the frame's symbols
        if (l < f.symbols()) {
            std::vector<Cf> Y;
            if (!symbolFft(l, Y)) return false;
            dataSymbol(l, Y);
            ++l;
            return true;
        }
        // end of the frame
        if (!decoded) {
            {
                std::lock_guard<std::mutex> g(mu);
                lastCells = cells;
            }
            decodePlp();
            decoded = true;
            std::lock_guard<std::mutex> g(mu);
            ++st.frames;
        }
        // the next P1, where it should be
        const double expect = t0 + frameLength() * rho;
        const long long e0 = static_cast<long long>(expect);
        if (e0 + 2048 + 3000 >= end()) return false;
        long long bestT = -1;
        float best = 0;
        for (long long t = e0 - 48; t <= e0 + 48; ++t) {
            const float m = p1Metric(t);
            if (m > best) {
                best = m;
                bestT = t;
            }
        }
        if (best < 0.4f) {
            // FEF part or a lost lock: search
            // From just after this frame's P1: when the radio dropped samples
            // the next P1 came early, and searching from where it was due
            // passed it (one more frame lost).
            state = Dvbt2Status::Searching;
            tracking = false;
            scanPos = static_cast<long long>(t0) + 2048;
            log("lost the frame timing: searching");
            return true;
        }
        int s1, s2;
        double c;
        decodeP1(bestT, s1, s2, c);
        if (s1 != 0) {  // a FEF: skip it
            state = Dvbt2Status::Searching;
            tracking = false;
            scanPos = bestT + 2048;
            return true;
        }
        const double err = static_cast<double>(bestT) - expect;
        // the clock: the frame-to-frame drift
        const double adj = err / (frameLength() * rho);
        if (std::fabs(adj) < 2e-4) {
            rho += 0.3 * adj;
            rhoMeasured = true;
        }
        t0 = expect + 0.5 * err;
        state = Dvbt2Status::Signalling;
        return true;
    }

    void trim() {
        long long keep = scanPos;
        if (state != Dvbt2Status::Searching) keep = static_cast<long long>(t0) - 4096;
        keep = std::min(keep, end() - 4096);
        if (keep - base > (1 << 20)) {
            const std::size_t drop = static_cast<std::size_t>(keep - base);
            raw.erase(raw.begin(), raw.begin() + static_cast<std::ptrdiff_t>(drop));
            base += static_cast<long long>(drop);
        }
    }
};

Dvbt2Rx::Dvbt2Rx() : d_(new Impl) {}
Dvbt2Rx::~Dvbt2Rx() {}

void Dvbt2Rx::reset() {
    const double rf = d_->rfHz;
    const int w = d_->workers, p = d_->wantPlp;
    d_.reset(new Impl);
    d_->rfHz = rf;
    d_->workers = w;
    d_->wantPlp = p;
}

void Dvbt2Rx::setRfHz(double hz) { d_->rfHz = hz; }
void Dvbt2Rx::setFecIterations(int n) { d_->fecIterations = std::max(4, std::min(n, 50)); }

void Dvbt2Rx::restart() {
    Impl& d = *d_;
    // The absolute sample count goes on from where it was; what is held is
    // dropped (the new samples do not follow it).
    d.base = d.end();
    d.raw.clear();
    d.state = Dvbt2Status::Searching;
    d.tracking = false;
    d.scanPos = d.base;
    d.decoded = true;
    d.carry.clear();
    d.havePrevCrc = false;
    d.log("samples skipped: searching for the next frame");
}
void Dvbt2Rx::setWorkers(int n) { d_->workers = std::max(1, std::min(n, 64)); }
void Dvbt2Rx::selectPlp(int id) {
    d_->wantPlp = id;
    if (d_->l1ok || d_->haveShape) d_->choosePlp();
}

void Dvbt2Rx::process(const Cf* x, std::size_t n) {
    Impl& d = *d_;
    const std::size_t old = d.raw.size();
    d.raw.resize(old + n);
    Cf dc = d.dc;
    for (std::size_t i = 0; i < n; ++i) {
        Cf v = x[i];
        if (!std::isfinite(v.real()) || !std::isfinite(v.imag())) v = Cf(0, 0);
        dc += (v - dc) * (1.f / 65536);
        d.raw[old + i] = v - dc;
    }
    d.dc = dc;
    for (int guard = 0; guard < 100000 && d.step(); ++guard) {
    }
    d.collect(false);
    d.trim();
    std::lock_guard<std::mutex> g(d.mu);
    d.st.state = d.tracking && d.state == Dvbt2Status::Signalling ? static_cast<int>(Dvbt2Status::Locked) : d.state;
    d.st.p1 = d.p1;
    d.st.shape = d.f;
    d.st.l1 = d.haveShape;
    d.st.pre = d.pre;
    d.st.post = d.post;
    d.st.plp = d.plp ? d.plp->id : -1;
    d.st.cfoHz = d.cfo;
    d.st.clockPpm = (d.rho - 1) * 1e6;
}

void Dvbt2Rx::flush() { d_->collect(true); }

void Dvbt2Rx::takeTs(std::vector<std::uint8_t>& out) {
    out.insert(out.end(), d_->tsOut.begin(), d_->tsOut.end());
    d_->tsOut.clear();
}

void Dvbt2Rx::takeLog(std::vector<std::string>& lines) {
    std::lock_guard<std::mutex> g(d_->mu);
    lines.insert(lines.end(), d_->logs.begin(), d_->logs.end());
    d_->logs.clear();
}

Dvbt2Status Dvbt2Rx::status() const {
    std::lock_guard<std::mutex> g(d_->mu);
    return d_->st;
}

void Dvbt2Rx::constellation(std::vector<Cf>& pts) const {
    std::lock_guard<std::mutex> g(d_->mu);
    pts = d_->constel;
}

void Dvbt2Rx::frameCells(std::vector<Cf>& cells) const {
    std::lock_guard<std::mutex> g(d_->mu);
    cells = d_->lastCells;
}

}  // namespace t2
}  // namespace dtv
