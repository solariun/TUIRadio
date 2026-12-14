// Dvbt2Fec.cpp - see Dvbt2Fec.h.  Written from ETSI EN 302 755 (6.1.1 BCH,
// 6.1.2 LDPC); the parity-address tables are the standard's, taken by
// tools/dvbt2-tables.py out of GNU Radio's gr-dtv (GPL-3.0-or-later).

#include "Dvbt2Fec.h"
#include "Dvbt2Tables.h"

#include <algorithm>
#include <cmath>
#include <cstring>
#include <memory>
#include <mutex>
#include <string>

namespace dtv {
namespace t2 {

const char* codeRateName(CodeRate r) {
    switch (r) {
        case CodeRate::R1_2: return "1/2";
        case CodeRate::R3_5: return "3/5";
        case CodeRate::R2_3: return "2/3";
        case CodeRate::R3_4: return "3/4";
        case CodeRate::R4_5: return "4/5";
        case CodeRate::R5_6: return "5/6";
        case CodeRate::R1_3: return "1/3";
        case CodeRate::R2_5: return "2/5";
        case CodeRate::R1_4: return "1/4";
    }
    return "?";
}

FecParams fecParams(FecSize size, CodeRate rate) {
    FecParams p;
    if (size == FecSize::Normal) {
        // Table 6a (T2 normal frames).
        static const int k[6][3] = {{32400, 32208, 12}, {38880, 38688, 12}, {43200, 43040, 10},
                                    {48600, 48408, 12}, {51840, 51648, 12}, {54000, 53840, 10}};
        const int i = static_cast<int>(rate);
        if (i > 5) return p;
        p.nldpc = 64800;
        p.kldpc = k[i][0];
        p.kbch = k[i][1];
        p.t = k[i][2];
    } else {
        // Table 6b (short frames; 1/4 for L1-pre, 1/3 and 2/5 for T2-Lite).
        int kl = 0, kb = 0;
        switch (rate) {
            case CodeRate::R1_4: kl = 3240; kb = 3072; break;
            case CodeRate::R1_3: kl = 5400; kb = 5232; break;
            case CodeRate::R2_5: kl = 6480; kb = 6312; break;
            case CodeRate::R1_2: kl = 7200; kb = 7032; break;
            case CodeRate::R3_5: kl = 9720; kb = 9552; break;
            case CodeRate::R2_3: kl = 10800; kb = 10632; break;
            case CodeRate::R3_4: kl = 11880; kb = 11712; break;
            case CodeRate::R4_5: kl = 12600; kb = 12432; break;
            case CodeRate::R5_6: kl = 13320; kb = 13152; break;
        }
        p.nldpc = 16200;
        p.kldpc = kl;
        p.kbch = kb;
        p.t = 12;
    }
    p.valid = true;
    return p;
}

// ---------------------------------------------------------------------------
// BCH

namespace {

// The minimal polynomials (6.1.1, Tables 7a / 7b), coefficient i = x^i.
const char* const kPolyNormal[12] = {"10110100000000001", "11001110100000001", "10111101111100001",
                                     "10101010010110101", "11110100111110001", "10101101111011111",
                                     "10100110111101011", "11100110110011101", "10000101011100001",
                                     "11100101101011101", "10110100010111001", "11000111010110001"};
const char* const kPolyShort[12] = {"110101000000001", "100000101001001", "111000100110001", "100010011010101",
                                    "101010101101011", "100100011100011", "101001110011011", "100001001111001",
                                    "111100000110001", "100100100101101", "100010000001101", "111101111010011"};

}  // namespace

Bch::Bch(FecSize size, int kbch) {
    const bool normal = size == FecSize::Normal;
    m_ = normal ? 16 : 14;
    const char* const* polys = normal ? kPolyNormal : kPolyShort;
    // t: 12 unless the normal-frame rate uses 10 (2/3, 5/6: 160 parity bits)
    // or 8 (DVB-S2's 8/9 and 9/10: 128; EN 302 307-1 Table 5a).
    const int kKbch8_9 = 57472, kKbch9_10 = 58192;
    k_ = kbch;
    t_ = 12;
    if (normal && (kbch == 43040 || kbch == 53840)) t_ = 10;
    if (normal && (kbch == kKbch8_9 || kbch == kKbch9_10)) t_ = 8;
    r_ = m_ * t_;
    n_ = k_ + r_;
    // g(x) = product of the first t minimal polynomials.
    std::vector<int> g(1, 1);
    for (int i = 0; i < t_; ++i) {
        const std::string p = polys[i];
        std::vector<int> out(g.size() + p.size() - 1, 0);
        for (std::size_t a = 0; a < g.size(); ++a)
            if (g[a])
                for (std::size_t b = 0; b < p.size(); ++b)
                    if (p[b] == '1') out[a + b] ^= 1;
        g.swap(out);
    }
    // g has degree r_; keep the lower r_ coefficients.
    gen_.assign((r_ + 63) / 64, 0);
    for (int i = 0; i < r_; ++i)
        if (g[i]) gen_[i / 64] |= 1ULL << (i % 64);
    // GF(2^m) from the first polynomial (primitive).
    const int q = 1 << m_;
    exp_.assign(2 * q, 0);
    log_.assign(q, 0);
    int prim = 0;
    for (int i = 0; i <= m_; ++i)
        if (polys[0][i] == '1') prim |= 1 << i;
    int x = 1;
    for (int i = 0; i < q - 1; ++i) {
        exp_[i] = x;
        log_[x] = i;
        x <<= 1;
        if (x & q) x ^= prim;
    }
    for (int i = q - 1; i < 2 * q; ++i) exp_[i] = exp_[i - (q - 1)];
    // byteTab_[v]: the remainder of eight input bits v (MSB first) from a
    // clear register.
    const int words = static_cast<int>(gen_.size());
    std::vector<std::uint64_t> tab(static_cast<std::size_t>(256) * words);
    for (int v = 0; v < 256; ++v) {
        std::uint8_t in[8];
        for (int k = 0; k < 8; ++k) in[k] = static_cast<std::uint8_t>((v >> (7 - k)) & 1);
        remainder(in, 8, &tab[static_cast<std::size_t>(v) * words]);
    }
    byteTab_.swap(tab);
}

// rem = (bits as a polynomial, first bit = highest power) * x^r mod g.
void Bch::remainder(const std::uint8_t* bits, int len, std::uint64_t* rem) const {
    const int words = static_cast<int>(gen_.size());
    for (int w = 0; w < words; ++w) rem[w] = 0;
    const int top = r_ - 1;
    const std::uint64_t topMask = 1ULL << (top % 64);
    const std::uint64_t lastMask = r_ % 64 ? (1ULL << (r_ % 64)) - 1 : ~0ULL;
    int i = 0;
    // Eight bits at a time: the register's top byte and the next eight
    // input bits pick a precomputed remainder (byteTab_).
    if (!byteTab_.empty()) {
        const int hi = r_ - 8;  // the top byte's lowest bit
        for (; i + 8 <= len; i += 8) {
            unsigned v = 0;
            for (int k = 0; k < 8; ++k) v = (v << 1) | (bits[i + k] & 1);
            const int w0 = hi / 64, sh = hi % 64;
            unsigned topByte = static_cast<unsigned>(rem[w0] >> sh);
            if (sh > 56 && w0 + 1 < words) topByte |= static_cast<unsigned>(rem[w0 + 1] << (64 - sh));
            v ^= topByte & 0xFF;
            for (int w = words - 1; w > 0; --w) rem[w] = (rem[w] << 8) | (rem[w - 1] >> 56);
            rem[0] <<= 8;
            rem[words - 1] &= lastMask;
            const std::uint64_t* t = &byteTab_[static_cast<std::size_t>(v) * words];
            for (int w = 0; w < words; ++w) rem[w] ^= t[w];
        }
    }
    for (; i < len; ++i) {
        const bool fb = ((rem[top / 64] & topMask) != 0) ^ (bits[i] & 1);
        for (int w = words - 1; w > 0; --w) rem[w] = (rem[w] << 1) | (rem[w - 1] >> 63);
        rem[0] <<= 1;
        rem[words - 1] &= lastMask;
        if (fb)
            for (int w = 0; w < words; ++w) rem[w] ^= gen_[w];
    }
}

void Bch::encode(const std::uint8_t* bits, std::uint8_t* out) const {
    std::uint64_t rem[4];
    remainder(bits, k_, rem);
    if (out != bits) std::memcpy(out, bits, static_cast<std::size_t>(k_));
    for (int i = 0; i < r_; ++i) {
        const int p = r_ - 1 - i;  // highest power first
        out[k_ + i] = static_cast<std::uint8_t>((rem[p / 64] >> (p % 64)) & 1);
    }
}

// Roots of a polynomial over GF(2^m) known to split into distinct linear
// factors (Berlekamp's trace algorithm): gcd(f, Tr(b x) mod f) for b = 1, a,
// a^2 ... splits f (the trace tells the roots apart for some b), then each
// part again.  For the BCH error locator: about a hundred times fewer field
// products than trying every position (the Chien search).
struct GfRoots {
    const int* ex;  // exp, 2 (2^m - 1) entries
    const int* lg;  // log
    int m, q1;
    int mul(int a, int b) const { return a && b ? ex[lg[a] + lg[b]] : 0; }
    int inv(int a) const { return ex[(q1 - lg[a]) % q1]; }
    static int deg(const int* a, int n) {
        while (n > 0 && a[n] == 0) --n;
        return n;
    }
    // a mod b (degrees da, db; b[db] != 0); returns the remainder's degree
    // (-1 for zero), a overwritten.
    int mod(int* a, int da, const int* b, int db) const {
        const int il = inv(b[db]);
        for (int d = da; d >= db; --d) {
            const int c = mul(a[d], il);
            if (!c) continue;
            for (int i = 0; i <= db; ++i) a[d - db + i] ^= mul(c, b[i]);
        }
        int r = db - 1;
        while (r >= 0 && a[r] == 0) --r;
        return r;
    }
    // all roots of f (degree df >= 1, split, distinct) appended to out
    bool roots(const int* f, int df, int* out, int& n) const {
        if (df == 1) {
            out[n++] = mul(f[0], inv(f[1]));
            return true;
        }
        for (int j = 0; j < m; ++j) {
            // T = Tr(b x) mod f, b = a^j
            int y[26] = {0}, t[26] = {0}, sq[52];
            y[1] = ex[j];
            int dy = 1;  // (df >= 2: b x is already reduced)
            for (int i = 0; i <= dy; ++i) t[i] = y[i];
            for (int k = 1; k < m; ++k) {
                for (int i = 0; i <= 2 * df; ++i) sq[i] = 0;
                for (int i = 0; i <= dy; ++i) sq[2 * i] = mul(y[i], y[i]);
                const int dr = dy < 0 ? -1 : mod(sq, 2 * dy, f, df);
                for (int i = 0; i < df; ++i) y[i] = i <= dr ? sq[i] : 0;
                dy = dr;
                for (int i = 0; i <= dy; ++i) t[i] ^= y[i];
            }
            // g = gcd(f, T)
            int a[26], b[26];
            for (int i = 0; i <= df; ++i) a[i] = f[i];
            for (int i = 0; i < 26; ++i) b[i] = i < df ? t[i] : 0;
            int da = df, db = deg(b, df - 1);
            if (db == 0 && b[0] == 0) continue;  // T = 0: no split
            while (db >= 0 && !(db == 0 && b[0] == 0)) {
                const int dr = mod(a, da, b, db);
                for (int i = 0; i < 26; ++i) std::swap(a[i], b[i]);
                da = db;
                db = dr;
            }
            if (da <= 0 || da >= df) continue;  // gcd 1 or f: try the next b
            // f = g h
            int g[26], h[26] = {0}, rem[26];
            for (int i = 0; i <= da; ++i) g[i] = a[i];
            for (int i = 0; i <= df; ++i) rem[i] = f[i];
            const int il = inv(g[da]);
            for (int d = df; d >= da; --d) {
                const int c = mul(rem[d], il);
                h[d - da] = c;
                if (!c) continue;
                for (int i = 0; i <= da; ++i) rem[d - da + i] ^= mul(c, g[i]);
            }
            return roots(g, da, out, n) && roots(h, df - da, out, n);
        }
        return false;
    }
};

int Bch::decode(std::uint8_t* bits) const {
    std::uint64_t rem[4];
    remainder(bits, n_, rem);
    bool zero = true;
    for (std::size_t w = 0; w < gen_.size(); ++w) zero = zero && rem[w] == 0;
    if (zero) return 0;
    // rem = c(x) x^r mod g: S_j = rem(a^j) * a^(-j r).
    const int q1 = (1 << m_) - 1;
    const int twoT = 2 * t_;  // at most 24
    int S[25] = {0};
    int setBits[256];
    int nset = 0;
    for (int b = 0; b < r_; ++b)
        if ((rem[b / 64] >> (b % 64)) & 1) setBits[nset++] = b;
    for (int j = 1; j <= twoT; ++j) {
        int s = 0;
        for (int i = 0; i < nset; ++i) s ^= exp_[(j * setBits[i]) % q1];
        if (s) s = exp_[((log_[s] - static_cast<long long>(j) * r_) % q1 + q1) % q1];
        S[j] = s;
    }
    auto mul = [&](int a, int b) { return a && b ? exp_[log_[a] + log_[b]] : 0; };
    auto inv = [&](int a) { return exp_[(q1 - log_[a]) % q1]; };
    // Berlekamp-Massey.
    int C[26] = {0}, B[26] = {0}, T[26];
    const int cn = twoT + 2;
    C[0] = B[0] = 1;
    int L = 0, mshift = 1, b = 1;
    for (int nn = 0; nn < twoT; ++nn) {
        int d = S[nn + 1];
        for (int i = 1; i <= L; ++i) d ^= mul(C[i], S[nn + 1 - i]);
        if (d == 0) {
            ++mshift;
            continue;
        }
        const int coef = mul(d, inv(b));
        if (2 * L <= nn) {
            std::memcpy(T, C, sizeof C);
            for (int i = 0; i + mshift < cn; ++i) C[i + mshift] ^= mul(coef, B[i]);
            L = nn + 1 - L;
            std::memcpy(B, T, sizeof B);
            b = d;
            mshift = 1;
        } else {
            for (int i = 0; i + mshift < cn; ++i) C[i + mshift] ^= mul(coef, B[i]);
            ++mshift;
        }
    }
    if (L > t_ || L == 0) return -1;
    // L errors need Lambda to have L distinct roots in GF(2^m): it divides
    // x^(2^m) - x.  x^(2^m) mod Lambda by m squarings (a few thousand
    // field products) turns most words beyond t away before the Chien
    // search (tens of thousands of positions) would.
    {
        const int lead = C[L];
        const int invLead = inv(lead);
        int monic[26];
        for (int i = 0; i <= L; ++i) monic[i] = mul(C[i], invLead);
        int r[26] = {0}, sq[52];
        r[1] = L > 1 ? 1 : 0;
        if (L == 1) r[0] = monic[0];  // x mod (x + c) = c
        for (int k = 0; k < m_; ++k) {
            // square (characteristic 2: coefficient squares at even powers)
            for (int i = 0; i < 2 * L; ++i) sq[i] = 0;
            for (int i = 0; i < L; ++i) sq[2 * i] = mul(r[i], r[i]);
            // reduce mod monic Lambda
            for (int d = 2 * L - 2; d >= L; --d) {
                const int c = sq[d];
                if (!c) continue;
                sq[d] = 0;
                for (int i = 0; i < L; ++i) sq[d - L + i] ^= mul(c, monic[i]);
            }
            for (int i = 0; i < L; ++i) r[i] = sq[i];
        }
        // r must be x (mod Lambda)
        int x[26] = {0};
        if (L > 1) x[1] = 1; else x[0] = monic[0];
        for (int i = 0; i < L; ++i)
            if (r[i] != x[i]) return -1;
    }
    // The roots (Lambda(a^-p) = 0: position n-1-p); one beyond the code's
    // n positions (shortened) means more errors than t.
    int rt[13], nr = 0;
    const GfRoots gr = {&exp_[0], &log_[0], m_, q1};
    if (!gr.roots(C, L, rt, nr) || nr != L) return -1;
    int pos[13], np = 0;
    for (int i = 0; i < nr; ++i) {
        const int p = (q1 - log_[rt[i]]) % q1;
        if (p >= n_) return -1;
        pos[np++] = n_ - 1 - p;
    }
    if (np != L) return -1;
    for (int i = 0; i < np; ++i) bits[pos[i]] ^= 1;
    return L;
}

// ---------------------------------------------------------------------------
// LDPC

namespace {

struct Table {
    const std::uint16_t* data;
    int rows, cols;
};

template <int R, int C>
Table tab(const std::uint16_t (&t)[R][C]) {
    Table x = {&t[0][0], R, C};
    return x;
}

bool ldpcTable(FecSize size, CodeRate rate, Table& t) {
    using namespace t2tab;
    if (size == FecSize::Normal) {
        switch (rate) {
            case CodeRate::R1_2: t = tab(ldpc_tab_1_2N); return true;
            case CodeRate::R3_5: t = tab(ldpc_tab_3_5N); return true;
            case CodeRate::R2_3: t = tab(ldpc_tab_2_3N_DVBT2); return true;
            case CodeRate::R3_4: t = tab(ldpc_tab_3_4N); return true;
            case CodeRate::R4_5: t = tab(ldpc_tab_4_5N); return true;
            case CodeRate::R5_6: t = tab(ldpc_tab_5_6N); return true;
            default: return false;
        }
    }
    switch (rate) {
        case CodeRate::R1_4: t = tab(ldpc_tab_1_4S); return true;
        case CodeRate::R1_3: t = tab(ldpc_tab_1_3S); return true;
        case CodeRate::R2_5: t = tab(ldpc_tab_2_5S); return true;
        case CodeRate::R1_2: t = tab(ldpc_tab_1_2S); return true;
        case CodeRate::R3_5: t = tab(ldpc_tab_3_5S_DVBT2); return true;
        case CodeRate::R2_3: t = tab(ldpc_tab_2_3S); return true;
        case CodeRate::R3_4: t = tab(ldpc_tab_3_4S); return true;
        case CodeRate::R4_5: t = tab(ldpc_tab_4_5S); return true;
        case CodeRate::R5_6: t = tab(ldpc_tab_5_6S); return true;
    }
    return false;
}

}  // namespace

LdpcCode::LdpcCode(FecSize size, CodeRate rate) : n_(0), k_(0) {
    const FecParams fp = fecParams(size, rate);
    Table t;
    if (!fp.valid || !ldpcTable(size, rate, t)) return;
    build(fp.nldpc, fp.kldpc, t.data, t.rows, t.cols);
}

LdpcCode::LdpcCode(int n, int k, const std::uint16_t* table, int rows, int cols) : n_(0), k_(0) {
    build(n, k, table, rows, cols);
}

void LdpcCode::build(int n, int k, const std::uint16_t* table, int rows, int cols) {
    if (!table || n <= 0 || k <= 0 || k >= n) return;
    const Table t = {table, rows, cols};
    const int m = n - k, q = m / 360;
    if (t.rows * 360 != k || q * 360 != m) return;  // (a table that does not fit: refuse)
    // The information bits' parity addresses.
    infoStart_.assign(static_cast<std::size_t>(k) + 1, 0);
    std::vector<int> count(static_cast<std::size_t>(m), 0);
    for (int i = 0; i < k; ++i) {
        const std::uint16_t* row = t.data + (i / 360) * t.cols;
        infoStart_[i + 1] = infoStart_[i] + row[0];
    }
    infoAddr_.resize(static_cast<std::size_t>(infoStart_[k]));
    for (int i = 0; i < k; ++i) {
        const std::uint16_t* row = t.data + (i / 360) * t.cols;
        for (int c = 0; c < row[0]; ++c) {
            const int a = (row[1 + c] + (i % 360) * q) % m;
            infoAddr_[infoStart_[i] + c] = a;
            ++count[a];
        }
    }
    // Checks: their information bits, then p_j and p_(j-1).
    rowStart_.assign(static_cast<std::size_t>(m) + 1, 0);
    for (int j = 0; j < m; ++j) rowStart_[j + 1] = rowStart_[j] + count[j] + (j ? 2 : 1);
    cols_.resize(static_cast<std::size_t>(rowStart_[m]));
    std::vector<int> fill(rowStart_.begin(), rowStart_.end() - 1);
    for (int i = 0; i < k; ++i)
        for (int c = infoStart_[i]; c < infoStart_[i + 1]; ++c) cols_[fill[infoAddr_[c]]++] = i;
    for (int j = 0; j < m; ++j) {
        if (j) cols_[fill[j]++] = k + j - 1;
        cols_[fill[j]++] = k + j;
    }
    // The quasi-cyclic layers (see the header).
    q_ = q;
    const int infoGroups = k / 360;
    std::vector<std::vector<Edge> > byLayer(static_cast<std::size_t>(q));
    for (int g = 0; g < infoGroups; ++g) {
        const std::uint16_t* row = t.data + g * t.cols;
        for (int c = 0; c < row[0]; ++c) {
            const int x = row[1 + c] % m;
            const Edge e = {g, x / q, false};
            byLayer[static_cast<std::size_t>(x % q)].push_back(e);
        }
    }
    for (int r = 0; r < q; ++r) {
        const Edge prev = r ? Edge{infoGroups + r - 1, 0, false} : Edge{infoGroups + q - 1, 1, true};
        const Edge self = {infoGroups + r, 0, false};
        byLayer[static_cast<std::size_t>(r)].push_back(prev);
        byLayer[static_cast<std::size_t>(r)].push_back(self);
    }
    layerStart_.assign(1, 0);
    for (int r = 0; r < q; ++r) {
        edges_.insert(edges_.end(), byLayer[static_cast<std::size_t>(r)].begin(), byLayer[static_cast<std::size_t>(r)].end());
        layerStart_.push_back(static_cast<int>(edges_.size()));
    }
    n_ = n;
    k_ = k;
}

void LdpcCode::encode(const std::uint8_t* bits, std::uint8_t* out) const {
    const int m = n_ - k_;
    std::vector<std::uint8_t> p(static_cast<std::size_t>(m), 0);
    for (int i = 0; i < k_; ++i)
        if (bits[i] & 1)
            for (int c = infoStart_[i]; c < infoStart_[i + 1]; ++c) p[infoAddr_[c]] ^= 1;
    for (int j = 1; j < m; ++j) p[j] ^= p[j - 1];
    if (out != bits) std::memcpy(out, bits, static_cast<std::size_t>(k_));
    std::memcpy(out + k_, &p[0], static_cast<std::size_t>(m));
}

bool LdpcCode::check(const std::uint8_t* bits) const {
    const int m = n_ - k_;
    for (int j = 0; j < m; ++j) {
        int s = 0;
        for (int e = rowStart_[j]; e < rowStart_[j + 1]; ++e) s ^= bits[cols_[e]];
        if (s & 1) return false;
    }
    return true;
}

namespace {

const int kZ = 360;  // the codes' lifting size

// dst[k] = src[(k - shift) mod 360]
inline void gatherShift(const float* src, int shift, float* dst) {
    for (int k = shift; k < kZ; ++k) dst[k] = src[k - shift];
    for (int k = 0; k < shift; ++k) dst[k] = src[k - shift + kZ];
}


// The passes below work on one edge's 360 lanes, whose variables are a
// cyclic shift of a group: lane k reads variable (k - shift) mod 360, so
// each pass runs as two straight runs, [shift, 360) and [0, shift), and
// reads or writes the variables in place (no gathered copy).  Lane 0 of an
// edge with skip0 is absent (left to the caller).

// One edge in: t = the extrinsic input (variable - old message), into the
// layer's running minima and sign.
// (selects, not std::min: so the compiler vectorizes it)
template <bool kFirst>
inline void minRun(const float* __restrict v, int off, const float* __restrict R, float* __restrict t,
                   float* __restrict min1, float* __restrict min2, float* __restrict at, float* __restrict sgn, float fx,
                   int k0, int k1) {
    for (int k = k0; k < k1; ++k) {
        const float x = kFirst ? v[k + off] : v[k + off] - R[k];
        t[k] = x;
        const float a = std::fabs(x);
        const float m1 = min1[k], m2 = min2[k], atv = at[k];
        at[k] = a < m1 ? fx : atv;
        min2[k] = a < m2 ? (a < m1 ? m1 : a) : m2;
        min1[k] = a < m1 ? a : m1;
        sgn[k] *= x < 0 ? -1.f : 1.f;
    }
}

template <bool kFirst>
__attribute__((noinline)) void edgeIn(const float* Vg, int shift, bool skip0, const float* R, float* t, float* min1,
                                      float* min2, float* at, float* sgn, float fx) {
    const int s1 = skip0 && shift == 0 ? 1 : shift;  // [shift, 360) reads Vg[k - shift]
    const int s2 = skip0 && shift != 0 ? 1 : 0;      // [0, shift) reads Vg[k - shift + 360]
    minRun<kFirst>(Vg, -shift, R, t, min1, min2, at, sgn, fx, s1, kZ);
    minRun<kFirst>(Vg, kZ - shift, R, t, min1, min2, at, sgn, fx, s2, shift);
}

// One edge out: its new messages R, and the variables move by (new - old);
// par: the check's parity so far.
template <bool kFirst>
inline void updateRun(float* __restrict v, int off, const float* __restrict t, float* __restrict R,
                      const float* __restrict min1, const float* __restrict min2, const float* __restrict at,
                      const float* __restrict sgn, float* __restrict par, float fx, int k0, int k1) {
    for (int k = k0; k < k1; ++k) {
        const float mag = at[k] == fx ? min2[k] : min1[k];
        const float rn = t[k] < 0 ? -sgn[k] * mag : sgn[k] * mag;
        par[k] = t[k] + rn < 0 ? -par[k] : par[k];
        v[k + off] += kFirst ? rn : rn - R[k];
        R[k] = rn;
    }
}

template <bool kFirst>
__attribute__((noinline)) void edgeOut(float* Vg, int shift, bool skip0, const float* t, float* R, const float* min1,
                                       const float* min2, const float* at, const float* sgn, float* par, float fx) {
    const int s1 = skip0 && shift == 0 ? 1 : shift;
    const int s2 = skip0 && shift != 0 ? 1 : 0;
    updateRun<kFirst>(Vg, -shift, t, R, min1, min2, at, sgn, par, fx, s1, kZ);
    updateRun<kFirst>(Vg, kZ - shift, t, R, min1, min2, at, sgn, par, fx, s2, shift);
    if (skip0) R[0] = 0;
}

}  // namespace

// Layered normalised min-sum over the quasi-cyclic layers: each layer's 360
// checks are independent, so every step is a loop over 360 lanes.
int LdpcCode::decode(const float* llr, std::uint8_t* out, int maxIterations, Work& w, Accept accept, void* ctx,
                     int acceptBelow) const {
    const int q = q_;
    const int maxDeg = 64;
    // variables, grouped: information as is, parity p_(r + k q) at r * 360 + k
    w.l.resize(static_cast<std::size_t>(n_));
    float* V = &w.l[0];
    std::memcpy(V, llr, sizeof(float) * static_cast<std::size_t>(k_));
    for (int r = 0; r < q; ++r)
        for (int k = 0; k < kZ; ++k) V[k_ + r * kZ + k] = llr[k_ + r + k * q];
    // (the messages start at zero: the first iteration does not read them,
    // so they need no clearing)
    w.r.resize(edges_.size() * kZ);
    w.t.resize(static_cast<std::size_t>(maxDeg + 4) * kZ);
    float* T = &w.t[0];  // maxDeg x 360: the extrinsic inputs
    float* min1 = T + maxDeg * kZ;
    float* min2 = min1 + kZ;
    float* sgn = min2 + kZ;  // +1 / -1
    float* at = sgn + kZ;    // the edge of min1 (as float)
    // Normalised min-sum: the smallest input overstates a check's message,
    // by more the more inputs it has.  0.75 suits the DVB-T2 rates (7 to 30
    // inputs); the low DVB-S2 rates (1/4, 1/3, 2/5: 4 to 6 inputs) lose
    // about 1.5 dB with it and want 0.9 (measured: QPSK 1/4 from -0.5 to
    // -2 dB Es/N0).
    const int kLowDegree = 6;
    const float kAlphaLow = 0.9f, kAlpha = 0.75f;
    const float kBig = 1e30f;
    const int limit = accept ? acceptBelow : 0;
    const int checks = q * kZ;
    int it = 0, first = 0;
    int seenAt[64];  // unsatisfied checks after each iteration (by iteration, mod 64)
    for (it = 1; it <= maxIterations; ++it) {
        int seen = 0;
        for (int r = 0; r < q; ++r) {
            const int e0 = layerStart_[r], deg = layerStart_[r + 1] - e0;
            if (deg > maxDeg) continue;  // (no such layer in these codes)
            for (int k = 0; k < kZ; ++k) {
                min1[k] = kBig;
                min2[k] = kBig;
                sgn[k] = 1.f;
                at[k] = -1.f;
            }
            for (int x = 0; x < deg; ++x) {
                const Edge& e = edges_[static_cast<std::size_t>(e0 + x)];
                float* t = T + x * kZ;
                const float* R = &w.r[static_cast<std::size_t>(e0 + x) * kZ];
                if (it == 1)
                    edgeIn<true>(V + e.group * kZ, e.shift, e.skip0, R, t, min1, min2, at, sgn, static_cast<float>(x));
                else
                    edgeIn<false>(V + e.group * kZ, e.shift, e.skip0, R, t, min1, min2, at, sgn, static_cast<float>(x));
                if (e.skip0) t[0] = kBig;
            }
            const float alpha = deg <= kLowDegree ? kAlphaLow : kAlpha;
            for (int k = 0; k < kZ; ++k) {
                min1[k] *= alpha;
                min2[k] *= alpha;
            }
            // new messages; the variables move by (new - old)
            float par[kZ];
            for (int k = 0; k < kZ; ++k) par[k] = 1.f;
            for (int x = 0; x < deg; ++x) {
                const Edge& e = edges_[static_cast<std::size_t>(e0 + x)];
                const float* t = T + x * kZ;
                float* R = &w.r[static_cast<std::size_t>(e0 + x) * kZ];
                if (it == 1)
                    edgeOut<true>(V + e.group * kZ, e.shift, e.skip0, t, R, min1, min2, at, sgn, par, static_cast<float>(x));
                else
                    edgeOut<false>(V + e.group * kZ, e.shift, e.skip0, t, R, min1, min2, at, sgn, par, static_cast<float>(x));
            }
            for (int k = 0; k < kZ; ++k) seen += par[k] < 0;
        }
        // No progress: a block that is not the signal (a frame broken by
        // lost samples, a lost lock) keeps about a tenth of its checks
        // unsatisfied whatever the iterations, where one that will decode
        // halves them in a few.  Giving up early keeps a broken frame from
        // costing fifteen good ones (and the receiver from falling behind).
        if (it == 1) first = seen;
        if ((it == 6 && seen * 10 > first * 9) || (it == 12 && seen * 4 > first * 3))
            if (seen * 50 > checks) {
                hardOut(V, out);
                return -it;
            }
        seenAt[it % 64] = seen;
        if (accept && seen > limit) {
            // Near threshold min-sum settles with tens of checks unsatisfied
            // (a few bits caught in small cycles) and gains a check or two an
            // iteration, where the outer BCH already fixes what is left: its
            // try (a few hundredths of an iteration) whenever under 1/150 of
            // the checks are unsatisfied ends those blocks many iterations
            // early.  And a block whose unsatisfied checks fell by under 2 %
            // in ten iterations will not get there: one last try, then stop
            // (it would only burn the rest of the iterations).
            const bool stalled = it >= 16 && seen * 100 > seenAt[(it - 10) % 64] * 98;
            if (seen * 150 <= checks || stalled) {
                hardOut(V, out);
                if (accept(out, ctx)) return it;
                if (stalled) return -it;
            }
        }
        if (seen > limit + 8) continue;
        // Done when every check holds (or, with accept, when the few left
        // are the outer code's to fix).
        int bad = 0;
        for (int r = 0; r < q && bad <= limit; ++r) {
            float par[kZ];
            for (int k = 0; k < kZ; ++k) par[k] = 1.f;
            for (int x = layerStart_[r]; x < layerStart_[r + 1]; ++x) {
                const Edge& e = edges_[static_cast<std::size_t>(x)];
                float t[kZ];
                gatherShift(V + e.group * kZ, e.shift, t);
                if (e.skip0) t[0] = 1.f;
                for (int k = 0; k < kZ; ++k) par[k] = t[k] < 0 ? -par[k] : par[k];
            }
            for (int k = 0; k < kZ; ++k) bad += par[k] < 0;
        }
        if (bad == 0) break;
        if (bad <= limit) {
            hardOut(V, out);
            if (accept(out, ctx)) return it;
        }
    }
    hardOut(V, out);
    return it <= maxIterations ? it : -maxIterations;
}

void LdpcCode::hardOut(const float* V, std::uint8_t* out) const {
    const int q = q_;
    for (int i = 0; i < k_; ++i) out[i] = V[i] < 0;
    for (int r = 0; r < q; ++r)
        for (int k = 0; k < kZ; ++k) out[k_ + r + k * q] = V[k_ + r * kZ + k] < 0;
}

// ---------------------------------------------------------------------------

namespace {

std::mutex& codesMutex() {
    static std::mutex m;
    return m;
}

int index(FecSize size, CodeRate rate) { return (size == FecSize::Normal ? 0 : 9) + static_cast<int>(rate); }

}  // namespace

const LdpcCode& ldpcCode(FecSize size, CodeRate rate) {
    static std::unique_ptr<LdpcCode> codes[18];
    std::lock_guard<std::mutex> lock(codesMutex());
    std::unique_ptr<LdpcCode>& c = codes[index(size, rate)];
    if (!c) c.reset(new LdpcCode(size, rate));
    return *c;
}

const Bch& bchCode(FecSize size, CodeRate rate) {
    static std::unique_ptr<Bch> codes[18];
    std::lock_guard<std::mutex> lock(codesMutex());
    std::unique_ptr<Bch>& c = codes[index(size, rate)];
    if (!c) {
        FecParams p = fecParams(size, rate);
        c.reset(new Bch(size, p.valid ? p.kbch : 3072));
    }
    return *c;
}

}  // namespace t2
}  // namespace dtv
