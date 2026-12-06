// ============================================================================
//  TUIRadio - a terminal software-defined radio receiver, in C++11.
//  SPDX-License-Identifier: GPL-3.0-or-later
// ----------------------------------------------------------------------------
//  File:   src/dtv/Fec.cpp
//  Layer:  Library libtuiradio-dtv
//
//  The convolutional code, Viterbi, Reed-Solomon, byte interleaver and CRC
//  (see Fec.h).  Conventions as ETSI EN 300 744 / ARIB STD-B31 (and as
//  gr-isdbt, GPL-3.0-or-later, which helped confirm them).
// ============================================================================
#include "Fec.h"

#include <algorithm>

namespace dtv {

namespace {

const unsigned kG1 = 0171;  // X
const unsigned kG2 = 0133;  // Y

inline unsigned parity(unsigned v) {
    v ^= v >> 4;
    v ^= v >> 2;
    v ^= v >> 1;
    return v & 1u;
}

// The 7-bit window: the new bit at bit 6, the previous six at bits 5 .. 0
// (bit 5 the most recent).  The next state is window >> 1.
inline unsigned outX(unsigned w) { return parity(w & kG1); }
inline unsigned outY(unsigned w) { return parity(w & kG2); }

}  // namespace

void codeRateFraction(CodeRate r, int& k, int& n) {
    switch (r) {
    case CodeRate::R1_2: k = 1; n = 2; return;
    case CodeRate::R2_3: k = 2; n = 3; return;
    case CodeRate::R3_4: k = 3; n = 4; return;
    case CodeRate::R5_6: k = 5; n = 6; return;
    case CodeRate::R7_8: k = 7; n = 8; return;
    }
    k = 1;
    n = 2;
}

const char* codeRateName(CodeRate r) {
    static const char* names[] = {"1/2", "2/3", "3/4", "5/6", "7/8"};
    const int i = static_cast<int>(r);
    return i >= 0 && i < 5 ? names[i] : "?";
}

const std::vector<unsigned char>& puncturePattern(CodeRate r) {
    static const std::vector<unsigned char> p12 = {1, 1};
    static const std::vector<unsigned char> p23 = {1, 1, 0, 1};
    static const std::vector<unsigned char> p34 = {1, 1, 0, 1, 1, 0};
    static const std::vector<unsigned char> p56 = {1, 1, 0, 1, 1, 0, 0, 1, 1, 0};
    static const std::vector<unsigned char> p78 = {1, 1, 0, 1, 0, 1, 0, 1, 1, 0, 0, 1, 1, 0};
    switch (r) {
    case CodeRate::R2_3: return p23;
    case CodeRate::R3_4: return p34;
    case CodeRate::R5_6: return p56;
    case CodeRate::R7_8: return p78;
    default: return p12;
    }
}

// ---------------------------------------------------------------------------
void ConvEncoder::encode(const unsigned char* bits, std::size_t n, std::vector<unsigned char>& out) {
    const std::vector<unsigned char>& pat = puncturePattern(rate_);
    for (std::size_t i = 0; i < n; ++i) {
        const unsigned w = (static_cast<unsigned>(bits[i] & 1u) << 6) | state_;
        const unsigned xy[2] = {outX(w), outY(w)};
        for (int k = 0; k < 2; ++k) {
            if (pat[phase_]) out.push_back(static_cast<unsigned char>(xy[k]));
            phase_ = (phase_ + 1) % pat.size();
        }
        state_ = w >> 1;
    }
}

void Depuncturer::process(const float* soft, std::size_t n, std::vector<float>& pairs) {
    const std::vector<unsigned char>& pat = puncturePattern(rate_);
    std::size_t i = 0;
    for (;;) {
        if (!pat[phase_]) {
            pending_.push_back(0.0f);
        } else if (i < n) {
            pending_.push_back(soft[i++]);
        } else {
            break;
        }
        phase_ = (phase_ + 1) % pat.size();
    }
    const std::size_t whole = pending_.size() & ~static_cast<std::size_t>(1);
    pairs.insert(pairs.end(), pending_.begin(), pending_.begin() + static_cast<std::ptrdiff_t>(whole));
    pending_.erase(pending_.begin(), pending_.begin() + static_cast<std::ptrdiff_t>(whole));
}

// ---------------------------------------------------------------------------
Viterbi::Viterbi(int traceback) : traceback_(std::max(traceback, 16)) { reset(); }

void Viterbi::reset(bool knownStart) {
    for (int s = 0; s < 64; ++s) metric_[s] = s == 0 || !knownStart ? 0.0f : -1e6f;
    decisions_.clear();
    rx_.clear();
    channelBits_ = channelErrors_ = 0;
}

void Viterbi::decode(const float* pairs, std::size_t nPairs, std::vector<unsigned char>& bits) {
    float next[64];
    for (std::size_t k = 0; k < nPairs; ++k) {
        const float x = pairs[2 * k], y = pairs[2 * k + 1];
        std::uint64_t dec = 0;
        float best = -1e30f;
        for (unsigned ns = 0; ns < 64; ++ns) {
            const unsigned bit = ns >> 5;
            float m[2];
            for (unsigned b0 = 0; b0 < 2; ++b0) {
                const unsigned prev = ((ns << 1) & 0x3fu) | b0;
                const unsigned w = (bit << 6) | prev;
                m[b0] = metric_[prev] + (outX(w) ? x : -x) + (outY(w) ? y : -y);
            }
            if (m[1] > m[0]) {
                next[ns] = m[1];
                dec |= std::uint64_t(1) << ns;
            } else {
                next[ns] = m[0];
            }
            best = std::max(best, next[ns]);
        }
        for (int s = 0; s < 64; ++s) metric_[s] = next[s] - best;  // keep the numbers small
        decisions_.push_back(dec);
        rx_.push_back(x);
        rx_.push_back(y);
    }
    const std::size_t tb = static_cast<std::size_t>(traceback_);
    if (decisions_.size() >= 2 * tb) output(decisions_.size() - tb, bits, false);
}

void Viterbi::flush(std::vector<unsigned char>& bits) {
    if (!decisions_.empty()) output(decisions_.size(), bits, true);
}

// Traces back from the best state over all the stored steps and outputs
// the oldest `steps` of them.
void Viterbi::output(std::size_t steps, std::vector<unsigned char>& bits, bool) {
    const std::size_t n = decisions_.size();
    unsigned s = 0;
    for (unsigned i = 1; i < 64; ++i)
        if (metric_[i] > metric_[s]) s = i;
    std::vector<unsigned char> states(n);
    for (std::size_t i = n; i-- > 0;) {
        states[i] = static_cast<unsigned char>(s);
        s = ((s << 1) & 0x3fu) | static_cast<unsigned>((decisions_[i] >> s) & 1u);
    }
    // s is now the state before step 0.
    unsigned prev = s;
    for (std::size_t i = 0; i < steps; ++i) {
        const unsigned ns = states[i];
        const unsigned bit = ns >> 5;
        const unsigned w = (bit << 6) | prev;
        bits.push_back(static_cast<unsigned char>(bit));
        const float x = rx_[2 * i], y = rx_[2 * i + 1];
        if (x != 0.0f) {
            ++channelBits_;
            if ((x > 0.0f) != (outX(w) != 0)) ++channelErrors_;
        }
        if (y != 0.0f) {
            ++channelBits_;
            if ((y > 0.0f) != (outY(w) != 0)) ++channelErrors_;
        }
        prev = ns;
    }
    decisions_.erase(decisions_.begin(), decisions_.begin() + static_cast<std::ptrdiff_t>(steps));
    rx_.erase(rx_.begin(), rx_.begin() + static_cast<std::ptrdiff_t>(2 * steps));
}

// ---------------------------------------------------------------------------
ReedSolomon::ReedSolomon(int nroots, int fcr) : nroots_(nroots), fcr_(fcr) {
    unsigned x = 1;
    for (int i = 0; i < 255; ++i) {
        exp_[i] = static_cast<unsigned char>(x);
        log_[x] = static_cast<unsigned char>(i);
        x <<= 1;
        if (x & 0x100u) x ^= 0x11Du;
    }
    for (int i = 255; i < 512; ++i) exp_[i] = exp_[i - 255];
    log_[0] = 0;
    // g(x) = prod (x + a^(fcr + i))
    gen_.assign(1, 1);
    for (int i = 0; i < nroots_; ++i) {
        const unsigned char root = exp_[(fcr_ + i) % 255];
        std::vector<unsigned char> g(gen_.size() + 1, 0);
        for (std::size_t k = 0; k < gen_.size(); ++k) {
            g[k] ^= gen_[k];
            g[k + 1] ^= mul(gen_[k], root);
        }
        gen_.swap(g);
    }
}

void ReedSolomon::encode(const unsigned char* data, std::size_t len, unsigned char* parity) const {
    std::vector<unsigned char> r(static_cast<std::size_t>(nroots_), 0);
    for (std::size_t i = 0; i < len; ++i) {
        const unsigned char fb = data[i] ^ r[0];
        for (int k = 0; k + 1 < nroots_; ++k) r[k] = r[k + 1] ^ mul(fb, gen_[k + 1]);
        r[nroots_ - 1] = mul(fb, gen_[nroots_]);
    }
    std::copy(r.begin(), r.end(), parity);
}

int ReedSolomon::decode(unsigned char* cw, std::size_t len) const {
    if (len > 255 || len <= static_cast<std::size_t>(nroots_)) return -1;
    const int nr = nroots_;
    std::vector<unsigned char> S(static_cast<std::size_t>(nr), 0);
    bool clean = true;
    for (int j = 0; j < nr; ++j) {
        const unsigned char a = exp_[(fcr_ + j) % 255];
        unsigned char v = 0;
        for (std::size_t i = 0; i < len; ++i) v = mul(v, a) ^ cw[i];
        S[j] = v;
        if (v) clean = false;
    }
    if (clean) return 0;

    // Berlekamp-Massey: the error locator Lambda.
    std::vector<unsigned char> C(static_cast<std::size_t>(nr) + 1, 0), B(C), T;
    C[0] = B[0] = 1;
    int L = 0, m = 1;
    unsigned char b = 1;
    for (int n = 0; n < nr; ++n) {
        unsigned char d = S[n];
        for (int i = 1; i <= L; ++i) d ^= mul(C[i], S[n - i]);
        if (!d) {
            ++m;
            continue;
        }
        const unsigned char coef = exp_[(log_[d] + 255 - log_[b]) % 255];
        T = C;
        for (int i = 0; i + m <= nr; ++i) C[i + m] ^= mul(coef, B[i]);
        if (2 * L <= n) {
            L = n + 1 - L;
            B = T;
            b = d;
            m = 1;
        } else {
            ++m;
        }
    }
    if (L == 0 || 2 * L > nr) return -1;

    // Omega = S * Lambda mod x^nr.
    std::vector<unsigned char> Om(static_cast<std::size_t>(nr), 0);
    for (int i = 0; i < nr; ++i)
        for (int k = 0; k <= L && k <= i; ++k) Om[i] ^= mul(C[k], S[i - k]);

    // Chien search over the codeword's positions, Forney for the values.
    int found = 0;
    std::vector<std::size_t> where;
    std::vector<unsigned char> value;
    for (std::size_t p = 0; p < len; ++p) {  // p: the power of x (cw[len-1-p])
        const int xinvLog = static_cast<int>((255 - p % 255) % 255);
        unsigned char lv = 0;
        for (int k = 0; k <= L; ++k) lv ^= mul(C[k], exp_[(xinvLog * k) % 255]);
        if (lv) continue;
        unsigned char om = 0, dl = 0;
        for (int k = 0; k < nr; ++k) om ^= mul(Om[k], exp_[(xinvLog * k) % 255]);
        for (int k = 1; k <= L; k += 2) dl ^= mul(C[k], exp_[(xinvLog * (k - 1)) % 255]);
        if (!dl) return -1;
        // e = X^(1 - fcr) * Omega(X^-1) / Lambda'(X^-1)
        const int xl = static_cast<int>(p % 255);
        const int powLog = ((xl * (1 - fcr_)) % 255 + 255) % 255;
        unsigned char e = mul(exp_[powLog], om);
        e = e ? exp_[(log_[e] + 255 - log_[dl]) % 255] : 0;
        where.push_back(len - 1 - p);
        value.push_back(e);
        ++found;
    }
    if (found != L) return -1;
    for (std::size_t i = 0; i < where.size(); ++i) cw[where[i]] ^= value[i];
    return found;
}

// ---------------------------------------------------------------------------
ConvInterleaver::ConvInterleaver(int branches, int depth, bool deinterleave)
    : fifo_(static_cast<std::size_t>(std::max(branches, 1))), branch_(0) {
    const int I = static_cast<int>(fifo_.size());
    for (int j = 0; j < I; ++j) {
        const int d = (deinterleave ? I - 1 - j : j) * depth;
        fifo_[static_cast<std::size_t>(j)].assign(static_cast<std::size_t>(d), 0);
    }
}

void ConvInterleaver::reset() {
    for (std::size_t j = 0; j < fifo_.size(); ++j) std::fill(fifo_[j].begin(), fifo_[j].end(), 0);
    branch_ = 0;
}

unsigned char ConvInterleaver::push(unsigned char b) {
    std::deque<unsigned char>& f = fifo_[static_cast<std::size_t>(branch_)];
    f.push_back(b);
    const unsigned char out = f.front();
    f.pop_front();
    branch_ = (branch_ + 1) % static_cast<int>(fifo_.size());
    return out;
}

// ---------------------------------------------------------------------------
std::uint32_t crc32Mpeg(const unsigned char* p, std::size_t n) {
    std::uint32_t crc = 0xffffffffu;
    for (std::size_t i = 0; i < n; ++i) {
        crc ^= static_cast<std::uint32_t>(p[i]) << 24;
        for (int k = 0; k < 8; ++k) crc = (crc & 0x80000000u) ? (crc << 1) ^ 0x04c11db7u : crc << 1;
    }
    return crc;
}

}  // namespace dtv
