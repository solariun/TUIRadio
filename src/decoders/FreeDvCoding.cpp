// ============================================================================
//  tuiradio-decoders - reusable C++11 decoders for radio text and picture
//  modes (part of TUIRadio, https://github.com/solariun/TUIRadio).
//  SPDX-License-Identifier: GPL-3.0-or-later
// ----------------------------------------------------------------------------
//  File:   src/decoders/FreeDvCoding.cpp
//  Layer:  Library libtuiradio-decoders
//
//  What this file does
//  -------------------
//  The error correction and framing helpers of FreeDV, ported from codec2
//  (LGPL-2.1; clone named in FreeDvInternal.h):
//    - LDPC: the HRA_112_112 (700D) and HRA_56_56 (700E) codes, rate 1/2,
//      an accumulator ("H1") parity part; encode() and the sum-product
//      decoder of mpdecode_core.c (Matthew C. Valenti, Rohit Iyer Seshadri,
//      David Rowe) with phi0.c's table approximation of
//      phi(x) = log((e^x + 1) / (e^x - 1)), 100 iterations at most;
//    - symbols_to_llrs: QPSK symbol likelihoods (Demod2D) and bit LLRs by
//      max-star (Somap), with the fixed Es/N0 of 3 freedv_700.c uses;
//    - the Golden Prime interleaver (gp_interleaver.c);
//    - Golay (23,12) for FreeDV 1600 (golay23.c, Tomas Hardin and David
//      Rowe): the tables are built here instead of shipped;
//    - varicode code 1 (varicode.c; the PSK31 table of Peter Martinez G3PLX
//      as Clint Turner KA7OEI laid it out), the text channel.
//  The decoder builds its graph once (codec2 rebuilds it every call); the
//  messages and their order of updates are codec2's.
// ============================================================================
#include "FreeDvInternal.h"

#include <cstdint>

namespace dec {
namespace freedv {
namespace detail {

// --- phi0.c --------------------------------------------------------------------------
namespace {

inline std::int32_t si16(float f) { return static_cast<std::int32_t>(f * (1 << 16)); }

// The binary tree of phi0.c below 1.0, flattened: x > threshold -> value.
const float kPhi0LowT[27] = {0.707107f, 0.500000f, 0.353553f, 0.250000f, 0.176777f, 0.125000f, 0.088388f,
                             0.062500f, 0.044194f, 0.031250f, 0.022097f, 0.015625f, 0.011049f, 0.007812f,
                             0.005524f, 0.003906f, 0.002762f, 0.001953f, 0.001381f, 0.000977f, 0.000691f,
                             0.000488f, 0.000345f, 0.000244f, 0.000173f, 0.000122f, 0.000086f};
const float kPhi0LowV[27] = {0.922449644f, 1.241248638f, 1.573515241f, 1.912825912f, 2.255740095f, 2.600476919f,
                             2.946130351f, 3.292243417f, 3.638586634f, 3.985045009f, 4.331560985f, 4.678105767f,
                             5.024664952f, 5.371231340f, 5.717801329f, 6.064373119f, 6.410945809f, 6.757518949f,
                             7.104092314f, 7.450665792f, 7.797239326f, 8.143812888f, 8.490386464f, 8.836960047f,
                             9.183533634f, 9.530107222f, 9.876680812f};

// mpdecode_core.c max_star0: linear-log-MAP
const double kAjian = -0.24904163195436;
const double kTjian = 2.50681740420944;
inline float maxStar0(float d1, float d2) {
    float diff = d2 - d1;
    if (diff > kTjian) return d2;
    if (diff < -kTjian) return d1;
    if (diff > 0) return static_cast<float>(d2 + kAjian * (diff - kTjian));
    return static_cast<float>(d1 - kAjian * (diff + kTjian));
}

}  // namespace

float phi0(float xf) {
    // Departure from codec2: NaN, negative and huge inputs are clamped before
    // the Q16 conversion (undefined behaviour in C); the results are the ones
    // codec2 gives on common hardware (10 for x <= 0, 0 for x >= 10).
    if (!(xf > 0.0f)) xf = 0.0f;
    if (xf >= 10.0f) return 0.0f;
    std::int32_t x = si16(xf);
    if (x >= si16(5.0f)) return kPhi0Hi[19 - (x >> 15)];
    if (x >= si16(1.0f)) return kPhi0Mid[79 - (x >> 12)];
    for (int k = 0; k < 27; k++)
        if (x > si16(kPhi0LowT[k])) return kPhi0LowV[k];
    return 10.0f;
}

// --- LDPC ----------------------------------------------------------------------------------
// ldpc_codes.c entries and init_c_v_nodes() for H1 codes with shift 0
Ldpc::Ldpc(bool hra56) {
    if (hra56) {
        codeLength_ = 112;
        parityBits_ = 56;
        rowsHcols_ = 56;
        hRows_ = kHRA5656_Hrows;
        hCols_ = kHRA5656_Hcols;
    } else {
        codeLength_ = 224;
        parityBits_ = 112;
        rowsHcols_ = 112;
        hRows_ = kHRA112112_Hrows;
        hCols_ = kHRA112112_Hcols;
    }
    maxRowWeight_ = 3;
    maxColWeight_ = 3;
    maxIter_ = 100;
    const int npb = parityBits_;
    const int dataLen = codeLength_ - parityBits_;   // + shift (0)

    // check nodes: their H_rows entries, then the accumulator's two parity bits
    c_.assign(npb, std::vector<CSub>());
    for (int i = 0; i < npb; i++) {
        int count = 0;
        for (int j = 0; j < maxRowWeight_; j++)
            if (hRows_[i + j * npb] > 0) count++;
        int degree = i == 0 ? count + 1 : count + 2;
        c_[i].assign(degree, CSub());
        for (int j = 0; j < degree - 2; j++) c_[i][j].index = static_cast<unsigned short>(hRows_[i + j * npb] - 1);
        int j = degree - 2;
        if (i == 0)
            c_[i][j].index = static_cast<unsigned short>(hRows_[i + j * npb] - 1);
        else
            c_[i][j].index = static_cast<unsigned short>(dataLen + i - 1);
        c_[i][degree - 1].index = static_cast<unsigned short>(dataLen + i);
        for (int k = 0; k < degree; k++) {
            c_[i][k].socket = 0;
            c_[i][k].message = 0.0f;
        }
    }
    // variable nodes
    v_.assign(codeLength_, std::vector<VSub>());
    for (int i = 0; i < codeLength_; i++) {
        int degree;
        if (i < dataLen) {
            degree = 0;
            for (int j = 0; j < maxColWeight_; j++)
                if (hCols_[i + j * rowsHcols_] > 0) degree++;
        } else {
            degree = i != codeLength_ - 1 ? 2 : 1;
        }
        v_[i].assign(degree, VSub());
        int count = 0;
        for (int j = 0; j < degree; j++) {
            VSub& s = v_[i][j];
            if (i >= dataLen) {
                s.index = static_cast<unsigned short>(i - dataLen + count);
                count++;
            } else {
                s.index = static_cast<unsigned short>(hCols_[i + j * rowsHcols_] - 1);
            }
            s.socket = 0;
            const std::vector<CSub>& cn = c_[s.index];
            for (size_t ci = 0; ci < cn.size(); ci++)
                if (cn[ci].index == i) {
                    s.socket = static_cast<unsigned short>(ci);
                    break;
                }
            s.message = 0.0f;
            s.sign = 0;
        }
    }
    for (int i = 0; i < npb; i++)
        for (size_t j = 0; j < c_[i].size(); j++) {
            const std::vector<VSub>& vn = v_[c_[i][j].index];
            for (size_t vi = 0; vi < vn.size(); vi++)
                if (vn[vi].index == i) {
                    c_[i][j].socket = static_cast<unsigned short>(vi);
                    break;
                }
        }
    initial_.assign(codeLength_, 0.0f);
}

// mpdecode_core.c encode: each parity bit is its row's data bits plus the previous parity
void Ldpc::encode(const unsigned char* data, unsigned char* parity) const {
    unsigned prev = 0;
    for (int p = 0; p < parityBits_; p++) {
        unsigned par = 0;
        for (int i = 0; i < maxRowWeight_; i++) {
            int ind = hRows_[p + i * parityBits_];
            if (ind) par += data[ind - 1];
        }
        unsigned tmp = (par + prev) & 1u;
        prev = tmp;
        parity[p] = static_cast<unsigned char>(tmp);
    }
}

int Ldpc::satisfiedChecks(const unsigned char* cw) const {
    int ok = 0;
    for (int j = 0; j < parityBits_; j++) {
        int x = 0;
        for (size_t i = 0; i < c_[j].size(); i++) x ^= cw[c_[j][i].index] & 1;
        if (x == 0) ok++;
    }
    return ok;
}

// run_ldpc_decoder + SumProduct (dec_type 0, scale factors 1)
int Ldpc::decode(unsigned char* out, const float* input, int* parityCheckCount) {
    *parityCheckCount = 0;
    for (int i = 0; i < codeLength_; i++) {
        initial_[i] = input[i];
        for (size_t j = 0; j < v_[i].size(); j++) {
            v_[i][j].message = phi0(std::fabs(input[i]));
            v_[i][j].sign = input[i] < 0 ? 1 : 0;
        }
    }
    for (int j = 0; j < parityBits_; j++)
        for (size_t i = 0; i < c_[j].size(); i++) c_[j][i].message = 0.0f;

    int result = maxIter_;
    for (int i = 0; i < codeLength_; i++) out[i] = 0;
    for (int iter = 0; iter < maxIter_; iter++) {
        for (int i = 0; i < codeLength_; i++) out[i] = 0;
        // update r (check to variable)
        int ssum = 0;
        for (int j = 0; j < parityBits_; j++) {
            std::vector<CSub>& cn = c_[j];
            const VSub& first = v_[cn[0].index][cn[0].socket];
            int sign = first.sign;
            float phiSum = first.message;
            for (size_t i = 1; i < cn.size(); i++) {
                const VSub& vp = v_[cn[i].index][cn[i].socket];
                phiSum += vp.message;
                sign ^= vp.sign;
            }
            if (sign == 0) ssum++;
            for (size_t i = 0; i < cn.size(); i++) {
                const VSub& vp = v_[cn[i].index][cn[i].socket];
                float p = phi0(phiSum - vp.message);
                cn[i].message = (sign ^ vp.sign) ? -p : p;
            }
        }
        // update q (variable to check), hard decisions
        for (int i = 0; i < codeLength_; i++) {
            float qi = initial_[i];
            for (size_t j = 0; j < v_[i].size(); j++) qi += c_[v_[i][j].index][v_[i][j].socket].message;
            if (qi < 0) out[i] = 1;
            for (size_t j = 0; j < v_[i].size(); j++) {
                VSub& vp = v_[i][j];
                float tempSum = qi - c_[vp.index][vp.socket].message;
                vp.message = phi0(std::fabs(tempSum));
                vp.sign = tempSum > 0 ? 0 : 1;
            }
        }
        // codec2 stops when the data bits are all zero (it compares with an
        // all-zero "data" vector); kept, it only ends the iterations early
        int bitErrors = 0;
        for (int i = 0; i < codeLength_ - parityBits_; i++)
            if (out[i] != 0) bitErrors++;
        if (bitErrors == 0) {
            result = iter + 1;
            break;
        }
        *parityCheckCount = ssum;
        if (ssum == parityBits_) {
            result = iter + 1;
            break;
        }
    }
    return result;
}

// symbols_to_llrs: Demod2D then Somap for QPSK
void symbolsToLlrs(float* llr, const Cf* syms, const float* amps, float esNo, float meanAmp, int nsyms) {
    static const float kSr[4] = {1.0f, 0.0f, 0.0f, -1.0f};
    static const float kSi[4] = {0.0f, 1.0f, -1.0f, 0.0f};
    for (int n = 0; n < nsyms; n++) {
        float like[4];
        for (int j = 0; j < 4; j++) {
            float tempsr = amps[n] * kSr[j] / meanAmp;
            float tempsi = amps[n] * kSi[j] / meanAmp;
            float er = syms[n].r / meanAmp - tempsr;
            float ei = syms[n].i / meanAmp - tempsi;
            like[j] = -esNo * (er * er + ei * ei);
        }
        float num[2] = {-1000000.0f, -1000000.0f}, den[2] = {-1000000.0f, -1000000.0f};
        for (int i = 0; i < 4; i++) {
            int mask = 2;
            for (int k = 0; k < 2; k++) {
                if (mask & i)
                    num[k] = maxStar0(num[k], like[i]);
                else
                    den[k] = maxStar0(den[k], like[i]);
                mask >>= 1;
            }
        }
        llr[2 * n] = -(num[0] - den[0]);
        llr[2 * n + 1] = -(num[1] - den[1]);
    }
}

// --- gp_interleaver.c -------------------------------------------------------------------------
namespace {

int interleaverB(int n) {
    int b = static_cast<int>(std::floor(n / 1.62));
    // next_prime(): the first prime above b
    for (;;) {
        b++;
        bool prime = true;
        for (int i = 2; i < b; i++)
            if (b % i == 0) {
                prime = false;
                break;
            }
        if (prime) return b;
    }
}

}  // namespace

void gpInterleave(Cf* out, const Cf* in, int n) {
    int b = interleaverB(n);
    for (int i = 0; i < n; i++) out[(b * i) % n] = in[i];
}

void gpDeinterleave(Cf* out, const Cf* in, int n) {
    int b = interleaverB(n);
    for (int i = 0; i < n; i++) out[i] = in[(b * i) % n];
}

void gpDeinterleave(float* out, const float* in, int n) {
    int b = interleaverB(n);
    for (int i = 0; i < n; i++) out[i] = in[(b * i) % n];
}

// --- golay23.c ---------------------------------------------------------------------------------
int Golay23::syndrome(int c) {
    const int kPoly = 0xC75;   // 0xAE3 bit-reversed
    for (int x = 11; x >= 0; x--)
        if (c & ((1 << 11) << x)) c ^= kPoly << x;
    return c;
}

int Golay23::popcount(unsigned v) {
    int n = 0;
    while (v) {
        n += v & 1u;
        v >>= 1;
    }
    return n;
}

Golay23::Golay23() : decodingTable_(2048, 0) {
    // golay23_init with RUN_TIME_TABLES: every pattern of up to three errors
    for (int x = 0; x < 23; x++) {
        int d = 1 << x;
        decodingTable_[syndrome(d)] = d;
    }
    for (int x = 0; x < 22; x++)
        for (int y = x + 1; y < 23; y++) {
            int d = (1 << x) | (1 << y);
            decodingTable_[syndrome(d)] = d;
        }
    for (int x = 0; x < 21; x++)
        for (int y = x + 1; y < 22; y++)
            for (int z = y + 1; z < 23; z++) {
                int d = (1 << x) | (1 << y) | (1 << z);
                decodingTable_[syndrome(d)] = d;
            }
    decodingTable_[0] = 0;
}

int Golay23::encode(int data) const {
    int c = (data & 0xFFF) << 11;
    return syndrome(c) | c;
}

int Golay23::decode(int received) const {
    received &= 0x7FFFFF;
    return received ^ decodingTable_[syndrome(received)];
}

// --- varicode.c, code 1 --------------------------------------------------------------------------
namespace {
const int kVaricodeMaxBits = 12;
}

int varicodeEncode(char ch, short* out, int maxOut) {
    unsigned char c = static_cast<unsigned char>(ch);
    if (c >= 128) c = ' ';
    unsigned short packed = static_cast<unsigned short>((kVaricode[2 * c] << 8) + kVaricode[2 * c + 1]);
    int nOut = 0, nZeros = 0, vLen = 0;
    while (nZeros < 2 && nOut < maxOut && vLen <= kVaricodeMaxBits) {
        if (packed & 0x8000) {
            out[nOut] = 1;
            nZeros = 0;
        } else {
            out[nOut] = 0;
            nZeros++;
        }
        packed = static_cast<unsigned short>(packed << 1);
        nOut++;
        vLen++;
    }
    return nOut;
}

void VaricodeDecoder::reset() {
    state_ = 0;
    nZeros_ = 0;
    vLen_ = 0;
    packed_ = 0;
}

// decode_one_bit
bool VaricodeDecoder::bit(int b, char* out) {
    bool found = false;
    if (state_ == 0) {
        if (!b) return false;
        state_ = 1;
    }
    if (b) {
        packed_ = static_cast<unsigned short>(packed_ | (0x8000 >> vLen_));
        nZeros_ = 0;
    } else {
        nZeros_++;
    }
    vLen_++;
    if (nZeros_ == 2) {
        if (vLen_) {
            // with bit errors there may be no match
            unsigned short byte1 = static_cast<unsigned short>(packed_ >> 8);
            unsigned short byte2 = static_cast<unsigned short>(packed_ & 0xff);
            for (int i = 0; i < 128; i++)
                if (byte1 == kVaricode[2 * i] && byte2 == kVaricode[2 * i + 1]) {
                    found = true;
                    *out = static_cast<char>(i);
                }
        }
        reset();
    }
    if (vLen_ > kVaricodeMaxBits) reset();   // runs too long after a bit error
    return found;
}

}  // namespace detail
}  // namespace freedv
}  // namespace dec
