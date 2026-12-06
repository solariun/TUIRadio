// ============================================================================
//  TUIRadio - a terminal software-defined radio receiver, in C++11.
//  SPDX-License-Identifier: GPL-3.0-or-later
// ----------------------------------------------------------------------------
//  File:   src/dtv/Fec.h
//  Layer:  Library libtuiradio-dtv (public header)
//
//  What this file does
//  -------------------
//  The error correction digital television shares (ISDB-T, DVB-T, ATSC):
//
//    ConvEncoder / Viterbi   the K = 7 convolutional code (generators 171 and
//                            133 octal, X from 171 first), punctured to 1/2,
//                            2/3, 3/4, 5/6 or 7/8 (DVB-T / ISDB-T patterns);
//                            the Viterbi decoder is soft-input and streams
//                            (fixed traceback, no termination);
//    ReedSolomon             RS over GF(256) (x^8+x^4+x^3+x^2+1), any number
//                            of parity bytes, shortened codes; RS(204,188)
//                            for ISDB-T / DVB-T (16 parity, roots a^0..a^15);
//    ConvInterleaver         the byte (Forney) interleaver and its inverse
//                            (I = 12 branches, M = 17: branch j delays j*M);
//    EnergyDispersal         the 1 + x^14 + x^15 PRBS (initial 100101010000000).
//
//  Soft bits throughout: a float, > 0 for a 1, < 0 for a 0, 0 for "no
//  idea" (a punctured or erased bit); the magnitude is the confidence.
// ============================================================================
#ifndef TUIRADIO_DTV_FEC_H
#define TUIRADIO_DTV_FEC_H

#include <cstddef>
#include <cstdint>
#include <deque>
#include <vector>

namespace dtv {

// Code rates (index = the TMCC / TPS code: 0 = 1/2 ... 4 = 7/8).
enum class CodeRate { R1_2 = 0, R2_3 = 1, R3_4 = 2, R5_6 = 3, R7_8 = 4 };
// The rate as k/n (1/2 -> 1, 2 ...).
void codeRateFraction(CodeRate r, int& k, int& n);
const char* codeRateName(CodeRate r);  // "2/3"
// The puncturing pattern over the interleaved X1 Y1 X2 Y2 ... stream (1 = sent).
const std::vector<unsigned char>& puncturePattern(CodeRate r);

// The K = 7 convolutional encoder with puncturing: bits in (0 / 1), the
// transmitted bits out, in order.
class ConvEncoder {
public:
    explicit ConvEncoder(CodeRate r = CodeRate::R1_2) : rate_(r), state_(0), phase_(0) {}
    void setRate(CodeRate r) { rate_ = r; phase_ = 0; }
    void reset() { state_ = 0; phase_ = 0; }
    void encode(const unsigned char* bits, std::size_t n, std::vector<unsigned char>& out);

private:
    CodeRate rate_;
    unsigned state_;
    std::size_t phase_;  // position in the puncturing pattern
};

// Depuncturing: the received soft bits of a punctured stream back to X, Y
// pairs (0 where a bit was not sent).  Keeps its place across calls.
class Depuncturer {
public:
    explicit Depuncturer(CodeRate r = CodeRate::R1_2) : rate_(r), phase_(0) {}
    void setRate(CodeRate r) { rate_ = r; phase_ = 0; pending_.clear(); }
    void reset() { phase_ = 0; pending_.clear(); }
    void process(const float* soft, std::size_t n, std::vector<float>& pairs);

private:
    CodeRate rate_;
    std::size_t phase_;
    std::vector<float> pending_;  // an odd half pair waiting for its partner
};

// The Viterbi decoder for the K = 7 code: X, Y soft pairs in, decided bits
// out (0 / 1), `traceback` steps late (the first bits come once enough have
// arrived; flush() gives the rest, ending on the best state).
class Viterbi {
public:
    explicit Viterbi(int traceback = 128);
    // knownStart: the encoder starts at state 0 (else any state, as when
    // joining a stream midway).
    void reset(bool knownStart = true);
    void decode(const float* pairs, std::size_t nPairs, std::vector<unsigned char>& bits);
    void flush(std::vector<unsigned char>& bits);
    // Of the hard decisions on the received bits (non-zero soft values),
    // how many the decoded path contradicts: the channel's bit errors,
    // counted on the bits output so far (a "BER before Viterbi").
    unsigned long long channelBits() const { return channelBits_; }
    unsigned long long channelErrors() const { return channelErrors_; }

private:
    void output(std::size_t steps, std::vector<unsigned char>& bits, bool all);
    int traceback_;
    float metric_[64];
    std::deque<std::uint64_t> decisions_;  // per step: bit s = which predecessor won for state s
    std::deque<float> rx_;                  // the soft pairs of the stored steps (for the error count)
    unsigned long long channelBits_, channelErrors_;
};

// Reed-Solomon over GF(256), primitive polynomial 0x11D, generator roots
// a^fcr .. a^(fcr+nroots-1).  A shortened code RS(n, n - nroots) with
// n <= 255: codewords are the n bytes (the missing leading ones are zero).
class ReedSolomon {
public:
    explicit ReedSolomon(int nroots = 16, int fcr = 0);
    int parity() const { return nroots_; }
    // parity (nroots bytes) for k = len data bytes.
    void encode(const unsigned char* data, std::size_t len, unsigned char* parity) const;
    // Corrects cw (len bytes: data then parity) in place: the number of
    // bytes corrected, or -1 if it cannot be corrected.
    int decode(unsigned char* cw, std::size_t len) const;

private:
    int nroots_, fcr_;
    unsigned char exp_[512], log_[256];
    std::vector<unsigned char> gen_;  // generator polynomial, highest degree first (gen_[0] = 1)
    unsigned char mul(unsigned char a, unsigned char b) const { return a && b ? exp_[log_[a] + log_[b]] : 0; }
};

// Convolutional (Forney) byte interleaver: branch j (= byte index mod I)
// delays j * M bytes; the deinterleaver delays (I - 1 - j) * M, so the
// pair delays every byte (I - 1) * I * M bytes.  `branch` is where the next
// byte goes (callers align it: ISDB-T / DVB-T put the packet's first byte on 0).
class ConvInterleaver {
public:
    ConvInterleaver(int branches, int depth, bool deinterleave);
    void reset();
    unsigned char push(unsigned char b);
    void setBranch(int j) { branch_ = j % static_cast<int>(fifo_.size()); }
    int branch() const { return branch_; }

private:
    std::vector<std::deque<unsigned char> > fifo_;
    int branch_;
};

// The 1 + x^14 + x^15 PRBS (energy dispersal / descrambling: the same XOR).
class EnergyDispersal {
public:
    EnergyDispersal() { reset(); }
    void reset() { reg_ = 0xa9; }  // 100101010000000 (bit 1 .. bit 15)
    unsigned char next() {         // the next 8 bits, first in the MSB
        unsigned char out = 0;
        for (int i = 0; i < 8; ++i) {
            const unsigned fb = ((reg_ >> 13) ^ (reg_ >> 14)) & 1u;
            reg_ = ((reg_ << 1) | fb) & 0x7fffu;
            out = static_cast<unsigned char>(out << 1 | fb);
        }
        return out;
    }

private:
    unsigned reg_;
};

// MPEG-2 CRC-32 (0x04C11DB7, initial ~0, no reflection): sections' CRC.
std::uint32_t crc32Mpeg(const unsigned char* p, std::size_t n);

}  // namespace dtv

#endif
