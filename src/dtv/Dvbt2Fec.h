// Dvbt2Fec.h - DVB-T2's forward error correction (ETSI EN 302 755, 6.1):
// the outer BCH code and the inner LDPC code, both frame sizes (64800 and
// 16200 bits), every T2 code rate (and T2-Lite's 1/3 and 2/5, short frames).
// The same codes serve DVB-S2 and DVB-C2 (their 64800-bit 2/3 differs).
//
//  * Bch: systematic encoder; decoder with syndromes, Berlekamp-Massey and a
//    Chien search (t = 12, 10 or 8 by the rate), fast path when the
//    remainder is zero.
//  * LdpcCode: the parity-check structure built from the standard's tables
//    of parity-bit addresses (Annex A / B, numbers in Dvbt2Tables.cpp);
//    encoder (accumulate, then the staircase); decoder: layered,
//    normalised min-sum on soft values with early termination (every check
//    satisfied).  Soft values (LLRs): positive = bit 0.
//
// Bit order everywhere: one byte per bit (0 / 1), in transmission order.

#ifndef TUIRADIO_DTV_DVBT2FEC_H
#define TUIRADIO_DTV_DVBT2FEC_H

#include <cstdint>
#include <vector>

namespace dtv {
namespace t2 {

enum class FecSize { Normal, Short };  // 64800, 16200 bits

// The code rates as L1 signals them (PLP_COD: 0 1/2, 1 3/5, 2 2/3, 3 3/4,
// 4 4/5, 5 5/6, 6 1/3, 7 2/5), plus 1/4 (short frames: L1-pre).
enum class CodeRate { R1_2 = 0, R3_5, R2_3, R3_4, R4_5, R5_6, R1_3, R2_5, R1_4 };
const char* codeRateName(CodeRate r);

struct FecParams {
    int nldpc = 0, kldpc = 0;  // the LDPC codeword and its information part (= Nbch)
    int kbch = 0;              // the BCH information part (the BB frame)
    int t = 0;                 // BCH errors corrected
    bool valid = false;
};
FecParams fecParams(FecSize size, CodeRate rate);

class Bch {
public:
    Bch(FecSize size, int kbch);
    int n() const { return n_; }
    int k() const { return k_; }
    // bits[0..k) -> out[0..n) (out = bits followed by the parity).
    void encode(const std::uint8_t* bits, std::uint8_t* out) const;
    // Corrects bits[0..n) in place: the number of bits corrected, or -1 when
    // it cannot (more than t errors seen).
    int decode(std::uint8_t* bits) const;

private:
    void remainder(const std::uint8_t* bits, int len, std::uint64_t* rem) const;
    int m_, n_, k_, r_, t_;
    std::vector<std::uint64_t> gen_;  // the generator, r bits (x^r implicit)
    std::vector<int> log_, exp_;      // GF(2^m)
    std::vector<std::uint64_t> byteTab_;  // 256 x words: see remainder
};

class LdpcCode {
public:
    LdpcCode(FecSize size, CodeRate rate);
    // Any code of the family from its table of parity-bit addresses: one row
    // per 360 information bits, its count first, then the addresses (n bits
    // in all, k of them information).  DVB-S2 builds its own rates so.
    LdpcCode(int n, int k, const std::uint16_t* table, int rows, int cols);
    bool valid() const { return n_ > 0; }
    int n() const { return n_; }
    int k() const { return k_; }
    int checks() const { return n_ - k_; }
    std::size_t edges() const { return cols_.size(); }

    // bits[0..k) -> out[0..n) (systematic: out begins with bits).
    void encode(const std::uint8_t* bits, std::uint8_t* out) const;

    // llr[0..n) in, hard bits out[0..n); returns the iterations used, or
    // minus the iterations run when some check is still unsatisfied at the
    // end (maxIterations, or fewer when the unsatisfied checks stopped
    // falling: not a codeword near this; the bits are then the best guess).  work: reusable scratch (any state).
    struct Work {
        std::vector<float> l, r, t;
    };
    // accept (optional): asked with the hard bits when only a few checks
    // (up to acceptBelow) are still unsatisfied; true stops there (the outer
    // BCH has decoded them).  Min-sum near threshold often settles a few
    // bits short of every check, and then would run to maxIterations.
    typedef bool (*Accept)(const std::uint8_t* hard, void* ctx);
    int decode(const float* llr, std::uint8_t* out, int maxIterations, Work& work, Accept accept = nullptr,
               void* ctx = nullptr, int acceptBelow = 24) const;

    // Every check satisfied by these bits.
    bool check(const std::uint8_t* bits) const;

private:
    void build(int n, int k, const std::uint16_t* table, int rows, int cols);
    int n_, k_;
    std::vector<int> rowStart_;  // checks: their variables (CSR)
    std::vector<int> cols_;
    // The information bits' parity addresses (for encoding): per bit, from
    // infoStart_[i] to infoStart_[i + 1] in infoAddr_.
    std::vector<int> infoStart_, infoAddr_;
    // The decoder's quasi-cyclic form: layer r holds the 360 checks
    // r + k q (k = 0..359, q = checks / 360), lane k.  Variables sit in
    // groups of 360: the information groups, then parity group r holding
    // p_(r + k q) in lane k.  An edge of a layer is a group and a cyclic
    // shift: lane k reads the group's lane (k - shift) mod 360.
    void hardOut(const float* v, std::uint8_t* out) const;
    struct Edge {
        int group, shift;
        bool skip0;  // lane 0 absent (p_(j-1) of check 0)
    };
    std::vector<int> layerStart_;  // layer r: edges [layerStart_[r], layerStart_[r + 1])
    std::vector<Edge> edges_;
    int q_ = 0;
};

// The codes are built once and shared (thread-safe after the first call).
const LdpcCode& ldpcCode(FecSize size, CodeRate rate);
const Bch& bchCode(FecSize size, CodeRate rate);

}  // namespace t2
}  // namespace dtv

#endif
