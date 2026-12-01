// ============================================================================
//  TUIRadio - a terminal software-defined radio receiver, in C++11.
//  SPDX-License-Identifier: GPL-3.0-or-later
// ----------------------------------------------------------------------------
//  File:   src/decoders/vara/VaraCore.h
//  Layer:  Decoders (VARA HF)
//
//  What this file does
//  -------------------
//  The arithmetic every part of the VARA HF receiver shares:
//    Rnd           the protocol's 24-bit linear congruential generator, with
//                  single-precision output and the original runtime's
//                  seeding (everything below is drawn from it);
//    Row, rows()   the level tables: 17 levels for each of the 500, 2300
//                  and 2750 Hz bandwidths (tone-shift, PSK, OFDM);
//    Level         one level made ready for receiving: its interleavers,
//                  hop pattern and pilots (tone-shift) or marker positions
//                  (PSK, OFDM), all drawn from the table seed;
//    whitening     the scrambling sequence, drawn from the whitening seed;
//    crc16         the frame checksum (CRC-16/GENIBUS);
//    turboDecode / turboEncode   the rate-1/3 punctured turbo code (two
//                  8-state recursive systematic encoders, max-log BCJR).
//  Nothing here is a table of protocol secrets: the seeds are learned from
//  the signal (VaraFsk.h: learnSeeds), everything else is generated.
//
//  How it fits in
//  --------------
//  A C++11 port of the procedure in vara-by-ear (github.com/whatthebaud/
//  vara-by-ear, MIT, its vara_turbo_decode.py): the generator, level
//  layout, code and checksum are as it describes them; the code is ours.
//  docs/VARA-HF.md is the specification written from it.
//
//  Contributing
//  ------------
//  Order matters: a level's tables are drawn after those of every earlier
//  row of the same bandwidth, so rows() lists all 17 even where a level is
//  never received.  Rnd::draw reproduces the original's float32 product
//  exactly (round to nearest, ties to even): keep it integer-only.
// ============================================================================
#ifndef TUIRADIO_DECODERS_VARA_VARACORE_H
#define TUIRADIO_DECODERS_VARA_VARACORE_H

#include <cstddef>
#include <cstdint>
#include <memory>
#include <string>
#include <vector>

namespace dec {
namespace vara {

// ---- the generator ----------------------------------------------------------
class Rnd {
public:
    Rnd() : state(0x050000) {}
    std::uint32_t state;  // 24 bits

    static const std::uint32_t kMul = 0xFD43FD;
    static const std::uint32_t kAdd = 0xC39EC3;
    static const std::uint32_t kResetLowByte = 0x86;  // every seeded state keeps this low byte

    // The runtime's seeding with the whole number n (via its double's bits).
    Rnd& seeded(double n);
    Rnd& at(std::uint32_t s) {
        state = s & 0xFFFFFF;
        return *this;
    }
    // Reset, seed with x mod 32768, then step x / 32768 + 1 times.
    Rnd& reseed(std::uint64_t x);
    void step() { state = (state * kMul + kAdd) & 0xFFFFFF; }
    // floor(float32(state / 2^24) * m): the product rounded to single precision.
    std::uint32_t draw(std::uint32_t m);
    // A permutation of 0..n-1, drawn by rejection.
    std::vector<int> permutation(int n);
    // The step backwards (state before the last step()).
    static std::uint32_t stepBack(std::uint32_t state, int count = 1);
};

// draw() as a pure function of a state: (new state, value).
std::uint32_t drawFrom(std::uint32_t& state, std::uint32_t m);

// ---- the level tables -------------------------------------------------------
enum class Modulation { Fsk, Psk, Ofdm };

struct Row {
    Modulation kind;
    int symbols;
    // tone-shift
    int sps;           // samples per symbol at 3 kHz (x16 at 48 kHz)
    int first, last;   // tone bins
    int step;          // tone step
    int bps;           // bits per symbol (also PSK / OFDM)
    int rate;          // rate index (2, 3, 4, 6, 7)
    // PSK / OFDM
    int carriers, markers;
    std::vector<int> freqs;  // PSK carrier frequencies (Hz)
    double span;             // PSK pulse span
    bool qam;                // OFDM with QAM cells and pilots
    int coded;               // OFDM coded bits
    int firstBin;            // OFDM first carrier bin
};

// Rows 1-17 of a bandwidth (500, 2300, 2750); an empty list for any other.
const std::vector<Row>& rows(int bandwidth);
// The highest level of each bandwidth (500: 13, 2300: 16, 2750: 17).
int ladder(int bandwidth);
const int kBandwidths[3] = {500, 2300, 2750};

int codedBits(const Row& row);
int infoBits(const Row& row);
// Puncturing period and code rate of a rate index.
int puncturePeriod(int rateIndex);
void codeRate(int rateIndex, int& num, int& den);

extern const int kGray[16];

// ---- a level made ready -----------------------------------------------------
struct Level {
    int number;            // 1-based
    int bandwidth;
    Row row;
    int n, k;              // coded and information bits
    int frameBytes;        // k / 8
    int period;            // puncturing
    std::vector<int> channel;  // on-air bit i is coded bit channel[i]
    std::vector<int> turbo;    // the turbo interleaver
    // tone-shift
    std::vector<int> hops;        // per symbol (symbols - 1)
    std::vector<int> pilotAt;     // 24 pilot symbol indices
    std::vector<int> pilotValue;  // 24 pilot tone values
    // PSK / OFDM
    std::vector<std::vector<int> > markers;  // per carrier: symbol positions without data
};

// Levels 1..upto of a bandwidth from the table seed state (index 0 = level 1).
// Cached: the same arguments give the same shared object.
std::shared_ptr<const std::vector<Level> > buildLevels(int upto, std::uint32_t tableState, int bandwidth = 500);

// The whitening sequence: count bits from the whitening seed state.
std::vector<std::uint8_t> whitening(std::size_t count, std::uint32_t state);
// Whole numbers below limit whose seeding gives this state.
std::vector<int> seedingNumbers(std::uint32_t state, int limit = 1 << 16);

// ---- checksum ---------------------------------------------------------------
// CRC-16/GENIBUS: polynomial 0x1021 from 0xFFFF, result inverted.
std::uint16_t crc16(const std::uint8_t* data, std::size_t n);
// True when the last two bytes are the checksum (big-endian) of the rest.
bool crcOk(const std::vector<std::uint8_t>& frame);

// ---- the turbo code ---------------------------------------------------------
// coded: one value per coded bit in encoder order (the channel interleaver
// undone), positive meaning 1.  Returns the k information bits.
std::vector<std::uint8_t> turboDecode(const std::vector<double>& coded, const Level& level, int iterations = 8);
// The same, also giving per coded bit what the decoder came to believe
// beyond what it was given (0 where it has no view).
std::vector<std::uint8_t> turboDecode(const std::vector<double>& coded, const Level& level, int iterations,
                                      std::vector<double>& belief);
// k information bits -> the n on-air bits (channel interleaved).
std::vector<std::uint8_t> turboEncode(const std::vector<std::uint8_t>& info, const Level& level);

// Bits (MSB first) to bytes; any tail shorter than 8 bits is dropped.
std::vector<std::uint8_t> packBits(const std::vector<std::uint8_t>& bits, std::size_t count);

}  // namespace vara
}  // namespace dec

#endif
