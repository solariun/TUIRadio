// ============================================================================
//  TUIRadio - a terminal software-defined radio receiver, in C++11.
//  SPDX-License-Identifier: GPL-3.0-or-later
// ----------------------------------------------------------------------------
//  File:   src/decoders/vara/VaraFsk.h
//  Layer:  Decoders (VARA HF)
//
//  What this file does
//  -------------------
//  The tone-shift (FSK) receiver of VARA HF, and the learning of the two
//  seeds from a recording:
//    ToneCache       power at every eighth of a symbol and every quarter of
//                    a tone spacing, computed once per symbol length for one
//                    stretch of audio and shared by every level (and by the
//                    control-frame receiver) that uses that length;
//    findFskFrames   the data frames of one tone-shift level: pilots line the
//                    frame up in time and frequency, the tones are turned
//                    into soft bits, the turbo code decodes them and the
//                    checksum (after the whitening is removed) confirms them;
//    learnSeeds      the table seed and the whitening seed, found from the
//                    level 1-3 frames of a recording: all 65,536 seedable
//                    table states are scored by how many pilots line up, the
//                    best are used to decode the frames, and the whitening
//                    seed is the one that makes the checksums pass.
//
//  How it fits in
//  --------------
//  A C++11 port of vara-by-ear's vara_turbo_decode.py (MIT, github.com/
//  whatthebaud/vara-by-ear): tone_power, tone_bins, find_and_decode,
//  decode_at, find_positions, strongest_tone, score_table_states,
//  learn_seeds and crc_pass.  VaraCore.h gives the generator, levels,
//  turbo code and checksum; Vara.cpp calls findFskFrames for each
//  tone-shift level (and for level 15, the callsign frame, with
//  acceptClean) and learnSeeds when the seeds are not known yet.
//
//  Contributing
//  ------------
//  Results must stay those of the original on its sample recordings:
//  float32 where it works in float32 (the power grid and everything taken
//  from it), double where it uses float64 (the soft bits), and the same
//  order of summation where rounding could move a decision.
// ============================================================================
#ifndef TUIRADIO_DECODERS_VARA_VARAFSK_H
#define TUIRADIO_DECODERS_VARA_VARAFSK_H

#include <cstddef>
#include <cstdint>
#include <functional>
#include <map>
#include <string>
#include <vector>

#include "VaraCore.h"
#include "VaraTypes.h"

namespace dec {
namespace vara {

const int kOversample = 4;  // frequency points per tone spacing
const int kSteps = 8;       // time points per symbol

// A window onto a ToneCache's power grid: rows are eighths of a symbol from
// the start of the audio, columns quarter tone bins from `lo`.  Valid until
// the cache that gave it is cleared or asked for a wider range.
struct ToneGrid {
    ToneGrid() : data(0), rows(0), cols(0), stride(0), lo(0) {}
    const float* data;  // row 0, column 0
    int rows, cols;
    int stride;         // floats from one row to the next
    int lo;             // quarter bin of column 0
    const float* row(int r) const { return data + static_cast<std::size_t>(r) * static_cast<std::size_t>(stride); }
    float at(int r, int c) const { return row(r)[c]; }
};

// tone_power's shared computation, owned by the caller: one per audio
// buffer.  It keeps a pointer to the audio, which must outlive it and not
// change while it is in use.
class ToneCache {
public:
    explicit ToneCache(const Audio& x) : x_(&x) {}
    const Audio& audio() const { return *x_; }

    // Power at every (eighth of a symbol, quarter of a tone spacing) for tone
    // bins first - 4 .. last + 4 of a symbol `sps` samples long at 3 kHz.
    // The first call for a symbol length computes the whole audio band
    // (150-3100 Hz) with an FFT of 16 sps samples zero-padded to 4x; later
    // calls for the same length slice it.
    ToneGrid power(int sps, int first, int last);
    void clear() { bySps_.clear(); }

private:
    struct Entry {
        Entry() : rows(0), wideLo(0), wideHi(0) {}
        std::vector<float> power;   // rows x (wideHi - wideLo)
        int rows, wideLo, wideHi;
    };
    const Audio* x_;
    std::map<int, Entry> bySps_;
};

// (symbols - 1) x 2^bps, row-major: the tone bin of every symbol for every
// value it can carry (the level's hop pattern plus the value times the step).
std::vector<int> toneBins(const Level& level);

// A frame start found by pilot alignment.
struct FskPosition {
    int start;   // row of the grid (eighths of a symbol)
    int offset;  // tuning offset in quarter tone bins
    int hits;    // pilots matched, of 24
};
// find_positions: frame starts with at least 14 of the 24 pilots in place,
// best first, none within half a frame of a better one.
std::vector<FskPosition> findPositions(const ToneGrid& grid, const std::vector<int>& bins, const Level& level);

// decode_at: decodes the frame at one position.  On success `bytes` is the
// frame (checksum included) and `verified` says whether its checksum holds
// (false only with acceptClean: the frame re-encodes to exactly the bits
// received, but its checksum does not follow the usual rule).  `tones` gets
// the tone bin received per symbol (-1 where none stands out).
bool decodeFskAt(const ToneGrid& grid, const std::vector<int>& bins, const Level& level,
                 const std::vector<std::uint8_t>& white, int start, int offset, bool acceptClean,
                 std::vector<std::uint8_t>& bytes, bool& verified, std::vector<int>* tones = 0);
// decode_at with raw=True: the decoded bits (frameBytes * 8 of them, the
// whitening still on) for both bit orders within a symbol: [0] most
// significant bit first, [1] least significant first.
void decodeFskRaw(const ToneGrid& grid, const std::vector<int>& bins, const Level& level, int start, int offset,
                  std::vector<std::uint8_t> out[2]);

// find_and_decode: the data frames of a tone-shift level in the cache's
// audio, in time order.  `white` must hold at least level.frameBytes * 8
// whitening bits.  acceptClean: also report frames received exactly but
// whose checksum breaks the rule (Frame::verified false), as the callsign
// frame of level 15 sometimes is.
std::vector<Frame> findFskFrames(ToneCache& cache, const Level& level, const std::vector<std::uint8_t>& white,
                                 bool acceptClean = false);

// strongest_tone: for every row of a 500 Hz level's grid, the quarter bin of
// the strongest tone, and whether it stands clearly (8x the median) out.
void strongestTone(ToneCache& cache, const Row& row, std::vector<int>& tone, std::vector<std::uint8_t>& clear);

// score_table_states: for each of the 65,536 seedable table states (low
// byte 0x86, state = 0x86 | mix << 8, indexed by mix), how many of the 24
// pilots of 500 Hz level `number` (1-3) line up with the clear tones, at the
// best frame position.  Runs on every hardware thread; the result does not
// depend on how many.
std::vector<int> scoreTableStates(int number, const std::vector<int>& tone, const std::vector<std::uint8_t>& clear);

// crc_pass: for each of the 65,536 seedable whitening states (indexed by
// mix as above), how many of the decoded frames (same length, whitening on)
// have a valid checksum once that whitening is removed.
std::vector<int> crcPass(const std::vector<std::vector<std::uint8_t> >& framesBits);

// The seed search as the display draws it: the last level searched and how
// every candidate table state (by mix) scored there.
struct SeedSearch {
    SeedSearch() : level(0) {}
    int level;
    std::vector<int> hits;  // 65,536 values, 0..24
};

// learn_seeds: finds both seed states from the recording (48 kHz audio,
// unpadded).  Returns true and the two states when found.  say() gets the
// lines the original prints while it works ("  level 2 pilots: ...");
// progress(done, total, what), when given, is called at each stage.
bool learnSeeds(const Audio& x, const std::function<void(const std::string&)>& say, std::uint32_t& tableState,
                std::uint32_t& whiteState, SeedSearch* keep = 0,
                const std::function<void(int, int, const std::string&)>& progress =
                    std::function<void(int, int, const std::string&)>());

}  // namespace vara
}  // namespace dec

#endif
