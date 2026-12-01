// ============================================================================
//  TUIRadio - a terminal software-defined radio receiver, in C++11.
//  SPDX-License-Identifier: GPL-3.0-or-later
// ----------------------------------------------------------------------------
//  File:   src/decoders/vara/VaraOfdm.h
//  Layer:  Decoders (VARA HF)
//
//  What this file does
//  -------------------
//  The receiver for VARA HF's OFDM levels (500 Hz levels 7-13, 16, 17;
//  2300 Hz levels 10-17; 2750 Hz levels 11-17): 11, 49 or 59 subcarriers
//  46.875 Hz apart (bins of a 1024-sample FFT at 48 kHz), symbols of 1024
//  samples plus a 128-sample cyclic prefix, every cell turned by a phase
//  drawn from the whitening seed.  Two kinds of cells:
//    - differential PSK (bps 2 or 3), with a few marker cells per
//      subcarrier that repeat the previous one;
//    - QAM (16 or 32 points), read against pilot cells of value 1 placed
//      in a fixed pattern, plus marker cells.
//
//    ofdmPhasors     the OFDM phase table (128 bins by 469 symbols);
//    OfdmGrids       the FFT of every 1024-sample window on a 64-sample
//                    grid, made once per audio buffer and shared by all
//                    OFDM levels;
//    findOfdmFrames  finds and decodes the frames of one OFDM level.
//
//  Frames are found as for PSK (VaraPsk.h): marker cells repeat, so their
//  normalised products with the previous cell add up coherently at a
//  frame start; the 128-sample prefix absorbs the 64-sample grid's error.
//  A PSK-cell frame is first demodulated plainly (cell against the one
//  before it).  When that fails the checksum, the "trellis" demodulator
//  tracks each subcarrier's phase as a quantised state with a
//  forward-backward pass (so a cell is judged against its whole run, with
//  signal and noise estimated over small blocks of the grid), and in
//  OfdmMode::Loop the turbo decoder's beliefs are fed back to it up to four
//  times.
//
//  How it fits in
//  --------------
//  A C++11 port of the "OFDM levels", "QAM levels" and "improved OFDM
//  receiver" parts of vara-by-ear's vara_turbo_decode.py (MIT,
//  github.com/whatthebaud/vara-by-ear): ofdm_phasors, ofdm_grid,
//  ofdm_receive, ofdm_soft, ofdm_decode, qam_points, qam_layout,
//  ofdm_decode_qam, trellis_demod, frame_from, ofdm_decode_improved.  As
//  for PSK, the caller pads the audio with 5.5 s of silence on each side
//  and Frame::when counts from the start of the audio given.
// ============================================================================
#ifndef TUIRADIO_DECODERS_VARA_VARAOFDM_H
#define TUIRADIO_DECODERS_VARA_VARAOFDM_H

#include <complex>
#include <cstddef>
#include <cstdint>
#include <memory>
#include <vector>

#include "decoders/vara/VaraCore.h"
#include "decoders/vara/VaraPsk.h"
#include "decoders/vara/VaraTypes.h"

namespace dec {
namespace vara {

// The OFDM phase table: 128 bins by 469 symbols, taken in order from the
// whitening seed's own stream.  Cached.
std::shared_ptr<const PhaseTable> ofdmPhasors(std::uint32_t whiteState);

// What to do with a PSK-cell frame that plain demodulation cannot decode
// (the original's --receiver; QAM frames always use the pilots only).
enum class OfdmMode {
    Plain,    // give up
    Trellis,  // retry with the trellis demodulator
    Loop      // also let it exchange beliefs with the turbo decoder (the original's default)
};

// The FFT bins of every 1024-sample window starting at a multiple of 64
// samples, for the bins any OFDM level uses (3..61), single precision as in
// the original.  Made on first use from the audio then given; the same
// audio must be given every time.
class OfdmGrids {
public:
    OfdmGrids() : steps_(0), first_(0), width_(0) {}
    // Windows on the grid: (samples - 1024) / 64.
    std::size_t steps() const { return steps_; }
    // Makes the grid (if not made yet, or if [first, first + count) is not in it).
    void prepare(const Audio& x, int first, int count);
    // Bin `bin` (absolute) of window t.
    std::complex<double> at(std::size_t t, int bin) const {
        const std::complex<float>& v = cells_[t * static_cast<std::size_t>(width_) + static_cast<std::size_t>(bin - first_)];
        return std::complex<double>(v.real(), v.imag());
    }
    void clear() { cells_.clear(), cells_.shrink_to_fit(), steps_ = 0, width_ = 0; }

private:
    std::size_t steps_;
    int first_, width_;
    std::vector<std::complex<float> > cells_;  // steps x width, row-major
};

// Finds and decodes the frames of one OFDM level.  Frames come sorted by
// time, with when, offsetHz, quality (sync 0..1), bytes, bandwidth, level,
// span, how ("plain", "trellis", "trellis + n exchange(s)") and points:
// for QAM levels the equalised data cells, for PSK-cell levels the
// differential steps with tuning removed, unit mean (at most 3000).
std::vector<Frame> findOfdmFrames(OfdmGrids& grids, const Audio& x, const Level& level, const PhaseTable& phasors,
                                  const std::vector<std::uint8_t>& white, OfdmMode mode = OfdmMode::Loop);

}  // namespace vara
}  // namespace dec

#endif
