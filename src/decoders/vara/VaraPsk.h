// ============================================================================
//  TUIRadio - a terminal software-defined radio receiver, in C++11.
//  SPDX-License-Identifier: GPL-3.0-or-later
// ----------------------------------------------------------------------------
//  File:   src/decoders/vara/VaraPsk.h
//  Layer:  Decoders (VARA HF)
//
//  What this file does
//  -------------------
//  The receiver for VARA HF's PSK levels (500 Hz levels 4-6 and 14, 2300 Hz
//  levels 5-9, 2750 Hz levels 5-10): 2 to 13 carriers, each sending
//  differential PSK at 93.75 baud (32 samples of a 3000 Hz baseband),
//  every symbol turned by a phase drawn from the whitening seed, and a few
//  "marker" symbols per carrier that repeat the previous one.
//
//    PhaseTable     a table of e^{2 pi i v / 128}, the phases the sender
//                   adds to each symbol (pskPhasors here, ofdmPhasors in
//                   VaraOfdm.h);
//    PskSpectrum    the audio's spectrum, taken once; any carrier is then
//                   brought to a 3000 Hz complex baseband from it;
//    findPskFrames  finds and decodes the frames of one PSK level.
//
//  How a frame is found: at a marker the differential symbol repeats, so
//  after taking the phase table off, the product of a marker symbol with
//  the one before is real and positive.  Summing those products (each
//  normalised) over all markers of all carriers, at every baseband sample,
//  gives a sync curve; its peaks are frame starts and the angle of the sum
//  is the tuning error per symbol.  Each peak is demodulated (differential,
//  max-log soft bits), the channel interleaver is undone, the turbo code
//  decoded, the whitening removed and the checksum tested.
//
//  How it fits in
//  --------------
//  A C++11 port of the "PSK levels" part of vara-by-ear's
//  vara_turbo_decode.py (MIT, github.com/whatthebaud/vara-by-ear):
//  PSK_POINTS, psk_phasors, pulse, carrier_delays, Spectrum, psk_receive,
//  psk_decode.  The original pads the audio with 5.5 s of silence on each
//  side before looking (so a frame cut by an edge can still be placed);
//  that is the caller's job here (Vara.cpp), and Frame::when is measured
//  from the start of whatever audio PskSpectrum was given.
//
//  Contributing
//  ------------
//  PskSpectrum is not thread-safe (one plan, one scratch); make one per
//  thread.  The constants (marker shift 0, carrier delays, pulse shapes)
//  were found by test against real transmissions: sync is exact only with
//  them.
// ============================================================================
#ifndef TUIRADIO_DECODERS_VARA_VARAPSK_H
#define TUIRADIO_DECODERS_VARA_VARAPSK_H

#include <complex>
#include <cstddef>
#include <cstdint>
#include <map>
#include <memory>
#include <vector>

#include "decoders/vara/VaraCore.h"
#include "decoders/vara/VaraDsp.h"
#include "decoders/vara/VaraTypes.h"

namespace dec {
namespace vara {

// rows x cols phases, e^{2 pi i v / 128} with v drawn in 0..128.
struct PhaseTable {
    PhaseTable() : rows(0), cols(0) {}
    int rows, cols;
    std::vector<Cd> value;  // row-major
    const Cd& operator()(int r, int c) const { return value[static_cast<std::size_t>(r) * static_cast<std::size_t>(cols) + static_cast<std::size_t>(c)]; }
};

// The PSK phase table: 13 carriers by 471 symbols, from the whitening
// seed's own stream.  Cached (the same state gives the same object).
std::shared_ptr<const PhaseTable> pskPhasors(std::uint32_t whiteState);

// The constellation of a PSK level with bps bits per symbol (1, 2 or 3):
// index = the bit pattern (first bit most significant).
const std::vector<Cd>& pskPoints(int bps);

namespace detail {
// Complex products written out: std::complex's operator* goes through the
// C99 Annex G NaN/infinity recovery (__muldc3) unless the whole program is
// built with -ffast-math, which is several times slower in the inner loops.
// The values here are always finite.
inline Cd mul(const Cd& a, const Cd& b) {
    return Cd(a.real() * b.real() - a.imag() * b.imag(), a.real() * b.imag() + a.imag() * b.real());
}
inline Cd mulConj(const Cd& a, const Cd& b) {  // a * conj(b)
    return Cd(a.real() * b.real() + a.imag() * b.imag(), a.imag() * b.real() - a.real() * b.imag());
}

// A mixed-radix FFT (radices 4, 2, 3 and any odd factor up to 257; a
// larger prime, as a length or as one factor of it, by Bluestein's
// chirp-z method over a 2^a 3^b 5^c length).  The receivers transform lengths such as n/16
// of a recording (383,616 = 2^7 3^4 37, or 597,162 = 2 3 99527) many
// times over; Fft (VaraDsp.h) would take them all through Bluestein over
// a power of two, at several times the cost.
class FastFft {
public:
    explicit FastFft(std::size_t n = 0);
    std::size_t size() const { return n_; }
    // In place; the inverse is scaled by 1/n (as numpy's ifft).
    void transform(std::vector<Cd>& data, bool inverse = false) const;

private:
    void work(Cd* out, const Cd* in, std::size_t fstride, const std::size_t* factors) const;
    void bluestein();
    std::size_t n_;
    std::vector<std::size_t> factors_;  // (radix, remaining length) pairs
    std::vector<Cd> tw_;                // e^{-2 pi i k / n}
    mutable std::vector<Cd> buf_, scratch_;
    // Bluestein (when factors_ is empty): chirp e^{-i pi k^2 / n}, the
    // transform of its conjugate at the inner length, and the inner plan.
    std::vector<Cd> chirp_, chirpFft_;
    std::shared_ptr<FastFft> inner_;
    mutable std::vector<Cd> work_;
    // The plans for stages of a prime radix above 257.
    std::map<std::size_t, std::shared_ptr<FastFft> > big_;
    mutable std::vector<Cd> bigScratch_;
};
}  // namespace detail

// Brings any carrier of the audio to a 3000 Hz complex baseband: the
// spectrum of the whole buffer is taken once (only its first 16*floor(n/16)
// samples, so that the baseband is exactly n/16 samples); a carrier is the
// 3000 Hz of it around the carrier frequency, turned back into samples.
class PskSpectrum {
public:
    explicit PskSpectrum(const Audio& x);
    // Samples of the baseband (n / 16).
    std::size_t length() const { return m_; }
    // The carrier at centerHz moved to 0 Hz, sampled at 3000 Hz.
    void baseband(int centerHz, std::vector<Cd>& out) const;

private:
    std::size_t n_, m_;
    std::vector<Cd> half_;  // bins 0 .. n/2 of the audio's spectrum (the rest is their mirror image)
    detail::FastFft plan_;  // length m_
    Cd bin(long k) const;   // bin k of the full spectrum, any k (taken mod n)
};

// Finds and decodes the frames of one PSK level.  white: the whitening bits
// (at least level.frameBytes * 8).  Frames come sorted by time; each has
// when (seconds from the start of the audio), offsetHz, quality (sync,
// 0..1), bytes (checksum valid), bandwidth, level, span and, for the
// panel, points: the differential symbols that were decoded, tuning
// removed and scaled to unit mean (at most 3000, spread over the frame).
std::vector<Frame> findPskFrames(const PskSpectrum& spectrum, const Level& level, const PhaseTable& phasors,
                                 const std::vector<std::uint8_t>& white);

// ---- shared with the OFDM receiver (VaraOfdm.cpp) ---------------------------
namespace detail {
// The sync peaks worth trying, best first: indices with quality >= 0.5,
// at most the best 4000 (the original takes argsort(-quality)[:4000] and
// stops at the first below 0.5).  Equal qualities: the earlier first.
std::vector<std::size_t> syncPeaks(const std::vector<double>& quality);
// Max-log soft bits of one differential PSK cell z (tuning removed, unit
// scale): for each bit, the best metric Re(z conj(point)) among points with
// that bit 1 minus the best with it 0.  Appends bps values to out.
void pskSoft(const Cd& z, int bps, std::vector<double>& out);
// The frame from decoded information bits: whitening removed, packed,
// checksum tested.  False when the checksum fails.
bool frameFrom(const std::vector<std::uint8_t>& bits, const Level& level, const std::vector<std::uint8_t>& white,
               std::vector<std::uint8_t>& frame);
// At most `limit` of the cells, evenly spread, for the constellation panel.
void keepPoints(const std::vector<Cd>& cells, std::vector<std::complex<float> >& out, std::size_t limit = 3000);
}  // namespace detail

}  // namespace vara
}  // namespace dec

#endif
