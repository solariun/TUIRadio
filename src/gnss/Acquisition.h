// ============================================================================
//  tuiradio-gnss - a GPS L1 C/A positioning receiver in C++11 (part of
//  TUIRadio, https://github.com/solariun/TUIRadio).
//  SPDX-License-Identifier: GPL-3.0-or-later
// ----------------------------------------------------------------------------
//  File:   src/gnss/Acquisition.h
//  Layer:  Library libtuiradio-gnss (public header)
//
//  What this file does
//  -------------------
//  Finds a satellite: which code delay and which Doppler shift make its
//  code line up with the samples.  Parallel code-phase search: every delay
//  of a 1 ms block at once, as a circular correlation through the FFT
//  (X . conj(C), inverse FFT).  The Doppler is searched in 500 Hz steps:
//  the samples are mixed by 0 or 500 Hz, and every further whole kHz is a
//  rotation of their FFT (one bin is exactly 1 kHz, as there are 1000
//  blocks a second), so the forward FFTs are done once per block.  K blocks
//  are added non-coherently (|.|^2) so a weak signal stands out.
//
//  Detection: the highest cell over the mean of all cells, against a
//  threshold that gives the chosen false-alarm chance for this many cells
//  (the noise-only sum of K exponential cells is Gamma(K) distributed).
//
//      gnss::Acquisition acq(2.048e6);
//      gnss::AcqResult r = acq.search(7, samples, 10, 0, 10000, true);
//      if (r.found) ... r.codePhase (chips at samples[0]), r.doppler (Hz)
//
//  How it fits in
//  --------------
//  The receiver's acquisition worker calls search() on K ms of samples
//  copied from the stream; a found satellite is given to a tracking
//  channel.  The grid (downsampled) feeds the screen's heatmap.
//
//  Contributing
//  ------------
//  Samples per ms must be a power of two (the FFT is radix-2).  Tests:
//  tests/test_gnss.cpp (detection, accuracy, the false-alarm rate).
// ============================================================================
#ifndef TUIRADIO_GNSS_ACQUISITION_H
#define TUIRADIO_GNSS_ACQUISITION_H

#include <atomic>
#include <complex>
#include <map>
#include <vector>

namespace gnss {

struct AcqResult {
    AcqResult();
    int prn;
    bool found;
    double codePhase;   // chips: the code's phase at the first sample searched
    double doppler;     // Hz
    double metric;      // peak / mean
    double threshold;   // the metric needed
    double cn0;         // a rough C/N0 from the peak, dB-Hz
    // The search grid, downsampled for display: rows = Doppler (lowest
    // first), columns = code phase (0 .. 1023 chips), peak / mean per cell.
    int gridColumns, gridRows;
    double gridDopplerLow, gridDopplerStep;
    std::vector<float> grid;
};

class Acquisition {
public:
    static const int kGridColumns = 96;
    static const int kGridRowsMax = 48;
    // sampleRate: samples per ms must be a power of two (2.048 / 4.096 MS/s).
    explicit Acquisition(double sampleRate);
    // Searches `prn` in blocks x 1 ms of `x`, Doppler dopplerCenter +-
    // halfWidth.  keepGrid: fill AcqResult::grid.  pfa: false-alarm chance
    // for the whole search.
    AcqResult search(int prn, const std::complex<float>* x, int blocks, double dopplerCenter, double halfWidth,
                     bool keepGrid, double pfa = kDefaultPfa) const;
    // The weak search (R6q.17): coherentMs ms coherent (sub-bins every
    // 1 / (2 coherentMs ms) across each 500 Hz row) over ms ms in all, the
    // even and the odd coherent blocks summed apart (one set never holds a
    // bit edge), the better set kept.  ms: a multiple of 2 x coherentMs.
    AcqResult deepSearch(int prn, const std::complex<float>* x, int ms, int coherentMs, double dopplerCenter,
                         double halfWidth, bool keepGrid, double pfa = kDefaultPfa) const;
    int samplesPerMs() const { return n_; }
    // The metric (peak / mean) a noise-only search of `cells` cells reaches
    // with chance pfa, for K blocks.
    static double threshold(int blocks, double cells, double pfa);
    static const double kDefaultPfa;

    // Searches stop early (not found) once *cancel is true: the receiver's
    // stop must not wait for a long Deep search.
    void setCancel(const std::atomic<bool>* cancel) { cancel_ = cancel; }

private:
    const std::atomic<bool>* cancel_ = nullptr;
    const std::vector<std::complex<float> >& codeFft(int prn) const;
    double refineDoppler(int prn, const std::complex<float>* x, int blocks, int lag, double coarse) const;
    void spectraOf(const std::complex<float>* x, int blocks, double lowWhole, std::vector<std::vector<std::complex<float> > >& out) const;
    double rate_;
    int n_;
    mutable std::map<int, std::vector<std::complex<float> > > codes_;
};

}  // namespace gnss

#endif
