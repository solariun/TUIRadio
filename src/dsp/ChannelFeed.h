// ============================================================================
//  TUIRadio - a terminal software-defined radio receiver, in C++11.
//  SPDX-License-Identifier: GPL-3.0-or-later
// ----------------------------------------------------------------------------
//  File:   src/dsp/ChannelFeed.h
//  Layer:  Library libtuiradio-dsp
//
//  What this file does
//  -------------------
//  dsp::ChannelFeed (D50, spec 6h): cuts one channel out of a receiver's IQ
//  samples and hands it on at an exact rate, in blocks of an exact length,
//  whatever the receiver's own rate:
//
//      dsp::ChannelFeed feed;
//      feed.setup(10e6, 64e6 / 7, 7.8e6, 8192);      // receiver, exact rate, band, block
//      feed.process(iq, n, channelHz - centerHz);
//      std::vector<std::complex<float> > block;
//      while (feed.takeBlock(block)) decoder.processIq(&block[0], block.size(), 64e6 / 7, channelHz, dialHz);
//
//  Per input block, cheapest first:
//    1. non-finite samples become 0; peak, level and clipping are counted;
//    2. the receiver's DC is removed and its I/Q imbalance corrected blind
//       (Gram-Schmidt on smoothed second moments; identity when balanced);
//    3. the channel is mixed to 0 Hz (a rotating phasor, renormalised every
//       block: no sine per sample); skipped when it is already there;
//    4. half-band low-pass /2 stages while the rate stays well above the
//       need (half of their taps are zero: about a quarter of the work of
//       an ordinary filter);
//    5. one polyphase windowed-sinc resampler (64 phases, linear between
//       them) to the exact rate, its ratio trimmed by the decoder's clock
//       error; skipped when the rate is already exact and no error is given;
//    6. the output collected into blocks of exactly `block` samples.
//  Buffers grow once and are kept.  One feed per decoder, one thread.
// ============================================================================
#ifndef TUIRADIO_DSP_CHANNELFEED_H
#define TUIRADIO_DSP_CHANNELFEED_H

#include <complex>
#include <cstddef>
#include <vector>

namespace dsp {

struct FeedStats {
    FeedStats() : inRate(0), outRate(0), halfBands(0), resampling(false), peak(0), rmsDb(-200), clipShare(0), ppm(0) {}
    double inRate, outRate;  // S/s
    int halfBands;           // /2 stages in use
    bool resampling;         // the polyphase stage is in use
    double peak;             // the largest |I| or |Q| over the last second (receiver scale, 1 = full)
    double rmsDb;            // level over the last second, dBFS
    double clipShare;        // share of samples with |I| or |Q| >= 0.99 over the last second
    double ppm;              // the clock correction applied
};

class ChannelFeed {
public:
    ChannelFeed();

    // inRate: the receiver's rate; outRate: the exact rate wanted;
    // bandwidthHz: the spectrum to keep around the channel; block: samples
    // per block (>= 1).  Starts afresh (history, blocks, corrections).
    void setup(double inRate, double outRate, double bandwidthHz, std::size_t block);
    // True when setup() was given these values (no need to set up again).
    bool setFor(double inRate, double outRate, double bandwidthHz, std::size_t block) const;
    void reset();

    // The decoder's clock error, ppm (NaN or beyond +-300: ignored).  The
    // correction moves at most 1 ppm per process() call.
    void setClockErrorPpm(double ppm);

    // n samples at the receiver's rate; offsetHz = channel - receiver centre.
    void process(const std::complex<float>* iq, std::size_t n, double offsetHz);
    // The next full block, if there is one.
    bool takeBlock(std::vector<std::complex<float> >& out);
    std::size_t pendingSamples() const { return pendRe_.size() - pendAt_; }

    FeedStats stats() const;

    // ---- the stages (public for the tests)
    struct HalfBand {
        HalfBand() : center(0.5f), m(0), parity(0) {}
        std::vector<float> odd;  // taps 1, 3, 5 ... M (the even ones are 0)
        float center;
        int m;                   // the filter spans -m..m (m odd)
        std::vector<float> re, im;
        int parity;              // where the next output falls
        void design(double rate, double bandwidthHz);
        // In place: n samples in, returns the count out (about n / 2).
        std::size_t process(float* xr, float* xi, std::size_t n);
    };
    struct Polyphase {
        Polyphase() : taps(0), step(1), pos(0) {}
        static const int kPhases = 64;
        int taps;                       // per phase (even)
        std::vector<float> table;       // (kPhases + 1) rows of `taps`
        double step;                    // input samples per output sample
        double pos;                     // the next output's position in the buffer
        std::vector<float> re, im;      // input kept between calls
        void design(double inRate, double outRate, double bandwidthHz);
        // Appends the outputs to (outRe, outIm).
        void process(const float* xr, const float* xi, std::size_t n, std::vector<float>& outRe, std::vector<float>& outIm);
    };

private:
    double inRate_, outRate_, bandwidth_;
    std::size_t block_;
    // corrections
    double dcI_, dcQ_, eII_, eQQ_, eIQ_;
    bool momentsReady_;
    double phR_, phI_;  // the mixer's phasor
    double ppmWanted_, ppm_;
    // stages
    std::vector<HalfBand> halves_;
    Polyphase poly_;
    bool resample_;
    // buffers
    std::vector<float> wr_, wi_;              // work (planar)
    std::vector<float> pendRe_, pendIm_;      // output waiting for a full block
    std::size_t pendAt_;
    // statistics (the last second, and the one being counted)
    double statPeak_, statSq_, statClip_, statN_;
    FeedStats last_;
};

}  // namespace dsp

#endif
